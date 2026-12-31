#include "Telemetry.h"

#include "Critical.h"
#include "Motor.h"
#include "Pendulum.h"
#include "State.h"
#include "usart.h"

#include <stddef.h>
#include <string.h>

#if TELEMETRY_TIMING_PROFILE_ENABLE
#include "main.h"   /* DWT / CoreDebug */
#endif

/*
 * 遥测发送实现
 * -----------------------------------------------------------------------------
 * 数据路径：
 *   TIM1 1ms ISR -> Telemetry_Task1ms()
 *       -> 同拍快照 + 序列化/CRC（局部 42B 栈帧）
 *       -> 整帧复制到 s_ring（固定 4096B，PRIMASK 保护）
 *   主循环 / USART1 TC 回调 -> Telemetry_Process()
 *       -> 从 s_ring 取出最多 128B 到 s_txStaging
 *       -> HAL_UART_Transmit_IT()，立即返回
 *   HAL_UART_TxCpltCallback() -> 标记完成并链式调用 Telemetry_Process()
 *
 * 并发约定：
 *   - s_ringHead/Count/高水位、诊断计数：TIM1（入队）与主循环/TC 回调（出队）
 *     共享，所有修改都在 Critical_Enter() 短临界区内完成。
 *   - s_txBusy/s_txStaging/s_txChunkLen：只由 Telemetry_Process() 与发送完成
 *     回调在临界区内修改。HAL_UART_Transmit_IT() 本身非阻塞。
 *   - 不定义/不调用任何阻塞 HAL_UART_Transmit()；USART1 的 RX 中断本阶段不启用。
 *   - 若发送完成回调意外丢失：Process 在主循环发现 HAL gState 已 READY 而
 *     s_txBusy 仍为 1 时，会补记完成并恢复发送（仅限 HAL 已回到 READY 的情况）。
 */

/* 帧内偏移（协议 v1）。 */
#define TELEMETRY_OFF_MAGIC             0U
#define TELEMETRY_OFF_VERSION           2U
#define TELEMETRY_OFF_PAYLOAD_LEN       3U
#define TELEMETRY_OFF_SEQ               4U
#define TELEMETRY_OFF_PAYLOAD           8U
#define TELEMETRY_OFF_CRC               (TELEMETRY_OFF_PAYLOAD + TELEMETRY_PAYLOAD_SIZE)

/* data 区字段偏移（相对 payload 起点）。 */
#define TELEMETRY_P_OFF_TIMESTAMP       0U
#define TELEMETRY_P_OFF_THETA           4U
#define TELEMETRY_P_OFF_THETA_DOT       8U
#define TELEMETRY_P_OFF_ALPHA           12U
#define TELEMETRY_P_OFF_ALPHA_DOT       16U
#define TELEMETRY_P_OFF_PWM             20U
#define TELEMETRY_P_OFF_ADC             22U
#define TELEMETRY_P_OFF_ENCODER         24U
#define TELEMETRY_P_OFF_PID_STATE       28U
#define TELEMETRY_P_OFF_VALID_MASK      29U
#define TELEMETRY_P_OFF_STATUS          30U
#define TELEMETRY_P_OFF_RESERVED        31U

/* 编译期协议约束。TCC 不支持 _Static_assert，主机测试分支跳过。 */
#if !defined(__TINYC__)
_Static_assert(TELEMETRY_FRAME_SIZE == 42U, "protocol v1 frame size must be 42");
_Static_assert(TELEMETRY_PAYLOAD_SIZE == 32U, "protocol v1 payload size must be 32");
_Static_assert(TELEMETRY_OFF_CRC == 40U, "CRC must start at frame offset 40");
_Static_assert(sizeof(float) == 4U, "protocol v1 requires IEEE-754 binary32 float");
#endif

/* ----------------------------- 环形缓冲区状态 ----------------------------- */
static uint8_t  s_ring[TELEMETRY_RING_BUFFER_SIZE];
static uint16_t s_ringHead = 0U;    /* 写入位置 */
static uint16_t s_ringTail = 0U;    /* 读取位置 */
static uint16_t s_ringCount = 0U;   /* 当前有效字节数 */

/* ------------------------------- 发送状态 ------------------------------- */
static uint8_t  s_txStaging[TELEMETRY_TX_CHUNK_BYTES];
static bool     s_txBusy = false;
static uint16_t s_txChunkLen = 0U;

/* ------------------------------- 时序状态 ------------------------------- */
static bool     s_initialized = false;
static uint32_t s_uptimeMs = 0U;
static uint32_t s_frameDivider = 0U;
static uint32_t s_nextSeq = 0U;
/* 已在上一个成功入队的遥测帧中报告过的保护停机事件计数。 */
static uint32_t s_reportedSafetyStops = 0U;

static Telemetry_Diagnostics_t s_diag;

/* ----------------------------- 小端写入工具 ----------------------------- */

static void Telemetry_PutU16LE(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)((value >> 8) & 0xFFU);
}

static void Telemetry_PutU32LE(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)(value & 0xFFU);
    p[1] = (uint8_t)((value >> 8) & 0xFFU);
    p[2] = (uint8_t)((value >> 16) & 0xFFU);
    p[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void Telemetry_PutF32LE(uint8_t *p, float value)
{
    uint32_t bits = 0U;

    /* 用 memcpy 读取 float 的位模式，避免严格别名/对齐问题；显式按小端写字节。 */
    memcpy(&bits, &value, sizeof(bits));
    Telemetry_PutU32LE(p, bits);
}

/* ----------------------------- CRC / 编码 ----------------------------- */

uint16_t Telemetry_Crc16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;

    if (data == NULL)
    {
        return crc;
    }

    for (i = 0U; i < length; i++)
    {
        uint8_t bit;

        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

uint16_t Telemetry_EncodeFrame(const Telemetry_Sample_t *sample,
                               uint32_t seq,
                               uint8_t *out,
                               uint16_t out_capacity)
{
    uint8_t *payload;
    uint16_t crc;

    if ((sample == NULL) || (out == NULL) || (out_capacity < TELEMETRY_FRAME_SIZE))
    {
        return 0U;
    }

    out[TELEMETRY_OFF_MAGIC] = TELEMETRY_MAGIC0;
    out[TELEMETRY_OFF_MAGIC + 1U] = TELEMETRY_MAGIC1;
    out[TELEMETRY_OFF_VERSION] = (uint8_t)TELEMETRY_PROTOCOL_VERSION;
    out[TELEMETRY_OFF_PAYLOAD_LEN] = (uint8_t)TELEMETRY_PAYLOAD_SIZE;
    Telemetry_PutU32LE(&out[TELEMETRY_OFF_SEQ], seq);

    payload = &out[TELEMETRY_OFF_PAYLOAD];
    Telemetry_PutU32LE(&payload[TELEMETRY_P_OFF_TIMESTAMP], sample->timestamp_ms);
    Telemetry_PutF32LE(&payload[TELEMETRY_P_OFF_THETA], sample->theta);
    Telemetry_PutF32LE(&payload[TELEMETRY_P_OFF_THETA_DOT], sample->theta_dot);
    Telemetry_PutF32LE(&payload[TELEMETRY_P_OFF_ALPHA], sample->alpha);
    Telemetry_PutF32LE(&payload[TELEMETRY_P_OFF_ALPHA_DOT], sample->alpha_dot);
    Telemetry_PutU16LE(&payload[TELEMETRY_P_OFF_PWM], (uint16_t)sample->pwm_applied);
    Telemetry_PutU16LE(&payload[TELEMETRY_P_OFF_ADC], sample->adc_raw);
    Telemetry_PutU32LE(&payload[TELEMETRY_P_OFF_ENCODER], (uint32_t)sample->encoder_total);
    payload[TELEMETRY_P_OFF_PID_STATE] = sample->pid_state;
    payload[TELEMETRY_P_OFF_VALID_MASK] = sample->valid_mask;
    payload[TELEMETRY_P_OFF_STATUS] = sample->status;
    payload[TELEMETRY_P_OFF_RESERVED] = 0U;

    /* 覆盖 version..payload 末尾（偏移 2..39），不覆盖 magic 与 CRC 自身。 */
    crc = Telemetry_Crc16(&out[TELEMETRY_OFF_VERSION],
                          (uint16_t)(TELEMETRY_FRAME_SIZE - TELEMETRY_OFF_VERSION - 2U));
    Telemetry_PutU16LE(&out[TELEMETRY_OFF_CRC], crc);

    return (uint16_t)TELEMETRY_FRAME_SIZE;
}

/* ----------------------------- 同拍采集 ----------------------------- */

static Telemetry_Sample_t Telemetry_CaptureSample(uint32_t timestampMs,
                                                 uint32_t *safetyStopCount)
{
    Telemetry_Sample_t sample;
    State_Snapshot_t state;
    Pendulum_Snapshot_t pendulum;
    uint32_t primask;
    int16_t pwmApplied;

    memset(&sample, 0, sizeof(sample));

    /*
     * 三个来源都在同一个短临界区、同一采样时刻读取；当前上下文是 TIM1
     * 1ms 中断，控制与 State 更新已经完成，因此状态、原始传感器和实际
     * PWM 对应同一控制拍。只做内存复制和一次 volatile 读取，无慢操作。
     */
    primask = Critical_Enter();
    State_GetSnapshot(&state);
    Pendulum_GetSnapshot(&pendulum);
    pwmApplied = Motor_GetAppliedPWM();
    Critical_Exit(primask);

    sample.timestamp_ms = timestampMs;
    sample.theta = state.theta;
    sample.theta_dot = state.theta_dot;
    sample.alpha = state.alpha;
    sample.alpha_dot = state.alpha_dot;
    sample.pwm_applied = pwmApplied;
    /* angle 保留最近一次有效原始码；本拍是否转换成功由 ADC_SAMPLE_VALID 区分。 */
    sample.adc_raw = pendulum.angle;
    sample.encoder_total = pendulum.location;
    sample.valid_mask = (uint8_t)(state.valid_mask & STATE_VALID_ALL);
    sample.status = state.status;
    if (safetyStopCount != NULL)
    {
        *safetyStopCount = pendulum.safetyStopCount;
    }

    sample.pid_state = 0U;
    if (pendulum.running != 0U)
    {
        sample.pid_state |= TELEMETRY_PID_RUNNING;
    }
    if (pendulum.angleLoopUpdated != 0U)
    {
        sample.pid_state |= TELEMETRY_PID_ANGLE_LOOP_UPDATED;
    }
    if (pendulum.positionLoopUpdated != 0U)
    {
        sample.pid_state |= TELEMETRY_PID_POSITION_LOOP_UPDATED;
    }
    if (pendulum.angleValid != 0U)
    {
        sample.pid_state |= TELEMETRY_PID_ADC_SAMPLE_VALID;
    }
    return sample;
}

/* ----------------------------- 入队（临界区内调用） ----------------------------- */

static bool Telemetry_EnqueueLocked(const uint8_t *frame, uint16_t length)
{
    uint16_t firstPart;
    uint16_t freeBytes = (uint16_t)(TELEMETRY_RING_BUFFER_SIZE - s_ringCount);

    if (length > freeBytes)
    {
        return false;   /* 空间不足：整帧丢弃，不写入半帧。 */
    }

    firstPart = (uint16_t)(TELEMETRY_RING_BUFFER_SIZE - s_ringHead);
    if (firstPart > length)
    {
        firstPart = length;
    }
    memcpy(&s_ring[s_ringHead], frame, firstPart);
    if (length > firstPart)
    {
        memcpy(&s_ring[0], &frame[firstPart], (size_t)(length - firstPart));
    }

    s_ringHead = (uint16_t)((s_ringHead + length) % TELEMETRY_RING_BUFFER_SIZE);
    s_ringCount = (uint16_t)(s_ringCount + length);
    if (s_ringCount > s_diag.ring_high_watermark)
    {
        s_diag.ring_high_watermark = s_ringCount;
    }
    return true;
}

/* ----------------------------- 1ms 任务 ----------------------------- */

void Telemetry_Init(void)
{
    uint32_t primask = Critical_Enter();

    s_ringHead = 0U;
    s_ringTail = 0U;
    s_ringCount = 0U;
    s_txBusy = false;
    s_txChunkLen = 0U;
    s_uptimeMs = 0U;
    s_frameDivider = 0U;
    s_nextSeq = 0U;
    s_reportedSafetyStops = 0U;
    memset(&s_diag, 0, sizeof(s_diag));
    s_diag.ring_capacity = (uint16_t)TELEMETRY_RING_BUFFER_SIZE;
    s_diag.initialized = 1U;

#if TELEMETRY_TIMING_PROFILE_ENABLE
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

    s_initialized = true;
    Critical_Exit(primask);
}

void Telemetry_Task1ms(void)
{
#if TELEMETRY_TIMING_PROFILE_ENABLE
    uint32_t t0;
#endif

    if (!s_initialized)
    {
        return;
    }

#if TELEMETRY_TIMING_PROFILE_ENABLE
    t0 = DWT->CYCCNT;
#endif

    s_uptimeMs++;
    s_frameDivider++;

    if (s_frameDivider >= TELEMETRY_FRAME_PERIOD_MS)
    {
        Telemetry_Sample_t sample;
        uint8_t frame[TELEMETRY_FRAME_SIZE];
        uint16_t frameLength;
        uint32_t primask;
        uint32_t seq;
        uint32_t safetyStopCount = 0U;

        s_frameDivider = 0U;
        s_nextSeq++;
        seq = s_nextSeq;

        sample = Telemetry_CaptureSample(s_uptimeMs, &safetyStopCount);
        /*
         * 保护停机可能在两个 5ms 遥测帧之间的任意 1ms 拍发生：比较 Pendulum 的
         * 事件计数与已报告值，把“自上一帧以来”的事件保留到本帧报告一次。
         * 若本帧因环满被丢弃，计数不推进，下一成功帧仍会带上该位。
         */
        if (safetyStopCount != s_reportedSafetyStops)
        {
            sample.pid_state |= TELEMETRY_PID_SAFETY_STOP_TRIGGERED;
        }
        frameLength = Telemetry_EncodeFrame(&sample, seq, frame, (uint16_t)sizeof(frame));

        primask = Critical_Enter();
        s_diag.frames_captured++;
        s_diag.last_seq = seq;
        s_diag.last_timestamp_ms = s_uptimeMs;
        if ((frameLength == (uint16_t)TELEMETRY_FRAME_SIZE) &&
            Telemetry_EnqueueLocked(frame, frameLength))
        {
            s_diag.frames_queued++;
            s_diag.bytes_queued += (uint64_t)frameLength;
            s_reportedSafetyStops = safetyStopCount;
        }
        else
        {
            s_diag.frames_dropped++;
        }
        Critical_Exit(primask);
    }

#if TELEMETRY_TIMING_PROFILE_ENABLE
    {
        uint32_t cycles = DWT->CYCCNT - t0;

        s_diag.task_cycles_last = cycles;
        if (cycles > s_diag.task_cycles_max)
        {
            s_diag.task_cycles_max = cycles;
        }
    }
#endif
}

/* ----------------------------- 非阻塞发送 ----------------------------- */

void Telemetry_Process(void)
{
    uint32_t primask;
    uint16_t chunk;
    uint16_t firstPart;
    HAL_StatusTypeDef status;

    primask = Critical_Enter();

    if (!s_initialized)
    {
        Critical_Exit(primask);
        return;
    }

    /*
     * 自愈：若 HAL 句柄已回到 READY 而本地仍标记 busy（仅可能发生在发送完成
     * 回调丢失等异常路径），补记上一块完成，避免发送永久停住。正常路径下
     * 进入 TxCplt 回调前 gState 仍是 BUSY_TX，不会误判。
     */
    if (s_txBusy && (huart1.gState == HAL_UART_STATE_READY))
    {
        s_diag.tx_chunks++;
        s_diag.bytes_transmitted += (uint64_t)s_txChunkLen;
        s_txBusy = false;
        s_txChunkLen = 0U;
    }

    if (s_txBusy || (s_ringCount == 0U) || (huart1.gState != HAL_UART_STATE_READY))
    {
        Critical_Exit(primask);
        return;
    }

    chunk = (s_ringCount < (uint16_t)TELEMETRY_TX_CHUNK_BYTES)
                ? s_ringCount
                : (uint16_t)TELEMETRY_TX_CHUNK_BYTES;

    firstPart = (uint16_t)(TELEMETRY_RING_BUFFER_SIZE - s_ringTail);
    if (firstPart > chunk)
    {
        firstPart = chunk;
    }
    memcpy(&s_txStaging[0], &s_ring[s_ringTail], firstPart);
    if (chunk > firstPart)
    {
        memcpy(&s_txStaging[firstPart], &s_ring[0], (size_t)(chunk - firstPart));
    }

    status = HAL_UART_Transmit_IT(&huart1, s_txStaging, chunk);
    if (status == HAL_OK)
    {
        s_txBusy = true;
        s_txChunkLen = chunk;
        s_ringTail = (uint16_t)((s_ringTail + chunk) % TELEMETRY_RING_BUFFER_SIZE);
        s_ringCount = (uint16_t)(s_ringCount - chunk);
    }
    else
    {
        /* 启动失败：不消费环形缓冲区，下次调用重试；数据未丢，仅计数。 */
        s_diag.tx_errors++;
    }

    Critical_Exit(primask);
}

/*
 * HAL 发送完成回调（USART1 中断上下文）。HAL 在调用本回调前已把 gState
 * 置回 READY 并关闭 TC 中断；这里只做计数并在临界区外立即续发下一块。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    uint32_t primask;

    if ((huart == NULL) || (huart->Instance != USART1))
    {
        return;
    }

    primask = Critical_Enter();
    if (s_initialized && s_txBusy)
    {
        s_txBusy = false;
        s_diag.tx_chunks++;
        s_diag.bytes_transmitted += (uint64_t)s_txChunkLen;
        s_txChunkLen = 0U;
    }
    Critical_Exit(primask);

    Telemetry_Process();
}

/* ----------------------------- 诊断快照 ----------------------------- */

void Telemetry_GetDiagnostics(Telemetry_Diagnostics_t *diag)
{
    uint32_t primask;

    if (diag == NULL)
    {
        return;
    }

    primask = Critical_Enter();
    *diag = s_diag;
    diag->ring_used = s_ringCount;
    diag->tx_busy = s_txBusy ? 1U : 0U;
    Critical_Exit(primask);
}
