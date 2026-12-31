/*
 * 遥测模块主机端回归测试
 * -----------------------------------------------------------------------------
 * 目标：不连接硬件，用桩 AD/Encoder/Key/LED/Motor 与 UART IT 发送桩，链接真实
 * Pendulum.c/PID.c/State.c/Telemetry.c，验证：
 *   - 协议 v1：CRC-16/CCITT-FALSE 标准值、文档黄金向量逐字节、字段小端/类型、
 *     容量/空指针边界、不发送结构体填充；
 *   - 5ms 帧周期、序号/时间戳、首个采集点、5ms 节拍与 1ms 控制/State 对齐；
 *   - 同帧字段：四维状态、原始 ADC、编码器累计、实际 PWM、PID/有效性/异常位；
 *   - 运行 PID、角度/位置环更新标志、保护停机那一拍、ADC 失败时原始码语义；
 *   - 环形缓冲区满时整帧丢弃、丢帧统计、高水位、发送后环绕继续工作；
 *   - 非阻塞发送：Process 只启动一块即返回，TxCplt 链式续发，HAL_BUSY 不丢数据，
 *     完成回调丢失时自愈；无阻塞 HAL 发送调用（桩只提供 IT 接口）；
 *   - 诊断快照、空指针安全、Telemetry_Init 重置序号/时间/统计。
 *
 * 不覆盖：真实 USART 电气/波特率/时序、HAL 中断响应、DWT 周期实测、真实
 * Motor.c 的 GPIO/CCR 转换（其限幅后记录逻辑通过代码审查与固件编译确认）、
 * 实物控制稳定性。编译方法见 tests/host/README.md。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "Telemetry.h"
#include "Pendulum.h"
#include "State.h"
#include "PID.h"
#include "AD.h"
#include "Encoder.h"
#include "Key.h"
#include "LED.h"
#include "Motor.h"
#include "usart.h"

/* ------------------------------- 桩状态 ------------------------------- */
static bool     g_adReady = true;
static bool     g_adOk = true;
static uint16_t g_adValue = 2010U;
static int16_t  g_encoderDelta = 0;

static bool     g_ledOn = false;
static int      g_motorSetCalls = 0;
static int      g_motorStopCalls = 0;
static int8_t   g_motorApplied = 0;
static int      g_keyTickCalls = 0;

/* UART IT 发送桩：g_txOut 记录按启动顺序实际交给“串口”的全部字节。 */
UART_HandleTypeDef huart1;
static uint8_t  g_txOut[65536];
static size_t   g_txOutLen = 0;
static int      g_halBusyCount = 0;
static int      g_halAttempts = 0;
static int      g_halSuccessStarts = 0;

/* ------------------------------- 桩实现 ------------------------------- */
void AD_Init(void) {}
uint16_t AD_GetValue(void) { return g_adValue; }
bool AD_GetValueChecked(uint16_t *value)
{
    if (g_adReady && g_adOk && (value != NULL))
    {
        *value = g_adValue;
        return true;
    }
    return false;
}
bool AD_IsReady(void) { return g_adReady; }
uint32_t AD_GetErrorCount(void) { return 0U; }

void Encoder_Init(void) {}
int16_t Encoder_Get(void) { return g_encoderDelta; }

void Key_Init(void) {}
uint8_t Key_GetNum(void) { return 0U; }
void Key_Tick(void) { g_keyTickCalls++; }

void LED_Init(void) {}
void LED_ON(void) { g_ledOn = true; }
void LED_OFF(void) { g_ledOn = false; }
void LED_Turn(void) { g_ledOn = !g_ledOn; }

void Motor_Init(void) {}
void Motor_SetPWM(int8_t PWM)
{
    if (PWM > 100)
    {
        PWM = 100;
    }
    else if (PWM < -100)
    {
        PWM = -100;
    }
    g_motorSetCalls++;
    g_motorApplied = PWM;
}
void Motor_Stop(void)
{
    g_motorStopCalls++;
    g_motorApplied = 0;
}
int16_t Motor_GetAppliedPWM(void) { return (int16_t)g_motorApplied; }

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart,
                                       const uint8_t *pData,
                                       uint16_t Size)
{
    g_halAttempts++;
    if (g_halBusyCount > 0)
    {
        g_halBusyCount--;
        return HAL_BUSY;
    }
    if ((huart == NULL) || (huart->gState != HAL_UART_STATE_READY) ||
        (pData == NULL) || (Size == 0U))
    {
        return HAL_BUSY;
    }
    if ((g_txOutLen + (size_t)Size) > sizeof(g_txOut))
    {
        return HAL_ERROR;
    }
    memcpy(&g_txOut[g_txOutLen], pData, Size);
    g_txOutLen += (size_t)Size;
    huart->gState = HAL_UART_STATE_BUSY_TX;
    g_halSuccessStarts++;
    return HAL_OK;
}

/* 模拟 USART1 TC 中断：HAL 先把 gState 置 READY，再调用用户回调。 */
static void CompleteOneTx(void)
{
    if (huart1.gState == HAL_UART_STATE_BUSY_TX)
    {
        huart1.gState = HAL_UART_STATE_READY;
        HAL_UART_TxCpltCallback(&huart1);
    }
}

/* 连续完成所有已启动/被链式启动的块。 */
static bool CompleteAllTx(void)
{
    int guard = 0;
    while ((huart1.gState == HAL_UART_STATE_BUSY_TX) && (guard < 20000))
    {
        CompleteOneTx();
        guard++;
    }
    return (guard < 20000) && (huart1.gState == HAL_UART_STATE_READY);
}

/* ------------------------------ 测试工具 ------------------------------ */
static int s_checks = 0;
static int s_failures = 0;
static const char *s_currentTest = "";

#define CHECK(cond)                                                            \
    do                                                                         \
    {                                                                          \
        s_checks++;                                                            \
        if (!(cond))                                                           \
        {                                                                      \
            s_failures++;                                                      \
            printf("  [FAIL] %s:%d: %s\n", s_currentTest, __LINE__, #cond);    \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                      \
    do                                                                         \
    {                                                                          \
        double a_ = (double)(actual);                                          \
        double e_ = (double)(expected);                                        \
        s_checks++;                                                            \
        if (((a_ - e_) > (tol)) || ((e_ - a_) > (tol)))                        \
        {                                                                      \
            s_failures++;                                                      \
            printf("  [FAIL] %s:%d: %s = %.6f, expected %.6f (+/- %.6f)\n",    \
                   s_currentTest, __LINE__, #actual, a_, e_, (double)(tol));   \
        }                                                                      \
    } while (0)

/* ------------------------------ 帧解码工具 ------------------------------ */
typedef struct
{
    uint32_t seq;
    Telemetry_Sample_t sample;
    uint16_t crc;
} DecodedFrame;

static uint16_t GetU16LE(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t GetU32LE(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float GetF32LE(const uint8_t *p)
{
    uint32_t bits = GetU32LE(p);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* 独立于编码器的最小解码/校验，用于端到端检查线上字节。 */
static bool DecodeFrame(const uint8_t *frame, size_t length, DecodedFrame *out)
{
    uint16_t crc;
    Telemetry_Sample_t *s;

    if ((frame == NULL) || (out == NULL) || (length != TELEMETRY_FRAME_SIZE))
    {
        return false;
    }
    if ((frame[0] != 0xAAU) || (frame[1] != 0x55U) ||
        (frame[2] != 0x01U) || (frame[3] != 0x20U))
    {
        return false;
    }

    crc = Telemetry_Crc16(&frame[2], 38U);
    if (GetU16LE(&frame[40]) != crc)
    {
        return false;
    }

    out->seq = GetU32LE(&frame[4]);
    out->crc = crc;
    s = &out->sample;
    s->timestamp_ms = GetU32LE(&frame[8]);
    s->theta = GetF32LE(&frame[12]);
    s->theta_dot = GetF32LE(&frame[16]);
    s->alpha = GetF32LE(&frame[20]);
    s->alpha_dot = GetF32LE(&frame[24]);
    s->pwm_applied = (int16_t)GetU16LE(&frame[28]);
    s->adc_raw = GetU16LE(&frame[30]);
    s->encoder_total = (int32_t)GetU32LE(&frame[32]);
    s->pid_state = frame[36];
    s->valid_mask = frame[37];
    s->status = frame[38];
    return (frame[39] == 0U);
}

/* ------------------------------ 环境工具 ------------------------------ */
static void ResetUart(void)
{
    memset(g_txOut, 0, sizeof(g_txOut));
    g_txOutLen = 0;
    g_halBusyCount = 0;
    g_halAttempts = 0;
    g_halSuccessStarts = 0;
    huart1.Instance = USART1;
    huart1.gState = HAL_UART_STATE_READY;
}

static void ResetEnvironment(void)
{
    g_adReady = true;
    g_adOk = true;
    g_adValue = 2010U;
    g_encoderDelta = 0;
    g_ledOn = false;
    g_motorSetCalls = 0;
    g_motorStopCalls = 0;
    g_motorApplied = 0;
    g_keyTickCalls = 0;

    ResetUart();
    Pendulum_Init();
    State_Init();
    Telemetry_Init();
}

/* 模拟实际 TIM1 回调顺序：控制 -> State -> Telemetry。 */
static void Step(uint16_t rawAngle, bool adcOk, int16_t encoderDelta)
{
    g_adValue = rawAngle;
    g_adOk = adcOk;
    g_encoderDelta = encoderDelta;
    Pendulum_Update1ms();
    State_Update1ms();
    Telemetry_Task1ms();
}

static void Steps(int n, uint16_t rawAngle, bool adcOk, int16_t encoderDelta)
{
    int i;
    for (i = 0; i < n; i++)
    {
        Step(rawAngle, adcOk, encoderDelta);
    }
}

static Telemetry_Diagnostics_t Diag(void)
{
    Telemetry_Diagnostics_t diag;
    memset(&diag, 0xA5, sizeof(diag));
    Telemetry_GetDiagnostics(&diag);
    return diag;
}

static bool DecodeOutputFrame(size_t index, DecodedFrame *decoded)
{
    return DecodeFrame(&g_txOut[index * (size_t)TELEMETRY_FRAME_SIZE],
                       TELEMETRY_FRAME_SIZE, decoded);
}

/* ------------------------------ 测试用例 ------------------------------ */

static void TestCrcAndGoldenVector(void)
{
    Telemetry_Sample_t sample;
    uint8_t frame[TELEMETRY_FRAME_SIZE + 4];
    uint8_t small[TELEMETRY_FRAME_SIZE - 1U];
    uint16_t length;
    static const uint8_t expected[TELEMETRY_FRAME_SIZE] =
    {
        0xAA, 0x55, 0x01, 0x20, 0x01, 0x00, 0x00, 0x00,
        0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3E,
        0x00, 0x00, 0x00, 0xBF, 0x00, 0x00, 0x00, 0x3D,
        0x00, 0x00, 0x80, 0xBE, 0xBF, 0xFF, 0xF0, 0x07,
        0x66, 0x00, 0x00, 0x00, 0x0B, 0x0F, 0x00, 0x00,
        0x8E, 0x4D
    };
    static const uint8_t crcInput[38] =
    {
        0x01, 0x20, 0x01, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x3E, 0x00, 0x00, 0x00, 0xBF, 0x00, 0x00,
        0x00, 0x3D, 0x00, 0x00, 0x80, 0xBE, 0xBF, 0xFF, 0xF0, 0x07,
        0x66, 0x00, 0x00, 0x00, 0x0B, 0x0F, 0x00, 0x00
    };

    s_currentTest = "crc_and_golden_vector";
    CHECK(Telemetry_Crc16((const uint8_t *)"123456789", 9U) == 0x29B1U);
    CHECK(Telemetry_Crc16(crcInput, 38U) == 0x4D8EU);

    memset(&sample, 0, sizeof(sample));
    sample.timestamp_ms = 5U;
    sample.theta = 0.125f;
    sample.theta_dot = -0.5f;
    sample.alpha = 0.03125f;
    sample.alpha_dot = -0.25f;
    sample.pwm_applied = -65;
    sample.adc_raw = 2032U;
    sample.encoder_total = 102;
    sample.pid_state = 0x0BU;
    sample.valid_mask = 0x0FU;
    sample.status = 0x00U;

    memset(frame, 0xEE, sizeof(frame));
    length = Telemetry_EncodeFrame(&sample, 1U, frame, (uint16_t)sizeof(frame));
    CHECK(length == TELEMETRY_FRAME_SIZE);
    CHECK(memcmp(frame, expected, TELEMETRY_FRAME_SIZE) == 0);
    CHECK(frame[39] == 0U);                      /* reserved 强制 0 */
    CHECK(frame[TELEMETRY_FRAME_SIZE] == 0xEEU); /* 不越界写 */

    /* 容量不足/空指针安全返回 0。 */
    CHECK(Telemetry_EncodeFrame(&sample, 1U, small, (uint16_t)sizeof(small)) == 0U);
    CHECK(Telemetry_EncodeFrame(NULL, 1U, frame, (uint16_t)sizeof(frame)) == 0U);
    CHECK(Telemetry_EncodeFrame(&sample, 1U, NULL, (uint16_t)sizeof(frame)) == 0U);
    CHECK(Telemetry_Crc16(NULL, 10U) == 0xFFFFU);

    /* 浮点负数/边界值位模式可逆，序号/时间戳回绕值/负数正确编码。 */
    sample.theta = -0.0f;
    sample.theta_dot = 1.0e-30f;
    sample.alpha = -123.456f;
    sample.alpha_dot = 1.0e30f;
    sample.timestamp_ms = 0xFFFFFFFFU;
    sample.adc_raw = 4095U;
    sample.encoder_total = (-2147483647 - 1);
    sample.pwm_applied = -100;
    length = Telemetry_EncodeFrame(&sample, 0xFFFFFFFFU, frame, (uint16_t)sizeof(frame));
    CHECK(length == TELEMETRY_FRAME_SIZE);
    {
        DecodedFrame decoded;
        CHECK(DecodeFrame(frame, length, &decoded));
        CHECK(decoded.seq == 0xFFFFFFFFU);
        CHECK(decoded.sample.timestamp_ms == 0xFFFFFFFFU);
        CHECK(signbit(decoded.sample.theta) != 0);
        CHECK(decoded.sample.theta_dot == 1.0e-30f);
        CHECK(decoded.sample.alpha == -123.456f);
        CHECK(decoded.sample.alpha_dot == 1.0e30f);
        CHECK(decoded.sample.pwm_applied == -100);
        CHECK(decoded.sample.adc_raw == 4095U);
        CHECK(decoded.sample.encoder_total == (-2147483647 - 1));
    }
}

static void TestPeriodAndSnapshotFields(void)
{
    DecodedFrame f1;
    DecodedFrame f2;
    Telemetry_Diagnostics_t diag;
    double expectedAlpha = ((double)2032 - (double)CENTER_ANGLE) /
                           (double)STATE_ALPHA_ADC_COUNTS_PER_RAD;

    s_currentTest = "period_and_snapshot_fields";
    ResetEnvironment();

    /* 前 4ms 不产生帧。 */
    Steps(4, 2032U, true, 0);
    diag = Diag();
    CHECK(diag.frames_captured == 0U);
    CHECK(diag.frames_queued == 0U);
    CHECK(diag.ring_used == 0U);
    CHECK(g_halAttempts == 0);

    /* 第 5ms 为第一帧：timestamp=5、seq=1，尚未发送（未调用 Process）。 */
    Step(2032U, true, 0);
    diag = Diag();
    CHECK(diag.frames_captured == 1U);
    CHECK(diag.frames_queued == 1U);
    CHECK(diag.frames_dropped == 0U);
    CHECK(diag.last_seq == 1U);
    CHECK(diag.last_timestamp_ms == 5U);
    CHECK(diag.ring_used == TELEMETRY_FRAME_SIZE);
    CHECK(diag.ring_high_watermark == TELEMETRY_FRAME_SIZE);
    CHECK(diag.bytes_queued == TELEMETRY_FRAME_SIZE);
    CHECK(diag.bytes_transmitted == 0U);
    CHECK(diag.tx_busy == 0U);
    CHECK(diag.task_cycles_last == 0U);   /* 主机测试关闭 DWT profile */
    CHECK(g_txOutLen == 0U);              /* 中断只入队，不碰串口 */

    /* 第 10ms 为第二帧；theta_dot 窗口填满，四维全部有效。 */
    Steps(5, 2032U, true, 0);
    diag = Diag();
    CHECK(diag.frames_captured == 2U);
    CHECK(diag.frames_queued == 2U);
    CHECK(diag.ring_used == 2U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.last_seq == 2U);
    CHECK(diag.last_timestamp_ms == 10U);

    /* 一次 Process 只启动一块，立即返回；84B < 128B，故一块=两帧。 */
    Telemetry_Process();
    CHECK(g_halSuccessStarts == 1);
    CHECK(g_txOutLen == 2U * TELEMETRY_FRAME_SIZE);
    diag = Diag();
    CHECK(diag.tx_busy == 1U);
    CHECK(diag.ring_used == 0U);
    CHECK(diag.bytes_transmitted == 0U);
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.tx_busy == 0U);
    CHECK(diag.tx_chunks == 1U);
    CHECK(diag.bytes_transmitted == 2U * TELEMETRY_FRAME_SIZE);
    CHECK(g_txOutLen == 2U * TELEMETRY_FRAME_SIZE);

    CHECK(DecodeOutputFrame(0U, &f1));
    CHECK(DecodeOutputFrame(1U, &f2));
    CHECK(f1.seq == 1U);
    CHECK(f1.sample.timestamp_ms == 5U);
    CHECK(f1.sample.theta == 0.0f);
    CHECK(f1.sample.theta_dot == 0.0f);
    CHECK_NEAR(f1.sample.alpha, expectedAlpha, 1e-6);
    CHECK_NEAR(f1.sample.alpha_dot, 0.0, 1e-6);
    CHECK(f1.sample.pwm_applied == 0);
    CHECK(f1.sample.adc_raw == 2032U);
    CHECK(f1.sample.encoder_total == 0);
    CHECK(f1.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
    CHECK(f1.sample.valid_mask ==
          (STATE_VALID_THETA | STATE_VALID_ALPHA | STATE_VALID_ALPHA_DOT));
    CHECK(f1.sample.status == 0U);

    CHECK(f2.seq == 2U);
    CHECK(f2.sample.timestamp_ms == 10U);
    CHECK_NEAR(f2.sample.theta, 0.0, 1e-9);
    CHECK_NEAR(f2.sample.theta_dot, 0.0, 1e-9);
    CHECK_NEAR(f2.sample.alpha, expectedAlpha, 1e-6);
    CHECK(f2.sample.valid_mask == STATE_VALID_ALL);
    CHECK(f2.sample.status == 0U);
    CHECK(f2.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
}

static void TestPidPwmAlignmentAndLoopFlags(void)
{
    DecodedFrame f1;
    DecodedFrame f2;
    DecodedFrame fLast;
    Telemetry_Diagnostics_t diag;

    s_currentTest = "pid_pwm_alignment_and_loop_flags";
    ResetEnvironment();

    /* 停机运行 5ms：第一帧 pwm=0，pid_state 仅 ADC 有效。 */
    Steps(5, 2010U, true, 0);
    Pendulum_ToggleRun();
    CHECK(RunState == 1U);

    /*
     * 启动后第 5 个 1ms（总第 10ms）角度环执行；摆角从 2010 变到 2050，误差 -40。
     * 按现有 PID 参数：Kp*e + Ki*sum(e) + Kd*(e-e_prev)
     *   = 0.28*(-40) + 0.01*(-40) + 0.36*(-40) = -26.0 → 实际施加 -26。
     */
    Steps(5, 2050U, true, 0);
    CHECK(g_motorApplied == -26);
    CHECK(Motor_GetAppliedPWM() == -26);

    /* 继续到启动后第 50 个 1ms（总第 55ms），位置环执行。 */
    Steps(45, 2050U, true, 0);

    Telemetry_Process();
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.frames_captured == 11U);
    CHECK(diag.frames_queued == 11U);
    CHECK(diag.frames_dropped == 0U);
    CHECK(g_txOutLen == 11U * TELEMETRY_FRAME_SIZE);

    CHECK(DecodeOutputFrame(0U, &f1));
    CHECK(f1.seq == 1U);
    CHECK(f1.sample.timestamp_ms == 5U);
    CHECK(f1.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
    CHECK(f1.sample.pwm_applied == 0);

    /* 第 10ms 帧：本拍刚执行角度环，PWM 与 State 同帧对齐为 -26。 */
    CHECK(DecodeOutputFrame(1U, &f2));
    CHECK(f2.seq == 2U);
    CHECK(f2.sample.timestamp_ms == 10U);
    CHECK(f2.sample.pid_state ==
          (TELEMETRY_PID_RUNNING | TELEMETRY_PID_ANGLE_LOOP_UPDATED |
           TELEMETRY_PID_ADC_SAMPLE_VALID));
    CHECK(f2.sample.pwm_applied == -26);
    CHECK(f2.sample.status == 0U);
    CHECK(f2.sample.valid_mask == STATE_VALID_ALL);

    /* 第 55ms 帧：同一拍角度环与位置环都执行；内环先更新，输出 -15。 */
    CHECK(DecodeOutputFrame(10U, &fLast));
    CHECK(fLast.seq == 11U);
    CHECK(fLast.sample.timestamp_ms == 55U);
    CHECK(fLast.sample.pid_state ==
          (TELEMETRY_PID_RUNNING | TELEMETRY_PID_ANGLE_LOOP_UPDATED |
           TELEMETRY_PID_POSITION_LOOP_UPDATED | TELEMETRY_PID_ADC_SAMPLE_VALID));
    CHECK(fLast.sample.pwm_applied == Motor_GetAppliedPWM());
    CHECK(fLast.sample.pwm_applied == -15);
}

static void TestSafetyStopAndInvalidAdcFrame(void)
{
    DecodedFrame f1;
    DecodedFrame f2;
    Telemetry_Diagnostics_t diag;

    s_currentTest = "safety_stop_and_invalid_adc";
    ResetEnvironment();
    Steps(5, 2010U, true, 0);
    Pendulum_ToggleRun();
    Steps(4, 2010U, true, 0);

    /* 启动后第 5 拍（总第 10ms）ADC 失败：保护停机，实际 PWM 归零。 */
    Step(2010U, false, 0);
    CHECK(RunState == 0U);
    CHECK(Motor_GetAppliedPWM() == 0);

    Telemetry_Process();
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.frames_captured == 2U);
    CHECK(g_txOutLen == 2U * TELEMETRY_FRAME_SIZE);

    CHECK(DecodeOutputFrame(0U, &f1));
    CHECK(f1.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
    CHECK(DecodeOutputFrame(1U, &f2));
    CHECK(f2.seq == 2U);
    CHECK(f2.sample.timestamp_ms == 10U);
    CHECK(f2.sample.pid_state == TELEMETRY_PID_SAFETY_STOP_TRIGGERED);
    CHECK(f2.sample.pwm_applied == 0);
    CHECK(f2.sample.adc_raw == 2010U);     /* 本拍失败：保留上一有效原始码 */
    CHECK((f2.sample.status & STATE_STATUS_ADC_SAMPLE_INVALID) != 0U);
    CHECK((f2.sample.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((f2.sample.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK((f2.sample.valid_mask & STATE_VALID_THETA) != 0U);
    CHECK((f2.sample.valid_mask & STATE_VALID_THETA_DOT) != 0U);
    CHECK((f2.sample.status & STATE_STATUS_ALPHA_NOT_ARMED) == 0U);
}

/*
 * 保护停机发生在两个 5ms 遥测帧之间（第 8ms），第 10ms 帧仍须报告该事件一次，
 * 第 15ms 帧不再重复（事件位不是永久锁存）。这补足“停机拍恰好是帧拍”之外的
 * 4/5 遥测相位；控制本身仍按原 1ms 逻辑立即停机。
 */
static void TestSafetyStopEventBetweenFrames(void)
{
    DecodedFrame f1;
    DecodedFrame f2;
    DecodedFrame f3;
    Telemetry_Diagnostics_t diag;

    s_currentTest = "safety_stop_event_between_frames";
    ResetEnvironment();
    Steps(5, 2010U, true, 0);              /* 第 5ms 帧，seq=1 */
    Pendulum_ToggleRun();
    CHECK(RunState == 1U);
    Steps(2, 2010U, true, 0);              /* 第 6、7ms：有效运行 */
    Step(2010U, false, 0);                 /* 第 8ms：ADC 失败，非遥测采样拍，立即保护停机 */
    CHECK(RunState == 0U);
    CHECK(Motor_GetAppliedPWM() == 0);
    Step(2010U, true, 0);                  /* 第 9ms：停机，ADC 恢复 */
    Step(2010U, true, 0);                  /* 第 10ms：帧拍，事件应保留到本帧 */
    Steps(5, 2010U, true, 0);              /* 第 11..15ms：第 15ms 帧不应重复事件位 */

    Telemetry_Process();
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.frames_captured == 3U);
    CHECK(diag.frames_queued == 3U);
    CHECK(diag.frames_dropped == 0U);
    CHECK(g_txOutLen == 3U * TELEMETRY_FRAME_SIZE);

    CHECK(DecodeOutputFrame(0U, &f1));
    CHECK(f1.seq == 1U);
    CHECK(f1.sample.timestamp_ms == 5U);
    CHECK(f1.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
    CHECK(f1.sample.pwm_applied == 0);

    CHECK(DecodeOutputFrame(1U, &f2));
    CHECK(f2.seq == 2U);
    CHECK(f2.sample.timestamp_ms == 10U);
    CHECK(f2.sample.pid_state ==
          (TELEMETRY_PID_ADC_SAMPLE_VALID | TELEMETRY_PID_SAFETY_STOP_TRIGGERED));
    CHECK((f2.sample.pid_state & TELEMETRY_PID_RUNNING) == 0U);
    CHECK(f2.sample.pwm_applied == 0);

    CHECK(DecodeOutputFrame(2U, &f3));
    CHECK(f3.seq == 3U);
    CHECK(f3.sample.timestamp_ms == 15U);
    CHECK(f3.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
    CHECK((f3.sample.pid_state & TELEMETRY_PID_SAFETY_STOP_TRIGGERED) == 0U);
    CHECK(f3.sample.pwm_applied == 0);
}

/*
 * 携带保护停机事件的帧因环满被丢弃时，事件不能丢：应顺延到下一个成功入队的帧
 * 报告一次，再下一帧清除。使用环填满 (97 帧/4074B) 的场景验证 s_reportedSafetyStops
 * 只在成功入队后推进。
 */
static void TestSafetyStopDropRetry(void)
{
    DecodedFrame f;
    Telemetry_Diagnostics_t diag;

    s_currentTest = "safety_stop_drop_retry";
    ResetEnvironment();

    /* 485ms = 97 帧，恰好填满 4096B 环（97×42=4074B）。 */
    Steps(485, 2010U, true, 0);
    diag = Diag();
    CHECK(diag.frames_captured == 97U);
    CHECK(diag.frames_queued == 97U);
    CHECK(diag.frames_dropped == 0U);
    CHECK(diag.ring_used == 97U * TELEMETRY_FRAME_SIZE);

    Pendulum_ToggleRun();                  /* 第 485ms 后启动 */
    CHECK(RunState == 1U);
    Step(2010U, false, 0);                 /* 第 486ms：非帧拍 ADC 失败 -> 保护停机 */
    CHECK(RunState == 0U);
    Steps(3, 2010U, true, 0);              /* 第 487..489ms */
    Step(2010U, true, 0);                  /* 第 490ms：帧 seq=98 带事件位，但环满被丢 */

    diag = Diag();
    CHECK(diag.frames_captured == 98U);
    CHECK(diag.frames_queued == 97U);
    CHECK(diag.frames_dropped == 1U);
    CHECK(diag.ring_used == 97U * TELEMETRY_FRAME_SIZE);

    Telemetry_Process();                   /* 排空环（seq 1..97） */
    CHECK(CompleteAllTx());
    CHECK(g_txOutLen == 97U * TELEMETRY_FRAME_SIZE);

    Steps(5, 2010U, true, 0);              /* 第 491..495ms：帧 seq=99，事件顺延到本帧 */
    Steps(5, 2010U, true, 0);              /* 第 496..500ms：帧 seq=100，不应重复 */
    Telemetry_Process();
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.frames_captured == 100U);
    CHECK(diag.frames_queued == 99U);
    CHECK(diag.frames_dropped == 1U);
    CHECK(diag.ring_used == 0U);
    CHECK(g_txOutLen == 99U * TELEMETRY_FRAME_SIZE);

    CHECK(DecodeOutputFrame(97U, &f));
    CHECK(f.seq == 99U);
    CHECK(f.sample.timestamp_ms == 495U);
    CHECK(f.sample.pid_state ==
          (TELEMETRY_PID_ADC_SAMPLE_VALID | TELEMETRY_PID_SAFETY_STOP_TRIGGERED));
    CHECK(DecodeOutputFrame(98U, &f));
    CHECK(f.seq == 100U);
    CHECK(f.sample.timestamp_ms == 500U);
    CHECK(f.sample.pid_state == TELEMETRY_PID_ADC_SAMPLE_VALID);
    CHECK((f.sample.pid_state & TELEMETRY_PID_SAFETY_STOP_TRIGGERED) == 0U);
}

static void TestRingFullDropAndWrap(void)
{
    Telemetry_Diagnostics_t diag;
    DecodedFrame decoded;
    int i;
    int frames = 0;
    const int capacityFrames = (int)(TELEMETRY_RING_BUFFER_SIZE / TELEMETRY_FRAME_SIZE);

    s_currentTest = "ring_full_drop_and_wrap";
    ResetEnvironment();
    /* 100 帧 × 5ms = 500ms；不调用 Process，环内最多容纳 97 整帧（4074B）。 */
    Steps(500, 2010U, true, 0);
    CHECK(capacityFrames == 97);
    diag = Diag();
    CHECK(diag.frames_captured == 100U);
    CHECK(diag.frames_queued == 97U);
    CHECK(diag.frames_dropped == 3U);
    CHECK(diag.ring_used == 97U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.ring_high_watermark == 97U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.bytes_queued == 97U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.last_seq == 100U);
    CHECK(diag.last_timestamp_ms == 500U);
    CHECK(g_txOutLen == 0U);

    /* 启动并链式发完：首块 128B，此后每个回调续发；共 32 块。 */
    Telemetry_Process();
    CHECK(g_halSuccessStarts == 1);
    CHECK(g_txOutLen == 128U);
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.ring_used == 0U);
    CHECK(diag.tx_chunks == 32U);          /* ceil(4074/128)=32 */
    CHECK(diag.bytes_transmitted == 97U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.tx_errors == 0U);
    CHECK(g_txOutLen == 97U * TELEMETRY_FRAME_SIZE);
    CHECK(g_txOutLen % TELEMETRY_FRAME_SIZE == 0U);

    for (i = 0; i < 97; i++)
    {
        CHECK(DecodeOutputFrame((size_t)i, &decoded));
        CHECK(decoded.seq == (uint32_t)(i + 1));
        CHECK(decoded.sample.timestamp_ms == (uint32_t)((i + 1) * 5));
        frames++;
    }
    CHECK(frames == 97);

    /* 环已排空且读写指针均在 4074：继续生成 2 帧（seq 101/102），触发环回绕。 */
    Steps(10, 2010U, true, 0);
    diag = Diag();
    CHECK(diag.frames_captured == 102U);
    CHECK(diag.frames_queued == 99U);
    CHECK(diag.frames_dropped == 3U);
    CHECK(diag.last_seq == 102U);
    CHECK(diag.ring_used == 2U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.ring_high_watermark == 97U * TELEMETRY_FRAME_SIZE);

    {
        size_t base = g_txOutLen;
        Telemetry_Process();
        CHECK(CompleteAllTx());
        CHECK(g_txOutLen == base + 2U * TELEMETRY_FRAME_SIZE);
        CHECK(DecodeFrame(&g_txOut[base], TELEMETRY_FRAME_SIZE, &decoded));
        CHECK(decoded.seq == 101U);
        CHECK(decoded.sample.timestamp_ms == 505U);
        CHECK(DecodeFrame(&g_txOut[base + TELEMETRY_FRAME_SIZE],
                          TELEMETRY_FRAME_SIZE, &decoded));
        CHECK(decoded.seq == 102U);
        CHECK(decoded.sample.timestamp_ms == 510U);
    }
    diag = Diag();
    CHECK(diag.bytes_transmitted == 99U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.ring_high_watermark == 97U * TELEMETRY_FRAME_SIZE);
}

static void TestNonBlockingAndRecovery(void)
{
    Telemetry_Diagnostics_t diag;
    DecodedFrame decoded;
    size_t base;

    s_currentTest = "nonblocking_and_recovery";
    ResetEnvironment();
    Steps(10, 2010U, true, 0);   /* 2 帧，84B */

    /* HAL 忙：Process 不改环形缓冲区、不丢失数据，仅计一次 tx_errors。 */
    g_halBusyCount = 1;
    Telemetry_Process();
    diag = Diag();
    CHECK(diag.tx_errors == 1U);
    CHECK(diag.ring_used == 2U * TELEMETRY_FRAME_SIZE);
    CHECK(diag.tx_busy == 0U);
    CHECK(g_txOutLen == 0U);
    CHECK(g_halAttempts == 1);

    /* 重试成功；一次只启动一块（84B<128B），返回时仍处于 BUSY_TX。 */
    Telemetry_Process();
    diag = Diag();
    CHECK(diag.tx_errors == 1U);
    CHECK(diag.tx_busy == 1U);
    CHECK(diag.ring_used == 0U);
    CHECK(g_txOutLen == 2U * TELEMETRY_FRAME_SIZE);
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.tx_busy == 0U);
    CHECK(diag.tx_chunks == 1U);
    CHECK(diag.bytes_transmitted == 2U * TELEMETRY_FRAME_SIZE);

    /* 外部占用 HAL（gState=BUSY_TX）时不得调用发送、不得消费数据。 */
    Steps(5, 2010U, true, 0);    /* 第 3 帧 */
    huart1.gState = HAL_UART_STATE_BUSY_TX;
    base = g_txOutLen;
    Telemetry_Process();
    CHECK(g_txOutLen == base);
    CHECK(Diag().ring_used == TELEMETRY_FRAME_SIZE);
    huart1.gState = HAL_UART_STATE_READY;
    Telemetry_Process();
    CHECK(CompleteAllTx());
    CHECK(g_txOutLen == base + TELEMETRY_FRAME_SIZE);
    CHECK(DecodeFrame(&g_txOut[base], TELEMETRY_FRAME_SIZE, &decoded));
    CHECK(decoded.seq == 3U);

    /*
     * 模拟“发送完成回调丢失”：HAL 已回到 READY 但 s_txBusy 仍为 1。
     * 排队两帧（第 4、5 帧）并启动，然后把 gState 置 READY（不调用回调），
     * 再次 Process：自愈补记上一块；环已空，不再启动新块。
     */
    Steps(10, 2010U, true, 0);
    base = g_txOutLen;
    Telemetry_Process();
    CHECK(Diag().tx_busy == 1U);
    CHECK(g_txOutLen == base + 2U * TELEMETRY_FRAME_SIZE);
    huart1.gState = HAL_UART_STATE_READY;
    Telemetry_Process();
    diag = Diag();
    CHECK(diag.tx_busy == 0U);
    CHECK(diag.bytes_transmitted == 5U * TELEMETRY_FRAME_SIZE);
    CHECK(g_txOutLen == base + 2U * TELEMETRY_FRAME_SIZE);
}

static void TestInitResetsAndDiagnosticsEdges(void)
{
    Telemetry_Diagnostics_t diag;
    DecodedFrame decoded;
    size_t baseOut;

    s_currentTest = "init_resets_and_diagnostics_edges";
    ResetEnvironment();
    Steps(10, 2010U, true, 0);
    Telemetry_Process();
    CHECK(CompleteAllTx());
    diag = Diag();
    CHECK(diag.frames_captured == 2U);
    CHECK(diag.frames_queued == 2U);
    CHECK(diag.bytes_transmitted == 2U * TELEMETRY_FRAME_SIZE);

    /* 再次 Init：时间戳/序号/环形缓冲区/统计全部归零，不自动发送。 */
    Telemetry_Init();
    baseOut = g_txOutLen;
    diag = Diag();
    CHECK(diag.initialized == 1U);
    CHECK(diag.frames_captured == 0U);
    CHECK(diag.frames_queued == 0U);
    CHECK(diag.frames_dropped == 0U);
    CHECK(diag.tx_chunks == 0U);
    CHECK(diag.tx_errors == 0U);
    CHECK(diag.bytes_queued == 0U);
    CHECK(diag.bytes_transmitted == 0U);
    CHECK(diag.ring_capacity == TELEMETRY_RING_BUFFER_SIZE);
    CHECK(diag.ring_used == 0U);
    CHECK(diag.ring_high_watermark == 0U);
    CHECK(diag.last_seq == 0U);
    CHECK(diag.last_timestamp_ms == 0U);
    CHECK(diag.task_cycles_max == 0U);
    CHECK(diag.tx_busy == 0U);

    Telemetry_GetDiagnostics(NULL);   /* 安全空操作 */
    Telemetry_Process();              /* 空环：不启动发送 */
    CHECK(g_txOutLen == baseOut);

    Steps(5, 2010U, true, 0);
    diag = Diag();
    CHECK(diag.last_seq == 1U);
    CHECK(diag.last_timestamp_ms == 5U);
    CHECK(diag.frames_captured == 1U);
    CHECK(diag.bytes_queued == TELEMETRY_FRAME_SIZE);
    Telemetry_Process();
    CHECK(CompleteAllTx());
    CHECK(g_txOutLen == baseOut + TELEMETRY_FRAME_SIZE);
    CHECK(DecodeFrame(&g_txOut[baseOut], TELEMETRY_FRAME_SIZE, &decoded));
    CHECK(decoded.seq == 1U);
    CHECK(decoded.sample.timestamp_ms == 5U);
}

int main(void)
{
    TestCrcAndGoldenVector();
    TestPeriodAndSnapshotFields();
    TestPidPwmAlignmentAndLoopFlags();
    TestSafetyStopAndInvalidAdcFrame();
    TestSafetyStopEventBetweenFrames();
    TestSafetyStopDropRetry();
    TestRingFullDropAndWrap();
    TestNonBlockingAndRecovery();
    TestInitResetsAndDiagnosticsEdges();

    printf("telemetry: %d checks, %d failures\n", s_checks, s_failures);
    return (s_failures == 0) ? 0 : 1;
}
