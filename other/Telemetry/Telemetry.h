#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#include "Telemetry_Config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 第三阶段：STM32 遥测帧（USART1，230400 8N1，200Hz，单向发送）
 * ---------------------------------------------------------------------------
 * 线上格式（42 字节，小端）：
 *   AA 55 | version=1 | payload_len=32 | seq u32 | payload 32 B | CRC16 LE
 * CRC-16/CCITT-FALSE（poly 0x1021, init 0xFFFF, no reflection, xorout 0）
 * 覆盖 version..payload 末尾（帧偏移 2..39）。
 *
 * 本模块不在 1ms 中断中调用任何串口 HAL 函数：
 *   - Telemetry_Task1ms() 由 TIM1 中断在 Pendulum/State 更新之后调用；
 *     每 5 个 1ms 节拍采一帧，将状态、原始传感器和实际 PWM 在同一时刻
 *     读入，序列化并整帧写入固定容量环形缓冲区；满则丢弃新帧并计数。
 *   - Telemetry_Process() 在主循环或 USART1 发送完成回调中调用，每次以
 *     HAL_UART_Transmit_IT 非阻塞发送一块，发送完成回调继续链式续发。
 *
 * 权威协议文档：docs/telemetry-protocol.md
 * 测试向量：协议文档第 8 节；主机测试 tests/host/test_telemetry.c。
 */

#define TELEMETRY_PROTOCOL_VERSION          1U
#define TELEMETRY_MAGIC0                    0xAAU
#define TELEMETRY_MAGIC1                    0x55U
#define TELEMETRY_PAYLOAD_SIZE              32U
#define TELEMETRY_FRAME_SIZE                (10U + TELEMETRY_PAYLOAD_SIZE)  /* 42 */

/* pid_state 位（协议 v1 第 3.1 节）。 */
#define TELEMETRY_PID_RUNNING               (1U << 0)
#define TELEMETRY_PID_ANGLE_LOOP_UPDATED    (1U << 1)
#define TELEMETRY_PID_POSITION_LOOP_UPDATED (1U << 2)
#define TELEMETRY_PID_ADC_SAMPLE_VALID      (1U << 3)
/* 自上一遥测帧以来（含本拍）至少发生一次保护停机；每次事件只报告一帧，非锁存。 */
#define TELEMETRY_PID_SAFETY_STOP_TRIGGERED (1U << 4)

/*
 * 待编码的一帧逻辑数据。仅作为 C 内部/主机测试的参数结构使用；
 * 编码器逐字段写入字节流，绝不做结构体整体拷贝。
 */
typedef struct
{
    uint32_t timestamp_ms;      /* 自 Telemetry_Init 起的 1ms 节拍时间戳 */
    float    theta;             /* rad */
    float    theta_dot;         /* rad/s */
    float    alpha;             /* rad */
    float    alpha_dot;         /* rad/s */
    int16_t  pwm_applied;       /* 限幅/转换后实际施加的有符号 PWM，-100..100 */
    uint16_t adc_raw;           /* 12 位 ADC 原始码；有效性由 pid_state bit3 表示 */
    int32_t  encoder_total;     /* 编码器累计计数 */
    uint8_t  pid_state;         /* TELEMETRY_PID_* 位 */
    uint8_t  valid_mask;        /* STATE_VALID_* 位 */
    uint8_t  status;            /* STATE_STATUS_* 位 */
} Telemetry_Sample_t;

/* 诊断计数器快照；供调试器/SWD 读取或后续诊断接口使用，不进入遥测帧。 */
typedef struct
{
    uint32_t frames_captured;       /* 到达遥测节拍并尝试生成的帧数（含丢帧） */
    uint32_t frames_queued;         /* 成功整帧写入环形缓冲区的帧数 */
    uint32_t frames_dropped;        /* 环形缓冲区空间不足而丢弃的整帧数 */
    uint32_t tx_chunks;             /* 已完成发送的 TX 块数 */
    uint32_t tx_errors;             /* HAL_UART_Transmit_IT 启动失败的次数 */
    uint32_t last_seq;              /* 最近生成帧的序号 */
    uint32_t last_timestamp_ms;     /* 最近生成帧的 STM32 时间戳 */
    uint32_t task_cycles_last;      /* 最近一次 Telemetry_Task1ms 的 DWT 周期数 */
    uint32_t task_cycles_max;       /* 自 Telemetry_Init 起最大 DWT 周期数 */
    uint64_t bytes_queued;          /* 成功入队字节数 */
    uint64_t bytes_transmitted;     /* 已确认发送完成字节数 */
    uint16_t ring_capacity;         /* 环形缓冲区容量（字节） */
    uint16_t ring_used;             /* 当前占用（字节） */
    uint16_t ring_high_watermark;   /* 自初始化起最大占用（字节） */
    uint8_t  tx_busy;               /* 1=有一块数据正在发送 */
    uint8_t  initialized;           /* 1=Telemetry_Init 已执行 */
} Telemetry_Diagnostics_t;

/*
 * 初始化：必须在 MX_USART1_UART_Init()、Pendulum_Init()、State_Init() 之后，
 * Timer_Init() 之前，由主循环调用一次。清空时间戳/序号/环形缓冲区/诊断计数；
 * 不会启动任何串口发送。若使能 DWT 统计，同时打开 CYCCNT。
 */
void Telemetry_Init(void);

/*
 * 1ms 遥测任务：只能由 TIM1 中断在 Pendulum_Update1ms()、State_Update1ms()
 * 之后调用。每 TELEMETRY_FRAME_PERIOD_MS 个节拍采集并序列化一帧，耗时固定、
 * 无阻塞、无 HAL 调用；环形缓冲区空间不足时整帧丢弃并计数。保护停机事件通过
 * 计数器保留到下一成功入队的帧报告（落在两帧之间的 1ms 保护停机不会漏报）。
 */
void Telemetry_Task1ms(void);

/*
 * 非阻塞发送泵：在主循环（建议每轮至少一次）或 USART1 发送完成回调中调用。
 * 若发送空闲且环形缓冲区非空，复制最多 TELEMETRY_TX_CHUNK_BYTES 字节到静态
 * 暂存区并启动 HAL_UART_Transmit_IT；若 HAL 忙/未就绪则不改动数据并快速返回。
 * 不要在 TIM1 中断中调用本函数。
 */
void Telemetry_Process(void);

/*
 * 纯函数：按协议 v1 将 sample/seq 编码到 out（至少 42 字节）。
 * 返回写入字节数 42；参数非法或容量不足返回 0。成功时 CRC 覆盖偏移 2..39。
 * 不使用结构体原始内存，不访问外设，可在任意上下文/主机测试调用。
 */
uint16_t Telemetry_EncodeFrame(const Telemetry_Sample_t *sample,
                               uint32_t seq,
                               uint8_t *out,
                               uint16_t out_capacity);

/* 纯函数：CRC-16/CCITT-FALSE（poly 0x1021, init 0xFFFF）；CRC("123456789")=0x29B1。 */
uint16_t Telemetry_Crc16(const uint8_t *data, uint16_t length);

/*
 * 复制一致的诊断快照；diag 为空时安全返回。主循环/调试器可调用；进入短临界区。
 * 不改变任何运行状态。
 */
void Telemetry_GetDiagnostics(Telemetry_Diagnostics_t *diag);

#ifdef __cplusplus
}
#endif

#endif
