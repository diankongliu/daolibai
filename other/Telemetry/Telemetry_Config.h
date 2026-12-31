#ifndef __TELEMETRY_CONFIG_H
#define __TELEMETRY_CONFIG_H

/*
 * 遥测模块编译期配置（第三阶段）
 * ---------------------------------------------------------------------------
 * 协议版本/帧长/字段布局见 docs/telemetry-protocol.md。修改周期或缓冲区大小
 * 不需要改协议，但必须重新评估 230400 8N1 下的吞吐量与 1ms 中断开销。
 */

/* 每多少毫秒采集一帧。必须为正；默认 5ms = 200Hz。 */
#define TELEMETRY_FRAME_PERIOD_MS           5U

/*
 * 固定容量环形缓冲区（字节）。仅保存已完成序列化+CRC 的整帧数据。
 * 默认 4096 B 可缓存约 97 帧（200Hz 下约 485ms），用于吸收主循环 OLED
 * 刷新等短暂停顿。帧长 42 B，因此该值应至少大于等于 42；此处静态检查。
 */
#define TELEMETRY_RING_BUFFER_SIZE          4096U

/*
 * 每次非阻塞启动 HAL_UART_Transmit_IT 的最大字节数。暂存区越大，单次中断
 * 启动频率越低；暂存区是静态缓冲区，只在上一块发送完成后复用。
 */
#define TELEMETRY_TX_CHUNK_BYTES            128U

/*
 * 是否用 DWT CYCCNT 统计 Telemetry_Task1ms() 的 1ms 中断耗时。
 * 默认开启：仅在每拍前后各读一次周期计数器，并更新两个诊断字段，
 * 不改变遥测数据。若与其它性能分析工具冲突，可置 0；此时诊断字段恒为 0。
 */
#ifndef TELEMETRY_TIMING_PROFILE_ENABLE
#define TELEMETRY_TIMING_PROFILE_ENABLE     1
#endif

#if (TELEMETRY_FRAME_PERIOD_MS < 1U)
#error "TELEMETRY_FRAME_PERIOD_MS must be >= 1"
#endif

#if (TELEMETRY_RING_BUFFER_SIZE < 64U) || (TELEMETRY_RING_BUFFER_SIZE > 60000U)
#error "TELEMETRY_RING_BUFFER_SIZE must be in 64..60000"
#endif

#if (TELEMETRY_TX_CHUNK_BYTES < 1U) || (TELEMETRY_TX_CHUNK_BYTES > 512U)
#error "TELEMETRY_TX_CHUNK_BYTES must be in 1..512"
#endif

#endif
