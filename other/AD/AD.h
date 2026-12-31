#ifndef __AD_H
#define __AD_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 角度传感器 ADC1_IN8（PB0）驱动。
 * - ADC1 的通道、采样时间、时钟等由 CubeMX 生成的 MX_ADC1_Init() 配置；
 * - AD_Init() 只负责校准并进入可采样状态，不重复初始化 GPIO/时钟；
 * - AD_GetValueChecked() 供 TIM1 的 1ms 中断调用，采用“有界 EOC 轮询”，
 *   不使用依赖 SysTick 的 HAL 超时接口，避免在 TIM1 高优先级中断内死等；
 * - 读取失败时返回 false，Pendulum 层会立即停机，不会用旧值继续做 PID。
 */

void AD_Init(void);

/* 原始接口兼容函数：成功返回本次 ADC 值；失败返回最近一次有效值（可能为 0）。 */
uint16_t AD_GetValue(void);

/* 安全采样接口：成功写入 value 并返回 true；失败返回 false，value 不被修改。 */
bool AD_GetValueChecked(uint16_t *value);

/* 校准是否成功（用于启动条件判断）。 */
bool AD_IsReady(void);

/* ADC 采样/校准失败累计次数，仅用于诊断，不在中断中打印。 */
uint32_t AD_GetErrorCount(void);

#ifdef __cplusplus
}
#endif

#endif
