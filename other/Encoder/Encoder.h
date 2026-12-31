#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TIM3 编码器接口（PA6=CH1、PA7=CH2），TI12 双通道计数。
 * 时钟/滤波/极性由 CubeMX 生成的 MX_TIM3_Init() 配置：
 *   PSC=0、ARR=65535、IC1Filter=15、IC2Filter=15、
 *   IC1 不反相（Rising）、IC2 反相（Falling），保留原始计数方向。
 */

void Encoder_Init(void);

/*
 * 返回自上次调用以来的编码器增量（有符号 16 位）。
 * 使用无符号计数器差值再转为有符号数，正确处理 65535 -> 0 的回绕；
 * 不通过“读取后清零 CNT”的方式，避免读取与清零之间丢失脉冲。
 * 应在 TIM1 的 1ms 中断中按固定周期调用（与原始程序一致）。
 */
int16_t Encoder_Get(void);

#ifdef __cplusplus
}
#endif

#endif
