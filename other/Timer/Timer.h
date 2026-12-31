#ifndef __TIMER_H
#define __TIMER_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * TIM1 更新中断：PSC=71、ARR=999，72MHz 下周期 1ms。
 * 定时器参数与 NVIC 由 CubeMX 生成的 MX_TIM1_Init() 配置；
 * Timer_Init() 只清标志并启动更新中断，不重复初始化外设。
 */
void Timer_Init(void);

#ifdef __cplusplus
}
#endif

#endif
