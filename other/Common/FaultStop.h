#ifndef __FAULT_STOP_H
#define __FAULT_STOP_H

#include <stdint.h>
#include "main.h"

/*
 * 硬件异常（HardFault/MemManage/BusFault/UsageFault/NMI）下的尽力安全停机。
 *
 * 设计要点：
 *   - 直接写 TIM2->CCR1 与 GPIOB/GPIOC 寄存器，不调用 HAL、库函数或依赖栈；
 *     即使异常由栈溢出/内存破坏引起，也尽可能把 PWM 占空比清零、方向脚拉低、
 *     LED 熄灭；
 *   - 不修改定时器使能状态：CCR1=0、AIN1=AIN2=0 时电机无驱动，处于滑行停止；
 *   - 只在异常处理中调用；正常控制路径仍使用 Motor_Stop()/LED_OFF()。
 *   - 引脚宏来自 main.h 的 CubeMX 标签；若用户改引脚，需要保持宏名一致。
 */
static inline void Fault_SafeStop(void)
{
    TIM2->CCR1 = 0U;
    GPIOB->BSRR = ((uint32_t)(AIN1_Pin | AIN2_Pin)) << 16U;   /* 两方向脚复位为低 */
    GPIOC->BSRR = (uint32_t)LED_Pin;                          /* PC13 置高，LED 熄灭 */
}

#endif
