#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

void Motor_Init(void);
void Motor_SetPWM(int8_t PWM);
void Motor_Stop(void);

/*
 * 返回最近一次真实写入电机驱动的有符号 PWM 指令（-100..100）：
 *   - Motor_SetPWM() 限幅并完成方向脚/CCR 转换后记录的最终值；
 *   - Motor_Stop() 后为 0。
 * 供遥测记录“实际施加的控制输入”，不是 PID 浮点输出。只读，快速、无阻塞。
 */
int16_t Motor_GetAppliedPWM(void);

#endif
