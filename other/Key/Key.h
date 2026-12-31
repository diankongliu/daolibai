#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

/* 按键键码：仅由 TIM1 1ms 中断中的 Key_Tick() 写入，主循环用 Key_GetNum() 读取并清零 */
extern volatile uint8_t Key_Num;

void Key_Init(void);
uint8_t Key_GetNum(void);
uint8_t Key_GetState(void);
void Key_Tick(void);

#endif
