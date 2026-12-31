#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

void Motor_Init(void);
void Motor_SetPWM(int8_t PWM);
void Motor_Stop(void);

#endif
