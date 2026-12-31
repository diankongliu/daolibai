#ifndef TEST_STUB_USART_H
#define TEST_STUB_USART_H

/*
 * 主机端测试桩：只声明遥测发送使用的 USART1 句柄，不包含真实 HAL 外设定义。
 * test_telemetry.c 中定义 huart1 并提供 HAL_UART_Transmit_IT() 内存桩。
 */
#include "stm32f1xx_hal.h"

extern UART_HandleTypeDef huart1;

#endif
