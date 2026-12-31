#ifndef __SERIAL_H
#define __SERIAL_H

/*
 * 【第三阶段说明】本模块是第一阶段保留的调试串口驱动，当前固件不再初始化它：
 *   - USART1 已改为 230400 8N1 遥测专用单向发送（见 other/Telemetry 与
 *     docs/telemetry-protocol.md），接收中断不启用；
 *   - Serial_* 的发送函数是阻塞 HAL_UART_Transmit，禁止与遥测同时使用；
 *   - main.c 不调用 Serial_Init()，本阶段也不解析任何下行命令。文件保留仅为
 *     兼容既有 API 与后续台架调试参考，不属于遥测发送路径。
 */

#include <stdio.h>
#include <stdint.h>

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);

/* 原模块内部辅助函数（保留原名称与全局符号），Serial_SendNumber 使用 */
uint32_t Serial_Pow(uint32_t X, uint32_t Y);

uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);

/* GCC printf 重定向底层接口：由 syscalls.c 中的 weak _write 调用（本模块实现） */
int __io_putchar(int ch);

#endif
