#ifndef __SERIAL_H
#define __SERIAL_H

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
