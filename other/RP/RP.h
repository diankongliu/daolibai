#ifndef __RP_H
#define __RP_H

#include <stdint.h>

void RP_Init(void);
uint16_t RP_GetValue(uint8_t n);
uint8_t RP_IsReady(void);	/* 新增诊断接口：返回 ADC2 校准是否成功（1=就绪，0=未就绪） */

#endif
