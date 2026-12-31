/**
  * @file    LED.c
  * @brief   LED 指示灯驱动（HAL 移植版）
  *
  * 硬件连接（CubeMX 引脚标签）：LED -> PC13，推挽输出，低电平点亮。
  * GPIO 时钟与输出模式已由 MX_GPIO_Init() 配置，本模块不重复配置。
  * 仅做输出电平操作，可在主循环或中断中调用。
  */
#include "LED.h"
#include "main.h"

/**
  * 函    数：LED初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：GPIO 已由 MX_GPIO_Init() 配置，这里只设置默认电平为高（熄灭）。
  */
void LED_Init(void)
{
	/* PC13 低电平点亮，初始化后默认输出高电平，LED 熄灭 */
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}

/**
  * 函    数：LED开启
  * 参    数：无
  * 返 回 值：无
  */
void LED_ON(void)
{
	/* 低电平点亮：PC13 输出低 */
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
}

/**
  * 函    数：LED关闭
  * 参    数：无
  * 返 回 值：无
  */
void LED_OFF(void)
{
	/* 高电平熄灭：PC13 输出高 */
	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}

/**
  * 函    数：LED状态翻转
  * 参    数：无
  * 返 回 值：无
  * 注意事项：原程序读取输出数据寄存器（ODR）判断当前电平；HAL 下用
  *           HAL_GPIO_ReadPin() 读回当前引脚电平（推挽输出时与 ODR 一致），
  *           再用 HAL_GPIO_WritePin() 写反相电平。
  */
void LED_Turn(void)
{
	if (HAL_GPIO_ReadPin(LED_GPIO_Port, LED_Pin) == GPIO_PIN_RESET)	/* 当前输出低电平（点亮） */
	{
		HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);	/* 输出高电平（熄灭） */
	}
	else															/* 当前输出高电平（熄灭） */
	{
		HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);	/* 输出低电平（点亮） */
	}
}
