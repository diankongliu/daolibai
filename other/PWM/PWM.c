/**
  * @file    PWM.c
  * @brief   TIM2 通道 1 PWM 驱动（HAL 移植版）
  *
  * 移植说明：
  *   1. TIM2 的时钟使能、PA0 复用推挽输出、时基单元（PSC=35、ARR=99，即 72MHz/36/100
  *      = 20kHz）和输出比较通道 1 均由 CubeMX 生成的 MX_TIM2_Init() 配置，本模块
  *      不再重复开启时钟或配置 GPIO/TIM。
  *   2. PWM_Init() 只负责把 CCR1 清零并启动 PWM 通道；PWM_SetCompare1() 在写入前
  *      对 0~100 限幅（原程序由调用者保证范围，这里按契约增加限幅，防止越界占空比）。
  *   3. 输出比较为 PWM 模式 1、高极性：Duty = CCR1 / (ARR + 1) = Compare / 100。
  */
#include "PWM.h"
#include "main.h"
#include "tim.h"

/**
  * 函    数：PWM初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：TIM2 已由 MX_TIM2_Init() 配置并运行，这里只做“启动”动作。
  *           先把 CCR1 设为 0 再启动通道，保证启动瞬间占空比为 0。
  */
void PWM_Init(void)
{
	/* 先清零比较值，避免启动瞬间输出非零占空比 */
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0U);

	/* 启动 TIM2 通道 1 的 PWM 输出 */
	if (HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
  * 函    数：PWM设置CCR
  * 参    数：Compare 要写入的CCR的值，范围：0~100（超出范围时自动限幅）
  * 返 回 值：无
  * 注意事项：CCR和ARR共同决定占空比，此函数仅设置CCR的值，并不直接是占空比。
  *           占空比 Duty = CCR / (ARR + 1) = Compare / 100。
  */
void PWM_SetCompare1(uint16_t Compare)
{
	/* 限幅到 0~100，对应 0%~100% 占空比 */
	if (Compare > 100U)
	{
		Compare = 100U;
	}

	/* 只写 TIM2 通道 1 的比较寄存器 CCR1 */
	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, Compare);
}
