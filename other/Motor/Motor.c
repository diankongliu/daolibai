/**
  * @file    Motor.c
  * @brief   直流电机方向控制 + PWM 调速驱动（HAL 移植版）
  *
  * 硬件连接（CubeMX 引脚标签）：
  *   AIN1 -> PB12，AIN2 -> PB13：H 桥方向控制，推挽输出，由 MX_GPIO_Init() 配置；
  *   TIM2_CH1 -> PA0：PWM 调速，由 MX_TIM2_Init() 配置，PWM_Init() 启动。
  *   本模块不重复开启时钟、配置 GPIO 或配置定时器。
  *
  * 方向逻辑（严格保留原程序）：
  *   PWM >= 0：AIN1=0、AIN2=1、CCR1=值   （正转）
  *   PWM <  0：AIN1=1、AIN2=0、CCR1=-值  （反转）
  *
  * 安全停机说明（重点）：
  *   1. Motor_Stop() 为新增接口：先把 CCR1 清零，再把 AIN1、AIN2 同时输出低电平。
  *      此时 H 桥两个输入端均为低、电机两端没有驱动电压，电机处于“滑行停机”
  *      （coast）状态，而不是主动短接刹车；用于初始化与安全停机，避免带载刹车
  *      或切换瞬间出现误动作。
  *   2. 上电默认停止：芯片复位后、Motor_Init() 执行之前，TIM2_CH1 尚未由 PWM_Init()
  *      启动且 CCR1=0；本工程 CubeMX 生成的 MX_GPIO_Init() 已把 AIN1/AIN2 配置为
  *      推挽输出且初始输出低电平（GPIO_PIN_RESET）。因此复位后到初始化前电机没有
  *      驱动电压，应按滑行停止对待。Motor_Init() 中会再显式调用 Motor_Stop()，确保
  *      进入应用逻辑前 CCR1=0 且 AIN1=AIN2=0；PWM_Init() 也会先写 CCR1=0 再启动
  *      通道，避免启动瞬间出现非零占空比。
  *   3. 注意区别：Motor_SetPWM(0) 为严格保留原符号逻辑，仍输出 AIN1=0、AIN2=1
  *      （CCR1=0，实际无驱动输出）；若需要明确的“双低滑行停机”，请调用 Motor_Stop()。
  *      原 main.c 在停止状态调用 Motor_SetPWM(0)，移植后建议改用 Motor_Stop()。
  */
#include "Motor.h"
#include "main.h"
#include "../PWM/PWM.h"		/* 用相对路径包含同工程驱动，避免依赖额外的 include 搜索路径 */

/* 最近一次实际写到方向脚与 CCR1 的带符号 PWM；写入仅发生在电机驱动函数中。 */
static volatile int8_t s_appliedPwm = 0;

/**
  * 函    数：直流电机初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：GPIO 已由 MX_GPIO_Init() 配置、TIM2 已由 MX_TIM2_Init() 配置，
  *           这里只启动 PWM 并显式进入安全停止状态。
  */
void Motor_Init(void)
{
	/* 启动底层 PWM（内部先把 CCR1 清零再启动通道） */
	PWM_Init();

	/* 确保上电初始化完成后 CCR1=0 且 AIN1=AIN2=0，电机处于滑行停机状态 */
	s_appliedPwm = 0;
	Motor_Stop();
}

/**
  * 函    数：直流电机设置PWM
  * 参    数：PWM 要设置的PWM值，范围：-100~100（负数为反转），超出范围时自动限幅
  * 返 回 值：无
  * 注意事项：先对 -100~100 限幅，再按原程序的符号逻辑设置方向脚与 CCR1。
  *           可在定时器中断中调用（HAL_GPIO_WritePin 与 __HAL_TIM_SET_COMPARE 均
  *           不使用锁，操作是原子的）。
  */
void Motor_SetPWM(int8_t PWM)
{
	/* 先限幅，避免超出 -100~100 的取值传入底层（尤其是 -128 取反溢出） */
	if (PWM > 100)
	{
		PWM = 100;
	}
	else if (PWM < -100)
	{
		PWM = -100;
	}

	if (PWM >= 0)							/* 如果设置正转的PWM（含 0） */
	{
		HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);	/* AIN1（PB12）置低电平 */
		HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);		/* AIN2（PB13）置高电平 */
		PWM_SetCompare1((uint16_t)PWM);									/* 设置PWM占空比 */
	}
	else									/* 否则，即设置反转的速度值 */
	{
		HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);		/* AIN1（PB12）置高电平 */
		HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);	/* AIN2（PB13）置低电平 */
		PWM_SetCompare1((uint16_t)(-PWM));								/* 设置PWM占空比（取绝对值） */
	}

	/* 记录限幅并转换为方向脚+CCR 后真正施加的有符号指令，供遥测同帧采集。 */
	s_appliedPwm = PWM;
}

/**
  * 函    数：直流电机安全停止（新增）
  * 参    数：无
  * 返 回 值：无
  * 注意事项：先撤掉 PWM（CCR1=0），再把 AIN1、AIN2 同时拉低，实现滑行停机。
  *           与 Motor_SetPWM(0) 的区别见文件头说明。
  */
void Motor_Stop(void)
{
	/* 先撤掉 PWM 输出，避免方向脚切换过程中出现短暂驱动 */
	PWM_SetCompare1(0U);

	/* 两个方向脚同时拉低：H 桥上管全部关断，电机自由滑行 */
	HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

	/* 滑行停机时实际驱动为 0；遥测记录 0 而不是上一拍 PID 输出。 */
	s_appliedPwm = 0;
}

/**
  * 函    数：获取实际施加的有符号 PWM
  * 参    数：无
  * 返 回 值：最近一次 Motor_SetPWM() 限幅后的值，或 Motor_Stop() 后的 0
  * 说    明：读取一个 volatile 字节，可在 1ms 中断/主循环中安全调用；不访问硬件，
  *           不会阻塞。供 Telemetry 在控制更新结束后记录实际控制输入。
  */
int16_t Motor_GetAppliedPWM(void)
{
	return (int16_t)s_appliedPwm;
}
