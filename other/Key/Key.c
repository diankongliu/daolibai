/**
  * @file    Key.c
  * @brief   非阻塞按键扫描驱动（HAL 移植版，基于 1ms 定时节拍）
  *
  * 硬件连接（CubeMX 引脚标签，均为上拉输入、低电平有效）：
  *   K1 -> PB10，K2 -> PB11，K3 -> PA11，K4 -> PA12。
  *   GPIO 与时钟已由 MX_GPIO_Init() 配置，本模块不重复配置。
  *
  * 扫描机制（与原程序一致）：
  *   - Key_Tick() 必须在 TIM1 的 1ms 更新中断中调用；
  *   - 每 20ms 采样一次 Key_GetState()，比较本次/上次状态；
  *   - 仅在“松手瞬间”（本次状态为 0、上次状态非 0）把上次键码写入 Key_Num；
  *   - Key_Num 在运行期仅由 Key_Tick()（TIM1 1ms 中断上下文）写入；主循环用
  *     Key_GetNum() 读取并清零；Key_Init() 只在初始化阶段复位一次。
  *
  * 并发保护：
  *   - Key_Num 声明为 volatile，防止编译器把主循环中的读取优化成缓存值；
  *   - Key_GetNum() 的“读取 + 清零”在同一临界区内完成（Critical_Enter/Exit），
  *     避免在读取与清零之间被中断写入而丢失键码；
  *   - Key_Init() 清内部状态时同样使用临界区，避免与中断竞争；
  *   - 不要在中断中调用 Key_GetNum()，也不要在其它地方直接写 Key_Num。
  */
#include "Key.h"
#include "main.h"
#include "../Common/Critical.h"

/* 全局按键键码：运行期由 Key_Tick() 写、Key_GetNum() 读后清零；Key_Init() 初始化时复位 */
volatile uint8_t Key_Num = 0;

/* 内部扫描状态：仅 Key_Tick() 访问；Key_Init() 负责复位 */
static uint8_t Key_Count = 0;		/* 1ms 节拍分频计数，20 次即 20ms */
static uint8_t Key_CurrState = 0;	/* 本次采样得到的键码 */
static uint8_t Key_PrevState = 0;	/* 上次采样得到的键码 */

/**
  * 函    数：按键初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：K1~K4 已在 MX_GPIO_Init() 中配置为上拉输入，本函数只清内部状态
  *           （分频计数、本次/上次键码、全局键码），不重复配置 GPIO/时钟。
  *           Key_Num 在运行期仅由 Key_Tick() 写，此处为初始化阶段的一次性复位。
  */
void Key_Init(void)
{
	uint32_t primask = Critical_Enter();

	Key_Count = 0;
	Key_CurrState = 0;
	Key_PrevState = 0;
	Key_Num = 0;

	Critical_Exit(primask);
}

/**
  * 函    数：获取全局变量定义的按键键码
  * 参    数：无
  * 返 回 值：按键键码（1~4），没有新的按键事件时返回 0；读取后自动清零
  * 注意事项：读取和清零在同一个临界区内完成；只能在主循环等非中断上下文调用。
  */
uint8_t Key_GetNum(void)
{
	uint8_t Temp = 0;			/* 定义一个临时变量用于中转 */
	uint32_t primask = Critical_Enter();

	if (Key_Num != 0)			/* 如果全局变量的键码不为0 */
	{
		/* 实现读取键码并读后清零的效果，整个过程不被中断打断 */
		Temp = Key_Num;			/* 先把键码存入临时变量 */
		Key_Num = 0;			/* 键码清零 */
	}

	Critical_Exit(primask);
	return Temp;				/* 没有新键码时 Temp 为 0 */
}

/**
  * 函    数：获取按键状态
  * 参    数：无
  * 返 回 值：有按键按下，直接返回键码（非阻塞），没有按键按下返回 0
  * 注意事项：低电平有效；优先级保持原程序顺序 K1 > K2 > K3 > K4。
  */
uint8_t Key_GetState(void)
{
	if (HAL_GPIO_ReadPin(K1_GPIO_Port, K1_Pin) == GPIO_PIN_RESET)	/* K1（PB10）为低电平 */
	{
		return 1;		/* 直接返回键码1 */
	}
	if (HAL_GPIO_ReadPin(K2_GPIO_Port, K2_Pin) == GPIO_PIN_RESET)	/* K2（PB11）为低电平 */
	{
		return 2;		/* 直接返回键码2 */
	}
	if (HAL_GPIO_ReadPin(K3_GPIO_Port, K3_Pin) == GPIO_PIN_RESET)	/* K3（PA11）为低电平 */
	{
		return 3;		/* 直接返回键码3 */
	}
	if (HAL_GPIO_ReadPin(K4_GPIO_Port, K4_Pin) == GPIO_PIN_RESET)	/* K4（PA12）为低电平 */
	{
		return 4;		/* 直接返回键码4 */
	}
	return 0;			/* 没有按键按下，默认返回0 */
}

/**
  * 函    数：用于驱动按键模块运行的按键节拍函数
  * 参    数：无
  * 返 回 值：无
  * 注意事项：必须在 TIM1 的 1ms 更新中断中每 1ms 调用一次；本函数每 20ms
  *           采样一次按键，并在松手瞬间记录上次键码到 Key_Num。
  */
void Key_Tick(void)
{
	Key_Count++;			/* 计次自增 */
	if (Key_Count >= 20U)	/* 计次 20 次，即每 20ms 进入一次 */
	{
		Key_Count = 0;		/* 计次清零，便于下次计次 */

		/* 获取按键的本次状态和上次状态 */
		Key_PrevState = Key_CurrState;		/* 获取上次状态 */
		Key_CurrState = Key_GetState();		/* 获取本次状态 */

		/* 本次键码为 0 且上次键码不为 0，即检测到按键松手瞬间 */
		if (Key_CurrState == 0 && Key_PrevState != 0)
		{
			/* 将上次状态的键码写入全局变量；主循环通过 Key_GetNum() 读取 */
			Key_Num = Key_PrevState;
		}
	}
}
