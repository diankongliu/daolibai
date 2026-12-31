/**
  * @file    Serial.c
  * @brief   串口调试驱动（HAL 移植版；第三阶段保留但不启用，USART1 由 Telemetry 独占发送）
  *
  * 硬件与 CubeMX 配置：
  *   - USART1：PA9(TX)/PA10(RX)，第三阶段由 MX_USART1_UART_Init() 配为 230400 8N1；
  *     遥测发送由 other/Telemetry 非阻塞接管；本模块的阻塞发送不得与遥测混用；
  *   - USART1 全局中断由 CubeMX 配置，stm32f1xx_it.c 中的 USART1_IRQHandler 调用
  *     HAL_UART_IRQHandler(&huart1)；本文件不定义 USART1_IRQHandler，避免重复定义；
  *   - 本模块不重复开启时钟、配置 GPIO/USART/NVIC。
  *
  * 接收机制：
  *   - Serial_Init() 启动 HAL_UART_Receive_IT(&huart1, &RxByte, 1) 单字节中断接收；
  *   - HAL_UART_RxCpltCallback() 只处理 huart1：保存字节到 Serial_RxData、置位
  *     volatile 标志 Serial_RxFlag，并重新 arm 下一次单字节接收；
  *   - HAL_UART_ErrorCallback() 只处理 huart1：清除错误标志、清 ErrorCode 并重新 arm；
  *   - 主循环通过 Serial_GetRxFlag()/Serial_GetRxData() 读取共享变量，读取/清零用
  *     Critical 临界区保护。
  *
  * 发送机制：
  *   - Serial_SendByte() 使用 HAL_UART_Transmit(&huart1, &Byte, 1, 100) 阻塞发送一个
  *     字节，超时 100ms；发送函数均为阻塞调用，禁止在中断中调用；
  *   - 未实现任何新的上位机协议，未使用 FreeRTOS。
  *
  * GCC printf 重定向：
  *   - 实现 __io_putchar() 调用 Serial_SendByte()；syscalls.c 中的 weak _write 会逐字节
  *     调用它。本文件不定义 _write，也不使用 Keil 的 fputc 重定向。
  */
#include "Serial.h"
#include "main.h"
#include "usart.h"
#include "../Common/Critical.h"
#include <stdio.h>
#include <stdarg.h>

/* 串口接收共享变量：中断回调写、主循环通过带 Critical 保护的接口读 */
volatile uint8_t Serial_RxData = 0;		/* 最近一次接收到的字节 */
volatile uint8_t Serial_RxFlag = 0;		/* 接收完成标志：1=有新数据，读取后自动清零 */

/* HAL 单字节中断接收缓冲区：仅 HAL 接收中断/RxCplt 回调访问 */
static uint8_t RxByte = 0;

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：USART1 的时钟、GPIO、230400 8N1、NVIC 中断均已在 MX_USART1_UART_Init()
  *           / MX_GPIO_Init() 中配置完成，本函数只启动单字节中断接收。
  */
void Serial_Init(void)
{
	/* 仅启动接收中断：每收到 1 字节进入 HAL_UART_RxCpltCallback 并自动重新 arm */
	(void)HAL_UART_Receive_IT(&huart1, &RxByte, 1U);
}

/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  * 注意事项：使用 HAL_UART_Transmit 阻塞发送，超时 100ms；禁止在中断中调用。
  */
void Serial_SendByte(uint8_t Byte)
{
	/* 阻塞发送 1 字节，单字节超时 100ms */
	(void)HAL_UART_Transmit(&huart1, &Byte, 1U, 100U);
}

/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  * 注意事项：逐字节调用 Serial_SendByte（每字节独立 100ms 超时），阻塞发送。
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		/* 遍历数组 */
	{
		Serial_SendByte(Array[i]);		/* 依次调用Serial_SendByte发送每个字节数据 */
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  * 注意事项：逐字节阻塞发送，遇到字符串结束符 '\0' 停止；索引改为 uint16_t，
  *           避免原程序 uint8_t 索引在超过 255 字节时回绕（正常短字符串行为不变）。
  */
void Serial_SendString(char *String)
{
	uint16_t i;
	for (i = 0; String[i] != '\0'; i ++)	/* 遍历字符数组，遇到结束符停止 */
	{
		Serial_SendByte((uint8_t)String[i]);	/* 依次调用Serial_SendByte发送每个字节 */
	}
}

/**
  * 函    数：次方函数（内部使用，保留原名称与原型）
  * 参    数：X 底数，Y 指数
  * 返 回 值：返回值等于X的Y次方（uint32_t 范围）
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;	/* 设置结果初值为1 */
	while (Y --)			/* 执行Y次 */
	{
		Result *= X;		/* 将X累乘到结果 */
	}
	return Result;
}

/**
  * 函    数：串口发送数字
  * 参    数：Number 要发送的数字，范围：0~4294967295
  * 参    数：Length 要发送数字的长度，范围：0~10
  * 返 回 值：无
  * 注意事项：固定长度逐位发送，保留前导零；Length 超出 0~10 时与原程序一样不保证结果。
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)		/* 根据数字长度遍历数字的每一位 */
	{
		/* 依次调用Serial_SendByte发送每位数字 */
		Serial_SendByte((uint8_t)(Number / Serial_Pow(10U, (uint32_t)(Length - i - 1U)) % 10U + '0'));
	}
}

/**
  * 函    数：GCC printf 重定向底层接口
  * 参    数：ch 要输出的字符
  * 返 回 值：返回原字符
  * 注意事项：syscalls.c 中的 weak _write() 会逐字节调用本函数；本函数调用
  *           Serial_SendByte()（阻塞发送），因此不能在中断中调用 printf。
  *           不重复定义 _write。
  */
int __io_putchar(int ch)
{
	Serial_SendByte((uint8_t)ch);		/* 将 printf 的底层输出重定向到串口发送字节函数 */
	return ch;
}

/**
  * 函    数：自己封装的printf函数
  * 参    数：format 格式化字符串
  * 参    数：... 可变的参数列表
  * 返 回 值：无
  * 注意事项：
  *   1. 使用 vsnprintf 写入 char[100]，缓冲区大小 100 固定；输出超过 99 字节时
  *      安全截断，不会越界（原程序用 vsprintf 有溢出风险）；
  *   2. vsnprintf 在 size>0 时保证写入终止符，函数内再补一次 String[99]='\0' 兜底；
  *   3. 格式化失败（返回值 <0）时内容不确定，清空缓冲区后不发送；
  *   4. 截断时只发送缓冲区中已终止的部分，不会读取缓冲区外的数据。
  */
void Serial_Printf(char *format, ...)
{
	char String[100];			/* 定义字符数组 */
	va_list arg;				/* 定义可变参数列表数据类型的变量arg */
	int Length;

	/* 先初始化终止符，保证任何路径下缓冲区都是合法字符串 */
	String[0] = '\0';
	String[sizeof(String) - 1U] = '\0';

	va_start(arg, format);		/* 从format开始，接收参数列表到arg变量 */
	Length = vsnprintf(String, sizeof(String), format, arg);	/* 安全格式化，最多写入99字符+终止符 */
	va_end(arg);				/* 结束变量arg */

	/* vsnprintf 在 size>0 时已保证终止；这里再兜底一次，防止库实现差异 */
	String[sizeof(String) - 1U] = '\0';

	/* 返回值为负表示编码/格式化错误，此时缓冲区内容不确定，补空串避免误发 */
	if (Length < 0)
	{
		String[0] = '\0';
	}

	/* 发送缓冲区中的完整字符串；截断时 Length >= 100，内容已安全终止于 String[99] */
	if (String[0] != '\0')
	{
		Serial_SendString(String);	/* 串口发送字符数组（字符串） */
	}
}

/**
  * 函    数：获取串口接收标志位
  * 参    数：无
  * 返 回 值：串口接收标志位，范围：0~1；接收到数据后标志位置1，读取后自动清零
  * 注意事项：读取与清零在同一个 Critical 临界区内完成，与接收回调中断互斥。
  *           与 Serial_GetRxData() 是两次独立调用，两者之间若恰好收到新字节，
  *           读到的是最新字节（该窗口与原程序一致，无法在保持原接口的前提下消除）。
  */
uint8_t Serial_GetRxFlag(void)
{
	uint8_t Flag = 0;
	uint32_t primask = Critical_Enter();

	if (Serial_RxFlag == 1U)	/* 如果标志位为1 */
	{
		Serial_RxFlag = 0;
		Flag = 1;				/* 返回1，并自动清零标志位 */
	}

	Critical_Exit(primask);
	return Flag;				/* 如果标志位为0，则返回0 */
}

/**
  * 函    数：获取串口接收的数据
  * 参    数：无
  * 返 回 值：接收的数据，范围：0~255
  * 注意事项：在 Critical 临界区内读取共享变量，避免读到中断更新过程中的值。
  */
uint8_t Serial_GetRxData(void)
{
	uint8_t Data;
	uint32_t primask = Critical_Enter();

	Data = Serial_RxData;		/* 返回接收的数据变量 */

	Critical_Exit(primask);
	return Data;
}

/**
  * 函    数：串口接收完成回调（HAL 单字节中断接收）
  * 参    数：huart 触发回调的串口句柄
  * 返 回 值：无
  * 注意事项：只处理 huart1。先保存字节再置标志，保证主循环看到标志时数据已更新；
  *           随后重新 arm 一次单字节接收以持续接收后续数据。本函数在 USART1 中断
  *           上下文中执行，不做阻塞操作。
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if ((huart != NULL) && (huart->Instance == USART1))		/* 只处理 USART1 */
	{
		Serial_RxData = RxByte;			/* 保存本次接收到的字节 */
		Serial_RxFlag = 1U;				/* 置接收标志位变量为1 */
		(void)HAL_UART_Receive_IT(&huart1, &RxByte, 1U);	/* 重新启动下一字节中断接收 */
	}
}

/**
  * 函    数：串口错误回调
  * 参    数：huart 触发回调的串口句柄
  * 返 回 值：无
  * 注意事项：只处理 huart1。发生帧错误/噪声/奇偶/溢出（ORE）等错误时：
  *           1. 通过读 SR 再读 DR 清除 PE/FE/NE/ORE 错误标志；
  *           2. 清除 HAL 的 ErrorCode；
  *           3. 重新 arm 单字节中断接收，使接收自动恢复。
  *           对 ORE 等阻塞性错误，HAL 在调用本回调前已把 RxState 复位为 READY，
  *           因此这里可以重新启动接收；若原接收仍在进行，HAL_UART_Receive_IT 会
  *           返回 HAL_BUSY，可安全忽略，原接收不受影响。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if ((huart != NULL) && (huart->Instance == USART1))		/* 只处理 USART1 */
	{
		/* 读 SR 再读 DR，清除 PE/FE/NE/ORE 等错误标志 */
		__HAL_UART_CLEAR_PEFLAG(huart);
		huart->ErrorCode = HAL_UART_ERROR_NONE;

		/* 重新启动下一字节中断接收，从错误中恢复 */
		(void)HAL_UART_Receive_IT(&huart1, &RxByte, 1U);
	}
}
