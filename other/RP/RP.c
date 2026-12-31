/**
  * @file    RP.c
  * @brief   电位器旋钮 ADC 采样驱动（HAL 移植版，ADC2）
  *
  * 硬件与 CubeMX 配置：
  *   - ADC2 由 MX_ADC2_Init() 配置：ADCCLK = PCLK2/6 = 12MHz，PA2~PA5 为模拟输入，
  *     规则组单次转换、软件触发、右对齐、NbrOfConversion=1；
  *   - 本模块不重复开启 ADC/GPIO 时钟，也不重复调用 HAL_ADC_Init()。
  *
  * 使用约束：
  *   - RP_Init() 只做 ADC2 校准（HAL_ADCEx_Calibration_Start），校准失败时记录“未就绪”，
  *     RP_GetValue() 会直接返回 0；
  *   - RP_GetValue() 内部使用带 10ms 超时的轮询等待转换完成，属于阻塞函数，只允许
  *     在主循环的可选调参路径中调用，不得在中断中调用；
  *   - 默认工程不启用 RP 调参（原 main.c 中相关代码为注释状态）。
  */
#include "RP.h"
#include "main.h"
#include "adc.h"

/* ADC2 校准就绪标志：1=就绪，0=未就绪（由 RP_Init 记录） */
static uint8_t RP_Ready = 0;

/**
  * 函    数：电位器旋钮初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：ADC2 的时钟、GPIO、工作模式已由 MX_ADC2_Init() 配置，本函数只调用
  *           HAL_ADCEx_Calibration_Start(&hadc2) 做校准；校准失败则记录未就绪，
  *           RP_GetValue() 将返回 0，不会在未知状态下启动转换。
  */
void RP_Init(void)
{
	/* 只做校准：ADC2 硬件配置由 CubeMX 生成的 MX_ADC2_Init() 完成 */
	if (HAL_ADCEx_Calibration_Start(&hadc2) == HAL_OK)
	{
		RP_Ready = 1;
	}
	else
	{
		RP_Ready = 0;
	}
}

/**
  * 函    数：查询 ADC2 是否就绪（新增诊断接口）
  * 参    数：无
  * 返 回 值：1=校准成功、可采样；0=校准失败或尚未初始化
  */
uint8_t RP_IsReady(void)
{
	return RP_Ready;
}

/**
  * 函    数：获取电位器旋钮的AD值
  * 参    数：n 指定电位器旋钮，范围：1~4，分别表示 RP1、RP2、RP3、RP4
  * 返 回 值：AD转换的值，范围：0~4095；通道号非法、未就绪、配置/启动失败或
  *           转换超时（10ms）时返回 0
  * 注意事项：
  *   1. n=1..4 映射 ADC 通道 2..5（PA2..PA5），每次调用都重新配置规则组
  *      Rank1、采样时间 55.5 周期，确保切换通道后配置生效；
  *   2. 每次 HAL_ADC_ConfigChannel 后调用 HAL_ADC_Start、HAL_ADC_PollForConversion
  *      （超时 10ms）、HAL_ADC_GetValue；
  *   3. 无论成功还是失败都会调用 HAL_ADC_Stop，把 ADC 状态恢复到 READY，保证
  *      异常后下一次调用仍可重新 Start；失败时统一返回 0；
  *   4. 阻塞式轮询，只能在主循环调用，不能在中断中调用。
  */
uint16_t RP_GetValue(uint8_t n)
{
	uint32_t Channel;
	ADC_ChannelConfTypeDef sConfig = {0};
	uint16_t Value = 0;

	/* 校准失败（未就绪）时不启动转换，直接返回 0 */
	if (RP_Ready == 0)
	{
		return 0;
	}

	/* 旋钮编号映射到 ADC2 通道 2~5（PA2~PA5） */
	switch (n)
	{
		case 1: Channel = ADC_CHANNEL_2; break;	/* RP1 -> PA2 */
		case 2: Channel = ADC_CHANNEL_3; break;	/* RP2 -> PA3 */
		case 3: Channel = ADC_CHANNEL_4; break;	/* RP3 -> PA4 */
		case 4: Channel = ADC_CHANNEL_5; break;	/* RP4 -> PA5 */
		default:
			return 0;							/* 非法通道号，不启动转换 */
	}

	/* 每次转换都重新配置规则组：Rank1、55.5 周期采样、对应通道 */
	sConfig.Channel = Channel;
	sConfig.Rank = ADC_REGULAR_RANK_1;
	sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;

	if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
	{
		(void)HAL_ADC_Stop(&hadc2);				/* 配置失败也确保 ADC 回到可恢复状态 */
		return 0;
	}

	/* 软件启动一次转换 */
	if (HAL_ADC_Start(&hadc2) != HAL_OK)
	{
		(void)HAL_ADC_Stop(&hadc2);
		return 0;
	}

	/* 等待转换结束，最长阻塞 10ms；超时/出错则停止 ADC 并返回 0 */
	if (HAL_ADC_PollForConversion(&hadc2, 10U) != HAL_OK)
	{
		(void)HAL_ADC_Stop(&hadc2);
		return 0;
	}

	/* 读取规则组数据寄存器，得到 12 位 AD 值 */
	Value = (uint16_t)HAL_ADC_GetValue(&hadc2);

	/* 本次读取结束，停止 ADC 并清除 BUSY 状态，保证下一次调用可独立启动 */
	(void)HAL_ADC_Stop(&hadc2);

	return Value;
}
