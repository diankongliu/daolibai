#include "main.h"
#include "tim.h"
#include "Encoder.h"

/*
 * 上一次读取到的 TIM3 计数器值。
 * Encoder_Get() 只在 TIM1 控制中断中调用，不存在主循环并发访问。
 */
static uint16_t s_previousCounter = 0U;

/**
  * 函    数：编码器初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：TIM3 的编码器模式/滤波/极性已由 MX_TIM3_Init() 配置；
  *           这里清零计数器并启动编码器接口，不重复初始化外设。
  */
void Encoder_Init(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    s_previousCounter = 0U;
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
        /* 编码器接口未启动时外环无法获得位置反馈，按初始化失败处理并保持停机。 */
        Error_Handler();
    }
}

/**
  * 函    数：获取编码器的增量值
  * 参    数：无
  * 返 回 值：自上次调用此函数后，编码器的有符号增量值
  * 说    明：利用 16 位无符号减法自动处理计数器回绕：
  *           (int16_t)(now - previous) 即两次采样间的最短有符号差值。
  *           相比原程序“读 CNT 后立刻写 0”，不会在读取与清零的窗口内
  *           丢失编码器脉冲；计数方向和接口语义保持不变。
  */
int16_t Encoder_Get(void)
{
    uint16_t current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    int16_t delta = (int16_t)(current - s_previousCounter);

    s_previousCounter = current;
    return delta;
}
