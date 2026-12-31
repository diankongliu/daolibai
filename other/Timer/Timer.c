#include "main.h"
#include "tim.h"
#include "Timer.h"
#include "Pendulum.h"
#include "State.h"
#include "Telemetry.h"

/**
  * 函    数：定时中断初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：TIM1 时基与 NVIC 优先级由 CubeMX 生成的 MX_TIM1_Init() 配置。
  *           这里只清更新标志、复位计数器并使能更新中断。
  */
void Timer_Init(void)
{
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);

    if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
    {
        /* 定时中断未启动即视为系统初始化失败，保持电机停止并停在错误处理。 */
        Error_Handler();
    }
}

/**
  * 函    数：HAL 定时器更新/溢出回调
  * 参    数：htim 触发回调的定时器句柄
  * 返 回 值：无
  * 说    明：CubeMX 生成的 TIM1_UP_IRQHandler -> HAL_TIM_IRQHandler() 会调用本回调。
  *           中断链只执行 1ms 控制任务，不做 OLED 刷新和串口发送。
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim1)
    {
        /* 先执行原有控制，再采集状态：不改变 5ms/50ms 控制节奏与运算顺序。 */
        Pendulum_Update1ms();
        State_Update1ms();
        /* 最后按 5ms 节拍采集遥测；只入队内存，不做串口发送/阻塞等待。 */
        Telemetry_Task1ms();
    }
}
