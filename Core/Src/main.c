/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "AD.h"
#include "Encoder.h"
#include "Key.h"
#include "LED.h"
#include "Motor.h"
#include "OLED.h"
#include "Pendulum.h"
#include "Pendulum_Config.h"
#include "RP.h"
#include "State.h"
#include "Telemetry.h"
#include "Timer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t KeyNum;      /* 主循环读取的按键键码 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /*
   * CubeMX 已完成 GPIO/ADC/TIM/USART 的底层初始化，下面按原始工程顺序启动
   * 各模块：
   *   1) OLED/LED/Key/RP 初始化；
   *   2) Motor 启动 20kHz PWM 并进入安全停止；
   *   3) Encoder 启动 TIM3 编码器接口；
   *   4) AD 校准角度传感器；
   *   5) Pendulum 清空控制状态并保持停机；
   *   6) State 初始化四维状态估计；
   *   7) Telemetry 初始化 230400 8N1 单向遥测发送（不启用 USART1 接收中断）；
   *   8) 最后启动 TIM1 1ms 中断，避免初始化阶段误触发控制。
   *   旧 Serial 调试模块保留在仓库中但不初始化，其阻塞发送不得与遥测混用。
   */
  OLED_Init();
  LED_Init();
  Key_Init();
  RP_Init();
  Motor_Init();
  Encoder_Init();
  AD_Init();
  Pendulum_Init();
  State_Init();
  Telemetry_Init();
  Timer_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /*
     * 非阻塞遥测发送泵：每轮主循环至少调用一次；启动第一块后，后续数据由
     * USART1 发送完成中断链式续发。TIM1 中断里只入队内存，不碰串口。
     */
    Telemetry_Process();

    /* K1=启动/停止，K2=位置目标 +408，K3=-408，K4=停机且竖直时受控恢复 State */
    KeyNum = Key_GetNum();
    if (KeyNum == 1U)
    {
      Pendulum_ToggleRun();
    }
    else if (KeyNum == 2U)
    {
      Pendulum_TargetPositionStep((int16_t)PENDULUM_POSITION_TARGET_STEP);
    }
    else if (KeyNum == 3U)
    {
      Pendulum_TargetPositionStep((int16_t)(-PENDULUM_POSITION_TARGET_STEP));
    }
    else if (KeyNum == 4U)
    {
      /*
       * K4 只做 State 的受控恢复：State_Reset() 内部再次校验
       * RunState==0、当前 ADC 有效且角度位于近竖直有效窗口；
       * 不满足时不解除锁存，也不会启动电机或改变 LED/RunState。
       */
      (void)State_Reset();
    }

    /*
     * 可选电位器调参接口：默认关闭（见 Pendulum_Config.h）。
     * 原程序对应代码为注释状态；打开后才会读取 ADC2（RP1~RP4）。
     */
#if PENDULUM_RP_TUNE_ANGLE_LOOP
    Pendulum_SetAngleTunings(RP_GetValue(1U) / 4095.0f,
                             RP_GetValue(2U) / 4095.0f,
                             RP_GetValue(3U) / 4095.0f);
#elif PENDULUM_RP_TUNE_POSITION_LOOP
    Pendulum_SetPositionTunings(RP_GetValue(1U) / 4095.0f,
                                RP_GetValue(2U) / 4095.0f,
                                RP_GetValue(3U) / 4095.0f * 9.0f);
#endif

    /* 主循环只读一致快照；OLED 刷新和串口发送都在主循环，不进入 1ms 中断 */
    {
      Pendulum_Snapshot_t snapshot;
      Pendulum_GetSnapshot(&snapshot);

      OLED_Printf(0, 0, OLED_6X8, "Angle");
      OLED_Printf(0, 12, OLED_6X8, "Kp:%05.3f", snapshot.angleKp);
      OLED_Printf(0, 20, OLED_6X8, "Ki:%05.3f", snapshot.angleKi);
      OLED_Printf(0, 28, OLED_6X8, "Kd:%05.3f", snapshot.angleKd);
      OLED_Printf(0, 40, OLED_6X8, "Tar:%04.0f", snapshot.angleTarget);
      OLED_Printf(0, 48, OLED_6X8, "Act:%04d", (int)snapshot.angle);
      OLED_Printf(0, 56, OLED_6X8, "Out:%+04.0f", snapshot.angleOutput);

      OLED_Printf(64, 0, OLED_6X8, "Location");
      OLED_Printf(64, 12, OLED_6X8, "Kp:%05.3f", snapshot.positionKp);
      OLED_Printf(64, 20, OLED_6X8, "Ki:%05.3f", snapshot.positionKi);
      OLED_Printf(64, 28, OLED_6X8, "Kd:%05.3f", snapshot.positionKd);
      OLED_Printf(64, 40, OLED_6X8, "Tar:%+05.0f", snapshot.positionTarget);
      OLED_Printf(64, 48, OLED_6X8, "Act:%+05d", (int)snapshot.location);
      OLED_Printf(64, 56, OLED_6X8, "Out:%+04.0f", snapshot.positionOutput);

      OLED_Update();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* 初始化或运行错误时立即关闭中断并撤掉电机驱动，保持系统安全停止。 */
  __disable_irq();
  Motor_Stop();
  LED_OFF();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
