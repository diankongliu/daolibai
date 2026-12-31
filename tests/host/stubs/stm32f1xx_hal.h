#ifndef TEST_STUB_STM32F1XX_HAL_H
#define TEST_STUB_STM32F1XX_HAL_H

/*
 * 主机端单元测试使用的最小 HAL 替身。
 * - 提供 Critical.h 所需的 PRIMASK 内建函数；主机测试为单线程，不模拟真实中断抢占，
 *   状态机时序由 Pendulum_Update1ms 的显式调用验证。
 * - 提供遥测测试所需的 UART IT 发送类型/常量；不实现真实 USART 寄存器。
 *   具体 HAL_UART_Transmit_IT() 桩在 tests/host/test_telemetry.c 中实现。
 */
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    HAL_OK = 0x00U,
    HAL_ERROR = 0x01U,
    HAL_BUSY = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

#define HAL_UART_STATE_READY   0x20U
#define HAL_UART_STATE_BUSY_TX 0x21U

typedef struct
{
    uint32_t dummy;
} USART_TypeDef;

#define USART1 ((USART_TypeDef *)0x40013800U)

typedef struct
{
    USART_TypeDef *Instance;
    uint32_t gState;
} UART_HandleTypeDef;

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *huart,
                                       const uint8_t *pData,
                                       uint16_t Size);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);

static inline uint32_t __get_PRIMASK(void)
{
    return 0U;
}

static inline void __disable_irq(void)
{
}

static inline void __set_PRIMASK(uint32_t primask)
{
    (void)primask;
}

#endif
