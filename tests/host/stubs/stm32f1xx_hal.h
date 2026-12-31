#ifndef TEST_STUB_STM32F1XX_HAL_H
#define TEST_STUB_STM32F1XX_HAL_H

/*
 * 主机端单元测试使用的最小 HAL 替身。
 * 只提供 Critical.h 所需的 PRIMASK 内建函数；主机测试为单线程，
 * 不模拟真实中断抢占，状态机时序由 Pendulum_Update1ms 的显式调用验证。
 */
#include <stdint.h>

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
