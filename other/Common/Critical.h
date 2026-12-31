#ifndef __CRITICAL_H
#define __CRITICAL_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

/*
 * 极短临界区辅助函数。
 * 保存并恢复 PRIMASK，既能用于主循环，也能在中断上下文里调用，
 * 不会因为嵌套调用而意外提前重新开中断。
 */
static inline uint32_t Critical_Enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void Critical_Exit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

#endif
