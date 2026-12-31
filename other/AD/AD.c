#include "main.h"
#include "adc.h"
#include "AD.h"
#include "Critical.h"

#include <stddef.h>

/*
 * -----------------------------------------------------------------------------
 * 角度传感器 ADC1（PB0 / ADC1_IN8）HAL 驱动
 * -----------------------------------------------------------------------------
 * 原标准库程序：
 *   AD_GetValue() 软件触发一次转换后 while(EOC == RESET) 无限等待。
 * 本移植：
 *   1. 仍由 TIM1 每 1ms 在中断中触发一次单次转换，保持采样时序不变；
 *   2. 等待 EOC 改为有界循环，失败时立即返回 false 并由控制层安全停机；
 *   3. 特别没有在 ISR 内调用 HAL_ADC_PollForConversion()/HAL_ADC_Stop()：
 *      HAL 的超时判断依赖 HAL_GetTick()，而 TIM1 中断优先级高于 SysTick，
 *      在 TIM1 中断里 SysTick 无法递增，HAL 超时可能永远不成立，反而把
 *      1ms 控制中断卡死。这里直接轮询 EOC 标志并用固定循环次数限制上限。
 *   4. 读取成功后手动把 HAL 句柄状态恢复为 READY，使下一次 HAL_ADC_Start()
 *      可以继续使用；整个 ADC1 访问由短临界区保护（中断内可嵌套调用）。
 *
 * 限制：AD_GetValueChecked()/AD_GetValue() 只应由 TIM1 控制任务调用；
 *       若从主循环调用，临界区会短暂屏蔽 TIM1 中断（正常约 6us）。
 */

/* 55.5 采样周期 + 12.5 转换周期 = 68 个 ADCCLK，12MHz 下约 5.67us。
 * 72MHz CPU 下 1000 次轮询循环远大于转换所需时间，同时保证最坏耗时有界。 */
#define AD_CONVERSION_POLL_LIMIT        1000U

static volatile bool     s_adcReady = false;
static volatile bool     s_hasLastValue = false;
static volatile uint32_t s_errorCount = 0U;
static volatile uint16_t s_lastValue = 0U;

static void AD_RecordError(void)
{
    if (s_errorCount < UINT32_MAX)
    {
        s_errorCount++;
    }
}

/**
  * 函    数：AD初始化（用于角度传感器）
  * 参    数：无
  * 返 回 值：无
  * 说    明：ADC1 的时钟/通道/采样时间已由 MX_ADC1_Init() 配置。
  *           这里执行校准并试采一次；校准失败时保持未就绪，系统不会允许启动。
  */
void AD_Init(void)
{
    uint32_t primask;
    HAL_StatusTypeDef calibStatus;
    uint16_t testSample = 0U;

    primask = Critical_Enter();
    s_adcReady = false;
    s_hasLastValue = false;
    s_lastValue = 0U;
    s_errorCount = 0U;
    Critical_Exit(primask);

    /* 校准函数内部会保证 ADC 上电并完成校准；此时 TIM1 尚未启动。 */
    calibStatus = HAL_ADCEx_Calibration_Start(&hadc1);
    if (calibStatus != HAL_OK)
    {
        AD_RecordError();
        return;
    }

    primask = Critical_Enter();
    s_adcReady = true;
    Critical_Exit(primask);

    /* 校准后试采一次，尽早发现通道/时钟/引脚配置问题；失败不阻止后续重试。 */
    (void)AD_GetValueChecked(&testSample);
}

/**
  * 函    数：获取 AD 转换的值（带状态检查）
  * 参    数：value 非空时写入本次有效采样值
  * 返 回 值：true 成功；false 尚未校准/超时/外设异常
  */
bool AD_GetValueChecked(uint16_t *value)
{
    uint32_t primask;
    bool success = false;
    uint32_t pollCount;
    uint16_t sample = 0U;

    if (value == NULL)
    {
        return false;
    }

    primask = Critical_Enter();

    if (!s_adcReady)
    {
        AD_RecordError();
        Critical_Exit(primask);
        return false;
    }

    /* 若 ADC 在运行中被意外掉电，直接失败，避免 HAL_ADC_Start 内部等待 SysTick。 */
    if ((hadc1.Instance->CR2 & ADC_CR2_ADON) == 0U)
    {
        AD_RecordError();
        Critical_Exit(primask);
        return false;
    }

    if (HAL_ADC_Start(&hadc1) == HAL_OK)
    {
        pollCount = AD_CONVERSION_POLL_LIMIT;
        while ((__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC) == RESET) && (pollCount > 0U))
        {
            pollCount--;
        }

        if (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_EOC) != RESET)
        {
            sample = (uint16_t)HAL_ADC_GetValue(&hadc1);

            /* 读 DR 已清 EOC；与 HAL_ADC_PollForConversion 完成后的清理保持一致。 */
            __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_STRT | ADC_FLAG_EOC);
            hadc1.State = HAL_ADC_STATE_READY;

            s_lastValue = sample;
            s_hasLastValue = true;
            *value = sample;
            success = true;
        }
        else
        {
            /* 超时：不调用依赖 SysTick 的 HAL_ADC_Stop，仅复位软件状态，下一拍重试。 */
            __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_STRT | ADC_FLAG_EOC);
            hadc1.State = HAL_ADC_STATE_READY;
            AD_RecordError();
        }
    }
    else
    {
        /* 启动失败（理论上只有句柄被占用才会发生），同样只恢复软件状态。 */
        hadc1.State = HAL_ADC_STATE_READY;
        AD_RecordError();
    }

    Critical_Exit(primask);
    return success;
}

/**
  * 函    数：获取 AD 转换的值（兼容原始无状态签名）
  * 参    数：无
  * 返 回 值：最近一次有效 AD 值，范围 0~4095；尚未成功采样时返回 0
  * 说    明：控制层必须使用 AD_GetValueChecked() 判断采样是否有效，
  *           不要仅凭本函数的返回值判断“本次采样成功”。
  */
uint16_t AD_GetValue(void)
{
    uint16_t value = 0U;
    uint32_t primask;

    primask = Critical_Enter();
    if (s_hasLastValue)
    {
        value = s_lastValue;
    }
    Critical_Exit(primask);

    return value;
}

bool AD_IsReady(void)
{
    return s_adcReady;
}

uint32_t AD_GetErrorCount(void)
{
    uint32_t count;
    uint32_t primask;

    primask = Critical_Enter();
    count = s_errorCount;
    Critical_Exit(primask);

    return count;
}
