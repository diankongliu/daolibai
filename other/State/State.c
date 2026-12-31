#include "State.h"
#include "Pendulum.h"
#include "Critical.h"

#include <math.h>
#include <stddef.h>

#if STATE_TIMING_PROFILE_ENABLE
#include "main.h"   /* DWT / CoreDebug 寄存器定义 */
#endif

/* 编译期配置一致性检查 */
#if (STATE_SAMPLE_PERIOD_MS != PENDULUM_CONTROL_PERIOD_MS)
#error "STATE_SAMPLE_PERIOD_MS must equal PENDULUM_CONTROL_PERIOD_MS (1ms control tick)"
#endif

/* 浮点配置项的编译期检查：TCC 0.9.27（仅在主机测试中使用）不支持
 * _Static_assert，因此仅对 GCC/Clang 等目标工具链启用。 */
#if !defined(__TINYC__)
_Static_assert(STATE_ALPHA_ADC_COUNTS_PER_RAD > 0.0f,
               "STATE_ALPHA_ADC_COUNTS_PER_RAD must be > 0");
_Static_assert(STATE_ALPHA_MAX_RATE_RAD_S > 0.0f,
               "STATE_ALPHA_MAX_RATE_RAD_S must be > 0");
_Static_assert(STATE_ALPHA_VALID_ENVELOPE_RAD >= 0.0f,
               "STATE_ALPHA_VALID_ENVELOPE_RAD must be >= 0");
_Static_assert(STATE_THETA_DOT_LPF_CUTOFF_HZ >= 0.0f,
               "STATE_THETA_DOT_LPF_CUTOFF_HZ must be >= 0");
_Static_assert(STATE_ALPHA_DOT_LPF_CUTOFF_HZ >= 0.0f,
               "STATE_ALPHA_DOT_LPF_CUTOFF_HZ must be >= 0");
#endif

/* 与标准库 math.h 无关的本地常量，避免依赖 M_PI 扩展。 */
#define STATE_TWO_PI_F      6.28318530717958647692f

/* ----------------------------- 内部状态 ----------------------------- */
static float    s_theta = 0.0f;
static float    s_thetaDot = 0.0f;
static float    s_alpha = 0.0f;
static float    s_alphaDot = 0.0f;

static uint32_t s_sampleCount = 0U;
static uint8_t  s_validMask = 0U;
static uint8_t  s_status = 0U;

static int32_t  s_thetaZeroCounts = STATE_THETA_ZERO_COUNTS;

/* 在 State_Init() 中根据配置预计算，避免在 1ms 中断中做除法/exp。 */
static float    s_thetaRadPerCount = 0.0f;  /* 含方向符号 */
static float    s_thetaDotScale = 0.0f;     /* 窗口平均增量计数 -> rad/s */
static float    s_alphaRadPerCount = 0.0f;  /* 含方向符号 */
static float    s_alphaMaxStepRad = 0.0f;   /* 单拍允许的最大 alpha 变化 */
static float    s_invDt = 1000.0f;
static float    s_thetaLpfAlpha = 1.0f;
static float    s_alphaLpfAlpha = 1.0f;

/* 横杆角速度：最近 W 个 1ms Speed 的滑动窗口 */
static int16_t  s_speedWindow[STATE_THETA_SPEED_WINDOW_MS];
static uint8_t  s_speedWindowIndex = 0U;
static uint8_t  s_speedWindowFill = 0U;
static int32_t  s_speedWindowSum = 0;
static bool     s_thetaDotFilterInit = false;
static bool     s_thetaLatched = false;

/* 摆杆角速度：首次差分初始化 + 异常间隙处理 + 盲区/跳变锁存 */
static float    s_alphaPrev = 0.0f;
static bool     s_alphaHasPrev = false;
static bool     s_alphaGap = false;
static uint8_t  s_alphaGapMisses = 0U;
static bool     s_alphaDotFilterInit = false;
static bool     s_alphaLatched = false;
static bool     s_alphaArmed = false;

#if STATE_TIMING_PROFILE_ENABLE
static uint32_t s_cyclesLast = 0U;
static uint32_t s_cyclesMax = 0U;
#endif

/* ----------------------------- 内部工具 ----------------------------- */

/* 一阶低通系数：y[n] = y[n-1] + a*(x[n]-y[n-1])，a = 1-exp(-2*pi*fc*dt)。 */
static float State_CalcLpfAlpha(float cutoffHz, float dt)
{
    float nyquist;

    if (cutoffHz <= 0.0f)
    {
        return 1.0f;    /* 截止频率为 0 视为关闭低通 */
    }

    nyquist = 0.5f / dt;
    if (cutoffHz >= nyquist)
    {
        return 1.0f;
    }

    /* 使用 double exp 计算一次系数（仅在 State_Init 中执行），得到更精确的
     * 一阶低通系数；运行期 1ms 中断内不做任何数学库调用。 */
    return (float)(1.0 - exp(-(double)STATE_TWO_PI_F * (double)cutoffHz * (double)dt));
}

static float State_ThetaFromCounts(int32_t location)
{
    int32_t counts = location - s_thetaZeroCounts;

#if STATE_THETA_WRAP_ENABLE
    {
        int32_t rev = (int32_t)STATE_ENCODER_COUNTS_PER_REV;
        int32_t lower = -(rev / 2);
        int32_t upper = (rev - 1) / 2;

        counts %= rev;
        if (counts > upper)
        {
            counts -= rev;
        }
        else if (counts < lower)
        {
            counts += rev;
        }
    }
#endif

    return (float)counts * s_thetaRadPerCount;
}

static bool State_IsAdcAtRail(uint16_t raw)
{
    uint16_t high = (uint16_t)(4095U - STATE_ALPHA_ADC_RAIL_GUARD);

    return (raw <= (uint16_t)STATE_ALPHA_ADC_RAIL_GUARD) || (raw >= high);
}

/* 当前 ADC 原始码是否位于近竖直有效测量窗口（用于武装与 K4 受控恢复）。 */
static bool State_IsNearUpright(uint16_t raw)
{
    int32_t delta = (int32_t)raw - (int32_t)CENTER_ANGLE;

    if (delta < 0)
    {
        delta = -delta;
    }
    return (delta <= (int32_t)STATE_ALPHA_ARM_WINDOW_COUNTS);
}

static void State_ClearSpeedWindow(void)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)STATE_THETA_SPEED_WINDOW_MS; i++)
    {
        s_speedWindow[i] = 0;
    }
    s_speedWindowIndex = 0U;
    s_speedWindowFill = 0U;
    s_speedWindowSum = 0;
    s_thetaDotFilterInit = false;
}

/* 清理估计器运行历史；不改变 theta 零点、采样计数和滤波系数。 */
static void State_ResetEstimatorLocked(void)
{
    s_theta = 0.0f;
    s_thetaDot = 0.0f;
    s_alpha = 0.0f;
    s_alphaDot = 0.0f;

    s_validMask = 0U;
    s_status = 0U;

    State_ClearSpeedWindow();
    s_thetaLatched = false;

    s_alphaPrev = 0.0f;
    s_alphaHasPrev = false;
    s_alphaGap = false;
    s_alphaGapMisses = 0U;
    s_alphaDotFilterInit = false;
    s_alphaLatched = false;
    s_alphaArmed = false;

#if STATE_TIMING_PROFILE_ENABLE
    s_cyclesLast = 0U;
    s_cyclesMax = 0U;
#endif
}

/* ----------------------------- 对外接口 ----------------------------- */

/**
  * 函    数：状态模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：在 Pendulum_Init() 之后、Timer_Init() 之前（主循环上下文）调用。
  *           计算滤波系数与常量，重置所有估计历史。若启用耗时评估，同时打开 DWT。
  */
void State_Init(void)
{
    uint32_t primask;
    float dt = STATE_SAMPLE_PERIOD_S;
    float thetaRadPerCount = STATE_TWO_PI_F / (float)STATE_ENCODER_COUNTS_PER_REV;

    s_thetaRadPerCount = thetaRadPerCount * (float)STATE_THETA_DIRECTION;
    s_thetaDotScale = s_thetaRadPerCount /
                      ((float)STATE_THETA_SPEED_WINDOW_MS * dt);
    s_alphaRadPerCount = (float)STATE_ALPHA_DIRECTION / STATE_ALPHA_ADC_COUNTS_PER_RAD;
    s_alphaMaxStepRad = STATE_ALPHA_MAX_RATE_RAD_S * dt;
    s_invDt = 1.0f / dt;

    s_thetaLpfAlpha = State_CalcLpfAlpha(STATE_THETA_DOT_LPF_CUTOFF_HZ, dt);
    s_alphaLpfAlpha = State_CalcLpfAlpha(STATE_ALPHA_DOT_LPF_CUTOFF_HZ, dt);

#if STATE_TIMING_PROFILE_ENABLE
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

    primask = Critical_Enter();
    s_thetaZeroCounts = (int32_t)STATE_THETA_ZERO_COUNTS;
    s_sampleCount = 0U;
    State_ResetEstimatorLocked();
    Critical_Exit(primask);
}

/**
  * 函    数：1ms 状态更新
  * 参    数：无
  * 返 回 值：无
  * 说    明：由 Timer.c 中 TIM1 的 1ms 回调在 Pendulum_Update1ms() 之后调用。
  *           只读取 Pendulum 已更新的快照/Speed，不重新触发 ADC 或读取编码器。
  *           全部为固定次数运算；无 HAL 阻塞、无 OLED/串口、无动态内存分配。
  */
void State_Update1ms(void)
{
    Pendulum_Snapshot_t pendulum;
    uint32_t primask;
    uint16_t rawAngle;
    bool adcValid;
    int32_t location;
    int16_t speed;
    int32_t speedAbs;
    uint8_t validMask = 0U;

#if STATE_TIMING_PROFILE_ENABLE
    uint32_t t0 = DWT->CYCCNT;
#endif

    /* 在同一短临界区内取一致的角度/位置/有效性；Speed 也在此取。 */
    primask = Critical_Enter();
    Pendulum_GetSnapshot(&pendulum);
    rawAngle = pendulum.angle;
    adcValid = (pendulum.angleValid != 0U);
    location = pendulum.location;
    speed = Speed;
    Critical_Exit(primask);

    s_sampleCount++;

    /* 保留锁存位；每拍清除“仅本拍”的状态位。 */
    s_status &= (uint8_t)(STATE_STATUS_ALPHA_BLIND_LATCHED |
                          STATE_STATUS_ALPHA_JUMP_LATCHED |
                          STATE_STATUS_ALPHA_ENVELOPE_LATCHED |
                          STATE_STATUS_THETA_SPIKE);
    if (!s_alphaArmed)
    {
        s_status |= STATE_STATUS_ALPHA_NOT_ARMED;
    }

    /* ============================ 横杆 theta ============================ */
    speedAbs = (speed < 0) ? -(int32_t)speed : (int32_t)speed;

    if (s_thetaLatched)
    {
        /* 已因编码器尖峰锁存：保持 theta/theta_dot 无效，直到 State_Reset()。
         * 此时 Location 可能已被异常增量污染，State 无法恢复真实位置。 */
    }
    else if (speedAbs > (int32_t)STATE_THETA_MAX_SPEED_COUNTS_PER_MS)
    {
        /* 编码器单拍增量超限（远超套件物理最大速度）：锁存 theta 与 theta_dot
         * 无效，清空速度窗口；避免下一拍把可能被污染的 Location 当有效角度。 */
        s_thetaLatched = true;
        s_status |= STATE_STATUS_THETA_SPIKE;
        s_thetaDot = 0.0f;
        State_ClearSpeedWindow();
    }
    else
    {
        s_theta = State_ThetaFromCounts(location);
        validMask |= STATE_VALID_THETA;

        /* 滑动窗口：只保留最近 W 个 1ms 增量；未填满前 theta_dot 无效。 */
        if (s_speedWindowFill < (uint8_t)STATE_THETA_SPEED_WINDOW_MS)
        {
            s_speedWindow[s_speedWindowIndex] = speed;
            s_speedWindowSum += (int32_t)speed;
            s_speedWindowIndex++;
            if (s_speedWindowIndex >= (uint8_t)STATE_THETA_SPEED_WINDOW_MS)
            {
                s_speedWindowIndex = 0U;
            }
            s_speedWindowFill++;
        }
        else
        {
            s_speedWindowSum -= (int32_t)s_speedWindow[s_speedWindowIndex];
            s_speedWindow[s_speedWindowIndex] = speed;
            s_speedWindowSum += (int32_t)speed;
            s_speedWindowIndex++;
            if (s_speedWindowIndex >= (uint8_t)STATE_THETA_SPEED_WINDOW_MS)
            {
                s_speedWindowIndex = 0U;
            }
        }

        if (s_speedWindowFill >= (uint8_t)STATE_THETA_SPEED_WINDOW_MS)
        {
            float rawThetaDot = (float)s_speedWindowSum * s_thetaDotScale;

            if (!s_thetaDotFilterInit)
            {
                /* 窗口首次填满：滤波器直接用首个有效差分初始化，避免从 0 爬升。 */
                s_thetaDot = rawThetaDot;
                s_thetaDotFilterInit = true;
            }
            else
            {
                s_thetaDot += s_thetaLpfAlpha * (rawThetaDot - s_thetaDot);
            }

            validMask |= STATE_VALID_THETA_DOT;
        }
        else
        {
            s_thetaDot = 0.0f;
        }
    }

    /* ============================ 摆杆 alpha ============================ */
    if (!adcValid)
    {
        /* 当前拍 ADC 转换失败/超时：本拍 alpha 无效；保留上一有效角度作为
         * 下一次跳变判断的基准，但不跨越间隙计算角速度。间隙拍数用于把恢复
         * 首拍的允许跳变按流逝时间放大，避免几毫秒 ADC 丢失误锁存正常运动。 */
        s_status |= STATE_STATUS_ADC_SAMPLE_INVALID;
        s_alphaDot = 0.0f;
        s_alphaDotFilterInit = false;
        s_alphaGap = s_alphaHasPrev;
        if (s_alphaGap)
        {
            if (s_alphaGapMisses < (uint8_t)STATE_ALPHA_MAX_GAP_MS)
            {
                s_alphaGapMisses++;
            }
        }
        else
        {
            s_alphaGapMisses = 0U;
        }
    }
    else if (State_IsAdcAtRail(rawAngle))
    {
        /* 已到电阻轨道末端/疑似盲区：锁存无效；之后即使读数回到中间也不
         * 自动信任，必须由上层确认摆杆已回有效区并调用 State_Reset()。 */
        s_alphaLatched = true;
        s_status |= STATE_STATUS_ALPHA_BLIND_LATCHED;   /* 记录观察到的全部原因 */
        s_alphaDot = 0.0f;
        s_alphaDotFilterInit = false;
    }
    else if (s_alphaLatched)
    {
        /* 锁存期间保持 alpha 无效（即使当前码落在正常中段，也可能是盲区浮空值）。 */
        s_alphaDot = 0.0f;
    }
    else
    {
        float candidate = ((float)rawAngle - (float)CENTER_ANGLE) * s_alphaRadPerCount;
        bool jump = false;
        bool envelope = false;

        if (!s_alphaArmed)
        {
            if (State_IsNearUpright(rawAngle))
            {
                s_alphaArmed = true;
                s_status &= (uint8_t)(~STATE_STATUS_ALPHA_NOT_ARMED);
            }
        }

        if (s_alphaArmed)
        {
            float absCandidate = (candidate < 0.0f) ? -candidate : candidate;

            /* 工作包络：从竖直向盲区倒下的路径必然先越过它；即使未踩到轨道
             * 窄带、或盲区浮空值缓慢漂回中值，也能提前锁存。 */
            if ((STATE_ALPHA_VALID_ENVELOPE_RAD > 0.0f) &&
                (absCandidate > STATE_ALPHA_VALID_ENVELOPE_RAD))
            {
                envelope = true;
            }

            if (s_alphaHasPrev)
            {
                float step = candidate - s_alphaPrev;
                float allowedStep = s_alphaMaxStepRad;

                if (step < 0.0f)
                {
                    step = -step;
                }
                if (s_alphaGap && (s_alphaGapMisses > 0U))
                {
                    uint32_t intervals = (uint32_t)s_alphaGapMisses + 1U;

                    /* N 个连续缺失样本的实际间隔是 N+1 个采样周期；保留上限。 */
                    if (intervals > (uint32_t)STATE_ALPHA_MAX_GAP_MS)
                    {
                        intervals = (uint32_t)STATE_ALPHA_MAX_GAP_MS;
                    }
                    allowedStep *= (float)intervals;
                }
                if (step > allowedStep)
                {
                    jump = true;
                }
            }
        }

        if (!s_alphaArmed)
        {
            /* 尚未在近竖直窗口武装：不输出 alpha；等待摆杆回到窗口内。
             * 这是上电/Reset 盲区歧义的第一道缓解，而不是绝对判据。 */
        }
        else if (envelope || jump)
        {
            s_alphaLatched = true;
            if (envelope)
            {
                s_status |= STATE_STATUS_ALPHA_ENVELOPE_LATCHED;
            }
            if (jump)
            {
                s_status |= STATE_STATUS_ALPHA_JUMP_LATCHED;
            }
            s_alphaDot = 0.0f;
            s_alphaDotFilterInit = false;
        }
        else if ((!s_alphaHasPrev) || s_alphaGap)
        {
            /* 首次有效样本，或 ADC 短暂异常后的恢复样本：
             * 只建立角度基准，不算角速度；下一拍才有 alpha_dot。 */
            s_alpha = candidate;
            s_alphaPrev = candidate;
            s_alphaHasPrev = true;
            s_alphaGap = false;
            s_alphaGapMisses = 0U;
            s_alphaDot = 0.0f;
            s_alphaDotFilterInit = false;
            validMask |= STATE_VALID_ALPHA;
        }
        else
        {
            float rawAlphaDot = (candidate - s_alphaPrev) * s_invDt;

            if (!s_alphaDotFilterInit)
            {
                s_alphaDot = rawAlphaDot;   /* 首次差分：直接初始化滤波器 */
                s_alphaDotFilterInit = true;
            }
            else
            {
                s_alphaDot += s_alphaLpfAlpha * (rawAlphaDot - s_alphaDot);
            }

            s_alpha = candidate;
            s_alphaPrev = candidate;
            validMask |= STATE_VALID_ALPHA;
            validMask |= STATE_VALID_ALPHA_DOT;
        }
    }

    s_validMask = validMask;

#if STATE_TIMING_PROFILE_ENABLE
    {
        uint32_t cycles = DWT->CYCCNT - t0;
        s_cyclesLast = cycles;
        if (cycles > s_cyclesMax)
        {
            s_cyclesMax = cycles;
        }
    }
#endif
}

/**
  * 函    数：获取线程安全快照
  * 参    数：snapshot 输出结构体地址
  * 返 回 值：无
  * 说    明：在一个短临界区内复制全部字段；只做内存复制，不包含任何慢操作。
  *           供主循环、后续串口发送或神经网络推理调用。
  */
void State_GetSnapshot(State_Snapshot_t *snapshot)
{
    uint32_t primask;

    if (snapshot == NULL)
    {
        return;
    }

    primask = Critical_Enter();

    snapshot->theta = s_theta;
    snapshot->theta_dot = s_thetaDot;
    snapshot->alpha = s_alpha;
    snapshot->alpha_dot = s_alphaDot;
    snapshot->sample_count = s_sampleCount;
    snapshot->valid_mask = s_validMask;
    snapshot->status = s_status;

#if STATE_TIMING_PROFILE_ENABLE
    snapshot->update_cycles_last = s_cyclesLast;
    snapshot->update_cycles_max = s_cyclesMax;
#else
    snapshot->update_cycles_last = 0U;
    snapshot->update_cycles_max = 0U;
#endif

    Critical_Exit(primask);
}

bool State_IsFullyValid(void)
{
    bool fullyValid;
    uint32_t primask = Critical_Enter();

    fullyValid = ((s_validMask & STATE_VALID_ALL) == STATE_VALID_ALL);

    Critical_Exit(primask);
    return fullyValid;
}

/**
  * 函    数：受控恢复 State 异常锁存/估计历史（K4 触发）
  * 参    数：无
  * 返 回 值：true=已重置；false=条件不满足，未改变任何状态
  * 说    明：仅当 PID 已停止（RunState==0）、当前 ADC 采样有效且摆杆角度位于
  *           CENTER_ANGLE ± ARM_WINDOW 的近竖直有效测量区时才执行。操作人员
  *           在确认摆杆竖直后按 K4（松手事件）触发；失败时不解除锁存、不改变
  *           RunState/LED/电机，也不启动电机。成功时清空估计历史/锁存并解除
  *           alpha 武装，下一拍需近竖直样本重新武装，角速度再等首次差分。
  */
bool State_Reset(void)
{
    Pendulum_Snapshot_t pendulum;
    uint32_t primask = Critical_Enter();
    bool resetDone = false;

    Pendulum_GetSnapshot(&pendulum);
    if ((pendulum.running == 0U) &&
        (pendulum.angleValid != 0U) &&
        State_IsNearUpright(pendulum.angle))
    {
        State_ResetEstimatorLocked();
        resetDone = true;
    }

    Critical_Exit(primask);
    return resetDone;
}

/**
  * 函    数：标定横杆 theta 零点
  * 参    数：无
  * 返 回 值：无
  * 说    明：读取当前 Pendulum.Location，把该位置设为 theta=0 的参考点。
  *           只影响 State 内部零点；不改 Location、K2/K3 目标或控制逻辑。
  */
void State_CalibrateThetaZero(void)
{
    uint32_t primask = Critical_Enter();

    s_thetaZeroCounts = Location;

    Critical_Exit(primask);
}
