/*
 * State 状态量采集与异常处理主机端回归测试
 * -----------------------------------------------------------------------------
 * 目标：不连接硬件，用桩 AD/Encoder/Key/LED/Motor + 真实的 Pendulum.c/State.c/PID.c
 * 验证：
 *   - theta 由 Location/408 counts 换算；theta_dot 由 10ms 滑动 Speed 窗口 + LPF；
 *   - alpha 由 Angle、CENTER_ANGLE、704.6 counts/rad 换算；alpha_dot 1ms 差分 + LPF；
 *   - 首次差分初始化：未初始化/首拍速度无效；第二拍或窗口填满后有效；
 *   - ADC 采样失败、rail guard 盲区边界、盲区中值锁存、角速度突变锁存；
 *   - State_Reset 重新武装、角度零标定、theta 尖峰恢复、采样计数；
 *   - State 不重复调用 AD Getter/Encoder Getter；
 *   - 快照、有效性位、状态位与总体有效性；可选 DWT 字段在默认构建为 0。
 *
 * 不覆盖：真实盲区在启动时的不可辨识性（见 docs/state.md）、真实中断抢占、
 * 外设电气、DWT 实物测量。编译方法见 tests/host/README.md。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <math.h>

#include "State.h"
#include "Pendulum.h"
#include "PID.h"
#include "AD.h"
#include "Encoder.h"
#include "Key.h"
#include "LED.h"
#include "Motor.h"

/* ------------------------------- 桩状态 ------------------------------- */
static bool     g_adReady = true;
static bool     g_adOk = true;
static uint16_t g_adValue = 2010U;
static int16_t  g_encoderDelta = 0;
static int      g_adReadCalls = 0;
static int      g_encoderReadCalls = 0;

static bool     g_ledOn = false;
static int      g_motorSetCalls = 0;
static int      g_motorStopCalls = 0;
static int8_t   g_motorLast = 0;
static int      g_keyTickCalls = 0;

/* ------------------------------- 桩实现 ------------------------------- */
void AD_Init(void) {}
uint16_t AD_GetValue(void) { return g_adValue; }
bool AD_GetValueChecked(uint16_t *value)
{
    g_adReadCalls++;
    if (g_adReady && g_adOk && (value != NULL))
    {
        *value = g_adValue;
        return true;
    }
    return false;
}
bool AD_IsReady(void) { return g_adReady; }
uint32_t AD_GetErrorCount(void) { return 0U; }

void Encoder_Init(void) {}
int16_t Encoder_Get(void)
{
    g_encoderReadCalls++;
    return g_encoderDelta;
}

void Key_Init(void) {}
uint8_t Key_GetNum(void) { return 0U; }
void Key_Tick(void) { g_keyTickCalls++; }

void LED_Init(void) {}
void LED_ON(void) { g_ledOn = true; }
void LED_OFF(void) { g_ledOn = false; }
void LED_Turn(void) { g_ledOn = !g_ledOn; }

void Motor_Init(void) {}
void Motor_SetPWM(int8_t PWM)
{
    g_motorSetCalls++;
    g_motorLast = PWM;
}
void Motor_Stop(void)
{
    g_motorStopCalls++;
    g_motorLast = 0;
}

/* ------------------------------ 测试工具 ------------------------------ */
static int s_checks = 0;
static int s_failures = 0;
static const char *s_currentTest = "";

#define CHECK(cond)                                                            \
    do                                                                         \
    {                                                                          \
        s_checks++;                                                            \
        if (!(cond))                                                           \
        {                                                                      \
            s_failures++;                                                      \
            printf("  [FAIL] %s:%d: %s\n", s_currentTest, __LINE__, #cond);    \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(actual, expected, tol)                                      \
    do                                                                         \
    {                                                                          \
        double a_ = (double)(actual);                                          \
        double e_ = (double)(expected);                                        \
        s_checks++;                                                            \
        if (((a_ - e_) > (tol)) || ((e_ - a_) > (tol)))                        \
        {                                                                      \
            s_failures++;                                                      \
            printf("  [FAIL] %s:%d: %s = %.6f, expected %.6f (+/- %.6f)\n",    \
                   s_currentTest, __LINE__, #actual, a_, e_, (double)(tol));   \
        }                                                                      \
    } while (0)

#define TEST_PI 3.14159265358979323846
#define TEST_TWO_PI 6.28318530717958647692

static double RadPerCount(void)
{
    return TEST_TWO_PI / (double)STATE_ENCODER_COUNTS_PER_REV;
}

static double ThetaFromCountsDouble(int32_t counts)
{
    int32_t c = counts - (int32_t)STATE_THETA_ZERO_COUNTS;

#if STATE_THETA_WRAP_ENABLE
    {
        int32_t rev = (int32_t)STATE_ENCODER_COUNTS_PER_REV;
        int32_t half = rev / 2;
        c %= rev;
        if (c >= half)
        {
            c -= rev;
        }
        else if (c < -half)
        {
            c += rev;
        }
    }
#endif
    return (double)c * RadPerCount() * (double)STATE_THETA_DIRECTION;
}

static double AlphaExpected(uint16_t raw)
{
    return ((double)raw - (double)CENTER_ANGLE) * (double)STATE_ALPHA_DIRECTION /
           (double)STATE_ALPHA_ADC_COUNTS_PER_RAD;
}

static double AlphaLpfAlpha(void)
{
    return 1.0 - exp(-TEST_TWO_PI * (double)STATE_ALPHA_DOT_LPF_CUTOFF_HZ *
                     (double)STATE_SAMPLE_PERIOD_S);
}

static double ThetaLpfAlpha(void)
{
    return 1.0 - exp(-TEST_TWO_PI * (double)STATE_THETA_DOT_LPF_CUTOFF_HZ *
                     (double)STATE_SAMPLE_PERIOD_S);
}

static void ResetEnvironment(void)
{
    g_adReady = true;
    g_adOk = true;
    g_adValue = 2010U;
    g_encoderDelta = 0;
    g_adReadCalls = 0;
    g_encoderReadCalls = 0;
    g_ledOn = false;
    g_motorSetCalls = 0;
    g_motorStopCalls = 0;
    g_motorLast = 0;
    g_keyTickCalls = 0;

    Pendulum_Init();
    State_Init();

    g_adReadCalls = 0;
    g_encoderReadCalls = 0;
}

/* 模拟一个真实的 1ms 节拍：先执行已验证控制，再执行 State 采集。 */
static void Step(uint16_t rawAngle, bool adcOk, int16_t encoderDelta)
{
    g_adValue = rawAngle;
    g_adOk = adcOk;
    g_encoderDelta = encoderDelta;
    Pendulum_Update1ms();
    State_Update1ms();
}

static void Steps(int n, uint16_t rawAngle, bool adcOk, int16_t encoderDelta)
{
    int i;
    for (i = 0; i < n; i++)
    {
        Step(rawAngle, adcOk, encoderDelta);
    }
}

static State_Snapshot_t Snapshot(void)
{
    State_Snapshot_t snapshot;
    State_GetSnapshot(&snapshot);
    return snapshot;
}

/* ------------------------------ 测试用例 ------------------------------ */

static void TestInitAndUnits(void)
{
    State_Snapshot_t s;
    int32_t counts;

    s_currentTest = "init_and_units";
    ResetEnvironment();
    s = Snapshot();

    CHECK_NEAR(s.theta, 0.0, 1e-9);
    CHECK_NEAR(s.theta_dot, 0.0, 1e-9);
    CHECK_NEAR(s.alpha, 0.0, 1e-9);
    CHECK_NEAR(s.alpha_dot, 0.0, 1e-9);
    CHECK(s.sample_count == 0U);
    CHECK(s.valid_mask == 0U);
    CHECK(s.status == 0U);
    CHECK(s.update_cycles_last == 0U);
    CHECK(s.update_cycles_max == 0U);
    CHECK(State_IsFullyValid() == false);

    /* State_GetSnapshot(NULL) 安全；State_Init 后尚未更新时所有通道无效。 */
    State_GetSnapshot(NULL);

    /* theta 量纲/零点：直接用已知 Location 采样，不经过控制。 */
    Step(2010U, true, 0);
    Location = 102;
    Speed = 0;
    State_Update1ms();
    s = Snapshot();
    CHECK_NEAR(s.theta, (double)102 * RadPerCount() * (double)STATE_THETA_DIRECTION, 1e-5);
    CHECK_NEAR(s.theta, TEST_PI / 2.0 * (double)STATE_THETA_DIRECTION, 1e-5);

    /* 一整圈：默认连续角为 2π；若启用 wrap 则为 0。 */
    Location = 408;
    Speed = 0;
    State_Update1ms();
    s = Snapshot();
    counts = 408;
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(counts), 1e-5);
#if STATE_THETA_WRAP_ENABLE
    CHECK_NEAR(s.theta, 0.0, 1e-5);
#else
    CHECK_NEAR(s.theta, TEST_TWO_PI * (double)STATE_THETA_DIRECTION, 1e-5);
#endif

    /* 负方向计数与零点偏移。 */
    Location = -102;
    Speed = 0;
    State_Update1ms();
    s = Snapshot();
    CHECK_NEAR(s.theta, -TEST_PI / 2.0 * (double)STATE_THETA_DIRECTION, 1e-5);

    /* alpha 量纲：中值处为 0；偏离 50 码（在跳变阈值内）按 704.6 counts/rad 换算。 */
    ResetEnvironment();
    Step((uint16_t)(CENTER_ANGLE + 50), true, 0);
    s = Snapshot();
    CHECK_NEAR(s.alpha, AlphaExpected((uint16_t)(CENTER_ANGLE + 50)), 1e-5);
    CHECK_NEAR(s.alpha, 50.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD *
                      (double)STATE_ALPHA_DIRECTION, 1e-5);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);  /* 首拍没有差分 */

    /* 中值处 alpha=0。 */
    ResetEnvironment();
    Step(CENTER_ANGLE, true, 0);
    s = Snapshot();
    CHECK_NEAR(s.alpha, 0.0, 1e-9);

    /* 负方向偏离。 */
    ResetEnvironment();
    Step((uint16_t)(CENTER_ANGLE - 50), true, 0);
    s = Snapshot();
    CHECK_NEAR(s.alpha, -50.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD *
                      (double)STATE_ALPHA_DIRECTION, 1e-5);
}

static void TestFirstDifferenceAndAlphaDotFilter(void)
{
    State_Snapshot_t s;
    double rawDot;
    double expected;

    s_currentTest = "alpha_first_difference_lpf";
    ResetEnvironment();

    /* 第一个有效样本：alpha 有效、alpha_dot 无效。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK_NEAR(s.alpha_dot, 0.0, 1e-9);

    /* 第二个样本（+10 码/1ms）：首个差分直接初始化滤波器，值等于原始差分。 */
    Step(2020U, true, 0);
    s = Snapshot();
    rawDot = (10.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD) *
             (double)STATE_ALPHA_DIRECTION /
             (double)STATE_SAMPLE_PERIOD_S;
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) != 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2020U), 1e-5);
    CHECK_NEAR(s.alpha_dot, rawDot, 1e-4);

    /* 第三个样本同样 +10 码/1ms：原始差分不变，滤波输出保持不变。 */
    Step(2030U, true, 0);
    s = Snapshot();
    CHECK_NEAR(s.alpha_dot, rawDot, 1e-4);

    /* 第四个样本只变化 +5 码：一阶低通按 alpha=1-exp(-2πfcT) 收敛。 */
    Step(2035U, true, 0);
    s = Snapshot();
    expected = rawDot + AlphaLpfAlpha() *
               (((5.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD) *
                 (double)STATE_ALPHA_DIRECTION /
                 (double)STATE_SAMPLE_PERIOD_S) - rawDot);
    CHECK_NEAR(s.alpha, AlphaExpected(2035U), 1e-5);
    CHECK_NEAR(s.alpha_dot, expected, 1e-4);

    /* 超过物理速率上限的跳变（80 码 ≈ 0.1135 rad > 0.1 rad/1ms）被锁存。 */
    s = Snapshot();
    Step(2115U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
}

static void TestThetaWindowAndFilter(void)
{
    State_Snapshot_t s;
    double raw1;
    double raw2;
    double filtered2;
    int i;

    s_currentTest = "theta_window_and_lpf";
    ResetEnvironment();

    /* 前 9 拍窗口未填满：theta 有效但 theta_dot 无效。 */
    for (i = 1; i <= 9; i++)
    {
        Step(2010U, true, 1);
        s = Snapshot();
        CHECK((s.valid_mask & STATE_VALID_THETA) != 0U);
        CHECK((s.valid_mask & STATE_VALID_THETA_DOT) == 0U);
        CHECK_NEAR(s.theta_dot, 0.0, 1e-9);
    }
    CHECK_NEAR(Snapshot().theta, ThetaFromCountsDouble(9), 1e-5);

    /* 第 10 拍窗口满：窗口平均 = 1 count/ms，首个速度直接初始化滤波器。 */
    Step(2010U, true, 1);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_THETA_DOT) != 0U);
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(10), 1e-5);
    raw1 = 1.0 * RadPerCount() * (double)STATE_THETA_DIRECTION /
           (double)STATE_SAMPLE_PERIOD_S;
    CHECK_NEAR(s.theta_dot, raw1, 1e-4);
    CHECK_NEAR(s.theta_dot, 15.396, 5e-3);

    /* 第 11 拍加入 2 counts/ms：窗口平均 1.1 counts/ms，经低通。 */
    Step(2010U, true, 2);
    s = Snapshot();
    raw2 = 11.0 * RadPerCount() * (double)STATE_THETA_DIRECTION /
           ((double)STATE_THETA_SPEED_WINDOW_MS * (double)STATE_SAMPLE_PERIOD_S);
    filtered2 = raw1 + ThetaLpfAlpha() * (raw2 - raw1);
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(12), 1e-5);
    CHECK_NEAR(s.theta_dot, filtered2, 1e-4);

    /* 两拍后 alpha_dot 已有效；theta 窗口填满后四个通道全部有效。 */
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) != 0U);
    CHECK(State_IsFullyValid() == true);
    CHECK((s.valid_mask & STATE_VALID_ALL) == STATE_VALID_ALL);
}

static void TestThetaSpikeRecovery(void)
{
    State_Snapshot_t s;
    int i;

    s_currentTest = "theta_spike_recovery";
    ResetEnvironment();
    Steps(10, 2010U, true, 1);
    Step(2010U, true, 2);             /* 窗口满且正常 */
    s = Snapshot();
    CHECK(State_IsFullyValid() == true);
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(12), 1e-5);

    /* 单拍增量 13 > 12 counts/ms：theta/theta_dot 锁存无效，窗口清零。 */
    Step(2010U, true, 13);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_THETA_SPIKE) != 0U);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA_DOT) == 0U);
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(12), 1e-5);   /* 保持上一有效值 */
    CHECK_NEAR(s.theta_dot, 0.0, 1e-9);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);         /* 角度通道不受影响 */

    /* 下一拍即使正常，theta 仍锁存无效；不会把可能被污染的 Location 当成有效。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_THETA_SPIKE) != 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA_DOT) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);         /* alpha 仍可独立有效 */

    /* 确认后显式 Reset：下一拍 theta 重新从 Location 得到（含尖峰后的 25 计数）。 */
    CHECK(State_Reset() == true);
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_THETA_SPIKE) == 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA_DOT) == 0U);
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(25), 1e-5);
    CHECK((s.status & STATE_STATUS_ALPHA_NOT_ARMED) == 0U);  /* 近竖直样本重新武装 */
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);

    /* 连续 9 个 0 增量再填满窗口：theta_dot/alpha_dot 恢复有效。 */
    for (i = 0; i < 9; i++)
    {
        Step(2010U, true, 0);
    }
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_THETA_DOT) != 0U);
    CHECK_NEAR(s.theta_dot, 0.0, 1e-4);
    CHECK(State_IsFullyValid() == true);
}

static void TestAlphaAdcFailureRecovery(void)
{
    State_Snapshot_t s;
    double rawDot;

    s_currentTest = "alpha_adc_failure_recovery";
    ResetEnvironment();

    Step(2010U, true, 0);
    Step(2020U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) != 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2020U), 1e-5);

    /* ADC 转换失败一拍：alpha/dot 无效；Angle 保留上一有效值 2020，但不得被用。 */
    Step(2020U, false, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ADC_SAMPLE_INVALID) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA) != 0U);       /* 编码器通道不受影响 */

    /* ADC 恢复：首次有效样本只重建 alpha，不跨越间隙算差分。 */
    Step(2030U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ADC_SAMPLE_INVALID) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2030U), 1e-5);
    CHECK_NEAR(s.alpha_dot, 0.0, 1e-9);

    /* 恢复后的第二个有效样本：用新的差分初始化滤波器，不沿用异常前的速度。 */
    Step(2040U, true, 0);
    rawDot = (10.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD) *
             (double)STATE_ALPHA_DIRECTION / (double)STATE_SAMPLE_PERIOD_S;
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) != 0U);
    CHECK_NEAR(s.alpha_dot, rawDot, 1e-4);

    /* 短间隙后若角度不连续（跳到远处），仍应被跳变锁存而不是自动接受。 */
    Step(2040U, false, 0);
    Step((uint16_t)(CENTER_ANGLE + 300), true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
}

static void TestAlphaGapThresholdScaling(void)
{
    State_Snapshot_t s;
    int i;
    double rawDot;

    s_currentTest = "alpha_gap_threshold_scaling";
    ResetEnvironment();
    Step(2010U, true, 0);
    Step(2020U, true, 0);

    /* ADC 连续失效 5 拍，恢复样本与上一有效样本间隔 6 拍；
     * 允许 6*0.1=0.6 rad（旧实现按 5 拍只允许 0.5 rad）。 */
    for (i = 0; i < 5; i++)
    {
        Step(2020U, false, 0);
    }
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ADC_SAMPLE_INVALID) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);

    /* 恢复样本相对失效前移动 200 码≈0.284 rad < 0.6 rad：应接受并只重建角度。 */
    Step(2220U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ADC_SAMPLE_INVALID) == 0U);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2220U), 1e-5);

    /* 下一拍用新基准计算差分，不把间隙期间视为连续速度。 */
    rawDot = (10.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD) *
             (double)STATE_ALPHA_DIRECTION / (double)STATE_SAMPLE_PERIOD_S;
    Step(2230U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) != 0U);
    CHECK_NEAR(s.alpha_dot, rawDot, 1e-4);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
}

static State_Snapshot_t RunAlphaGapCase(uint8_t missedSamples, int16_t recoveryDelta)
{
    int i;

    ResetEnvironment();
    Step(2010U, true, 0);
    Step(2020U, true, 0);
    for (i = 0; i < (int)missedSamples; i++)
    {
        Step(2020U, false, 0);
    }
    Step((uint16_t)((int32_t)2020 + (int32_t)recoveryDelta), true, 0);
    return Snapshot();
}

static void TestAlphaGapBoundaries(void)
{
    State_Snapshot_t s;

    s_currentTest = "alpha_gap_boundaries";

    /* N=1 个缺失样本 -> 间隔 2 个周期，允许 0.2 rad；140码≈0.1987通过，141码≈0.2001锁存。 */
    s = RunAlphaGapCase(1U, 140);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2160U), 1e-5);
    s = RunAlphaGapCase(1U, 141);
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);

    /* N=5 -> 间隔 6 个周期，允许 0.6 rad；422码≈0.5989通过，423码≈0.6004锁存。 */
    s = RunAlphaGapCase(5U, 422);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2442U), 1e-5);
    s = RunAlphaGapCase(5U, 423);
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);

    /* N=9 -> 间隔 10 个周期（上限），允许 1.0 rad；704码≈0.9991通过，705码≈1.0006锁存。 */
    s = RunAlphaGapCase(9U, 704);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK_NEAR(s.alpha, AlphaExpected(2724U), 1e-5);
    s = RunAlphaGapCase(9U, 705);
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);

    /* N=15 -> 实际间隔 16 个周期，但阈值仍封顶 10 个周期=1.0 rad；
     * 704码通过，705码锁存（证明上限仍生效，阈值不会随缺失拍数无限放大）。 */
    s = RunAlphaGapCase(15U, 704);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    s = RunAlphaGapCase(15U, 705);
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
}

static void TestAlphaEnvelopeLatch(void)
{
    State_Snapshot_t s;
    int raw;

    s_currentTest = "alpha_envelope_latch";
    ResetEnvironment();
    Step(2010U, true, 0);   /* 近竖直武装 */

    /* 以 50 码/拍（约 0.071 rad < 0.1 rad 跳变阈）从竖直缓慢向 150° 外移动。
     * 单拍跳变不会触发，工作包络在越过 2.618 rad 时将其锁存。 */
    for (raw = 2060; raw <= 3900; raw += 50)
    {
        Step((uint16_t)raw, true, 0);
        s = Snapshot();
        if ((s.status & STATE_STATUS_ALPHA_ENVELOPE_LATCHED) != 0U)
        {
            break;
        }
    }
    s = Snapshot();
    CHECK(raw <= 3900);
    CHECK((s.status & STATE_STATUS_ALPHA_ENVELOPE_LATCHED) != 0U);
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) == 0U);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);

    /* 锁存后即使回到近中值也保持无效；Reset 后需近竖直重新武装。 */
    Step(2000U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.status & STATE_STATUS_ALPHA_ENVELOPE_LATCHED) != 0U);

    CHECK(State_Reset() == true);
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_ENVELOPE_LATCHED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
}

static void TestBlindZoneLatchAndReinit(void)
{
    State_Snapshot_t s;
    uint32_t countBefore;
    double rawDot;

    s_currentTest = "blind_zone_latch_and_reinit";
    ResetEnvironment();

    Step(2010U, true, 0);
    Step(2020U, true, 0);
    s = Snapshot();
    countBefore = s.sample_count;
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);

    /* 到达电阻轨道末端（<= guard）：进入盲区，锁存 alpha 无效。 */
    Step(4U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_BLIND_LATCHED) != 0U);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK(State_IsFullyValid() == false);

    /* 盲区抽头开路、ADC 浮空到看似正常的中值（真实套件约 1883 一类）：
     * 仅凭这次“正常读数”不能恢复；必须保持无效。 */
    Step(1883U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.status & STATE_STATUS_ALPHA_BLIND_LATCHED) != 0U);

    /* 仍处于盲区浮空值时，State_Reset() 不能满足“近竖直”门限，必须拒绝且不解除锁存。 */
    CHECK(State_Reset() == false);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_BLIND_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);

    /* 摆杆已回到近竖直有效区（但 State 仍锁存）；此时显式恢复才允许。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_BLIND_LATCHED) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK(State_Reset() == true);
    s = Snapshot();
    CHECK(s.valid_mask == 0U);
    CHECK(s.status == 0U);
    CHECK(s.sample_count == countBefore + 3U);   /* 4/1883/2010 三拍 */

    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);

    Step(2020U, true, 0);
    rawDot = (10.0 / (double)STATE_ALPHA_ADC_COUNTS_PER_RAD) *
             (double)STATE_ALPHA_DIRECTION / (double)STATE_SAMPLE_PERIOD_S;
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) != 0U);
    CHECK_NEAR(s.alpha_dot, rawDot, 1e-4);
}

static void TestAlphaJumpLatch(void)
{
    State_Snapshot_t s;

    s_currentTest = "alpha_jump_latch";
    ResetEnvironment();
    Step(2010U, true, 0);
    Step(2020U, true, 0);

    /* 80 码 = 0.1135 rad/1ms，超过 100 rad/s * 1ms = 0.1 rad 上限。 */
    Step(2100U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK((s.status & STATE_STATUS_ALPHA_BLIND_LATCHED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);

    /* 后续即使回到正常角度，锁存仍在，直到显式 Reset。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);

    CHECK(State_Reset() == true);
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
}

static void TestStateResetGate(void)
{
    State_Snapshot_t s;
    int motorSetBefore;

    s_currentTest = "state_reset_gate";
    ResetEnvironment();
    Step(2010U, true, 0);
    Step(2020U, true, 0);

    /* 先让 PID 运行，再制造摆角跳变锁存。 */
    Pendulum_ToggleRun();
    CHECK(RunState == 1U);
    Step(2100U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK(RunState == 1U);

    /* PID 运行中：K4/State_Reset 不得解除锁存。 */
    CHECK(State_Reset() == false);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    CHECK(RunState == 1U);

    /* K1 停止 PID；此时摆杆仍在 2100（近竖直窗口 ±64 之外）：仍拒绝。 */
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
    CHECK(State_Reset() == false);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);

    /* ADC 采样无效（即使旧 Angle 值可能仍在窗口周边）：拒绝，不解除锁存。 */
    Step(2010U, false, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ADC_SAMPLE_INVALID) != 0U);
    CHECK(State_Reset() == false);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);

    /* ADC 恢复且操作人员把摆杆扶到近竖直 2010、PID 保持停止：此次恢复才获准。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);      /* 恢复前仍锁存 */
    CHECK((s.status & STATE_STATUS_ALPHA_JUMP_LATCHED) != 0U);
    motorSetBefore = g_motorSetCalls;
    CHECK(State_Reset() == true);

    /* 复位只清 State；不启动电机、不点亮 LED、不改变 RunState。 */
    CHECK(RunState == 0U);
    CHECK(g_ledOn == false);
    CHECK(g_motorSetCalls == motorSetBefore);
    s = Snapshot();
    CHECK(s.valid_mask == 0U);
    CHECK(s.status == 0U);

    /* 下一拍近竖直样本重新武装 alpha；PID 仍保持停止（不会自动启动）。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK(RunState == 0U);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA) != 0U);
}

static void TestStartupBlindResidualNotArmed(void)
{
    State_Snapshot_t s;

    s_currentTest = "startup_blind_residual_not_armed";
    ResetEnvironment();

    /* 典型盲区浮空值（例如 1883）落在中段且稳定，但不是有效角度。
     * 上电/Reset 后 alpha 须先在 CENTER_ANGLE ± ARM_WINDOW 内武装；
     * 因此它不会在启动首拍被当成有效负角度。 */
    Step(1883U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_NOT_ARMED) != 0U);
    CHECK((s.status & STATE_STATUS_REINIT_REQUIRED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA) != 0U);

    /* 仍远离竖直窗口（-110 码）时不武装。 */
    Step(1900U, true, 0);
    s = Snapshot();
    CHECK((s.valid_mask & STATE_VALID_ALPHA) == 0U);
    CHECK((s.status & STATE_STATUS_ALPHA_NOT_ARMED) != 0U);

    /* 回到近竖直窗口后首拍武装；alpha 有效、角速度仍需下一拍。 */
    Step(2010U, true, 0);
    s = Snapshot();
    CHECK((s.status & STATE_STATUS_ALPHA_NOT_ARMED) == 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);
    CHECK_NEAR(s.alpha, 0.0, 1e-9);
}

static void TestThetaZeroAndNoDriverReads(void)
{
    State_Snapshot_t s;
    int adCalls;
    int encCalls;

    s_currentTest = "theta_zero_and_no_driver_reads";
    ResetEnvironment();

    /* State_Update1ms 单独调用时不得触发 AD/Encoder 读取。 */
    State_Update1ms();
    CHECK(g_adReadCalls == 0);
    CHECK(g_encoderReadCalls == 0);

    Step(2010U, true, 1);
    s = Snapshot();
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(1), 1e-5);
    adCalls = g_adReadCalls;
    encCalls = g_encoderReadCalls;

    /* 直接调用 State 两拍：驱动读取次数必须保持不减不增。 */
    State_Update1ms();
    State_Update1ms();
    CHECK(g_adReadCalls == adCalls);
    CHECK(g_encoderReadCalls == encCalls);

    /* 把当前 Location 设为 theta 零点，不改 Location 本身。 */
    Location = 137;
    Speed = 0;
    Angle = CENTER_ANGLE;
    State_CalibrateThetaZero();
    CHECK(Location == 137);
    State_Update1ms();
    s = Snapshot();
    CHECK_NEAR(s.theta, 0.0, 1e-6);
    CHECK(Location == 137);

    /* 下一次 State_Update() 直接用新零点换算。 */
    Location = 139;
    Speed = 0;
    State_Update1ms();
    s = Snapshot();
    CHECK_NEAR(s.theta, ThetaFromCountsDouble(2), 1e-5);
}

static void TestThetaWrapOption(void)
{
    s_currentTest = "theta_wrap_option";
    ResetEnvironment();
    Step(2010U, true, 0);

    /* 通过已知 Location 验证一整圈/半圈的输出；配置切换时测试自动适配。 */
    Location = 102;
    Speed = 0;
    State_Update1ms();
    CHECK_NEAR(Snapshot().theta, TEST_PI / 2.0 * (double)STATE_THETA_DIRECTION, 1e-5);

    Location = 408;
    Speed = 0;
    State_Update1ms();
#if STATE_THETA_WRAP_ENABLE
    CHECK_NEAR(Snapshot().theta, 0.0, 1e-5);
#else
    CHECK_NEAR(Snapshot().theta, TEST_TWO_PI * (double)STATE_THETA_DIRECTION, 1e-5);
#endif
}

static void TestStateResetAndCounters(void)
{
    State_Snapshot_t s;
    uint32_t countBefore;

    s_currentTest = "state_reset_and_counters";
    ResetEnvironment();

    Steps(12, 2010U, true, 1);
    s = Snapshot();
    CHECK(s.sample_count == 12U);
    CHECK(State_IsFullyValid() == true);
    countBefore = s.sample_count;

    CHECK(State_Reset() == true);
    s = Snapshot();
    CHECK(s.sample_count == countBefore);   /* Reset 保留时间计数 */
    CHECK(s.valid_mask == 0U);
    CHECK(s.status == 0U);
    CHECK(State_IsFullyValid() == false);

    Step(2010U, true, 0);
    s = Snapshot();
    CHECK(s.sample_count == countBefore + 1U);
    CHECK((s.valid_mask & STATE_VALID_THETA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_THETA_DOT) == 0U);  /* 窗口重新开始 */
    CHECK((s.valid_mask & STATE_VALID_ALPHA) != 0U);
    CHECK((s.valid_mask & STATE_VALID_ALPHA_DOT) == 0U);  /* 首次差分重新开始 */
}

int main(void)
{
    printf("State host regression tests\n");
    printf("---------------------------\n");

    TestInitAndUnits();
    TestFirstDifferenceAndAlphaDotFilter();
    TestThetaWindowAndFilter();
    TestThetaSpikeRecovery();
    TestAlphaAdcFailureRecovery();
    TestAlphaGapThresholdScaling();
    TestAlphaGapBoundaries();
    TestAlphaEnvelopeLatch();
    TestBlindZoneLatchAndReinit();
    TestAlphaJumpLatch();
    TestStateResetGate();
    TestStartupBlindResidualNotArmed();
    TestThetaZeroAndNoDriverReads();
    TestThetaWrapOption();
    TestStateResetAndCounters();

    printf("---------------------------\n");
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return (s_failures == 0) ? 0 : 1;
}
