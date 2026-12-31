/*
 * 倒立摆控制层主机端回归测试
 * -----------------------------------------------------------------------------
 * 目标：在不连接硬件的情况下验证 Pendulum.c 的以下行为与原始控制基准一致：
 *   - 默认 PID 参数、目标值和上电停止状态；
 *   - K1 启动门限（ADC 有效、角度严格位于中心开区间内）；
 *   - 角度环 5ms、位置环 50ms 分频与执行顺序（内环先于外环）；
 *   - 串级 PID 的数值结果（与原始位置式 PID 公式逐步核对）；
 *   - K2/K3 位置目标步进与 ±4080 限幅；
 *   - 超限/ADC 失效立即停机、清积分/误差历史；
 *   - 重新启动无旧积分/微分的残留冲击；
 *   - 位置累计使用 int32_t，不再受 int16_t 溢出限制；
 *   - 每 1ms 调用 Key_Tick()。
 *
 * 本测试用桩函数模拟 AD/Encoder/Key/LED/Motor；不验证 GPIO、ADC、TIM 等
 * 硬件外设配置，也不替代实物测试。编译方法见 tests/host/README.md。
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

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
int16_t Encoder_Get(void) { return g_encoderDelta; }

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

static void ResetEnvironment(void)
{
    g_adReady = true;
    g_adOk = true;
    g_adValue = 2010U;
    g_encoderDelta = 0;
    g_ledOn = false;
    g_motorSetCalls = 0;
    g_motorStopCalls = 0;
    g_motorLast = 0;
    g_keyTickCalls = 0;

    Pendulum_Init();
}

static void RunTicks(int count)
{
    int i;
    for (i = 0; i < count; i++)
    {
        Pendulum_Update1ms();
    }
}

static void SampleAngle(uint16_t angle)
{
    g_adValue = angle;
    RunTicks(1);
}

static void StartAt(uint16_t angle)
{
    SampleAngle(angle);
    Pendulum_ToggleRun();
}

static Pendulum_Snapshot_t Snapshot(void)
{
    Pendulum_Snapshot_t snapshot;
    Pendulum_GetSnapshot(&snapshot);
    return snapshot;
}

/* ------------------------------ 测试用例 ------------------------------ */

static void TestDefaultsAndStartup(void)
{
    Pendulum_Snapshot_t s;

    s_currentTest = "defaults_and_startup";
    ResetEnvironment();
    s = Snapshot();

    CHECK_NEAR(s.angleKp, 0.28, 1e-6);
    CHECK_NEAR(s.angleKi, 0.01, 1e-6);
    CHECK_NEAR(s.angleKd, 0.36, 1e-6);
    CHECK_NEAR(s.positionKp, 0.4, 1e-6);
    CHECK_NEAR(s.positionKi, 0.0, 1e-6);
    CHECK_NEAR(s.positionKd, 4.0, 1e-6);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);
    CHECK_NEAR(s.positionTarget, 0.0, 1e-6);
    CHECK_NEAR(s.angleOutput, 0.0, 1e-6);
    CHECK_NEAR(s.positionOutput, 0.0, 1e-6);
    CHECK(s.angle == 0U);
    CHECK(s.location == 0);
    CHECK(s.running == 0U);
    CHECK(s.angleValid == 0U);
    CHECK(g_ledOn == false);
    CHECK(g_motorSetCalls == 0);
    CHECK(g_motorStopCalls >= 1);
    CHECK(g_motorLast == 0);

    /* 每调用一次 1ms 任务，必须先调用一次 Key_Tick。 */
    RunTicks(3);
    CHECK(g_keyTickCalls == 3);
    CHECK(g_ledOn == false);
    CHECK(g_motorSetCalls == 0);
    CHECK(g_motorLast == 0);

    /* 空快照指针应安全忽略。 */
    Pendulum_GetSnapshot(NULL);
}

static void TestStartGating(void)
{
    Pendulum_Snapshot_t s;

    s_currentTest = "start_gating";
    ResetEnvironment();

    /* 尚未取得任何有效 ADC 采样：不能启动。 */
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
    CHECK(g_ledOn == false);

    /* ADC 未校准：即使角度在区间内也不能启动。 */
    g_adReady = false;
    g_adOk = true;
    g_adValue = 2010U;
    RunTicks(1);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
    CHECK(g_ledOn == false);

    /* ADC 校准成功但本次采样失败：不能启动。 */
    g_adReady = true;
    g_adOk = false;
    RunTicks(1);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
    CHECK(g_ledOn == false);

    /* 原始程序边界为严格开区间：1510 / 2510 及更外侧均拒绝。 */
    g_adOk = true;
    SampleAngle(1510U);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);

    SampleAngle(2510U);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);

    SampleAngle(1509U);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);

    SampleAngle(2511U);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);

    /* 区间内：允许启动，LED 亮，电机仍保持无输出。 */
    g_motorSetCalls = 0;
    StartAt(1511U);
    s = Snapshot();
    CHECK(s.running == 1U);
    CHECK(s.angleValid == 1U);
    CHECK(g_ledOn == true);
    CHECK(g_motorSetCalls == 0);
    CHECK(g_motorLast == 0);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
    CHECK(g_ledOn == false);

    StartAt(2509U);
    CHECK(RunState == 1U);
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
}

static void TestLoopPeriodsAndCascade(void)
{
    Pendulum_Snapshot_t s;
    int t;

    s_currentTest = "loop_periods_and_cascade";
    ResetEnvironment();

    /* 先取得有效采样，并在停机期间预置位置目标 +408。 */
    SampleAngle(2010U);
    Pendulum_TargetPositionStep(408);
    s = Snapshot();
    CHECK_NEAR(s.positionTarget, 408.0, 1e-6);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);

    g_motorSetCalls = 0;
    g_motorLast = 0;
    Pendulum_ToggleRun();
    CHECK(RunState == 1U);
    CHECK(g_ledOn == true);

    /* 启动后前 4ms 不执行角度环。 */
    for (t = 1; t <= 4; t++)
    {
        RunTicks(1);
        CHECK(g_motorSetCalls == 0);
        CHECK(g_motorLast == 0);
    }

    /* 第 5ms 首次角度环：此时误差为 0，输出 0。 */
    RunTicks(1);
    s = Snapshot();
    CHECK(g_motorSetCalls == 1);
    CHECK(g_motorLast == 0);
    CHECK_NEAR(s.angleOutput, 0.0, 1e-6);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);
    CHECK_NEAR(s.positionOutput, 0.0, 1e-6);

    /* 一直运行到第 49ms：只在 5,10,...,45ms 执行角度环，共 9 次；外环尚未执行。 */
    RunTicks(44);
    s = Snapshot();
    CHECK(g_motorSetCalls == 9);
    CHECK(g_motorLast == 0);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);
    CHECK_NEAR(s.positionOutput, 0.0, 1e-6);

    /* 第 50ms：先执行内环（使用旧目标 2010，输出 0），再执行外环。
     * 位置误差 408-0=408，Kp=0.4 => Out=163.2，限幅到 +100；角度目标=2010-100=1910。 */
    RunTicks(1);
    s = Snapshot();
    CHECK(g_motorSetCalls == 10);
    CHECK(g_motorLast == 0);
    CHECK_NEAR(s.positionOutput, 100.0, 1e-6);
    CHECK_NEAR(s.angleTarget, 1910.0, 1e-6);

    /* 再运行 5 个 1ms 节拍到第 55ms：内环使用新目标 1910。误差=-100，
     * Kp=0.28, Ki=0.01, Kd=0.36。
     * 复位后 ErrorInt=0, Error1=0；本次 ErrorInt=-100；
     * Out = 0.28*(-100) + 0.01*(-100) + 0.36*(-100-0) = -65。 */
    RunTicks(5);
    s = Snapshot();
    CHECK(g_motorSetCalls == 11);
    CHECK(g_motorLast == -65);
    CHECK_NEAR(s.angleOutput, -65.0, 1e-3);

    /* 再运行 5 个 1ms 节拍到第 60ms：Error1=-100, Error0=-100, ErrorInt=-200；
     * Out = 0.28*(-100) + 0.01*(-200) + 0.36*0 = -30。 */
    RunTicks(5);
    s = Snapshot();
    CHECK(g_motorSetCalls == 12);
    CHECK(g_motorLast == -30);
    CHECK_NEAR(s.angleOutput, -30.0, 1e-3);
}

static void TestTargetClamp(void)
{
    Pendulum_Snapshot_t s;
    int i;

    s_currentTest = "target_clamp";
    ResetEnvironment();

    for (i = 0; i < 10; i++)
    {
        Pendulum_TargetPositionStep(408);
    }
    s = Snapshot();
    CHECK_NEAR(s.positionTarget, 4080.0, 1e-6);

    Pendulum_TargetPositionStep(408);
    s = Snapshot();
    CHECK_NEAR(s.positionTarget, 4080.0, 1e-6);

    for (i = 0; i < 20; i++)
    {
        Pendulum_TargetPositionStep(-408);
    }
    s = Snapshot();
    CHECK_NEAR(s.positionTarget, -4080.0, 1e-6);

    Pendulum_TargetPositionStep(-408);
    s = Snapshot();
    CHECK_NEAR(s.positionTarget, -4080.0, 1e-6);
}

static void TestSafetyStopAndRestart(void)
{
    Pendulum_Snapshot_t s;

    s_currentTest = "safety_stop_and_restart";
    ResetEnvironment();

    SampleAngle(2010U);
    Pendulum_TargetPositionStep(408);
    Pendulum_ToggleRun();
    RunTicks(55);
    s = Snapshot();
    CHECK(s.running == 1U);
    CHECK_NEAR(s.angleOutput, -65.0, 1e-3);
    CHECK_NEAR(s.positionOutput, 100.0, 1e-6);

    /* 摆杆到达中心边界 2510：严格开区间判定为越界，立即停机并清 PID 历史。 */
    g_motorSetCalls = 0;
    g_motorStopCalls = 0;
    SampleAngle(2510U);
    s = Snapshot();
    CHECK(s.running == 0U);
    CHECK(s.angleValid == 1U);
    CHECK(g_ledOn == false);
    CHECK(g_motorSetCalls == 0);
    CHECK(g_motorStopCalls >= 1);
    CHECK(g_motorLast == 0);
    CHECK_NEAR(s.angleOutput, 0.0, 1e-6);
    CHECK_NEAR(s.positionOutput, 0.0, 1e-6);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);
    CHECK_NEAR(s.positionTarget, 408.0, 1e-6);

    /* 内部历史状态检查：角度环以当前角度 2510 预置误差，积分清零；
     * 位置环以当前位置 0、目标 408 预置误差，积分/输出清零。 */
    CHECK_NEAR(AnglePID.ErrorInt, 0.0, 1e-6);
    CHECK_NEAR(AnglePID.Error0, -500.0, 1e-6);
    CHECK_NEAR(AnglePID.Error1, -500.0, 1e-6);
    CHECK_NEAR(LocationPID.ErrorInt, 0.0, 1e-6);
    CHECK_NEAR(LocationPID.Error0, 408.0, 1e-6);
    CHECK_NEAR(LocationPID.Error1, 408.0, 1e-6);

    /* 摆杆回到区间内并重启：位置目标保留 408；旧积分/微分不残留。 */
    SampleAngle(2010U);
    g_motorSetCalls = 0;
    g_motorLast = 0;
    Pendulum_ToggleRun();
    s = Snapshot();
    CHECK(s.running == 1U);
    CHECK_NEAR(s.positionTarget, 408.0, 1e-6);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);
    CHECK_NEAR(AnglePID.ErrorInt, 0.0, 1e-6);
    CHECK_NEAR(LocationPID.ErrorInt, 0.0, 1e-6);

    for (int i = 1; i <= 4; i++)
    {
        RunTicks(1);
        CHECK(g_motorSetCalls == 0);
    }
    RunTicks(1);
    CHECK(g_motorSetCalls == 1);
    CHECK(g_motorLast == 0);
    CHECK_NEAR(Snapshot().angleOutput, 0.0, 1e-6);

    /* 重启后第 50/55ms 仍应得到与首次启动相同的串级输出，证明不是旧积分残留。 */
    RunTicks(49);       /* 到第 54ms */
    CHECK_NEAR(Snapshot().positionOutput, 100.0, 1e-6);
    RunTicks(1);        /* 第 55ms */
    s = Snapshot();
    CHECK(g_motorLast == -65);
    CHECK_NEAR(s.angleOutput, -65.0, 1e-3);
}

static void TestK1Stop(void)
{
    Pendulum_Snapshot_t s;

    s_currentTest = "k1_stop";
    ResetEnvironment();

    SampleAngle(2010U);
    Pendulum_TargetPositionStep(408);
    Pendulum_ToggleRun();
    RunTicks(55);

    g_motorSetCalls = 0;
    g_motorStopCalls = 0;
    Pendulum_ToggleRun();
    s = Snapshot();
    CHECK(s.running == 0U);
    CHECK(g_ledOn == false);
    CHECK(g_motorSetCalls == 0);
    CHECK(g_motorStopCalls >= 1);
    CHECK(g_motorLast == 0);
    CHECK_NEAR(s.angleTarget, 2010.0, 1e-6);
    CHECK_NEAR(s.positionTarget, 408.0, 1e-6);
    CHECK_NEAR(s.angleOutput, 0.0, 1e-6);
    CHECK_NEAR(s.positionOutput, 0.0, 1e-6);
    CHECK_NEAR(AnglePID.ErrorInt, 0.0, 1e-6);
    CHECK_NEAR(LocationPID.ErrorInt, 0.0, 1e-6);
}

static void TestAdcFailureStops(void)
{
    Pendulum_Snapshot_t s;

    s_currentTest = "adc_failure_stops";
    ResetEnvironment();

    /* 正常启动并运行，然后 ADC 采样失败。 */
    StartAt(2010U);
    RunTicks(20);
    CHECK(RunState == 1U);

    g_motorSetCalls = 0;
    g_motorStopCalls = 0;
    g_adOk = false;
    RunTicks(1);
    s = Snapshot();
    CHECK(s.running == 0U);
    CHECK(s.angleValid == 0U);
    CHECK(s.angle == 2010U);   /* 保留最近一次有效值用于显示 */
    CHECK(g_ledOn == false);
    CHECK(g_motorSetCalls == 0);
    CHECK(g_motorStopCalls >= 1);
    CHECK(g_motorLast == 0);

    /* ADC 仍失效时，K1 不得启动。 */
    Pendulum_ToggleRun();
    CHECK(RunState == 0U);
    CHECK(g_ledOn == false);

    /* ADC 恢复后可再次启动。 */
    g_adOk = true;
    g_adValue = 2010U;
    SampleAngle(2010U);
    Pendulum_ToggleRun();
    CHECK(RunState == 1U);
    CHECK(g_ledOn == true);
}

static void TestLocationInt32(void)
{
    Pendulum_Snapshot_t s;

    s_currentTest = "location_int32";
    ResetEnvironment();

    /* 3 个 1ms 节拍，每拍 +30000：int16_t 会溢出，int32_t 应为 90000。 */
    g_encoderDelta = 30000;
    RunTicks(3);
    s = Snapshot();
    CHECK(s.location == 90000);
    CHECK(Location == 90000);
    CHECK(Speed == 30000);

    g_encoderDelta = 0;
    RunTicks(1);
    s = Snapshot();
    CHECK(s.location == 90000);
    CHECK(Speed == 0);
}

static void TestPidFormula(void)
{
    PID_t p = {0};
    PID_t q = {0};

    s_currentTest = "pid_formula";
    ResetEnvironment();

    /* 使用原始 PID_Update 公式逐步手算：
     * Target=10, Actual=0, Kp=.28, Ki=.01, Kd=.36，Reset 后 Error0=Error1=10。
     * 第一次 Update：ErrorInt=10, Out=.28*10 + .01*10 + 0 = 2.9。
     * 第二次 Actual=8：Error1=10, Error0=2, ErrorInt=12,
     *   Out=.28*2 + .01*12 + .36*(2-10)= -2.2。 */
    p.Target = 10.0f;
    p.Kp = 0.28f;
    p.Ki = 0.01f;
    p.Kd = 0.36f;
    p.OutMax = 100.0f;
    p.OutMin = -100.0f;
    PID_Reset(&p, 0.0f);
    CHECK_NEAR(p.Error0, 10.0, 1e-6);
    CHECK_NEAR(p.Error1, 10.0, 1e-6);
    CHECK_NEAR(p.ErrorInt, 0.0, 1e-6);

    PID_Update(&p);
    CHECK_NEAR(p.Error1, 10.0, 1e-6);
    CHECK_NEAR(p.Error0, 10.0, 1e-6);
    CHECK_NEAR(p.ErrorInt, 10.0, 1e-6);
    CHECK_NEAR(p.Out, 2.9, 1e-3);

    p.Actual = 8.0f;
    PID_Update(&p);
    CHECK_NEAR(p.ErrorInt, 12.0, 1e-6);
    CHECK_NEAR(p.Out, -2.2, 1e-3);

    /* Ki=0 时必须清空积分；输出限幅必须按 OutMax/OutMin 生效。 */
    q.Target = 100.0f;
    q.Kp = 1.0f;
    q.Ki = 0.0f;
    q.Kd = 0.0f;
    q.OutMax = 50.0f;
    q.OutMin = -50.0f;
    q.ErrorInt = 123.0f;
    PID_Update(&q);
    CHECK_NEAR(q.ErrorInt, 0.0, 1e-6);
    CHECK_NEAR(q.Out, 50.0, 1e-6);

    q.Target = -100.0f;
    q.Actual = 0.0f;
    PID_Update(&q);
    CHECK_NEAR(q.Out, -50.0, 1e-6);
}

int main(void)
{
    printf("Pendulum host regression tests\n");
    printf("-------------------------------\n");

    TestDefaultsAndStartup();
    TestStartGating();
    TestLoopPeriodsAndCascade();
    TestTargetClamp();
    TestSafetyStopAndRestart();
    TestK1Stop();
    TestAdcFailureStops();
    TestLocationInt32();
    TestPidFormula();

    printf("-------------------------------\n");
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return (s_failures == 0) ? 0 : 1;
}
