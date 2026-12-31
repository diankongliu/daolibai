#include "Pendulum.h"
#include "AD.h"
#include "Critical.h"
#include "Encoder.h"
#include "Key.h"
#include "LED.h"
#include "Motor.h"

#include <stddef.h>

/*
 * -----------------------------------------------------------------------------
 * 倒立摆核心控制实现
 * -----------------------------------------------------------------------------
 * 控制结构与周期完全沿用原标准库工程：
 *   TIM1 更新中断每 1ms 执行一次：
 *     1) Key_Tick()（20ms 扫描、松手触发）；
 *     2) 读取角度 ADC 与编码器增量，累计位置（int32_t）；
 *     3) 检查角度有效性及中心区间，超限立即停机并清 PID 状态；
 *     4) 运行状态下：角度环每 5ms 更新一次，位置环每 50ms 更新一次；
 *        内环先执行，外环随后更新角度目标（与原始代码执行顺序一致）；
 *     5) 停止状态下每个 1ms 都强制 Motor_Stop()，保证输出为 0。
 *
 * 相对原始程序的安全增强（详见 docs/与原标准库工程差异.md）：
 *   - 启动/停止时清积分、同步 Error0/Error1、Out 清零，避免重启微分冲击；
 *   - 启动前要求 ADC 有效且角度在中心区间内；
 *   - ADC 采集失败立即停机，而不是使用旧值继续控制；
 *   - 停止时 Motor_Stop() 同时清零 CCR 和两个方向脚；
 *   - 位置累计使用 int32_t；
 *   - 主循环只读快照，K2/K3 和可选调参通过临界区更新共享参数；
 *   - 硬件故障时停止状态的 Motor_Stop() 由 1ms 中断持续刷新。
 */

/* 兼容/调试用全局变量，名称与原 main.c 一致 */
volatile uint16_t Angle = 0U;
volatile int16_t  Speed = 0;
volatile int32_t  Location = 0;
volatile uint8_t  RunState = 0U;

/* 角度环、位置环 PID 状态及默认参数；默认参数集中在 Pendulum_Config.h */
PID_t AnglePID =
{
    .Target = (float)CENTER_ANGLE,
    .Actual = 0.0f,
    .Out = 0.0f,

    .Kp = ANGLE_PID_KP,
    .Ki = ANGLE_PID_KI,
    .Kd = ANGLE_PID_KD,

    .Error0 = 0.0f,
    .Error1 = 0.0f,
    .ErrorInt = 0.0f,

    .OutMax = PENDULUM_PID_OUT_MAX,
    .OutMin = PENDULUM_PID_OUT_MIN,
};

PID_t LocationPID =
{
    .Target = 0.0f,
    .Actual = 0.0f,
    .Out = 0.0f,

    .Kp = LOCATION_PID_KP,
    .Ki = LOCATION_PID_KI,
    .Kd = LOCATION_PID_KD,

    .Error0 = 0.0f,
    .Error1 = 0.0f,
    .ErrorInt = 0.0f,

    .OutMax = PENDULUM_PID_OUT_MAX,
    .OutMin = PENDULUM_PID_OUT_MIN,
};

/* 分频计数与角度有效标志：只在 TIM1 中断内更新（Init 时在临界区清零）。 */
static uint8_t s_angleLoopCount = 0U;
static uint8_t s_positionLoopCount = 0U;
static volatile uint8_t s_angleValid = 0U;

/*
 * 遥测诊断标志：只写内存，不参与控制判断。每个 1ms 任务开始时清零，由对应
 * 控制路径置位；在主循环/遥测读取前已稳定。全部在 TIM1 中断内写。
 */
static volatile uint8_t s_angleLoopUpdated = 0U;
static volatile uint8_t s_positionLoopUpdated = 0U;
static volatile uint8_t s_safetyStopTriggered = 0U;
static volatile uint32_t s_safetyStopCount = 0U;

/**
  * 函    数：判断角度是否严格处于中心安全区间内
  * 参    数：angle 12 位 ADC 角度值
  * 返 回 值：true=安全；false=越界
  * 说    明：边界判断与原程序完全一致：
  *           !(Angle > CENTER_ANGLE - CENTER_RANGE && Angle < CENTER_ANGLE + CENTER_RANGE)
  *           即落在边界值上也视为越界并停机。
  */
static bool Pendulum_IsAngleInRange(uint16_t angle)
{
    return ((int)angle > PENDULUM_ANGLE_MIN) && ((int)angle < PENDULUM_ANGLE_MAX);
}

/*
 * 停止控制（调用者必须已屏蔽中断，或在 ISR 上下文中调用）。
 * 先切断电机，再清控制状态；保留 LocationPID.Target，使停机期间 K2/K3
 * 预置的位置目标在下次启动后仍然有效。
 */
static void Pendulum_StopControl(void)
{
    RunState = 0U;
    Motor_Stop();
    LED_OFF();

    s_angleLoopCount = 0U;
    s_positionLoopCount = 0U;

    /* 角度目标回到机械中值；位置目标保持不变。 */
    AnglePID.Target = (float)CENTER_ANGLE;
    PID_Reset(&AnglePID, (float)Angle);
    PID_Reset(&LocationPID, (float)Location);
}

/*
 * 启动控制（调用者必须已屏蔽中断，且已确认角度有效并在安全区间内）。
 * 复位分频计数，使启动后的第 5ms 首次执行角度环、第 50ms 首次执行位置环；
 * 用当前测量值预置误差历史，使第一次 PID 更新的微分项为 0。
 */
static void Pendulum_StartControl(void)
{
    s_angleLoopCount = 0U;
    s_positionLoopCount = 0U;

    AnglePID.Target = (float)CENTER_ANGLE;
    PID_Reset(&AnglePID, (float)Angle);
    PID_Reset(&LocationPID, (float)Location);

    /* 启动瞬间保持电机无输出，等待首个 5ms 角度环计算。 */
    Motor_Stop();
    LED_ON();
    RunState = 1U;
}

/**
  * 函    数：控制业务初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：应在 Motor_Init()、LED_Init()、AD_Init() 之后、Timer_Init() 之前
  *           调用一次；清空全部运行/历史状态并确保电机停止、LED 熄灭。
  */
void Pendulum_Init(void)
{
    uint32_t primask = Critical_Enter();

    Angle = 0U;
    Speed = 0;
    Location = 0;
    s_angleValid = 0U;
    s_angleLoopUpdated = 0U;
    s_positionLoopUpdated = 0U;
    s_safetyStopTriggered = 0U;
    s_safetyStopCount = 0U;
    RunState = 0U;
    LocationPID.Target = 0.0f;
    Pendulum_StopControl();

    Critical_Exit(primask);
}

/**
  * 函    数：1ms 控制任务（TIM1 更新中断）
  * 参    数：无
  * 返 回 值：无
  * 说    明：只做采样、状态判断和 PID 计算；严禁在此调用 OLED/串口发送
  *           或任何可能无限等待的操作。AD 采样内部为有界轮询。
  */
void Pendulum_Update1ms(void)
{
    uint16_t angleSample = 0U;
    int16_t speedSample;
    bool angleOk;

    /* 每拍先清“本拍”遥测标志；下面只在对应路径置位。 */
    s_angleLoopUpdated = 0U;
    s_positionLoopUpdated = 0U;
    s_safetyStopTriggered = 0U;

    /* 1) 按键 20ms 扫描（松手瞬间产生键码），必须每 1ms 调用一次。 */
    Key_Tick();

    /* 2) 角度与编码器采样。ADC 失败时不更新 Angle，并标记为无效。 */
    angleOk = AD_GetValueChecked(&angleSample);
    if (angleOk)
    {
        Angle = angleSample;
        s_angleValid = 1U;
    }
    else
    {
        s_angleValid = 0U;
    }

    speedSample = Encoder_Get();
    Speed = speedSample;
    Location += (int32_t)speedSample;   /* int32_t 累计，避免 int16_t 长期溢出 */

    /* 3) 安全判断：采样失败或角度越界，立即停止并清 PID 历史。 */
    if ((!angleOk) || (!Pendulum_IsAngleInRange(Angle)))
    {
        if (RunState != 0U)
        {
            Pendulum_StopControl();
            s_safetyStopTriggered = 1U;   /* 记录“运行 -> 保护停机”的这一拍 */
            s_safetyStopCount++;          /* 事件计数：供 5ms 遥测保留/报告，不参与控制 */
        }
        else
        {
            Motor_Stop();               /* 停止态每个 1ms 都强制刷新为 0 输出 */
        }
        return;
    }

    /* 4) 停止状态：不执行 PID，持续保证 PWM=0 且方向脚安全。 */
    if (RunState == 0U)
    {
        Motor_Stop();
        return;
    }

    /* 5) 运行状态：角度内环每 5ms，位置外环每 50ms。 */
    s_angleLoopCount++;
    if (s_angleLoopCount >= PENDULUM_ANGLE_LOOP_PERIOD_MS)
    {
        s_angleLoopCount = 0U;

        AnglePID.Actual = (float)Angle;
        PID_Update(&AnglePID);
        /* PID 输出已在 ±100 内限幅；Motor_SetPWM 内部再做一次安全限幅。 */
        Motor_SetPWM((int8_t)AnglePID.Out);
        s_angleLoopUpdated = 1U;
    }

    s_positionLoopCount++;
    if (s_positionLoopCount >= PENDULUM_POSITION_LOOP_PERIOD_MS)
    {
        s_positionLoopCount = 0U;

        LocationPID.Actual = (float)Location;
        PID_Update(&LocationPID);
        /* 外环输出修正内环目标角度，组成串级 PID；符号与原程序一致。 */
        AnglePID.Target = (float)CENTER_ANGLE - LocationPID.Out;
        s_positionLoopUpdated = 1U;
    }
}

/**
  * 函    数：K1 运行/停止切换
  * 参    数：无
  * 返 回 值：无
  * 说    明：在主循环调用。整个状态转换在临界区内完成，TIM1 中断不会看到
  *           半更新状态；停止立即切断电机，启动仅在 ADC 已校准、最近采样
  *           有效且角度处于安全区间内时被允许。
  */
void Pendulum_ToggleRun(void)
{
    uint32_t primask = Critical_Enter();

    if (RunState != 0U)
    {
        Pendulum_StopControl();
    }
    else if ((s_angleValid != 0U) && AD_IsReady() && Pendulum_IsAngleInRange(Angle))
    {
        Pendulum_StartControl();
    }
    else
    {
        /* 当前不满足启动条件：保持停止并确保硬件输出为 0。 */
        RunState = 0U;
        Motor_Stop();
        LED_OFF();
    }

    Critical_Exit(primask);
}

/**
  * 函    数：K2/K3 调整位置环目标
  * 参    数：steps 目标增量，K2=+408（正转一圈），K3=-408（反转一圈）
  * 返 回 值：无
  * 说    明：保持与原程序相同的 ±4080 限幅；在临界区内更新，避免与 TIM1
  *           中断中的位置环读取发生竞争。
  */
void Pendulum_TargetPositionStep(int16_t steps)
{
    float target;
    uint32_t primask = Critical_Enter();

    target = LocationPID.Target + (float)steps;
    if (target > (float)PENDULUM_POSITION_TARGET_LIMIT)
    {
        target = (float)PENDULUM_POSITION_TARGET_LIMIT;
    }
    if (target < -(float)PENDULUM_POSITION_TARGET_LIMIT)
    {
        target = -(float)PENDULUM_POSITION_TARGET_LIMIT;
    }
    LocationPID.Target = target;

    Critical_Exit(primask);
}

/**
  * 函    数：设置角度环 PID 参数（可选旋钮调参使用）
  * 参    数：kp/ki/kd 新的比例/积分/微分系数
  * 返 回 值：无
  * 说    明：默认不调用；调用时在临界区内一次更新三个系数，避免中断看到
  *           只更新了一部分参数的中间状态。
  */
void Pendulum_SetAngleTunings(float kp, float ki, float kd)
{
    uint32_t primask = Critical_Enter();

    AnglePID.Kp = kp;
    AnglePID.Ki = ki;
    AnglePID.Kd = kd;

    Critical_Exit(primask);
}

/**
  * 函    数：设置位置环 PID 参数（可选旋钮调参使用）
  * 参    数：kp/ki/kd 新的比例/积分/微分系数
  * 返 回 值：无
  */
void Pendulum_SetPositionTunings(float kp, float ki, float kd)
{
    uint32_t primask = Critical_Enter();

    LocationPID.Kp = kp;
    LocationPID.Ki = ki;
    LocationPID.Kd = kd;

    Critical_Exit(primask);
}

/**
  * 函    数：获取显示/诊断快照
  * 参    数：snapshot 输出缓冲区地址
  * 返 回 值：无
  * 说    明：在一个短临界区内复制 PID 参数/目标/输出和测量值，保证主循环
  *           OLED 不会读到中断更新过程中的半套数据。临界区只做内存复制，
  *           不包含 OLED/串口等慢操作。
  */
void Pendulum_GetSnapshot(Pendulum_Snapshot_t *snapshot)
{
    uint32_t primask;

    if (snapshot == NULL)
    {
        return;
    }

    primask = Critical_Enter();

    snapshot->angleKp = AnglePID.Kp;
    snapshot->angleKi = AnglePID.Ki;
    snapshot->angleKd = AnglePID.Kd;
    snapshot->angleTarget = AnglePID.Target;
    snapshot->angleOutput = AnglePID.Out;

    snapshot->positionKp = LocationPID.Kp;
    snapshot->positionKi = LocationPID.Ki;
    snapshot->positionKd = LocationPID.Kd;
    snapshot->positionTarget = LocationPID.Target;
    snapshot->positionOutput = LocationPID.Out;

    snapshot->angle = Angle;
    snapshot->location = Location;
    snapshot->running = RunState;
    snapshot->angleValid = s_angleValid;
    snapshot->angleLoopUpdated = s_angleLoopUpdated;
    snapshot->positionLoopUpdated = s_positionLoopUpdated;
    snapshot->safetyStopTriggered = s_safetyStopTriggered;
    snapshot->safetyStopCount = s_safetyStopCount;

    Critical_Exit(primask);
}
