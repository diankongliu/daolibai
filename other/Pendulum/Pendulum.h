#ifndef __PENDULUM_H
#define __PENDULUM_H

#include <stdint.h>
#include "PID.h"
#include "Pendulum_Config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 倒立摆核心业务层
 * ---------------------------------------------------------------------------
 * 原始程序把状态变量、PID 结构体和 TIM1 中断业务全部写在 main.c 中；
 * 本移植将其独立到 Pendulum.c，保持原有串级位置式 PID 结构与执行周期：
 *   - 1ms：按键扫描、角度采样、编码器增量采样、累计位置、超限保护；
 *   - 5ms：角度内环 PID + 电机 PWM 输出；
 *   - 50ms：位置外环 PD + 修正角度内环目标。
 * 所有控制状态转换与 PID 历史状态均在 TIM1 中断上下文或主循环的短临界区
 * 内完成；主循环只通过 Pendulum_GetSnapshot() 获取一致快照用于 OLED 显示。
 */

/* 运行状态快照：供主循环 OLED 显示和调试使用，字段在同一临界区内复制。 */
typedef struct
{
    float    angleKp;
    float    angleKi;
    float    angleKd;
    float    angleTarget;
    float    angleOutput;

    float    positionKp;
    float    positionKi;
    float    positionKd;
    float    positionTarget;
    float    positionOutput;

    uint16_t angle;          /* 最近一次有效 ADC 角度值（与原 OLED Act 一致） */
    int32_t  location;       /* 累计位置（int32_t，与原 OLED Act 一致） */
    uint8_t  running;        /* 1=运行，0=停止 */
    uint8_t  angleValid;     /* 1=最近一次 ADC 采样有效 */

    /*
     * 遥测同拍对齐/诊断字段：前三个标志仅反映最近一次 1ms 控制任务，safetyStopCount
     * 为累计事件计数。它们不参与控制逻辑，不改变 PID/安全行为。
     */
    uint8_t  angleLoopUpdated;    /* 1=本拍执行了角度内环并调用 Motor_SetPWM() */
    uint8_t  positionLoopUpdated; /* 1=本拍执行了位置外环 PID */
    uint8_t  safetyStopTriggered; /* 1=本拍因 ADC 失败/角度越界触发保护停机 */
    /*
     * 自 Pendulum_Init 起触发的保护停机次数（uint32 回绕）。只增不减，不参与控制；
     * 遥测据此把落在两个 5ms 采样点之间的保护停机事件保留到下一帧报告。
     */
    uint32_t safetyStopCount;
} Pendulum_Snapshot_t;

/*
 * 兼容/调试用全局变量（与原始 main.c 同名）。
 * 主循环不要直接写 RunState/AnglePID/LocationPID，也不要直接读半更新状态；
 * 使用下面的函数接口。ISR 只读/写自己的状态，主循环修改时经临界区保护。
 */
extern volatile uint16_t Angle;
extern volatile int16_t  Speed;
extern volatile int32_t  Location;
extern volatile uint8_t  RunState;
extern PID_t             AnglePID;
extern PID_t             LocationPID;

/* 启动时调用一次（应在 LED/Motor/AD 初始化之后、Timer_Init() 之前）。 */
void Pendulum_Init(void);

/* TIM1 1ms 中断任务；只能由 HAL_TIM_PeriodElapsedCallback 调用，禁止在主循环调用。 */
void Pendulum_Update1ms(void);

/* K1：运行/停止切换。停止立即生效并清 PID 历史；启动前检查角度有效且处于安全区间。 */
void Pendulum_ToggleRun(void);

/* K2/K3：位置目标增减（调用方传 +408/-408），内部按 ±4080 限幅。 */
void Pendulum_TargetPositionStep(int16_t steps);

/* 可选电位器调参接口（默认不启用）：在临界区内更新 PID 参数。 */
void Pendulum_SetAngleTunings(float kp, float ki, float kd);
void Pendulum_SetPositionTunings(float kp, float ki, float kd);

/* 复制一份一致的显示/诊断快照；snapshot 为空时直接返回。 */
void Pendulum_GetSnapshot(Pendulum_Snapshot_t *snapshot);

#ifdef __cplusplus
}
#endif

#endif
