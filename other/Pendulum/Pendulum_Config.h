#ifndef __PENDULUM_CONFIG_H
#define __PENDULUM_CONFIG_H

/*
 * 倒立摆控制参数集中配置
 * ---------------------------------------------------------------------------
 * 1. 机械中值、安全区间、PID 参数、目标步进等全部集中在此，便于实物校准。
 * 2. 下列默认值与原标准库工程 15-倒立摆 一致，未经实物验证请勿随意修改。
 * 3. 本文件只放编译期常量；运行期状态在 Pendulum.c 中维护。
 */

/* ------------------------------ 控制周期 ------------------------------ */
#define PENDULUM_CONTROL_PERIOD_MS          1U      /* TIM1 更新中断：1ms */
#define PENDULUM_ANGLE_LOOP_PERIOD_MS       5U      /* 角度内环：每 5ms 一次 */
#define PENDULUM_POSITION_LOOP_PERIOD_MS    50U     /* 位置外环：每 50ms 一次 */

/* --------------------------- 机械中值与安全区间 --------------------------- */
/* 摆杆竖直向上的 ADC 中值；需按实物在约 1900~2200 之间校准 */
#define CENTER_ANGLE                        2010
/* 中心区间半宽；只有 (CENTER_ANGLE-CENTER_RANGE, CENTER_ANGLE+CENTER_RANGE)
 * 严格开区间内才允许运行，与原始程序判断边界的方式一致。 */
#define CENTER_RANGE                        500

#define PENDULUM_ANGLE_MIN                  (CENTER_ANGLE - CENTER_RANGE)
#define PENDULUM_ANGLE_MAX                  (CENTER_ANGLE + CENTER_RANGE)

/* ------------------------------ 角度内环 PID ------------------------------ */
#define ANGLE_PID_KP                        0.28f
#define ANGLE_PID_KI                        0.01f
#define ANGLE_PID_KD                        0.36f

/* ------------------------------ 位置外环 PID ------------------------------ */
#define LOCATION_PID_KP                     0.4f
#define LOCATION_PID_KI                     0.0f
#define LOCATION_PID_KD                     4.0f

/* ------------------------------ 输出与目标限幅 ------------------------------ */
#define PENDULUM_PID_OUT_MAX                100.0f
#define PENDULUM_PID_OUT_MIN                (-100.0f)
#define PENDULUM_MOTOR_PWM_MAX              100

/* K2/K3 每按一次位置目标增减 408（横杆一圈），位置目标限制在 ±4080（10 圈） */
#define PENDULUM_POSITION_TARGET_STEP       408
#define PENDULUM_POSITION_TARGET_LIMIT      4080

/* --------------------------- 电位器调参（默认关闭） --------------------------- */
/*
 * 原始工程中已把旋钮调参代码注释掉，本移植默认保持关闭。
 * 如需在台架上尝试，最多只打开下面一个宏：
 *   角度环：Kp/Ki/Kd = RP1/RP2/RP3 / 4095 * 1
 *   位置环：Kp/Ki = RP1/RP2 / 4095 * 1，Kd = RP3 / 4095 * 9
 * 调参输入会通过 Pendulum_Set*Tunings() 在临界区内更新，避免与 1ms 中断竞争。
 * 注意：打开旋钮调参会覆盖已验证的默认 PID 参数，不属于默认控制基准。
 */
#define PENDULUM_RP_TUNE_ANGLE_LOOP         0
#define PENDULUM_RP_TUNE_POSITION_LOOP      0

#if ((PENDULUM_RP_TUNE_ANGLE_LOOP + PENDULUM_RP_TUNE_POSITION_LOOP) > 1)
#error "PENDULUM_RP_TUNE_ANGLE_LOOP 与 PENDULUM_RP_TUNE_POSITION_LOOP 最多只能启用一个"
#endif

#endif
