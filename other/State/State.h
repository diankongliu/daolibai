#ifndef __STATE_H
#define __STATE_H

#include <stdint.h>
#include <stdbool.h>

#include "State_Config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 倒立摆四维物理状态采集模块
 * ---------------------------------------------------------------------------
 * 状态向量（单位均为 SI）：
 *   theta     横杆角度                [rad]
 *   theta_dot 横杆角速度              [rad/s]
 *   alpha     摆杆相对竖直向上的角度  [rad]  （向上为 0；向下方向为盲区，
 *              ±π 不可测；默认有效包络 ±150°，实际可测名义范围约 -2.85..+2.96 rad）
 *   alpha_dot 摆杆角速度              [rad/s]
 *
 * 数据来源（不重复读外设）：
 *   theta      <- Pendulum 的累计位置 Location（TIM3 编码器）与每圈 408 计数配置
 *   theta_dot  <- Pendulum 的 1ms 编码器增量 Speed（滑动窗口 + 低通）
 *   alpha      <- Pendulum 的 ADC 原始角度 Angle（12 位，2010 为机械中值）
 *   alpha_dot  <- 对 alpha 做固定 1ms 差分后低通
 *   ADC 当前拍是否有效 <- Pendulum 快照中的 angleValid（不重新触发 ADC；
 *                       它只表示转换成功，物理盲区由 State 的边界/包络/跳变处理）
 *
 * 更新：由 Timer.c 的 TIM1 1ms 回调在 Pendulum_Update1ms() 之后调用
 *       State_Update1ms()；不得从主循环调用。State 的计算放在控制运算之后，
 *       且全部为固定次数的整数/浮点运算，不含 OLED、串口、HAL 阻塞调用。
 *
 * 重要：State 的有效位/锁存状态只是数据质量标志，不是电机安全联锁；本阶段
 *       没有修改 Pendulum 的启停与安全逻辑。盲区进入、数据失效时必须由上层
 *       停止采集；若需要安全联锁，应在后续阶段单独评审并修改控制层。
 *
 * 线程安全：ISR 写内部状态；任何上下文读取请使用 State_GetSnapshot()，
 *           它在短临界区内复制一致快照。State_Reset()/State_CalibrateThetaZero()
 *           也可从主循环安全调用。
 */

/* valid_mask 位定义：对应通道本拍是否有效。 */
#define STATE_VALID_THETA                   (1U << 0)
#define STATE_VALID_THETA_DOT               (1U << 1)
#define STATE_VALID_ALPHA                   (1U << 2)
#define STATE_VALID_ALPHA_DOT               (1U << 3)
#define STATE_VALID_ALL                     (STATE_VALID_THETA | STATE_VALID_THETA_DOT | \
                                             STATE_VALID_ALPHA | STATE_VALID_ALPHA_DOT)

/* status 位定义：异常/盲区诊断，供上位机或调试使用。 */
#define STATE_STATUS_ALPHA_BLIND_LATCHED    (1U << 0)  /* 传感器触边/疑似盲区，alpha 已锁存无效 */
#define STATE_STATUS_ALPHA_JUMP_LATCHED     (1U << 1)  /* 摆角或角速度跳变超限，alpha 已锁存无效 */
#define STATE_STATUS_THETA_SPIKE            (1U << 2)  /* 编码器单拍增量超限，theta/dot 已锁存无效 */
#define STATE_STATUS_ADC_SAMPLE_INVALID     (1U << 3)  /* 本拍 ADC 采样失败/超时；仅本拍有效 */
#define STATE_STATUS_ALPHA_NOT_ARMED        (1U << 4)  /* 尚未在近竖直窗口武装；仅本拍有效 */
#define STATE_STATUS_ALPHA_ENVELOPE_LATCHED (1U << 5)  /* |alpha| 超过工作包络，锁存无效 */
#define STATE_STATUS_REINIT_REQUIRED        (STATE_STATUS_ALPHA_BLIND_LATCHED | \
                                             STATE_STATUS_ALPHA_JUMP_LATCHED | \
                                             STATE_STATUS_ALPHA_ENVELOPE_LATCHED | \
                                             STATE_STATUS_THETA_SPIKE)

typedef struct
{
    float    theta;                 /* 横杆角度 [rad]；默认连续角度，可选折叠 */
    float    theta_dot;             /* 横杆角速度 [rad/s] */
    float    alpha;                 /* 摆杆相对竖直向上角度 [rad] */
    float    alpha_dot;             /* 摆杆角速度 [rad/s] */

    uint32_t sample_count;          /* 自 State_Init 起的 1ms 采样计数，满 2^32 回绕 */
    uint32_t update_cycles_last;    /* 本次 State_Update1ms 的 DWT 周期数；profile 关闭时恒 0 */
    uint32_t update_cycles_max;     /* 自 State_Init/State_Reset 起的最大周期数；profile 关闭时恒 0 */

    uint8_t  valid_mask;            /* STATE_VALID_* 位；只有对应位为 1 时数值才可用 */
    uint8_t  status;                /* STATE_STATUS_* 位；锁存位需 State_Reset() 清除 */
} State_Snapshot_t;

/* 初始化：应放在 Pendulum_Init() 之后、Timer_Init() 之前；会清零状态与计数。 */
void State_Init(void);

/* 1ms 状态更新：只能由 TIM1 中断中的 1ms 任务调用（Timer.c 已接入）。 */
void State_Update1ms(void);

/* 线程安全地复制四维状态及有效性/诊断信息；snapshot 为空时安全返回。 */
void State_GetSnapshot(State_Snapshot_t *snapshot);

/* 当四个通道都有效时返回 true（等价于一次快照 valid_mask==STATE_VALID_ALL）。 */
bool State_IsFullyValid(void);

/*
 * **受控恢复（K4 调用）**：只有同时满足以下条件才执行重置并返回 true：
 *   1) Pendulum 处于停止状态（RunState == 0）；
 *   2) 当前 ADC 采样有效（angleValid == 1）；
 *   3) 当前摆杆角度处于 CENTER_ANGLE ± STATE_ALPHA_ARM_WINDOW_COUNTS 的
 *      近竖直有效测量区（操作人员确认姿态后按 K4）。
 * 任一条件不满足则返回 false，不清除任何锁存/历史，也不会启动电机。
 * 成功时清空所有滑动窗口/滤波器/差分历史、alpha 锁存与 theta 尖峰锁存，
 * 并解除 alpha 武装；保留 sample_count 与 theta 零点标定。下一拍仍需近竖直
 * 样本重新武装 alpha；不自动解除异常锁存、不改变 RunState/LED/电机。
 * K4 按键路径在 main.c 主循环调用本函数；本函数本身也执行上述全部校验，
 * 因此直接调用也不能绕过“停机 + 近竖直”的门限。
 */
bool State_Reset(void);

/*
 * 把当前横杆位置（Location）设为 theta=0 的参考位置；可在任意参考姿态调用。
 * 只修改 State 内部零点，不改变 Pendulum.Location、K2/K3 目标或任何控制量。
 */
void State_CalibrateThetaZero(void);

#ifdef __cplusplus
}
#endif

#endif
