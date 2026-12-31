#ifndef __STATE_CONFIG_H
#define __STATE_CONFIG_H

/*
 * 强化学习状态量采集参数集中配置
 * ---------------------------------------------------------------------------
 * 本阶段只做状态估计，不改变电机控制/PID/OLED。所有会影响物理量单位和
 * 噪声特性的参数都放在这里，便于按实物标定；改完重新编译烧录即可。
 *
 * 符号约定（默认值，可按机械安装方向修改）：
 *   - 横杆编码器：顺时针旋转计数增大（江协 PID 套件测试说明），默认 +1；
 *   - 摆杆角度：顺时针旋转 ADC 值增大（同一测试说明），默认 +1；
 *   - 横杆 theta 的零点默认为上电时的编码器位置（Location=0），可在运行时
 *     调用 State_CalibrateThetaZero() 在参考位置重新置零。
 *
 * 重要硬件事实（角度传感器）：
 *   - 本套件使用约 333° 有效行程的旋转电位器，正对自然下垂方向有约 27°
 *     盲区。进入盲区后滑环/抽头开路，ADC 读数会浮空并慢慢靠近中值；这个
 *     读数可能看起来像“竖直向上”（例如 1883 与 2010 只差 127 码），仅靠
 *     当前一次 ADC 值无法判断。
 *   - 本模块只能在确认摆杆处于有效测量区时初始化/重新初始化。正常使用
 *     时上电摆杆应竖直或至少在有效区；若从盲区上电且浮空值恰好落入下方
 *     的 ARM_WINDOW，仍可能被误武装。运行期进入盲区由轨道边界、工作包络
 *     （|alpha| 超限）和跳变判据共同捕获；锁存后必须调用 State_Reset()。
 *   - **State 的有效性只是数据质量标志，不是安全联锁**：PID 启停仍由
 *     Pendulum 自己的 Angle 窗口决定，本阶段未修改已验证控制逻辑。
 *     详见 docs/state.md。
 */

#include "Pendulum_Config.h"

/* ------------------------------ 采样周期 ------------------------------ */
/* 必须与 TIM1 控制节拍一致；State.c 中有编译期一致性检查。 */
#define STATE_SAMPLE_PERIOD_MS              1U
#define STATE_SAMPLE_PERIOD_S               (STATE_SAMPLE_PERIOD_MS * 0.001f)

/* -------------------------- 横杆编码器(theta) -------------------------- */
/* 编码器每圈计数；江协套件横杆旋转一整圈对应 408 计数，按实物可改。 */
#define STATE_ENCODER_COUNTS_PER_REV        408
/* 计数增大的方向为 theta 正方向：+1 或 -1。默认顺时针为正。 */
#define STATE_THETA_DIRECTION               1
/* 横杆角度零点（编码器累计计数，Location=0 为上电位置）。 */
#define STATE_THETA_ZERO_COUNTS             0
/*
 * 0：theta 为编码器累计的连续角度（单位 rad，可超过 ±π；默认，无折叠跳变）；
 * 1：theta 折叠到 [-π, π)（周期角；供希望使用周期状态的网络选择）。
 */
#define STATE_THETA_WRAP_ENABLE             0

/* --------------------- 摆杆角度传感器(alpha) --------------------- */
/*
 * ADC 计数/弧度。默认按标称值推导：
 *   有效行程 333° 对应 4095 个 ADC 码 -> 4095 / (333 * π / 180) ≈ 704.6 counts/rad。
 * 这是“初始配置”，不同传感器/安装/接线会有误差，必须按 docs/state.md 两点法标定。
 * 若更换传感器或发现角度幅值比例不对，只改这里（角度环中心仍用 CENTER_ANGLE）。
 */
#define STATE_ALPHA_ADC_COUNTS_PER_RAD      704.6f
/* ADC 增大方向为 alpha 正方向：+1 或 -1。默认顺时针倾斜为正。 */
#define STATE_ALPHA_DIRECTION               1
/*
 * 盲区/边界保护：ADC 原始码 <= 该值 或 >= (4095-该值) 时，认为传感器已靠到
 * 电阻轨道末端，立即锁存为 alpha 无效。正常工作时（摆杆接近竖直）不会触发；
 * 若进入下方盲区，会先经过此边界（或由下面的跳变判据捕获）。
 * 增大该值会牺牲更多有效角度范围；设为 0 时仅 0/4095 两个码触发。
 */
#define STATE_ALPHA_ADC_RAIL_GUARD          8U
/* 摆杆角速度物理上限（rad/s），用于识别盲区跳变/异常尖峰；100 rad/s ≈ 5729°/s。 */
#define STATE_ALPHA_MAX_RATE_RAD_S          100.0f
/*
 * 工作包络（rad）：|alpha| 超过该值即锁存 alpha 无效（0 表示关闭）。
 * 默认 2.618 rad = 150°，位于名义 ±π 盲区之前约 13.5°~19.5°：
 *   - 摆杆从竖直向盲区倒下时必然先越过 150°，因此即使没有采样到轨道末端、
 *     或盲区浮空值缓慢向中值漂移（每秒斜率低于跳变阈值），也能在进入盲区
 *     前锁存，避免“漂移回中值被当成有效角度”；
 *   - 代价是 ±(150°~166.5°) 附近的有效数据不再输出（对倒立平衡状态无影响）。
 * 如后续需要采集大角度/摆动数据，可在确认盲区物理边界与硬件偏置后提高，
 * 最高不应超过实测的有效行程边界；0 关闭会失去这层保护。
 */
#define STATE_ALPHA_VALID_ENVELOPE_RAD      2.618f
/*
 * ADC 短暂失效后恢复时：若连续丢失 N 个采样，上一有效样本到恢复样本的实际
 * 间隔为 (N+1) 个采样周期；跳变阈值按 min(N+1, 本宏) 个周期放大（每个周期
 * 仍按 MAX_RATE_RAD_S 计）。默认 10 表示最多放宽到 10×0.1=1.0 rad，超出封顶，
 * 避免几毫秒丢失期间的正常运动被误判，同时防止阈值无限放大而接受盲区跳变。
 * 范围 1..32。
 */
#define STATE_ALPHA_MAX_GAP_MS              10U
/*
 * 启动/Reset 后的“近竖直武装窗口”，同时是 K4 受控恢复的门限：
 * alpha 只有在 ADC 落在 CENTER_ANGLE ± 该值（约 ±5.2° @64 码）内才开始有效。
 * 目的：降低上电/Reset 时摆杆正处下方盲区、浮空 ADC 恰好落在中段却被当成
 *       有效初值的概率；同时保证正常竖直启动时 1 个样本内即开始输出有效 alpha。
 * 该窗口必须为正且不可关闭：alpha 重新武装和 K4 恢复都要求摆杆处于此近竖直
 * 有效区；需要更大容差时可增大幅值，但必须重新评估盲区误武装风险。
 * 注意：这不是盲区的绝对判据；盲区浮空值若恰好落入该窗口仍可能被误武装。
 */
#define STATE_ALPHA_ARM_WINDOW_COUNTS       64U

/* ------------------------- 横杆角速度 theta_dot ------------------------- */
/*
 * 用最近 N 个 1ms 的 Speed（编码器增量）做滑动平均，在同一固定窗口上求速度。
 * 408 计数/圈时单次 1ms 差分的量化台阶约 15.4 rad/s；N=10 后降为约 1.54 rad/s。
 * 窗口越大越平滑、延迟越大；N 允许 1..32。
 */
#define STATE_THETA_SPEED_WINDOW_MS         10U
/* 编码器单次 1ms 增量的合理上限（计数/1ms）；超过则判为尖峰/异常，丢弃该拍。
 * 25GA370 空载 620RPM ≈ 10.3 圈/s ≈ 4.2 计数/ms，默认 12 留约 2.8 倍余量。 */
#define STATE_THETA_MAX_SPEED_COUNTS_PER_MS 12
/* 横杆角速度一阶低通截止频率（Hz）。计算式 alpha_lpf = 1 - exp(-2π f T)。 */
#define STATE_THETA_DOT_LPF_CUTOFF_HZ       20.0f

/* ------------------------- 摆杆角速度 alpha_dot ------------------------- */
/*
 * alpha 的固定 1ms 前向差分，再做一阶低通；首次差分无效，第二次有效样本
 * 用原始差分初始化滤波器，避免从 0 慢慢爬升的启动偏差。
 * 截止频率越低越平滑、相位延迟越大。
 */
#define STATE_ALPHA_DOT_LPF_CUTOFF_HZ       20.0f

/* --------------------------- 1ms 计算耗时评估 --------------------------- */
/*
 * 默认关闭。置 1 后 State_Init() 打开 Cortex-M3 DWT CYCCNT，State_Update1ms()
 * 测量自身耗时并写入快照的 update_cycles_last/max。用于在实物上量化新增
 * 中断开销；不改变状态滤波或控制逻辑。
 */
#ifndef STATE_TIMING_PROFILE_ENABLE
#define STATE_TIMING_PROFILE_ENABLE         0
#endif

/* 结构约束（编译期检查也在 State.c 中给出更明确的报错） */
#if (STATE_ENCODER_COUNTS_PER_REV < 1)
#error "STATE_ENCODER_COUNTS_PER_REV must be >= 1"
#endif
#if (STATE_THETA_SPEED_WINDOW_MS < 1U) || (STATE_THETA_SPEED_WINDOW_MS > 32U)
#error "STATE_THETA_SPEED_WINDOW_MS must be in 1..32"
#endif
#if (STATE_ALPHA_ADC_RAIL_GUARD > 512U)
#error "STATE_ALPHA_ADC_RAIL_GUARD is too large"
#endif
#if (STATE_ALPHA_ARM_WINDOW_COUNTS < 1U) || (STATE_ALPHA_ARM_WINDOW_COUNTS > 2048U)
#error "STATE_ALPHA_ARM_WINDOW_COUNTS must be in 1..2048 (arming and K4 recovery)"
#endif
#if (STATE_ALPHA_MAX_GAP_MS < 1U) || (STATE_ALPHA_MAX_GAP_MS > 32U)
#error "STATE_ALPHA_MAX_GAP_MS must be in 1..32"
#endif
#if (STATE_THETA_DIRECTION != 1) && (STATE_THETA_DIRECTION != -1)
#error "STATE_THETA_DIRECTION must be +1 or -1"
#endif
#if (STATE_ALPHA_DIRECTION != 1) && (STATE_ALPHA_DIRECTION != -1)
#error "STATE_ALPHA_DIRECTION must be +1 or -1"
#endif
#if (STATE_SAMPLE_PERIOD_MS < 1U)
#error "STATE_SAMPLE_PERIOD_MS must be >= 1"
#endif

#endif
