"""固定状态顺序、单位、字段和输出约定。

这些常量对应第四阶段的任务契约；修改它们会改变模型语义，必须同步更新
文档、测试与结果。
"""

from __future__ import annotations

SCHEMA_VERSION = 1

# 状态顺序固定为 [theta, theta_dot, alpha, alpha_dot]。
STATE_ORDER: tuple[str, ...] = ("theta", "theta_dot", "alpha", "alpha_dot")
STATE_COLUMNS: tuple[str, ...] = (
    "theta_rad",
    "theta_dot_rad_s",
    "alpha_rad",
    "alpha_dot_rad_s",
)
STATE_UNITS: dict[str, str] = {
    "theta": "rad",
    "theta_dot": "rad/s",
    "alpha": "rad",
    "alpha_dot": "rad/s",
}
STATE_LABELS: dict[str, str] = {
    "theta": "横杆角度 θ (rad)",
    "theta_dot": "横杆角速度 dθ/dt (rad/s)",
    "alpha": "摆杆角度 α (rad)",
    "alpha_dot": "摆杆角速度 dα/dt (rad/s)",
}

CONTROL_COLUMN = "pwm_applied"
CONTROL_FULL_SCALE = 100.0
CONTROL_UNIT = "normalized_full_scale_pwm"
CONTROL_UNIT_DESCRIPTION = (
    "u = pwm_applied / 100.0；无量纲归一化 PWM 指令，"
    "±1.0 对应 pwm_applied = ±100 的满量程；不是实测电压、电流或转矩。"
)

SAMPLE_PERIOD_MS = 5
SAMPLE_PERIOD_S = 0.005
EXPECTED_DT_MS = 5

VALID_MASK_ALL = 0x0F
VALID_BIT_LABELS: tuple[tuple[int, str], ...] = (
    (0x01, "theta"),
    (0x02, "theta_dot"),
    (0x04, "alpha"),
    (0x08, "alpha_dot"),
)

# 这些列是任务要求的 CSV 字段；angle_loop_updated / position_loop_updated /
# all_state_valid 仅作只读审计与一致性交叉检查，不取代必需字段。
REQUIRED_COLUMNS: tuple[str, ...] = (
    "frame_seq",
    "stm32_timestamp_ms",
    *STATE_COLUMNS,
    "pwm_applied",
    "valid_mask",
    "pid_running",
    "status",
    "safety_stop_triggered",
    "seq_lost_before",
    "source_restart",
)
OPTIONAL_AUDIT_COLUMNS: tuple[str, ...] = (
    "angle_loop_updated",
    "position_loop_updated",
    "all_state_valid",
    "host_monotonic_ms",
    "host_time_iso",
)

SPLIT_NAMES: tuple[str, ...] = ("fit", "validation", "test")
SPLIT_LABELS: dict[str, str] = {
    "fit": "拟合集",
    "validation": "验证集",
    "test": "留出测试集",
}
SPLIT_FRACTIONS: dict[str, float] = {
    "fit": 0.70,
    "validation": 0.15,
    "test": 0.15,
}
SPLIT_PERCENTAGES: dict[str, int] = {"fit": 70, "validation": 15, "test": 15}

MULTISTEP_HORIZONS_STEPS: tuple[int, ...] = (20, 100, 200)

MODEL_PERSISTENCE = "persistence"
MODEL_NO_PWM = "linear_no_pwm"
MODEL_FULL = "linear_with_pwm"
MODEL_NAMES: tuple[str, ...] = (
    MODEL_PERSISTENCE,
    MODEL_NO_PWM,
    MODEL_FULL,
)
MODEL_LABELS: dict[str, str] = {
    MODEL_PERSISTENCE: "持久性模型",
    MODEL_NO_PWM: "无 PWM 线性模型",
    MODEL_FULL: "完整状态空间模型（含 PWM）",
}
MODEL_SHORT_LABELS: dict[str, str] = {
    MODEL_PERSISTENCE: "持久性",
    MODEL_NO_PWM: "无 PWM 线性",
    MODEL_FULL: "完整（含 PWM）",
}

# 过滤原因的固定优先级（用于主因统计）；所有适用原因仍会完整保存。
REJECTION_REASON_PRIORITY: tuple[str, ...] = (
    "missing_value",
    "malformed_value",
    "non_finite_value",
    "pwm_out_of_range",
    "invalid_state_mask",
    "inconsistent_all_state_valid",
    "pid_not_running",
    "safety_stop_triggered",
    "nonzero_status",
)
REJECTION_REASON_LABELS: dict[str, str] = {
    "missing_value": "必需字段缺失/为空",
    "malformed_value": "字段无法解析或取值非法",
    "non_finite_value": "状态为 NaN/Inf",
    "pwm_out_of_range": "PWM 超出 [-100, 100]",
    "invalid_state_mask": "valid_mask 不是四通道全有效（0x0F）",
    "inconsistent_all_state_valid": "all_state_valid 与 valid_mask 不一致",
    "pid_not_running": "PID 未处于运行态",
    "safety_stop_triggered": "保护停机事件帧",
    "nonzero_status": "status 含异常/锁存/未武装标志",
}
BOUNDARY_REASON_LABELS: dict[str, str] = {
    "filtered_row_gap": "相邻可用帧之间存在被过滤行",
    "sequence_gap": "frame_seq 不连续或 seq_lost_before > 0",
    "source_restart": "source_restart = 1",
    "timestamp_non_monotonic": "STM32 时间戳非递增（dt <= 0）",
    "timestamp_interval_anomaly": "STM32 时间戳间隔不等于 5 ms",
}

# 模型与结果定位。
MODEL_STATUS = "preliminary_candidate_not_validated_on_independent_physical_experiment"
ALIGNMENT_STATUS = "supported_by_firmware_order_and_frame_flags_not_independently_verified"

