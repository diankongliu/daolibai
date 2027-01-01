"""测试数据构造辅助函数（不修改真实 CSV）。"""

from __future__ import annotations

import csv
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np

from identification.constants import REQUIRED_COLUMNS

DEFAULT_COLUMNS: tuple[str, ...] = tuple(REQUIRED_COLUMNS) + (
    "all_state_valid",
    "angle_loop_updated",
    "position_loop_updated",
)


def default_state(index: int) -> tuple[float, float, float, float]:
    """随行号平滑变化的四维状态，便于追踪泄漏/顺序。"""

    return (
        0.01 * index,
        -0.002 * index,
        0.0005 * index + 0.01,
        0.003 * index - 0.02,
    )


def make_row(
    index: int,
    *,
    state: Sequence[float] | None = None,
    pwm_applied: int = 0,
    frame_seq: int | None = None,
    timestamp_ms: int | None = None,
    valid_mask: int = 0x0F,
    pid_running: int = 1,
    status: int = 0,
    safety_stop_triggered: int = 0,
    seq_lost_before: int = 0,
    source_restart: int = 0,
    all_state_valid: int | None = None,
    angle_loop_updated: int | None = 1,
    position_loop_updated: int | None = 0,
) -> dict[str, Any]:
    """构造一行符合 recorder.py 列语义的最小 CSV 记录。"""

    state_values = list(state) if state is not None else list(default_state(index))
    if all_state_valid is None:
        all_state_valid = 1 if valid_mask == 0x0F else 0
    return {
        "frame_seq": index + 1 if frame_seq is None else frame_seq,
        "stm32_timestamp_ms": (index + 1) * 5 if timestamp_ms is None else timestamp_ms,
        "theta_rad": state_values[0],
        "theta_dot_rad_s": state_values[1],
        "alpha_rad": state_values[2],
        "alpha_dot_rad_s": state_values[3],
        "pwm_applied": pwm_applied,
        "valid_mask": valid_mask,
        "pid_running": pid_running,
        "status": status,
        "safety_stop_triggered": safety_stop_triggered,
        "seq_lost_before": seq_lost_before,
        "source_restart": source_restart,
        "all_state_valid": all_state_valid,
        "angle_loop_updated": angle_loop_updated,
        "position_loop_updated": position_loop_updated,
    }


def make_rows(
    n_rows: int,
    *,
    pwm_sequence: Sequence[int] | None = None,
    state_fn: Any = None,
) -> list[dict[str, Any]]:
    """生成 n_rows 行连续、全有效的记录；可自定义 PWM/状态。"""

    rows: list[dict[str, Any]] = []
    for index in range(n_rows):
        pwm = 0 if pwm_sequence is None else int(pwm_sequence[index])
        state = None if state_fn is None else state_fn(index)
        rows.append(make_row(index, state=state, pwm_applied=pwm))
    return rows


def write_rows(
    path: str | Path,
    rows: Sequence[Mapping[str, Any]],
    *,
    columns: Sequence[str] | None = None,
) -> Path:
    """写 UTF-8 CSV（测试临时文件用），保持字段顺序。"""

    csv_path = Path(path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(columns) if columns is not None else list(rows[0].keys())
    with csv_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({name: row.get(name, "") for name in fieldnames})
    return csv_path


def make_linear_system(
    n_samples: int = 600,
    *,
    seed: int = 20261231,
) -> tuple[
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
]:
    """返回 ``(A, B, c, states, controls)``：精确线性系统、无噪声。

    ``states`` 形状为 ``(n_samples + 1, 4)``，``controls`` 为 ``(n_samples,)``；
    第 k 个转移为 ``states[k+1] = A states[k] + B controls[k] + c``。
    """

    A = np.array(
        [
            [0.990, 0.010, 0.000, 0.000],
            [-0.020, 0.980, 0.050, 0.000],
            [0.000, 0.000, 0.985, 0.010],
            [0.000, 0.000, -0.030, 0.970],
        ],
        dtype=np.float64,
    )
    B = np.array([[0.020], [0.100], [0.010], [0.200]], dtype=np.float64)
    c = np.array([[0.001], [-0.002], [0.0005], [-0.003]], dtype=np.float64)
    rng = np.random.default_rng(seed)
    # 独立、较宽幅度的输入保证设计矩阵满秩且状态被充分激励。
    controls = rng.uniform(-0.8, 0.8, size=n_samples)
    controls[::17] *= 0.2
    initial = np.array([0.2, -0.1, 0.08, 0.15], dtype=np.float64)
    states = np.empty((n_samples + 1, 4), dtype=np.float64)
    states[0] = initial
    for index in range(n_samples):
        states[index + 1] = (
            A @ states[index] + B[:, 0] * controls[index] + c[:, 0]
        )
    return A, B, c, states, controls


def make_proportional_system(
    n_rows: int,
    *,
    pwm_scale: float = 0.01,
) -> list[dict[str, Any]]:
    """生成长度 n_rows、各状态随行号变化且 PWM 周期变化的记录。"""

    pwm_sequence = [round(20.0 * np.sin(index / 7.0)) for index in range(n_rows)]
    return make_rows(n_rows, pwm_sequence=pwm_sequence)
