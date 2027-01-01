"""回归指标、多步评估与输入/状态分布统计。

R² 定义为 ``1 - SSE / SST``，其中 SST 围绕**当前被评估子集真实目标**的
均值计算。若目标方差为零则 R² 记为 ``None``（JSON 中为 null）。
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from .constants import (
    CONTROL_COLUMN,
    MODEL_FULL,
    MODEL_NAMES,
    MODEL_NO_PWM,
    MODEL_PERSISTENCE,
    STATE_ORDER,
    STATE_UNITS,
)
from .dataset import RolloutWindows, horizon_seconds

StateMetrics = dict[str, dict[str, float | None]]


def _state_array(value: np.ndarray, name: str) -> np.ndarray:
    array = np.asarray(value, dtype=np.float64)
    if array.ndim != 2 or array.shape[1] != 4:
        raise ValueError(f"{name} 形状应为 (n, 4)，实际 {array.shape}")
    if array.shape[0] < 1:
        raise ValueError(f"{name} 不能为空")
    if not np.all(np.isfinite(array)):
        raise ValueError(f"{name} 含 NaN/Inf")
    return array


def regression_metrics(
    y_true: np.ndarray, y_pred: np.ndarray
) -> StateMetrics:
    """计算四个状态的 RMSE、MAE、R²（指标均基于全体被评估样本）。"""

    true = _state_array(y_true, "y_true")
    pred = _state_array(y_pred, "y_pred")
    if true.shape != pred.shape:
        raise ValueError(f"y_true 与 y_pred 形状不一致: {true.shape} vs {pred.shape}")

    error = pred - true
    rmse = np.sqrt(np.mean(error**2, axis=0))
    mae = np.mean(np.abs(error), axis=0)
    centered = true - true.mean(axis=0)
    sst = np.sum(centered**2, axis=0)
    sse = np.sum(error**2, axis=0)

    result: StateMetrics = {}
    for index, state in enumerate(STATE_ORDER):
        if sst[index] > 0.0:
            r2: float | None = float(1.0 - sse[index] / sst[index])
        else:
            r2 = None
        result[state] = {
            "rmse": float(rmse[index]),
            "mae": float(mae[index]),
            "r2": r2,
        }
    return result


def _normalize_horizons(horizons: Sequence[int], window_steps: int) -> list[int]:
    if isinstance(horizons, (str, bytes)):
        raise TypeError("horizons 必须为整数序列")
    normalized: list[int] = []
    for horizon in horizons:
        if isinstance(horizon, bool) or not isinstance(horizon, int):
            raise TypeError("horizons 中每项必须为整数")
        if horizon < 1 or horizon > window_steps:
            raise ValueError(
                f"horizon {horizon} 超出窗口长度 1..{window_steps}"
            )
        normalized.append(horizon)
    if not normalized:
        raise ValueError("至少需要一个 horizon")
    return sorted(set(normalized))


def evaluate_rollout_horizons(
    windows: RolloutWindows,
    predictions_by_model: Mapping[str, np.ndarray],
    horizons: Sequence[int],
) -> dict[str, Any]:
    """在相同滚动窗口集合上评估各模型、各预测步长的指标。

    所有 horizon 共用按最大步长构建的同一批窗口，指标取对应端点：
    ``horizon=h`` 比较 ``predictions[:, h-1, :]`` 与 ``target_states[:, h-1, :]``。
    这样 0.1/0.5/1 s 的误差可直接比较，且不存在短步长使用不同窗口的问题。
    """

    if not isinstance(windows, RolloutWindows):
        raise TypeError("windows 必须为 RolloutWindows")
    if not predictions_by_model:
        raise ValueError("至少需要一个模型的预测结果")
    horizon_steps = windows.horizon_steps
    evaluated_horizons = _normalize_horizons(horizons, horizon_steps)
    target = windows.target_states
    if target.ndim != 3 or target.shape[0] != windows.n_windows or target.shape[2] != 4:
        raise ValueError(f"windows.target_states 形状异常: {target.shape}")
    if not np.all(np.isfinite(target)):
        raise ValueError("windows.target_states 含 NaN/Inf")

    for model_name, prediction in predictions_by_model.items():
        array = np.asarray(prediction, dtype=np.float64)
        if array.shape != target.shape:
            raise ValueError(
                f"模型 {model_name} 预测形状应为 {target.shape}，实际 {array.shape}"
            )
        if not np.all(np.isfinite(array)):
            raise ValueError(f"模型 {model_name} 预测含 NaN/Inf")

    by_horizon: dict[str, Any] = {}
    for horizon in evaluated_horizons:
        index = horizon - 1
        models: dict[str, StateMetrics] = {}
        for model_name, prediction in predictions_by_model.items():
            array = np.asarray(prediction, dtype=np.float64)
            models[model_name] = regression_metrics(
                target[:, index, :], array[:, index, :]
            )
        by_horizon[str(horizon)] = {
            "seconds": horizon_seconds(horizon),
            "n_samples": windows.n_windows,
            "models": models,
        }

    return {
        "n_windows": windows.n_windows,
        "window_steps": horizon_steps,
        "horizon_steps": evaluated_horizons,
        "horizon_seconds": [horizon_seconds(value) for value in evaluated_horizons],
        "window_selection": (
            "all sliding windows of length window_steps inside one experiment/"
            "one split/one contiguous segment"
        ),
        "endpoint_definition": (
            "horizon h uses predictions[:, h-1, :] and target_states[:, h-1, :] "
            "from the same window set"
        ),
        "state_order": list(STATE_ORDER),
        "by_horizon": by_horizon,
    }


def per_step_rmse(
    targets: np.ndarray, predictions: np.ndarray
) -> np.ndarray:
    """返回 ``(H, 4)``：每个未来步长上、全部窗口的 RMSE 随步长曲线。"""

    target = np.asarray(targets, dtype=np.float64)
    prediction = np.asarray(predictions, dtype=np.float64)
    if target.ndim != 3 or target.shape[2] != 4:
        raise ValueError(f"targets 形状应为 (W, H, 4)，实际 {target.shape}")
    if prediction.shape != target.shape:
        raise ValueError(
            f"predictions 形状应与 targets 相同 {target.shape}，实际 {prediction.shape}"
        )
    if target.shape[0] < 1 or target.shape[1] < 1:
        raise ValueError("滚动预测数组不能为空")
    error = prediction - target
    return np.sqrt(np.mean(error**2, axis=0))


def summarize_series(values: np.ndarray) -> dict[str, float | int]:
    """一维数值分布：均值、总体标准差、范围与分位数。"""

    array = np.asarray(values, dtype=np.float64).reshape(-1)
    if array.size == 0:
        raise ValueError("不能对空序列做分布统计")
    if not np.all(np.isfinite(array)):
        raise ValueError("分布统计输入含 NaN/Inf")
    quantiles = np.quantile(array, [0.01, 0.05, 0.25, 0.50, 0.75, 0.95, 0.99])
    return {
        "n": int(array.size),
        "mean": float(np.mean(array)),
        "std_ddof0": float(np.std(array, ddof=0)),
        "min": float(np.min(array)),
        "max": float(np.max(array)),
        "quantiles": {
            "p01": float(quantiles[0]),
            "p05": float(quantiles[1]),
            "p25": float(quantiles[2]),
            "p50": float(quantiles[3]),
            "p75": float(quantiles[4]),
            "p95": float(quantiles[5]),
            "p99": float(quantiles[6]),
        },
    }


def state_distribution(states: np.ndarray) -> dict[str, Any]:
    """按固定状态顺序汇总各状态的原始物理量分布。"""

    array = _state_array(states, "states")
    return {
        "n_rows": int(array.shape[0]),
        "states": {
            state: {
                "unit": STATE_UNITS[state],
                **summarize_series(array[:, index]),
            }
            for index, state in enumerate(STATE_ORDER)
        },
    }


def input_distribution(
    controls: np.ndarray, pwm_applied: np.ndarray
) -> dict[str, Any]:
    """汇总 u 与原始 PWM 计数的分布、零值/大幅值/饱和占比与直方图。"""

    u = np.asarray(controls, dtype=np.float64).reshape(-1)
    pwm = np.asarray(pwm_applied, dtype=np.int64).reshape(-1)
    if u.size == 0 or u.size != pwm.size:
        raise ValueError("controls 与 pwm_applied 长度必须一致且非空")
    if not np.all(np.isfinite(u)):
        raise ValueError("controls 含 NaN/Inf")
    if np.any(pwm < -100) or np.any(pwm > 100):
        raise ValueError("pwm_applied 必须在 [-100, 100] 内")
    histogram_values = np.bincount(pwm + 100, minlength=201)
    histogram = [
        {"pwm_applied": int(value - 100), "count": int(count)}
        for value, count in enumerate(histogram_values)
        if count > 0
    ]
    return {
        "n_rows": int(u.size),
        "definition": "u = pwm_applied / 100.0",
        "u": {
            "unit": "normalized_full_scale_pwm",
            **summarize_series(u),
        },
        CONTROL_COLUMN: {
            "unit": "PWM_count",
            "min": int(np.min(pwm)),
            "max": int(np.max(pwm)),
            "mean": float(np.mean(pwm)),
            "std_ddof0": float(np.std(pwm, ddof=0)),
            "unique_values": int(np.unique(pwm).size),
            "zero_count": int(np.sum(pwm == 0)),
            "nonzero_count": int(np.sum(pwm != 0)),
            "abs_ge_20_count": int(np.sum(np.abs(pwm) >= 20)),
            "abs_ge_50_count": int(np.sum(np.abs(pwm) >= 50)),
            "saturation_abs_100_count": int(np.sum(np.abs(pwm) >= 100)),
            "histogram": histogram,
        },
    }


def compare_models(metrics_by_model: Mapping[str, StateMetrics]) -> dict[str, Any]:
    """计算 PWM 增量贡献、无 PWM 相对持久性贡献及最优模型。"""

    state_names = list(STATE_ORDER)

    def reduction(candidate: str, baseline: str) -> dict[str, float | None]:
        result: dict[str, float | None] = {}
        for state in state_names:
            if candidate not in metrics_by_model or baseline not in metrics_by_model:
                result[state] = None
                continue
            candidate_rmse = metrics_by_model[candidate][state]["rmse"]
            baseline_rmse = metrics_by_model[baseline][state]["rmse"]
            if candidate_rmse is None or baseline_rmse is None or baseline_rmse <= 0.0:
                result[state] = None
            else:
                result[state] = float(
                    100.0 * (baseline_rmse - candidate_rmse) / baseline_rmse
                )
        return result

    best: dict[str, str | None] = {}
    for state in state_names:
        candidates = [
            (metrics_by_model[name][state]["rmse"], index, name)
            for index, name in enumerate(MODEL_NAMES)
            if name in metrics_by_model
            and metrics_by_model[name][state]["rmse"] is not None
        ]
        best[state] = min(candidates)[2] if candidates else None

    return {
        "rmse_reduction_with_pwm_vs_no_pwm_pct": reduction(
            MODEL_FULL, MODEL_NO_PWM
        ),
        "rmse_reduction_no_pwm_vs_persistence_pct": reduction(
            MODEL_NO_PWM, MODEL_PERSISTENCE
        ),
        "best_model_by_rmse": best,
        "interpretation": (
            "百分比为正表示前者 RMSE 更低；仅用于离线数值比较，"
            "不代表统计显著性、闭环性能或独立实物验证。"
        ),
    }

