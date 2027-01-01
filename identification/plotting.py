"""生成单步/多步预测与误差曲线图（无界面 Agg 后端）。

图中所有时间轴均来自 STM32 ``timestamp_ms``；测试集时间轴相对于该图首个
预测目标/窗口起点。图内明确标注离线开环预测边界。
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from .constants import (
    MODEL_FULL,
    MODEL_LABELS,
    MODEL_NAMES,
    MODEL_NO_PWM,
    MODEL_PERSISTENCE,
    SAMPLE_PERIOD_S,
    STATE_LABELS,
    STATE_ORDER,
)
from .dataset import RolloutWindows, TransitionSet, horizon_seconds
from .evaluation import per_step_rmse

_MODEL_STYLES: dict[str, dict[str, object]] = {
    MODEL_FULL: {
        "color": "#1764ab",
        "linestyle": "-",
        "linewidth": 1.25,
        "label": MODEL_LABELS[MODEL_FULL],
    },
    MODEL_NO_PWM: {
        "color": "#d55e00",
        "linestyle": "--",
        "linewidth": 1.05,
        "label": MODEL_LABELS[MODEL_NO_PWM],
    },
    MODEL_PERSISTENCE: {
        "color": "#7a7a7a",
        "linestyle": ":",
        "linewidth": 1.05,
        "label": MODEL_LABELS[MODEL_PERSISTENCE],
    },
}


def _configure_matplotlib() -> None:
    plt.rcParams.update(
        {
            "font.sans-serif": [
                "Microsoft YaHei",
                "SimHei",
                "Noto Sans CJK SC",
                "WenQuanYi Zen Hei",
                "DejaVu Sans",
            ],
            "axes.unicode_minus": False,
            "figure.facecolor": "white",
            "axes.facecolor": "white",
            "savefig.facecolor": "white",
            "axes.edgecolor": "#4a4a4a",
            "axes.linewidth": 0.8,
            "grid.color": "#c8c8c8",
            "grid.linewidth": 0.55,
            "xtick.labelsize": 9,
            "ytick.labelsize": 9,
        }
    )


def _validate_single_step_predictions(
    transitions: TransitionSet, predictions: Mapping[str, np.ndarray]
) -> None:
    target = transitions.next_states
    if target.shape[0] < 1:
        raise ValueError("没有单步转移，无法绘图")
    for model_name in MODEL_NAMES:
        if model_name not in predictions:
            raise KeyError(f"缺少模型预测: {model_name}")
        array = np.asarray(predictions[model_name], dtype=np.float64)
        if array.shape != target.shape:
            raise ValueError(
                f"模型 {model_name} 单步预测形状应为 {target.shape}，实际 {array.shape}"
            )


def plot_single_step_comparison(
    transitions: TransitionSet,
    predictions: Mapping[str, np.ndarray],
    output_path: str | Path,
    *,
    split_label: str = "留出测试集",
) -> Path:
    """四状态真实曲线 vs 单步预测（持久性、无 PWM、完整模型）。"""

    _configure_matplotlib()
    _validate_single_step_predictions(transitions, predictions)
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    target = transitions.next_states
    time_s = (
        transitions.next_timestamps_ms - transitions.next_timestamps_ms[0]
    ) / 1000.0
    fig, axes = plt.subplots(2, 2, figsize=(14.2, 8.8), constrained_layout=False)
    handles_for_legend: list[object] = []
    labels_for_legend: list[str] = []

    for index, (state, axis) in enumerate(zip(STATE_ORDER, axes.flat)):
        true_handle = axis.plot(
            time_s,
            target[:, index],
            color="#111111",
            linewidth=1.5,
            label="真实状态",
            zorder=5,
        )[0]
        model_handles: dict[str, object] = {}
        for model_name in (MODEL_PERSISTENCE, MODEL_NO_PWM, MODEL_FULL):
            style = _MODEL_STYLES[model_name]
            model_handles[model_name] = axis.plot(
                time_s,
                predictions[model_name][:, index],
                color=style["color"],
                linestyle=style["linestyle"],
                linewidth=style["linewidth"],
                label=style["label"],
                alpha=0.95,
                zorder=3,
            )[0]
        if index == 0:
            handles_for_legend = [
                true_handle,
                model_handles[MODEL_FULL],
                model_handles[MODEL_NO_PWM],
                model_handles[MODEL_PERSISTENCE],
            ]
            labels_for_legend = [
                "真实状态",
                MODEL_LABELS[MODEL_FULL],
                MODEL_LABELS[MODEL_NO_PWM],
                MODEL_LABELS[MODEL_PERSISTENCE],
            ]
        axis.set_title(STATE_LABELS[state], fontsize=11.5, loc="left")
        axis.set_ylabel(STATE_LABELS[state].split(" (")[0], fontsize=9)
        axis.grid(True, alpha=0.55)
        axis.margins(x=0.004)
        if index >= 2:
            axis.set_xlabel("STM32 时间 / s（相对首个预测目标）", fontsize=9.5)

    axes[0, 0].legend(
        handles_for_legend,
        labels_for_legend,
        loc="best",
        fontsize=8.2,
        frameon=True,
        framealpha=0.92,
        borderpad=0.4,
        labelspacing=0.35,
    )
    fig.suptitle(
        f"{split_label}单步预测对比：真实状态 vs 三种模型",
        fontsize=15.5,
        fontweight="bold",
        y=0.985,
    )
    fig.text(
        0.5,
        0.012,
        "单步预测（0.005 s，教师强制）；STM32 时间戳；离线评估，不是闭环稳定性验证。",
        ha="center",
        va="bottom",
        fontsize=8.8,
        color="#555555",
    )
    fig.tight_layout(rect=(0.0, 0.035, 1.0, 0.955))
    fig.savefig(path, dpi=170, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_multi_step_rollout(
    windows: RolloutWindows,
    predictions_full: np.ndarray,
    horizons: Sequence[int],
    output_path: str | Path,
    *,
    window_index: int = 0,
    split_label: str = "留出测试集",
) -> Path:
    """对比真实轨迹与同一窗口、不同步长的完整模型开环滚动预测。"""

    _configure_matplotlib()
    if windows.n_windows < 1:
        raise ValueError("没有滚动窗口，无法绘图")
    if not 0 <= window_index < windows.n_windows:
        raise IndexError(f"window_index={window_index} 超出 0..{windows.n_windows - 1}")
    predictions = np.asarray(predictions_full, dtype=np.float64)
    if predictions.shape != windows.target_states.shape:
        raise ValueError(
            f"完整模型预测形状应为 {windows.target_states.shape}，实际 {predictions.shape}"
        )
    horizon_steps = windows.horizon_steps
    horizon_list = sorted({int(value) for value in horizons})
    if not horizon_list or min(horizon_list) < 1 or max(horizon_list) > horizon_steps:
        raise ValueError(f"horizons 必须位于 1..{horizon_steps}")
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    start_ms = int(windows.start_timestamps_ms[window_index])
    target_ms = windows.target_timestamps_ms[window_index]
    target_time_s = (target_ms - start_ms) / 1000.0
    full_time_s = np.concatenate([[0.0], target_time_s])
    true_trajectory = np.vstack(
        [
            windows.initial_states[window_index][None, :],
            windows.target_states[window_index],
        ]
    )

    colors = ["#2ca02c", "#e68600", "#1764ab", "#9467bd"]
    line_styles = ["--", "-.", "-", ":"]
    fig, axes = plt.subplots(
        5,
        1,
        figsize=(14.0, 11.2),
        sharex=True,
        gridspec_kw={"height_ratios": [1.0, 1.0, 1.0, 1.0, 0.55]},
    )

    for index, (state, axis) in enumerate(zip(STATE_ORDER, axes[:4])):
        axis.plot(
            full_time_s,
            true_trajectory[:, index],
            color="#111111",
            linewidth=1.6,
            label="真实状态",
            zorder=5,
        )
        for horizon_index, horizon in enumerate(horizon_list):
            short_time = full_time_s[: horizon + 1]
            short_states = np.concatenate(
                [
                    windows.initial_states[window_index][index][None],
                    predictions[window_index, :horizon, index],
                ]
            )
            axis.plot(
                short_time,
                short_states,
                color=colors[horizon_index % len(colors)],
                linestyle=line_styles[horizon_index % len(line_styles)],
                linewidth=1.35,
                marker="o",
                markevery=[horizon],
                markersize=4.2,
                label=f"{horizon_seconds(horizon):g} s（{horizon} 步）",
                zorder=4,
            )
        for horizon in horizon_list:
            axis.axvline(
                horizon_seconds(horizon),
                color="#a8a8a8",
                linestyle="--",
                linewidth=0.7,
                alpha=0.8,
                zorder=1,
            )
        axis.set_title(STATE_LABELS[state], fontsize=11.2, loc="left")
        axis.set_ylabel(STATE_LABELS[state].split(" (")[0], fontsize=9)
        axis.grid(True, alpha=0.5)
        axis.margins(x=0.003)

    axes[0].legend(
        loc="best",
        fontsize=8.5,
        frameon=True,
        framealpha=0.92,
        ncol=2,
        borderpad=0.35,
        labelspacing=0.3,
    )

    control_axis = axes[4]
    controls = windows.controls[window_index]
    control_axis.step(
        full_time_s[:-1],
        controls,
        where="post",
        color="#4a4a4a",
        linewidth=1.05,
        label="记录输入 u[k]",
    )
    control_axis.axhline(0.0, color="#999999", linewidth=0.6)
    control_axis.set_ylabel("u (-)", fontsize=9)
    control_axis.set_xlabel("STM32 时间 / s（相对窗口起点）", fontsize=9.5)
    control_axis.grid(True, alpha=0.5)
    control_limit = max(0.05, float(np.max(np.abs(controls))) * 1.2)
    control_axis.set_ylim(-control_limit, control_limit)
    for horizon in horizon_list:
        control_axis.axvline(
            horizon_seconds(horizon),
            color="#a8a8a8",
            linestyle="--",
            linewidth=0.7,
            alpha=0.8,
        )
    control_axis.set_xlim(-0.01, full_time_s[-1] + 0.01)

    fig.suptitle(
        f"{split_label}离线多步滚动预测：真实状态 vs 完整模型",
        fontsize=15.5,
        fontweight="bold",
        y=0.985,
    )
    fig.text(
        0.5,
        0.010,
        (
            f"固定窗口：第 {window_index + 1} 个 1 s 窗口（frame_seq={int(windows.start_frame_seq[window_index])}，"
            f"STM32={start_ms} ms）；窗口内使用记录 PWM，不重新注入真实状态；"
            "开环离线评估，非闭环稳定性验证。"
        ),
        ha="center",
        va="bottom",
        fontsize=8.7,
        color="#555555",
    )
    fig.tight_layout(rect=(0.0, 0.035, 1.0, 0.96))
    fig.savefig(path, dpi=170, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_rollout_error_curves(
    windows: RolloutWindows,
    predictions_by_model: Mapping[str, np.ndarray],
    horizons: Sequence[int],
    output_path: str | Path,
    *,
    split_label: str = "留出测试集",
) -> Path:
    """绘制不同模型 RMSE 随预测步长（0..1 s）的变化，纵轴为对数坐标。"""

    _configure_matplotlib()
    if windows.n_windows < 1:
        raise ValueError("没有滚动窗口，无法绘图")
    target = windows.target_states
    for model_name in MODEL_NAMES:
        if model_name not in predictions_by_model:
            raise KeyError(f"缺少模型预测: {model_name}")
        prediction = np.asarray(predictions_by_model[model_name], dtype=np.float64)
        if prediction.shape != target.shape:
            raise ValueError(
                f"模型 {model_name} 预测形状应为 {target.shape}，实际 {prediction.shape}"
            )
    horizon_steps = windows.horizon_steps
    horizon_list = sorted({int(value) for value in horizons})
    if not horizon_list or min(horizon_list) < 1 or max(horizon_list) > horizon_steps:
        raise ValueError(f"horizons 必须位于 1..{horizon_steps}")
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    step_seconds = np.arange(1, horizon_steps + 1, dtype=np.float64) * SAMPLE_PERIOD_S
    curves = {
        model_name: per_step_rmse(target, np.asarray(predictions_by_model[model_name]))
        for model_name in MODEL_NAMES
    }
    use_log = all(np.all(curve > 0.0) for curve in curves.values())

    fig, axes = plt.subplots(2, 2, figsize=(14.2, 8.8))
    for index, (state, axis) in enumerate(zip(STATE_ORDER, axes.flat)):
        for model_name in MODEL_NAMES:
            style = _MODEL_STYLES[model_name]
            axis.plot(
                step_seconds,
                curves[model_name][:, index],
                color=style["color"],
                linestyle=style["linestyle"],
                linewidth=1.25,
                label=style["label"],
                alpha=0.95,
            )
        for horizon in horizon_list:
            axis.axvline(
                horizon_seconds(horizon),
                color="#a8a8a8",
                linestyle="--",
                linewidth=0.75,
                alpha=0.85,
            )
        if use_log:
            axis.set_yscale("log")
        axis.set_title(STATE_LABELS[state], fontsize=11.5, loc="left")
        axis.set_ylabel("RMSE", fontsize=9)
        axis.grid(True, which="both", alpha=0.35)
        axis.set_xlim(0.0, horizon_steps * SAMPLE_PERIOD_S)
        if index >= 2:
            axis.set_xlabel("预测步长 / s（0.005 s/步）", fontsize=9.5)
        axis.set_xticks([horizon_seconds(value) for value in horizon_list])
        axis.set_xticklabels([f"{horizon_seconds(value):g} s" for value in horizon_list])

    axes[0, 0].legend(
        loc="best",
        fontsize=8.3,
        frameon=True,
        framealpha=0.92,
        borderpad=0.35,
        labelspacing=0.3,
    )
    fig.suptitle(
        f"{split_label}离线滚动预测 RMSE 随步长变化（对数纵轴）",
        fontsize=15.5,
        fontweight="bold",
        y=0.985,
    )
    fig.text(
        0.5,
        0.012,
        (
            "所有窗口使用记录 PWM；模型仅由自身预测与初始真实状态推进；"
            "误差随步长累积，离线开环结果不能当作真实闭环稳定性验证。"
        ),
        ha="center",
        va="bottom",
        fontsize=8.8,
        color="#555555",
    )
    fig.tight_layout(rect=(0.0, 0.035, 1.0, 0.955))
    fig.savefig(path, dpi=170, bbox_inches="tight")
    plt.close(fig)
    return path
