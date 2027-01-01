"""完整辨识流程：读取 → 质控 → 划分 → 拟合 → 单步/多步评估 → 输出。"""

from __future__ import annotations

import json
import platform
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np

from . import __version__
from .constants import (
    ALIGNMENT_STATUS,
    CONTROL_UNIT,
    CONTROL_UNIT_DESCRIPTION,
    MODEL_FULL,
    MODEL_NAMES,
    MODEL_NO_PWM,
    MODEL_PERSISTENCE,
    MODEL_STATUS,
    MULTISTEP_HORIZONS_STEPS,
    SAMPLE_PERIOD_MS,
    SAMPLE_PERIOD_S,
    SPLIT_LABELS,
    SPLIT_NAMES,
    STATE_COLUMNS,
    STATE_ORDER,
    STATE_UNITS,
)
from .data_quality import build_quality_report, load_experiments
from .dataset import (
    build_dataset,
    build_rollout_windows,
    horizon_seconds,
)
from .evaluation import (
    compare_models,
    evaluate_rollout_horizons,
    input_distribution,
    regression_metrics,
    state_distribution,
)
from .modeling import (
    LinearModel,
    eigen_analysis,
    fit_linear_model,
    model_diagnostics,
    rollout_persistence,
)
from .plotting import (
    plot_multi_step_rollout,
    plot_rollout_error_curves,
    plot_single_step_comparison,
)
from .reporting import build_report

OUTPUT_FILES: dict[str, str] = {
    "model": "model.json",
    "metrics": "metrics.json",
    "quality": "data_quality.json",
    "report": "report.md",
    "single_step_plot": "single_step_prediction_test.png",
    "multi_step_plot": "multi_step_rollout_test.png",
    "multi_step_error_plot": "multi_step_rmse_test.png",
}


def _write_json(path: Path, payload: Any) -> None:
    text = json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False)
    path.write_text(text + "\n", encoding="utf-8")


def _single_step_predictions(
    states: np.ndarray,
    controls: np.ndarray,
    model_no_pwm: LinearModel,
    model_full: LinearModel,
) -> dict[str, np.ndarray]:
    return {
        MODEL_PERSISTENCE: states.copy(),
        MODEL_NO_PWM: model_no_pwm.predict_one_step(states),
        MODEL_FULL: model_full.predict_one_step(states, controls),
    }


def _rollout_predictions(
    initial_states: np.ndarray,
    controls: np.ndarray,
    model_no_pwm: LinearModel,
    model_full: LinearModel,
) -> dict[str, np.ndarray]:
    horizon = int(controls.shape[1])
    return {
        MODEL_PERSISTENCE: rollout_persistence(initial_states, horizon),
        MODEL_NO_PWM: model_no_pwm.rollout(initial_states, controls),
        MODEL_FULL: model_full.rollout(initial_states, controls),
    }


def _dataset_versions() -> dict[str, str]:
    return {
        "identification": __version__,
        "python": platform.python_version(),
        "numpy": np.__version__,
        "matplotlib": matplotlib.__version__,
    }


def _build_model_document(
    *,
    quality: dict[str, Any],
    bundle: Any,
    model_full: LinearModel,
    model_no_pwm: LinearModel,
    fit_transition_count: int,
) -> dict[str, Any]:
    eigenvalues = eigen_analysis(model_full.A)
    totals = quality["totals"]
    usable = int(totals["usable_rows"])
    angle_true = int(totals["angle_loop_updated_true"])
    angle_fraction = (angle_true / usable) if usable else None
    timing_regular_all = all(
        entry["stm32_timing"]["nonincreasing_interval_count"] == 0
        and entry["stm32_timing"]["nonperiodic_interval_count"] == 0
        for entry in quality["files"]
    )
    n_files = len(quality["files"])
    angle_present = int(totals["angle_loop_updated_field_present"])
    all_theta = np.concatenate(
        [bundle.rows[split].states[:, 0] for split in SPLIT_NAMES]
    )
    theta_min = float(np.min(all_theta))
    theta_max = float(np.max(all_theta))
    theta_turns = (theta_max - theta_min) / (2.0 * np.pi)
    fit_pwm = np.asarray(bundle.rows["fit"].pwm_applied, dtype=np.int64)
    fit_rows = int(fit_pwm.size)
    fit_std_u = float(np.std(bundle.rows["fit"].controls, ddof=0)) if fit_rows else 0.0
    fit_abs20 = int(np.sum(np.abs(fit_pwm) >= 20))
    fit_saturation = int(np.sum(np.abs(fit_pwm) >= 100))
    full_angle_support = (
        angle_present == usable
        and angle_fraction is not None
        and angle_fraction == 1.0
    )
    if full_angle_support:
        alignment_conclusion = (
            "本数据采用当前帧 u[k] 对应下一帧 s[k+1]；该对齐由固件顺序与本次逐帧标志支持，"
            "但应视为候选对齐，仍未独立验证。"
        )
    else:
        alignment_conclusion = (
            "本数据仍采用当前帧 u[k] 对应下一帧 s[k+1]；该对齐主要由固件顺序支持，"
            "本次逐帧 angle_loop_updated 标志只提供部分或缺失的日志证据，"
            "应视为候选对齐，仍未独立验证。"
        )

    if n_files == 1:
        data_scope = "1 个实验文件"
    else:
        data_scope = f"{n_files} 个实验文件"

    alignment = {
        "formula": "s[k+1] = Ad @ s[k] + Bd @ u[k] + c",
        "input_index": "u[k] = current frame pwm_applied[k] / 100.0",
        "state_index": "s[k] = current frame four-dimensional state",
        "target_index": "s[k+1] = next frame state, 5 ms later",
        "status": ALIGNMENT_STATUS,
        "independently_verified": False,
        "independently_verified_note": (
            "尚未通过独立实物同步测量/独立实验验证模型输入对齐；当前依据为"
            "固件执行顺序、逐帧 angle_loop_updated 标志和 STM32 时间戳，"
            "不是仅凭拟合优度选定对齐。"
        ),
        "firmware_execution_order": [
            {
                "step": 1,
                "function": "Pendulum_Update1ms()",
                "source": "other/Timer/Timer.c:34-43 ; other/Pendulum/Pendulum.c:177-254",
                "evidence": (
                    "先读取 ADC/编码器/编码器增量并做安全判断；运行时每 5 ms 执行"
                    "角度内环 PID 并 Motor_SetPWM()，之后执行 50 ms 位置外环。"
                ),
            },
            {
                "step": 2,
                "function": "State_Update1ms()",
                "source": "other/State/State.c:248-255",
                "evidence": (
                    "在控制之后计算四维状态，但只读取 Pendulum 快照中控制前已经完成"
                    "的传感器采样；不重新触发 ADC/编码器。"
                ),
            },
            {
                "step": 3,
                "function": "Telemetry_Task1ms() → Telemetry_CaptureSample()",
                "source": "other/Telemetry/Telemetry.c:190-245,309-368",
                "evidence": (
                    "每 5 ms 在同一临界区读取状态快照与 Motor_GetAppliedPWM()；"
                    "因此同帧 s 是控制前传感器基础上的估计，u 是控制后实际写入的"
                    "占空比指令（angle_loop_updated=1 时为本拍新值）。"
                ),
            },
            {
                "step": 4,
                "function": "Motor_SetPWM() / Motor_Stop()",
                "source": "other/Motor/Motor.c:61-88,97-108",
                "evidence": (
                    "先把限幅后的 PWM 写入方向脚/CCR，再记录 pwm_applied；"
                    "pwm_applied 是施加在驱动上的有符号指令，不是实测电流或转矩。"
                ),
            },
        ],
        "causal_chain": (
            "本拍先采样传感器 → 本拍 PID 计算并更新/保持 PWM → 本拍计算 State 并"
            "记录 (s[k], u[k])；u[k] 在随后的 5 ms 区间作用于系统，"
            "下一帧得到 s[k+1]。"
        ),
        "evidence_this_dataset": {
            "usable_frames": usable,
            "angle_loop_updated_true_frames": angle_true,
            "angle_loop_updated_fraction": angle_fraction,
            "angle_loop_updated_field_present": angle_present,
            "position_loop_updated_true_frames": int(
                totals["position_loop_updated_true"]
            ),
            "stm32_timestamps_regular_all_files": timing_regular_all,
            "expected_interval_ms": SAMPLE_PERIOD_MS,
        },
        "caveats": [
            "尚无独立实物同步测量证明控制环与遥测网格始终相位一致，也无帧间隐藏控制/重启的完整事件流。",
            (
                "输入保持假设依赖每个 5 ms 转移内 PWM 不被其他 1 ms 更新、停机或位置目标变化改变；"
                f"本次数据 {angle_true}/{usable} 帧带 angle_loop_updated=1，仅为日志层面支持，"
                "不是独立实物验证。"
            ),
            "theta_dot 含 10 ms 窗口与 20 Hz 低通，alpha_dot 含 1 ms 差分与 20 Hz 低通；状态存在滤波历史，不保证四维状态具有严格 5 ms 马尔可夫性。",
            "pwm_applied 到实际电压/转矩/加速度的映射、电机功率级延迟、传感器比例/零位/方向均未在本阶段标定。",
            "K2/K3 位置目标变化、两帧之间的短暂停机/重启等隐藏操作无法由现有遥测完整重构。",
        ],
        "conclusion": alignment_conclusion,
    }

    limitations = [
        "本模型是初步候选模型，尚未通过独立实物实验验证；不得据此宣称实物稳定、可安全控制或可直接用于强化学习训练。",
        (
            f"数据仅有 {data_scope}、总可用 {usable} 帧；"
            "未见独立外部实验留出；默认按每个文件内部时间切分，各子集仍共享同一批运行记录，"
            "测试误差可能因时间相关性而偏乐观，也未包含系统启动/停机/操作的完整事件流。"
        ),
        (
            f"theta 为连续旋转横杆角度，本次原始范围约 {theta_min:.2f}..{theta_max:.2f} rad"
            f"（跨度约 {theta_turns:.2f} 圈）；以原始 theta 为线性特征的 LTI 模型无法完整表达"
            "旋转/周期非线性。"
        ),
        "输入 u 来自固定 PID 的闭环输出，与状态强相关，不是独立宽频激励；回归系数不能自动解释为可干预的因果动力学。",
        (
            f"有效输入幅度有限：拟合集 u 标准差 {fit_std_u:.4g}，|PWM|≥20 的帧为 "
            f"{fit_abs20}/{fit_rows}，饱和 |PWM|≥100 的帧为 {fit_saturation}；"
            "大信号与非线性区域覆盖不足。"
        ),
        "四维状态中的角速度估计带滤波延迟和历史状态，可能造成一步残差自相关，并使长步长滚动误差累积。",
        "编码器/12 位 ADC 量化、差分噪声及有限采样率构成观测误差下限；本数据 alpha_dot 单步 R² 明显低于其他状态，与角速度测量噪声较大的现象一致。",
        "pwm_applied 是占空比指令，不是实测电压、电流或转矩；Bd 仅为本数据口径下的经验输入系数。",
        "初版线性模型在多步开环预测中误差增长，且含 PWM 模型并不在所有步长/状态上优于基准；不应把离线滚动预测当作闭环稳定性验证。",
        "Ad 特征值接近单位圆不能证明倒立摆开环稳定；倒立摆开环本身可能不稳定，系统又是在 PID 闭环数据上辨识的。",
    ]

    return {
        "schema_version": 1,
        "model_type": "discrete_affine_linear_state_space",
        "status": MODEL_STATUS,
        "status_note": (
            "初步候选模型：仅完成离线辨识与验证；尚未通过独立实物实验验证。"
            "不用于实物控制，不推进强化学习。"
        ),
        "equation": "s[k+1] = Ad @ s[k] + Bd @ u[k] + c",
        "state_order": list(STATE_ORDER),
        "state_columns": list(STATE_COLUMNS),
        "state_units": dict(STATE_UNITS),
        "control": {
            "name": "u",
            "source_column": "pwm_applied",
            "definition": "u[k] = pwm_applied[k] / 100.0",
            "unit": CONTROL_UNIT,
            "unit_description": CONTROL_UNIT_DESCRIPTION,
            "nominal_range": [-1.0, 1.0],
        },
        "sample_period_s": SAMPLE_PERIOD_S,
        "sample_period_ms": SAMPLE_PERIOD_MS,
        "sample_period_source": (
            "STM32 TIM1 1 ms tick; telemetry 5 ms frame period; "
            "verified from consecutive stm32_timestamp_ms (not host time)"
        ),
        "Ad": model_full.A.tolist(),
        "Bd": model_full.B.tolist(),
        "c": model_full.c.tolist(),
        "output_dimensions": {"Ad": [4, 4], "Bd": [4, 1], "c": [4, 1]},
        "coefficient_units": {
            "Ad": "output state unit per input state unit (same units on diagonal are dimensionless)",
            "Bd": {
                "theta": "rad per unit u",
                "theta_dot": "rad/s per unit u",
                "alpha": "rad per unit u",
                "alpha_dot": "rad/s per unit u",
            },
            "c": dict(STATE_UNITS),
        },
        "input_alignment": alignment,
        "training": {
            "dataset": "fit",
            "fit_transition_count": fit_transition_count,
            **model_diagnostics(model_full),
        },
        "eigenvalue_analysis": eigenvalues,
        "baselines": {
            "persistence": {
                "equation": "s_hat[k+1] = s[k]",
                "description": "下一时刻状态等于当前状态；无拟合参数。",
            },
            "linear_no_pwm": {
                "equation": "s_hat[k+1] = A_no_pwm @ s[k] + c_no_pwm",
                "A": model_no_pwm.A.tolist(),
                "B": None,
                "c": model_no_pwm.c.tolist(),
                "fit_diagnostics": model_diagnostics(model_no_pwm),
            },
        },
        "model_limitations": limitations,
        "source_data": {
            "read_only_inputs": True,
            "files": [
                {
                    "source_id": entry["source_id"],
                    "input_path": entry["input_path"],
                    "sha256": entry["sha256"],
                    "raw_rows": entry["raw_rows"],
                    "usable_rows": entry["usable_rows"],
                }
                for entry in quality["files"]
            ],
        },
    }


def _build_metrics_document(
    *,
    quality: dict[str, Any],
    bundle: Any,
    single_step: dict[str, Any],
    multi_step_results: dict[str, Any],
    windows_by_split: dict[str, Any],
    test_first_window: dict[str, Any],
) -> dict[str, Any]:
    horizons = sorted(
        int(value)
        for value in multi_step_results["test"]["horizon_steps"]
    )
    return {
        "schema_version": 1,
        "model_status": MODEL_STATUS,
        "state_order": list(STATE_ORDER),
        "state_units": dict(STATE_UNITS),
        "sample_period_s": SAMPLE_PERIOD_S,
        "control_definition": "u[k] = pwm_applied[k] / 100.0",
        "metric_definitions": {
            "rmse": "sqrt(mean((prediction - true)^2)) over all evaluated samples",
            "mae": "mean(abs(prediction - true)) over all evaluated samples",
            "r2": (
                "1 - SSE/SST, with SST around the mean of the true targets in the "
                "evaluated split/horizon; null when SST is zero"
            ),
        },
        "split_manifest": bundle.split_manifest,
        "baseline_definitions": {
            MODEL_PERSISTENCE: "s_hat[k+1] = s[k]; no fitted parameters",
            MODEL_NO_PWM: "s_hat[k+1] = A_no_pwm @ s[k] + c_no_pwm; fitted on fit transitions only",
            MODEL_FULL: "s_hat[k+1] = Ad @ s[k] + Bd @ u[k] + c; fitted on fit transitions only",
        },
        "single_step": {
            "evaluation": {
                "method": (
                    "one-step-ahead teacher-forced evaluation on valid adjacent "
                    "transitions within each split"
                ),
                "description": (
                    "s[k] 与记录 u[k] 作为输入，预测 s[k+1]；真实 s[k+1] 只作目标，"
                    "不反馈进模型。每个子集单独统计。"
                ),
                "not_closed_loop": True,
            },
            **single_step,
        },
        "multi_step": {
            "evaluation": {
                "method": (
                    "open-loop recursive rollout from true initial state using only "
                    "recorded pwm controls inside the window"
                ),
                "description": (
                    "每个窗口只在起点注入一次真实状态；窗口内部不重新注入真实状态。"
                    "使用记录中的 PWM（u[k]=pwm_applied/100），所有模型共用同一批窗口；"
                    "各 horizon 取对应端点指标。"
                ),
                "no_true_state_reinjection_inside_window": True,
                "not_closed_loop_stability_validation": True,
                "warning": (
                    "这是使用历史 PWM 的离线开环滚动预测，不是真实闭环稳定性验证，"
                    "也不能证明换用其他控制器后的性能。"
                ),
                "window_selection": (
                    "所有可用滑动窗口，长度为最大 horizon（200 步 = 1 s）；"
                    "窗口不跨实验文件、子集或连续段。"
                ),
            },
            "horizons_steps": horizons,
            "horizons_seconds": [horizon_seconds(value) for value in horizons],
            "window_counts": {
                split: {
                    "n_windows": int(windows_by_split[split].n_windows),
                    "window_steps": int(windows_by_split[split].horizon_steps),
                }
                for split in SPLIT_NAMES
            },
            "by_split": multi_step_results,
            "test_plot_window": test_first_window,
        },
        "input_distribution": {
            split: input_distribution(
                bundle.rows[split].controls, bundle.rows[split].pwm_applied
            )
            for split in SPLIT_NAMES
        },
        "state_distribution": {
            split: state_distribution(bundle.rows[split].states)
            for split in SPLIT_NAMES
        },
        "split_row_counts": {
            split: {
                "n_rows": bundle.rows[split].n_rows,
                "n_transitions": bundle.transitions[split].n_samples,
            }
            for split in SPLIT_NAMES
        },
        "global_notes": [
            "仅使用拟合集转移估计参数与标准化统计量；验证/测试集未参与拟合。",
            "单步指标使用真实当前状态；多步指标只使用窗口初始真实状态与记录输入。",
            "R² 围绕各被评估目标均值计算；alpha_dot 目标噪声较大时 R² 可能为负或很小，这不与 RMSE 的大小矛盾。",
            "离线滚动结果不得解释为真实闭环稳定性验证。",
        ],
        "quality_totals_reference": {
            "raw_rows": quality["totals"]["raw_rows"],
            "usable_rows": quality["totals"]["usable_rows"],
            "rejected_rows": quality["totals"]["rejected_rows"],
        },
    }


def run_identification(
    input_paths: Sequence[str | Path],
    output_dir: str | Path,
    *,
    horizons_steps: Sequence[int] = MULTISTEP_HORIZONS_STEPS,
) -> dict[str, Any]:
    """运行完整辨识，并写入 JSON、图和中文报告。

    返回可供 CLI 打印/测试检查的摘要字典。
    """

    if not input_paths:
        raise ValueError("至少提供一个输入 CSV")
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)
    horizons = sorted({int(value) for value in horizons_steps})
    if not horizons or horizons[0] < 1:
        raise ValueError("预测步长必须为正整数")
    max_horizon = horizons[-1]

    # 1) 读取、质控、分段；所有处理均只读输入文件。
    experiments = load_experiments(input_paths)
    quality = build_quality_report(experiments)
    bundle = build_dataset(experiments)
    quality["dataset_splits"] = bundle.split_manifest

    fit_transitions = bundle.transitions["fit"]
    validation_transitions = bundle.transitions["validation"]
    test_transitions = bundle.transitions["test"]
    if fit_transitions.n_samples < 1:
        raise ValueError("拟合集没有可用的单步转移样本")
    if validation_transitions.n_samples < 1 or test_transitions.n_samples < 1:
        raise ValueError("验证集或测试集没有可用的单步转移样本")

    # 2) 仅用拟合集拟合；标准化统计量也只来自拟合集。
    model_full = fit_linear_model(
        fit_transitions.states,
        fit_transitions.next_states,
        fit_transitions.controls,
    )
    model_no_pwm = fit_linear_model(
        fit_transitions.states,
        fit_transitions.next_states,
    )

    # 3) 单步评估。
    single_step: dict[str, Any] = {}
    single_step_predictions: dict[str, dict[str, np.ndarray]] = {}
    for split in SPLIT_NAMES:
        transitions = bundle.transitions[split]
        predictions = _single_step_predictions(
            transitions.states,
            transitions.controls,
            model_no_pwm,
            model_full,
        )
        single_step_predictions[split] = predictions
        model_metrics = {
            name: regression_metrics(transitions.next_states, predictions[name])
            for name in MODEL_NAMES
        }
        single_step[split] = {
            "n_samples": transitions.n_samples,
            "models": model_metrics,
            "comparison": compare_models(model_metrics),
        }

    # 4) 滚动窗口与多步评估（所有 horizon 共用最大步长窗口）。
    windows_by_split = build_rollout_windows(experiments, max_horizon)
    multi_step_results: dict[str, Any] = {}
    rollout_predictions: dict[str, dict[str, np.ndarray]] = {}
    for split in SPLIT_NAMES:
        windows = windows_by_split[split]
        predictions = _rollout_predictions(
            windows.initial_states,
            windows.controls,
            model_no_pwm,
            model_full,
        )
        rollout_predictions[split] = predictions
        result = evaluate_rollout_horizons(windows, predictions, horizons)
        for horizon_entry in result["by_horizon"].values():
            horizon_entry["comparison"] = compare_models(horizon_entry["models"])
        multi_step_results[split] = result

    test_windows = windows_by_split["test"]
    test_first_window = {
        "window_index": 0,
        "window_steps": int(test_windows.horizon_steps),
        "window_seconds": horizon_seconds(test_windows.horizon_steps),
        "start_frame_seq": int(test_windows.start_frame_seq[0]),
        "start_timestamp_ms": int(test_windows.start_timestamps_ms[0]),
        "selection_rule": (
            "测试集第一个可用完整窗口（按时间顺序固定选择，未按误差挑选或择优）"
        ),
        "n_available_windows": int(test_windows.n_windows),
    }

    # 5) 生成模型/指标文档并写 JSON。
    model_document = _build_model_document(
        quality=quality,
        bundle=bundle,
        model_full=model_full,
        model_no_pwm=model_no_pwm,
        fit_transition_count=fit_transitions.n_samples,
    )
    metrics_document = _build_metrics_document(
        quality=quality,
        bundle=bundle,
        single_step=single_step,
        multi_step_results=multi_step_results,
        windows_by_split=windows_by_split,
        test_first_window=test_first_window,
    )
    model_path = output_path / OUTPUT_FILES["model"]
    metrics_path = output_path / OUTPUT_FILES["metrics"]
    quality_path = output_path / OUTPUT_FILES["quality"]
    _write_json(model_path, model_document)
    _write_json(metrics_path, metrics_document)
    _write_json(quality_path, quality)

    # 6) 图：单步使用全部测试转移；多步固定展示测试集第一个 1 s 窗口。
    plot_single_step_comparison(
        test_transitions,
        single_step_predictions["test"],
        output_path / OUTPUT_FILES["single_step_plot"],
        split_label=SPLIT_LABELS["test"],
    )
    plot_multi_step_rollout(
        test_windows,
        rollout_predictions["test"][MODEL_FULL],
        horizons,
        output_path / OUTPUT_FILES["multi_step_plot"],
        window_index=0,
        split_label=SPLIT_LABELS["test"],
    )
    plot_rollout_error_curves(
        test_windows,
        rollout_predictions["test"],
        horizons,
        output_path / OUTPUT_FILES["multi_step_error_plot"],
        split_label=SPLIT_LABELS["test"],
    )

    # 7) 中文报告。
    context = {
        "quality": quality,
        "model": model_document,
        "metrics": metrics_document,
        "plot_window": test_first_window,
        "versions": _dataset_versions(),
        "horizons_steps": horizons,
        "output_files": OUTPUT_FILES,
    }
    report_text = build_report(context)
    report_path = output_path / OUTPUT_FILES["report"]
    report_path.write_text(report_text, encoding="utf-8", newline="\n")

    return {
        "output_dir": str(output_path),
        "output_files": [str(output_path / name) for name in OUTPUT_FILES.values()],
        "status": MODEL_STATUS,
        "raw_rows": int(quality["totals"]["raw_rows"]),
        "usable_rows": int(quality["totals"]["usable_rows"]),
        "rejected_rows": int(quality["totals"]["rejected_rows"]),
        "split_counts": metrics_document["split_row_counts"],
        "Ad": model_document["Ad"],
        "Bd": model_document["Bd"],
        "c": model_document["c"],
        "eigenvalues": model_document["eigenvalue_analysis"]["eigenvalues"],
        "single_step_test": single_step["test"]["models"],
        "multi_step_test": {
            horizon: {
                model: metrics_document["multi_step"]["by_split"]["test"][
                    "by_horizon"
                ][horizon]["models"][model]
                for model in MODEL_NAMES
            }
            for horizon in [str(value) for value in horizons]
        },
        "plot_window": test_first_window,
        "report_path": str(report_path),
        "model_path": str(model_path),
        "metrics_path": str(metrics_path),
        "quality_path": str(quality_path),
    }
