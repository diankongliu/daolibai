"""从已计算的 JSON 上下文生成中文 Markdown 辨识报告。"""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from typing import Any

from .constants import (
    MODEL_FULL,
    MODEL_LABELS,
    MODEL_NAMES,
    MODEL_NO_PWM,
    MODEL_PERSISTENCE,
    SAMPLE_PERIOD_S,
    SPLIT_LABELS,
    SPLIT_NAMES,
    STATE_ORDER,
)

TABLE_STATE_LABELS = {
    "theta": "θ",
    "theta_dot": "dθ/dt",
    "alpha": "α",
    "alpha_dot": "dα/dt",
}


def _metric(value: float | None) -> str:
    if value is None:
        return "—"
    if abs(value) >= 1e4 or (value != 0.0 and abs(value) < 1e-3):
        return f"{value:.4e}"
    return f"{value:.6f}"


def _pct(value: float | None, *, plus: bool = False) -> str:
    if value is None:
        return "—"
    return f"{value:+.2f}%" if plus else f"{value:.2f}%"


def _g(value: float, digits: int = 8) -> str:
    return f"{value:.{digits}g}"


def _matrix(matrix: Sequence[Sequence[float]]) -> str:
    rows = [
        "[" + "  ".join(f"{value: .8g}" for value in row) + "]"
        for row in matrix
    ]
    return "[\n  " + ",\n  ".join(rows) + "\n]"


def _table(headers: Sequence[str], rows: Iterable[Sequence[Any]]) -> str:
    header = "| " + " | ".join(headers) + " |"
    divider = "|" + "|".join(["---"] * len(headers)) + "|"
    body = ["| " + " | ".join(str(value) for value in row) + " |" for row in rows]
    return "\n".join([header, divider, *body])


def _single_step_compact_table(split_metrics: Mapping[str, Any]) -> str:
    rows: list[list[str]] = []
    for state in STATE_ORDER:
        models = split_metrics["models"]
        reduction = split_metrics["comparison"][
            "rmse_reduction_with_pwm_vs_no_pwm_pct"
        ][state]
        rows.append(
            [
                TABLE_STATE_LABELS[state],
                _metric(models[MODEL_PERSISTENCE][state]["rmse"]),
                _metric(models[MODEL_NO_PWM][state]["rmse"]),
                _metric(models[MODEL_FULL][state]["rmse"]),
                _metric(models[MODEL_FULL][state]["mae"]),
                _metric(models[MODEL_PERSISTENCE][state]["r2"]),
                _metric(models[MODEL_NO_PWM][state]["r2"]),
                _metric(models[MODEL_FULL][state]["r2"]),
                _pct(reduction, plus=True),
            ]
        )
    return _table(
        [
            "状态",
            "持久性 RMSE",
            "无 PWM RMSE",
            "完整 RMSE",
            "完整 MAE",
            "持久性 R²",
            "无 PWM R²",
            "完整 R²",
            "相对无 PWM 的 RMSE 变化",
        ],
        rows,
    )


def _single_step_full_table(split_metrics: Mapping[str, Any]) -> str:
    rows: list[list[str]] = []
    for model_name in MODEL_NAMES:
        for state in STATE_ORDER:
            values = split_metrics["models"][model_name][state]
            rows.append(
                [
                    MODEL_LABELS[model_name],
                    TABLE_STATE_LABELS[state],
                    _metric(values["rmse"]),
                    _metric(values["mae"]),
                    _metric(values["r2"]),
                ]
            )
    return _table(["模型", "状态", "RMSE", "MAE", "R²"], rows)


def _multi_step_test_table(
    by_horizon: Mapping[str, Any],
) -> str:
    rows: list[list[str]] = []
    for horizon_key, entry in by_horizon.items():
        for state in STATE_ORDER:
            models = entry["models"]
            reduction = entry["comparison"][
                "rmse_reduction_with_pwm_vs_no_pwm_pct"
            ][state]
            rows.append(
                [
                    f"{entry['seconds']:g} s（{horizon_key} 步）",
                    TABLE_STATE_LABELS[state],
                    _metric(models[MODEL_PERSISTENCE][state]["rmse"]),
                    _metric(models[MODEL_NO_PWM][state]["rmse"]),
                    _metric(models[MODEL_FULL][state]["rmse"]),
                    _metric(models[MODEL_FULL][state]["mae"]),
                    _metric(models[MODEL_FULL][state]["r2"]),
                    _metric(models[MODEL_NO_PWM][state]["r2"]),
                    _pct(reduction, plus=True),
                ]
            )
    return _table(
        [
            "预测步长",
            "状态",
            "持久性 RMSE",
            "无 PWM RMSE",
            "完整 RMSE",
            "完整 MAE",
            "完整 R²",
            "无 PWM R²",
            "相对无 PWM 的 RMSE 变化",
        ],
        rows,
    )


def build_report(context: Mapping[str, Any]) -> str:
    """根据流水线上下文生成完整 Markdown 报告。"""

    quality = context["quality"]
    model = context["model"]
    metrics = context["metrics"]
    versions = context["versions"]
    plot_window = context["plot_window"]
    horizons = [int(value) for value in context["horizons_steps"]]

    totals = quality["totals"]
    files = quality["files"]
    single = metrics["single_step"]
    multi = metrics["multi_step"]
    test_horizons = multi["by_split"]["test"]["by_horizon"]
    manifest = metrics["split_manifest"]
    split_totals = manifest["totals"]
    state_distribution = metrics["state_distribution"]
    input_distribution = metrics["input_distribution"]

    total_usable = int(totals["usable_rows"])
    total_raw = int(totals["raw_rows"])
    total_rejected = int(totals["rejected_rows"])
    n_files = len(files)
    total_segments_raw = int(totals["n_segments"])
    within_segment_pairs = total_usable - total_segments_raw
    used_transitions = sum(int(split_totals[name]["n_transitions"]) for name in SPLIT_NAMES)
    excluded_pairs = within_segment_pairs - used_transitions
    source_sha = files[0]["sha256"]
    one_file = len(files) == 1

    def rmse(split: str, model_name: str, state: str) -> float:
        return float(single[split]["models"][model_name][state]["rmse"])

    def r2(split: str, model_name: str, state: str) -> float | None:
        return single[split]["models"][model_name][state]["r2"]

    test_red = single["test"]["comparison"]["rmse_reduction_with_pwm_vs_no_pwm_pct"]
    test_red_values = [value for value in test_red.values() if value is not None]
    test_red_max = max(test_red_values) if test_red_values else None
    test_red_min = min(test_red_values) if test_red_values else None
    test_best = single["test"]["comparison"]["best_model_by_rmse"]
    best_full_count = sum(1 for value in test_best.values() if value == MODEL_FULL)
    all_single_red = [
        value
        for split in SPLIT_NAMES
        for value in single[split]["comparison"][
            "rmse_reduction_with_pwm_vs_no_pwm_pct"
        ].values()
        if value is not None
    ]
    all_single_red_max = max(all_single_red) if all_single_red else None

    multi_best_counts: dict[str, int] = {}
    multi_total = 0
    for entry in test_horizons.values():
        for state in STATE_ORDER:
            best = entry["comparison"]["best_model_by_rmse"][state]
            multi_total += 1
            if best is not None:
                multi_best_counts[best] = multi_best_counts.get(best, 0) + 1
    full_multi_best = multi_best_counts.get(MODEL_FULL, 0)
    longest_key = str(max(horizons))
    longest_entry = test_horizons[longest_key]
    longest_full_best = [
        state
        for state in STATE_ORDER
        if longest_entry["comparison"]["best_model_by_rmse"][state] == MODEL_FULL
    ]
    first_horizon_key = str(min(horizons))
    growth_pairs: list[tuple[float, str]] = []
    for state in STATE_ORDER:
        first_value = test_horizons[first_horizon_key]["models"][MODEL_FULL][state][
            "rmse"
        ]
        last_value = test_horizons[longest_key]["models"][MODEL_FULL][state]["rmse"]
        ratio = (last_value / first_value) if first_value > 0 else 0.0
        growth_pairs.append((ratio, state))
    growth_pairs.sort(key=lambda item: item[0], reverse=True)
    top_growth_labels = "、".join(
        TABLE_STATE_LABELS[state] for _, state in growth_pairs[:2]
    )

    all_timing_regular = all(
        entry["stm32_timing"]["nonperiodic_interval_count"] == 0
        and entry["stm32_timing"]["nonincreasing_interval_count"] == 0
        for entry in files
    )
    alignment_evidence = model["input_alignment"]["evidence_this_dataset"]
    alignment_frames = int(alignment_evidence["usable_frames"])
    angle_present = int(
        alignment_evidence.get(
            "angle_loop_updated_field_present", alignment_frames
        )
    )
    angle_fraction = alignment_evidence["angle_loop_updated_fraction"]
    all_frames_angle_updated = (
        alignment_frames > 0
        and angle_present == alignment_frames
        and angle_fraction == 1.0
    )
    total_pwm_abs20 = sum(
        input_distribution[split]["pwm_applied"]["abs_ge_20_count"]
        for split in SPLIT_NAMES
    )
    total_pwm_saturation = sum(
        input_distribution[split]["pwm_applied"]["saturation_abs_100_count"]
        for split in SPLIT_NAMES
    )
    if total_rejected == 0:
        quality_conclusion = f"原始 {total_raw} 行数据全部通过质量检查"
    else:
        quality_conclusion = (
            f"原始 {total_raw} 行中过滤后 {total_usable} 行、剔除 {total_rejected} 行"
            "（原因见 2.2）"
        )
    if full_multi_best * 2 == multi_total:
        multi_best_phrase = (
            f"仅在 {full_multi_best}/{multi_total}（半数）个“步长×状态”组合上 RMSE 最低"
        )
    elif full_multi_best * 2 < multi_total:
        multi_best_phrase = (
            f"仅在 {full_multi_best}/{multi_total}（不到半数）个“步长×状态”组合上 RMSE 最低"
        )
    else:
        multi_best_phrase = (
            f"在 {full_multi_best}/{multi_total}（超过半数）个“步长×状态”组合上 RMSE 最低"
        )

    lines: list[str] = []
    add = lines.append

    add("# 旋转式倒立摆第一版线性状态空间系统辨识报告")
    add("")
    add(
        "> **状态声明：初步候选模型，尚未通过独立实物实验验证。** "
        "本报告只覆盖离线系统辨识与验证，不用于实物控制、不进行强化学习训练，"
        "也不能作为闭环稳定性证明。"
    )
    add("")
    add(
        f"> 输入数据：`{files[0]['input_path']}`（共 {len(files)} 个实验文件）。"
        f"输入副本 SHA-256：`{source_sha}`。分析程序只读输入，不修改原始 CSV、"
        "STM32 固件、PID 参数/逻辑或现有上位机。"
    )
    add("")

    # ------------------------------------------------------------------ 摘要
    add("## 摘要")
    add("")
    add(
        f"- 原始数据 **{total_raw}** 行，过滤后 **{total_usable}** 行，剔除 "
        f"**{total_rejected}** 行；STM32 时间戳间隔与序号检查见第 2 节。"
        f"状态顺序固定为 `[theta, theta_dot, alpha, alpha_dot]`，控制输入 "
        f"`u = pwm_applied / 100.0`，采样周期 **0.005 s**。"
    )
    add(
        f"- 仅使用拟合集的前 **{model['training']['n_samples']}** 个单步转移做普通最小二乘，"
        f"设计矩阵秩 {model['training']['rank']}/{model['training']['n_columns']}"
        f"（{'满列秩' if model['training']['full_column_rank'] else '非满列秩'}），"
        f"标准化后条件数 {_g(model['training']['condition_number'])}；"
        "验证集与测试集未参与拟合或标准化统计量。"
    )
    add(
        f"- 留出测试集单步：完整模型 RMSE 为 "
        f"θ {_metric(rmse('test', MODEL_FULL, 'theta'))}、"
        f"dθ/dt {_metric(rmse('test', MODEL_FULL, 'theta_dot'))}、"
        f"α {_metric(rmse('test', MODEL_FULL, 'alpha'))}、"
        f"dα/dt {_metric(rmse('test', MODEL_FULL, 'alpha_dot'))}；"
        f"完整模型在 {best_full_count}/4 个状态上取得最低单步 RMSE。"
    )
    add(
        f"- 加入 PWM 后相对无 PWM 线性模型的单步测试 RMSE 变化为 "
        f"{_pct(test_red['theta'], plus=True)} / {_pct(test_red['theta_dot'], plus=True)} / "
        f"{_pct(test_red['alpha'], plus=True)} / {_pct(test_red['alpha_dot'], plus=True)}"
        f"（θ / dθ/dt / α / dα/dt；正值为改善），最大仅 {_pct(test_red_max, plus=True)}。"
        "结合多步结果，本数据不足以判定加入 PWM 带来明显、稳健的预测改善。"
    )
    add(
        f"- 多步离线滚动预测（使用记录 PWM、窗口内不重注入真实状态）在 "
        f"{horizons[0] * SAMPLE_PERIOD_S:g}–{horizons[-1] * SAMPLE_PERIOD_S:g} s "
        f"范围内，{top_growth_labels} 的误差增长最明显；在留出测试集上完整模型仅在 "
        f"**{full_multi_best}/{multi_total}** 个“步长×状态”组合上 RMSE 最低。"
        "这属于开环模型评估，**不是真实闭环稳定性验证**。"
    )
    add(
        f"- `Ad` 谱半径为 {_g(model['eigenvalue_analysis']['spectral_radius'])}；"
        "矩阵未被强制稳定化。倒立摆开环本身可能不稳定，不能仅凭特征值是否大于 1 "
        "判定辨识失败或系统稳定。"
    )
    add("")

    # ------------------------------------------------------ 1. 范围与约束
    add("## 1. 范围、约束与交付边界")
    add("")
    add("- 本阶段在独立目录 `identification/` 中开发，不修改现有 STM32 固件、PID 参数及控制逻辑、现有上位机功能。")
    add("- 不引入强化学习训练或实物控制功能；不推进至强化学习仿真阶段，等待下一步技术审核。")
    add("- 原始 CSV 只读；工程内输入副本与用户提供原件逐字节一致，SHA-256 见上。")
    add("- 仅使用 STM32 时间戳计算采样周期；主机接收时间只作质量诊断，不参与建段或建模。")
    add("- 输出为 `model.json`、`metrics.json`、`data_quality.json`、三张 PNG 图与本报告。")
    add("")

    # ------------------------------------------------------ 2. 数据与质量
    add("## 2. 数据来源、质量检查与数据集划分")
    add("")
    add("### 2.1 输入文件与原始数据量")
    add("")
    file_rows = []
    for entry in files:
        file_rows.append(
            [
                entry["source_id"],
                f"`{entry['input_path']}`",
                entry["raw_rows"],
                entry["usable_rows"],
                entry["rejected_rows"],
                f"`{entry['sha256'][:16]}…`",
            ]
        )
    add(
        _table(
            ["实验", "输入路径", "原始行数", "过滤后行数", "剔除行数", "SHA-256（前 16 位）"],
            file_rows,
        )
    )
    add("")
    add(
        f"合计原始 **{total_raw}** 行、过滤后 **{total_usable}** 行、剔除 "
        f"**{total_rejected}** 行（保留比例 "
        f"{_pct((total_usable / total_raw * 100.0) if total_raw else None)}）。"
        "完整 SHA-256、逐文件统计和拒绝原因见 `data_quality.json`。"
    )
    add("")
    add("### 2.2 过滤规则与本次过滤原因")
    add("")
    add("逐行检查以下条件；任一不满足即整行剔除，**不把无效通道填 0**：")
    add("")
    for rule in quality["row_filter_policy"]:
        add(f"- {rule}")
    add("")
    rejection_counts = totals["rejection_reason_counts"]
    if rejection_counts:
        reason_rows = [
            [
                quality["reason_labels"]["rejection"].get(reason, reason),
                f"`{reason}`",
                count,
            ]
            for reason, count in rejection_counts.items()
        ]
        add(_table(["过滤原因", "原因键", "命中次数（一行可多因）"], reason_rows))
        if sum(int(value) for value in rejection_counts.values()) == 0:
            add("")
            add(
                "**上表全部为 0：本次数据没有行被剔除。** "
                f"这表示全部 {total_raw} 帧四维状态有效、`status=0`、`pid_running=1`、"
                "`safety_stop_triggered=0` 且字段齐全有限；并不表示程序跳过了检查。"
            )
    else:
        add(
            "**本次数据所有剔除原因的命中计数均为 0，剔除行数为 0。** "
            f"这表示全部 {total_raw} 帧四维状态有效、`status=0`、`pid_running=1`、"
            "`safety_stop_triggered=0` 且字段齐全有限；并不表示程序跳过了检查。"
        )
    add("")
    primary_counts = totals.get("primary_rejection_reason_counts", {})
    if primary_counts:
        add(
            "主因计数（每行只计一个最高优先级原因）："
            + "、".join(
                f"{quality['reason_labels']['rejection'].get(reason, reason)} {count} 行"
                for reason, count in primary_counts.items()
            )
            + "。"
        )
        add("")
    add(
        "此外，下列情况**不跨越连续段构建转移**，即使当前行本身数值有效："
        "`frame_seq` 不连续或 `seq_lost_before > 0`、`source_restart = 1`、"
        "STM32 时间戳非递增或间隔不是 5 ms、相邻可用帧之间存在被过滤行。"
        "这类行可以作为新连续段的起点，但绝不与断点前的行配对。"
    )
    add("")
    add("### 2.3 序号、STM32 时间戳与保护停机检查")
    add("")
    stm32_rows = []
    for entry in files:
        timing = entry["stm32_timing"]
        seq = entry["sequence"]
        interval_text = "、".join(
            f"{key} ms × {value}" for key, value in timing["interval_counts_ms"].items()
        ) or "—"
        stm32_rows.append(
            [
                entry["source_id"],
                f"{seq['first_frame_seq']} → {seq['last_frame_seq']}",
                f"{timing['first_ms']} → {timing['last_ms']}",
                f"{timing['span_ms'] / 1000.0:.3f}",
                interval_text,
                timing["nonperiodic_interval_count"],
                timing["nonincreasing_interval_count"],
                timing["timestamp_mod_period_nonzero_count"],
            ]
        )
    add(
        _table(
            [
                "实验",
                "frame_seq 范围",
                "STM32 时间戳 / ms",
                "时间跨度 / s",
                "可用行相邻区间计数",
                "非 5 ms 区间数",
                "非递增区间数",
                "时间戳非 5 ms 倍数行数",
            ],
            stm32_rows,
        )
    )
    add("")
    first_file = files[0]
    if one_file and first_file["sequence"]["first_frame_seq"] != 1:
        add(
            f"注意：本文件首个 `frame_seq={first_file['sequence']['first_frame_seq']}`、"
            f"`stm32_timestamp_ms={first_file['stm32_timing']['first_ms']}`，"
            "说明记录是在既有的运行中段开始的，而不是从 MCU 启动后的第 1 帧开始；"
            "文件内序号/时间戳连续，首行 `seq_lost_before`、`source_restart` 为 0。"
            "因此本数据不覆盖系统上电或启动瞬态；边界样本只从记录起点开始。"
        )
        add("")
    break_counts = totals.get("segment_break_counts", {})
    if break_counts:
        break_rows = [
            [
                quality["reason_labels"]["boundary"].get(reason, reason),
                f"`{reason}`",
                count,
            ]
            for reason, count in break_counts.items()
        ]
        add(_table(["分段断点原因", "原因键", "命中次数"], break_rows))
        add("")
        if sum(int(value) for value in break_counts.values()) == 0:
            add(
                f"**上表全部为 0：本次数据没有由数据质量导致的断点。** "
                f"按实验累计得到 **{total_segments_raw}** 个连续段，"
                "可用行在原始文件内连续。序号缺口、重启、时间戳异常等路径仍由"
                "自动化测试使用合成数据覆盖。"
            )
        else:
            add(
                f"本次按实验累计共 {total_segments_raw} 个连续段、"
                f"{totals['n_segment_boundaries']} 个由数据质量导致的断点"
                "（按原因命中次数可重复计数）；断点两侧没有状态转移。"
            )
    else:
        add(
            f"本次数据按实验累计得到 **{total_segments_raw}** 个连续段，"
            "序号断裂/设备重启/时间戳异常/过滤空档导致的分段断点计数为 **0**；"
            "可用行在原始文件内连续。序号缺口、重启、时间戳异常等路径仍由自动化测试"
            "使用合成数据覆盖。"
        )
    add("")
    add(
        "`safety_stop_triggered=1` 的行被整行剔除，`pid_running != 1` 的帧也被剔除；"
        "两者造成的行空档会把前后的运行段切开。保护停机事件位是“自上一成功遥测帧"
        "以来发生过保护停机”的事件报告，不等同于当前仍停机；当前运行态由 "
        "`pid_running` 判断。所有保护停机/AD 失败等路径在测试中有合成用例。"
    )
    add("")
    add("### 2.4 主机时间异常：为什么只使用 STM32 时间")
    add("")
    host_rows = []
    for entry in files:
        host = entry["host_timing_check"]
        if not host.get("available"):
            host_rows.append([entry["source_id"], "无主机时间列", "—", "—", "—", "—", "—"])
            continue
        mono = host.get("host_monotonic_ms", {})
        iso = host.get("host_time_iso", {})
        interval_range = "—"
        if mono.get("interval_min_ms") is not None:
            interval_range = (
                f"{mono['interval_min_ms']:.3f} .. {mono['interval_max_ms']:.3f}"
            )
        host_rows.append(
            [
                entry["source_id"],
                mono.get("n_values"),
                mono.get("n_unique"),
                mono.get("n_duplicate_or_non_increasing_intervals"),
                mono.get("n_non_periodic_intervals"),
                interval_range,
                iso.get("n_duplicate_rows"),
            ]
        )
    add(
        _table(
            [
                "实验",
                "主机单调时间点数",
                "唯一值数",
                "非递增区间数",
                "非 5 ms 区间数",
                "相邻区间范围 / ms",
                "ISO 时间重复行数",
            ],
            host_rows,
        )
    )
    add("")
    add(
        "主机接收/记录时间存在重复、抖动和非 5 ms 间隔（严格判定：相邻差与 5 ms "
        "相差超过 1e-6 ms）；STM32 的 5 ms 节拍才是控制"
        "与遥测的时基。本流程完全不使用主机时间计算步长，也不根据其异常剔除数据；"
        "这是不按接收时间建段的直接证据。"
    )
    add("")
    add("### 2.5 顺序数据集划分（先划分，后构建转移）")
    add("")
    add(
        "划分方法：对**每个实验文件**的可用行按原始时间顺序独立执行 "
        "70% / 15% / 15%（整数百分比向下取整，余数归入留出测试集），"
        "然后按子集汇总；禁止随机打乱。每个文件内部是先划分，再在子集内配对"
        "相邻行。不同文件、不同子集、不同连续段之间均不构建转移或滚动窗口。"
    )
    add("")
    total_rows = []
    for split in SPLIT_NAMES:
        entry = split_totals[split]
        total_rows.append(
            [
                SPLIT_LABELS[split],
                entry["n_rows"],
                _pct(entry["actual_fraction"] * 100.0 if entry["actual_fraction"] is not None else None),
                entry["n_transitions"],
                entry["n_segments"],
            ]
        )
    add(
        _table(
            ["子集", "可用行数", "实际行占比", "单步转移数", "合并后的连续运行段数"],
            total_rows,
        )
    )
    add("")
    if one_file:
        only = manifest["by_experiment"][0]
        range_rows = []
        for split in SPLIT_NAMES:
            entry = only["splits"][split]
            range_rows.append(
                [
                    SPLIT_LABELS[split],
                    f"{entry['frame_seq_first']} → {entry['frame_seq_last']}",
                    f"{entry['timestamp_ms_first']} → {entry['timestamp_ms_last']}",
                    (
                        f"{entry['timestamp_ms_first'] / 1000.0:.3f} → "
                        f"{entry['timestamp_ms_last'] / 1000.0:.3f}"
                    ),
                    entry["n_segments"],
                ]
            )
        add(
            _table(
                [
                    "子集",
                    "序号范围",
                    "STM32 时间戳范围 / ms",
                    "STM32 时间范围 / s",
                    "文件内连续段数",
                ],
                range_rows,
            )
        )
    else:
        add("多文件时各文件内三个子集均非空且按时间顺序；逐文件计数见 `metrics.json` 的 `split_manifest.by_experiment`。")
    add("")
    add(
        f"全数据可用行在原始连续段内共有 {within_segment_pairs} 个相邻对，"
        f"实际用于单步转移 **{used_transitions}** 个。由于先划分后建转移，"
        f"另外 **{excluded_pairs}** 个相邻对因落在数据集边界而被排除，未跨集使用；"
        "所有滚动窗口同样不跨这些边界。"
    )
    add("")

    # ----------------------------------------- 3. 固件时序与输入对齐
    add("## 3. 固件时序、采样周期与输入对齐")
    add("")
    timing_sentence = (
        "本数据所有可用行相邻 `stm32_timestamp_ms` 的差均为 5 ms。"
        if all_timing_regular
        else (
            "本数据存在时间戳异常，已按连续段切开（见 2.3）；实际用于转移/窗口的"
            "相邻帧仍满足 5 ms 步长。"
        )
    )
    add(
        "采样周期固定为 **0.005 s**。STM32 TIM1 更新周期为 1 ms（PSC=71、ARR=999），"
        "遥测每 5 个 1 ms 节拍采集一帧；"
        + timing_sentence
        + "`pwm_applied` 是驱动实际施加的有符号 PWM 指令（限幅后 −100..100），"
        "本报告使用 `u = pwm_applied / 100.0`，不是实测电流/转矩。"
    )
    add("")
    add("固件执行顺序（只读核对，未修改固件）：")
    add("")
    for step in model["input_alignment"]["firmware_execution_order"]:
        add(
            f"{step['step']}. **{step['function']}** — {step['evidence']} "
            f"（`{step['source']}`）"
        )
    add("")
    add(
        "关键因果链："
        + model["input_alignment"]["causal_chain"]
    )
    add("")
    evidence = model["input_alignment"]["evidence_this_dataset"]
    angle_fraction = evidence["angle_loop_updated_fraction"]
    present_frames = int(
        evidence.get("angle_loop_updated_field_present", evidence["usable_frames"])
    )
    evidence_intro = (
        f"在本数据的 {evidence['usable_frames']} 个可用帧中，"
        f"`angle_loop_updated=1` 出现 **{evidence['angle_loop_updated_true_frames']}** 次"
        f"（{_pct(angle_fraction * 100.0 if angle_fraction is not None else None)}），"
        f"`position_loop_updated=1` 出现 {evidence['position_loop_updated_true_frames']} 次"
        "（位置外环 50 ms 一次）。"
    )
    if all_frames_angle_updated:
        evidence_detail = (
            "这说明记录的每一帧之前，本拍角度内环刚更新并写入了 PWM；"
            "状态传感器采样发生在该 PWM 更新之前，State 估计随后只使用该采样快照。"
        )
    elif present_frames == 0:
        evidence_detail = (
            "CSV 未提供 `angle_loop_updated` 列，无法用逐帧标志确认每个 5 ms 区间"
            "的输入保持；本报告仅依据固件源码顺序采用当前帧对齐，证据不足，须独立验证。"
        )
    else:
        evidence_detail = (
            f"仅 {present_frames} 个可用帧提供该可选字段，且仅部分帧带更新标志；"
            "不能断言每一帧都是本拍刚更新 PWM。当前输入对齐只应视为依据源码顺序的"
            "候选假设，逐帧证据不足，须独立验证。"
        )
    add(evidence_intro + evidence_detail)
    add("")
    add(
        "因此本报告采用：**当前帧 `u[k] = pwm_applied[k]/100` 对应当前状态 `s[k]`，"
        "预测下一帧 `s[k+1]`**（5 ms 后）；不是用上一帧输入，也不是用下一帧输入。"
        "模型矩阵以该对齐为定义。"
    )
    add("")
    alignment_support_phrase = (
        "由固件顺序与本次逐帧标志支持"
        if all_frames_angle_updated
        else "主要由固件顺序支持（逐帧标志证据不足）"
    )
    add(
        f"**对齐状态：{alignment_support_phrase}，但尚未经独立实物同步测量/实验验证。** "
        "源码不保证 K1 启动相位、帧间无额外控制更新或停机、电机功率级延迟为零；"
        "`theta_dot`/`alpha_dot` 含滤波历史，四维状态不保证严格 5 ms 马尔可夫性。"
        "本报告没有仅凭拟合优度挑选输入错位，也不把当前模型对齐宣称为已完全验证。"
    )
    add("")
    for caveat in model["input_alignment"]["caveats"]:
        add(f"- {caveat}")
    add("")

    # ------------------------------------------------------ 4. 辨识方法
    add("## 4. 辨识方法与数值诊断")
    add("")
    add("模型固定为：")
    add("")
    add("```text")
    add("s[k+1] = Ad @ s[k] + Bd @ u[k] + c")
    add("s = [theta, theta_dot, alpha, alpha_dot]^T")
    add("u = pwm_applied / 100.0")
    add("```")
    add("")
    add(
        f"状态顺序与单位固定为：θ (rad)、dθ/dt (rad/s)、α (rad)、dα/dt (rad/s)。"
        f"使用 `numpy.linalg.lstsq` 在**拟合集**的 {model['training']['n_samples']} 个"
        "单步转移上做普通最小二乘；无正则化、无权重、不强制稳定化、不修改矩阵。"
        "设计矩阵列为 `[theta, theta_dot, alpha, alpha_dot, u, 1]`。"
    )
    add("")
    training = model["training"]
    standard = training["standardization"]
    add(
        "为避免原始量纲造成数值问题，对状态与输入列使用**仅拟合集**的均值和总体标准差"
        "（ddof=0）标准化；截距与目标 `s[k+1]` 不标准化。求解后按 "
        "`A = A_std / sd`、`B = B_std / sd_u`、`c = b0 - A·mean_s - B·mean_u` "
        "精确还原到原始物理单位。保存的 `Ad/Bd/c` 已可直接用于原始单位状态/输入，"
        "验证与测试阶段不再重新标准化。"
    )
    add("")
    add("### 4.1 设计矩阵秩、奇异值与条件数")
    add("")
    add(
        f"- 拟合样本数：**{training['n_samples']}**；设计矩阵列数：{training['n_columns']} "
        f"（4 个状态 + 1 个控制 + 截距）。"
    )
    add(
        f"- 标准化后（实际求解）设计矩阵：秩 **{training['rank']}**，"
        f"条件数 **{_g(training['condition_number'])}**，满列秩："
        f"**{training['full_column_rank']}**。"
    )
    add(
        "- 标准化后奇异值："
        + "、".join(_g(value) for value in training["singular_values"])
        + "。"
    )
    raw_design = training["raw_physical_design_matrix"]
    add(
        f"- 原始物理单位设计矩阵（仅诊断）：秩 {raw_design['rank']}，"
        f"条件数 {_g(raw_design['condition_number'])}，奇异值："
        + "、".join(_g(value) for value in raw_design["singular_values"])
        + "。"
    )
    add(
        "- 拟合集特征均值 `[θ, dθ/dt, α, dα/dt, u]`："
        + "、".join(_g(value) for value in standard["fit_mean"][:5])
        + "；缩放值（ddof=0）："
        + "、".join(_g(value) for value in standard["fit_scale_ddof0"][:5])
        + "。"
    )
    add(
        f"- 残差平方和（拟合集，4 个输出合计）：{_g(training['residual_sum_of_squares'])}。"
    )
    add("")
    add("### 4.2 输入数据分布")
    add("")
    add(
        "`u = pwm_applied / 100.0`；下表分位数来自行内统计（不跨子集重新拟合标准化），"
        "完整直方图（各整数 PWM 及计数）见 `metrics.json` 的 `input_distribution`。"
    )
    add("")
    u_rows = []
    for split in SPLIT_NAMES:
        data = input_distribution[split]
        u = data["u"]
        u_rows.append(
            [
                SPLIT_LABELS[split],
                data["n_rows"],
                _g(u["mean"], 4),
                _g(u["std_ddof0"], 4),
                _g(u["min"], 4),
                _g(u["quantiles"]["p05"], 4),
                _g(u["quantiles"]["p50"], 4),
                _g(u["quantiles"]["p95"], 4),
                _g(u["max"], 4),
            ]
        )
    add(
        _table(
            ["子集", "行数", "u 均值", "u 标准差", "u 最小", "u P05", "u 中位数", "u P95", "u 最大"],
            u_rows,
        )
    )
    add("")
    pwm_rows = []
    for split in SPLIT_NAMES:
        data = input_distribution[split]
        pwm = data["pwm_applied"]
        n = data["n_rows"]
        pwm_rows.append(
            [
                SPLIT_LABELS[split],
                f"{pwm['zero_count']}（{_pct(pwm['zero_count'] / n * 100.0)}）",
                f"{pwm['abs_ge_20_count']}（{_pct(pwm['abs_ge_20_count'] / n * 100.0)}）",
                f"{pwm['abs_ge_50_count']}（{_pct(pwm['abs_ge_50_count'] / n * 100.0)}）",
                pwm["saturation_abs_100_count"],
                f"{pwm['min']} .. {pwm['max']}",
                pwm["unique_values"],
            ]
        )
    add(
        _table(
            [
                "子集",
                "PWM=0 帧",
                "PWM 绝对值≥20 帧",
                "PWM 绝对值≥50 帧",
                "PWM 绝对值≥100 饱和帧",
                "PWM 最小值..最大值",
                "唯一 PWM 值数",
            ],
            pwm_rows,
        )
    )
    add("")
    overall_theta_min = min(
        state_distribution[split]["states"]["theta"]["min"] for split in SPLIT_NAMES
    )
    overall_theta_max = max(
        state_distribution[split]["states"]["theta"]["max"] for split in SPLIT_NAMES
    )
    overall_theta_mean = sum(
        state_distribution[split]["states"]["theta"]["mean"]
        * state_distribution[split]["n_rows"]
        for split in SPLIT_NAMES
    ) / total_usable
    add(
        f"输入以小幅值为主：拟合集 u 的标准差仅 "
        f"{_g(input_distribution['fit']['u']['std_ddof0'], 4)}（约 "
        f"{input_distribution['fit']['u']['std_ddof0'] * 100:.2f} 个 PWM 计数），"
        f"|PWM|≥20 的帧在拟合集仅 {input_distribution['fit']['pwm_applied']['abs_ge_20_count']} 帧，"
        f"饱和到 ±100 的帧为 {input_distribution['fit']['pwm_applied']['saturation_abs_100_count']} 帧。"
        "大信号区域的动态覆盖有限，B 系数应按小信号经验系数看待。"
    )
    add("")
    theta_turns = (overall_theta_max - overall_theta_min) / (2.0 * 3.141592653589793)
    add(
        f"状态分布方面，全数据 θ 原始范围 **{overall_theta_min:.4f} .. {overall_theta_max:.4f} rad**"
        f"（均值约 {overall_theta_mean:.3f} rad），跨度约 {theta_turns:.2f} 圈；"
        "这说明横杆做连续旋转，不能假设 θ 局限在零点附近的小角度线性区。"
        "各子集四状态统计见 `metrics.json` 的 `state_distribution`。"
    )
    add("")
    add("### 4.3 拟合得到的参数矩阵")
    add("")
    add(
        "以下为原始物理单位下的最终参数（约 8 位有效数字展示；双精度完整值见 "
        "`model.json`）。状态顺序固定 `[theta, theta_dot, alpha, alpha_dot]`，"
        "输入 `u = pwm_applied/100`。"
    )
    add("")
    add("```text")
    add("Ad =")
    add(_matrix(model["Ad"]))
    add("")
    add("Bd =")
    add(_matrix(model["Bd"]))
    add("")
    add("c =")
    add(_matrix(model["c"]))
    add("```")
    add("")
    add(
        "未对 `Ad`/`Bd`/`c` 做稳定性投影、特征值裁剪、稀疏化或人为修正。"
        "基线无 PWM 线性模型的参数见 `model.json` 的 `baselines.linear_no_pwm`。"
    )
    add("")

    # ------------------------------------------------------ 5. 特征值
    add("## 5. Ad 特征值分析")
    add("")
    eigen = model["eigenvalue_analysis"]
    eigen_rows = []
    for index, value in enumerate(eigen["eigenvalues"], start=1):
        if abs(value["imag"]) > 1e-12:
            text = f"{value['real']:.6f} {'+' if value['imag'] >= 0 else '−'} {abs(value['imag']):.6f}j"
        else:
            text = f"{value['real']:.6f}"
        eigen_rows.append([index, text, f"{value['magnitude']:.8f}"])
    add(_table(["序号", "特征值", "模"], eigen_rows))
    add("")
    add(
        f"`Ad` 的谱半径为 **{_g(eigen['spectral_radius'], 10)}**。"
        "其中存在接近单位圆的实/共轭复模态，符合横杆连续旋转位置/速度近似积分环节"
        "及闭环慢模态的直观特征；但**不能据此推断开环倒立摆稳定**，也不能把谱半径"
        "当作闭环稳定裕度。"
    )
    add("")
    add(
        "本系统的数据由固定串级 PID 闭环运行产生，倒立摆开环本身可能不稳定；"
        "开环不稳定系统的闭环数据完全可能拟合出模小于 1 的 A 矩阵。"
        "因此这里不把“是否有特征值大于 1”当作辨识成功/失败的判据，也没有为了"
        "让特征值落在单位圆内而修改矩阵。"
    )
    add("")
    add(f"> {eigen['note']}")
    add("")

    # ------------------------------------------------------ 6. 单步预测
    add("## 6. 单步预测结果")
    add("")
    add(
        "单步评估使用真实的当前状态 `s[k]` 与当前帧记录输入 `u[k]`，预测 5 ms 后的"
        "`s[k+1]`；真实 `s[k+1]` 仅作为误差目标，不反馈进模型。所有指标按子集分别计算。"
        "R² = 1 − SSE/SST（SST 围绕该子集真实目标均值）；对近零方差目标 R² 无意义，"
        "本数据各目标方差非零。"
    )
    add("")
    add("**基准定义**：")
    add("")
    add("- 持久性模型：`s_hat[k+1] = s[k]`。")
    add("- 无 PWM 线性模型：`s_hat[k+1] = A_no_pwm @ s[k] + c_no_pwm`，仅在拟合集拟合。")
    add("- 完整模型：`s_hat[k+1] = Ad @ s[k] + Bd @ u[k] + c`，仅在拟合集拟合。")
    add("")
    for split in SPLIT_NAMES:
        add(f"### 6.{SPLIT_NAMES.index(split) + 1} {SPLIT_LABELS[split]}")
        add("")
        add(
            f"样本数：{single[split]['n_samples']} 个单步转移。"
            + (
                "（拟合集为样本内指标，仅用于诊断，不代表泛化能力。）"
                if split == "fit"
                else ""
            )
        )
        add("")
        add(_single_step_compact_table(single[split]))
        add("")
    add(
        f"**解读提示**：测试集 θ 的持久性 R² 已达 {_metric(r2('test', MODEL_PERSISTENCE, 'theta'))}，"
        "说明 R² 很高主要来自状态强自相关；不能只看 R² 判断模型优劣，应结合 RMSE 以及"
        "相对持久性/无 PWM 基准的改善来解读。"
    )
    add("")
    add(
        "各基准的全部 RMSE/MAE/R² 见附录 A 与 `metrics.json`；"
        "表中最后列为完整模型相对无 PWM 线性模型的 RMSE 变化，正值为改善。"
    )
    add("")
    add("### 6.4 单步预测对比图")
    add("")
    add(
        f"图覆盖**留出测试集全部 {single['test']['n_samples']} 个单步转移**，四个状态分别展示真实值、"
        "持久性、无 PWM 线性与完整模型的预测；时间轴为 STM32 时间（相对首个预测目标）。"
        "曲线为连续时间序列，但每个点都是独立的单步预测。"
    )
    add("")
    add("![留出测试集单步预测对比](single_step_prediction_test.png)")
    add("")

    # ------------------------------------------------------ 7. PWM 贡献
    add("## 7. 加入 PWM 后是否明显改善预测？")
    add("")
    add(
        "下表为三个子集上，完整模型相对无 PWM 线性模型的单步 RMSE 降幅"
        "（`(RMSE_no_pwm - RMSE_full) / RMSE_no_pwm × 100%`；正值为改善）。"
    )
    add("")
    reduction_rows = []
    for state in STATE_ORDER:
        row = [TABLE_STATE_LABELS[state]]
        for split in SPLIT_NAMES:
            value = single[split]["comparison"][
                "rmse_reduction_with_pwm_vs_no_pwm_pct"
            ][state]
            row.append(_pct(value, plus=True))
        reduction_rows.append(row)
    add(_table(["状态", "拟合集", "验证集", "留出测试集"], reduction_rows))
    add("")
    if test_red_max is not None:
        add(
            f"在留出测试集上，各状态的单步 RMSE 降幅范围为 "
            f"**{_pct(test_red_min, plus=True)} ～ {_pct(test_red_max, plus=True)}**；"
            f"拟合集/验证集/测试集的最大降幅分别为 "
            f"{_pct(max(v for v in single['fit']['comparison']['rmse_reduction_with_pwm_vs_no_pwm_pct'].values() if v is not None), plus=True)} / "
            f"{_pct(max(v for v in single['validation']['comparison']['rmse_reduction_with_pwm_vs_no_pwm_pct'].values() if v is not None), plus=True)} / "
            f"{_pct(test_red_max, plus=True)}。"
        )
        add("")
    add(
        f"单步上，完整模型在测试集 {best_full_count}/4 个状态取得最低 RMSE，"
        "说明 `u` 对一步预测有**一致但很小的增量贡献**；主要来自 α/dα/dt，"
        "对 θ 与 dθ/dt 的增益更小。仅以本数据看，不能判定为“明显改善”。"
    )
    add("")
    add(
        f"多步结果更不一致：在留出测试集的 3 个步长 × 4 个状态共 {multi_total} 个组合中，"
        f"完整模型只有 **{full_multi_best}** 个组合 RMSE 最低"
        + (
            "；在最长步长上 RMSE 最低的状态为 "
            + "、".join(TABLE_STATE_LABELS[state] for state in longest_full_best)
            + "。"
            if longest_full_best
            else "；最长步长上没有状态取得最低 RMSE。"
        )
        + f"在最长 {max(horizons) * SAMPLE_PERIOD_S:g} s 步长上，"
        "完整模型相对无 PWM 的变化见 8.2 表；"
        "有些状态变差，说明短步长的小幅增益不能外推为长期预测优势。"
    )
    add("")
    add(
        "**结论**：加入 PWM 对单步预测有可测量但很小的改善（本数据各子集、各状态"
        f"最大降幅为 {_pct(all_single_red_max, plus=True)}），且多步不稳健；"
        "因此回答是“**没有明显、稳健的改善**”。"
        "需要独立宽频激励实验和更多数据来判断 PWM 通道是否值得保留。"
    )
    add("")

    # ------------------------------------------------------ 8. 多步预测
    add("## 8. 多步滚动预测")
    add("")
    add("### 8.1 方法、窗口与无真实状态重注入")
    add("")
    add(
        f"对每个子集，在所有连续运行段内构建长度为 {max(horizons)} 步（1 s）的滑动窗口。"
        "每个窗口的预测递推为："
    )
    add("")
    add("```text")
    add("s_hat[k+1] = Ad @ s_hat[k] + Bd @ u_recorded[k] + c")
    add("```")
    add("")
    add(
        "其中 `s_hat[0]` 是窗口起点唯一的真实状态；`u_recorded[k]` 是记录中的当前帧"
        "归一化 PWM。窗口内部**不重新注入任何真实状态**，目标真实轨迹只用于计算误差。"
        "持久性模型在窗口内保持初始状态；无 PWM 模型不使用 u。"
    )
    add("")
    window_rows = []
    for split in SPLIT_NAMES:
        counts = multi["window_counts"][split]
        window_rows.append(
            [
                SPLIT_LABELS[split],
                counts["n_windows"],
                counts["window_steps"],
                f"{horizon_seconds_for(counts['window_steps']):g} s",
            ]
        )
    add(
        _table(["子集", "窗口数", "每窗口步数", "窗口长度"], window_rows)
    )
    add("")
    add(
        f"所有 horizon 共用同一批按最长步长构建的窗口，取对应端点指标，因此 "
        "0.1 s / 0.5 s / 1 s 的误差可直接比较；短步长预测是同一 200 步递归轨迹的前缀。"
        f"测试集共 {multi['window_counts']['test']['n_windows']} 个窗口。"
    )
    add("")
    add("### 8.2 留出测试集多步误差")
    add("")
    add(_multi_step_test_table(test_horizons))
    add("")
    add(
        "上表包含三个基准的 RMSE、完整模型的 MAE/R²、无 PWM 的 R²，以及完整模型相对"
        "无 PWM 的 RMSE 变化。各子集的完整多步指标（含 R²、MAE 与逐状态）在 "
        "`metrics.json` 的 `multi_step.by_split` 中。"
    )
    add("")
    add(
        "长步长下完整模型的 R² 在一些状态上接近 0 或为负（尤其 dθ/dt、α、dα/dt），"
        "表示其滚动轨迹相对该步长真实目标均值没有解释力；这并不与单步 R² 较高矛盾，"
        "而是误差累积、动力学非线性和输入非独立激励共同作用的结果。"
    )
    add("")
    add("### 8.3 误差随步长的增长与基准对比")
    add("")
    growth_sentences = []
    for state in STATE_ORDER:
        first = test_horizons[str(min(horizons))]["models"][MODEL_FULL][state]["rmse"]
        last = test_horizons[str(max(horizons))]["models"][MODEL_FULL][state]["rmse"]
        ratio = last / first if first > 0 else None
        growth_sentences.append(
            f"{TABLE_STATE_LABELS[state]}：{_metric(first)} → {_metric(last)}"
            + (f"（约 {ratio:.1f} 倍）" if ratio is not None else "")
        )
    add(
        "完整模型在测试集上的 RMSE 随步长变化："
        + "；".join(growth_sentences)
        + f"。误差增长最明显的两个状态为 {top_growth_labels}；其余状态的变化见上表与 "
        "`metrics.json`。"
    )
    add("")
    add(
        f"从最优模型计数看（留出测试集），{multi_total} 个“步长×状态”组合中完整模型仅在 "
        f"{full_multi_best} 个组合 RMSE 最低；"
        f"在 {horizon_seconds_for(max(horizons)):g} s 时，完整模型 RMSE 最低的状态为："
        + ("、".join(TABLE_STATE_LABELS[state] for state in longest_full_best) if longest_full_best else "无")
        + "。持久性与无 PWM 基准在多个长步长状态上反而优于完整模型，"
        "进一步说明该线性模型不能作为长期开环仿真器使用。"
    )
    add("")
    add(
        f"可视化固定选取测试集第 {plot_window['window_index'] + 1} 个完整窗口"
        f"（起点 `frame_seq={plot_window['start_frame_seq']}`，"
        f"STM32={plot_window['start_timestamp_ms']} ms；共 "
        f"{plot_window['n_available_windows']} 个可用窗口），"
        "并非挑选最佳或最差窗口。该图展示真实轨迹与完整模型在 0.1/0.5/1 s 的递归预测，"
        "以及同一窗口内实际使用的 PWM 输入。"
    )
    add("")
    add("![留出测试集多步滚动预测对比](multi_step_rollout_test.png)")
    add("")
    add(
        "下图给出测试集所有滚动窗口上、各模型 RMSE 随步长的变化（对数纵轴）。"
        "虚线标示 0.1/0.5/1 s；误差随步长增长，且模型排序随步长变化。"
    )
    add("")
    add("![留出测试集多步 RMSE 随步长变化](multi_step_rmse_test.png)")
    add("")
    add(
        "**解释边界**：上述多步预测使用历史记录的 PWM，是在开环模型中重放输入，"
        "而不是把模型接到真实传感器/执行器上形成反馈；没有考虑候选控制器对状态"
        "变化的实时修正、限幅、故障保护或噪声。即使未来在模型内闭环运行，也只是"
        "模型内闭环仿真，不能替代独立实物闭环实验。"
    )
    add("")

    # ------------------------------------------------------ 9. 不足
    add("## 9. 当前模型的不足与适用边界")
    add("")
    for limitation in model["model_limitations"]:
        add(f"- {limitation}")
    add("")
    add(
        f"特别强调：本次数据是固定 PID 闭环产生的 {n_files} 个文件、{total_usable} 个"
        "可用帧的记录，输入与状态强相关，"
        "不能把回归模型解释为可任意替换控制器的反事实模型；`Bd` 也未被标定为物理"
        "转矩系数。任何后续 RL 或新控制器设计，都必须先补齐独立激励数据与独立实物验证。"
    )
    add("")

    # ------------------------------------------------------ 10. 数据需求
    add("## 10. 是否需要补充实验数据")
    add("")
    add("**需要。** 当前结果不足以支撑下一步强化学习或闭环控制器设计，建议在保持固件 PID 参数/逻辑不变的前提下补充：")
    add("")
    add("1. **独立重复实验**：至少 3–5 次独立上电/运行记录，覆盖不同初始摆角、横杆位置和操作者/日期；优先增加“整文件留出”的独立测试集，而不只是同一段记录的时间切分。")
    add(
        "2. **受控、幅度更丰富的激励**：在不破坏现有安全保护与 PID 稳定的前提下，"
        "加入小/中幅值、较宽频带的位置目标变化或可控扰动并记录操作标记；避免只用小幅 "
        "PID 闭环波动训练模型。当前全数据 |PWM|≥20 的帧为 "
        f"{total_pwm_abs20}/{total_usable}，饱和到 ±100 的帧为 {total_pwm_saturation}。"
    )
    add("3. **更长且包含多工况的连续段**：覆盖更大 θ（旋转多圈）、更大 α、不同位置目标/负载，以检验线性化的局部有效性；如未来数据状态定义改为 sin/cos 或局部坐标，应走新的评审与版本。")
    add("4. **对齐与物理量标定实验**：用示波器/逻辑分析仪同步记录 PWM、电机电流/电压与状态采样，验证 5 ms 内输入保持、是否存在额外延迟；同时做 θ/α 比例、方向和零位标定。")
    add("5. **元数据**：每次实验记录固件哈希/构建日期、PID 参数、机械中值、K1/K2/K3 操作、保护停机/复位事件、环境与负载；这些是当前遥测无法完整恢复的隐藏输入。")
    add("6. **更长轨迹与严格分段**：为多步滚动评估提供足够长的连续段，并保留每段的启动/停止/保护标记，确保训练与测试之间既无转移泄漏，也无同一次运行的时间相关性泄漏。")
    add("")
    add(
        "在这些数据到位前，本模型只应作为“初步候选模型”用于技术审核、误差分析和"
        "采集方案评估；不建议直接用于强化学习训练或任何实物控制。"
    )
    add("")

    # ------------------------------------------------------ 11. 结论
    add("## 11. 结论与下一步")
    add("")
    add(
        f"本阶段完成了固定顺序四维状态与归一化 PWM 输入的线性状态空间辨识。"
        f"{quality_conclusion}；仅拟合集 {model['training']['n_samples']} "
        "个单步转移用于最小二乘，矩阵未强制稳定化。"
    )
    add("")
    add(
        f"- 单步上完整模型在测试集 {best_full_count}/4 个状态取得最低 RMSE，但加入 PWM 相对无 PWM 线性模型的"
        "增益很小，不能判定为明显改善。"
    )
    add(
        "- 多步开环滚动在部分状态上随步长误差增大；完整模型"
        + multi_best_phrase
        + "，"
        "不支持将其作为长时域仿真器或闭环稳定性证据。"
    )
    add(
        f"- `Ad` 谱半径为 {_g(model['eigenvalue_analysis']['spectral_radius'])}；"
        "但这不是开环不稳定系统的辨识失败判据，矩阵保持原样、未强制稳定化。"
    )
    add(
        "- **当前模型为初步候选模型，尚未通过独立实物实验验证；不进入强化学习仿真阶段，"
        "等待下一步技术审核。**"
    )
    add("")
    add(
        "建议审核重点：输入对齐的独立验证方案、是否需要改进状态表示（如角度周期特征）"
        "以及补采独立宽频激励实验；在任何 RL/控制推进前先完成数据与物理量标定门禁。"
    )
    add("")

    # ------------------------------------------------------ 附录 A
    add("## 附录 A：各数据集单步完整指标")
    add("")
    for split in SPLIT_NAMES:
        add(f"### A.{SPLIT_NAMES.index(split) + 1} {SPLIT_LABELS[split]}")
        add("")
        add(_single_step_full_table(single[split]))
        add("")

    # ------------------------------------------------------ 附录 B
    add("## 附录 B：多步评估补充说明")
    add("")
    add(
        "多步指标在 `metrics.json` 的 `multi_step.by_split[fit|validation|test].by_horizon` 中"
        "按步长给出三个模型、四个状态的 RMSE/MAE/R²；`multi_step.window_counts` 给出各子集"
        "窗口数。拟合集与验证集的多步指标使用与测试集相同的无重注入递归方式和完整窗口集合，"
        "供诊断参考；本报告正文重点展示留出测试集。"
    )
    add("")
    add(
        "`evaluation` 中的说明强调了所有指标的计算口径；`metrics.json` 还包含逐行"
        "输入/状态分布、完整 `split_manifest` 与基准比较字段。"
    )
    add("")

    # ------------------------------------------------------ 附录 C
    add("## 附录 C：复现、工具版本与产物")
    add("")
    add(
        f"- 生成工具：`identification` v{versions['identification']}；Python {versions['python']}；"
        f"NumPy {versions['numpy']}；Matplotlib {versions['matplotlib']}。"
    )
    add("- 输入数据只读；不修改固件、PID、上位机或强化学习模块。")
    add("")
    add("```powershell")
    add(r".\.venv\Scripts\python.exe -m pip install -r identification\requirements.txt")
    add(r".\.venv\Scripts\python.exe -m identification --input data\raw\PID_balance_01.csv --output-dir results\identification")
    add(r".\.venv\Scripts\python.exe -m pytest identification\tests -q")
    add("```")
    add("")
    add("产物：")
    add("")
    add("- `model.json`：Ad、Bd、c、状态顺序/单位、输入单位、采样周期、时序/对齐说明、拟合诊断、特征值、基线。")
    add("- `metrics.json`：各子集单步与多步指标、基准比较、输入/状态分布、划分清单。")
    add("- `data_quality.json`：逐文件质量检查、过滤原因、断点、序号/时间戳/主机时间诊断、对齐证据。")
    add("- `single_step_prediction_test.png`：留出测试集单步预测对比。")
    add("- `multi_step_rollout_test.png`：固定 1 s 窗口的滚动预测与记录 PWM。")
    add("- `multi_step_rmse_test.png`：多步 RMSE 随步长曲线。")
    add("- `report.md`：本报告。")
    add("")

    return "\n".join(lines) + "\n"


def horizon_seconds_for(steps: int) -> float:
    """局部步长换算，避免 reporting 与 dataset 循环导入。"""

    return round(steps * SAMPLE_PERIOD_S, 12)
