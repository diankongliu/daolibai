"""CSV 读取、数据质量检查、行过滤与连续段识别。

设计要点
--------
* 使用 STM32 的 ``stm32_timestamp_ms`` 判断采样周期，完全不使用主机时间；
* 无效帧整行剔除，不把无效通道填 0；
* 序号缺口、设备重启、时间戳异常、被过滤行或保护停机造成的空档都会切断连续段；
* 行过滤与连续段识别分开记录，源 CSV 只读、绝不改写。
"""

from __future__ import annotations

import csv
import hashlib
import math
from collections import Counter
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from typing import Any

from .constants import (
    BOUNDARY_REASON_LABELS,
    EXPECTED_DT_MS,
    REJECTION_REASON_LABELS,
    REJECTION_REASON_PRIORITY,
    REQUIRED_COLUMNS,
    STATE_COLUMNS,
    VALID_MASK_ALL,
)


class DataFormatError(ValueError):
    """CSV 整体结构不满足分析要求（如缺列、空文件）。"""


@dataclass(frozen=True)
class Sample:
    """一帧通过全部质量检查、可参与连续段划分的样本。"""

    source_id: str
    raw_index: int
    frame_seq: int
    stm32_timestamp_ms: int
    state: tuple[float, float, float, float]
    pwm_applied: int
    valid_mask: int
    status: int
    pid_running: int
    safety_stop_triggered: int
    seq_lost_before: int
    source_restart: int
    angle_loop_updated: int | None
    position_loop_updated: int | None

    @property
    def control(self) -> float:
        """归一化控制输入 u = pwm_applied / 100.0。"""

        return self.pwm_applied / 100.0


@dataclass(frozen=True)
class RejectedRow:
    """未通过质量检查的原始行及全部过滤原因。"""

    source_id: str
    raw_index: int
    frame_seq_raw: str
    reasons: tuple[str, ...]

    @property
    def primary_reason(self) -> str:
        return self.reasons[0]


@dataclass(frozen=True)
class ExperimentData:
    """单个实验 CSV 的检查、过滤、连续段与诊断结果。"""

    source_id: str
    path: Path
    sha256: str
    raw_count: int
    samples: tuple[Sample, ...]
    rejected: tuple[RejectedRow, ...]
    segment_ids: tuple[int, ...]
    segment_break_counts: dict[str, int]
    diagnostics: dict[str, Any]

    @property
    def usable_count(self) -> int:
        return len(self.samples)

    @property
    def n_segments(self) -> int:
        return (max(self.segment_ids) + 1) if self.segment_ids else 0

    @property
    def n_segment_boundaries(self) -> int:
        return max(0, self.n_segments - 1)


_INT_LIMITS: dict[str, tuple[int, int]] = {
    "frame_seq": (0, 0xFFFFFFFF),
    "stm32_timestamp_ms": (0, 0xFFFFFFFF),
    "pwm_applied": (-100, 100),
    "valid_mask": (0, 0xFF),
    "pid_running": (0, 1),
    "status": (0, 0xFF),
    "safety_stop_triggered": (0, 1),
    "seq_lost_before": (0, 0xFFFFFFFF),
    "source_restart": (0, 1),
}


def _text(value: Any) -> str | None:
    if value is None:
        return None
    text = str(value).strip()
    return text if text else None


def _parse_int(text: str) -> int:
    """解析整数；整数形式的浮点文本（如 2.0）也接受，非整数报错。"""

    try:
        return int(text)
    except ValueError:
        value = float(text)
        if not math.isfinite(value) or not value.is_integer():
            raise ValueError(f"not an integer: {text!r}") from None
        return int(value)


def _sort_reasons(reasons: Iterable[str]) -> tuple[str, ...]:
    priority = {name: index for index, name in enumerate(REJECTION_REASON_PRIORITY)}
    return tuple(sorted(set(reasons), key=lambda name: (priority.get(name, 999), name)))


def _inspect_record(
    record: Mapping[str, Any], source_id: str, raw_index: int
) -> tuple[Sample | None, RejectedRow | None]:
    """检查一条 CSV 记录，返回可用 Sample 或带原因的 RejectedRow。"""

    reasons: set[str] = set()
    raw_values: dict[str, str | None] = {}

    # DictReader 在行字段多于表头时会把多余字段放在 key None 下。
    if record.get(None):
        reasons.add("malformed_value")

    for column in REQUIRED_COLUMNS:
        raw_values[column] = _text(record.get(column))
        if raw_values[column] is None:
            reasons.add("missing_value")

    parsed_int: dict[str, int] = {}
    for column, (low, high) in _INT_LIMITS.items():
        text = raw_values.get(column)
        if text is None:
            continue
        try:
            value = _parse_int(text)
        except (ValueError, OverflowError):
            reasons.add("malformed_value")
            continue
        if not low <= value <= high:
            if column == "pwm_applied":
                reasons.add("pwm_out_of_range")
            elif column == "valid_mask":
                # 范围非法与四通道不全有效均属于无效状态帧。
                reasons.add("invalid_state_mask")
            else:
                reasons.add("malformed_value")
            continue
        parsed_int[column] = value

    state_values: list[float] = []
    for column in STATE_COLUMNS:
        text = raw_values.get(column)
        if text is None:
            state_values.append(math.nan)
            continue
        try:
            value = float(text)
        except (ValueError, OverflowError):
            reasons.add("malformed_value")
            state_values.append(math.nan)
            continue
        if not math.isfinite(value):
            reasons.add("non_finite_value")
        state_values.append(value)

    valid_mask = parsed_int.get("valid_mask")
    if valid_mask is not None and valid_mask != VALID_MASK_ALL:
        reasons.add("invalid_state_mask")

    pid_running = parsed_int.get("pid_running")
    if pid_running is not None and pid_running != 1:
        reasons.add("pid_not_running")

    safety_stop = parsed_int.get("safety_stop_triggered")
    if safety_stop is not None and safety_stop != 0:
        reasons.add("safety_stop_triggered")

    status = parsed_int.get("status")
    if status is not None and status != 0:
        reasons.add("nonzero_status")

    # 可选字段只作一致性审计；缺失或格式异常不会单独导致整行被拒绝。
    all_state_raw = _text(record.get("all_state_valid"))
    if all_state_raw is not None and valid_mask == VALID_MASK_ALL:
        try:
            all_state_value = _parse_int(all_state_raw)
        except (ValueError, OverflowError):
            all_state_value = None
        if all_state_value is not None and all_state_value != 1:
            reasons.add("inconsistent_all_state_valid")

    if reasons:
        ordered = _sort_reasons(reasons)
        return None, RejectedRow(
            source_id=source_id,
            raw_index=raw_index,
            frame_seq_raw=raw_values.get("frame_seq") or "",
            reasons=ordered,
        )

    def optional_flag(column: str) -> int | None:
        text = _text(record.get(column))
        if text is None:
            return None
        try:
            value = _parse_int(text)
        except (ValueError, OverflowError):
            return None
        return value if value in (0, 1) else None

    return (
        Sample(
            source_id=source_id,
            raw_index=raw_index,
            frame_seq=parsed_int["frame_seq"],
            stm32_timestamp_ms=parsed_int["stm32_timestamp_ms"],
            state=(
                state_values[0],
                state_values[1],
                state_values[2],
                state_values[3],
            ),
            pwm_applied=parsed_int["pwm_applied"],
            valid_mask=parsed_int["valid_mask"],
            status=parsed_int["status"],
            pid_running=parsed_int["pid_running"],
            safety_stop_triggered=parsed_int["safety_stop_triggered"],
            seq_lost_before=parsed_int["seq_lost_before"],
            source_restart=parsed_int["source_restart"],
            angle_loop_updated=optional_flag("angle_loop_updated"),
            position_loop_updated=optional_flag("position_loop_updated"),
        ),
        None,
    )


def _segment_samples(
    samples: Sequence[Sample], expected_dt_ms: int
) -> tuple[tuple[int, ...], dict[str, int]]:
    """按过滤空档、序号、重启和时间戳切分连续段。

    返回 ``(每行的段号, 切断原因计数)``。段号从 0 开始；只有同一段中的
    相邻行才允许构成状态转移。
    """

    if not samples:
        return (), {}

    segment_ids: list[int] = [0]
    segment = 0
    counts: Counter[str] = Counter()

    for previous, current in pairwise(samples):
        reasons: list[str] = []
        if current.raw_index != previous.raw_index + 1:
            reasons.append("filtered_row_gap")
        if current.source_restart != 0:
            reasons.append("source_restart")
        if current.seq_lost_before > 0 or current.frame_seq != previous.frame_seq + 1:
            reasons.append("sequence_gap")
        delta_ms = current.stm32_timestamp_ms - previous.stm32_timestamp_ms
        if delta_ms <= 0:
            reasons.append("timestamp_non_monotonic")
        elif delta_ms != expected_dt_ms:
            reasons.append("timestamp_interval_anomaly")
        if reasons:
            segment += 1
            counts.update(reasons)
        segment_ids.append(segment)

    return tuple(segment_ids), dict(counts)


def _summarize_host_timing(records: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    """检查主机接收时间，说明为何不能用于采样周期计算。

    该检查是诊断性的，不会导致行被过滤；采样周期一律取 STM32 时间戳。
    """

    if not records:
        return {"available": False, "note": "无数据行"}

    avail_mono = "host_monotonic_ms" in records[0]
    avail_iso = "host_time_iso" in records[0]
    if not (avail_mono or avail_iso):
        return {"available": False, "note": "CSV 未包含主机时间列"}

    result: dict[str, Any] = {
        "available": True,
        "used_for_sampling_period": False,
    }
    mono_values: list[float] = []
    if avail_mono:
        for record in records:
            text = _text(record.get("host_monotonic_ms"))
            if text is None:
                continue
            try:
                value = float(text)
            except ValueError:
                continue
            if math.isfinite(value):
                mono_values.append(value)
        intervals = [current - previous for previous, current in pairwise(mono_values)]
        result["host_monotonic_ms"] = {
            "n_values": len(mono_values),
            "n_unique": len(set(mono_values)),
            "n_duplicate_or_non_increasing_intervals": sum(
                1 for value in intervals if value <= 0.0
            ),
            "n_non_periodic_intervals": sum(
                1 for value in intervals if abs(value - EXPECTED_DT_MS) > 1e-6
            ),
            "non_periodic_definition": (
                f"abs(interval - {EXPECTED_DT_MS}.0 ms) > 1e-6 ms"
            ),
            "interval_min_ms": min(intervals) if intervals else None,
            "interval_max_ms": max(intervals) if intervals else None,
            "interval_mean_ms": (sum(intervals) / len(intervals)) if intervals else None,
        }

    if avail_iso:
        iso_values = [
            text for record in records if (text := _text(record.get("host_time_iso")))
        ]
        result["host_time_iso"] = {
            "n_values": len(iso_values),
            "n_unique": len(set(iso_values)),
            "n_duplicate_rows": len(iso_values) - len(set(iso_values)),
        }

    result["note"] = (
        "主机接收时间存在调度/记录抖动与重复；不用于计算采样周期或建段，"
        "仅作为诊断记录。"
    )
    return result


def _summarize_experiment_diagnostics(
    samples: Sequence[Sample],
    rejected: Sequence[RejectedRow],
    expected_dt_ms: int,
) -> dict[str, Any]:
    """汇总 STM32 时序、序号、对齐标志与主机时间诊断。"""

    if samples:
        intervals = [
            current.stm32_timestamp_ms - previous.stm32_timestamp_ms
            for previous, current in pairwise(samples)
        ]
        interval_counts = Counter(intervals)
        delta_counts = {str(key): int(value) for key, value in sorted(interval_counts.items())}
        timestamps = [sample.stm32_timestamp_ms for sample in samples]
        seqs = [sample.frame_seq for sample in samples]
        stm32_timing = {
            "first_ms": timestamps[0],
            "last_ms": timestamps[-1],
            "span_ms": timestamps[-1] - timestamps[0],
            "timestamp_mod_period_nonzero_count": sum(
                1 for value in timestamps if value % expected_dt_ms != 0
            ),
            "interval_counts_ms": delta_counts,
            "nonincreasing_interval_count": sum(1 for value in intervals if value <= 0),
            "nonperiodic_interval_count": sum(
                1 for value in intervals if value != expected_dt_ms
            ),
        }
        sequence = {
            "first_frame_seq": seqs[0],
            "last_frame_seq": seqs[-1],
            "first_seq_is_one": seqs[0] == 1,
            "first_timestamp_is_one_period": timestamps[0] == expected_dt_ms,
            "seq_lost_before_nonzero_rows": sum(
                1 for sample in samples if sample.seq_lost_before > 0
            ),
            "source_restart_rows": sum(
                1 for sample in samples if sample.source_restart != 0
            ),
        }
    else:
        stm32_timing = {
            "first_ms": None,
            "last_ms": None,
            "span_ms": None,
            "timestamp_mod_period_nonzero_count": 0,
            "interval_counts_ms": {},
            "nonincreasing_interval_count": 0,
            "nonperiodic_interval_count": 0,
        }
        sequence = {
            "first_frame_seq": None,
            "last_frame_seq": None,
            "first_seq_is_one": False,
            "first_timestamp_is_one_period": False,
            "seq_lost_before_nonzero_rows": 0,
            "source_restart_rows": 0,
        }

    n = len(samples)
    with_angle = sum(1 for sample in samples if sample.angle_loop_updated is not None)
    with_position = sum(
        1 for sample in samples if sample.position_loop_updated is not None
    )
    alignment = {
        "n_usable_frames": n,
        "angle_loop_updated_field_present": with_angle,
        "angle_loop_updated_true": sum(
            1 for sample in samples if sample.angle_loop_updated == 1
        ),
        "position_loop_updated_field_present": with_position,
        "position_loop_updated_true": sum(
            1 for sample in samples if sample.position_loop_updated == 1
        ),
        "note": (
            "angle_loop_updated=1 表示本帧采集前本拍刚执行角度环并更新 PWM；"
            "这是输入对齐的日志证据，不等于独立实物同步验证。"
        ),
    }

    return {
        "stm32_timing": stm32_timing,
        "sequence": sequence,
        "firmware_alignment_evidence": alignment,
        "rejected_rows": len(rejected),
    }


def load_experiment(
    path: str | Path,
    *,
    source_id: str | None = None,
    expected_dt_ms: int = EXPECTED_DT_MS,
) -> ExperimentData:
    """读取并质控一个实验 CSV；只读，不修改原始文件。"""

    csv_path = Path(path)
    if not csv_path.is_file():
        raise FileNotFoundError(f"找不到输入 CSV: {csv_path}")
    if expected_dt_ms <= 0:
        raise ValueError("expected_dt_ms 必须为正")

    source = source_id or csv_path.stem
    raw_bytes = csv_path.read_bytes()
    sha256 = hashlib.sha256(raw_bytes).hexdigest()

    with csv_path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        fieldnames = reader.fieldnames
        if not fieldnames:
            raise DataFormatError(f"CSV 没有表头: {csv_path}")
        missing_columns = [column for column in REQUIRED_COLUMNS if column not in fieldnames]
        if missing_columns:
            raise DataFormatError(
                f"CSV 缺少必需字段 {missing_columns}: {csv_path}"
            )
        records = list(reader)

    if not records:
        raise DataFormatError(f"CSV 没有数据行: {csv_path}")

    samples: list[Sample] = []
    rejected: list[RejectedRow] = []
    for raw_index, record in enumerate(records):
        sample, rejection = _inspect_record(record, source, raw_index)
        if sample is not None:
            samples.append(sample)
        else:
            assert rejection is not None
            rejected.append(rejection)

    segment_ids, break_counts = _segment_samples(samples, expected_dt_ms)
    diagnostics = _summarize_experiment_diagnostics(samples, rejected, expected_dt_ms)
    diagnostics["host_timing"] = _summarize_host_timing(records)
    diagnostics["segment_break_counts"] = break_counts
    diagnostics["n_segments"] = (max(segment_ids) + 1) if segment_ids else 0
    diagnostics["n_segment_boundaries"] = max(0, diagnostics["n_segments"] - 1)
    diagnostics["segment_break_reason_labels"] = {
        key: BOUNDARY_REASON_LABELS.get(key, key) for key in break_counts
    }
    diagnostics["rejection_reason_labels"] = REJECTION_REASON_LABELS

    return ExperimentData(
        source_id=source,
        path=csv_path,
        sha256=sha256,
        raw_count=len(records),
        samples=tuple(samples),
        rejected=tuple(rejected),
        segment_ids=segment_ids,
        segment_break_counts=break_counts,
        diagnostics=diagnostics,
    )


def load_experiments(
    paths: Sequence[str | Path],
    *,
    expected_dt_ms: int = EXPECTED_DT_MS,
) -> tuple[ExperimentData, ...]:
    """按给定顺序加载多个独立实验文件并分配唯一 source_id。"""

    if not paths:
        raise ValueError("至少需要一个输入 CSV")

    file_paths = [Path(path) for path in paths]
    stems = [path.stem for path in file_paths]
    stem_counts = Counter(stems)
    used: Counter[str] = Counter()
    experiments: list[ExperimentData] = []
    for path, stem in zip(file_paths, stems):
        used[stem] += 1
        if stem_counts[stem] > 1:
            source_id = f"{stem}#{used[stem]}"
        else:
            source_id = stem
        experiments.append(
            load_experiment(path, source_id=source_id, expected_dt_ms=expected_dt_ms)
        )
    return tuple(experiments)


def _count_reasons(rows: Sequence[RejectedRow]) -> dict[str, Any]:
    all_reasons: Counter[str] = Counter()
    primary: Counter[str] = Counter()
    for row in rows:
        all_reasons.update(row.reasons)
        primary.update([row.primary_reason])
    # 所有已知原因始终输出（含计数 0），使“逐项检查过什么”可机读、可审计。
    all_reasons_output = {
        name: int(all_reasons.get(name, 0)) for name in REJECTION_REASON_PRIORITY
    }
    for name in sorted(set(all_reasons) - set(REJECTION_REASON_PRIORITY)):
        all_reasons_output[name] = int(all_reasons[name])
    ordered_primary = [
        name for name in REJECTION_REASON_PRIORITY if name in primary
    ] + sorted(set(primary) - set(REJECTION_REASON_PRIORITY))
    return {
        "all_reasons": all_reasons_output,
        "primary_reasons": {name: int(primary[name]) for name in ordered_primary},
    }


def build_quality_report(experiments: Sequence[ExperimentData]) -> dict[str, Any]:
    """生成可写入 data_quality.json 的完整数据质量结果。"""

    if not experiments:
        raise ValueError("没有实验数据")

    total_raw = sum(exp.raw_count for exp in experiments)
    total_usable = sum(exp.usable_count for exp in experiments)
    total_rejected = sum(len(exp.rejected) for exp in experiments)
    all_rejected = [row for exp in experiments for row in exp.rejected]
    reasons = _count_reasons(all_rejected)

    total_breaks: Counter[str] = Counter({name: 0 for name in BOUNDARY_REASON_LABELS})
    for exp in experiments:
        total_breaks.update(exp.segment_break_counts)

    files: list[dict[str, Any]] = []
    total_segments = 0
    total_boundaries = 0
    total_angle_true = 0
    total_angle_present = 0
    total_position_true = 0
    for exp in experiments:
        reasons_for_file = _count_reasons(exp.rejected)
        files.append(
            {
                "source_id": exp.source_id,
                "input_path": str(exp.path),
                "sha256": exp.sha256,
                "raw_rows": exp.raw_count,
                "usable_rows": exp.usable_count,
                "rejected_rows": len(exp.rejected),
                "usable_fraction": (
                    (exp.usable_count / exp.raw_count) if exp.raw_count else None
                ),
                "rejection_reason_counts": reasons_for_file["all_reasons"],
                "primary_rejection_reason_counts": reasons_for_file["primary_reasons"],
                "n_segments": exp.n_segments,
                "n_segment_boundaries": exp.n_segment_boundaries,
                "segment_break_counts": {
                    name: int(exp.segment_break_counts.get(name, 0))
                    for name in BOUNDARY_REASON_LABELS
                },
                "segment_break_reason_labels": {
                    key: BOUNDARY_REASON_LABELS.get(key, key)
                    for key in exp.segment_break_counts
                },
                "stm32_timing": exp.diagnostics["stm32_timing"],
                "sequence": exp.diagnostics["sequence"],
                "firmware_alignment_evidence": exp.diagnostics[
                    "firmware_alignment_evidence"
                ],
                "host_timing_check": exp.diagnostics["host_timing"],
            }
        )
        total_segments += exp.n_segments
        total_boundaries += exp.n_segment_boundaries
        alignment = exp.diagnostics["firmware_alignment_evidence"]
        total_angle_present += alignment["angle_loop_updated_field_present"]
        total_angle_true += alignment["angle_loop_updated_true"]
        total_position_true += alignment["position_loop_updated_true"]

    return {
        "schema_version": 1,
        "generated_by": "identification (fourth stage: linear state-space identification)",
        "inputs": {
            "n_files": len(experiments),
            "input_paths": [str(exp.path) for exp in experiments],
            "raw_rows": total_raw,
            "usable_rows": total_usable,
            "rejected_rows": total_rejected,
            "usable_fraction": (total_usable / total_raw) if total_raw else None,
        },
        "filtering_scope": (
            "row filtering removes invalid/incomplete/non-running/safety-stop frames; "
            "sequence gaps, restarts, timestamp anomalies and filtered-row gaps only "
            "create segment boundaries and never enter transitions/windows"
        ),
        "row_filter_policy": [
            "所有必需字段存在、可解析、有限；PWM 在 [-100, 100]",
            "valid_mask == 0x0F（四维状态全部有效）；若 all_state_valid 存在则必须为 1",
            "status == 0",
            "pid_running == 1",
            "safety_stop_triggered == 0",
        ],
        "boundary_policy": (
            "连续段仅包含原始 CSV 中相邻、序号连续、未重启、STM32 时间戳严格递增且"
            "间隔为 5 ms 的可用行；任何空档/异常都会切断转移与滚动窗口。"
        ),
        "totals": {
            "raw_rows": total_raw,
            "usable_rows": total_usable,
            "rejected_rows": total_rejected,
            "n_segments": total_segments,
            "n_segment_boundaries": total_boundaries,
            "rejection_reason_counts": reasons["all_reasons"],
            "primary_rejection_reason_counts": reasons["primary_reasons"],
            "segment_break_counts": dict(total_breaks),
            "angle_loop_updated_true": total_angle_true,
            "angle_loop_updated_field_present": total_angle_present,
            "position_loop_updated_true": total_position_true,
        },
        "reason_labels": {
            "rejection": REJECTION_REASON_LABELS,
            "boundary": BOUNDARY_REASON_LABELS,
        },
        "files": files,
        "notes": [
            "原始 CSV 只读；data 副本与输入原件 SHA-256 相同。",
            "采样周期只依据 STM32 timestamp_ms；主机时间仅作诊断，不参与建段或建模。",
            (
                "被过滤行数量为 0 不代表可以省略分段检查；本工程用合成数据测试覆盖了"
                "无效帧、断点、时间戳异常、重启和保护停机路径。"
            ),
        ],
    }


def segment_summary(experiments: Sequence[ExperimentData]) -> list[dict[str, Any]]:
    """返回每个实验的连续段摘要，供测试/审计使用。"""

    result: list[dict[str, Any]] = []
    for exp in experiments:
        result.append(
            {
                "source_id": exp.source_id,
                "n_samples": len(exp.samples),
                "n_segments": exp.n_segments,
                "n_segment_boundaries": exp.n_segment_boundaries,
                "segment_break_counts": dict(exp.segment_break_counts),
                "segment_ids": list(exp.segment_ids),
            }
        )
    return result
