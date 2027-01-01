"""顺序划分、无泄漏状态转移与多步滚动窗口构建。

关键不变量
----------
1. 每个实验文件内按可用行的原始时间顺序做 70%/15%/15% 划分；不随机打乱。
2. 先划分，后构建转移；转移只来自同一实验、同一子集、同一连续段中的相邻行。
3. 滚动预测窗口只用初始真实状态和窗口内记录的输入；窗口内不注入真实状态。
4. 不同实验文件之间永不拼接成转移或滚动窗口。
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from .constants import (
    SAMPLE_PERIOD_S,
    SPLIT_FRACTIONS,
    SPLIT_LABELS,
    SPLIT_NAMES,
    SPLIT_PERCENTAGES,
)
from .data_quality import ExperimentData


@dataclass(frozen=True)
class RowSet:
    """某一子集内全部可用行（用于统计与图），不含跨边界拼接。"""

    states: np.ndarray
    controls: np.ndarray
    pwm_applied: np.ndarray
    timestamps_ms: np.ndarray
    frame_seq: np.ndarray
    raw_indices: np.ndarray
    sources: tuple[str, ...]
    segment_keys: tuple[str, ...]

    @property
    def n_rows(self) -> int:
        return int(self.states.shape[0])


@dataclass(frozen=True)
class TransitionSet:
    """单步状态转移样本：states[k], controls[k] -> next_states[k]。"""

    states: np.ndarray
    controls: np.ndarray
    next_states: np.ndarray
    start_timestamps_ms: np.ndarray
    next_timestamps_ms: np.ndarray
    start_frame_seq: np.ndarray
    next_frame_seq: np.ndarray
    start_raw_indices: np.ndarray
    next_raw_indices: np.ndarray
    sources: tuple[str, ...]
    segment_keys: tuple[str, ...]

    @property
    def n_samples(self) -> int:
        return int(self.states.shape[0])


@dataclass(frozen=True)
class RolloutWindows:
    """固定长度 H 的滚动预测窗口。

    ``initial_states[w]`` 是窗口唯一允许注入的真实状态；
    ``controls[w, k]`` 是记录中窗口内的 PWM 输入（步 k 使用）；
    ``target_states[w, k]`` 是仅用于评估的真实第 k+1 步状态，绝不反馈给模型。
    """

    initial_states: np.ndarray
    controls: np.ndarray
    target_states: np.ndarray
    start_timestamps_ms: np.ndarray
    target_timestamps_ms: np.ndarray
    start_frame_seq: np.ndarray
    start_raw_indices: np.ndarray
    sources: tuple[str, ...]

    @property
    def n_windows(self) -> int:
        return int(self.initial_states.shape[0])

    @property
    def horizon_steps(self) -> int:
        return int(self.controls.shape[1])


@dataclass(frozen=True)
class DatasetBundle:
    """完整数据集视图：按子集组织的行、单步转移和划分清单。"""

    rows: dict[str, RowSet]
    transitions: dict[str, TransitionSet]
    split_manifest: dict[str, Any]


def split_ranges(n_rows: int) -> dict[str, tuple[int, int]]:
    """按整数百分比返回每个实验文件内的顺序切片 ``[start, stop)``。

    使用 ``n * pct // 100`` 避免浮点边界误差；70/15/15 的余数归入测试集，
    因此实际比例与目标值的偏差不超过 1 行。小文件至少需要 7 个可用行，
    否则无法保证三个子集均非空。
    """

    if isinstance(n_rows, bool) or not isinstance(n_rows, int):
        raise TypeError("n_rows 必须为整数")
    if n_rows < 7:
        raise ValueError(
            f"每个实验文件至少需要 7 个可用行才能划分 70/15/15（当前 {n_rows}）"
        )
    n_fit = (n_rows * SPLIT_PERCENTAGES["fit"]) // 100
    n_validation = (n_rows * SPLIT_PERCENTAGES["validation"]) // 100
    n_test = n_rows - n_fit - n_validation
    if min(n_fit, n_validation, n_test) < 1:
        raise ValueError(
            f"可用行数 {n_rows} 无法得到非空的 70/15/15 三个子集"
        )
    return {
        "fit": (0, n_fit),
        "validation": (n_fit, n_fit + n_validation),
        "test": (n_fit + n_validation, n_rows),
    }


def _segment_runs(
    segment_ids: Sequence[int], start: int, stop: int
) -> list[tuple[int, int]]:
    """返回子集切片内由同一连续段组成的最大区间。"""

    if start >= stop:
        return []
    runs: list[tuple[int, int]] = []
    run_start = start
    for index in range(start + 1, stop):
        if segment_ids[index] != segment_ids[index - 1]:
            runs.append((run_start, index))
            run_start = index
    runs.append((run_start, stop))
    return runs


def _segments_for_slice(
    segment_ids: Sequence[int], start: int, stop: int
) -> list[list[int]]:
    """按连续段返回切片的索引列表（供测试与窗口构建复用）。"""

    return [list(range(run_start, run_stop)) for run_start, run_stop in _segment_runs(segment_ids, start, stop)]


def _concat_vector(parts: Sequence[np.ndarray], dtype: np.dtype[Any]) -> np.ndarray:
    if not parts:
        return np.empty((0,), dtype=dtype)
    return np.concatenate(parts).astype(dtype, copy=False)


def _concat_matrix(
    parts: Sequence[np.ndarray], columns: int, dtype: np.dtype[Any]
) -> np.ndarray:
    if not parts:
        return np.empty((0, columns), dtype=dtype)
    return np.concatenate(parts, axis=0).astype(dtype, copy=False)


def _experiment_arrays(
    experiment: ExperimentData,
) -> tuple[
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
    np.ndarray,
]:
    """将可用样本转为连续的 NumPy 数组（顺序即 CSV 行顺序）。"""

    samples = experiment.samples
    n = len(samples)
    states = np.asarray([sample.state for sample in samples], dtype=np.float64).reshape(n, 4)
    controls = np.asarray([sample.control for sample in samples], dtype=np.float64)
    pwm = np.asarray([sample.pwm_applied for sample in samples], dtype=np.int64)
    timestamps = np.asarray(
        [sample.stm32_timestamp_ms for sample in samples], dtype=np.int64
    )
    frame_seq = np.asarray([sample.frame_seq for sample in samples], dtype=np.int64)
    raw_indices = np.asarray([sample.raw_index for sample in samples], dtype=np.int64)
    segment_ids = np.asarray(experiment.segment_ids, dtype=np.int64)
    return states, controls, pwm, timestamps, frame_seq, raw_indices, segment_ids


def build_dataset(experiments: Sequence[ExperimentData]) -> DatasetBundle:
    """按实验文件内顺序 70/15/15 划分并构建单步转移。

    先给每个文件划分子集，再只在该文件、该子集、该连续段内部配对相邻行；
    因此不存在跨文件、跨子集或跨断点的状态转移。
    """

    if not experiments:
        raise ValueError("没有实验数据")

    row_parts: dict[str, dict[str, list[Any]]] = {
        name: {
            "states": [],
            "controls": [],
            "pwm": [],
            "timestamps": [],
            "frame_seq": [],
            "raw_indices": [],
            "sources": [],
            "segment_keys": [],
        }
        for name in SPLIT_NAMES
    }
    transition_parts: dict[str, dict[str, list[Any]]] = {
        name: {
            "states": [],
            "controls": [],
            "next_states": [],
            "start_timestamps": [],
            "next_timestamps": [],
            "start_seq": [],
            "next_seq": [],
            "start_raw": [],
            "next_raw": [],
            "sources": [],
            "segment_keys": [],
        }
        for name in SPLIT_NAMES
    }
    manifest_by_experiment: list[dict[str, Any]] = []
    manifest_totals: dict[str, dict[str, Any]] = {
        name: {
            "n_rows": 0,
            "n_transitions": 0,
            "n_segments": 0,
        }
        for name in SPLIT_NAMES
    }

    for experiment in experiments:
        arrays = _experiment_arrays(experiment)
        states, controls, pwm, timestamps, frame_seq, raw_indices, segment_ids = arrays
        n_rows = len(experiment.samples)
        ranges = split_ranges(n_rows)
        exp_entry: dict[str, Any] = {
            "source_id": experiment.source_id,
            "n_usable_rows": n_rows,
            "n_data_segments": experiment.n_segments,
            "splits": {},
        }

        for split in SPLIT_NAMES:
            start, stop = ranges[split]
            runs = _segment_runs(segment_ids, start, stop)
            if not runs:
                raise ValueError(f"{experiment.source_id} 的 {split} 子集为空")

            # 行集合：保留该子集全部可用行，即使它们属于不同连续段。
            row_bucket = row_parts[split]
            row_bucket["states"].append(states[start:stop])
            row_bucket["controls"].append(controls[start:stop])
            row_bucket["pwm"].append(pwm[start:stop])
            row_bucket["timestamps"].append(timestamps[start:stop])
            row_bucket["frame_seq"].append(frame_seq[start:stop])
            row_bucket["raw_indices"].append(raw_indices[start:stop])
            for index in range(start, stop):
                row_bucket["sources"].append(experiment.source_id)
                row_bucket["segment_keys"].append(
                    f"{experiment.source_id}/segment-{int(segment_ids[index])}"
                )

            # 单步转移：只在同一 run 内配对相邻可用行。
            n_transitions = 0
            for run_start, run_stop in runs:
                if run_stop - run_start < 2:
                    continue
                pair_starts = np.arange(run_start, run_stop - 1, dtype=np.int64)
                pair_ends = pair_starts + 1
                n_transitions += int(pair_starts.size)
                bucket = transition_parts[split]
                bucket["states"].append(states[pair_starts])
                bucket["controls"].append(controls[pair_starts])
                bucket["next_states"].append(states[pair_ends])
                bucket["start_timestamps"].append(timestamps[pair_starts])
                bucket["next_timestamps"].append(timestamps[pair_ends])
                bucket["start_seq"].append(frame_seq[pair_starts])
                bucket["next_seq"].append(frame_seq[pair_ends])
                bucket["start_raw"].append(raw_indices[pair_starts])
                bucket["next_raw"].append(raw_indices[pair_ends])
                bucket["sources"].extend(
                    [experiment.source_id] * len(pair_starts)
                )
                bucket["segment_keys"].extend(
                    [
                        f"{experiment.source_id}/segment-{int(segment_ids[index])}"
                        for index in pair_starts
                    ]
                )
            split_entry = {
                "split": split,
                "split_label": SPLIT_LABELS[split],
                "row_start": start,
                "row_stop": stop,
                "n_rows": stop - start,
                "n_transitions": n_transitions,
                "n_segments": len(runs),
                "n_segment_runs": len(runs),
                "frame_seq_first": int(frame_seq[start]),
                "frame_seq_last": int(frame_seq[stop - 1]),
                "timestamp_ms_first": int(timestamps[start]),
                "timestamp_ms_last": int(timestamps[stop - 1]),
                "segment_ids_in_order": [int(segment_ids[start])]
                + [
                    int(segment_ids[index])
                    for index in range(start + 1, stop)
                    if segment_ids[index] != segment_ids[index - 1]
                ],
            }
            exp_entry["splits"][split] = split_entry
            manifest_totals[split]["n_rows"] += stop - start
            manifest_totals[split]["n_transitions"] += n_transitions
            manifest_totals[split]["n_segments"] += len(runs)

        manifest_by_experiment.append(exp_entry)

    rows: dict[str, RowSet] = {}
    transitions: dict[str, TransitionSet] = {}
    total_usable = sum(experiment.usable_count for experiment in experiments)
    for split in SPLIT_NAMES:
        row_bucket = row_parts[split]
        rows[split] = RowSet(
            states=_concat_matrix(row_bucket["states"], 4, np.float64),
            controls=_concat_vector(row_bucket["controls"], np.float64),
            pwm_applied=_concat_vector(row_bucket["pwm"], np.int64),
            timestamps_ms=_concat_vector(row_bucket["timestamps"], np.int64),
            frame_seq=_concat_vector(row_bucket["frame_seq"], np.int64),
            raw_indices=_concat_vector(row_bucket["raw_indices"], np.int64),
            sources=tuple(row_bucket["sources"]),
            segment_keys=tuple(row_bucket["segment_keys"]),
        )
        bucket = transition_parts[split]
        transitions[split] = TransitionSet(
            states=_concat_matrix(bucket["states"], 4, np.float64),
            controls=_concat_vector(bucket["controls"], np.float64),
            next_states=_concat_matrix(bucket["next_states"], 4, np.float64),
            start_timestamps_ms=_concat_vector(
                bucket["start_timestamps"], np.int64
            ),
            next_timestamps_ms=_concat_vector(bucket["next_timestamps"], np.int64),
            start_frame_seq=_concat_vector(bucket["start_seq"], np.int64),
            next_frame_seq=_concat_vector(bucket["next_seq"], np.int64),
            start_raw_indices=_concat_vector(bucket["start_raw"], np.int64),
            next_raw_indices=_concat_vector(bucket["next_raw"], np.int64),
            sources=tuple(bucket["sources"]),
            segment_keys=tuple(bucket["segment_keys"]),
        )

    for split in SPLIT_NAMES:
        n_rows = rows[split].n_rows
        manifest_totals[split]["actual_fraction"] = (
            n_rows / total_usable if total_usable else None
        )

    split_manifest = {
        "method": "per_experiment_chronological_70_15_15",
        "method_description": (
            "对每个实验文件内的可用行按原始时间顺序独立执行 70%/15%/15% 划分，"
            "然后按子集汇总；不随机打乱。每个文件的三个子集都非空且按时间顺序。"
        ),
        "requested_fractions": dict(SPLIT_FRACTIONS),
        "requested_percentages": dict(SPLIT_PERCENTAGES),
        "remainder_policy": "整数百分比向下取整，剩余行归入留出测试集",
        "by_experiment": manifest_by_experiment,
        "totals": manifest_totals,
    }
    return DatasetBundle(rows=rows, transitions=transitions, split_manifest=split_manifest)


def build_rollout_windows(
    experiments: Sequence[ExperimentData],
    horizon_steps: int,
) -> dict[str, RolloutWindows]:
    """构建长度固定为 ``horizon_steps`` 的滚动窗口集合。

    窗口只从同一实验、同一子集、同一连续段内部取连续行；不以任何方式跨
    文件、跨子集、跨过滤空档或跨时间戳断点。若某子集没有足够的连续帧，
    会显式报错，提示缩短步长或补充数据。
    """

    if not experiments:
        raise ValueError("没有实验数据")
    if isinstance(horizon_steps, bool) or not isinstance(horizon_steps, int):
        raise TypeError("horizon_steps 必须为整数")
    if horizon_steps < 1:
        raise ValueError("horizon_steps 必须 >= 1")

    parts: dict[str, dict[str, list[np.ndarray]]] = {
        name: {
            "initial": [],
            "controls": [],
            "targets": [],
            "start_timestamps": [],
            "target_timestamps": [],
            "start_seq": [],
            "start_raw": [],
            "sources": [],
        }
        for name in SPLIT_NAMES
    }

    split_had_window = {name: False for name in SPLIT_NAMES}
    for experiment in experiments:
        arrays = _experiment_arrays(experiment)
        states, controls, _, timestamps, frame_seq, raw_indices, segment_ids = arrays
        n_rows = len(experiment.samples)
        ranges = split_ranges(n_rows)

        for split in SPLIT_NAMES:
            start, stop = ranges[split]
            runs = _segment_runs(segment_ids, start, stop)
            for run_start, run_stop in runs:
                run_length = run_stop - run_start
                if run_length <= horizon_steps:
                    continue
                starts = np.arange(
                    run_start, run_stop - horizon_steps, dtype=np.int64
                )
                # 每个窗口使用 [s, u_0..u_{H-1}, s_1..s_H]；
                # 真实后续状态只放进 target_states 用于评估。
                window_controls = np.stack(
                    [controls[index : index + horizon_steps] for index in starts],
                    axis=0,
                )
                window_targets = np.stack(
                    [
                        states[index + 1 : index + horizon_steps + 1]
                        for index in starts
                    ],
                    axis=0,
                )
                window_target_timestamps = np.stack(
                    [
                        timestamps[index + 1 : index + horizon_steps + 1]
                        for index in starts
                    ],
                    axis=0,
                )
                split_had_window[split] = True
                bucket = parts[split]
                bucket["initial"].append(states[starts])
                bucket["controls"].append(window_controls)
                bucket["targets"].append(window_targets)
                bucket["start_timestamps"].append(timestamps[starts])
                bucket["target_timestamps"].append(window_target_timestamps)
                bucket["start_seq"].append(frame_seq[starts])
                bucket["start_raw"].append(raw_indices[starts])
                bucket["sources"].extend([experiment.source_id] * len(starts))

    for split in SPLIT_NAMES:
        if not split_had_window[split]:
            raise ValueError(
                f"子集 {split} 没有任何长度为 {horizon_steps} 步的连续窗口；"
                "请缩短 horizon 或补充连续数据"
            )

    windows: dict[str, RolloutWindows] = {}
    for split in SPLIT_NAMES:
        bucket = parts[split]
        windows[split] = RolloutWindows(
            initial_states=np.concatenate(bucket["initial"], axis=0),
            controls=np.concatenate(bucket["controls"], axis=0),
            target_states=np.concatenate(bucket["targets"], axis=0),
            start_timestamps_ms=np.concatenate(bucket["start_timestamps"], axis=0),
            target_timestamps_ms=np.concatenate(
                bucket["target_timestamps"], axis=0
            ),
            start_frame_seq=np.concatenate(bucket["start_seq"], axis=0),
            start_raw_indices=np.concatenate(bucket["start_raw"], axis=0),
            sources=tuple(bucket["sources"]),
        )
    return windows


def horizon_seconds(horizon_steps: int) -> float:
    """步长换算为秒（四舍五入到 12 位，避免 0.30000000000000004）。"""

    return round(horizon_steps * SAMPLE_PERIOD_S, 12)


def describe_windows(windows: RolloutWindows) -> dict[str, int]:
    """输出滚动窗口维度摘要，便于报告和测试核验。"""

    return {
        "n_windows": windows.n_windows,
        "horizon_steps": windows.horizon_steps,
        "n_state_columns": int(windows.initial_states.shape[1]),
    }
