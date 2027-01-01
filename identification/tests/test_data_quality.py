"""数据过滤、断点、重启、保护停机与时间戳异常测试。"""

from __future__ import annotations

import csv

import pytest

from identification.constants import REQUIRED_COLUMNS
from identification.data_quality import (
    DataFormatError,
    build_quality_report,
    load_experiment,
)
from identification.dataset import build_dataset
from identification.tests.helpers import (
    DEFAULT_COLUMNS,
    make_rows,
    write_rows,
)


def _load(tmp_path, rows, name="sample.csv"):
    path = write_rows(tmp_path / name, rows)
    return load_experiment(path)


def test_invalid_rows_are_filtered_with_explicit_reasons(tmp_path) -> None:
    rows = make_rows(16)
    rows[2]["valid_mask"] = 0x07
    rows[2]["all_state_valid"] = 0
    rows[3]["alpha_rad"] = float("nan")
    rows[4]["status"] = 8
    rows[5]["pid_running"] = 0
    rows[6]["safety_stop_triggered"] = 1
    rows[7]["alpha_rad"] = ""  # 缺失值
    rows[8]["pwm_applied"] = 101
    rows[9]["all_state_valid"] = 0  # 与 valid_mask=0x0F 不一致
    rows[10]["theta_rad"] = "nan"
    rows[11]["source_restart"] = 2

    experiment = _load(tmp_path, rows)
    assert experiment.raw_count == 16
    assert experiment.usable_count == 6
    assert len(experiment.rejected) == 10
    assert [sample.raw_index for sample in experiment.samples] == [0, 1, 12, 13, 14, 15]

    by_raw = {row.raw_index: row for row in experiment.rejected}
    assert set(by_raw) == {2, 3, 4, 5, 6, 7, 8, 9, 10, 11}
    assert "invalid_state_mask" in by_raw[2].reasons
    assert "non_finite_value" in by_raw[3].reasons
    assert "nonzero_status" in by_raw[4].reasons
    assert "pid_not_running" in by_raw[5].reasons
    assert "safety_stop_triggered" in by_raw[6].reasons
    assert "missing_value" in by_raw[7].reasons
    assert "pwm_out_of_range" in by_raw[8].reasons
    assert "inconsistent_all_state_valid" in by_raw[9].reasons
    assert "non_finite_value" in by_raw[10].reasons
    assert "malformed_value" in by_raw[11].reasons
    for rejection in experiment.rejected:
        assert rejection.primary_reason == rejection.reasons[0]

    # 过滤掉中间行后，左右可用行不能算作同一连续段。
    assert experiment.n_segments == 2
    assert experiment.segment_break_counts["filtered_row_gap"] == 1

    quality = build_quality_report([experiment])
    assert quality["inputs"]["raw_rows"] == 16
    assert quality["inputs"]["usable_rows"] == 6
    assert quality["inputs"]["rejected_rows"] == 10
    counts = quality["totals"]["rejection_reason_counts"]
    assert counts["invalid_state_mask"] == 1
    assert counts["non_finite_value"] == 2
    assert counts["nonzero_status"] == 1
    assert counts["pid_not_running"] == 1
    assert counts["safety_stop_triggered"] == 1
    assert counts["missing_value"] == 1
    assert counts["pwm_out_of_range"] == 1
    assert counts["inconsistent_all_state_valid"] == 1
    assert counts["malformed_value"] == 1


def test_transitions_cannot_cross_sequence_gap_restart_or_filtered_frame(
    tmp_path,
) -> None:
    rows = make_rows(10)
    rows[2]["seq_lost_before"] = 1
    rows[4]["source_restart"] = 1
    rows[6]["valid_mask"] = 0
    rows[6]["all_state_valid"] = 0
    rows[8]["frame_seq"] = 20
    rows[9]["frame_seq"] = 21

    experiment = _load(tmp_path, rows)
    assert experiment.usable_count == 9
    assert [sample.raw_index for sample in experiment.samples] == [
        0,
        1,
        2,
        3,
        4,
        5,
        7,
        8,
        9,
    ]
    # 0-1 | 2-3 | 4-5 | 7 | 8-9（最后一段由 frame_seq 从 8 跳 20 切开）
    assert experiment.segment_ids == (0, 0, 1, 1, 2, 2, 3, 4, 4)
    assert experiment.n_segments == 5
    break_counts = experiment.segment_break_counts
    assert break_counts["sequence_gap"] >= 2
    assert break_counts["source_restart"] == 1
    assert break_counts["filtered_row_gap"] == 1

    bundle = build_dataset([experiment])
    fit = bundle.transitions["fit"]
    validation = bundle.transitions["validation"]
    test = bundle.transitions["test"]

    assert fit.n_samples == 3
    assert validation.n_samples == 0
    assert test.n_samples == 1
    # 允许的相邻对仅在这些位置；没有跨断点的 1->2、3->4、5->7、7->8。
    assert fit.start_raw_indices.tolist() == [0, 2, 4]
    assert fit.next_raw_indices.tolist() == [1, 3, 5]
    assert test.start_raw_indices.tolist() == [8]
    assert test.next_raw_indices.tolist() == [9]
    for transitions in (fit, test):
        assert np_diff_5(transitions.start_timestamps_ms, transitions.next_timestamps_ms)
        assert all(
            next_raw == start_raw + 1
            for start_raw, next_raw in zip(
                transitions.start_raw_indices, transitions.next_raw_indices
            )
        )
    assert bundle.split_manifest["totals"]["fit"]["n_transitions"] == 3
    assert bundle.split_manifest["totals"]["validation"]["n_transitions"] == 0
    assert bundle.split_manifest["totals"]["test"]["n_transitions"] == 1


def test_timestamp_interval_anomaly_cuts_segment(tmp_path) -> None:
    rows = make_rows(12)
    rows[2]["stm32_timestamp_ms"] = 20  # 10 -> 20 ms，间隔 10 ms
    for index in range(3, 12):
        rows[index]["stm32_timestamp_ms"] += 5  # 保持其后为 5 ms 网格

    experiment = _load(tmp_path, rows)
    assert experiment.usable_count == 12
    assert experiment.n_segments == 2
    assert experiment.segment_break_counts == {"timestamp_interval_anomaly": 1}
    assert experiment.samples[2].stm32_timestamp_ms == 20
    assert experiment.samples[1].stm32_timestamp_ms == 10

    bundle = build_dataset([experiment])
    fit = bundle.transitions["fit"]
    test = bundle.transitions["test"]
    # fit 行 0..7：允许 0->1、2->3..6->7；禁止 1->2。
    assert fit.start_raw_indices.tolist() == [0, 2, 3, 4, 5, 6]
    # test 行 9..11：9->10、10->11。
    assert test.start_raw_indices.tolist() == [9, 10]
    for transitions in (fit, test):
        assert np_diff_5(transitions.start_timestamps_ms, transitions.next_timestamps_ms)
    assert not (fit.start_raw_indices == 1).any()


def test_duplicate_or_backward_timestamp_cuts_segment(tmp_path) -> None:
    rows = make_rows(12)
    rows[3]["stm32_timestamp_ms"] = 15  # 与上一行重复，dt=0
    rows[4]["stm32_timestamp_ms"] = 25  # 从 15 跳 10 ms

    experiment = _load(tmp_path, rows)
    assert experiment.usable_count == 12
    assert experiment.n_segments == 3
    assert experiment.segment_break_counts["timestamp_non_monotonic"] == 1
    assert experiment.segment_break_counts["timestamp_interval_anomaly"] == 1

    bundle = build_dataset([experiment])
    fit = bundle.transitions["fit"]
    # fit 行 0..7：0->1、1->2；2->3(dt=0)、3->4(dt=10) 被禁止；4->5..6->7 允许。
    assert fit.start_raw_indices.tolist() == [0, 1, 4, 5, 6]
    assert not (fit.start_raw_indices == 2).any()
    assert not (fit.start_raw_indices == 3).any()
    assert np_diff_5(fit.start_timestamps_ms, fit.next_timestamps_ms)


def test_host_time_anomalies_are_diagnosed_but_not_used_for_filtering(
    tmp_path,
) -> None:
    rows = make_rows(6)
    mono = [100.0, 105.0, 105.0, 112.0, 120.0, 125.0]
    iso = [
        "2026-12-31T19:00:00.100-08:00",
        "2026-12-31T19:00:00.105-08:00",
        "2026-12-31T19:00:00.105-08:00",
        "2026-12-31T19:00:00.112-08:00",
        "2026-12-31T19:00:00.120-08:00",
        "2026-12-31T19:00:00.125-08:00",
    ]
    for index, row in enumerate(rows):
        row["host_monotonic_ms"] = mono[index]
        row["host_time_iso"] = iso[index]
    columns = [*DEFAULT_COLUMNS, "host_monotonic_ms", "host_time_iso"]
    path = write_rows(tmp_path / "host.csv", rows, columns=columns)
    experiment = load_experiment(path)

    # 主机时间异常不剔除行，也不改变 STM32 采样的连续段。
    assert experiment.usable_count == 6
    assert experiment.n_segments == 1
    assert experiment.segment_break_counts == {}
    timing = experiment.diagnostics["host_timing"]
    assert timing["used_for_sampling_period"] is False
    mono_info = timing["host_monotonic_ms"]
    assert mono_info["n_values"] == 6
    assert mono_info["n_unique"] == 5
    assert mono_info["n_duplicate_or_non_increasing_intervals"] == 1
    assert mono_info["n_non_periodic_intervals"] == 3
    assert mono_info["interval_min_ms"] == 0.0
    assert mono_info["interval_max_ms"] == 8.0
    assert timing["host_time_iso"]["n_duplicate_rows"] == 1
    # STM32 时间仍严格 5 ms。
    assert experiment.diagnostics["stm32_timing"]["interval_counts_ms"] == {"5": 5}


def test_missing_required_column_and_empty_csv_raise(tmp_path) -> None:
    rows = make_rows(8)
    bad_columns = [column for column in DEFAULT_COLUMNS if column != "alpha_rad"]
    path = write_rows(tmp_path / "missing_column.csv", rows, columns=bad_columns)
    with pytest.raises(DataFormatError, match="alpha_rad"):
        load_experiment(path)

    empty_path = tmp_path / "empty.csv"
    with empty_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(REQUIRED_COLUMNS)
    with pytest.raises(DataFormatError, match="没有数据行"):
        load_experiment(empty_path)


def np_diff_5(
    start_timestamps: list[int] | object, next_timestamps: list[int] | object
) -> bool:
    """测试辅助：所有转移的 STM32 时间差都必须是 5 ms。"""

    return all(
        int(next_value) - int(start_value) == 5
        for start_value, next_value in zip(start_timestamps, next_timestamps)
    )

