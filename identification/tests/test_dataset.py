"""顺序划分、跨边界隔离、滚动窗口与多文件支持测试。"""

from __future__ import annotations

import numpy as np
import pytest

from identification.data_quality import load_experiment, load_experiments
from identification.dataset import (
    build_dataset,
    build_rollout_windows,
    split_ranges,
)
from identification.modeling import fit_linear_model
from identification.tests.helpers import (
    make_proportional_system,
    make_row,
    make_rows,
    write_rows,
)


def test_split_ranges_are_chronological_and_follow_70_15_15() -> None:
    assert split_ranges(6123) == {
        "fit": (0, 4286),
        "validation": (4286, 5204),
        "test": (5204, 6123),
    }
    assert split_ranges(100) == {
        "fit": (0, 70),
        "validation": (70, 85),
        "test": (85, 100),
    }
    # 余数归入测试集；三个子集都必须非空。
    assert split_ranges(7) == {
        "fit": (0, 4),
        "validation": (4, 5),
        "test": (5, 7),
    }
    with pytest.raises(ValueError, match="至少需要 7"):
        split_ranges(6)


def test_single_file_transitions_never_cross_split_boundaries(tmp_path) -> None:
    rows = make_proportional_system(200)
    experiment = load_experiment(write_rows(tmp_path / "single.csv", rows))
    bundle = build_dataset([experiment])

    assert bundle.rows["fit"].n_rows == 140
    assert bundle.rows["validation"].n_rows == 30
    assert bundle.rows["test"].n_rows == 30
    fit = bundle.transitions["fit"]
    validation = bundle.transitions["validation"]
    test = bundle.transitions["test"]
    assert fit.n_samples == 139
    assert validation.n_samples == 29
    assert test.n_samples == 29

    # 原始行顺序即 0..199；拟合的最后一行是 139，验证第一行是 140。
    assert fit.start_raw_indices.tolist() == list(range(139))
    assert fit.next_raw_indices.tolist() == list(range(1, 140))
    assert validation.start_raw_indices.tolist() == list(range(140, 169))
    assert validation.next_raw_indices.tolist() == list(range(141, 170))
    assert test.start_raw_indices.tolist() == list(range(170, 199))
    assert test.next_raw_indices.tolist() == list(range(171, 200))
    for transitions in (fit, validation, test):
        assert np.all(transitions.next_raw_indices == transitions.start_raw_indices + 1)
        assert np.all(
            transitions.next_timestamps_ms - transitions.start_timestamps_ms == 5
        )
        assert np.all(transitions.next_frame_seq == transitions.start_frame_seq + 1)
        assert set(transitions.sources) == {"single"}


def test_rollout_windows_are_contiguous_and_use_recorded_inputs(tmp_path) -> None:
    rows = make_proportional_system(50)
    experiment = load_experiment(write_rows(tmp_path / "windows.csv", rows))
    horizon = 4
    windows = build_rollout_windows([experiment], horizon)

    expected = {"fit": (0, 31), "validation": (35, 38), "test": (42, 46)}
    assert windows["fit"].n_windows == 31
    assert windows["validation"].n_windows == 3
    assert windows["test"].n_windows == 4
    assert windows["fit"].horizon_steps == horizon

    for split, (start_lo, start_hi) in expected.items():
        window = windows[split]
        assert window.start_raw_indices.tolist() == list(range(start_lo, start_hi))
        for window_index, start_raw in enumerate(window.start_raw_indices.tolist()):
            samples = experiment.samples
            assert start_lo <= start_raw < start_hi
            np.testing.assert_array_equal(
                window.initial_states[window_index],
                np.asarray(samples[start_raw].state),
            )
            np.testing.assert_array_equal(
                window.controls[window_index],
                np.asarray(
                    [samples[start_raw + offset].control for offset in range(horizon)]
                ),
            )
            np.testing.assert_array_equal(
                window.target_states[window_index],
                np.asarray(
                    [
                        samples[start_raw + 1 + offset].state
                        for offset in range(horizon)
                    ]
                ),
            )
            assert window.target_timestamps_ms[window_index].tolist() == [
                (start_raw + 1 + offset + 1) * 5 for offset in range(horizon)
            ]
            assert window.start_frame_seq[window_index] == start_raw + 1
            assert window.sources[window_index] == "windows"
            assert np.all(
                np.diff(
                    np.concatenate(
                        [
                            [window.start_timestamps_ms[window_index]],
                            window.target_timestamps_ms[window_index],
                        ]
                    )
                )
                == 5
            )


def test_windows_do_not_cross_filtered_row_gap(tmp_path) -> None:
    rows = make_rows(30)
    rows[10]["valid_mask"] = 0
    rows[10]["all_state_valid"] = 0
    experiment = load_experiment(write_rows(tmp_path / "gap.csv", rows))
    assert experiment.usable_count == 29
    assert [sample.raw_index for sample in experiment.samples] == [
        *range(10),
        *range(11, 30),
    ]
    # 可用 29 行：fit=20, validation=4, test=5；原始第 10 行被过滤。
    bundle = build_dataset([experiment])
    assert bundle.rows["fit"].n_rows == 20
    assert bundle.rows["validation"].n_rows == 4
    assert bundle.rows["test"].n_rows == 5

    horizon = 3
    windows = build_rollout_windows([experiment], horizon)
    assert windows["fit"].n_windows == 14  # 两段各 10 行：7 + 7
    assert windows["validation"].n_windows == 1
    assert windows["test"].n_windows == 2

    samples_by_raw = {sample.raw_index: sample for sample in experiment.samples}
    all_windows = [windows[split] for split in ("fit", "validation", "test")]
    for window in all_windows:
        for window_index, start_raw in enumerate(window.start_raw_indices.tolist()):
            raw_path = [start_raw + offset for offset in range(horizon + 1)]
            # 任何窗口都不得包含被过滤的原始行 10。
            assert 10 not in raw_path
            assert all(raw in samples_by_raw for raw in raw_path)
            np.testing.assert_array_equal(
                window.initial_states[window_index],
                np.asarray(samples_by_raw[start_raw].state),
            )
            for offset in range(horizon):
                sample = samples_by_raw[start_raw + 1 + offset]
                np.testing.assert_array_equal(
                    window.target_states[window_index, offset],
                    np.asarray(sample.state),
                )
            assert np.all(
                np.diff(
                    np.concatenate(
                        [
                            [window.start_timestamps_ms[window_index]],
                            window.target_timestamps_ms[window_index],
                        ]
                    )
                )
                == 5
            )
    # 若错误地跨过滤行拼接，会多出包含原始行 10 的窗口。
    naive_count = {"fit": 17, "validation": 1, "test": 2}
    assert {split: windows[split].n_windows for split in naive_count} != naive_count


def test_multiple_experiment_files_are_split_independently(tmp_path) -> None:
    rows_a = make_proportional_system(20)
    rows_b = make_proportional_system(30)
    path_a = write_rows(tmp_path / "experiment_a.csv", rows_a)
    path_b = write_rows(tmp_path / "experiment_b.csv", rows_b)
    experiments = load_experiments([path_a, path_b])
    assert [exp.source_id for exp in experiments] == ["experiment_a", "experiment_b"]

    bundle = build_dataset(experiments)
    # 每个文件独立 70/15/15：A(20)=14/3/3，B(30)=21/4/5。
    assert bundle.rows["fit"].n_rows == 35
    assert bundle.rows["validation"].n_rows == 7
    assert bundle.rows["test"].n_rows == 8
    assert bundle.rows["fit"].sources.count("experiment_a") == 14
    assert bundle.rows["fit"].sources.count("experiment_b") == 21
    assert bundle.transitions["fit"].n_samples == 13 + 20
    assert bundle.transitions["validation"].n_samples == 2 + 3
    assert bundle.transitions["test"].n_samples == 2 + 4

    for split in ("fit", "validation", "test"):
        transitions = bundle.transitions[split]
        assert len(transitions.sources) == transitions.n_samples
        for start, next_value, source in zip(
            transitions.start_raw_indices,
            transitions.next_raw_indices,
            transitions.sources,
        ):
            assert next_value == start + 1
            # 同一转移只能来自同一实验文件。
            assert source in {"experiment_a", "experiment_b"}
        assert transitions.sources.count("experiment_a") == {
            "fit": 13,
            "validation": 2,
            "test": 2,
        }[split]
        assert transitions.sources.count("experiment_b") == {
            "fit": 20,
            "validation": 3,
            "test": 4,
        }[split]

    manifest = bundle.split_manifest
    assert manifest["method"] == "per_experiment_chronological_70_15_15"
    assert len(manifest["by_experiment"]) == 2
    assert manifest["by_experiment"][0]["splits"]["fit"]["n_rows"] == 14
    assert manifest["by_experiment"][1]["splits"]["fit"]["n_rows"] == 21

    windows = build_rollout_windows(experiments, 2)
    assert windows["fit"].n_windows == 12 + 19
    assert windows["validation"].n_windows == 1 + 2
    assert windows["test"].n_windows == 1 + 3
    assert windows["fit"].sources.count("experiment_a") == 12
    assert windows["fit"].sources.count("experiment_b") == 19
    assert windows["validation"].sources.count("experiment_a") == 1
    assert windows["validation"].sources.count("experiment_b") == 2
    assert windows["test"].sources.count("experiment_a") == 1
    assert windows["test"].sources.count("experiment_b") == 3
    for split in ("fit", "validation", "test"):
        window = windows[split]
        for window_index in range(window.n_windows):
            times = np.concatenate(
                [
                    [window.start_timestamps_ms[window_index]],
                    window.target_timestamps_ms[window_index],
                ]
            )
            # 跨文件窗口会出现时间戳回跳/非 5 ms 步进，这里必须全部为 5 ms。
            assert np.all(np.diff(times) == 5)


def test_fit_parameters_and_scaler_do_not_depend_on_validation_or_test(
    tmp_path,
) -> None:
    rng = np.random.default_rng(1234)
    n_rows = 100
    base_states = rng.normal(scale=1.0, size=(n_rows, 4))
    base_controls = rng.uniform(-0.8, 0.8, size=n_rows)
    base_controls = np.round(base_controls * 100).astype(int)
    rows_a = [
        make_row(
            index,
            state=base_states[index],
            pwm_applied=int(base_controls[index]),
        )
        for index in range(n_rows)
    ]
    rows_b = [dict(row) for row in rows_a]
    # 保持前 70 行（fit 集）逐字节一致；仅剧烈改动验证/测试集状态和 PWM。
    for index in range(70, n_rows):
        rows_b[index] = make_row(
            index,
            state=base_states[index] + np.array([500.0, -300.0, 200.0, -100.0]),
            pwm_applied=-60 if index % 2 else 70,
        )

    exp_a = load_experiment(write_rows(tmp_path / "same_fit_a.csv", rows_a))
    exp_b = load_experiment(write_rows(tmp_path / "same_fit_b.csv", rows_b))
    bundle_a = build_dataset([exp_a])
    bundle_b = build_dataset([exp_b])
    fit_a = bundle_a.transitions["fit"]
    fit_b = bundle_b.transitions["fit"]

    # 前 70 行一致 ⇒ fit 集行/转移必须完全一致。
    np.testing.assert_array_equal(fit_a.states, fit_b.states)
    np.testing.assert_array_equal(fit_a.controls, fit_b.controls)
    np.testing.assert_array_equal(fit_a.next_states, fit_b.next_states)
    assert fit_a.n_samples == 69
    # 验证/测试集确实已被改动，防止测试因两份数据恰好相同而失去意义。
    assert not np.allclose(
        bundle_a.transitions["validation"].states,
        bundle_b.transitions["validation"].states,
    )
    assert not np.allclose(
        bundle_a.transitions["test"].controls,
        bundle_b.transitions["test"].controls,
    )

    model_a = fit_linear_model(fit_a.states, fit_a.next_states, fit_a.controls)
    model_b = fit_linear_model(fit_b.states, fit_b.next_states, fit_b.controls)
    # 验证/测试集变化绝不改变拟合参数或标准化统计量。
    np.testing.assert_array_equal(model_a.A, model_b.A)
    np.testing.assert_array_equal(model_a.B, model_b.B)
    np.testing.assert_array_equal(model_a.c, model_b.c)
    np.testing.assert_array_equal(model_a.scaler_mean, model_b.scaler_mean)
    np.testing.assert_array_equal(model_a.scaler_scale, model_b.scaler_scale)

    expected_mean = np.column_stack(
        [fit_a.states, fit_a.controls]
    ).mean(axis=0)
    np.testing.assert_allclose(model_a.scaler_mean, expected_mean)
    # 若误用全部行，均值会明显不同。
    full_mean = np.column_stack(
        [
            np.vstack(
                [bundle_a.rows[split].states for split in ("fit", "validation", "test")]
            ),
            np.concatenate(
                [bundle_a.rows[split].controls for split in ("fit", "validation", "test")]
            ),
        ]
    ).mean(axis=0)
    assert not np.allclose(model_a.scaler_mean, full_mean)

    # 单步转移/滚动窗口也都不得跨数据集边界。
    for split in ("fit", "validation", "test"):
        trans = bundle_a.transitions[split]
        for start_raw, next_raw in zip(
            trans.start_raw_indices, trans.next_raw_indices
        ):
            assert next_raw == start_raw + 1
            if split == "fit":
                assert start_raw < 69 and next_raw <= 69
            elif split == "validation":
                assert start_raw >= 70 and next_raw <= 84
            else:
                assert start_raw >= 85
        assert np.all(trans.next_frame_seq == trans.start_frame_seq + 1)
        assert np.all(
            trans.next_timestamps_ms - trans.start_timestamps_ms == 5
        )
