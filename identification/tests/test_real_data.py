"""真实输入数据完整性检查与完整流水线端到端测试（输出写入临时目录）。"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from identification.constants import MODEL_STATUS, SPLIT_NAMES
from identification.data_quality import load_experiment
from identification.pipeline import OUTPUT_FILES, run_identification

REPO_ROOT = Path(__file__).resolve().parents[2]
RAW_CSV = REPO_ROOT / "data" / "raw" / "PID_balance_01.csv"
EXPECTED_SHA256 = "8a5da556951e01b979906c95b347e2e6b45f4372ef450b5ab8d73445393de567"


def test_canonical_raw_csv_is_unchanged_and_fully_usable() -> None:
    assert RAW_CSV.is_file(), f"缺少工程输入副本: {RAW_CSV}"
    actual_sha = hashlib.sha256(RAW_CSV.read_bytes()).hexdigest()
    assert actual_sha == EXPECTED_SHA256

    experiment = load_experiment(RAW_CSV)
    assert experiment.raw_count == 6123
    assert experiment.usable_count == 6123
    assert len(experiment.rejected) == 0
    assert experiment.n_segments == 1
    assert experiment.n_segment_boundaries == 0
    assert experiment.segment_break_counts == {}

    sequence = experiment.diagnostics["sequence"]
    timing = experiment.diagnostics["stm32_timing"]
    alignment = experiment.diagnostics["firmware_alignment_evidence"]
    assert sequence["first_frame_seq"] == 12201
    assert sequence["last_frame_seq"] == 18323
    assert sequence["first_seq_is_one"] is False
    assert timing["first_ms"] == 61005
    assert timing["last_ms"] == 91615
    assert timing["span_ms"] == 30610
    assert timing["interval_counts_ms"] == {"5": 6122}
    assert timing["nonperiodic_interval_count"] == 0
    assert timing["nonincreasing_interval_count"] == 0
    assert alignment["angle_loop_updated_true"] == 6123
    assert alignment["position_loop_updated_true"] == 612

    # 主机时间确有重复/非周期，证明不能作为采样时基。
    host = experiment.diagnostics["host_timing"]
    assert host["used_for_sampling_period"] is False
    assert host["host_monotonic_ms"]["n_duplicate_or_non_increasing_intervals"] > 0
    assert host["host_monotonic_ms"]["n_non_periodic_intervals"] > 0


def test_pipeline_end_to_end_generates_consistent_deliverables(tmp_path) -> None:
    output_dir = tmp_path / "identification_output"
    result = run_identification([RAW_CSV], output_dir)

    for filename in OUTPUT_FILES.values():
        file_path = output_dir / filename
        assert file_path.is_file(), filename
        assert file_path.stat().st_size > 1000, filename

    images = [
        output_dir / OUTPUT_FILES["single_step_plot"],
        output_dir / OUTPUT_FILES["multi_step_plot"],
        output_dir / OUTPUT_FILES["multi_step_error_plot"],
    ]
    for image in images:
        assert image.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"

    model = json.loads((output_dir / OUTPUT_FILES["model"]).read_text(encoding="utf-8"))
    metrics = json.loads(
        (output_dir / OUTPUT_FILES["metrics"]).read_text(encoding="utf-8")
    )
    quality = json.loads(
        (output_dir / OUTPUT_FILES["quality"]).read_text(encoding="utf-8")
    )

    assert result["status"] == MODEL_STATUS
    assert model["status"] == MODEL_STATUS
    assert model["state_order"] == ["theta", "theta_dot", "alpha", "alpha_dot"]
    assert model["sample_period_s"] == 0.005
    assert model["control"]["definition"] == "u[k] = pwm_applied[k] / 100.0"
    assert model["input_alignment"]["independently_verified"] is False
    assert model["input_alignment"]["status"].endswith("not_independently_verified")
    assert model["training"]["rank"] == 6
    assert model["training"]["full_column_rank"] is True
    assert model["training"]["standardization"]["fitted_on"] == (
        "fit split transitions only"
    )
    assert model["training"]["standardization"]["restored_to_physical_units"] is True

    assert np.asarray(model["Ad"]).shape == (4, 4)
    assert np.asarray(model["Bd"]).shape == (4, 1)
    assert np.asarray(model["c"]).shape == (4, 1)
    assert model["eigenvalue_analysis"]["matrix_modified_for_stability"] is False

    assert quality["inputs"]["raw_rows"] == 6123
    assert quality["inputs"]["usable_rows"] == 6123
    assert quality["inputs"]["rejected_rows"] == 0
    rejection_counts = quality["totals"]["rejection_reason_counts"]
    assert sum(rejection_counts.values()) == 0
    assert "safety_stop_triggered" in rejection_counts
    assert "invalid_state_mask" in rejection_counts
    assert "missing_value" in rejection_counts
    assert sum(quality["totals"]["segment_break_counts"].values()) == 0
    assert "timestamp_interval_anomaly" in quality["totals"]["segment_break_counts"]
    assert quality["totals"]["n_segments"] == 1
    assert quality["dataset_splits"]["totals"]["fit"]["n_rows"] == 4286
    assert quality["dataset_splits"]["totals"]["validation"]["n_rows"] == 918
    assert quality["dataset_splits"]["totals"]["test"]["n_rows"] == 919
    assert quality["dataset_splits"]["totals"]["fit"]["n_transitions"] == 4285
    assert quality["dataset_splits"]["totals"]["validation"]["n_transitions"] == 917
    assert quality["dataset_splits"]["totals"]["test"]["n_transitions"] == 918

    for split in SPLIT_NAMES:
        single = metrics["single_step"][split]
        assert set(single["models"]) == {
            "persistence",
            "linear_no_pwm",
            "linear_with_pwm",
        }
        for model_name, model_metrics in single["models"].items():
            assert list(model_metrics) == ["theta", "theta_dot", "alpha", "alpha_dot"]
            for state in model_metrics:
                assert set(model_metrics[state]) == {"rmse", "mae", "r2"}
                assert np.isfinite(model_metrics[state]["rmse"])
                assert np.isfinite(model_metrics[state]["mae"])
                assert model_metrics[state]["rmse"] > 0.0
    assert metrics["single_step"]["fit"]["n_samples"] == 4285
    assert metrics["single_step"]["validation"]["n_samples"] == 917
    assert metrics["single_step"]["test"]["n_samples"] == 918

    assert metrics["multi_step"]["horizons_steps"] == [20, 100, 200]
    assert metrics["multi_step"]["horizons_seconds"] == [0.1, 0.5, 1.0]
    assert metrics["multi_step"]["evaluation"][
        "no_true_state_reinjection_inside_window"
    ] is True
    assert metrics["multi_step"]["evaluation"][
        "not_closed_loop_stability_validation"
    ] is True
    assert metrics["multi_step"]["window_counts"] == {
        "fit": {"n_windows": 4086, "window_steps": 200},
        "validation": {"n_windows": 718, "window_steps": 200},
        "test": {"n_windows": 719, "window_steps": 200},
    }
    for split in SPLIT_NAMES:
        for horizon in ("20", "100", "200"):
            entry = metrics["multi_step"]["by_split"][split]["by_horizon"][horizon]
            assert entry["n_samples"] == metrics["multi_step"]["window_counts"][split][
                "n_windows"
            ]
            assert set(entry["models"]) == {
                "persistence",
                "linear_no_pwm",
                "linear_with_pwm",
            }
            for model_name in entry["models"]:
                assert list(entry["models"][model_name]) == [
                    "theta",
                    "theta_dot",
                    "alpha",
                    "alpha_dot",
                ]

    report = (output_dir / OUTPUT_FILES["report"]).read_text(encoding="utf-8")
    assert "初步候选模型" in report
    assert "尚未通过独立实物实验验证" in report
    assert "不是真实闭环稳定性验证" in report
    assert "不进入强化学习仿真阶段" in report
    assert r"Ad =" in report and r"Bd =" in report and r"c =" in report
    # 报告中的核心数字必须与 metrics.json 一致（防止生成脚本与产物脱节）。
    test_full = metrics["single_step"]["test"]["models"]["linear_with_pwm"]
    for state in ("theta", "theta_dot", "alpha", "alpha_dot"):
        assert f"{test_full[state]['rmse']:.6f}" in report
    assert result["report_path"].endswith("report.md")
