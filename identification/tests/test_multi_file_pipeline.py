"""多文件端到端测试：按文件独立划分、过滤行与动态报告/模型局限。

测试使用同一真实 CSV 的两个文件副本，仅验证多文件处理与报告口径，
不代表两个真正独立的实验重复。
"""

from __future__ import annotations

import csv
import json
from itertools import islice
from pathlib import Path

from identification.constants import SPLIT_NAMES
from identification.pipeline import run_identification

REPO_ROOT = Path(__file__).resolve().parents[2]
RAW_CSV = REPO_ROOT / "data" / "raw" / "PID_balance_01.csv"


def _write_real_subset_with_invalid_rows(
    path: Path,
    *,
    n_rows: int = 1400,
    invalid_indices: tuple[int, ...] = (50, 60),
) -> None:
    """从真实 CSV 取前 n_rows 行，在拟合段制造少量 invalid_mask 行。

    每个文件仍保留足够长的测试连续段（211 行，足以构建 200 步窗口）。
    """

    with RAW_CSV.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        fieldnames = list(reader.fieldnames or [])
        rows = list(islice(reader, n_rows))
    assert len(rows) == n_rows
    for index in invalid_indices:
        rows[index]["valid_mask"] = "7"
        rows[index]["all_state_valid"] = "0"
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def test_two_file_pipeline_with_filtered_rows_has_dynamic_scope_and_report(
    tmp_path,
) -> None:
    path_a = tmp_path / "experiment_a.csv"
    path_b = tmp_path / "experiment_b.csv"
    _write_real_subset_with_invalid_rows(path_a)
    _write_real_subset_with_invalid_rows(path_b)
    output_dir = tmp_path / "output"

    result = run_identification([path_a, path_b], output_dir)

    model = json.loads((output_dir / "model.json").read_text(encoding="utf-8"))
    metrics = json.loads((output_dir / "metrics.json").read_text(encoding="utf-8"))
    quality = json.loads(
        (output_dir / "data_quality.json").read_text(encoding="utf-8")
    )
    report = (output_dir / "report.md").read_text(encoding="utf-8")

    # 两文件各 1400 行，各过滤 2 行 invalid_mask；共 2796 可用行。
    assert result["raw_rows"] == 2800
    assert result["usable_rows"] == 2796
    assert result["rejected_rows"] == 4
    assert quality["inputs"]["n_files"] == 2
    assert quality["inputs"]["raw_rows"] == 2800
    assert quality["inputs"]["usable_rows"] == 2796
    assert quality["inputs"]["rejected_rows"] == 4
    assert quality["totals"]["rejection_reason_counts"]["invalid_state_mask"] == 4
    assert sum(quality["totals"]["rejection_reason_counts"].values()) == 4
    assert quality["totals"]["segment_break_counts"]["filtered_row_gap"] == 4
    assert quality["totals"]["n_segments"] == 6

    # 每个文件内部对 1398 个可用行独立 70/15/15：978 / 209 / 211 行。
    per_file_rows = {"fit": 978, "validation": 209, "test": 211}
    totals = metrics["split_manifest"]["totals"]
    assert len(metrics["split_manifest"]["by_experiment"]) == 2
    for split in SPLIT_NAMES:
        assert totals[split]["n_rows"] == 2 * per_file_rows[split]
    assert totals["fit"]["n_rows"] == 1956
    assert totals["validation"]["n_rows"] == 418
    assert totals["test"]["n_rows"] == 422
    # 转移数：fit 每文件 3 段(49+8+918=975)，val 208，test 210。
    assert totals["fit"]["n_transitions"] == 2 * 975
    assert totals["validation"]["n_transitions"] == 2 * 208
    assert totals["test"]["n_transitions"] == 2 * 210
    # 窗口数：fit 每文件 919 行段产生 719 个；val 9 个；test 11 个。
    assert metrics["multi_step"]["window_counts"] == {
        "fit": {"n_windows": 2 * 719, "window_steps": 200},
        "validation": {"n_windows": 2 * 9, "window_steps": 200},
        "test": {"n_windows": 2 * 11, "window_steps": 200},
    }
    for split in SPLIT_NAMES:
        for experiment_entry in metrics["split_manifest"]["by_experiment"]:
            assert experiment_entry["splits"][split]["n_rows"] == per_file_rows[split]

    # 模型局限/报告必须动态反映 2 个文件、2796 可用帧和实际 PWM 分布。
    limitations = " ".join(model["model_limitations"])
    assert "2 个实验文件" in limitations
    assert "总可用 2796 帧" in limitations
    assert "只有一个 30.61" not in limitations
    assert "140/4286" not in limitations
    fit_abs20 = metrics["input_distribution"]["fit"]["pwm_applied"]["abs_ge_20_count"]
    assert f"|PWM|≥20 的帧为 {fit_abs20}/{1956}" in limitations

    assert "2 个实验文件" in report
    assert "原始 2800 行中过滤后 2796 行、剔除 4 行" in report
    assert "全部通过质量检查" not in report
    assert "只有一个 30.61" not in report
    assert "单一短记录" not in report
    total_abs20 = sum(
        metrics["input_distribution"][split]["pwm_applied"]["abs_ge_20_count"]
        for split in SPLIT_NAMES
    )
    assert f"当前全数据 |PWM|≥20 的帧为 {total_abs20}/{2796}" in report
    assert "同一段 30 s" not in report
