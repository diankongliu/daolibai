#!/usr/bin/env python3
"""离屏 UI 冒烟测试：模拟源 → 真实字节流 → 解析 → 界面/记录/导出。

运行（仓库根目录）：
    .venv\\Scripts\\python host/tests/ui_smoke.py

不连接真实串口；使用 QT_QPA_PLATFORM=offscreen，Windows 下自动设置系统字体目录。
生成：
    build/host_artifacts/ui_sim_normal.png
    build/host_artifacts/ui_sim_faults.png
    build/host_artifacts/ui_recording.csv
    build/host_artifacts/ui_export_faults.csv
断言失败时退出码非 0；不依赖 pytest（也可在 pytest 中单独运行）。
"""

from __future__ import annotations

import csv
import os
from pathlib import Path
import sys
import time

_HOST_DIR = Path(__file__).resolve().parents[1]
_REPO_ROOT = _HOST_DIR.parent
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if os.name == "nt" and Path("C:/Windows/Fonts").is_dir():
    os.environ.setdefault("QT_QPA_FONTDIR", "C:/Windows/Fonts")
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except (AttributeError, OSError):
    pass

from PySide6.QtWidgets import QApplication  # noqa: E402

from telemetry_host.protocol import (  # noqa: E402
    PID_ADC_SAMPLE_VALID,
    PID_RUNNING,
    VALID_ALL,
    TelemetryFrame,
)
from telemetry_host.recorder import CSV_COLUMNS  # noqa: E402
from telemetry_host.theme import APP_STYLE  # noqa: E402
from telemetry_host.ui import MainWindow  # noqa: E402

ARTIFACTS = _REPO_ROOT / "build" / "host_artifacts"


def pump(app: QApplication, seconds: float) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        app.processEvents()
        time.sleep(0.004)


def wait_until(app: QApplication, predicate, timeout: float, what: str) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        app.processEvents()
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError(f"timeout waiting for {what}")


def read_csv(path: Path) -> tuple[list[str], list[list[str]]]:
    assert path.is_file(), f"CSV 不存在: {path}"
    with open(path, "r", encoding="utf-8", newline="") as handle:
        rows = list(csv.reader(handle))
    assert rows, f"CSV 为空: {path}"
    return rows[0], rows[1:]


def main() -> int:
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    for stale in (
        "ui_recording.csv",
        "ui_export_faults.csv",
        "ui_sim_normal.png",
        "ui_sim_faults.png",
    ):
        (ARTIFACTS / stale).unlink(missing_ok=True)

    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setStyleSheet(APP_STYLE)

    window = MainWindow()
    window.show()
    app.processEvents()
    print("[1] window created:", window.windowTitle())
    assert window._ui_timer.interval() == 33
    assert len(window._plots) == 4 and window._pwm_plot is not None

    # ------------------------------------------------------------------
    # [2] 正常模拟源：连接、数据/波形/状态/频率
    # ------------------------------------------------------------------
    assert window.connect_source("sim", inject_faults=False) is True
    assert window._connecting is True
    wait_until(
        app,
        lambda: window.is_connected and window.latest_frame is not None,
        4.0,
        "simulation connect + first UI frame",
    )
    assert window._acq is not None and window._acq.isRunning()
    wait_until(app, lambda: window.parser_stats.frames_ok >= 260, 4.0, "normal frames")
    wait_until(
        app,
        lambda: window.latest_frame is not None and window.latest_frame.seq >= 220,
        4.0,
        "UI latest frame",
    )
    pump(app, 1.4)  # 让接收频率窗口跨过约 2 秒

    stats = window.parser_stats
    assert stats.frames_ok >= 400
    assert stats.crc_errors == 0 and stats.format_errors == 0
    assert stats.lost_frames == 0 and stats.restarts == 0
    assert stats.bytes_discarded == 0
    rate_text = window._stat_labels["rate_hz"].text()
    rate_value = float(rate_text.split()[0])
    assert rate_value == 0.0 or 180.0 <= rate_value <= 220.0, rate_text
    assert window._stat_labels["frames_ok"].text() != "0"
    assert window._stat_labels["crc_errors"].text() == "0"
    assert window._stat_labels["lost_frames"].text() == "0"

    latest = window.latest_frame
    assert latest is not None and latest.all_state_valid and latest.pid_running
    for key, widgets in window._channel_widgets.items():
        assert widgets["badge"].text() == "有效", (key, widgets["badge"].text())
        assert widgets["value"].text() not in ("—", "无效"), (key, widgets["value"].text())
    assert "PID 运行中" in window._pill_labels["pid_running"].text()
    assert "有效" in window._pill_labels["all_valid"].text()
    assert window.flags_label.text() == "无异常 / 无锁存"
    assert window._pill_labels["angle_loop"].text() == "角度环 本拍更新"
    assert len(window._x) >= 100
    assert len(window._pwm_series) == len(window._x)
    # 五条曲线都确实有数据（PyQtGraph getData 返回 (x, y)）。
    for key in ("theta", "theta_dot", "alpha", "alpha_dot"):
        x_data, y_data = window._curves[key].getData()
        assert x_data is not None and len(x_data) >= 100 and y_data is not None
    x_data, y_data = window._pwm_curve.getData()
    assert x_data is not None and len(x_data) >= 100 and y_data is not None
    assert "已连接" in window.conn_label.text()
    assert window.start_record_btn.isEnabled() and not window.stop_record_btn.isEnabled()
    assert window.export_btn.isEnabled()

    shot_normal = ARTIFACTS / "ui_sim_normal.png"
    assert window.grab().save(str(shot_normal)), "无法保存正常界面截图"
    assert shot_normal.stat().st_size > 20_000
    print(f"[2] normal simulation ok: frames={stats.frames_ok}, rate={rate_text}, screenshot={shot_normal}")

    # ------------------------------------------------------------------
    # [3] 流式记录（独立线程）→ 停止 → 校验 CSV
    # ------------------------------------------------------------------
    recording_path = ARTIFACTS / "ui_recording.csv"
    assert window.start_recording(recording_path) is True
    assert window.is_recording is True
    assert window._record_worker is not None and window._record_worker.isRunning()
    assert not window.start_record_btn.isEnabled() and window.stop_record_btn.isEnabled()
    recording_session = window._recording_session
    assert recording_session is not None
    wait_until(
        app,
        lambda: recording_session.snapshot()["rows_written"] >= 80,
        4.0,
        "CSV rows written",
    )
    pump(app, 0.25)
    assert "正在记录" in window.record_status_label.text()
    assert window._stat_labels["rec_dropped"].text() == "0"
    window.stop_recording()
    wait_until(app, lambda: not window.is_recording, 5.0, "recording stop")
    assert window._recording_session is None
    assert window._record_worker is None
    assert not window.is_recording
    assert window.start_record_btn.isEnabled() and not window.stop_record_btn.isEnabled()
    summary = window._last_record_summary
    assert summary is not None and summary["error"] is None
    rows_written = int(summary["rows_written"])
    assert rows_written >= 80, rows_written
    assert int(summary["frames_dropped"]) == 0
    header, rows = read_csv(recording_path)
    assert header == list(CSV_COLUMNS)
    assert len(rows) == rows_written
    assert all(len(row) == len(CSV_COLUMNS) for row in rows)
    seqs = [int(row[0]) for row in rows]
    assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))
    assert all(row[22] == "" for row in rows)          # status_flags 无异常
    assert all(row[20] == "1" for row in rows)         # all_state_valid
    assert all(row[2] != "nan" and row[7] != "nan" for row in rows)
    assert "记录已停止" in window.record_status_label.text()
    print(f"[3] recording ok: rows={rows_written}, file={recording_path}")

    # ------------------------------------------------------------------
    # [4] 断开：保留会话、可导出；再连故障模拟源
    # ------------------------------------------------------------------
    window.disconnect_source()
    wait_until(app, lambda: not window.is_connected and window._acq is None, 5.0, "disconnect")
    assert window.conn_label.text() == "未连接"
    assert window.connect_btn.isEnabled() and not window.disconnect_btn.isEnabled()
    assert not window.start_record_btn.isEnabled()
    assert window.export_btn.isEnabled()
    # 会话包含连接以来的全部帧；记录只覆盖“开始记录→停止记录”区间，前者应不少于记录行数。
    assert len(window.store.session_frames()) >= rows_written

    window.fault_check.setChecked(True)
    assert window.connect_source("sim", inject_faults=True) is True
    wait_until(app, lambda: window.is_connected, 4.0, "fault sim connect")
    wait_until(
        app,
        lambda: window.latest_frame is not None
        and not window.latest_frame.alpha_valid
        and window.parser_stats.crc_errors > 0
        and window.parser_stats.format_errors > 0
        and window.parser_stats.lost_frames > 0,
        5.0,
        "alpha-invalid fault frame + error statistics in UI",
    )
    frame = window.latest_frame
    assert frame is not None and not frame.alpha_valid and frame.theta_valid
    assert window._channel_widgets["alpha"]["value"].text() == "无效"
    assert window._channel_widgets["alpha"]["badge"].text() == "无效"
    assert window._channel_widgets["theta"]["badge"].text() == "有效"
    assert "摆杆盲区锁存" in window.flags_label.text()
    assert "不完整" in window._pill_labels["all_valid"].text()
    # PID 正在运行而 State 不完整：必须显式红色告警，避免误以为状态正常。
    assert window._pill_labels["pid_running"].text() == "PID 运行中 · 状态不完整"
    assert window._pill_labels["pid_running"].property("pill") == "bad"
    assert window.pid_warning_label.isVisible()
    assert "警告：PID 运行中但 State 数据不完整" in window.pid_warning_label.text()
    assert window._stat_labels["crc_errors"].text() != "0"
    assert window._stat_labels["format_errors"].text() != "0"
    assert window._stat_labels["lost_frames"].text() != "0"
    assert window._stat_labels["seq_gaps"].text() != "0"
    assert "已连接" in window.conn_label.text() and "故障注入" in window.conn_label.text()
    shot_faults = ARTIFACTS / "ui_sim_faults.png"
    assert window.grab().save(str(shot_faults)), "无法保存故障界面截图"
    assert shot_faults.stat().st_size > 20_000
    print(
        "[4] fault simulation ok: "
        f"crc={window.parser_stats.crc_errors}, format={window.parser_stats.format_errors}, "
        f"lost={window.parser_stats.lost_frames}, seq={frame.seq}, screenshot={shot_faults}"
    )

    # ------------------------------------------------------------------
    # [5] 断开后导出当前（故障）会话 CSV，校验无效数据标记
    # ------------------------------------------------------------------
    window.disconnect_source()
    wait_until(app, lambda: not window.is_connected and window._acq is None, 5.0, "fault disconnect")
    session_frames = window.store.session_frames()
    assert len(session_frames) >= 150
    export_path = ARTIFACTS / "ui_export_faults.csv"
    assert window.export_btn.isEnabled()
    assert window.export_session(export_path) is True
    wait_until(
        app,
        lambda: window._export_worker is None and export_path.is_file(),
        6.0,
        "export finished",
    )
    assert window._last_export_summary is not None and "上次导出" in window._last_export_summary
    header, rows = read_csv(export_path)
    assert header == list(CSV_COLUMNS)
    assert len(rows) == len(session_frames) >= 150
    alpha_invalid_rows = [row for row in rows if row[18] == "0"]  # alpha_valid 列
    assert alpha_invalid_rows, "故障导出应包含 alpha 无效行"
    for row in alpha_invalid_rows:
        assert row[4] == "nan" and row[5] == "nan"
        assert "ALPHA_BLIND_LATCHED" in row[22]
        assert row[7] != "nan"  # ADC 本拍仍有效
    assert any(row[22] for row in rows if row[18] == "0")
    assert window.export_btn.isEnabled()
    print(f"[5] post-disconnect export ok: rows={len(rows)}, invalid_alpha_rows={len(alpha_invalid_rows)}")

    # 导出不会清空当前会话；仍可再次导出。
    assert window.export_btn.isEnabled()
    assert window._last_export_summary and str(export_path) in window._last_export_summary

    # ------------------------------------------------------------------
    # [6] Y 轴自动量程回归：连续角 theta=6.67rad、alpha=-1.0rad 必须可见，
    #     不能被初始 ±0.3 / ±0.12 量程裁掉（真实板转动横杆时会出现）。
    # ------------------------------------------------------------------
    window._reset_session_ui()
    synthetic = TelemetryFrame(
        seq=1,
        timestamp_ms=5,
        theta=6.6682,
        theta_dot=0.25,
        alpha=-1.0,
        alpha_dot=0.4,
        pwm_applied=20,
        adc_raw=1305,
        encoder_total=433,
        pid_state=PID_RUNNING | PID_ADC_SAMPLE_VALID,
        valid_mask=VALID_ALL,
        status=0,
        host_mono_ms=1000.0,
        host_time_iso="2026-12-31T09:00:00.000-08:00",
    )
    window._reset_accumulator(synthetic)
    window._update_plots()
    window._update_monitor_ui()
    app.processEvents()
    theta_range = window._plots["theta"].getViewBox().viewRange()[1]
    alpha_range = window._plots["alpha"].getViewBox().viewRange()[1]
    assert theta_range[0] <= 6.6682 <= theta_range[1], theta_range
    assert alpha_range[0] <= -1.0 <= alpha_range[1], alpha_range
    assert window._pill_labels["pid_running"].text() == "PID 运行中"
    assert not window.pid_warning_label.isVisible()
    print(f"[6] auto Y-range ok: theta={theta_range}, alpha={alpha_range}")

    window.close()
    app.processEvents()
    pump(app, 0.15)
    print("[7] window closed cleanly")
    print(f"UI SMOKE PASS: normal frames, recording {rows_written} rows, fault stats, export {len(rows)} rows")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
