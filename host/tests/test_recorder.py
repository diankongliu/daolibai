"""CSV 列/无效数据标记/流式写入/导出/记录会话队列测试。"""

from __future__ import annotations

import csv
from pathlib import Path
import struct

import pytest

from telemetry_host.protocol import (
    PID_ADC_SAMPLE_VALID,
    PID_ANGLE_LOOP_UPDATED,
    PID_RUNNING,
    PID_SAFETY_STOP_TRIGGERED,
    STATUS_ALPHA_BLIND_LATCHED,
    STATUS_ADC_SAMPLE_INVALID,
    STATUS_THETA_SPIKE,
    VALID_ALPHA_DOT,
    VALID_ALL,
    VALID_THETA,
    FrameParser,
    TelemetryFrame,
)
from telemetry_host.recorder import (
    CSV_COLUMNS,
    CsvStreamWriter,
    RecordingSession,
    export_frames_csv,
    frame_to_csv_row,
)
from telemetry_host.simulator import FAULT_ALPHA_END, FAULT_ALPHA_START, Simulator


REQUIRED_COLUMNS = [
    "frame_seq",
    "stm32_timestamp_ms",
    "theta_rad",
    "theta_dot_rad_s",
    "alpha_rad",
    "alpha_dot_rad_s",
    "pwm_applied",
    "adc_raw",
    "encoder_total",
    "pid_state",
    "pid_running",
    "angle_loop_updated",
    "position_loop_updated",
    "adc_sample_valid",
    "safety_stop_triggered",
    "valid_mask",
    "theta_valid",
    "theta_dot_valid",
    "alpha_valid",
    "alpha_dot_valid",
    "all_state_valid",
    "status",
    "status_flags",
    "reserved",
    "seq_lost_before",
    "source_restart",
    "host_time_iso",
    "host_monotonic_ms",
]


def make_frame(**overrides) -> TelemetryFrame:
    values = dict(
        seq=7,
        timestamp_ms=35,
        theta=0.12345679104328156,
        theta_dot=-0.5,
        alpha=0.03125,
        alpha_dot=-0.25,
        pwm_applied=-65,
        adc_raw=2032,
        encoder_total=102,
        pid_state=PID_RUNNING | PID_ANGLE_LOOP_UPDATED | PID_ADC_SAMPLE_VALID,
        valid_mask=VALID_ALL,
        status=0,
        reserved=0,
        host_time_iso="2026-12-31T08:00:00.123-08:00",
        host_mono_ms=1005.5,
        lost_before=0,
        restart=False,
    )
    values.update(overrides)
    return TelemetryFrame(**values)


def row_dict(frame: TelemetryFrame) -> dict[str, str]:
    return dict(zip(CSV_COLUMNS, frame_to_csv_row(frame)))


def test_csv_columns_cover_all_protocol_fields_and_required_order() -> None:
    assert len(CSV_COLUMNS) == len(set(CSV_COLUMNS)) == 28
    for index, column in enumerate(REQUIRED_COLUMNS):
        assert CSV_COLUMNS[index] == column
    assert "reserved" in CSV_COLUMNS
    for column in (
        "frame_seq",
        "stm32_timestamp_ms",
        "pwm_applied",
        "adc_raw",
        "encoder_total",
        "pid_state",
        "valid_mask",
        "status",
        "reserved",
    ):
        assert column in CSV_COLUMNS


def test_valid_frame_row_values_and_float_precision() -> None:
    frame = make_frame()
    row = row_dict(frame)
    assert row["frame_seq"] == "7"
    assert row["stm32_timestamp_ms"] == "35"
    assert row["pwm_applied"] == "-65"
    assert row["adc_raw"] == "2032"
    assert row["encoder_total"] == "102"
    assert row["pid_state"] == "11"
    assert row["pid_running"] == "1"
    assert row["angle_loop_updated"] == "1"
    assert row["position_loop_updated"] == "0"
    assert row["adc_sample_valid"] == "1"
    assert row["safety_stop_triggered"] == "0"
    assert row["valid_mask"] == "15"
    assert row["theta_valid"] == row["theta_dot_valid"] == "1"
    assert row["alpha_valid"] == row["alpha_dot_valid"] == "1"
    assert row["all_state_valid"] == "1"
    assert row["status"] == "0"
    assert row["status_flags"] == ""
    assert row["reserved"] == "0"
    assert row["seq_lost_before"] == "0"
    assert row["source_restart"] == "0"
    assert row["host_time_iso"] == "2026-12-31T08:00:00.123-08:00"
    assert row["host_monotonic_ms"] == "1005.500"
    assert row["theta_rad"] != "nan"
    # 9 位有效数字应能从十进制无损还原 float32。
    parsed = float(row["theta_rad"])
    expected = struct.unpack("<f", struct.pack("<f", frame.theta))[0]
    assert struct.unpack("<f", struct.pack("<f", parsed))[0] == expected
    assert float(row["theta_dot_rad_s"]) == -0.5
    assert float(row["alpha_rad"]) == 0.03125
    assert float(row["alpha_dot_rad_s"]) == -0.25


def test_invalid_data_is_explicit_nan_and_flags_preserved() -> None:
    # 全部物理量无效、ADC 本拍无效、PWM 安全停机 0；字段里故意放非零“陈旧”数值，
    # 验证不会把它们当作有效数据写出。
    pid = PID_SAFETY_STOP_TRIGGERED  # 运行位/角度更新位/ADC 有效位均为 0
    frame = make_frame(
        theta=9.99,
        theta_dot=-8.88,
        alpha=7.77,
        alpha_dot=-6.66,
        pwm_applied=0,
        adc_raw=2032,
        encoder_total=-321,
        pid_state=pid,
        valid_mask=0,
        status=STATUS_ADC_SAMPLE_INVALID | STATUS_ALPHA_BLIND_LATCHED | STATUS_THETA_SPIKE,
        host_time_iso="",
    )
    row = row_dict(frame)
    for column in ("theta_rad", "theta_dot_rad_s", "alpha_rad", "alpha_dot_rad_s", "adc_raw"):
        assert row[column] == "nan"
    assert row["pwm_applied"] == "0"
    assert row["encoder_total"] == "-321"
    assert row["pid_state"] == str(pid)
    assert row["pid_running"] == "0"
    assert row["angle_loop_updated"] == "0"
    assert row["position_loop_updated"] == "0"
    assert row["adc_sample_valid"] == "0"
    assert row["safety_stop_triggered"] == "1"
    assert row["valid_mask"] == "0"
    assert row["theta_valid"] == row["theta_dot_valid"] == "0"
    assert row["alpha_valid"] == row["alpha_dot_valid"] == "0"
    assert row["all_state_valid"] == "0"
    assert row["status"] == str(STATUS_ADC_SAMPLE_INVALID | STATUS_ALPHA_BLIND_LATCHED | STATUS_THETA_SPIKE)
    assert row["status_flags"] == "ALPHA_BLIND_LATCHED|THETA_SPIKE|ADC_SAMPLE_INVALID"
    assert row["host_time_iso"] == ""


def test_partial_validity_marks_each_channel_independently() -> None:
    frame = make_frame(
        theta=0.5,
        theta_dot=0.6,
        alpha=0.7,
        alpha_dot=0.8,
        pid_state=PID_RUNNING | PID_ADC_SAMPLE_VALID,
        valid_mask=VALID_THETA | VALID_ALPHA_DOT,  # 仅 theta 和 alpha_dot 有效
    )
    row = row_dict(frame)
    assert row["theta_rad"] != "nan" and float(row["theta_rad"]) == 0.5
    assert row["theta_dot_rad_s"] == "nan"
    assert row["alpha_rad"] == "nan"
    assert row["alpha_dot_rad_s"] != "nan" and float(row["alpha_dot_rad_s"]) == 0.8
    assert row["adc_raw"] == "2032"
    assert row["theta_valid"] == "1" and row["theta_dot_valid"] == "0"
    assert row["alpha_valid"] == "0" and row["alpha_dot_valid"] == "1"
    assert row["all_state_valid"] == "0"

    # 即使 valid_mask 全 1，ADC 本拍无效时 adc_raw 仍写 nan。
    frame2 = make_frame(valid_mask=VALID_ALL, pid_state=PID_RUNNING | PID_ANGLE_LOOP_UPDATED)
    row2 = row_dict(frame2)
    assert row2["adc_raw"] == "nan"
    assert row2["theta_rad"] != "nan"
    assert row2["adc_sample_valid"] == "0"


def test_status_flags_and_restart_gap_metadata() -> None:
    frame = make_frame(
        status=STATUS_ADC_SAMPLE_INVALID,
        lost_before=12,
        restart=True,
        host_time_iso="2026-12-31T08:00:01.000+08:00",
        host_mono_ms=2000.0,
    )
    row = row_dict(frame)
    assert row["status"] == "8"
    assert row["status_flags"] == "ADC_SAMPLE_INVALID"
    assert row["seq_lost_before"] == "12"
    assert row["source_restart"] == "1"
    assert row["host_monotonic_ms"] == "2000.000"
    row0 = row_dict(make_frame(status=0, restart=False))
    assert row0["status_flags"] == "" and row0["source_restart"] == "0"


def read_csv(path: Path) -> tuple[list[str], list[list[str]]]:
    raw = path.read_bytes()
    assert not raw.startswith(b"\xef\xbb\xbf")  # UTF-8 无 BOM
    assert raw.endswith(b"\r\n")
    with open(path, "r", encoding="utf-8", newline="") as handle:
        rows = list(csv.reader(handle))
    return rows[0], rows[1:]


def test_stream_writer_and_export_roundtrip(tmp_path: Path) -> None:
    path = tmp_path / "nested" / "record.csv"
    frames = [make_frame(seq=n, timestamp_ms=5 * n, lost_before=(n == 3)) for n in (1, 2, 3, 4)]
    assert not path.exists()
    with CsvStreamWriter(path) as writer:
        for frame in frames:
            writer.write(frame)
        writer.flush()
        assert writer.rows_written == 4
    header, rows = read_csv(path)
    assert header == list(CSV_COLUMNS)
    assert len(rows) == 4
    assert all(len(row) == len(CSV_COLUMNS) for row in rows)
    assert [row[0] for row in rows] == ["1", "2", "3", "4"]
    assert [row[24] for row in rows] == ["0", "0", "1", "0"]  # seq_lost_before 列

    export_path = tmp_path / "export.csv"
    rows_written = export_frames_csv(export_path, frames)
    assert rows_written == 4
    header2, rows2 = read_csv(export_path)
    assert header2 == list(CSV_COLUMNS)
    assert rows2 == rows
    assert export_frames_csv(tmp_path / "empty.csv", []) == 0
    h, r = read_csv(tmp_path / "empty.csv")
    assert h == list(CSV_COLUMNS) and r == []


def test_stream_writer_rejects_write_after_close(tmp_path: Path) -> None:
    path = tmp_path / "closed.csv"
    writer = CsvStreamWriter(path)
    writer.write(make_frame())
    writer.close()
    writer.close()  # 幂等
    with pytest.raises(ValueError, match="closed"):
        writer.write(make_frame())


def test_export_error_when_target_is_directory(tmp_path: Path) -> None:
    directory = tmp_path / "is_a_directory"
    directory.mkdir()
    with pytest.raises(OSError):
        export_frames_csv(directory, [make_frame()])
    with pytest.raises(OSError):
        CsvStreamWriter(directory)


def test_recording_session_bounded_queue_and_stats(tmp_path: Path) -> None:
    session = RecordingSession(tmp_path / "session.csv", max_queue_frames=2)
    frame = make_frame()
    assert session.enqueue(frame) is True
    assert session.enqueue(frame) is True
    assert session.enqueue(frame) is False
    snap = session.snapshot()
    assert snap["frames_enqueued"] == 2
    assert snap["frames_dropped"] == 1
    assert snap["queue_size"] == 2
    assert snap["done"] is False and snap["error"] is None
    assert session.queue.qsize() == 2
    session.request_stop()
    assert session.stop_event.is_set()
    session.set_rows_written(2)
    session.set_error("disk full")
    session.done.set()
    snap2 = session.snapshot()
    assert snap2["rows_written"] == 2
    assert snap2["error"] == "disk full"
    assert snap2["done"] is True


def test_fault_stream_csv_marks_blind_alpha_nan_with_flags(tmp_path: Path) -> None:
    """端到端：模拟器故障流 → 编码 → 解析 → CSV；盲区窗口 alpha 必须为 nan。"""

    sim = Simulator(inject_faults=True)
    parser = FrameParser()
    frames = []
    for _ in range(FAULT_ALPHA_END + 1):
        wire = sim.next_wire()
        frames.extend(parser.feed(wire, host_mono_ms=float(sim.frame_no * 5), host_time_iso="t"))

    invalid = [f for f in frames if FAULT_ALPHA_START <= f.seq <= FAULT_ALPHA_END and f.alpha_valid is False]
    assert invalid, "故障注入应产生 alpha 无效帧"
    by_seq = {f.seq: f for f in frames}
    assert invalid[0].seq == FAULT_ALPHA_START
    row = row_dict(by_seq[FAULT_ALPHA_START])
    assert row["alpha_rad"] == "nan"
    assert row["alpha_dot_rad_s"] == "nan"
    assert row["theta_rad"] != "nan"
    assert row["alpha_valid"] == "0" and row["all_state_valid"] == "0"
    assert "ALPHA_BLIND_LATCHED" in row["status_flags"]
    assert row["status"] != "0"
    assert row["adc_raw"] != "nan"  # ADC 本拍仍有效；只是 State 将摆杆判为盲区锁存
    # 无效窗口后恢复有效。
    assert row_dict(by_seq[FAULT_ALPHA_END + 1])["alpha_rad"] != "nan"
    # 全量 CSV 写入行数等于解析帧数。
    path = tmp_path / "fault_stream_test.csv"
    assert export_frames_csv(path, frames) == len(frames) == parser.stats.frames_ok
    header, rows = read_csv(path)
    assert header == list(CSV_COLUMNS) and len(rows) == len(frames)
    for row in rows:
        assert len(row) == len(CSV_COLUMNS)
    path.unlink(missing_ok=True)
