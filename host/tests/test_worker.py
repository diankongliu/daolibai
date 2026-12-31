"""Qt 后台线程测试：用假串口验证只读接收线程、打开失败与记录线程错误路径。

不访问真实串口（本环境无硬件）；验证串口模式的读取/停止/清理代码路径与“无写操作”。
"""

from __future__ import annotations

import queue
import time
from pathlib import Path

import pytest
import serial
from PySide6.QtCore import QCoreApplication

from telemetry_host.protocol import FrameParser, TelemetryFrame
from telemetry_host.recorder import RecordingSession
from telemetry_host.simulator import Simulator
from telemetry_host.store import FrameStore
from telemetry_host import worker as worker_module
from telemetry_host.worker import AcquisitionThread, CsvRecordingWorker, CsvExportWorker


@pytest.fixture(scope="module")
def qt_app():
    app = QCoreApplication.instance()
    if app is None:
        app = QCoreApplication([])
    yield app


def pump_until(app: QCoreApplication, predicate, timeout: float = 4.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        app.processEvents()
        if predicate():
            return
        time.sleep(0.003)
    raise AssertionError("timeout")


class FakeSerial:
    fail_open = False
    instances: list["FakeSerial"] = []

    def __init__(self) -> None:
        self.port = None
        self.baudrate = None
        self.bytesize = None
        self.parity = None
        self.stopbits = None
        self.timeout = None
        self.write_timeout = None
        self.xonxoff = None
        self.rtscts = None
        self.dsrdtr = None
        self._queue: queue.Queue[bytes] = queue.Queue()
        self.opened = False
        self.closed = False
        self.write_calls = 0
        FakeSerial.instances.append(self)

    def open(self) -> None:
        if FakeSerial.fail_open:
            raise serial.SerialException("access denied")
        self.opened = True

    def close(self) -> None:
        self.closed = True

    @property
    def in_waiting(self) -> int:
        return self._queue.qsize()

    def read(self, size: int = 1) -> bytes:
        try:
            return self._queue.get(timeout=0.02)
        except queue.Empty:
            return b""

    def write(self, data: bytes) -> int:  # 若被调用，测试应失败
        self.write_calls += 1
        raise AssertionError("host must never write to the serial port")


def make_wire_frames(count: int) -> tuple[bytes, list[TelemetryFrame]]:
    sim = Simulator()
    parser = FrameParser()
    wires = []
    frames = []
    for _ in range(count):
        wire = sim.next_wire()
        wires.append(wire)
        frames.extend(parser.feed(wire))
    return b"".join(wires), frames


def test_serial_mode_reads_parses_and_stops_without_writing(qt_app, monkeypatch) -> None:
    FakeSerial.fail_open = False
    FakeSerial.instances.clear()
    monkeypatch.setattr(worker_module.serial, "Serial", FakeSerial)
    data, expected = make_wire_frames(25)

    store = FrameStore()
    acq = AcquisitionThread(mode="serial", port="COM_TEST", store=store)
    opened: list[str] = []
    failed: list[str] = []
    acq.opened.connect(opened.append)
    acq.failed.connect(failed.append)
    acq.start()
    pump_until(qt_app, lambda: len(opened) == 1)

    fake = FakeSerial.instances[-1]
    assert fake.opened is True and fake.port == "COM_TEST" and fake.baudrate == 230400
    assert fake.bytesize == serial.EIGHTBITS and fake.parity == serial.PARITY_NONE
    assert fake.stopbits == serial.STOPBITS_ONE
    assert fake.timeout == 0.02
    assert "COM_TEST" in opened[0] and "230400" in opened[0]

    # 按分片喂入（模拟串口一次读到多个帧/拆帧）。
    fake._queue.put(data[:100])
    fake._queue.put(data[100:])
    pump_until(qt_app, lambda: store.get_parser_stats().frames_ok == 25)
    pump_until(qt_app, lambda: len(store.session_frames()) == 25)
    store_frames = store.session_frames()
    assert [f.seq for f in store_frames] == [f.seq for f in expected]
    assert all(f.raw == e.raw for f, e in zip(store_frames, expected))
    stats = store.get_parser_stats()
    assert stats.frames_ok == 25 and stats.error_frames == 0 and stats.lost_frames == 0
    assert [f.host_mono_ms for f in store_frames] == sorted(f.host_mono_ms for f in store_frames)
    assert all(f.host_time_iso for f in store_frames)
    assert acq.isRunning()

    acq.request_stop()
    assert acq.wait(3000)
    qt_app.processEvents()
    assert fake.closed is True
    assert fake.write_calls == 0
    assert failed == []
    acq.deleteLater()


def test_serial_open_failure_emits_error_without_crashing(qt_app, monkeypatch) -> None:
    FakeSerial.fail_open = True
    FakeSerial.instances.clear()
    monkeypatch.setattr(worker_module.serial, "Serial", FakeSerial)
    store = FrameStore()
    acq = AcquisitionThread(mode="serial", port="COM_MISSING", store=store)
    opened: list[str] = []
    failed: list[str] = []
    acq.opened.connect(opened.append)
    acq.failed.connect(failed.append)
    acq.start()
    pump_until(qt_app, lambda: len(failed) == 1)
    assert acq.wait(3000)
    qt_app.processEvents()
    assert "access denied" in failed[0]
    assert opened == []
    assert store.get_parser_stats().frames_ok == 0
    assert store.session_frames() == []
    assert FakeSerial.instances[-1].write_calls == 0
    acq.deleteLater()


def test_serial_error_and_noise_statistics_update_without_good_frame(qt_app, monkeypatch) -> None:
    """只有 CRC 坏帧/纯噪声时，store 的解析统计也必须及时刷新（不依赖下一个好帧）。"""

    FakeSerial.fail_open = False
    FakeSerial.instances.clear()
    monkeypatch.setattr(worker_module.serial, "Serial", FakeSerial)
    good = make_wire_frames(1)[0]
    bad = bytearray(good)
    bad[18] ^= 0x01
    store = FrameStore()
    acq = AcquisitionThread(mode="serial", port="COM_TEST", store=store)
    opened: list[str] = []
    failed: list[str] = []
    acq.opened.connect(opened.append)
    acq.failed.connect(failed.append)
    acq.start()
    pump_until(qt_app, lambda: len(opened) == 1)
    fake = FakeSerial.instances[-1]

    fake._queue.put(bytes(bad))
    pump_until(
        qt_app,
        lambda: store.get_parser_stats().crc_errors == 1
        and store.get_parser_stats().bytes_received == 42,
    )
    stats = store.get_parser_stats()
    assert stats.frames_ok == 0
    assert stats.error_frames == 1
    assert store.session_frames() == []

    fake._queue.put(b"\x00\x01\x02\x03")
    pump_until(
        qt_app,
        lambda: store.get_parser_stats().bytes_received == 46
        and store.get_parser_stats().bytes_discarded >= 4,
    )
    stats = store.get_parser_stats()
    assert stats.frames_ok == 0 and stats.crc_errors == 1
    assert stats.bytes_received == 46
    assert stats.bytes_discarded >= 4
    assert stats.error_frames == 1
    assert fake.write_calls == 0

    acq.request_stop()
    assert acq.wait(3000)
    qt_app.processEvents()
    assert failed == []
    acq.deleteLater()


def test_recording_worker_drains_queue_and_writes_csv(qt_app, tmp_path: Path) -> None:
    path = tmp_path / "worker_record.csv"
    session = RecordingSession(path, max_queue_frames=1000)
    frames = [f for f in make_wire_frames(50)[1]]
    worker = CsvRecordingWorker(session)
    completed: list[object] = []
    worker.completed.connect(completed.append)
    worker.start()
    for frame in frames:
        assert session.enqueue(frame) is True
    pump_until(qt_app, lambda: session.snapshot()["rows_written"] == len(frames))
    session.request_stop()
    pump_until(qt_app, lambda: session.done.is_set())
    assert worker.wait(3000)
    qt_app.processEvents()
    assert session.done.is_set()
    assert session.snapshot()["error"] is None
    snap = session.snapshot()
    assert snap["rows_written"] == len(frames)
    assert snap["frames_enqueued"] == len(frames) and snap["frames_dropped"] == 0
    assert len(completed) == 1
    # 文件头 + 30 行数据
    lines = path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 1 + len(frames)
    assert lines[0].split(",")[0] == "frame_seq"
    worker.deleteLater()


def test_recording_worker_reports_open_error_and_marks_done(qt_app, tmp_path: Path) -> None:
    target = tmp_path / "a_directory"
    target.mkdir()
    session = RecordingSession(target)
    frames = make_wire_frames(3)[1]
    worker = CsvRecordingWorker(session)
    completed: list[object] = []
    worker.completed.connect(completed.append)
    worker.start()
    for frame in frames:
        session.enqueue(frame)
    pump_until(qt_app, lambda: session.done.is_set())
    assert worker.wait(3000)
    qt_app.processEvents()
    snap = session.snapshot()
    assert snap["error"] is not None
    assert "Error" in str(snap["error"])
    assert snap["rows_written"] == 0
    assert len(completed) == 1
    worker.deleteLater()


def test_export_worker_writes_snapshot_async(qt_app, tmp_path: Path) -> None:
    frames = make_wire_frames(12)[1]
    path = tmp_path / "export_worker.csv"
    worker = CsvExportWorker(path, frames)
    results: list[tuple] = []
    worker.completed.connect(lambda *args: results.append(args))
    worker.start()
    pump_until(qt_app, lambda: len(results) == 1)
    assert worker.wait(3000)
    qt_app.processEvents()
    ok, out_path, rows, error = results[0]
    assert ok is True and Path(out_path) == path and rows == 12 and error == ""
    assert len(path.read_text(encoding="utf-8").splitlines()) == 13
    worker.deleteLater()
