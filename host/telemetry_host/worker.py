"""Qt 后台线程：串口/模拟接收、CSV 流式记录、会话导出。

线程职责分离：
- AcquisitionThread：打开串口（只读）或驱动 200Hz 模拟源，喂入 FrameParser，
  把解析帧写入 FrameStore 与当前 RecordingSession 的有界队列；**不触碰 UI**。
- CsvRecordingWorker：独立线程消费记录队列、写 CSV、定期 flush。
- CsvExportWorker：独立线程把会话快照导出为 CSV，避免 UI 卡顿。
- UI 主线程：QTimer 约 30Hz 拉取新增帧并刷新；不直接读串口/不直接写盘。

本模块不向串口发送任何字节（无 write 调用、无下行命令）。
"""

from __future__ import annotations

from datetime import datetime
import queue
import threading
import time
from pathlib import Path
from typing import Iterable

from PySide6.QtCore import QThread, Signal
import serial

from .protocol import (
    BAUD_RATE,
    FrameParser,
    TelemetryFrame,
)
from .recorder import (
    CsvStreamWriter,
    RecordingSession,
    export_frames_csv,
)
from .simulator import Pacer, Simulator
from .store import FrameStore

SIM_SOURCE_ID = "__sim__"
SIM_SOURCE_LABEL = "模拟数据（内置 200Hz）"


def _host_time_iso() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


class AcquisitionThread(QThread):
    """串口/模拟数据接收线程，含协议解析与记录队列投递。"""

    opened = Signal(str)   # 参数：可读的来源描述
    failed = Signal(str)   # 参数：错误信息

    def __init__(
        self,
        *,
        mode: str,
        port: str | None,
        store: FrameStore,
        inject_faults: bool = False,
        parent=None,
    ) -> None:
        super().__init__(parent)
        if mode not in ("serial", "sim"):
            raise ValueError(f"unknown acquisition mode: {mode}")
        self.mode = mode
        self.port = port
        self.store = store
        self.inject_faults = bool(inject_faults)
        self._stop_event = threading.Event()
        self._parser = FrameParser()
        self._session_lock = threading.Lock()
        self._recording_session: RecordingSession | None = None
        self._session_start_ms = 0.0

    # ---- UI 线程调用（线程安全） ----
    def set_recording_session(self, session: RecordingSession | None) -> None:
        """挂接/摘除记录会话；返回时保证此前的帧不会再投递到旧会话。"""

        with self._session_lock:
            self._recording_session = session

    def request_stop(self) -> None:
        self._stop_event.set()

    # ---- 接收线程内部 ----
    def _publish(self, frames: list[TelemetryFrame]) -> None:
        if frames:
            for frame in frames:
                self.store.add(frame)
            # 与 set_recording_session() 共用锁：摘除返回后旧会话不会再收到帧。
            with self._session_lock:
                session = self._recording_session
                if session is not None:
                    for frame in frames:
                        session.enqueue(frame)
        # 即使本轮没有成功帧（CRC/格式错误、纯噪声、截断），也要刷新解析统计，
        # 否则坏帧/噪声后的错误计数会滞后到下一个成功帧才在 UI/导出统计中可见。
        self.store.update_parser_stats(self._parser.stats)

    def _feed(self, data: bytes, host_mono_ms: float) -> None:
        frames = self._parser.feed(
            data,
            host_mono_ms=host_mono_ms,
            host_time_iso=_host_time_iso(),
        )

        self._publish(frames)

    def run(self) -> None:  # noqa: D401 - QThread entry
        try:
            if self.mode == "sim":
                self._run_simulation()
            else:
                self._run_serial()
        except Exception as exc:  # noqa: BLE001 - 线程顶层必须兜底并通知 UI
            if not self._stop_event.is_set():
                self.failed.emit(f"{type(exc).__name__}: {exc}")
        finally:
            self._stop_event.set()

    def _run_simulation(self) -> None:
        simulator = Simulator(inject_faults=self.inject_faults)
        pacer = Pacer()
        self._session_start_ms = time.monotonic() * 1000.0
        self.opened.emit(SIM_SOURCE_LABEL + (" · 故障注入" if self.inject_faults else ""))
        pacer.reset()

        while not self._stop_event.is_set():
            if not pacer.wait(self._stop_event):
                break
            host_mono_ms = time.monotonic() * 1000.0 - self._session_start_ms
            wire = simulator.next_wire()
            # 丢帧注入返回 b""：不喂入任何字节，但模拟器已消耗序号/时间戳。
            if wire:
                self._feed(wire, host_mono_ms)
            else:
                self.store.update_parser_stats(self._parser.stats)

    def _run_serial(self) -> None:
        if not self.port:
            raise ValueError("未选择串口")

        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = BAUD_RATE
        ser.bytesize = serial.EIGHTBITS
        ser.parity = serial.PARITY_NONE
        ser.stopbits = serial.STOPBITS_ONE
        ser.timeout = 0.02            # 短读超时，保证停止/断开及时生效
        ser.write_timeout = None
        ser.xonxoff = False
        ser.rtscts = False
        ser.dsrdtr = False
        # 本阶段为单向监测：只打开读取。整个程序没有任何 ser.write() 调用。
        ser.open()

        try:
            if self._stop_event.is_set():
                return
            self._session_start_ms = time.monotonic() * 1000.0
            self.opened.emit(f"{self.port} · {BAUD_RATE} 8N1")
            while not self._stop_event.is_set():
                try:
                    waiting = int(getattr(ser, "in_waiting", 0) or 0)
                    data = ser.read(waiting if waiting > 0 else 1)
                except serial.SerialException:
                    if self._stop_event.is_set():
                        break
                    raise
                if data:
                    host_mono_ms = time.monotonic() * 1000.0 - self._session_start_ms
                    self._feed(data, host_mono_ms)
        finally:
            try:
                ser.close()
            except Exception:
                pass


class CsvRecordingWorker(QThread):
    """独立 CSV 记录线程：消费 RecordingSession 队列，停止时先排空再关闭文件。"""

    completed = Signal(object)   # 参数：RecordingSession（含 rows_written/error）

    def __init__(self, session: RecordingSession, parent=None) -> None:
        super().__init__(parent)
        self.session = session

    def run(self) -> None:
        writer: CsvStreamWriter | None = None
        rows = 0
        try:
            writer = CsvStreamWriter(self.session.path)
            while True:
                if self.session.stop_event.is_set():
                    try:
                        frame = self.session.queue.get_nowait()
                    except queue.Empty:
                        break
                else:
                    try:
                        frame = self.session.queue.get(timeout=0.05)
                    except queue.Empty:
                        continue
                writer.write(frame)
                rows += 1
                if rows % 25 == 0:
                    writer.flush()
                    self.session.set_rows_written(rows)
            writer.close()
            writer = None
            self.session.set_rows_written(rows)
        except Exception as exc:  # noqa: BLE001 - 写盘/路径错误必须上报
            self.session.set_error(f"{type(exc).__name__}: {exc}")
            self.session.set_rows_written(rows)
            if writer is not None:
                try:
                    writer.close()
                except Exception:
                    pass
        finally:
            self.session.done.set()
            self.completed.emit(self.session)


class CsvExportWorker(QThread):
    """独立会话导出线程；不阻塞 UI。"""

    completed = Signal(bool, str, int, str)   # ok, path, rows, error

    def __init__(self, path: str | Path, frames: Iterable[TelemetryFrame], parent=None) -> None:
        super().__init__(parent)
        self.path = Path(path)
        self.frames = list(frames)

    def run(self) -> None:
        try:
            rows = export_frames_csv(self.path, self.frames)
            self.completed.emit(True, str(self.path), rows, "")
        except Exception as exc:  # noqa: BLE001 - 导出错误通知 UI
            self.completed.emit(False, str(self.path), 0, f"{type(exc).__name__}: {exc}")
