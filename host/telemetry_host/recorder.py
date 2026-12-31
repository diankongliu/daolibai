"""CSV 列定义、无效数据标记与流式/导出写入（不依赖 Qt）。

无效数据标记规则（详见 host/README.md）：
- ``valid_mask`` 对应位为 0 的物理量写 ``nan``（不写看似正常的 0）；
- ``adc_sample_valid == 0`` 时 ``adc_raw`` 写 ``nan``；
- ``pwm_applied`` / ``encoder_total`` / 各状态整数列始终如实记录；
- 布尔列写 0/1；``status_flags`` 用 ``|`` 连接英文标志名，无标志为空字符串；
- 浮点按 ``.9g`` 输出，保留 float32 可逆精度；UTF-8、CRLF、newline=""，兼容 Excel。
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
import queue
import threading
import time
from typing import Iterable

from .protocol import (
    TelemetryFrame,
    format_status_flags,
)

# 协议全部字段 + 派生可读标志 + 主机接收元数据。
CSV_COLUMNS: tuple[str, ...] = (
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
)

_NULL = "nan"


def _fmt_float(value: float) -> str:
    """float32 可逆输出（9 位有效数字）；nan/inf 仍按标准小写文本输出。"""

    if math.isnan(value):
        return _NULL
    return format(float(value), ".9g")


def _bool_int(value: bool) -> str:
    return "1" if value else "0"


def frame_to_csv_row(frame: TelemetryFrame) -> list[str]:
    """把一帧转换为 CSV 行（字符串列表），无效物理量明确写 ``nan``。"""

    theta = _fmt_float(frame.theta) if frame.theta_valid else _NULL
    theta_dot = _fmt_float(frame.theta_dot) if frame.theta_dot_valid else _NULL
    alpha = _fmt_float(frame.alpha) if frame.alpha_valid else _NULL
    alpha_dot = _fmt_float(frame.alpha_dot) if frame.alpha_dot_valid else _NULL
    adc = str(frame.adc_raw) if frame.adc_sample_valid else _NULL

    return [
        str(frame.seq),
        str(frame.timestamp_ms),
        theta,
        theta_dot,
        alpha,
        alpha_dot,
        str(frame.pwm_applied),
        adc,
        str(frame.encoder_total),
        str(frame.pid_state),
        _bool_int(frame.pid_running),
        _bool_int(frame.angle_loop_updated),
        _bool_int(frame.position_loop_updated),
        _bool_int(frame.adc_sample_valid),
        _bool_int(frame.safety_stop_triggered),
        str(frame.valid_mask),
        _bool_int(frame.theta_valid),
        _bool_int(frame.theta_dot_valid),
        _bool_int(frame.alpha_valid),
        _bool_int(frame.alpha_dot_valid),
        _bool_int(frame.all_state_valid),
        str(frame.status),
        format_status_flags(frame.status),
        str(frame.reserved),
        str(int(frame.lost_before)),
        _bool_int(frame.restart),
        frame.host_time_iso,
        format(float(frame.host_mono_ms), ".3f"),
    ]


class CsvStreamWriter:
    """同步流式 CSV 写入器；由记录线程或导出线程独占使用，UI 线程不直接调用。"""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = open(self.path, "w", encoding="utf-8", newline="")
        self._writer = csv.writer(self._file, lineterminator="\r\n")
        self._writer.writerow(CSV_COLUMNS)
        self.rows_written = 0
        self._closed = False

    def write(self, frame: TelemetryFrame) -> None:
        if self._closed:
            raise ValueError("CSV writer is closed")
        self._writer.writerow(frame_to_csv_row(frame))
        self.rows_written += 1

    def flush(self) -> None:
        if not self._closed:
            self._file.flush()

    def close(self) -> None:
        if not self._closed:
            try:
                self._file.flush()
            finally:
                self._file.close()
                self._closed = True

    def __enter__(self) -> "CsvStreamWriter":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


def export_frames_csv(path: str | Path, frames: Iterable[TelemetryFrame]) -> int:
    """把帧序列写成完整 CSV；返回数据行数（不含表头）。异常由调用方处理/上报。"""

    rows = 0
    with CsvStreamWriter(path) as writer:
        for frame in frames:
            writer.write(frame)
            rows += 1
    return rows


class RecordingSession:
    """一次“开始记录”的共享状态：有界队列 + 停止事件 + 统计。

    接收线程写队列（非阻塞，满则计数丢弃），独立记录线程消费并写盘；UI 只读统计。
    """

    def __init__(self, path: str | Path, *, max_queue_frames: int = 8192) -> None:
        if max_queue_frames < 1:
            raise ValueError("max_queue_frames must be >= 1")
        self.path = Path(path)
        self.queue: queue.Queue[TelemetryFrame] = queue.Queue(maxsize=max_queue_frames)
        self.stop_event = threading.Event()
        self.done = threading.Event()
        self.started_mono = time.monotonic()
        self._lock = threading.Lock()
        self.frames_enqueued = 0
        self.frames_dropped = 0
        self.rows_written = 0
        self.error: str | None = None

    def enqueue(self, frame: TelemetryFrame) -> bool:
        """非阻塞投递一帧；队列满时计数并返回 False（绝不阻塞接收线程）。"""

        try:
            self.queue.put_nowait(frame)
        except queue.Full:
            with self._lock:
                self.frames_dropped += 1
            return False
        with self._lock:
            self.frames_enqueued += 1
        return True

    def request_stop(self) -> None:
        self.stop_event.set()

    def set_rows_written(self, rows: int) -> None:
        with self._lock:
            self.rows_written = rows

    def set_error(self, message: str) -> None:
        with self._lock:
            self.error = message

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            return {
                "path": str(self.path),
                "frames_enqueued": self.frames_enqueued,
                "frames_dropped": self.frames_dropped,
                "rows_written": self.rows_written,
                "error": self.error,
                "queue_size": self.queue.qsize(),
                "done": self.done.is_set(),
            }
