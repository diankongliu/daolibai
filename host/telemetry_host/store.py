"""线程安全的会话数据存储。

接收线程写入；UI 以约 30Hz 拉取新增帧；CSV 导出读取会话快照。与 Qt 无关，
可在单元测试中直接验证。数据记录队列不经过这里（接收线程直接投递到记录队列）。
"""

from __future__ import annotations

from collections import deque
from threading import Lock

from .protocol import ParserStats, TelemetryFrame

DEFAULT_SESSION_CAPACITY = 60_000   # 200Hz 约 5 分钟；超出后导出仅保留最近部分
DEFAULT_UI_PENDING_CAPACITY = 12_000  # UI 长时间卡顿保护（约 60 秒）


class FrameStore:
    """保存会话帧、UI 待取帧和解析统计的线程安全容器。"""

    def __init__(
        self,
        *,
        session_capacity: int = DEFAULT_SESSION_CAPACITY,
        ui_pending_capacity: int = DEFAULT_UI_PENDING_CAPACITY,
    ) -> None:
        if session_capacity < 1 or ui_pending_capacity < 1:
            raise ValueError("capacities must be >= 1")
        self._lock = Lock()
        self._pending: deque[TelemetryFrame] = deque(maxlen=ui_pending_capacity)
        self._session: deque[TelemetryFrame] = deque(maxlen=session_capacity)
        self._parser_stats = ParserStats()
        self._total_received = 0
        self._session_dropped = 0
        self._ui_dropped = 0
        self._source = ""

    def clear(self) -> None:
        with self._lock:
            self._pending.clear()
            self._session.clear()
            self._parser_stats = ParserStats()
            self._total_received = 0
            self._session_dropped = 0
            self._ui_dropped = 0
            self._source = ""

    def configure_session(self, *, source: str = "", reset: bool = True) -> None:
        """连接新数据源前重置会话；由 UI 在启动接收线程前调用。"""

        if reset:
            self.clear()
        with self._lock:
            self._source = source

    def add(self, frame: TelemetryFrame) -> None:
        with self._lock:
            if len(self._pending) == self._pending.maxlen:
                self._ui_dropped += 1
            self._pending.append(frame)
            if len(self._session) == self._session.maxlen:
                self._session_dropped += 1
            self._session.append(frame)
            self._total_received += 1

    def update_parser_stats(self, stats: ParserStats) -> None:
        with self._lock:
            self._parser_stats = stats.snapshot()

    def get_parser_stats(self) -> ParserStats:
        with self._lock:
            return self._parser_stats.snapshot()

    def drain_new(self) -> list[TelemetryFrame]:
        """取出自上次调用以来新增的帧（供 UI 定时刷新批量消费）。"""

        with self._lock:
            frames = list(self._pending)
            self._pending.clear()
            return frames

    def session_frames(self) -> list[TelemetryFrame]:
        """返回当前会话快照（供 CSV 导出；会话容量满时仅保留最近的部分）。"""

        with self._lock:
            return list(self._session)

    def snapshot_info(self) -> dict[str, int | str]:
        with self._lock:
            return {
                "source": self._source,
                "total_received": self._total_received,
                "session_frames": len(self._session),
                "session_dropped": self._session_dropped,
                "ui_dropped": self._ui_dropped,
                "session_capacity": self._session.maxlen or 0,
            }
