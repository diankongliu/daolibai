"""PySide6 监测台主窗口：实时数值、PyQtGraph 波形、状态/统计、CSV 记录导出。"""

from __future__ import annotations

from collections import deque
from datetime import datetime
import math
from pathlib import Path
import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSplitter,
    QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

from .protocol import (
    NOMINAL_FRAME_RATE_HZ,
    ParserStats,
    TelemetryFrame,
    VALID_ALPHA,
    VALID_ALPHA_DOT,
    VALID_THETA,
    VALID_THETA_DOT,
    status_flag_names,
    unknown_bits,
    STATUS_BITS,
)
from .recorder import RecordingSession
from .store import FrameStore
from .theme import APP_STYLE, COLORS
from .worker import (
    AcquisitionThread,
    CsvExportWorker,
    CsvRecordingWorker,
    SIM_SOURCE_ID,
    SIM_SOURCE_LABEL,
)

HOST_DIR = Path(__file__).resolve().parents[1]
DEFAULT_RECORD_DIR = HOST_DIR / "recordings"
DEFAULT_EXPORT_DIR = HOST_DIR / "exports"

UI_INTERVAL_MS = 33          # ~30Hz UI refresh
PLOT_WINDOW_S = 10.0         # 最近 10 秒波形
PLOT_MAX_POINTS = 2600       # 200Hz 下约 13 秒，留余量
STALE_AFTER_S = 2.0          # 连接后 >2s 无帧 → “等待数据”提示
RATE_STALE_AFTER_S = 1.2     # 无新帧超过该时间 → 接收频率显示 0
RATE_WINDOW_MS = 2000.0      # 接收频率滑动窗口：约最近 2 秒（抑制线程调度抖动）

CHANNELS: tuple[dict[str, object], ...] = (
    {
        "key": "theta",
        "attr": "theta",
        "name": "θ 横杆角度",
        "unit": "rad",
        "color": COLORS["theta"],
        "valid_bit": VALID_THETA,
        "range": (-0.3, 0.3),
    },
    {
        "key": "theta_dot",
        "attr": "theta_dot",
        "name": "θ 横杆角速度",
        "unit": "rad/s",
        "color": COLORS["theta_dot"],
        "valid_bit": VALID_THETA_DOT,
        "range": (-0.9, 0.9),
    },
    {
        "key": "alpha",
        "attr": "alpha",
        "name": "α 摆杆角度",
        "unit": "rad",
        "color": COLORS["alpha"],
        "valid_bit": VALID_ALPHA,
        "range": (-0.12, 0.12),
    },
    {
        "key": "alpha_dot",
        "attr": "alpha_dot",
        "name": "α 摆杆角速度",
        "unit": "rad/s",
        "color": COLORS["alpha_dot"],
        "valid_bit": VALID_ALPHA_DOT,
        "range": (-0.35, 0.35),
    },
)

STATUS_ZH: dict[str, str] = {
    "ALPHA_BLIND_LATCHED": "摆杆盲区锁存",
    "ALPHA_JUMP_LATCHED": "摆杆跳变锁存",
    "THETA_SPIKE": "编码器尖峰锁存",
    "ADC_SAMPLE_INVALID": "ADC 本拍无效",
    "ALPHA_NOT_ARMED": "摆杆未武装",
    "ALPHA_ENVELOPE_LATCHED": "摆杆超包络锁存",
}

STAT_LABELS: tuple[tuple[str, str], ...] = (
    ("frames_ok", "成功帧"),
    ("crc_errors", "CRC 错误"),
    ("format_errors", "格式错误"),
    ("error_frames", "错误帧合计"),
    ("lost_frames", "丢帧"),
    ("seq_gaps", "序号缺口"),
    ("restarts", "源重启"),
    ("bytes_discarded", "丢弃字节"),
    ("rate_hz", "接收频率"),
    ("rec_dropped", "记录队列溢出"),
)


def _repolish(widget: QWidget) -> None:
    style = widget.style()
    style.unpolish(widget)
    style.polish(widget)
    widget.update()


def _set_prop(widget: QWidget, name: str, value) -> None:
    if widget.property(name) != value:
        widget.setProperty(name, value)
        _repolish(widget)


def _set_pill(label: QLabel, text: str, state: str) -> None:
    _set_prop(label, "pill", state)
    if label.text() != text:
        label.setText(text)


def _set_dot(label: QLabel, state: str) -> None:
    _set_prop(label, "state", state)


def _fmt_value(value: float) -> str:
    if not math.isfinite(value):
        return "nan"
    return f"{value:+.4f}"


class MainWindow(QMainWindow):
    """倒立摆遥测监测与数据记录主窗口。"""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("倒立摆遥测监测台 · STM32 / 200Hz")
        self.resize(1480, 940)
        self.setMinimumSize(1180, 720)
        self.setStyleSheet(APP_STYLE)

        self.store = FrameStore()

        # 线程/连接状态
        self._acq: AcquisitionThread | None = None
        self._connected = False
        self._connecting = False
        self._conn_desc = ""
        self._conn_short = ""
        self._shutting_down = False
        self._stale_threads: list[AcquisitionThread] = []

        # 记录/导出状态
        self._recording_session: RecordingSession | None = None
        self._record_worker: CsvRecordingWorker | None = None
        self._export_worker: CsvExportWorker | None = None
        self._export_rows = 0
        self._last_record_summary: dict[str, object] | None = None
        self._last_export_summary: str | None = None

        # 显示缓存
        self._latest_frame: TelemetryFrame | None = None
        self._last_frame_wall: float | None = None
        self._x: deque[float] = deque(maxlen=PLOT_MAX_POINTS)
        self._series: dict[str, deque[float]] = {
            str(ch["key"]): deque(maxlen=PLOT_MAX_POINTS) for ch in CHANNELS
        }
        self._pwm_series: deque[float] = deque(maxlen=PLOT_MAX_POINTS)
        self._rate_host_ms: deque[float] = deque()

        self._plots: dict[str, pg.PlotWidget] = {}
        self._curves: dict[str, object] = {}
        self._pwm_plot: pg.PlotWidget | None = None
        self._pwm_curve = None
        self._channel_widgets: dict[str, dict[str, QLabel]] = {}
        self._stat_labels: dict[str, QLabel] = {}
        self._pill_labels: dict[str, QLabel] = {}

        self._build_ui()

        self._ui_timer = QTimer(self)
        self._ui_timer.setInterval(UI_INTERVAL_MS)
        self._ui_timer.timeout.connect(self._on_ui_tick)
        self._ui_timer.start()

        self._refresh_ports(initial=True)
        self._clear_monitor_ui()
        self._update_action_buttons()
        self._update_link_ui()
        self._update_stats_ui()
        self._update_record_ui()
        self.statusBar().showMessage("就绪：选择串口或“模拟数据”，点击“连接”。")

    # =====================================================================
    # 构建界面
    # =====================================================================
    def _build_ui(self) -> None:
        central = QWidget()
        central.setObjectName("centralRoot")
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(18, 12, 18, 6)
        root.setSpacing(10)

        root.addWidget(self._build_header())
        root.addWidget(self._build_control_bar())

        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.setHandleWidth(8)
        splitter.setChildrenCollapsible(False)
        splitter.addWidget(self._build_plots())
        splitter.addWidget(self._build_sidebar())
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 0)
        splitter.setSizes([1060, 370])
        root.addWidget(splitter, 1)

    def _build_header(self) -> QWidget:
        header = QFrame()
        header.setObjectName("headerBar")
        layout = QHBoxLayout(header)
        layout.setContentsMargins(2, 0, 2, 0)
        layout.setSpacing(10)

        title_box = QVBoxLayout()
        title_box.setSpacing(2)
        title = QLabel("倒立摆遥测监测台")
        title.setObjectName("title")
        subtitle = QLabel("STM32F103 · USART1 单向遥测 · 四维状态 / 实际 PWM / CSV 记录")
        subtitle.setObjectName("subtitle")
        title_box.addWidget(title)
        title_box.addWidget(subtitle)
        layout.addLayout(title_box)
        layout.addStretch(1)

        for text in (
            f"协议 v1 · {42} B @ {int(NOMINAL_FRAME_RATE_HZ)} Hz",
            "USART1 · 230400 8N1",
            "只读监测 · 无下行指令",
        ):
            badge = QLabel(text)
            badge.setObjectName("badge")
            badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
            layout.addWidget(badge)
        return header

    def _build_control_bar(self) -> QWidget:
        bar = QFrame()
        bar.setObjectName("controlBar")
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(12, 7, 12, 7)
        layout.setSpacing(8)

        source_title = QLabel("数据源")
        source_title.setObjectName("muted")
        layout.addWidget(source_title)

        self.source_combo = QComboBox()
        self.source_combo.setMinimumWidth(270)
        self.source_combo.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Fixed)
        self.source_combo.setToolTip("首选“模拟数据”可在无硬件时调试界面与协议；串口仅接收。")
        self.source_combo.currentIndexChanged.connect(self._on_source_changed)
        layout.addWidget(self.source_combo)

        self.refresh_btn = QPushButton("刷新串口")
        self.refresh_btn.setToolTip("重新扫描系统串口（不改变当前数据源选择）")
        self.refresh_btn.clicked.connect(self._on_refresh_clicked)
        layout.addWidget(self.refresh_btn)

        self.fault_check = QCheckBox("模拟故障注入")
        self.fault_check.setToolTip(
            "仅模拟数据源可用：周期注入 CRC 错误、丢帧、格式错误与摆杆盲区锁存，\n"
            "用于演示错误统计、丢帧检测、异常状态与 CSV 的 nan 标记。默认关闭。"
        )
        layout.addWidget(self.fault_check)

        self.connect_btn = QPushButton("连接")
        self.connect_btn.setObjectName("primaryButton")
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        layout.addWidget(self.connect_btn)

        self.disconnect_btn = QPushButton("断开")
        self.disconnect_btn.clicked.connect(self._on_disconnect_clicked)
        layout.addWidget(self.disconnect_btn)

        layout.addStretch(1)

        self.conn_dot = QLabel()
        self.conn_dot.setObjectName("connDot")
        self.conn_dot.setProperty("state", "idle")
        layout.addWidget(self.conn_dot)

        self.conn_label = QLabel("未连接")
        self.conn_label.setObjectName("connLabel")
        layout.addWidget(self.conn_label)
        return bar

    def _make_plot_card(
        self,
        title: str,
        unit: str,
        color: str,
        *,
        y_range: tuple[float, float],
        min_height: int = 130,
    ) -> tuple[QFrame, pg.PlotWidget]:
        card = QFrame()
        card.setObjectName("panel")
        layout = QVBoxLayout(card)
        layout.setContentsMargins(8, 6, 8, 4)
        layout.setSpacing(0)

        plot = pg.PlotWidget(background=COLORS["panel_alt"])
        plot.setMinimumHeight(min_height)
        plot.setMenuEnabled(False)
        plot.hideButtons()
        plot.setMouseEnabled(x=False, y=False)
        plot.showGrid(x=True, y=True, alpha=0.16)
        plot.setClipToView(True)
        plot.setTitle(
            f'<span style="color:{color}; font-size:11pt; font-weight:600;">{title}</span>'
            f' <span style="color:#7d93a9; font-size:9pt;">{unit}</span>'
        )
        for axis_name in ("left", "bottom"):
            axis = plot.getAxis(axis_name)
            axis.setPen(pg.mkPen("#2a3d52"))
            axis.setTextPen(pg.mkPen("#7f95ab"))
            axis.setStyle(tickLength=3, tickTextOffset=4)
        plot.getAxis("bottom").setLabel("时间 (s)", color="#6f859a", font_size="9pt")
        plot.setXRange(0.0, PLOT_WINDOW_S, padding=0.0)
        plot.setYRange(y_range[0], y_range[1], padding=0.0)
        layout.addWidget(plot)
        return card, plot

    def _build_plots(self) -> QWidget:
        area = QWidget()
        layout = QVBoxLayout(area)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)
        for index, channel in enumerate(CHANNELS):
            key = str(channel["key"])
            card, plot = self._make_plot_card(
                str(channel["name"]),
                str(channel["unit"]),
                str(channel["color"]),
                y_range=tuple(channel["range"]),  # type: ignore[arg-type]
                min_height=128,
            )
            curve = plot.plot(pen=pg.mkPen(str(channel["color"]), width=2))
            curve.setClipToView(True)
            # 状态量（尤其 theta 为连续角，可能远超 ±2π；alpha 有效包络可达 ±150°）
            # 必须自动缩放 Y 轴；初始 setYRange 只用于空图外观，不能把量程固定死。
            plot.enableAutoRange(axis="y", enable=True)
            self._plots[key] = plot
            self._curves[key] = curve
            grid.addWidget(card, index // 2, index % 2)
        grid.setRowStretch(0, 1)
        grid.setRowStretch(1, 1)
        layout.addLayout(grid, 1)

        pwm_card, pwm_plot = self._make_plot_card(
            "实际施加 PWM（限幅后，−100…+100）",
            "% duty / signed",
            COLORS["pwm"],
            y_range=(-108.0, 108.0),
            min_height=135,
        )
        self._pwm_plot = pwm_plot
        self._pwm_curve = pwm_plot.plot(pen=pg.mkPen(COLORS["pwm"], width=2))
        self._pwm_curve.setClipToView(True)
        pwm_plot.addItem(
            pg.InfiniteLine(
                pos=0.0,
                angle=0,
                pen=pg.mkPen("#3d536a", width=1, style=Qt.PenStyle.DashLine),
            )
        )
        layout.addWidget(pwm_card)
        return area

    def _make_panel(self, title: str) -> tuple[QFrame, QVBoxLayout]:
        panel = QFrame()
        panel.setObjectName("panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(8)
        title_label = QLabel(title)
        title_label.setObjectName("panelTitle")
        layout.addWidget(title_label)
        return panel, layout

    def _build_sidebar(self) -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setMinimumWidth(350)
        scroll.setMaximumWidth(410)

        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(0, 0, 4, 8)
        layout.setSpacing(10)

        layout.addWidget(self._build_record_panel())
        layout.addWidget(self._build_live_panel())
        layout.addWidget(self._build_status_panel())
        layout.addWidget(self._build_stats_panel())
        layout.addStretch(1)
        scroll.setWidget(content)
        return scroll

    def _build_record_panel(self) -> QWidget:
        panel, layout = self._make_panel("数据记录")
        buttons = QHBoxLayout()
        buttons.setSpacing(6)

        self.start_record_btn = QPushButton("● 开始记录")
        self.start_record_btn.setObjectName("recordButton")
        self.start_record_btn.setToolTip("选择 CSV 文件并开始流式记录（独立写盘线程）")
        self.start_record_btn.clicked.connect(self._on_start_record_clicked)
        buttons.addWidget(self.start_record_btn)

        self.stop_record_btn = QPushButton("■ 停止记录")
        self.stop_record_btn.setObjectName("stopButton")
        self.stop_record_btn.setToolTip("停止接收新记录帧，排空队列、flush 并关闭 CSV")
        self.stop_record_btn.clicked.connect(self._on_stop_record_clicked)
        buttons.addWidget(self.stop_record_btn)

        self.export_btn = QPushButton("导出 CSV")
        self.export_btn.setObjectName("exportButton")
        self.export_btn.setToolTip("把当前会话缓冲（最多 60000 帧）另存为 CSV；可在记录中导出")
        self.export_btn.clicked.connect(self._on_export_clicked)
        buttons.addWidget(self.export_btn)
        layout.addLayout(buttons)

        self.record_status_label = QLabel("未在记录")
        self.record_status_label.setObjectName("recordStatus")
        self.record_status_label.setWordWrap(True)
        layout.addWidget(self.record_status_label)

        self.record_detail_label = QLabel("开始记录后，CSV 将流式写入；无效物理量标记为 nan。")
        self.record_detail_label.setObjectName("recordDetail")
        self.record_detail_label.setWordWrap(True)
        layout.addWidget(self.record_detail_label)
        return panel

    def _build_live_panel(self) -> QWidget:
        panel, layout = self._make_panel("实时状态")
        for channel in CHANNELS:
            key = str(channel["key"])
            row = QFrame()
            row.setObjectName("subCard")
            row_layout = QHBoxLayout(row)
            row_layout.setContentsMargins(8, 5, 8, 5)
            row_layout.setSpacing(7)

            swatch = QLabel()
            swatch.setFixedSize(4, 26)
            swatch.setStyleSheet(
                f"background:{channel['color']}; border-radius:2px; border:none;"
            )
            row_layout.addWidget(swatch)

            name = QLabel(str(channel["name"]))
            name.setMinimumWidth(104)
            name.setStyleSheet("font-size: 12px; color: #d5e2ef;")
            row_layout.addWidget(name)
            row_layout.addStretch(1)

            value = QLabel("—")
            value.setObjectName("channelValue")
            value.setProperty("valueState", "empty")
            value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            value.setMinimumWidth(82)
            row_layout.addWidget(value)

            unit = QLabel(str(channel["unit"]))
            unit.setObjectName("unit")
            unit.setMinimumWidth(42)
            row_layout.addWidget(unit)

            badge = QLabel("—")
            badge.setProperty("pill", "idle")
            badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
            badge.setMinimumWidth(48)
            row_layout.addWidget(badge)

            self._channel_widgets[key] = {"value": value, "badge": badge}
            layout.addWidget(row)
        return panel

    def _build_status_panel(self) -> QWidget:
        panel, layout = self._make_panel("PID / 有效性 / 异常")

        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(6)
        specs = (
            ("pid_running", "PID —"),
            ("adc_valid", "ADC —"),
            ("angle_loop", "角度环 —"),
            ("position_loop", "位置环 —"),
            ("all_valid", "四维状态 —"),
            ("safety_stop", "保护停机 —"),
        )
        for index, (key, text) in enumerate(specs):
            pill = QLabel(text)
            pill.setProperty("pill", "idle")
            pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
            pill.setMinimumHeight(22)
            self._pill_labels[key] = pill
            grid.addWidget(pill, index // 2, index % 2)
        self._pill_labels["safety_stop"].setToolTip(
            "事件位：自上一遥测帧以来（含本拍；携带事件的帧被丢则顺延）是否发生过保护"
            "停机；每次事件只报告一帧，非锁存。停机精确时刻/当前状态请看 PID 运行状态、"
            "status 与 valid_mask。"
        )
        layout.addLayout(grid)

        self.pid_warning_label = QLabel("")
        self.pid_warning_label.setObjectName("warningLabel")
        self.pid_warning_label.setWordWrap(True)
        self.pid_warning_label.setVisible(False)
        layout.addWidget(self.pid_warning_label)

        flags_title = QLabel("异常 / 锁存标志")
        flags_title.setObjectName("muted")
        layout.addWidget(flags_title)
        self.flags_label = QLabel("—")
        self.flags_label.setObjectName("flagsLabel")
        self.flags_label.setProperty("clear", "true")
        self.flags_label.setWordWrap(True)
        layout.addWidget(self.flags_label)

        self.raw_label = QLabel("pid_state —   valid_mask —   status —")
        self.raw_label.setObjectName("rawLine")
        self.raw_label.setWordWrap(True)
        layout.addWidget(self.raw_label)
        return panel

    def _build_stats_panel(self) -> QWidget:
        panel, layout = self._make_panel("链路统计")
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(5)
        for index, (key, caption) in enumerate(STAT_LABELS):
            row = index // 2
            col = (index % 2) * 2
            name = QLabel(caption)
            name.setObjectName("statName")
            value = QLabel("0")
            value.setObjectName("statValue")
            value.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            value.setMinimumWidth(58)
            grid.addWidget(name, row, col)
            grid.addWidget(value, row, col + 1)
            self._stat_labels[key] = value
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        layout.addLayout(grid)

        self.session_info_label = QLabel("会话缓冲 0 帧")
        self.session_info_label.setObjectName("muted")
        self.session_info_label.setWordWrap(True)
        layout.addWidget(self.session_info_label)
        return panel

    # =====================================================================
    # 串口扫描 / 连接
    # =====================================================================
    def _refresh_ports(self, *, initial: bool = False) -> None:
        previous = None if initial else self.source_combo.currentData()
        entries: list[tuple[str, str]] = [(SIM_SOURCE_LABEL, SIM_SOURCE_ID)]
        try:
            for port in sorted(list_ports.comports(), key=lambda p: str(p.device)):
                desc = str(port.description or "")
                label = f"{port.device} — {desc}" if desc else str(port.device)
                entries.append((label, str(port.device)))
        except Exception as exc:  # noqa: BLE001 - 端口枚举失败不应让程序崩溃
            entries.append((f"（串口枚举失败：{exc}）", ""))

        self.source_combo.blockSignals(True)
        self.source_combo.clear()
        for label, data in entries:
            self.source_combo.addItem(label, data)
        target_index = 0
        if previous is not None:
            found = self.source_combo.findData(previous)
            if found >= 0:
                target_index = found
        self.source_combo.setCurrentIndex(target_index)
        self.source_combo.blockSignals(False)
        self._on_source_changed()

    def _on_refresh_clicked(self) -> None:
        self._refresh_ports()
        self.statusBar().showMessage("串口列表已刷新。", 2500)

    def _on_source_changed(self, *_args) -> None:
        is_sim = self.source_combo.currentData() == SIM_SOURCE_ID
        self.fault_check.setEnabled(is_sim and not (self._connected or self._connecting))
        if not is_sim:
            self.fault_check.setToolTip("故障注入仅适用于内置模拟数据源。")
        else:
            self.fault_check.setToolTip(
                "仅模拟数据源可用：周期注入 CRC 错误、丢帧、格式错误与摆杆盲区锁存，\n"
                "用于演示错误统计、丢帧检测、异常状态与 CSV 的 nan 标记。默认关闭。"
            )

    def _on_connect_clicked(self) -> None:
        if self._connected or self._connecting:
            return
        data = self.source_combo.currentData()
        if data == SIM_SOURCE_ID:
            self.connect_source("sim", inject_faults=self.fault_check.isChecked())
        elif data:
            self.connect_source("serial", port=str(data))
        else:
            QMessageBox.warning(self, "无法连接", "没有可用的串口，请刷新或选择“模拟数据”。")

    def connect_source(
        self,
        mode: str = "sim",
        port: str | None = None,
        *,
        inject_faults: bool = False,
    ) -> bool:
        """程序化连接入口（UI 与测试共用）；返回是否成功启动接收线程。"""

        if self._connected or self._connecting or self._shutting_down:
            return False
        if mode not in ("sim", "serial"):
            raise ValueError("mode must be 'sim' or 'serial'")
        if mode == "serial" and not port:
            return False

        self._stop_recording_sync()
        self._reset_session_ui()
        source_label = SIM_SOURCE_LABEL if mode == "sim" else str(port)
        self.store.configure_session(source=source_label, reset=True)
        self._conn_short = "模拟数据" if mode == "sim" else str(port)
        if mode == "sim" and inject_faults:
            self._conn_short += " + 故障注入"
        self._conn_desc = self._conn_short

        acq = AcquisitionThread(
            mode=mode,
            port=port,
            store=self.store,
            inject_faults=inject_faults,
            parent=self,
        )
        acq.opened.connect(self._on_acq_opened)
        acq.failed.connect(self._on_acq_failed)
        self._acq = acq
        self._connecting = True
        self._connected = False
        self._update_action_buttons()
        self._update_link_ui()
        self.statusBar().showMessage(f"正在连接：{self._conn_short} …")
        acq.start()
        return True

    def _on_acq_opened(self, description: str) -> None:
        if self.sender() is not self._acq:
            return
        self._connecting = False
        self._connected = True
        if description:
            self._conn_desc = description
        self._update_action_buttons()
        self._update_link_ui()
        self.statusBar().showMessage(f"已连接：{description or self._conn_short}（只读接收）")

    def _on_acq_failed(self, message: str) -> None:
        if self.sender() is not self._acq:
            return
        self._stop_recording_sync()
        self._teardown_acquisition(wait_ms=2500)
        self._connecting = False
        self._connected = False
        self._update_action_buttons()
        self._update_link_ui()
        self.statusBar().showMessage(f"连接/接收错误：{message}")
        if not self._shutting_down:
            QMessageBox.warning(self, "连接/接收错误", f"{message}\n\n请检查端口、USB-TTL 接线或 MCU 状态。")

    def _teardown_acquisition(self, *, wait_ms: int = 4000) -> bool:
        acq = self._acq
        if acq is None:
            return True
        self._acq = None
        for signal, slot in ((acq.opened, self._on_acq_opened), (acq.failed, self._on_acq_failed)):
            try:
                signal.disconnect(slot)
            except (RuntimeError, TypeError):
                pass
        acq.request_stop()
        finished = acq.wait(wait_ms)
        if finished:
            acq.deleteLater()
        else:
            self._stale_threads.append(acq)
        return bool(finished)

    def _on_disconnect_clicked(self) -> None:
        self.disconnect_source()

    def disconnect_source(self) -> None:
        """用户断开：先干净停止记录，再请求串口/模拟线程退出；保留当前会话供导出。"""

        if not self._connected and not self._connecting and self._acq is None:
            return
        self._stop_recording_sync()
        ok = self._teardown_acquisition(wait_ms=4000)
        self._connected = False
        self._connecting = False
        self._update_action_buttons()
        self._update_link_ui()
        self._update_stats_ui()
        self._update_record_ui()
        if ok:
            self.statusBar().showMessage("已断开；当前会话数据保留，可继续导出 CSV。")
        else:
            self.statusBar().showMessage("已请求断开，接收线程仍在退出，请稍候…")

    def _update_link_ui(self) -> None:
        state = "idle"
        text = "未连接"
        if self._connecting:
            state = "connecting"
            text = f"正在连接 · {self._conn_short or '…'}"
        elif self._connected:
            stale = (
                self._last_frame_wall is None
                or (time.monotonic() - self._last_frame_wall) > STALE_AFTER_S
            )
            if stale:
                state = "warn"
                text = f"已连接 · {self._conn_short} · 等待数据"
            else:
                state = "ok"
                text = f"已连接 · {self._conn_short}"
        _set_dot(self.conn_dot, state)
        if self.conn_label.text() != text:
            self.conn_label.setText(text)
        self.conn_dot.setToolTip(self._conn_desc or text)

    # =====================================================================
    # 记录 / 导出
    # =====================================================================
    def _unique_default_path(self, directory: Path, prefix: str) -> Path:
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        return directory / f"{prefix}_{stamp}.csv"

    def _on_start_record_clicked(self) -> None:
        if not self._connected or self._recording_session is not None:
            return
        default = self._unique_default_path(DEFAULT_RECORD_DIR, "telemetry")
        path, _ = QFileDialog.getSaveFileName(
            self,
            "开始记录 — 选择 CSV 文件",
            str(default),
            "CSV 文件 (*.csv);;所有文件 (*)",
        )
        if not path:
            return
        p = Path(path)
        if p.suffix.lower() != ".csv":
            p = p.with_suffix(".csv")
        self.start_recording(p)

    def start_recording(self, path: str | Path) -> bool:
        """开始流式记录到指定 CSV；返回是否成功启动记录线程。"""

        if not self._connected or self._recording_session is not None or self._shutting_down:
            return False
        target = Path(path)
        if target.suffix.lower() != ".csv":
            target = target.with_suffix(".csv")
        session = RecordingSession(target)
        worker = CsvRecordingWorker(session, parent=self)
        worker.completed.connect(self._on_recording_completed)
        self._recording_session = session
        self._record_worker = worker

        if self._acq is not None:
            self._acq.set_recording_session(session)
        worker.start()
        self._last_record_summary = None
        self._update_action_buttons()
        self._update_record_ui()
        self.statusBar().showMessage(f"开始记录：{target}")
        return True

    def _on_stop_record_clicked(self) -> None:
        self.stop_recording()

    def stop_recording(self) -> None:
        session = self._recording_session
        if session is None:
            return
        self._stop_recording_sync()
        snap = self._last_record_summary
        if snap and self._recording_session is None:
            if snap.get("error"):
                self.statusBar().showMessage(f"记录出错：{snap['error']}")
            else:
                self.statusBar().showMessage(
                    f"记录已停止：{snap.get('rows_written', 0)} 行 → {snap.get('path', '')}"
                )

    def _stop_recording_sync(self) -> None:
        session = self._recording_session
        if session is None:
            return
        if self._acq is not None:
            self._acq.set_recording_session(None)
        session.request_stop()
        worker = self._record_worker
        if worker is not None and not worker.wait(5000):
            # 极慢磁盘场景：保持状态，等 completed 信号到达后异步收尾。
            self.statusBar().showMessage("正在等待记录线程排空队列并关闭文件…")
            self._update_action_buttons()
            self._update_record_ui()
            return
        self._finalize_recording(session)

    def _on_recording_completed(self, session: RecordingSession) -> None:
        if session is not self._recording_session:
            return
        self._finalize_recording(session)

    def _finalize_recording(self, session: RecordingSession) -> None:
        if self._recording_session is not session:
            return
        if self._acq is not None:
            self._acq.set_recording_session(None)
        self._recording_session = None
        worker = self._record_worker
        self._record_worker = None
        if worker is not None:
            try:
                worker.completed.disconnect(self._on_recording_completed)
            except (RuntimeError, TypeError):
                pass
            if worker.isRunning():
                worker.wait(2000)
            worker.deleteLater()

        snap = session.snapshot()
        self._last_record_summary = snap
        self._update_action_buttons()
        self._update_record_ui()
        if snap.get("error"):
            message = str(snap["error"])
            self.statusBar().showMessage(f"记录出错：{message}")
            if not self._shutting_down:
                QMessageBox.warning(
                    self,
                    "记录出错",
                    f"CSV 写入失败：{message}\n已写入 {snap.get('rows_written', 0)} 行，文件可能不完整。",
                )
        elif not self._shutting_down:
            self.statusBar().showMessage(
                f"记录完成：{snap.get('rows_written', 0)} 行 → {snap.get('path', '')}"
            )

    def _on_export_clicked(self) -> None:
        if self._export_worker is not None:
            return
        if not self.store.session_frames():
            QMessageBox.information(self, "没有可导出数据", "当前会话还没有收到任何遥测帧。")
            return
        default = self._unique_default_path(DEFAULT_EXPORT_DIR, "telemetry_export")
        path, _ = QFileDialog.getSaveFileName(
            self,
            "导出当前会话 CSV",
            str(default),
            "CSV 文件 (*.csv);;所有文件 (*)",
        )
        if not path:
            return
        p = Path(path)
        if p.suffix.lower() != ".csv":
            p = p.with_suffix(".csv")
        self.export_session(p)

    def export_session(self, path: str | Path) -> bool:
        """异步导出当前会话快照；完成后更新记录面板/状态栏。"""

        if self._export_worker is not None or self._shutting_down:
            return False
        frames = self.store.session_frames()
        if not frames:
            return False
        target = Path(path)
        if target.suffix.lower() != ".csv":
            target = target.with_suffix(".csv")
        worker = CsvExportWorker(target, frames, parent=self)
        worker.completed.connect(self._on_export_completed)
        self._export_worker = worker
        self._export_rows = len(frames)
        self._update_action_buttons()
        self._update_record_ui()
        self.statusBar().showMessage(f"正在导出 {len(frames)} 帧到 {target} …")
        worker.start()
        return True

    def _on_export_completed(self, ok: bool, path: str, rows: int, error: str) -> None:
        if self.sender() is not self._export_worker:
            return
        worker = self._export_worker
        self._export_worker = None
        if worker is not None:
            try:
                worker.completed.disconnect(self._on_export_completed)
            except (RuntimeError, TypeError):
                pass
            if worker.isRunning():
                worker.wait(2000)
            worker.deleteLater()
        self._export_rows = 0
        self._update_action_buttons()
        if ok:
            self._last_export_summary = f"上次导出：{rows} 行 → {path}"
            self.statusBar().showMessage(f"CSV 导出完成：{rows} 行 → {path}")
        else:
            self._last_export_summary = f"导出失败：{error}"
            self.statusBar().showMessage(f"CSV 导出失败：{error}")
            if not self._shutting_down:
                QMessageBox.warning(self, "导出失败", f"写入 CSV 失败：\n{error}")
        self._update_record_ui()

    # =====================================================================
    # 状态/统计显示
    # =====================================================================
    def _update_action_buttons(self) -> None:
        busy = self._connected or self._connecting
        self.source_combo.setEnabled(not busy)
        self.refresh_btn.setEnabled(not busy)
        self.fault_check.setEnabled(
            (self.source_combo.currentData() == SIM_SOURCE_ID) and not busy
        )
        self.connect_btn.setEnabled(not busy)
        self.disconnect_btn.setEnabled(busy)
        recording = self._recording_session is not None
        stopping = recording and self._recording_session.stop_event.is_set()
        exporting = self._export_worker is not None
        frames_available = self.store.snapshot_info()["session_frames"] > 0
        self.start_record_btn.setEnabled(self._connected and not recording)
        self.stop_record_btn.setEnabled(recording and not stopping)
        self.export_btn.setEnabled(frames_available and not exporting)
        if exporting:
            self.export_btn.setText("导出中…")
        else:
            self.export_btn.setText("导出 CSV")

    def _clear_monitor_ui(self) -> None:
        for key, widgets in self._channel_widgets.items():
            widgets["value"].setText("—")
            _set_prop(widgets["value"], "valueState", "empty")
            _set_pill(widgets["badge"], "—", "idle")
        for key, pill in self._pill_labels.items():
            _set_pill(pill, "PID —" if key == "pid_running" else "—", "idle")
        self.pid_warning_label.setVisible(False)
        self.pid_warning_label.setText("")
        self.flags_label.setText("—")
        _set_prop(self.flags_label, "clear", "true")
        self.raw_label.setText("pid_state —   valid_mask —   status —")

    def _reset_session_ui(self) -> None:
        self._latest_frame = None
        self._last_frame_wall = None
        self._x.clear()
        for series in self._series.values():
            series.clear()
        self._pwm_series.clear()
        self._rate_host_ms.clear()
        self._last_record_summary = None
        self._last_export_summary = None
        for key, plot in self._plots.items():
            self._curves[key].setData([], [])
            plot.setXRange(0.0, PLOT_WINDOW_S, padding=0.0)
            channel = next(ch for ch in CHANNELS if ch["key"] == key)
            lo, hi = channel["range"]  # type: ignore[misc]
            plot.setYRange(float(lo), float(hi), padding=0.0)
            plot.enableAutoRange(axis="y", enable=True)
        if self._pwm_curve is not None and self._pwm_plot is not None:
            self._pwm_curve.setData([], [])
            self._pwm_plot.setXRange(0.0, PLOT_WINDOW_S, padding=0.0)
            self._pwm_plot.setYRange(-108.0, 108.0, padding=0.0)
        self._clear_monitor_ui()
        self._update_action_buttons()
        self._update_stats_ui()
        self._update_record_ui()
        self._update_link_ui()

    def _update_monitor_ui(self) -> None:
        frame = self._latest_frame
        if frame is None:
            self._clear_monitor_ui()
            return

        for channel in CHANNELS:
            key = str(channel["key"])
            widgets = self._channel_widgets[key]
            valid = frame.channel_valid(int(channel["valid_bit"]))
            if valid:
                value = float(getattr(frame, str(channel["attr"])))
                widgets["value"].setText(_fmt_value(value))
                _set_prop(widgets["value"], "valueState", "valid")
                _set_pill(widgets["badge"], "有效", "ok")
            else:
                widgets["value"].setText("无效")
                _set_prop(widgets["value"], "valueState", "invalid")
                _set_pill(widgets["badge"], "无效", "warn")

        running_but_state_invalid = frame.pid_running and not frame.all_state_valid
        if running_but_state_invalid:
            _set_pill(self._pill_labels["pid_running"], "PID 运行中 · 状态不完整", "bad")
        else:
            _set_pill(
                self._pill_labels["pid_running"],
                "PID 运行中" if frame.pid_running else "PID 已停止",
                "ok" if frame.pid_running else "idle",
            )
        _set_pill(
            self._pill_labels["adc_valid"],
            "ADC 采样有效" if frame.adc_sample_valid else "ADC 采样无效",
            "ok" if frame.adc_sample_valid else "bad",
        )
        _set_pill(
            self._pill_labels["angle_loop"],
            "角度环 本拍更新" if frame.angle_loop_updated else "角度环 未更新",
            "ok" if frame.angle_loop_updated else "idle",
        )
        _set_pill(
            self._pill_labels["position_loop"],
            "位置环 本拍更新" if frame.position_loop_updated else "位置环 未更新",
            "ok" if frame.position_loop_updated else "idle",
        )
        _set_pill(
            self._pill_labels["all_valid"],
            "四维状态 有效" if frame.all_state_valid else "四维状态 不完整",
            "ok" if frame.all_state_valid else "warn",
        )
        _set_pill(
            self._pill_labels["safety_stop"],
            "保护停机 触发" if frame.safety_stop_triggered else "保护停机 未触发",
            "bad" if frame.safety_stop_triggered else "idle",
        )

        names = status_flag_names(frame.status)
        zh_names: list[str] = []
        if running_but_state_invalid:
            # State 只是数据质量标志，不是安全联锁；PID 仍可能按原始角度运行。
            # 用独立红色提示条显式提醒这种危险组合，避免把“PID 运行中”误读为状态正常。
            self.pid_warning_label.setText(
                "警告：PID 运行中但 State 数据不完整（非安全联锁）。请先按 K1 停机，"
                "扶正摆杆确认状态有效后再限流启动。"
            )
            self.pid_warning_label.setVisible(True)
        else:
            self.pid_warning_label.setVisible(False)
            self.pid_warning_label.setText("")
        zh_names.extend(STATUS_ZH.get(name, name) for name in names)
        if frame.safety_stop_triggered:
            zh_names.append("保护停机事件（本帧报告）")
        unknown_status = unknown_bits(frame.status, STATUS_BITS)
        if unknown_status:
            zh_names.append(f"未知状态位 0x{unknown_status:02X}")
        if zh_names:
            self.flags_label.setText("、".join(zh_names))
            _set_prop(self.flags_label, "clear", "false")
        else:
            self.flags_label.setText("无异常 / 无锁存")
            _set_prop(self.flags_label, "clear", "true")

        raw = (
            f"pid_state 0x{frame.pid_state:02X}   "
            f"valid_mask 0x{frame.valid_mask:02X}   "
            f"status 0x{frame.status:02X}"
        )
        if frame.reserved:
            raw += f"   reserved 0x{frame.reserved:02X}"
        self.raw_label.setText(raw)

    def _reset_accumulator(self, frame: TelemetryFrame) -> None:
        self._latest_frame = frame
        self._last_frame_wall = time.monotonic()
        self._rate_host_ms.append(frame.host_mono_ms)
        cutoff = frame.host_mono_ms - RATE_WINDOW_MS
        while self._rate_host_ms and self._rate_host_ms[0] < cutoff:
            self._rate_host_ms.popleft()

        x = max(0.0, frame.host_mono_ms / 1000.0)
        self._x.append(x)
        for channel in CHANNELS:
            key = str(channel["key"])
            valid = frame.channel_valid(int(channel["valid_bit"]))
            value = float(getattr(frame, str(channel["attr"]))) if valid else math.nan
            self._series[key].append(value)
        self._pwm_series.append(float(frame.pwm_applied))

    def _update_plots(self) -> None:
        if not self._x:
            return
        x = np.asarray(self._x, dtype=float)
        for channel in CHANNELS:
            key = str(channel["key"])
            self._curves[key].setData(x, np.asarray(self._series[key], dtype=float))
        if self._pwm_curve is not None:
            self._pwm_curve.setData(x, np.asarray(self._pwm_series, dtype=float))
        newest = float(self._x[-1])
        left = max(0.0, newest - PLOT_WINDOW_S)
        right = max(PLOT_WINDOW_S, newest)
        for plot in self._plots.values():
            plot.setXRange(left, right, padding=0.0)
        if self._pwm_plot is not None:
            self._pwm_plot.setXRange(left, right, padding=0.0)

    def _current_rate_hz(self) -> float:
        if self._latest_frame is None or self._last_frame_wall is None:
            return 0.0
        if (time.monotonic() - self._last_frame_wall) > RATE_STALE_AFTER_S:
            return 0.0
        if len(self._rate_host_ms) < 2:
            return 0.0
        span_ms = self._rate_host_ms[-1] - self._rate_host_ms[0]
        if span_ms <= 0.0:
            return 0.0
        return (len(self._rate_host_ms) - 1) * 1000.0 / span_ms

    def _update_stats_ui(self) -> None:
        stats: ParserStats = self.store.get_parser_stats()
        info = self.store.snapshot_info()
        session = self._recording_session
        last_rec = self._last_record_summary
        rec_dropped = 0
        if session is not None:
            rec_dropped = int(session.snapshot().get("frames_dropped", 0))
        elif last_rec is not None:
            rec_dropped = int(last_rec.get("frames_dropped", 0))

        values = {
            "frames_ok": stats.frames_ok,
            "crc_errors": stats.crc_errors,
            "format_errors": stats.format_errors,
            "error_frames": stats.error_frames,
            "lost_frames": stats.lost_frames,
            "seq_gaps": stats.seq_gaps,
            "restarts": stats.restarts,
            "bytes_discarded": stats.bytes_discarded,
            "rate_hz": self._current_rate_hz(),
            "rec_dropped": rec_dropped,
        }
        for key, value in values.items():
            label = self._stat_labels[key]
            text = f"{value:.1f} Hz" if key == "rate_hz" else str(int(value))
            if label.text() != text:
                label.setText(text)

        session_frames = int(info["session_frames"])
        session_capacity = int(info["session_capacity"])
        session_dropped = int(info["session_dropped"])
        ui_dropped = int(info["ui_dropped"])
        parts = [f"会话缓冲 {session_frames} / {session_capacity} 帧"]
        if session_dropped:
            parts.append(f"历史截断 {session_dropped}")
        if ui_dropped:
            parts.append(f"UI 待取溢出 {ui_dropped}")
        text = " · ".join(parts)
        if self.session_info_label.text() != text:
            self.session_info_label.setText(text)

    def _update_record_ui(self) -> None:
        session = self._recording_session
        if session is not None:
            snap = session.snapshot()
            stopping = session.stop_event.is_set()
            elapsed = max(0.0, time.monotonic() - session.started_mono)
            minutes, seconds = divmod(int(elapsed), 60)
            if stopping:
                self.record_status_label.setText("正在停止记录 / 刷新 CSV…")
                _set_prop(self.record_status_label, "recording", "true")
            elif snap.get("error"):
                self.record_status_label.setText("记录出错")
                _set_prop(self.record_status_label, "recording", "false")
            else:
                self.record_status_label.setText(f"● 正在记录 · {minutes:02d}:{seconds:02d}")
                _set_prop(self.record_status_label, "recording", "true")
            self.record_detail_label.setText(
                f"{snap.get('path', '')}\n"
                f"已写 {snap.get('rows_written', 0)} 行 · 入队 {snap.get('frames_enqueued', 0)} 帧 · "
                f"队列 {snap.get('queue_size', 0)} · 溢出 {snap.get('frames_dropped', 0)}"
            )
        else:
            _set_prop(self.record_status_label, "recording", "false")
            if self._last_record_summary is not None:
                snap = self._last_record_summary
                if snap.get("error"):
                    self.record_status_label.setText("上次记录出错（文件可能不完整）")
                    self.record_detail_label.setText(
                        f"{snap.get('path', '')}\n错误：{snap.get('error')}"
                    )
                else:
                    self.record_status_label.setText(
                        f"记录已停止 · {snap.get('rows_written', 0)} 行"
                    )
                    self.record_detail_label.setText(
                        f"{snap.get('path', '')}\n"
                        f"入队 {snap.get('frames_enqueued', 0)} 帧 · 溢出 {snap.get('frames_dropped', 0)}"
                    )
            elif self._export_worker is not None:
                self.record_status_label.setText(f"正在导出 {self._export_rows} 帧…")
                self.record_detail_label.setText("独立导出线程写盘中，界面保持响应。")
            elif self._last_export_summary:
                self.record_status_label.setText("未在记录")
                self.record_detail_label.setText(self._last_export_summary)
            else:
                self.record_status_label.setText("未在记录")
                self.record_detail_label.setText(
                    "开始记录后，CSV 将流式写入；无效物理量标记为 nan。"
                )

    # =====================================================================
    # 定时刷新
    # =====================================================================
    def _on_ui_tick(self) -> None:
        if self._shutting_down:
            return
        frames = self.store.drain_new()
        if frames:
            for frame in frames:
                self._reset_accumulator(frame)
            self._update_plots()
            self._update_monitor_ui()
        self._update_link_ui()
        self._update_stats_ui()
        self._update_record_ui()
        self._update_action_buttons()

    # =====================================================================
    # 便于测试/脚本使用的只读属性
    # =====================================================================
    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def is_recording(self) -> bool:
        return self._recording_session is not None

    @property
    def latest_frame(self) -> TelemetryFrame | None:
        return self._latest_frame

    @property
    def parser_stats(self) -> ParserStats:
        return self.store.get_parser_stats()

    # =====================================================================
    # 关闭清理
    # =====================================================================
    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802 - Qt API
        self._shutting_down = True
        self._ui_timer.stop()

        # 1) 先停记录并确保 CSV 线程退出，避免丢帧/半写文件。
        self._stop_recording_sync()
        session = self._recording_session
        worker = self._record_worker
        if session is not None and worker is not None:
            if not worker.wait(15000):
                worker.terminate()
                worker.wait(1000)
            self._finalize_recording(session)

        # 2) 导出线程（若有）等待完成，避免关闭时线程被销毁。
        if self._export_worker is not None:
            if not self._export_worker.wait(15000):
                self._export_worker.terminate()
                self._export_worker.wait(1000)
            self._export_worker = None

        # 3) 停止采集线程（串口读取超时 20ms / 模拟节拍事件可中断）。
        self._teardown_acquisition(wait_ms=5000)
        for stale in self._stale_threads:
            if not stale.wait(5000):
                stale.terminate()
                stale.wait(1000)
        self._stale_threads.clear()
        self._connected = False
        self._connecting = False
        event.accept()
