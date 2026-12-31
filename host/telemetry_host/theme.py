"""界面配色与 Qt 样式表（深色监测台主题）。"""

from __future__ import annotations

COLORS = {
    "bg": "#0b1118",
    "panel": "#111a24",
    "panel_alt": "#0e1620",
    "border": "#1f2d3d",
    "border_soft": "#172433",
    "text": "#e6eef7",
    "muted": "#8ca0b5",
    "dim": "#65798e",
    "accent": "#38bdf8",
    "green": "#34d399",
    "amber": "#fbbf24",
    "red": "#f87171",
    "rose": "#fb7185",
    "violet": "#a78bfa",
    "theta": "#38bdf8",
    "theta_dot": "#818cf8",
    "alpha": "#fb923c",
    "alpha_dot": "#facc15",
    "pwm": "#f472b6",
}


APP_STYLE = """
QMainWindow, QWidget#centralRoot {
    background: #0b1118;
}
QWidget {
    color: #dfe9f4;
    font-family: "Microsoft YaHei UI", "Segoe UI", "PingFang SC", "Noto Sans CJK SC", sans-serif;
    font-size: 13px;
}
QFrame#headerBar {
    background: transparent;
    border: none;
}
QLabel#title {
    color: #f4f9ff;
    font-size: 22px;
    font-weight: 700;
}
QLabel#subtitle {
    color: #8299b0;
    font-size: 12px;
}
QLabel#badge {
    background: #101d2b;
    border: 1px solid #22374c;
    border-radius: 11px;
    color: #9cc6e6;
    font-size: 11px;
    padding: 4px 10px;
}
QFrame#controlBar {
    background: #101923;
    border: 1px solid #1f2e3f;
    border-radius: 10px;
}
QFrame#panel {
    background: #101923;
    border: 1px solid #1f2e3f;
    border-radius: 10px;
}
QFrame#subCard {
    background: #0d1620;
    border: 1px solid #182838;
    border-radius: 8px;
}
QLabel#panelTitle {
    color: #9db4c9;
    font-size: 12px;
    font-weight: 600;
}
QLabel#muted {
    color: #8196ab;
    font-size: 11px;
}
QLabel#unit {
    color: #73899f;
    font-size: 11px;
}
QLabel#monoValue {
    color: #edf5fd;
    font-family: "Cascadia Mono", "Consolas", "DejaVu Sans Mono", monospace;
    font-size: 16px;
    font-weight: 600;
}
QLabel#statValue {
    color: #e2edf8;
    font-family: "Cascadia Mono", "Consolas", "DejaVu Sans Mono", monospace;
    font-size: 12px;
}
QLabel#statName {
    color: #8298ad;
    font-size: 12px;
}
QLabel#rawLine {
    color: #7f95ab;
    font-family: "Cascadia Mono", "Consolas", "DejaVu Sans Mono", monospace;
    font-size: 11px;
}
QLabel#flagsLabel {
    color: #f3c777;
    font-size: 12px;
}
QLabel#flagsLabel[clear="true"] {
    color: #6ee7b7;
}
QLabel#warningLabel {
    background: #3a171b;
    border: 1px solid #7f2b33;
    border-radius: 7px;
    color: #fecdd3;
    font-size: 12px;
    font-weight: 600;
    padding: 6px 8px;
}
QLabel#recordStatus {
    color: #c6d5e4;
    font-size: 12px;
    font-weight: 600;
}
QLabel#recordStatus[recording="true"] {
    color: #fda4af;
}
QLabel#recordDetail {
    color: #8298ad;
    font-size: 11px;
}
QLabel#connLabel {
    color: #b7c9db;
    font-size: 12px;
}
QLabel#connDot {
    min-width: 10px;
    max-width: 10px;
    min-height: 10px;
    max-height: 10px;
    border-radius: 5px;
    background: #4b5c6e;
}
QLabel#connDot[state="ok"] {
    background: #34d399;
}
QLabel#connDot[state="connecting"] {
    background: #fbbf24;
}
QLabel#connDot[state="warn"] {
    background: #fbbf24;
}
QLabel#connDot[state="error"] {
    background: #f87171;
}
QLabel[pill="ok"] {
    background: #0f2f2a;
    border: 1px solid #1d6e60;
    border-radius: 8px;
    color: #6ee7b7;
    font-size: 11px;
    font-weight: 600;
    padding: 3px 8px;
}
QLabel[pill="warn"] {
    background: #33280f;
    border: 1px solid #7c5b16;
    border-radius: 8px;
    color: #fcd34d;
    font-size: 11px;
    font-weight: 600;
    padding: 3px 8px;
}
QLabel[pill="bad"] {
    background: #3a171b;
    border: 1px solid #7f2b33;
    border-radius: 8px;
    color: #fda4af;
    font-size: 11px;
    font-weight: 600;
    padding: 3px 8px;
}
QLabel[pill="idle"] {
    background: #131f2c;
    border: 1px solid #26384a;
    border-radius: 8px;
    color: #8fa5ba;
    font-size: 11px;
    font-weight: 600;
    padding: 3px 8px;
}
QLabel#channelValue[valueState="valid"] {
    color: #edf5fd;
}
QLabel#channelValue[valueState="invalid"] {
    color: #fbbf24;
}
QLabel#channelValue[valueState="empty"] {
    color: #65798e;
}
QPushButton {
    background: #172433;
    border: 1px solid #2a3d52;
    border-radius: 7px;
    color: #d9e6f3;
    font-size: 12px;
    font-weight: 500;
    padding: 6px 13px;
}
QPushButton:hover {
    background: #1e3043;
    border-color: #3b5874;
}
QPushButton:pressed {
    background: #12202e;
}
QPushButton:disabled {
    background: #101923;
    border-color: #1b2a3a;
    color: #536579;
}
QPushButton#primaryButton {
    background: #0ea5e9;
    border: 1px solid #38bdf8;
    color: #04121c;
    font-weight: 700;
}
QPushButton#primaryButton:hover {
    background: #38bdf8;
}
QPushButton#primaryButton:disabled {
    background: #122731;
    border-color: #1c4557;
    color: #507183;
}
QPushButton#recordButton {
    background: #be123c;
    border: 1px solid #fb7185;
    color: #fff1f2;
    font-weight: 600;
}
QPushButton#recordButton:hover {
    background: #e11d48;
}
QPushButton#recordButton:disabled {
    background: #25161c;
    border-color: #3b2027;
    color: #70525b;
}
QPushButton#stopButton {
    background: #2b2415;
    border: 1px solid #8b6a1c;
    color: #fcd34d;
    font-weight: 600;
}
QPushButton#stopButton:hover {
    background: #3a301a;
}
QPushButton#stopButton:disabled {
    background: #171b1f;
    border-color: #242c34;
    color: #5e6b78;
}
QPushButton#exportButton {
    background: #122733;
    border: 1px solid #2b6079;
    color: #bae6fd;
}
QPushButton#exportButton:hover {
    background: #173647;
    border-color: #38bdf8;
}
QPushButton#exportButton:disabled {
    background: #101923;
    border-color: #1b2a3a;
    color: #536579;
}
QComboBox {
    background: #0c1621;
    border: 1px solid #2a3d52;
    border-radius: 7px;
    color: #dce8f4;
    padding: 6px 10px;
    min-height: 18px;
}
QComboBox:hover {
    border-color: #3d5a77;
}
QComboBox:disabled {
    color: #5f7388;
    background: #0e1721;
    border-color: #1c2a39;
}
QComboBox::drop-down {
    border: none;
    width: 22px;
}
QComboBox QAbstractItemView {
    background: #111c28;
    border: 1px solid #2a3d52;
    color: #dce8f4;
    outline: none;
    selection-background-color: #1b3a50;
    selection-color: #f1f9ff;
}
QCheckBox {
    color: #a9bbcf;
    font-size: 12px;
    spacing: 6px;
}
QCheckBox:disabled {
    color: #596b7e;
}
QCheckBox::indicator {
    background: #0b141e;
    border: 1px solid #3a4f64;
    border-radius: 3px;
    height: 13px;
    width: 13px;
}
QCheckBox::indicator:checked {
    background: #0ea5e9;
    border-color: #7dd3fc;
}
QCheckBox::indicator:disabled {
    background: #101923;
    border-color: #233240;
}
QCheckBox::indicator:checked:disabled {
    background: #155e75;
    border-color: #38bdf8;
}
QScrollArea {
    background: transparent;
    border: none;
}
QScrollArea > QWidget > QWidget {
    background: transparent;
}
QScrollBar:vertical {
    background: transparent;
    width: 8px;
    margin: 2px;
}
QScrollBar::handle:vertical {
    background: #2a3d52;
    border-radius: 4px;
    min-height: 30px;
}
QScrollBar::handle:vertical:hover {
    background: #3c5873;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0px;
}
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {
    background: transparent;
}
QStatusBar {
    background: #0b1118;
    border-top: 1px solid #172433;
    color: #8ca0b5;
    font-size: 11px;
}
QToolTip {
    background: #1c2a38;
    border: 1px solid #35506a;
    color: #e6eef7;
    padding: 4px 6px;
}
QMessageBox {
    background: #111a24;
}
QMessageBox QLabel {
    color: #dfe9f4;
}
"""
