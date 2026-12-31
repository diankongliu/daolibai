#!/usr/bin/env python3
"""倒立摆遥测上位机入口。

从仓库根目录运行：
    python host/main.py
    python host/main.py --sim            # 启动后自动连接内置模拟源，便于演示
    python host/main.py --sim --sim-faults
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

# 允许从仓库根目录 `python host/main.py` 运行，也允许在 host/ 内直接运行。
_HOST_DIR = Path(__file__).resolve().parent
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except (AttributeError, OSError):
    pass

from PySide6.QtGui import QFont  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from telemetry_host import __version__  # noqa: E402
from telemetry_host.theme import APP_STYLE  # noqa: E402
from telemetry_host.ui import MainWindow  # noqa: E402


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="倒立摆 STM32 遥测上位机（PySide6 + PyQtGraph + PySerial）——只读监测与 CSV 记录"
    )
    parser.add_argument("--version", action="version", version=f"telemetry-host {__version__}")
    parser.add_argument(
        "--sim",
        action="store_true",
        help="启动后自动连接内置 200Hz 模拟数据源（无需 STM32）",
    )
    parser.add_argument(
        "--sim-faults",
        action="store_true",
        help="与 --sim 合用：启用模拟故障注入（CRC 错误、丢帧、格式错误、盲区锁存）",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)

    app = QApplication(sys.argv[:1])
    app.setApplicationName("倒立摆遥测监测台")
    app.setOrganizationName("daolibai")
    app.setApplicationVersion(__version__)
    app.setStyle("Fusion")
    app.setFont(QFont("Microsoft YaHei UI", 9))
    app.setStyleSheet(APP_STYLE)

    window = MainWindow()
    window.show()
    if args.sim:
        window.connect_source("sim", inject_faults=bool(args.sim_faults))
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
