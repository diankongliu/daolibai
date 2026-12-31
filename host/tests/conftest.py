"""pytest 路径配置：允许从仓库根目录运行 `pytest host/tests`。"""

from __future__ import annotations

from pathlib import Path
import sys

_HOST_DIR = Path(__file__).resolve().parents[1]
if str(_HOST_DIR) not in sys.path:
    sys.path.insert(0, str(_HOST_DIR))
