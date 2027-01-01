"""命令行入口：``python -m identification``。"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections.abc import Sequence
from pathlib import Path

from . import __version__
from .constants import (
    MODEL_FULL,
    MODEL_NAMES,
    STATE_ORDER,
)
from .pipeline import run_identification


def _configure_console_streams() -> None:
    """在 Windows 上尽量让中文输出与当前控制台/管道编码一致。

    当前 PowerShell（UTF-8 代码页）或非交互管道下，Python 默认可能仍使用
    GBK 的 stdout 编码；此时显式切到 UTF-8，避免中文日志乱码。若控制台
    代码页本身是 GBK/936 的交互终端，则保持 Python 默认编码。
    """

    for stream in (sys.stdout, sys.stderr):
        if not hasattr(stream, "reconfigure"):
            continue
        try:
            if os.name == "nt":
                import ctypes

                code_page = int(ctypes.windll.kernel32.GetConsoleOutputCP())
                if code_page == 65001 or not stream.isatty():
                    stream.reconfigure(encoding="utf-8", errors="replace")
            elif not stream.isatty():
                stream.reconfigure(encoding="utf-8", errors="replace")
        except (AttributeError, OSError, ValueError):
            # 输出编码只是展示问题，不应影响辨识主流程。
            pass


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m identification",
        description=(
            "旋转式倒立摆第一版线性状态空间系统辨识（离线、只读输入；"
            "不修改固件/PID/上位机，不进行强化学习）。"
        ),
    )
    parser.add_argument(
        "--input",
        nargs="+",
        default=["data/raw/PID_balance_01.csv"],
        metavar="CSV",
        help=(
            "一个或多个实验 CSV 路径；每个文件内部按时间顺序独立划分 "
            "70/15/15。默认 data/raw/PID_balance_01.csv。"
        ),
    )
    parser.add_argument(
        "--output-dir",
        default="results/identification",
        metavar="DIR",
        help="输出目录（默认 results/identification）。",
    )
    parser.add_argument(
        "--version",
        action="version",
        version=f"identification {__version__}",
    )
    return parser


def _print_summary(result: dict) -> None:
    print("辨识完成：初步候选模型，尚未通过独立实物实验验证。")
    print(
        f"数据：原始 {result['raw_rows']} 行，过滤后 {result['usable_rows']} 行，"
        f"剔除 {result['rejected_rows']} 行。"
    )
    print(
        "单步转移："
        + "，".join(
            f"{name} {result['split_counts'][name]['n_transitions']}"
            for name in ("fit", "validation", "test")
        )
    )
    print()
    print("Ad =")
    print(json.dumps(result["Ad"], ensure_ascii=False, indent=2))
    print("Bd =")
    print(json.dumps(result["Bd"], ensure_ascii=False, indent=2))
    print("c =")
    print(json.dumps(result["c"], ensure_ascii=False, indent=2))
    print()
    print("留出测试集单步 RMSE（持久性 / 无 PWM / 完整）：")
    for state in STATE_ORDER:
        values = [
            result["single_step_test"][name][state]["rmse"] for name in MODEL_NAMES
        ]
        print(
            f"  {state:10s} "
            + " / ".join(f"{value:.6g}" for value in values)
        )
    print()
    print("留出测试集多步 RMSE（完整模型；各状态）：")
    for horizon, models in result["multi_step_test"].items():
        print(
            f"  {horizon} 步："
            + "，".join(
                f"{state}={models[MODEL_FULL][state]['rmse']:.6g}"
                for state in STATE_ORDER
            )
        )
    print()
    print(f"结果目录：{Path(result['output_dir']).resolve()}")
    for path in result["output_files"]:
        print(f"  - {path}")


def main(argv: Sequence[str] | None = None) -> int:
    _configure_console_streams()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        result = run_identification(args.input, args.output_dir)
    except Exception as exc:  # noqa: BLE001 - CLI 统一转为友好错误与退出码
        print(f"错误：{exc}", file=sys.stderr)
        return 2
    _print_summary(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
