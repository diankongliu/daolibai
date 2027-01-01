"""旋转式倒立摆第一版线性状态空间系统辨识。

本包只做离线数据处理、系统辨识、验证与报告生成，不包含：
- STM32 固件修改或烧录；
- PID 参数/控制逻辑修改；
- 现有上位机功能修改；
- 强化学习训练或实物控制功能。

权威使用方法见同目录 ``README.md``，本次结果见
``results/identification/report.md``。
"""

from __future__ import annotations

__version__ = "1.0.0"

