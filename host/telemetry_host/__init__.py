"""倒立摆 STM32 遥测上位机（第三阶段）。

纯协议/记录层在 ``telemetry_host.protocol`` / ``simulator`` / ``recorder`` / ``store``，
不依赖 Qt；Qt 接收线程与界面在 ``worker`` / ``ui``。协议权威文档：
仓库根目录 ``docs/telemetry-protocol.md``。
"""

__version__ = "1.0.0"
