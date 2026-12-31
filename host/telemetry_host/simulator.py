"""内置 200Hz 倒立摆遥测模拟源。

设计目标：**不连接 STM32 时也能调试界面和协议解析**。
模拟器只产生逻辑帧，随后走与真实下位机相同的 ``encode_frame()`` 编码成 42 字节
线上帧；接收线程再把字节流交给同一个 ``FrameParser``。因此模拟模式同时检验：
编码 → 字节流 → 流式解析 → 界面/记录 的完整链路，而不是绕过协议直接喂对象。

可选的故障注入默认关闭；启用后会周期性生成 CRC 错误帧、丢帧、格式错误前缀和
摆杆盲区锁存帧，用于演示错误统计、序号缺口、无效数据/异常位与 CSV 的 ``nan`` 标记。
"""

from __future__ import annotations

import math
import time

from .protocol import (
    NOMINAL_FRAME_RATE_HZ,
    PID_ADC_SAMPLE_VALID,
    PID_ANGLE_LOOP_UPDATED,
    PID_POSITION_LOOP_UPDATED,
    PID_RUNNING,
    STATUS_ALPHA_BLIND_LATCHED,
    TelemetryFrame,
    VALID_ALPHA,
    VALID_ALPHA_DOT,
    VALID_ALL,
    encode_frame,
)

SIM_CENTER_ANGLE = 2010.0
SIM_ALPHA_COUNTS_PER_RAD = 704.6
SIM_ENCODER_COUNTS_PER_REV = 408.0

# 故障注入节奏（以“名义帧序号” 1,2,3,... 计；即使帧被丢弃/损坏，序号仍消耗）。
FAULT_DROP_EVERY = 47
FAULT_CRC_ERROR_EVERY = 31
FAULT_FORMAT_ERROR_EVERY = 59
FAULT_ALPHA_CYCLE = 200
FAULT_ALPHA_START = 150
FAULT_ALPHA_END = 169  # 含端点，共 20 帧（100ms，便于 30Hz UI 捕获并演示异常状态）


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


class Simulator:
    """确定性倒立摆数据模拟器（每次调用 :meth:`next_wire` 推进一个 5ms 名义帧）。"""

    def __init__(self, *, inject_faults: bool = False, seed: int | None = None) -> None:
        # seed 预留给后续噪声模型；当前信号完全由解析式生成，保证测试可重复。
        self.inject_faults = bool(inject_faults)
        self.seed = seed
        self._frame_no = 0

    @property
    def frame_no(self) -> int:
        """已生成的名义帧数（调用 next_wire 后递增）。"""

        return self._frame_no

    def reset(self) -> None:
        self._frame_no = 0

    def signal_values(self, t: float) -> tuple[float, float, float, float, int]:
        """给定模拟时间 t（秒），返回 (theta, theta_dot, alpha, alpha_dot, pwm)。"""

        w1 = 2.0 * math.pi * 0.22
        w2 = 2.0 * math.pi * 0.61
        w3 = 2.0 * math.pi * 0.37
        w4 = 2.0 * math.pi * 0.93
        theta = 0.18 * math.sin(w1 * t) + 0.04 * math.sin(w2 * t + 0.3)
        theta_dot = 0.18 * w1 * math.cos(w1 * t) + 0.04 * w2 * math.cos(w2 * t + 0.3)
        alpha = 0.06 * math.sin(w3 * t + 0.4) + 0.018 * math.sin(w4 * t + 1.1)
        alpha_dot = 0.06 * w3 * math.cos(w3 * t + 0.4) + 0.018 * w4 * math.cos(w4 * t + 1.1)
        # 一个简化的 PD 控制量：符号/趋势与“把摆杆拉回竖直”一致，仅用于演示。
        raw_pwm = -(
            500.0 * alpha
            + 35.0 * alpha_dot
            + 150.0 * theta
            + 15.0 * theta_dot
        ) + 8.0 * math.sin(2.0 * math.pi * 0.13 * t)
        pwm = int(round(_clamp(raw_pwm, -100.0, 100.0)))
        return theta, theta_dot, alpha, alpha_dot, pwm

    def _make_frame(self, frame_no: int) -> TelemetryFrame:
        t = frame_no * (1.0 / NOMINAL_FRAME_RATE_HZ)
        theta, theta_dot, alpha, alpha_dot, pwm = self.signal_values(t)
        adc_raw = int(round(_clamp(SIM_CENTER_ANGLE + alpha * SIM_ALPHA_COUNTS_PER_RAD, 0.0, 4095.0)))
        encoder_total = int(round(theta * SIM_ENCODER_COUNTS_PER_REV / (2.0 * math.pi)))

        pid_state = PID_RUNNING | PID_ANGLE_LOOP_UPDATED | PID_ADC_SAMPLE_VALID
        if frame_no % 10 == 0:
            # 50ms 位置外环与 5ms 遥测同相时，每 10 帧对应一次；角度内环在每帧都执行。
            pid_state |= PID_POSITION_LOOP_UPDATED

        valid_mask = VALID_ALL
        status = 0
        if self.inject_faults and (
            (frame_no % FAULT_ALPHA_CYCLE) >= FAULT_ALPHA_START
            and (frame_no % FAULT_ALPHA_CYCLE) <= FAULT_ALPHA_END
        ):
            # 仅用于界面/CSV 故障演练：无效 alpha 字段仍保留“陈旧”数值，由 valid/status
            # 标记为无效；真实固件锁存后必须受控复位，模拟源在演练窗口后自动恢复。
            valid_mask &= ~(VALID_ALPHA | VALID_ALPHA_DOT)
            status |= STATUS_ALPHA_BLIND_LATCHED

        return TelemetryFrame(
            seq=frame_no,
            timestamp_ms=frame_no * 5,
            theta=theta,
            theta_dot=theta_dot,
            alpha=alpha,
            alpha_dot=alpha_dot,
            pwm_applied=pwm,
            adc_raw=adc_raw,
            encoder_total=encoder_total,
            pid_state=pid_state,
            valid_mask=valid_mask,
            status=status,
            reserved=0,
        )

    def next_wire(self) -> bytes:
        """推进一个名义帧并返回应写入“串口”的字节。

        正常帧返回 42 字节；故障注入下可能返回：
        - ``b""``：该帧被丢弃（序号/时间戳仍消耗，下一帧产生缺口）；
        - 42 字节但 CRC 被破坏：解析器计 CRC 错误并随后检测到 1 帧丢失；
        - 4 字节伪帧头 + 42 字节真帧：解析器计格式错误后重同步成功；
        - 合法帧但 valid_mask/status 表示摆杆盲区锁存。
        """

        self._frame_no += 1
        n = self._frame_no
        frame = self._make_frame(n)
        wire = encode_frame(frame)

        if not self.inject_faults:
            return wire

        if n % FAULT_DROP_EVERY == 0:
            return b""

        if n % FAULT_CRC_ERROR_EVERY == 0:
            corrupted = bytearray(wire)
            corrupted[18] ^= 0x01  # 破坏 alpha 区域一位，不重算 CRC
            return bytes(corrupted)

        if n % FAULT_FORMAT_ERROR_EVERY == 0:
            # 伪帧头：version=2、payload_len=32；解析器应计格式错误并后移 1 字节重同步。
            return b"\xAA\x55\x02\x20" + wire

        return wire


class Pacer:
    """200Hz 节拍器：按单调时钟稳定输出节拍，避免累积漂移。"""

    def __init__(self, rate_hz: float = NOMINAL_FRAME_RATE_HZ) -> None:
        self.period = 1.0 / float(rate_hz)
        self._next = 0.0

    def reset(self, now: float | None = None) -> None:
        self._next = (time.monotonic() if now is None else now) + self.period

    def wait(self, stop_event, now: float | None = None) -> bool:
        """等到下一节拍；返回 False 表示等待期间收到停止请求。"""

        now = time.monotonic() if now is None else now
        delay = self._next - now
        if delay > 0.0:
            if stop_event.wait(delay):
                return False
        now = time.monotonic()
        self._next += self.period
        if now - self._next > 0.1:
            # 线程长时间被挂起后不要“补发”一串帧；从当前时刻重新对齐。
            self._next = now + self.period
        return not stop_event.is_set()
