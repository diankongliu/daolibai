"""遥测协议 v1 的纯 Python 编解码与流式解析。

协议权威定义见 ``docs/telemetry-protocol.md``。本模块**不依赖 Qt/PySerial**，
便于单元测试和在上位机之外复用。所有多字节字段均为小端（little-endian）。
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import struct
from typing import Iterable

# ---------------------------------------------------------------------------
# 协议常量
# ---------------------------------------------------------------------------
MAGIC = b"\xAA\x55"
PROTOCOL_VERSION = 1
PAYLOAD_SIZE = 32
HEADER_SIZE = 8
CRC_OFFSET = HEADER_SIZE + PAYLOAD_SIZE  # 40
FRAME_SIZE = CRC_OFFSET + 2  # 42

BAUD_RATE = 230400
NOMINAL_FRAME_RATE_HZ = 200.0
FRAME_PERIOD_MS = 5.0

# pid_state (protocol v1 §3.1)
PID_RUNNING = 1 << 0
PID_ANGLE_LOOP_UPDATED = 1 << 1
PID_POSITION_LOOP_UPDATED = 1 << 2
PID_ADC_SAMPLE_VALID = 1 << 3
PID_SAFETY_STOP_TRIGGERED = 1 << 4

# valid_mask (protocol v1 §3.2)
VALID_THETA = 1 << 0
VALID_THETA_DOT = 1 << 1
VALID_ALPHA = 1 << 2
VALID_ALPHA_DOT = 1 << 3
VALID_ALL = VALID_THETA | VALID_THETA_DOT | VALID_ALPHA | VALID_ALPHA_DOT

# status (protocol v1 §3.3)
STATUS_ALPHA_BLIND_LATCHED = 1 << 0
STATUS_ALPHA_JUMP_LATCHED = 1 << 1
STATUS_THETA_SPIKE = 1 << 2
STATUS_ADC_SAMPLE_INVALID = 1 << 3
STATUS_ALPHA_NOT_ARMED = 1 << 4
STATUS_ALPHA_ENVELOPE_LATCHED = 1 << 5

STATUS_LATCH_MASK = (
    STATUS_ALPHA_BLIND_LATCHED
    | STATUS_ALPHA_JUMP_LATCHED
    | STATUS_THETA_SPIKE
    | STATUS_ALPHA_ENVELOPE_LATCHED
)

PID_BITS: tuple[tuple[int, str], ...] = (
    (PID_RUNNING, "PID_RUNNING"),
    (PID_ANGLE_LOOP_UPDATED, "ANGLE_LOOP_UPDATED"),
    (PID_POSITION_LOOP_UPDATED, "POSITION_LOOP_UPDATED"),
    (PID_ADC_SAMPLE_VALID, "ADC_SAMPLE_VALID"),
    (PID_SAFETY_STOP_TRIGGERED, "SAFETY_STOP_TRIGGERED"),
)

VALID_BITS: tuple[tuple[int, str], ...] = (
    (VALID_THETA, "THETA"),
    (VALID_THETA_DOT, "THETA_DOT"),
    (VALID_ALPHA, "ALPHA"),
    (VALID_ALPHA_DOT, "ALPHA_DOT"),
)

STATUS_BITS: tuple[tuple[int, str], ...] = (
    (STATUS_ALPHA_BLIND_LATCHED, "ALPHA_BLIND_LATCHED"),
    (STATUS_ALPHA_JUMP_LATCHED, "ALPHA_JUMP_LATCHED"),
    (STATUS_THETA_SPIKE, "THETA_SPIKE"),
    (STATUS_ADC_SAMPLE_INVALID, "ADC_SAMPLE_INVALID"),
    (STATUS_ALPHA_NOT_ARMED, "ALPHA_NOT_ARMED"),
    (STATUS_ALPHA_ENVELOPE_LATCHED, "ALPHA_ENVELOPE_LATCHED"),
)

_PAYLOAD_STRUCT = struct.Struct("<IffffhHiBBBB")


class FrameFormatError(ValueError):
    """帧格式/CRC 不合法。``decode_frame`` 在拒绝一帧时抛出。"""


# ---------------------------------------------------------------------------
# 数据模型
# ---------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class TelemetryFrame:
    """一帧遥测的完整逻辑内容（含解析得到的线上原始字节与主机侧元数据）。

    ``raw`` 是进入解析器的 42 字节原始帧（模拟数据由编码产生）；``host_mono_ms`` /
    ``host_time_iso`` 由接收端填充，不进入线上协议。``lost_before`` / ``restart``
    是流式解析器对序号连续性的判断。
    """

    seq: int
    timestamp_ms: int
    theta: float
    theta_dot: float
    alpha: float
    alpha_dot: float
    pwm_applied: int
    adc_raw: int
    encoder_total: int
    pid_state: int
    valid_mask: int
    status: int
    reserved: int = 0
    raw: bytes = b""
    lost_before: int = 0
    restart: bool = False
    host_mono_ms: float = 0.0
    host_time_iso: str = ""

    # ---- 便捷属性（只读派生，不参与编码） ----
    @property
    def pid_running(self) -> bool:
        return bool(self.pid_state & PID_RUNNING)

    @property
    def angle_loop_updated(self) -> bool:
        return bool(self.pid_state & PID_ANGLE_LOOP_UPDATED)

    @property
    def position_loop_updated(self) -> bool:
        return bool(self.pid_state & PID_POSITION_LOOP_UPDATED)

    @property
    def adc_sample_valid(self) -> bool:
        return bool(self.pid_state & PID_ADC_SAMPLE_VALID)

    @property
    def safety_stop_triggered(self) -> bool:
        return bool(self.pid_state & PID_SAFETY_STOP_TRIGGERED)

    def channel_valid(self, bit: int) -> bool:
        return bool(self.valid_mask & bit)

    @property
    def theta_valid(self) -> bool:
        return self.channel_valid(VALID_THETA)

    @property
    def theta_dot_valid(self) -> bool:
        return self.channel_valid(VALID_THETA_DOT)

    @property
    def alpha_valid(self) -> bool:
        return self.channel_valid(VALID_ALPHA)

    @property
    def alpha_dot_valid(self) -> bool:
        return self.channel_valid(VALID_ALPHA_DOT)

    @property
    def all_state_valid(self) -> bool:
        return (self.valid_mask & VALID_ALL) == VALID_ALL

    @property
    def raw_hex(self) -> str:
        return self.raw.hex(" ").upper()


@dataclass
class ParserStats:
    """流式解析统计（可变，线程内更新；对外暴露时用 :meth:`snapshot` 复制）。"""

    frames_ok: int = 0
    crc_errors: int = 0
    format_errors: int = 0
    bytes_received: int = 0
    bytes_discarded: int = 0
    seq_gaps: int = 0
    lost_frames: int = 0
    restarts: int = 0

    @property
    def error_frames(self) -> int:
        return self.crc_errors + self.format_errors

    def snapshot(self) -> "ParserStats":
        return ParserStats(
            frames_ok=self.frames_ok,
            crc_errors=self.crc_errors,
            format_errors=self.format_errors,
            bytes_received=self.bytes_received,
            bytes_discarded=self.bytes_discarded,
            seq_gaps=self.seq_gaps,
            lost_frames=self.lost_frames,
            restarts=self.restarts,
        )


# ---------------------------------------------------------------------------
# CRC 与编解码
# ---------------------------------------------------------------------------
def crc16_ccitt_false(data: bytes | bytearray | memoryview) -> int:
    """CRC-16/CCITT-FALSE：poly=0x1021, init=0xFFFF, no reflect, xorout=0。

    ``crc16_ccitt_false(b"123456789") == 0x29B1``。
    """

    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _require_int(name: str, value: int, low: int, high: int) -> None:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be int, got {type(value).__name__}")
    if value < low or value > high:
        raise ValueError(f"{name}={value} out of range {low}..{high}")


def encode_frame(frame: TelemetryFrame) -> bytes:
    """把逻辑帧编码为协议 v1 的 42 字节线上帧（不发送，仅生成字节）。

    所有字段手动按小端序列化；不依赖 C 结构体布局。编码器校验语义范围
    （PWM −100..100、ADC 12 位、序号/时间戳 32 位等），解码器则保留原始位。
    """

    _require_int("seq", frame.seq, 0, 0xFFFFFFFF)
    _require_int("timestamp_ms", frame.timestamp_ms, 0, 0xFFFFFFFF)
    _require_int("pwm_applied", frame.pwm_applied, -100, 100)
    _require_int("adc_raw", frame.adc_raw, 0, 4095)
    _require_int("encoder_total", frame.encoder_total, -0x80000000, 0x7FFFFFFF)
    _require_int("pid_state", frame.pid_state, 0, 0xFF)
    _require_int("valid_mask", frame.valid_mask, 0, 0xFF)
    _require_int("status", frame.status, 0, 0xFF)
    _require_int("reserved", frame.reserved, 0, 0xFF)
    if frame.reserved != 0:
        raise ValueError("protocol v1 reserved byte must be 0")

    try:
        payload = _PAYLOAD_STRUCT.pack(
            frame.timestamp_ms,
            float(frame.theta),
            float(frame.theta_dot),
            float(frame.alpha),
            float(frame.alpha_dot),
            frame.pwm_applied,
            frame.adc_raw,
            frame.encoder_total,
            frame.pid_state,
            frame.valid_mask,
            frame.status,
            frame.reserved,
        )
    except (struct.error, OverflowError, TypeError) as exc:
        raise ValueError(f"cannot encode payload: {exc}") from exc

    body = bytes((PROTOCOL_VERSION, PAYLOAD_SIZE)) + struct.pack("<I", frame.seq) + payload
    crc = crc16_ccitt_false(body)
    wire = MAGIC + body + struct.pack("<H", crc)
    assert len(wire) == FRAME_SIZE
    return wire


def _decode_validated(wire: bytes | bytearray | memoryview) -> TelemetryFrame:
    """解码已通过魔数/版本/长度/CRC 检查的 42 字节帧；不做语义范围限制。"""

    raw = bytes(wire)
    seq = struct.unpack_from("<I", raw, 4)[0]
    (
        timestamp_ms,
        theta,
        theta_dot,
        alpha,
        alpha_dot,
        pwm_applied,
        adc_raw,
        encoder_total,
        pid_state,
        valid_mask,
        status,
        reserved,
    ) = _PAYLOAD_STRUCT.unpack_from(raw, HEADER_SIZE)
    return TelemetryFrame(
        seq=seq,
        timestamp_ms=timestamp_ms,
        theta=theta,
        theta_dot=theta_dot,
        alpha=alpha,
        alpha_dot=alpha_dot,
        pwm_applied=pwm_applied,
        adc_raw=adc_raw,
        encoder_total=encoder_total,
        pid_state=pid_state,
        valid_mask=valid_mask,
        status=status,
        reserved=reserved,
        raw=raw,
    )


def decode_frame(wire: bytes | bytearray | memoryview) -> TelemetryFrame:
    """校验并解码单帧；格式/CRC 错误抛 :class:`FrameFormatError`。

    本函数不检查序号连续性（流式解析器负责）；保留 reserved/保留位原值。
    """

    raw = bytes(wire)
    if len(raw) != FRAME_SIZE:
        raise FrameFormatError(f"frame length {len(raw)} != {FRAME_SIZE}")
    if raw[:2] != MAGIC:
        raise FrameFormatError("bad magic")
    if raw[2] != PROTOCOL_VERSION:
        raise FrameFormatError(f"unsupported version {raw[2]}")
    if raw[3] != PAYLOAD_SIZE:
        raise FrameFormatError(f"unexpected payload length {raw[3]}")
    expected = crc16_ccitt_false(raw[2:CRC_OFFSET])
    actual = struct.unpack_from("<H", raw, CRC_OFFSET)[0]
    if actual != expected:
        raise FrameFormatError(f"CRC mismatch: got 0x{actual:04X}, expected 0x{expected:04X}")
    return _decode_validated(raw)


# ---------------------------------------------------------------------------
# 流式解析器
# ---------------------------------------------------------------------------
class FrameParser:
    """增量字节流解析器：处理分片、粘包、噪声、损坏帧重同步与序号缺口。

    约束（见协议文档 §7）：
    - 在流中查找 ``AA 55``；非帧头字节计入 ``bytes_discarded``。
    - 找到候选帧头后若版本/长度不符，计 ``format_errors``，后移 1 字节继续搜索。
    - 收齐 42 字节后若 CRC 不符，计 ``crc_errors``，后移 1 字节继续搜索。
    - 成功帧按序号检测丢帧/回绕/源重启；序号连续时才推进基线。
    - ``feed`` 可接受任意分片；返回本次新解析出的帧列表。
    """

    def __init__(self) -> None:
        self._buffer = bytearray()
        self._prev_seq: int | None = None
        self.stats = ParserStats()

    def reset(self) -> None:
        """清空缓冲、序号基线与全部统计（连接/切换数据源时调用）。"""

        self._buffer.clear()
        self._prev_seq = None
        self.stats = ParserStats()

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)

    def _track_sequence(self, seq: int) -> tuple[int, bool]:
        prev = self._prev_seq
        lost_before = 0
        restart = False
        if prev is not None:
            diff = (seq - prev) & 0xFFFFFFFF
            if diff == 0 or diff >= 0x80000000:
                # 重复或序号回退：按源重启/重置处理，不误算成海量丢帧。
                self.stats.restarts += 1
                restart = True
            elif diff > 1:
                lost_before = diff - 1
                self.stats.seq_gaps += 1
                self.stats.lost_frames += lost_before
        self._prev_seq = seq
        return lost_before, restart

    def feed(
        self,
        data: bytes | bytearray | memoryview,
        *,
        host_mono_ms: float | None = None,
        host_time_iso: str | None = None,
    ) -> list[TelemetryFrame]:
        """喂入一段字节流，返回本次完整解析出的帧（按流中顺序）。"""

        if data:
            chunk = bytes(data)
            self.stats.bytes_received += len(chunk)
            self._buffer.extend(chunk)

        frames: list[TelemetryFrame] = []
        mono = 0.0 if host_mono_ms is None else float(host_mono_ms)
        iso = "" if host_time_iso is None else str(host_time_iso)

        while True:
            magic_index = self._buffer.find(MAGIC)
            if magic_index < 0:
                # 保留末尾单个 0xAA，等待下一分片补成 AA 55。
                keep = 1 if self._buffer.endswith(MAGIC[:1]) else 0
                drop = len(self._buffer) - keep
                if drop > 0:
                    del self._buffer[:drop]
                    self.stats.bytes_discarded += drop
                break

            if magic_index > 0:
                del self._buffer[:magic_index]
                self.stats.bytes_discarded += magic_index

            if len(self._buffer) < 4:
                break  # 版本/长度还没到齐

            version = self._buffer[2]
            payload_len = self._buffer[3]
            if version != PROTOCOL_VERSION or payload_len != PAYLOAD_SIZE:
                self.stats.format_errors += 1
                del self._buffer[:1]  # 从候选头后移 1 字节重新同步
                continue

            if len(self._buffer) < FRAME_SIZE:
                break  # 等待剩余帧体

            candidate = bytes(self._buffer[:FRAME_SIZE])
            expected = crc16_ccitt_false(candidate[2:CRC_OFFSET])
            actual = struct.unpack_from("<H", candidate, CRC_OFFSET)[0]
            if actual != expected:
                self.stats.crc_errors += 1
                del self._buffer[:1]  # 只前进 1 字节，避免吞掉后续真帧
                continue

            del self._buffer[:FRAME_SIZE]
            decoded = _decode_validated(candidate)
            lost_before, restart = self._track_sequence(decoded.seq)
            self.stats.frames_ok += 1
            frames.append(
                replace(
                    decoded,
                    lost_before=lost_before,
                    restart=restart,
                    host_mono_ms=mono,
                    host_time_iso=iso,
                )
            )

        return frames


# ---------------------------------------------------------------------------
# 标志解码辅助
# ---------------------------------------------------------------------------
def flag_names(value: int, bits: Iterable[tuple[int, str]]) -> list[str]:
    return [name for mask, name in bits if value & mask]


def format_flags(value: int, bits: Iterable[tuple[int, str]], sep: str = "|") -> str:
    return sep.join(flag_names(value, bits))


def status_flag_names(status: int) -> list[str]:
    return flag_names(status, STATUS_BITS)


def format_status_flags(status: int) -> str:
    """CSV/日志用状态标志字符串；无标志为空字符串，标志按位从低到高、用 ``|`` 连接。"""

    return format_flags(status, STATUS_BITS)


def unknown_bits(value: int, bits: Iterable[tuple[int, str]]) -> int:
    known = 0
    for mask, _ in bits:
        known |= mask
    return value & (~known & 0xFF)
