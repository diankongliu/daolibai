"""协议 v1 编解码、CRC、流式解析、序号缺口与统计单元测试（不依赖 Qt/串口）。"""

from __future__ import annotations

import math
import random
import struct

import pytest

from telemetry_host.protocol import (
    CRC_OFFSET,
    FRAME_SIZE,
    MAGIC,
    PAYLOAD_SIZE,
    PID_ADC_SAMPLE_VALID,
    PID_RUNNING,
    PROTOCOL_VERSION,
    STATUS_ALPHA_BLIND_LATCHED,
    STATUS_ALPHA_ENVELOPE_LATCHED,
    STATUS_BITS,
    VALID_ALL,
    FrameFormatError,
    FrameParser,
    ParserStats,
    TelemetryFrame,
    crc16_ccitt_false,
    decode_frame,
    encode_frame,
    format_status_flags,
    status_flag_names,
    unknown_bits,
)

FRAME_HEX = (
    "AA 55 01 20 01 00 00 00 05 00 00 00 00 00 00 3E "
    "00 00 00 BF 00 00 00 3D 00 00 80 BE BF FF F0 07 "
    "66 00 00 00 0B 0F 00 00 8E 4D"
)


def golden_frame(**overrides) -> TelemetryFrame:
    values = dict(
        seq=1,
        timestamp_ms=5,
        theta=0.125,
        theta_dot=-0.5,
        alpha=0.03125,
        alpha_dot=-0.25,
        pwm_applied=-65,
        adc_raw=2032,
        encoder_total=102,
        pid_state=0x0B,
        valid_mask=0x0F,
        status=0x00,
        reserved=0,
    )
    values.update(overrides)
    return TelemetryFrame(**values)


def make_wire(seq: int, timestamp_ms: int | None = None, **overrides) -> bytes:
    if timestamp_ms is None:
        timestamp_ms = 5 * seq
    return encode_frame(
        TelemetryFrame(
            seq=seq,
            timestamp_ms=timestamp_ms,
            theta=0.1,
            theta_dot=-0.2,
            alpha=0.03,
            alpha_dot=0.04,
            pwm_applied=12,
            adc_raw=2031,
            encoder_total=seq % 1000,
            pid_state=PID_RUNNING | PID_ADC_SAMPLE_VALID,
            valid_mask=VALID_ALL,
            status=0,
            reserved=0,
            **overrides,
        )
    )


def crc_of(body: bytes) -> bytes:
    return struct.pack("<H", crc16_ccitt_false(body))


# ---------------------------------------------------------------------------
# CRC 与编码
# ---------------------------------------------------------------------------
def test_crc16_known_vectors() -> None:
    assert crc16_ccitt_false(b"123456789") == 0x29B1
    assert crc16_ccitt_false(b"") == 0xFFFF
    body = bytes.fromhex(
        "01 20 01 00 00 00 05 00 00 00 00 00 00 3E 00 00 00 BF "
        "00 00 00 3D 00 00 80 BE BF FF F0 07 66 00 00 00 0B 0F 00 00"
    )
    assert len(body) == 38
    assert crc16_ccitt_false(body) == 0x4D8E
    assert crc16_ccitt_false(bytearray(body)) == 0x4D8E
    assert crc16_ccitt_false(memoryview(body)) == 0x4D8E


def test_golden_vector_encode_decode() -> None:
    wire = encode_frame(golden_frame())
    expected = bytes.fromhex(FRAME_HEX)
    assert len(wire) == FRAME_SIZE == 42
    assert wire == expected
    assert wire[:2] == MAGIC == b"\xAA\x55"
    assert wire[2] == PROTOCOL_VERSION == 1
    assert wire[3] == PAYLOAD_SIZE == 32
    assert struct.unpack_from("<I", wire, 4)[0] == 1
    assert struct.unpack_from("<H", wire, CRC_OFFSET)[0] == 0x4D8E
    assert crc16_ccitt_false(wire[2:CRC_OFFSET]) == 0x4D8E

    frame = decode_frame(wire)
    assert frame.seq == 1
    assert frame.timestamp_ms == 5
    assert frame.theta == 0.125
    assert frame.theta_dot == -0.5
    assert frame.alpha == 0.03125
    assert frame.alpha_dot == -0.25
    assert frame.pwm_applied == -65
    assert frame.adc_raw == 2032
    assert frame.encoder_total == 102
    assert frame.pid_state == 0x0B
    assert frame.valid_mask == 0x0F
    assert frame.status == 0
    assert frame.reserved == 0
    assert frame.raw == expected
    assert frame.raw_hex == FRAME_HEX
    assert frame.lost_before == 0 and frame.restart is False
    assert frame.host_mono_ms == 0.0 and frame.host_time_iso == ""


def test_decode_rejects_malformed_frames() -> None:
    wire = bytearray(encode_frame(golden_frame()))
    with pytest.raises(FrameFormatError, match="length"):
        decode_frame(wire[:-1])
    with pytest.raises(FrameFormatError, match="length"):
        decode_frame(wire + b"\x00")
    bad = bytearray(wire)
    bad[0] = 0
    with pytest.raises(FrameFormatError, match="magic"):
        decode_frame(bad)
    bad = bytearray(wire)
    bad[2] = 2
    with pytest.raises(FrameFormatError, match="version"):
        decode_frame(bad)
    bad = bytearray(wire)
    bad[3] = 31
    with pytest.raises(FrameFormatError, match="payload"):
        decode_frame(bad)
    bad = bytearray(wire)
    bad[18] ^= 0x01
    with pytest.raises(FrameFormatError, match="CRC"):
        decode_frame(bad)
    bad = bytearray(wire)
    bad[40] ^= 0x01
    with pytest.raises(FrameFormatError, match="CRC"):
        decode_frame(bad)


def test_encode_validation() -> None:
    for kwargs in (
        {"seq": -1},
        {"seq": 0x1_0000_0000},
        {"timestamp_ms": -1},
        {"pwm_applied": 101},
        {"pwm_applied": -101},
        {"adc_raw": 4096},
        {"adc_raw": -1},
        {"encoder_total": 0x8000_0000},
        {"pid_state": 256},
        {"valid_mask": -1},
        {"status": 256},
        {"reserved": 1},
    ):
        with pytest.raises(ValueError):
            encode_frame(golden_frame(**kwargs))


def test_roundtrip_extreme_values_and_float32() -> None:
    floats = [-0.0, 0.0, 1.0e-30, 1.0e30, -123.456, 3.1415927410125732]
    for theta, theta_dot, alpha, alpha_dot in zip(
        floats, reversed(floats), floats[1:] + floats[:1], floats[2:] + floats[:2]
    ):
        frame = TelemetryFrame(
            seq=0xFFFFFFFF,
            timestamp_ms=0xFFFFFFFF,
            theta=theta,
            theta_dot=theta_dot,
            alpha=alpha,
            alpha_dot=alpha_dot,
            pwm_applied=-100,
            adc_raw=4095,
            encoder_total=-2147483648,
            pid_state=0xFF,
            valid_mask=0xFF,
            status=0xFF,
            reserved=0,
        )
        decoded = decode_frame(encode_frame(frame))
        for attr in ("theta", "theta_dot", "alpha", "alpha_dot"):
            expected = struct.unpack("<f", struct.pack("<f", getattr(frame, attr)))[0]
            actual = getattr(decoded, attr)
            if expected == 0.0:
                assert actual == 0.0 and math.copysign(1.0, actual) == math.copysign(1.0, expected)
            else:
                assert actual == expected
        assert decoded.seq == 0xFFFFFFFF
        assert decoded.timestamp_ms == 0xFFFFFFFF
        assert decoded.pwm_applied == -100
        assert decoded.adc_raw == 4095
        assert decoded.encoder_total == -2147483648
        assert decoded.pid_state == 0xFF
        assert decoded.valid_mask == 0xFF
        assert decoded.status == 0xFF

    # 正/负边界 PWM 与 NaN 位模式（合法帧体可携带任何 float 位模式；no crash）。
    for pwm in (-100, 0, 100):
        decoded = decode_frame(encode_frame(golden_frame(pwm_applied=pwm)))
        assert decoded.pwm_applied == pwm
    nan_wire = bytearray(encode_frame(golden_frame()))
    nan_wire[12:16] = struct.pack("<f", float("nan"))
    nan_wire[-2:] = crc_of(nan_wire[2:CRC_OFFSET])
    assert math.isnan(decode_frame(nan_wire).theta)


def test_reserved_byte_and_unknown_bits_preserved_by_decoder() -> None:
    wire = bytearray(encode_frame(golden_frame(pid_state=0xFF, valid_mask=0xFF, status=0xFF)))
    wire[39] = 0x5A  # reserved 非零
    wire[-2:] = crc_of(wire[2:CRC_OFFSET])
    frame = decode_frame(wire)
    assert frame.reserved == 0x5A
    assert frame.pid_state == 0xFF
    assert frame.valid_mask == 0xFF
    assert frame.status == 0xFF
    # 编码器自身仍强制 v1 reserved=0
    with pytest.raises(ValueError):
        encode_frame(golden_frame(reserved=1))


def test_random_roundtrip() -> None:
    rng = random.Random(20261231)
    for seq in range(1, 101):
        frame = TelemetryFrame(
            seq=seq,
            timestamp_ms=5 * seq,
            theta=rng.uniform(-12, 12),
            theta_dot=rng.uniform(-8, 8),
            alpha=rng.uniform(-3, 3),
            alpha_dot=rng.uniform(-10, 10),
            pwm_applied=rng.randint(-100, 100),
            adc_raw=rng.randint(0, 4095),
            encoder_total=rng.randint(-1_000_000, 1_000_000),
            pid_state=rng.randint(0, 255),
            valid_mask=rng.randint(0, 255),
            status=rng.randint(0, 255),
            reserved=0,
        )
        wire = encode_frame(frame)
        assert len(wire) == 42
        decoded = decode_frame(wire)
        assert decoded.seq == seq
        assert decoded.timestamp_ms == 5 * seq
        assert decoded.pwm_applied == frame.pwm_applied
        assert decoded.adc_raw == frame.adc_raw
        assert decoded.encoder_total == frame.encoder_total
        assert decoded.pid_state == frame.pid_state
        assert decoded.valid_mask == frame.valid_mask
        assert decoded.status == frame.status
        for attr in ("theta", "theta_dot", "alpha", "alpha_dot"):
            expected = struct.unpack("<f", struct.pack("<f", getattr(frame, attr)))[0]
            assert getattr(decoded, attr) == expected


# ---------------------------------------------------------------------------
# 流式解析
# ---------------------------------------------------------------------------
def test_feed_byte_by_byte_with_host_metadata() -> None:
    parser = FrameParser()
    wires = [make_wire(1), make_wire(2), make_wire(3)]
    frames: list[TelemetryFrame] = []
    for index, byte in enumerate(b"".join(wires)):
        frames.extend(
            parser.feed(bytes([byte]), host_mono_ms=1000.0 + index * 5.0, host_time_iso=f"t{index}")
        )
    assert [f.seq for f in frames] == [1, 2, 3]
    assert [f.lost_before for f in frames] == [0, 0, 0]
    assert [f.restart for f in frames] == [False, False, False]
    # 元数据取自“最后一字节到达”的那次 feed。
    assert frames[0].host_time_iso == f"t{FRAME_SIZE - 1}"
    assert frames[0].host_mono_ms == 1000.0 + (FRAME_SIZE - 1) * 5.0
    assert frames[1].host_time_iso == f"t{2 * FRAME_SIZE - 1}"
    assert frames[1].host_mono_ms == 1000.0 + (2 * FRAME_SIZE - 1) * 5.0
    assert all(f.raw == w for f, w in zip(frames, wires))
    stats = parser.stats
    assert stats.frames_ok == 3
    assert stats.crc_errors == 0
    assert stats.format_errors == 0
    assert stats.bytes_received == 126
    assert stats.bytes_discarded == 0
    assert stats.seq_gaps == 0 and stats.lost_frames == 0 and stats.restarts == 0
    assert parser.buffered_bytes == 0


def test_split_magic_across_chunks() -> None:
    parser = FrameParser()
    wire = make_wire(1)
    frames: list[TelemetryFrame] = []
    frames.extend(parser.feed(b"\x00\x00\xAA"))
    assert frames == []
    assert parser.buffered_bytes == 1  # 保留末尾单个 AA，等待下一分片
    assert parser.stats.bytes_discarded == 2
    frames.extend(parser.feed(b"\x55" + wire[2:20]))
    assert frames == []
    frames.extend(parser.feed(wire[20:]))
    assert [f.seq for f in frames] == [1]
    assert parser.stats.bytes_discarded == 2
    assert parser.stats.crc_errors == 0 and parser.stats.format_errors == 0


def test_multiple_frames_in_one_chunk_and_leading_noise() -> None:
    parser = FrameParser()
    frames = parser.feed(b"\x00\x11\x22" + make_wire(1) + make_wire(2))
    assert [f.seq for f in frames] == [1, 2]
    assert frames[0].lost_before == 0
    assert parser.stats.bytes_discarded == 3
    assert parser.stats.frames_ok == 2
    # 末尾残留 1 字节噪声（非 AA）应被丢弃。
    parser.feed(b"\xFF")
    assert parser.stats.bytes_discarded == 4
    assert parser.buffered_bytes == 0


def test_crc_error_counts_frame_and_resyncs_to_later_valid_frame() -> None:
    parser = FrameParser()
    good1 = make_wire(1)
    bad2 = bytearray(make_wire(2))
    bad2[18] ^= 0x01
    good3 = make_wire(3)
    frames = parser.feed(good1 + bytes(bad2) + good3)
    assert [f.seq for f in frames] == [1, 3]
    assert frames[1].lost_before == 1
    assert frames[1].restart is False
    assert parser.stats.frames_ok == 2
    assert parser.stats.crc_errors == 1
    assert parser.stats.format_errors == 0
    assert parser.stats.lost_frames == 1
    assert parser.stats.seq_gaps == 1
    assert parser.stats.bytes_discarded > 0
    assert parser.stats.error_frames == 1
    assert parser.buffered_bytes == 0


def test_crc_error_does_not_swallow_next_frame_when_payload_has_magic() -> None:
    # 构造一个 payload 内恰好出现 AA 55、且 CRC 被破坏的帧；解析器后移 1 字节后
    # 必须仍能重新同步到后续真帧。
    parser = FrameParser()
    embedded = bytearray(make_wire(1))
    embedded[12:14] = b"\xAA\x55"
    embedded[18] ^= 0x01
    later = make_wire(2)
    frames = parser.feed(bytes(embedded) + later)
    assert [f.seq for f in frames] == [2]
    assert parser.stats.crc_errors >= 1
    assert frames[0].lost_before == 0  # 首个成功解析帧建立基线


def test_format_errors_and_resync() -> None:
    parser = FrameParser()
    wire = make_wire(1)
    # 伪帧头 version=2；随后真实帧；再伪长度头；再真实帧。
    data = b"\xAA\x55\x02\x20\x00\x01\x02" + wire + b"\xAA\x55\x01\x1F\x03" + make_wire(2)
    frames = parser.feed(data)
    assert [f.seq for f in frames] == [1, 2]
    assert parser.stats.frames_ok == 2
    assert parser.stats.format_errors == 2
    assert parser.stats.crc_errors == 0
    assert parser.stats.bytes_discarded > 0
    assert parser.buffered_bytes == 0


def test_truncated_frame_followed_by_good_frame_and_tail_buffering() -> None:
    parser = FrameParser()
    good1 = make_wire(1)
    partial = good1[:20]
    frames = parser.feed(partial)
    assert frames == []
    assert parser.buffered_bytes == 20
    assert parser.stats.crc_errors == 0

    good2 = make_wire(2)
    frames = parser.feed(good2)
    # 前 20 字节残帧 + 后续帧构成一个 42B 候选，CRC 失败后重新同步到帧 2。
    assert [f.seq for f in frames] == [2]
    assert parser.stats.crc_errors == 1
    assert parser.stats.frames_ok == 1
    assert parser.buffered_bytes == 0

    # 单独截断的尾部：等待更多字节；一次 reset 清空，不计错误（由上层决定断开时忽略）。
    parser.reset()
    assert parser.feed(good1[:17]) == []
    assert parser.buffered_bytes == 17
    parser.reset()
    assert parser.buffered_bytes == 0
    assert parser.stats.frames_ok == 0


def test_sequence_gap_wrap_and_restart_semantics() -> None:
    parser = FrameParser()
    seqs = [10, 11, 15, 0xFFFFFFFE, 0xFFFFFFFF, 0, 1, 0, 1, 2, 2, 3]
    frames = parser.feed(b"".join(make_wire(seq, timestamp_ms=(seq * 5) & 0xFFFFFFFF) for seq in seqs))
    assert [f.seq for f in frames] == seqs
    assert [f.lost_before for f in frames] == [0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    assert [f.restart for f in frames] == [False, False, False, True, False, False, False, True, False, False, True, False]
    assert parser.stats.frames_ok == len(seqs)
    assert parser.stats.seq_gaps == 1
    assert parser.stats.lost_frames == 3
    assert parser.stats.restarts == 3
    assert parser.stats.crc_errors == 0 and parser.stats.format_errors == 0


def test_consecutive_and_large_gaps() -> None:
    parser = FrameParser()
    frames = parser.feed(b"".join(make_wire(seq) for seq in (1, 5, 8, 100)))
    assert [(f.seq, f.lost_before) for f in frames] == [(1, 0), (5, 3), (8, 2), (100, 91)]
    assert parser.stats.seq_gaps == 3
    assert parser.stats.lost_frames == 96
    assert parser.stats.restarts == 0


def test_reset_clears_sequence_baseline_and_stats() -> None:
    parser = FrameParser()
    parser.feed(make_wire(1) + make_wire(5))
    assert parser.stats.lost_frames == 3
    parser.reset()
    assert parser.stats == ParserStats()
    assert parser.buffered_bytes == 0
    frames = parser.feed(make_wire(1))
    assert len(frames) == 1 and frames[0].lost_before == 0 and frames[0].restart is False
    assert parser.stats.restarts == 0 and parser.stats.lost_frames == 0


def test_noise_only_and_buffer_remains_bounded() -> None:
    parser = FrameParser()
    assert parser.feed(bytes(range(100))) == []
    assert parser.stats.bytes_discarded == 100
    assert parser.buffered_bytes == 0

    # 持续喂入“伪帧头 + 不足/错误内容”，解析器不能无限缓存。
    pattern = b"\xAA\x55\x01\x20" + bytes(range(38))
    for _ in range(20):
        parser.feed(pattern)
        assert parser.buffered_bytes <= 41
    assert parser.stats.crc_errors > 0


def test_stats_snapshot_is_independent() -> None:
    stats = ParserStats(frames_ok=3, crc_errors=2, format_errors=1, lost_frames=4, restarts=1)
    copy = stats.snapshot()
    stats.frames_ok = 99
    assert copy.frames_ok == 3
    assert copy.error_frames == 3
    assert copy.lost_frames == 4 and copy.restarts == 1


def test_flag_helpers() -> None:
    assert format_status_flags(0) == ""
    assert status_flag_names(0) == []
    # status 位：0x01 blind、0x08 ADC invalid、0x20 envelope。
    status = STATUS_ALPHA_BLIND_LATCHED | 0x08 | STATUS_ALPHA_ENVELOPE_LATCHED
    assert status_flag_names(status) == [
        "ALPHA_BLIND_LATCHED",
        "ADC_SAMPLE_INVALID",
        "ALPHA_ENVELOPE_LATCHED",
    ]
    assert format_status_flags(status) == "ALPHA_BLIND_LATCHED|ADC_SAMPLE_INVALID|ALPHA_ENVELOPE_LATCHED"
    assert unknown_bits(0x40 | 0x01, STATUS_BITS) == 0x40
    assert unknown_bits(0x3F, STATUS_BITS) == 0
