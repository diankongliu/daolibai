"""模拟源测试：必须经 encode_frame → 同一 FrameParser 的协议链路。"""

from __future__ import annotations

import math

from telemetry_host.protocol import (
    FRAME_SIZE,
    PID_ADC_SAMPLE_VALID,
    PID_ANGLE_LOOP_UPDATED,
    PID_POSITION_LOOP_UPDATED,
    PID_RUNNING,
    STATUS_ALPHA_BLIND_LATCHED,
    VALID_ALPHA,
    VALID_ALPHA_DOT,
    VALID_ALL,
    FrameParser,
    TelemetryFrame,
)
from telemetry_host.simulator import (
    FAULT_ALPHA_CYCLE,
    FAULT_ALPHA_END,
    FAULT_ALPHA_START,
    FAULT_CRC_ERROR_EVERY,
    FAULT_DROP_EVERY,
    FAULT_FORMAT_ERROR_EVERY,
    Simulator,
)


def collect(sim: Simulator, count: int) -> tuple[FrameParser, list[TelemetryFrame], bytes]:
    parser = FrameParser()
    frames: list[TelemetryFrame] = []
    raw = bytearray()
    for _ in range(count):
        wire = sim.next_wire()
        raw.extend(wire)
        frames.extend(parser.feed(wire, host_mono_ms=1000.0 + sim.frame_no * 5.0))
    return parser, frames, bytes(raw)


def test_normal_stream_roundtrips_through_real_encoder_and_parser() -> None:
    sim = Simulator(inject_faults=False)
    parser, frames, raw = collect(sim, 100)
    assert len(raw) == 100 * FRAME_SIZE
    assert len(frames) == 100
    assert parser.stats.frames_ok == 100
    assert parser.stats.crc_errors == 0 and parser.stats.format_errors == 0
    assert parser.stats.lost_frames == 0 and parser.stats.seq_gaps == 0
    assert parser.stats.restarts == 0
    assert parser.stats.bytes_discarded == 0
    assert [f.seq for f in frames] == list(range(1, 101))
    assert [f.timestamp_ms for f in frames] == [n * 5 for n in range(1, 101)]
    assert all(f.lost_before == 0 and f.restart is False for f in frames)

    for frame in frames:
        assert frame.valid_mask == VALID_ALL
        assert frame.status == 0
        assert frame.reserved == 0
        assert -100 <= frame.pwm_applied <= 100
        assert 0 <= frame.adc_raw <= 4095
        assert math.isfinite(frame.theta) and math.isfinite(frame.theta_dot)
        assert math.isfinite(frame.alpha) and math.isfinite(frame.alpha_dot)
        assert abs(frame.theta) < 0.3 and abs(frame.alpha) < 0.1
        expected_adc = round(2010.0 + frame.alpha * 704.6)
        assert abs(frame.adc_raw - expected_adc) <= 1
        expected_encoder = round(frame.theta * 408.0 / (2.0 * math.pi))
        assert abs(frame.encoder_total - expected_encoder) <= 1
        assert frame.pid_running is True
        assert frame.angle_loop_updated is True
        assert frame.adc_sample_valid is True
        assert frame.safety_stop_triggered is False
        assert frame.position_loop_updated is (frame.seq % 10 == 0)
        assert (frame.pid_state & PID_RUNNING) != 0
        assert (frame.pid_state & PID_ANGLE_LOOP_UPDATED) != 0
        assert (frame.pid_state & PID_ADC_SAMPLE_VALID) != 0
        if frame.seq % 10 == 0:
            assert (frame.pid_state & PID_POSITION_LOOP_UPDATED) != 0
    assert frames[9].position_loop_updated is True     # seq 10
    assert frames[10].position_loop_updated is False   # seq 11


def test_signal_values_finite_in_physical_envelope() -> None:
    sim = Simulator()
    for n in range(0, 4000, 7):
        t = n / 200.0
        theta, theta_dot, alpha, alpha_dot, pwm = sim.signal_values(t)
        assert all(math.isfinite(v) for v in (theta, theta_dot, alpha, alpha_dot))
        assert abs(theta) < 0.25 and abs(alpha) < 0.08
        assert -100 <= pwm <= 100 and isinstance(pwm, int)


def test_fault_injection_errors_gaps_and_invalid_alpha() -> None:
    sim = Simulator(inject_faults=True)
    parser, frames, _raw = collect(sim, FAULT_ALPHA_CYCLE)

    # 1..200 名义帧中：丢 4 帧（47/94/141/188）、CRC 坏 6 帧（31/62/93/124/155/186）、
    # 格式错前缀 3 帧（59/118/177，真帧仍成功）、摆杆盲区窗口 150..169（100ms）。
    assert parser.stats.frames_ok == 190
    assert parser.stats.crc_errors == 6
    assert parser.stats.format_errors == 3
    assert parser.stats.lost_frames == 10
    assert parser.stats.seq_gaps == 9
    assert parser.stats.restarts == 0
    assert parser.stats.bytes_discarded > 0

    seqs = [f.seq for f in frames]
    assert seqs == sorted(seqs)
    assert len(seqs) == len(set(seqs)) == 190
    assert 47 not in seqs and 94 not in seqs and 141 not in seqs and 188 not in seqs
    assert 31 not in seqs and 62 not in seqs and 93 not in seqs and 124 not in seqs
    assert 155 not in seqs and 186 not in seqs
    assert 59 in seqs and 118 in seqs and 177 in seqs  # 格式错误前缀后的真帧仍解析

    by_seq = {f.seq: f for f in frames}
    # 丢帧/CRC 错后的下一成功帧正确报告缺口与 lost_before。
    assert by_seq[32].lost_before == 1      # 31 CRC 坏
    assert by_seq[48].lost_before == 1      # 47 丢弃
    assert by_seq[95].lost_before == 2      # 93 CRC 坏 + 94 丢弃
    assert by_seq[189].lost_before == 1     # 188 丢弃
    assert by_seq[32].restart is False
    assert by_seq[59].lost_before == 0      # 格式错前缀不产生丢帧

    invalid = [f for f in frames if not f.alpha_valid]
    expected_invalid_seqs = [n for n in range(FAULT_ALPHA_START, FAULT_ALPHA_END + 1) if n in by_seq]
    assert [f.seq for f in invalid] == expected_invalid_seqs
    for f in invalid:
        assert f.alpha_valid is False and f.alpha_dot_valid is False
        assert f.theta_valid is True and f.theta_dot_valid is True
        assert (f.status & STATUS_ALPHA_BLIND_LATCHED) != 0
        assert (f.valid_mask & (VALID_ALPHA | VALID_ALPHA_DOT)) == 0
        # 无效字段仍带“陈旧”数值，以便上层/CSV 验证 nan 标记而非数据源强制清零。
        assert math.isfinite(f.alpha)
    assert by_seq[149].alpha_valid is True
    recovered_seq = FAULT_ALPHA_END + 1
    assert by_seq[recovered_seq].alpha_valid is True
    assert by_seq[recovered_seq].status == 0


def test_fault_injection_disabled_is_clean() -> None:
    sim = Simulator(inject_faults=False)
    parser, frames, _ = collect(sim, FAULT_ALPHA_CYCLE)
    assert parser.stats.frames_ok == FAULT_ALPHA_CYCLE
    assert parser.stats.error_frames == 0
    assert parser.stats.bytes_discarded == 0
    assert all(f.alpha_valid for f in frames)
    assert all(f.status == 0 for f in frames)
    assert len(frames) == 200


def test_simulator_reset_restarts_sequence() -> None:
    sim = Simulator()
    frames = [sim.next_wire() for _ in range(3)]
    assert all(len(w) == FRAME_SIZE for w in frames)
    assert sim.frame_no == 3
    sim.reset()
    assert sim.frame_no == 0
    parser = FrameParser()
    got = parser.feed(sim.next_wire())
    assert len(got) == 1 and got[0].seq == 1 and got[0].timestamp_ms == 5


def test_fault_schedule_constants_do_not_overlap_drop_and_crc() -> None:
    # 若未来改动节奏常量，这个测试提醒同步 test_fault_injection 的期望计数。
    import math as _math

    assert FAULT_DROP_EVERY == 47
    assert FAULT_CRC_ERROR_EVERY == 31
    assert FAULT_FORMAT_ERROR_EVERY == 59
    assert _math.lcm(FAULT_DROP_EVERY, FAULT_CRC_ERROR_EVERY) > FAULT_ALPHA_CYCLE
    assert FAULT_ALPHA_CYCLE == 200
    assert FAULT_ALPHA_START == 150 and FAULT_ALPHA_END == 169
