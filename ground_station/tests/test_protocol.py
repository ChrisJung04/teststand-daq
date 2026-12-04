import random

from groundstation import protocol
from groundstation.link import FaultInjector


def make(seq, raw=(100, -200, 16384, -3000, -680, 5, -7), rpm=1500, status=1, duty=60):
    return protocol.encode_packet(seq, seq * 4, raw, rpm, status, duty)


def test_crc_matches_standard_check_value():
    # CRC-16/CCITT-FALSE check value for "123456789"
    assert protocol.crc16_ccitt(b"123456789") == 0x29B1


def test_packet_round_trip():
    frame = make(42)
    assert len(frame) == protocol.PACKET_LEN
    pkt = protocol.decode_packet(frame)
    assert pkt.seq == 42 and pkt.time_ms == 168
    assert pkt.raw == (100, -200, 16384, -3000, -680, 5, -7)
    assert pkt.rpm == 1500 and pkt.duty == 60 and pkt.fan_powered


def test_engineering_units():
    pkt = protocol.decode_packet(make(1))
    eng = pkt.engineering()
    assert abs(eng["accel_z"] - 1.0) < 1e-9
    assert abs(eng["gyro_x"] - (-680 / 131)) < 1e-9
    assert abs(eng["temp"] - (-3000 / 340 + 36.53)) < 1e-9


def test_corrupted_frame_is_rejected():
    frame = bytearray(make(7))
    frame[12] ^= 0x01
    assert protocol.decode_packet(bytes(frame)) is None


def test_parser_resyncs_through_garbage_and_split_reads():
    stream = b"\x00\x13\xA5" + make(0) + b"junk" + make(1) + make(2)
    parser = protocol.FrameParser()
    frames = []
    for i in range(0, len(stream), 5):          # arrive in small pieces like a serial port
        frames += parser.feed(stream[i:i + 5])
    good = [protocol.decode_packet(f) for f in frames if protocol.decode_packet(f)]
    assert [p.seq for p in good] == [0, 1, 2]


def test_stats_count_lost_and_corrupt():
    stats = protocol.LinkStats()
    stats.WARMUP_PACKETS = 0
    bad = bytearray(make(3))
    bad[20] ^= 0xFF
    for frame in [make(0), make(1), bytes(bad), make(4), make(5)]:
        stats.check(frame)
    assert stats.received == 4
    assert stats.corrupt == 1
    assert stats.lost == 2           # seq 2 never arrived, seq 3 arrived corrupted


def test_sequence_wraparound_is_not_a_loss():
    stats = protocol.LinkStats()
    stats.WARMUP_PACKETS = 0
    for seq in (65534, 65535, 0, 1):
        stats.check(make(seq))
    assert stats.lost == 0 and stats.received == 4


def test_fault_injector_drops_and_corrupts_are_all_detected():
    inj = FaultInjector(drop_rate=0.05, corrupt_rate=0.05, _rng=random.Random(1))
    stats = protocol.LinkStats()
    stats.WARMUP_PACKETS = 0
    for seq in range(2000):
        out = inj.apply(make(seq))
        if out is not None:
            stats.check(out)
    stats.check(make(2000))          # a final clean packet exposes any drops at the very end
    assert stats.corrupt == inj.corrupted
    # every dropped or corrupted packet shows up as a missing sequence number
    assert stats.lost == inj.dropped + inj.corrupted
    assert stats.received == 2001 - inj.dropped - inj.corrupted


def test_gap_right_after_connecting_is_not_counted_as_loss():
    stats = protocol.LinkStats()
    for seq in list(range(10)) + list(range(400, 600)):   # stale buffer, then live data
        stats.check(make(seq))
    assert stats.lost == 0
    stats.check(make(605))                                 # a real gap later is counted
    assert stats.lost == 5                                 # 600-604 missing


def test_commands():
    assert protocol.cmd_duty(150) == b"D100\n"
    assert protocol.cmd_duty(-5) == b"D0\n"
    assert protocol.cmd_power(True) == b"P1\n"
    assert protocol.cmd_abort() == b"A\n"


def test_chopped_frame_right_after_connecting_is_not_counted_as_corrupt():
    stats = protocol.LinkStats()
    good = protocol.encode_packet(0, 0, (0,) * 7, 0, 0, 0)
    chopped = good[:10] + bytes(18)              # start of a frame with its middle missing
    assert stats.check(chopped) is None
    assert stats.corrupt == 0 and stats.warmup_discarded == 1
    for seq in range(protocol.LinkStats.WARMUP_PACKETS):
        stats.check(protocol.encode_packet(seq, seq * 4, (0,) * 7, 0, 0, 0))
    assert stats.check(chopped) is None          # after the warm-up it counts
    assert stats.corrupt == 1
