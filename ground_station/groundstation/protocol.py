"""Telemetry packet format shared with the STM32 firmware.

Packet layout (28 bytes, multi-byte fields little-endian except the raw sensor block):
    0-1   sync 0xA5 0x5A
    2-3   sequence number (uint16, wraps)
    4-7   device time in ms (uint32)
    8-21  raw MPU-6050 registers 0x3B-0x48 (7 x int16, big-endian as the sensor sends them)
    22-23 fan RPM from the tach (uint16)
    24    status bits
    25    fan PWM duty %
    26-27 CRC16-CCITT over bytes 0-25
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

SYNC = b"\xA5\x5A"
PACKET_LEN = 28

STATUS_FAN_POWER = 0x01
STATUS_HEARTBEAT_OK = 0x02
STATUS_SENSOR_ERROR = 0x04
STATUS_LINK_ABORT = 0x08

ACCEL_LSB_PER_G = 16384.0      # +/-2 g range
GYRO_LSB_PER_DPS = 131.0       # +/-250 deg/s range

CHANNELS = [
    ("accel_x", "g"),
    ("accel_y", "g"),
    ("accel_z", "g"),
    ("temp", "degC"),
    ("gyro_x", "deg/s"),
    ("gyro_y", "deg/s"),
    ("gyro_z", "deg/s"),
    ("fan_rpm", "rpm"),
]


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass
class Packet:
    seq: int
    time_ms: int
    raw: tuple[int, int, int, int, int, int, int]   # ax, ay, az, temp, gx, gy, gz (counts)
    rpm: int
    status: int
    duty: int

    @property
    def fan_powered(self) -> bool:
        return bool(self.status & STATUS_FAN_POWER)

    @property
    def sensor_error(self) -> bool:
        return bool(self.status & STATUS_SENSOR_ERROR)

    @property
    def link_abort(self) -> bool:
        return bool(self.status & STATUS_LINK_ABORT)

    def engineering(self) -> dict[str, float]:
        ax, ay, az, t, gx, gy, gz = self.raw
        return {
            "accel_x": ax / ACCEL_LSB_PER_G,
            "accel_y": ay / ACCEL_LSB_PER_G,
            "accel_z": az / ACCEL_LSB_PER_G,
            "temp": t / 340.0 + 36.53,
            "gyro_x": gx / GYRO_LSB_PER_DPS,
            "gyro_y": gy / GYRO_LSB_PER_DPS,
            "gyro_z": gz / GYRO_LSB_PER_DPS,
            "fan_rpm": float(self.rpm),
        }


def encode_packet(seq: int, time_ms: int, raw, rpm: int, status: int, duty: int) -> bytes:
    """Build a packet exactly like the firmware does (used by the simulator and tests)."""
    body = SYNC + struct.pack("<HI", seq & 0xFFFF, time_ms & 0xFFFFFFFF)
    body += struct.pack(">7h", *raw)
    body += struct.pack("<HBB", rpm & 0xFFFF, status & 0xFF, duty & 0xFF)
    return body + struct.pack("<H", crc16_ccitt(body))


def decode_packet(frame: bytes) -> Packet | None:
    """Return a Packet, or None if the frame fails its length, sync or CRC check."""
    if len(frame) != PACKET_LEN or frame[:2] != SYNC:
        return None
    (crc_rx,) = struct.unpack_from("<H", frame, 26)
    if crc16_ccitt(frame[:26]) != crc_rx:
        return None
    seq, time_ms = struct.unpack_from("<HI", frame, 2)
    raw = struct.unpack_from(">7h", frame, 8)
    rpm, status, duty = struct.unpack_from("<HBB", frame, 22)
    return Packet(seq, time_ms, raw, rpm, status, duty)


class FrameParser:
    """Pulls 28-byte frames out of a byte stream, resynchronizing on the sync word."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        self._buf.extend(data)
        frames = []
        while True:
            start = self._buf.find(SYNC)
            if start < 0:
                # keep a trailing 0xA5 in case the next read starts with 0x5A
                del self._buf[:-1]
                break
            if start > 0:
                del self._buf[:start]
            if len(self._buf) < PACKET_LEN:
                break
            frame = bytes(self._buf[:PACKET_LEN])
            if crc16_ccitt(frame[:26]) == struct.unpack_from("<H", frame, 26)[0]:
                del self._buf[:PACKET_LEN]
            else:
                # bad frame: report it once, then look for the next sync word
                del self._buf[:2]
            frames.append(frame)
        return frames


class LinkStats:
    """Counts good, lost and corrupt packets using the sequence number and CRC."""

    # Right after the port opens, the ST-Link hands over bytes it buffered (and partly dropped)
    # while nobody was reading. Gaps and chopped frames in that window come from connecting
    # mid-stream, not from the link, so they are set aside instead of counted.
    WARMUP_PACKETS = 50

    def __init__(self) -> None:
        self.received = 0
        self.lost = 0
        self.corrupt = 0
        self.resets = 0
        self.warmup_discarded = 0
        self._last_seq: int | None = None
        self._warmup_start = 0

    def restart_warmup(self) -> None:
        """Called when the serial port is reopened after a disconnect."""
        self._warmup_start = self.received
        self._last_seq = None

    def _in_warmup(self) -> bool:
        return self.received - self._warmup_start < self.WARMUP_PACKETS

    def check(self, frame: bytes) -> Packet | None:
        pkt = decode_packet(frame)
        if pkt is None:
            if self._in_warmup():
                self.warmup_discarded += 1
            else:
                self.corrupt += 1
            return None
        if self._last_seq is not None:
            gap = (pkt.seq - self._last_seq - 1) & 0xFFFF
            if gap > 1000:
                # sequence jumped backwards or far ahead: the board restarted
                self.resets += 1
            elif not self._in_warmup():
                self.lost += gap
        self._last_seq = pkt.seq
        self.received += 1
        return pkt


# Ground station -> firmware commands (ASCII lines)
def cmd_heartbeat() -> bytes:
    return b"H\n"


def cmd_power(on: bool) -> bytes:
    return b"P1\n" if on else b"P0\n"


def cmd_duty(percent: int) -> bytes:
    return f"D{max(0, min(100, int(percent)))}\n".encode()


def cmd_abort() -> bytes:
    return b"A\n"
