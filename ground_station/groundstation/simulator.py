"""Software stand-in for the sensor node, used by the tests and by --simulate.

It produces the same 28-byte packets at 250 Hz and obeys the same commands,
including the 500 ms loss-of-link failsafe, so the ground station can be
exercised without hardware.
"""
from __future__ import annotations

import math
import random
import threading
import time

from . import protocol

SAMPLE_PERIOD_S = 0.004
FAILSAFE_S = 0.5


class SimulatedBoard:
    def __init__(self, seed: int | None = None) -> None:
        self._rng = random.Random(seed)
        self._lock = threading.Lock()
        self._start = time.monotonic()
        self._next_sample = self._start
        self._seq = 0
        self._rx = bytearray()
        self.powered = False
        self.duty = 0
        self.rpm = 0.0
        self.link_abort = False
        self._last_cmd = self._start
        self.gyro_bias = (-680, 120, -45)
        self.spike_until = 0.0
        self.closed = False

    # --- serial-port-like interface ---
    @property
    def in_waiting(self) -> int:
        return 0

    def read(self, _size: int = 1) -> bytes:
        if self.closed:
            raise OSError("port closed")
        now = time.monotonic()
        if now < self._next_sample:
            time.sleep(min(0.002, self._next_sample - now))
            return b""
        out = bytearray()
        with self._lock:
            while self._next_sample <= now:
                out += self._sample(self._next_sample)
                self._next_sample += SAMPLE_PERIOD_S
        return bytes(out)

    def write(self, data: bytes) -> int:
        with self._lock:
            self._rx.extend(data)
            while b"\n" in self._rx:
                line, _, rest = self._rx.partition(b"\n")
                self._rx = bytearray(rest)
                self._handle(line.decode(errors="ignore").strip())
        return len(data)

    def close(self) -> None:
        self.closed = True

    # --- test hooks ---
    def inject_vibration(self, seconds: float = 0.3) -> None:
        self.spike_until = time.monotonic() + seconds

    # --- internals ---
    def _handle(self, cmd: str) -> None:
        self._last_cmd = time.monotonic()
        if not cmd:
            return
        if cmd[0] == "A" or cmd == "P0":
            self._power_off()
        elif cmd == "P1":
            self.powered = True
            self.link_abort = False
        elif cmd[0] == "D" and self.powered:
            try:
                self.duty = max(0, min(100, int(cmd[1:])))
            except ValueError:
                pass

    def _power_off(self) -> None:
        self.powered = False
        self.duty = 0

    def _sample(self, t: float) -> bytes:
        if self.powered and t - self._last_cmd > FAILSAFE_S:
            self._power_off()
            self.link_abort = True

        target = (300 + 27.36 * self.duty) if self.powered else 0.0     # ~3036 rpm at 100 %
        self.rpm += (target - self.rpm) * 0.004                          # ~1 s spin-up lag
        rev_hz = self.rpm / 60.0
        amp = 0.02 * (self.rpm / 3000.0)                                  # 1x imbalance vibration in g
        if t < self.spike_until:
            amp += 1.5
        phase = 2 * math.pi * rev_hz * (t - self._start)
        noise = lambda s: self._rng.gauss(0, s)
        ax = amp * math.sin(phase) + noise(0.004)
        ay = amp * math.cos(phase) + noise(0.004)
        az = 1.0 + 0.5 * amp * math.sin(2 * phase) + noise(0.004)
        gx = self.gyro_bias[0] + noise(15) + 131 * 3 * amp * math.sin(phase)
        gy = self.gyro_bias[1] + noise(15)
        gz = self.gyro_bias[2] + noise(15)
        temp_raw = int((27.0 - 36.53) * 340)

        clamp = lambda v: max(-32768, min(32767, int(v)))
        raw = (clamp(ax * 16384), clamp(ay * 16384), clamp(az * 16384), temp_raw,
               clamp(gx), clamp(gy), clamp(gz))
        status = 0
        if self.powered:
            status |= protocol.STATUS_FAN_POWER
        if t - self._last_cmd <= FAILSAFE_S:
            status |= protocol.STATUS_HEARTBEAT_OK
        if self.link_abort:
            status |= protocol.STATUS_LINK_ABORT
        time_ms = int((t - self._start) * 1000)
        pkt = protocol.encode_packet(self._seq, time_ms, raw, int(self.rpm), status, self.duty)
        self._seq = (self._seq + 1) & 0xFFFF
        return pkt
