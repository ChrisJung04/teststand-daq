"""Test runner: loads a YAML sequence, runs it step by step, and enforces redlines.

States: IDLE -> CALIBRATING -> RUNNING -> COMPLETE or ABORTED

Abort causes: a redline crossed, loss of telemetry, a failsafe/sensor error reported
by the node, a fan that doesn't respond to its commands, or the operator pressing Abort.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

import yaml

from . import protocol
from .storage import RunStore

IDLE, CALIBRATING, RUNNING, COMPLETE, ABORTED = "IDLE", "CALIBRATING", "RUNNING", "COMPLETE", "ABORTED"

LINK_LOSS_S = 0.5             # no telemetry for this long during a test -> abort
REDLINE_PERSIST_SAMPLES = 3   # consecutive samples over a limit before aborting (12 ms at 250 Hz)
RPM_SETTLE_S = 4.0            # rpm_min is only checked after the fan has had time to spin up
DEFAULT_CALIBRATE_S = 2.0

# limit name -> (channels it is recorded on in the channel table, min or max)
LIMIT_CHANNELS = {
    "vibration_g": (["accel_x", "accel_y", "accel_z"], "max"),
    "gyro_dps": (["gyro_x", "gyro_y", "gyro_z"], "max"),
    "temp_c": (["temp"], "max"),
    "rpm_min": (["fan_rpm"], "min"),
    "rpm_max": (["fan_rpm"], "max"),
}


@dataclass
class Step:
    name: str
    fan: bool
    duty: int
    hold_s: float


@dataclass
class Sequence:
    name: str
    limits: dict[str, float]
    steps: list[Step]
    calibrate_s: float = DEFAULT_CALIBRATE_S
    text: str = ""

    def channel_limits(self) -> dict[str, tuple[float | None, float | None]]:
        out: dict[str, tuple[float | None, float | None]] = {}
        for key, value in self.limits.items():
            channels, kind = LIMIT_CHANNELS[key]
            for ch in channels:
                lo, hi = out.get(ch, (None, None))
                out[ch] = (value, hi) if kind == "min" else (lo, value)
        return out


def parse_sequence(text: str) -> Sequence:
    data = yaml.safe_load(text)
    if not isinstance(data, dict) or "steps" not in data:
        raise ValueError("sequence file needs a 'steps' list")
    limits = {k: float(v) for k, v in (data.get("limits") or {}).items()}
    unknown = set(limits) - set(LIMIT_CHANNELS)
    if unknown:
        raise ValueError(f"unknown limit(s): {', '.join(sorted(unknown))}")
    steps = []
    for i, raw in enumerate(data["steps"]):
        fan = raw.get("fan", False)
        if isinstance(fan, str):
            fan = fan.strip().lower() in ("on", "true", "yes", "1")
        duty = int(raw.get("duty", 100 if fan else 0))
        if not 0 <= duty <= 100:
            raise ValueError(f"step {i}: duty must be 0-100")
        steps.append(Step(str(raw.get("name", f"step_{i}")), bool(fan), duty, float(raw.get("hold_s", 0))))
    return Sequence(str(data.get("name", "unnamed")), limits, steps,
                    float(data.get("calibrate_s", DEFAULT_CALIBRATE_S)), text)


def load_sequence(path: str) -> Sequence:
    with open(path, encoding="utf-8") as f:
        return parse_sequence(f.read())


@dataclass
class Metrics:
    vibration_g: float = 0.0
    gyro_dps: float = 0.0
    temp_c: float = 0.0
    rpm: float = 0.0
    gyro: tuple[float, float, float] = (0.0, 0.0, 0.0)
    peak_vibration_g: float = 0.0


@dataclass
class StepStats:
    """What one step of the sequence looked like, for the summary line when it ends."""
    rpm_sum: float = 0.0
    samples: int = 0
    peak_vibration_g: float = 0.0
    peak_gyro_dps: float = 0.0


class TestRunner:
    def __init__(self, send: Callable[[bytes], None], store: RunStore | None,
                 on_message: Callable[[str], None] = print,
                 on_run_change: Callable[[int | None, dict[str, int] | None], None] | None = None,
                 stats: Callable[[], protocol.LinkStats] | None = None) -> None:
        self.send = send
        self.store = store
        self.on_message = on_message
        self.on_run_change = on_run_change or (lambda run_id, ids: None)
        self.stats = stats
        self.state = IDLE
        self.sequence: Sequence | None = None
        self.run_id: int | None = None
        self.channel_ids: dict[str, int] = {}
        self.step_idx = -1
        self.step_id: int | None = None
        self.step_started = 0.0
        self.abort_reason: str | None = None
        self.metrics = Metrics()
        self.step_stats = StepStats()
        self.gyro_bias = (0.0, 0.0, 0.0)
        self.accel_baseline = 1.0
        self._cal: list[tuple[float, float, float, float]] = []
        self._cal_start = 0.0
        self._over_count: dict[str, int] = {}
        self._last_packet = 0.0
        # The node latches its failsafe flag until the fan is next powered on, so a flag
        # left over from before this run must not abort it. Only a new 0 -> 1 edge counts.
        self._prev_link_abort = True

    # ---------- control ----------
    @property
    def active(self) -> bool:
        return self.state in (CALIBRATING, RUNNING)

    def start(self, sequence: Sequence, now: float) -> None:
        if self.active:
            raise RuntimeError("a test is already running")
        self.sequence = sequence
        self.abort_reason = None
        self.metrics = Metrics()
        self._over_count = {}
        self._cal = []
        self._cal_start = now
        self._last_packet = now
        self._prev_link_abort = True
        self.step_idx = -1
        self.step_id = None
        if self.store:
            self.run_id, self.channel_ids = self.store.start_run(sequence.name, sequence.text, sequence.channel_limits())
            self.store.event(self.run_id, "run_start", f"sequence '{sequence.name}'")
        self.on_run_change(self.run_id, self.channel_ids)
        # calibration needs the fan stopped so the gyro reads only its bias
        self.send(protocol.cmd_power(False))
        self.state = CALIBRATING
        self._log(f"Run started: {sequence.name}. Calibrating for {sequence.calibrate_s:.1f} s with the fan off.")

    def abort(self, reason: str, kind: str = "abort_manual", channel: str | None = None) -> None:
        if not self.active:
            return
        self.send(protocol.cmd_abort())
        self.send(protocol.cmd_power(False))
        self.abort_reason = reason
        if self.store and self.step_id is not None:
            self.store.end_step(self.step_id, "aborted")
        self._event(kind, reason, self.channel_ids.get(channel) if channel else None)
        self._finish(ABORTED)
        self._log(f"ABORT: {reason}")

    # ---------- inputs ----------
    def on_packet(self, now: float, pkt: protocol.Packet) -> None:
        self._last_packet = now
        eng = pkt.engineering()
        amag = math.sqrt(eng["accel_x"] ** 2 + eng["accel_y"] ** 2 + eng["accel_z"] ** 2)
        gx = eng["gyro_x"] - self.gyro_bias[0]
        gy = eng["gyro_y"] - self.gyro_bias[1]
        gz = eng["gyro_z"] - self.gyro_bias[2]
        m = self.metrics
        m.vibration_g = abs(amag - self.accel_baseline)
        m.gyro = (gx, gy, gz)
        m.gyro_dps = math.sqrt(gx * gx + gy * gy + gz * gz)
        m.temp_c = eng["temp"]
        m.rpm = eng["fan_rpm"]
        if self.state == RUNNING:
            m.peak_vibration_g = max(m.peak_vibration_g, m.vibration_g)
            st = self.step_stats
            st.rpm_sum += m.rpm
            st.samples += 1
            st.peak_vibration_g = max(st.peak_vibration_g, m.vibration_g)
            st.peak_gyro_dps = max(st.peak_gyro_dps, m.gyro_dps)

        if not self.active:
            return
        if pkt.sensor_error:
            self.abort("sensor read error reported by the node", "abort_sensor")
            return
        new_failsafe = pkt.link_abort and not self._prev_link_abort
        self._prev_link_abort = pkt.link_abort
        if new_failsafe:
            self.abort("node failsafe tripped (lost commands from the ground station)", "abort_link")
            return
        if self.state == CALIBRATING:
            self._cal.append((eng["gyro_x"], eng["gyro_y"], eng["gyro_z"], amag))
            return
        self._check_limits(now)

    def tick(self, now: float) -> None:
        if not self.active:
            return
        if now - self._last_packet > LINK_LOSS_S:
            self.abort(f"no telemetry for {LINK_LOSS_S * 1000:.0f} ms", "abort_link")
            return
        if self.state == CALIBRATING and now - self._cal_start >= self.sequence.calibrate_s:
            self._finish_calibration(now)
            return
        if self.state == RUNNING and now - self.step_started >= self.sequence.steps[self.step_idx].hold_s:
            self._next_step(now)

    # ---------- internals ----------
    def _finish_calibration(self, now: float) -> None:
        if len(self._cal) < 10:
            self.abort("not enough samples to calibrate", "abort_calibration")
            return
        n = len(self._cal)
        self.gyro_bias = tuple(sum(s[i] for s in self._cal) / n for i in range(3))
        self.accel_baseline = sum(s[3] for s in self._cal) / n
        bx, by, bz = self.gyro_bias
        self._event("calibration", f"{n} samples; gyro bias {bx:+.2f}/{by:+.2f}/{bz:+.2f} deg/s; "
                                   f"accel baseline {self.accel_baseline:.4f} g")
        self._log(f"Calibrated from {n} samples. Gyro bias X {bx:+.2f}, Y {by:+.2f}, Z {bz:+.2f} deg/s.")
        self.state = RUNNING
        self._next_step(now)

    def _next_step(self, now: float) -> None:
        if self.step_idx >= 0:
            self._step_summary()
        if self.store and self.step_id is not None:
            self.store.end_step(self.step_id, "complete")
        self.step_idx += 1
        if self.step_idx >= len(self.sequence.steps):
            self.send(protocol.cmd_power(False))
            self._event("run_complete", self._summary())
            self._finish(COMPLETE)
            self._log("Run complete. " + self._summary())
            return
        step = self.sequence.steps[self.step_idx]
        self.step_started = now
        self._over_count = {}
        self.step_stats = StepStats()
        if step.fan:
            self.send(protocol.cmd_power(True))
            self.send(protocol.cmd_duty(step.duty))
        else:
            self.send(protocol.cmd_power(False))
        if self.store:
            self.step_id = self.store.start_step(self.run_id, self.step_idx, step.name, step.hold_s)
        self._log(f"Step {self.step_idx + 1}/{len(self.sequence.steps)}: {step.name} "
                  f"(fan {'on ' + str(step.duty) + '%' if step.fan else 'off'}, {step.hold_s:g} s)")

    def _check_limits(self, now: float) -> None:
        m = self.metrics
        limits = self.sequence.limits
        step = self.sequence.steps[self.step_idx]
        checks = []
        if "vibration_g" in limits:
            checks.append(("vibration_g", m.vibration_g > limits["vibration_g"],
                           f"vibration {m.vibration_g:.2f} g > {limits['vibration_g']:g} g", "accel_z"))
        if "gyro_dps" in limits:
            checks.append(("gyro_dps", m.gyro_dps > limits["gyro_dps"],
                           f"rotation {m.gyro_dps:.1f} deg/s > {limits['gyro_dps']:g} deg/s", "gyro_x"))
        if "temp_c" in limits:
            checks.append(("temp_c", m.temp_c > limits["temp_c"],
                           f"temperature {m.temp_c:.1f} C > {limits['temp_c']:g} C", "temp"))
        # The fan state on the node is only what we commanded. The tach is the only proof the
        # fan actually responded, so a powered step checks it is spinning (rpm_min) and that the
        # reading is believable (rpm_max). With no 12 V the tach line floats and counts noise.
        if "rpm_min" in limits and step.fan and step.duty > 0 and now - self.step_started > RPM_SETTLE_S:
            checks.append(("rpm_min", m.rpm < limits["rpm_min"],
                           f"not responding, {m.rpm:.0f} rpm (min {limits['rpm_min']:g}). "
                           f"Check the 12 V supply.", "fan_rpm"))
        if "rpm_max" in limits:
            # this fan can't physically spin past rpm_max, so a reading above it means the tach is wrong
            checks.append(("rpm_max", m.rpm > limits["rpm_max"],
                           f"tach reads {m.rpm:.0f} rpm, above the {limits['rpm_max']:g} max. "
                           f"Fan stalled, unpowered, or tach wire loose.", "fan_rpm"))
        for key, over, text, channel in checks:
            count = self._over_count.get(key, 0) + 1 if over else 0
            self._over_count[key] = count
            if count >= REDLINE_PERSIST_SAMPLES:
                if key.startswith("rpm_"):
                    # the fan response checks test whether the fan obeyed, not a physical limit
                    self.abort("fan check: " + text, "abort_fan_check", channel)
                else:
                    self.abort("redline: " + text, "abort_redline", channel)
                return

    def _step_summary(self) -> None:
        step = self.sequence.steps[self.step_idx]
        st = self.step_stats
        avg_rpm = st.rpm_sum / st.samples if st.samples else 0.0
        text = (f"Step {self.step_idx + 1}/{len(self.sequence.steps)} {step.name} done: "
                f"{avg_rpm:,.0f} rpm avg, peak vibration {st.peak_vibration_g:.3f} g, "
                f"peak rotation {st.peak_gyro_dps:.1f} deg/s")
        self._event("step_summary", text)
        self._log(text)

    def _summary(self) -> str:
        parts = [f"peak vibration {self.metrics.peak_vibration_g:.3f} g"]
        if self.stats:
            s = self.stats()
            parts.append(f"packets {s.received} received, {s.lost} lost, {s.corrupt} corrupt")
        return "; ".join(parts)

    def _finish(self, state: str) -> None:
        self.state = state
        if self.store and self.run_id is not None:
            self.store.end_run(self.run_id, state.lower(), self.abort_reason)
        self.on_run_change(None, None)

    def _event(self, kind: str, detail: str, channel_id: int | None = None) -> None:
        if self.store and self.run_id is not None:
            self.store.event(self.run_id, kind, detail, channel_id=channel_id, step_id=self.step_id)

    def _log(self, text: str) -> None:
        self.on_message(text)
