import sqlite3

import pytest

from groundstation import protocol, runner as rn
from groundstation.storage import RunStore

SEQ = """
name: unit_test
calibrate_s: 1
limits:
  vibration_g: 0.5
  rpm_min: 500
steps:
  - {name: spin, fan: on, duty: 60, hold_s: 2}
  - {name: stop, fan: off, hold_s: 1}
"""

RATE = 250
DT = 1 / RATE


class Rig:
    """Feeds synthetic packets into a runner on a fake clock."""

    def __init__(self, tmp_path, text=SEQ):
        self.sent = []
        self.store = RunStore(str(tmp_path / "t.db"))
        self.runner = rn.TestRunner(self.sent.append, self.store, on_message=lambda m: None)
        self.seq_no = 0
        self.t = 1000.0
        self.runner.start(rn.parse_sequence(text), self.t)

    def step(self, seconds, accel_z=1.0, gyro_x_counts=-680, rpm=2000, status=protocol.STATUS_FAN_POWER, send=True):
        for _ in range(int(seconds * RATE)):
            self.t += DT
            if send:
                raw = (0, 0, int(accel_z * 16384), 0, gyro_x_counts, 0, 0)
                frame = protocol.encode_packet(self.seq_no, int(self.t * 1000), raw, rpm, status, 60)
                self.runner.on_packet(self.t, protocol.decode_packet(frame))
                self.seq_no += 1
            self.runner.tick(self.t)

    def db(self):
        return sqlite3.connect(self.store_path)


def test_sequence_parsing_handles_yaml_on_off():
    seq = rn.parse_sequence(SEQ)
    assert [s.fan for s in seq.steps] == [True, False]
    assert seq.steps[0].duty == 60 and seq.steps[1].duty == 0
    assert seq.channel_limits()["fan_rpm"] == (500.0, None)


def test_unknown_limit_is_rejected():
    with pytest.raises(ValueError):
        rn.parse_sequence("steps: []\nlimits: {pressure_psi: 3}")


def test_calibration_removes_gyro_bias(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    assert rig.runner.state == rn.RUNNING
    assert abs(rig.runner.gyro_bias[0] - (-680 / 131)) < 0.01
    rig.step(0.1)
    assert rig.runner.metrics.gyro_dps < 0.01


def test_clean_run_completes_and_is_logged(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    rig.step(4.0)
    assert rig.runner.state == rn.COMPLETE
    assert rig.sent[-1] == protocol.cmd_power(False)
    conn = sqlite3.connect(str(tmp_path / "t.db"))
    assert conn.execute("SELECT status FROM test_run").fetchone()[0] == "complete"
    assert conn.execute("SELECT COUNT(*) FROM sequence_step WHERE status='complete'").fetchone()[0] == 2
    assert conn.execute("SELECT COUNT(*) FROM channel").fetchone()[0] == len(protocol.CHANNELS)


def test_vibration_redline_aborts(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    rig.step(0.2)
    rig.step(0.02, accel_z=1.9)            # 1 g over baseline, longer than the 3-sample persistence
    assert rig.runner.state == rn.ABORTED
    assert "vibration" in rig.runner.abort_reason
    assert protocol.cmd_abort() in rig.sent
    conn = sqlite3.connect(str(tmp_path / "t.db"))
    kind, channel_id = conn.execute("SELECT kind, channel_id FROM event WHERE kind LIKE 'abort%'").fetchone()
    assert kind == "abort_redline" and channel_id is not None


def test_single_noisy_sample_does_not_abort(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    rig.step(DT * 1.5, accel_z=1.9)        # one sample over the limit
    rig.step(0.2)
    assert rig.runner.state == rn.RUNNING


def test_stalled_fan_aborts_after_settle_time(tmp_path):
    rig = Rig(tmp_path, SEQ.replace("hold_s: 2}", "hold_s: 10}"))
    rig.step(1.1)
    rig.step(5.0, rpm=0)
    assert rig.runner.state == rn.ABORTED
    assert "rpm" in rig.runner.abort_reason


def test_rpm_min_and_max_share_the_fan_rpm_channel():
    seq = rn.parse_sequence(SEQ.replace("rpm_min: 500", "rpm_min: 500\n  rpm_max: 3500"))
    assert seq.channel_limits()["fan_rpm"] == (500.0, 3500.0)


def test_unbelievable_tach_reading_aborts(tmp_path):
    # no 12 V on the fan: the floating tach line reads tens of thousands of rpm
    rig = Rig(tmp_path, SEQ.replace("rpm_min: 500", "rpm_min: 500\n  rpm_max: 3500"))
    rig.step(1.1)
    rig.step(0.2, rpm=47000)
    assert rig.runner.state == rn.ABORTED
    assert "above the" in rig.runner.abort_reason


def test_normal_fan_speeds_pass_both_rpm_limits(tmp_path):
    # spin step held past the 4 s settle time so rpm_min is actually checked
    text = SEQ.replace("rpm_min: 500", "rpm_min: 500\n  rpm_max: 3500").replace("hold_s: 2}", "hold_s: 6}")
    rig = Rig(tmp_path, text)
    rig.step(1.1)
    rig.step(8.0, rpm=2650)
    assert rig.runner.state == rn.COMPLETE


def test_telemetry_loss_aborts(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    rig.step(0.6, send=False)
    assert rig.runner.state == rn.ABORTED
    assert "telemetry" in rig.runner.abort_reason


def test_node_failsafe_flag_aborts(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    rig.step(0.01, status=protocol.STATUS_LINK_ABORT)
    assert rig.runner.state == rn.ABORTED


def test_stale_failsafe_flag_from_before_the_run_is_ignored(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1, status=protocol.STATUS_LINK_ABORT)   # flag still latched from an earlier session
    rig.step(0.2)                                       # fan powered on, flag clears
    assert rig.runner.state == rn.RUNNING
    rig.step(0.01, status=protocol.STATUS_LINK_ABORT)   # a new trip during the run still aborts
    assert rig.runner.state == rn.ABORTED


def test_manual_abort(tmp_path):
    rig = Rig(tmp_path)
    rig.step(1.1)
    rig.runner.abort("operator pressed ABORT")
    assert rig.runner.state == rn.ABORTED
    assert rig.sent[-2:] == [protocol.cmd_abort(), protocol.cmd_power(False)]


def test_each_finished_step_gets_a_summary(tmp_path):
    messages = []
    rig = Rig(tmp_path)
    rig.runner.on_message = messages.append
    rig.step(1.1, rpm=1830)
    rig.step(4.0, rpm=1830)
    summaries = [m for m in messages if " done: " in m]
    assert len(summaries) == 2
    assert summaries[0].startswith("Step 1/2 spin done: 1,830 rpm avg")
    conn = sqlite3.connect(str(tmp_path / "t.db"))
    assert conn.execute("SELECT COUNT(*) FROM event WHERE kind='step_summary'").fetchone()[0] == 2
