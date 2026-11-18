"""SQLite storage following the project ERD (test_run, channel, sample, sequence_step, event).

The database runs in WAL mode so the dashboard can read while the logger writes.
Samples are written by a background thread in batches; runs, steps and events are
written immediately by the test runner on its own connection.
"""
from __future__ import annotations

import queue
import sqlite3
import threading
import time

from . import protocol

SCHEMA = """
CREATE TABLE IF NOT EXISTS test_run (
    run_id        INTEGER PRIMARY KEY,
    name          TEXT,
    config_yaml   TEXT,
    started_utc   TEXT,
    ended_utc     TEXT,
    status        TEXT,
    abort_reason  TEXT
);
CREATE TABLE IF NOT EXISTS channel (
    channel_id    INTEGER PRIMARY KEY,
    run_id        INTEGER REFERENCES test_run(run_id),
    name          TEXT,
    units         TEXT,
    scale         REAL,
    redline_min   REAL,
    redline_max   REAL
);
CREATE TABLE IF NOT EXISTS sample (
    sample_id     INTEGER PRIMARY KEY,
    run_id        INTEGER REFERENCES test_run(run_id),
    channel_id    INTEGER REFERENCES channel(channel_id),
    seq           INTEGER,
    t_board_us    INTEGER,
    t_host_utc    REAL,
    value         REAL
);
CREATE TABLE IF NOT EXISTS sequence_step (
    step_id       INTEGER PRIMARY KEY,
    run_id        INTEGER REFERENCES test_run(run_id),
    idx           INTEGER,
    name          TEXT,
    hold_s        REAL,
    started_utc   TEXT,
    status        TEXT
);
CREATE TABLE IF NOT EXISTS event (
    event_id      INTEGER PRIMARY KEY,
    run_id        INTEGER REFERENCES test_run(run_id),
    channel_id    INTEGER REFERENCES channel(channel_id),
    step_id       INTEGER REFERENCES sequence_step(step_id),
    t_host_utc    REAL,
    kind          TEXT,
    detail        TEXT
);
CREATE INDEX IF NOT EXISTS idx_sample_run ON sample(run_id, channel_id);
"""

# Scale converts raw counts to engineering units (value = raw * scale)
CHANNEL_SCALES = {
    "accel_x": 1 / protocol.ACCEL_LSB_PER_G,
    "accel_y": 1 / protocol.ACCEL_LSB_PER_G,
    "accel_z": 1 / protocol.ACCEL_LSB_PER_G,
    "temp": 1 / 340.0,
    "gyro_x": 1 / protocol.GYRO_LSB_PER_DPS,
    "gyro_y": 1 / protocol.GYRO_LSB_PER_DPS,
    "gyro_z": 1 / protocol.GYRO_LSB_PER_DPS,
    "fan_rpm": 1.0,
}


def utc_now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def connect(path: str) -> sqlite3.Connection:
    conn = sqlite3.connect(path, check_same_thread=False)
    conn.execute("PRAGMA journal_mode=WAL")
    conn.execute("PRAGMA foreign_keys=ON")
    conn.executescript(SCHEMA)
    conn.commit()
    return conn


class RunStore:
    """Run, channel, step and event records (used by the test runner)."""

    def __init__(self, path: str) -> None:
        self.conn = connect(path)

    def start_run(self, name: str, config_yaml: str, limits: dict[str, tuple[float | None, float | None]]) -> tuple[int, dict[str, int]]:
        cur = self.conn.execute(
            "INSERT INTO test_run (name, config_yaml, started_utc, status) VALUES (?, ?, ?, 'running')",
            (name, config_yaml, utc_now()))
        run_id = cur.lastrowid
        channel_ids = {}
        for ch_name, units in protocol.CHANNELS:
            lo, hi = limits.get(ch_name, (None, None))
            cur = self.conn.execute(
                "INSERT INTO channel (run_id, name, units, scale, redline_min, redline_max) VALUES (?, ?, ?, ?, ?, ?)",
                (run_id, ch_name, units, CHANNEL_SCALES[ch_name], lo, hi))
            channel_ids[ch_name] = cur.lastrowid
        self.conn.commit()
        return run_id, channel_ids

    def end_run(self, run_id: int, status: str, abort_reason: str | None) -> None:
        self.conn.execute("UPDATE test_run SET ended_utc=?, status=?, abort_reason=? WHERE run_id=?",
                          (utc_now(), status, abort_reason, run_id))
        self.conn.commit()

    def start_step(self, run_id: int, idx: int, name: str, hold_s: float) -> int:
        cur = self.conn.execute(
            "INSERT INTO sequence_step (run_id, idx, name, hold_s, started_utc, status) VALUES (?, ?, ?, ?, ?, 'running')",
            (run_id, idx, name, hold_s, utc_now()))
        self.conn.commit()
        return cur.lastrowid

    def end_step(self, step_id: int, status: str) -> None:
        self.conn.execute("UPDATE sequence_step SET status=? WHERE step_id=?", (status, step_id))
        self.conn.commit()

    def event(self, run_id: int | None, kind: str, detail: str,
              channel_id: int | None = None, step_id: int | None = None) -> None:
        self.conn.execute(
            "INSERT INTO event (run_id, channel_id, step_id, t_host_utc, kind, detail) VALUES (?, ?, ?, ?, ?, ?)",
            (run_id, channel_id, step_id, time.time(), kind, detail))
        self.conn.commit()


class SampleLogger(threading.Thread):
    """Writes every reading of the active run to the sample table in batches."""

    BATCH_PERIOD_S = 0.25

    def __init__(self, path: str, packets: queue.Queue) -> None:
        super().__init__(name="db-logger", daemon=True)
        self.path = path
        self.packets = packets
        self.running = True
        self._lock = threading.Lock()
        self._run_id: int | None = None
        self._channel_ids: dict[str, int] = {}
        self.rows_written = 0

    def set_run(self, run_id: int | None, channel_ids: dict[str, int] | None = None) -> None:
        with self._lock:
            self._run_id = run_id
            self._channel_ids = channel_ids or {}

    def run(self) -> None:
        conn = connect(self.path)
        rows = []
        last_flush = time.monotonic()
        while self.running:
            try:
                host_t, pkt = self.packets.get(timeout=0.1)
                with self._lock:
                    run_id, ids = self._run_id, self._channel_ids
                if run_id is not None:
                    values = pkt.engineering()
                    t_board_us = pkt.time_ms * 1000
                    for name, _units in protocol.CHANNELS:
                        rows.append((run_id, ids[name], pkt.seq, t_board_us, host_t, values[name]))
            except queue.Empty:
                pass
            if rows and time.monotonic() - last_flush >= self.BATCH_PERIOD_S:
                conn.executemany(
                    "INSERT INTO sample (run_id, channel_id, seq, t_board_us, t_host_utc, value) VALUES (?, ?, ?, ?, ?, ?)",
                    rows)
                conn.commit()
                self.rows_written += len(rows)
                rows.clear()
                last_flush = time.monotonic()
        if rows:
            conn.executemany(
                "INSERT INTO sample (run_id, channel_id, seq, t_board_us, t_host_utc, value) VALUES (?, ?, ?, ?, ?, ?)",
                rows)
            conn.commit()
        conn.close()

    def stop(self) -> None:
        self.running = False
