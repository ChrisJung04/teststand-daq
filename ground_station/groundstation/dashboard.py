"""Operator dashboard: live plots, link health, sequence control and abort."""
from __future__ import annotations

import collections
import os
import queue
import time

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from . import protocol, runner as rn
from .link import Link
from .storage import RunStore, SampleLogger

PLOT_SECONDS = 10
PLOT_POINTS = PLOT_SECONDS * 250
GUI_PERIOD_MS = 50          # drain packets and run the test runner at 20 Hz
PLOT_EVERY_N_TICKS = 2      # redraw the plots at 10 Hz
MAX_LOG_LINES = 300


class ClickToScrollSpinBox(QtWidgets.QDoubleSpinBox):
    """Ignores the scroll wheel until clicked, so scrolling past it can't change a fault rate."""

    def __init__(self) -> None:
        super().__init__()
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event) -> None:
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()


class ClickToScrollComboBox(QtWidgets.QComboBox):
    """Same idea for the test picker, so scrolling past it can't switch the selected test."""

    def __init__(self) -> None:
        super().__init__()
        self.setFocusPolicy(QtCore.Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, event) -> None:
        if self.hasFocus():
            super().wheelEvent(event)
        else:
            event.ignore()


class Dashboard(QtWidgets.QMainWindow):
    def __init__(self, link: Link, gui_queue: queue.Queue, logger: SampleLogger, store: RunStore,
                 sequence_dir: str, title_suffix: str = "", simulator=None) -> None:
        super().__init__()
        self.link = link
        self.gui_queue = gui_queue
        self.logger = logger
        self.store = store
        self.sequence_dir = sequence_dir
        self.simulator = simulator
        self.runner = rn.TestRunner(link.send, store, self._log,
                                    on_run_change=logger.set_run, stats=lambda: link.stats)
        self.setWindowTitle("Test Stand Ground Station" + title_suffix)
        self.resize(1400, 850)

        self._t = collections.deque(maxlen=PLOT_POINTS)
        self._vib = collections.deque(maxlen=PLOT_POINTS)
        self._gx = collections.deque(maxlen=PLOT_POINTS)
        self._gy = collections.deque(maxlen=PLOT_POINTS)
        self._gz = collections.deque(maxlen=PLOT_POINTS)
        self._rpm = collections.deque(maxlen=PLOT_POINTS)
        self._last_pkt: protocol.Packet | None = None
        self._rate_window = collections.deque(maxlen=1000)
        self._seen_lost = 0
        self._seen_corrupt = 0
        self._last_fault_check = 0.0
        self._tick = 0
        self._board_t0: float | None = None
        self._log_lines: list[str] = []
        self._link_up = True
        self._log_dialog: QtWidgets.QDialog | None = None

        self._build_ui()
        self._load_sequence_list()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._update)
        self.timer.start(GUI_PERIOD_MS)

    # ---------------- UI ----------------
    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        layout = QtWidgets.QHBoxLayout(central)

        # the side panel scrolls instead of stretching the window past the bottom of the screen
        side_widget = QtWidgets.QWidget()
        side = QtWidgets.QVBoxLayout(side_widget)
        side.setContentsMargins(0, 0, 6, 0)
        side_scroll = QtWidgets.QScrollArea()
        side_scroll.setWidget(side_widget)
        side_scroll.setWidgetResizable(True)
        side_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        side_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        side_scroll.setMinimumWidth(430)
        layout.addWidget(side_scroll, 0)

        seq_box = QtWidgets.QGroupBox("Test sequence")
        seq_layout = QtWidgets.QVBoxLayout(seq_box)
        self.seq_combo = ClickToScrollComboBox()
        seq_layout.addWidget(self.seq_combo)
        self.start_btn = QtWidgets.QPushButton("Start")
        self.start_btn.setMinimumHeight(40)
        self.start_btn.clicked.connect(self._start)
        seq_layout.addWidget(self.start_btn)
        self.abort_btn = QtWidgets.QPushButton("ABORT")
        self.abort_btn.setMinimumHeight(70)
        self.abort_btn.setStyleSheet("background-color:#c62828; color:white; font-size:22px; font-weight:bold;")
        self.abort_btn.clicked.connect(self._manual_abort)
        seq_layout.addWidget(self.abort_btn)
        side.addWidget(seq_box)

        state_box = QtWidgets.QGroupBox("Test status")
        state_form = QtWidgets.QFormLayout(state_box)
        self.lbl_state = QtWidgets.QLabel("IDLE")
        self.lbl_state.setStyleSheet("font-weight:bold; font-size:16px;")
        self.lbl_reason = QtWidgets.QLabel("")
        self.lbl_reason.setWordWrap(True)
        self.lbl_reason.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Minimum)
        self.lbl_step = QtWidgets.QLabel("-")
        self.lbl_fan = QtWidgets.QLabel("-")
        self.lbl_rpm = QtWidgets.QLabel("-")
        self.lbl_vib = QtWidgets.QLabel("-")
        self.lbl_temp = QtWidgets.QLabel("-")
        for name, w in [("State", self.lbl_state), ("Step", self.lbl_step), ("Fan", self.lbl_fan),
                        ("Speed", self.lbl_rpm), ("Vibration", self.lbl_vib), ("Temperature", self.lbl_temp)]:
            state_form.addRow(name, w)
        # abort reason gets its own full-width row under State so long messages can wrap
        state_form.insertRow(1, self.lbl_reason)
        side.addWidget(state_box)

        link_box = QtWidgets.QGroupBox("Link health")
        link_form = QtWidgets.QFormLayout(link_box)
        self.lbl_rate = QtWidgets.QLabel("-")
        self.lbl_rx = QtWidgets.QLabel("0")
        self.lbl_lost = QtWidgets.QLabel("0")
        self.lbl_corrupt = QtWidgets.QLabel("0")
        self.lbl_age = QtWidgets.QLabel("-")
        self.lbl_hb = QtWidgets.QLabel("-")
        for name, w in [("Packet rate", self.lbl_rate), ("Received", self.lbl_rx), ("Lost", self.lbl_lost),
                        ("Corrupt", self.lbl_corrupt), ("Last packet", self.lbl_age), ("Node heartbeat", self.lbl_hb)]:
            link_form.addRow(name, w)
        side.addWidget(link_box)

        fault_box = QtWidgets.QGroupBox("Fault injection")
        fault_form = QtWidgets.QFormLayout(fault_box)
        self.spin_drop = ClickToScrollSpinBox()
        self.spin_corrupt = ClickToScrollSpinBox()
        for spin, value in ((self.spin_drop, self.link.injector.drop_rate),
                            (self.spin_corrupt, self.link.injector.corrupt_rate)):
            spin.setRange(0, 100)
            spin.setSuffix(" %")
            spin.setValue(value * 100)
        self.spin_drop.valueChanged.connect(lambda v: setattr(self.link.injector, "drop_rate", v / 100))
        self.spin_corrupt.valueChanged.connect(lambda v: setattr(self.link.injector, "corrupt_rate", v / 100))
        fault_form.addRow("Drop packets", self.spin_drop)
        fault_form.addRow("Corrupt packets", self.spin_corrupt)
        side.addWidget(fault_box)

        log_header = QtWidgets.QHBoxLayout()
        log_header.addWidget(QtWidgets.QLabel("Event log"))
        log_header.addStretch(1)
        open_log_btn = QtWidgets.QPushButton("Open full log")
        open_log_btn.clicked.connect(self._open_log)
        log_header.addWidget(open_log_btn)
        side.addLayout(log_header)
        self.log_list = QtWidgets.QListWidget()
        self.log_list.setMinimumWidth(380)
        self.log_list.setMinimumHeight(120)
        side.addWidget(self.log_list, 1)

        plots = pg.GraphicsLayoutWidget()
        layout.addWidget(plots, 1)
        pg.setConfigOptions(antialias=False)

        self.p_vib = plots.addPlot(row=0, col=0, title="Vibration (g, deviation from 1 g baseline)")
        self.c_vib = self.p_vib.plot(pen=pg.mkPen("#ffb300", width=1.5))
        self.limit_line = pg.InfiniteLine(angle=0, pen=pg.mkPen("#e53935", width=2, style=QtCore.Qt.PenStyle.DashLine))
        self.p_vib.addItem(self.limit_line)
        self.limit_line.hide()

        # axis colors go in the title instead of a legend box, so the key never sits on top of the data
        self.p_gyro = plots.addPlot(row=1, col=0, title=(
            "Rotation rate, bias removed (deg/s) &nbsp;&nbsp;"
            "<span style='color:#ef5350'>&#9632; X</span> &nbsp;"
            "<span style='color:#66bb6a'>&#9632; Y</span> &nbsp;"
            "<span style='color:#42a5f5'>&#9632; Z</span>"))
        self.c_gx = self.p_gyro.plot(pen=pg.mkPen("#ef5350", width=1.2), name="X")
        self.c_gy = self.p_gyro.plot(pen=pg.mkPen("#66bb6a", width=1.2), name="Y")
        self.c_gz = self.p_gyro.plot(pen=pg.mkPen("#42a5f5", width=1.2), name="Z")

        self.p_rpm = plots.addPlot(row=2, col=0, title="Fan speed from tach (rpm)")
        self.c_rpm = self.p_rpm.plot(pen=pg.mkPen("#ab47bc", width=2))
        for p in (self.p_vib, self.p_gyro, self.p_rpm):
            p.showGrid(x=True, y=True, alpha=0.3)
            # draw at most about one point per screen pixel instead of all 2,500
            p.setDownsampling(auto=True, mode="peak")
            p.setClipToView(True)
            p.setLabel("bottom", "time (s)")
        self.p_gyro.setXLink(self.p_vib)
        self.p_rpm.setXLink(self.p_vib)

        QtGui.QShortcut(QtGui.QKeySequence("Space"), self, activated=self._manual_abort)
        if self.simulator is not None:
            QtGui.QShortcut(QtGui.QKeySequence("V"), self, activated=self.simulator.inject_vibration)

    def _load_sequence_list(self) -> None:
        self.seq_combo.clear()
        if os.path.isdir(self.sequence_dir):
            for name in sorted(os.listdir(self.sequence_dir)):
                if name.endswith((".yaml", ".yml")):
                    self.seq_combo.addItem(name)
        # nothing is selected at launch, so a test can't be started by accident
        self.seq_combo.setPlaceholderText("Select a test...")
        self.seq_combo.setCurrentIndex(-1)

    # ---------------- actions ----------------
    def _start(self) -> None:
        name = self.seq_combo.currentText()
        if self.seq_combo.currentIndex() < 0 or not name:
            self._log("Select a test first.")
            return
        # go/no-go: never start a run without live telemetry from the board
        last = self.link.receiver.last_packet_time
        if last is None or time.time() - last > rn.LINK_LOSS_S:
            self._log("Can't start: no telemetry from the board. Check the USB cable.")
            return
        try:
            seq = rn.load_sequence(os.path.join(self.sequence_dir, name))
        except Exception as exc:
            self._log(f"Could not load {name}: {exc}")
            return
        if "vibration_g" in seq.limits:
            self.limit_line.setPos(seq.limits["vibration_g"])
            self.limit_line.show()
        else:
            self.limit_line.hide()
        self._seen_lost = self.link.stats.lost
        self._seen_corrupt = self.link.stats.corrupt
        try:
            self.runner.start(seq, time.time())
        except RuntimeError as exc:
            self._log(str(exc))

    def _manual_abort(self) -> None:
        if self.runner.active:
            self.runner.abort("operator pressed ABORT", "abort_manual")
        else:
            # not running a test, but still make the stand safe
            self.link.send(protocol.cmd_abort())
            self._log("Abort sent (no test running).")

    # ---------------- periodic update ----------------
    def _update(self) -> None:
        now = time.time()
        while True:
            try:
                host_t, pkt = self.gui_queue.get_nowait()
            except queue.Empty:
                break
            self.runner.on_packet(host_t, pkt)
            m = self.runner.metrics
            board_s = pkt.time_ms / 1000.0
            if self._board_t0 is None or board_s < self._board_t0:
                self._board_t0 = board_s      # first packet, or the board restarted
                for d in (self._t, self._vib, self._gx, self._gy, self._gz, self._rpm):
                    d.clear()
            self._t.append(board_s - self._board_t0)
            self._vib.append(m.vibration_g)
            self._gx.append(m.gyro[0])
            self._gy.append(m.gyro[1])
            self._gz.append(m.gyro[2])
            self._rpm.append(m.rpm)
            self._rate_window.append(host_t)
            self._last_pkt = pkt
        self.runner.tick(now)
        link_up = self.link.bridge.port is not None
        if link_up != self._link_up:
            self._link_up = link_up
            self._log("Link restored." if link_up else "Link lost: USB disconnected. Reconnecting...")
        if now - self._last_fault_check >= 1.0:
            self._last_fault_check = now
            self._log_link_faults()
        self._tick += 1
        self._refresh(now, plots=self._tick % PLOT_EVERY_N_TICKS == 0)

    def _log_link_faults(self) -> None:
        stats = self.link.stats
        if not self.runner.active:
            self._seen_lost, self._seen_corrupt = stats.lost, stats.corrupt
            return
        lost = stats.lost - self._seen_lost
        corrupt = stats.corrupt - self._seen_corrupt
        if lost or corrupt:
            text = f"Link: {lost} lost, {corrupt} corrupt packets"
            self.store.event(self.runner.run_id, "link_fault", text)
            self._log(text)
            self._seen_lost, self._seen_corrupt = stats.lost, stats.corrupt

    def _refresh(self, now: float, plots: bool = True) -> None:
        if plots and self._t:
            t = np.fromiter(self._t, float, len(self._t))
            for curve, data in ((self.c_vib, self._vib), (self.c_gx, self._gx), (self.c_gy, self._gy),
                                (self.c_gz, self._gz), (self.c_rpm, self._rpm)):
                curve.setData(t, np.fromiter(data, float, len(data)), skipFiniteCheck=True)

        r = self.runner
        colors = {rn.IDLE: "#555", rn.CALIBRATING: "#f9a825", rn.RUNNING: "#2e7d32",
                  rn.COMPLETE: "#1565c0", rn.ABORTED: "#c62828"}
        self.lbl_state.setText(r.state)
        self.lbl_state.setStyleSheet(f"font-weight:bold; font-size:16px; color:{colors[r.state]};")
        if r.state == rn.ABORTED and r.abort_reason:
            self.lbl_reason.setText(r.abort_reason)
            self.lbl_reason.setStyleSheet("color:#c62828; font-weight:bold;")
        else:
            self.lbl_reason.setText("")
            self.lbl_reason.setStyleSheet("")
        if r.state == rn.RUNNING and r.sequence:
            step = r.sequence.steps[r.step_idx]
            left = max(0.0, step.hold_s - (now - r.step_started))
            self.lbl_step.setText(f"{r.step_idx + 1}/{len(r.sequence.steps)} {step.name} ({left:.0f} s left)")
        else:
            self.lbl_step.setText("-")
        self.start_btn.setEnabled(not r.active and self.seq_combo.currentIndex() >= 0)

        stats = self.link.stats
        self.lbl_rx.setText(str(stats.received))
        self.lbl_lost.setText(str(stats.lost))
        self.lbl_corrupt.setText(str(stats.corrupt))
        while self._rate_window and now - self._rate_window[0] > 1.0:
            self._rate_window.popleft()
        self.lbl_rate.setText(f"{len(self._rate_window)} /s")
        last = self.link.receiver.last_packet_time
        if last is None:
            self.lbl_age.setText("waiting for data")
        else:
            age_ms = max(0.0, (now - last) * 1000)
            self.lbl_age.setText(f"{age_ms:.0f} ms ago")
            self.lbl_age.setStyleSheet("color:#c62828; font-weight:bold;" if age_ms > 500 else "")
        if self.link.bridge.port is None:
            self.lbl_age.setText("LINK LOST, reconnecting...")
            self.lbl_age.setStyleSheet("color:#c62828; font-weight:bold;")

        pkt = self._last_pkt
        if pkt is not None:
            self.lbl_fan.setText(f"{'commanded ON' if pkt.fan_powered else 'off'}, duty {pkt.duty}%")
            self.lbl_rpm.setText(f"{r.metrics.rpm:.0f} rpm")
            self.lbl_vib.setText(f"{r.metrics.vibration_g:.3f} g")
            self.lbl_temp.setText(f"{r.metrics.temp_c:.1f} C")
            self.lbl_hb.setText("FAILSAFE TRIPPED" if pkt.link_abort else
                                ("ok" if pkt.status & protocol.STATUS_HEARTBEAT_OK else "missing"))

    def _open_log(self) -> None:
        if self._log_dialog is None:
            self._log_dialog = QtWidgets.QDialog(self)
            self._log_dialog.setWindowTitle("Event log")
            self._log_dialog.resize(1000, 650)
            box = QtWidgets.QVBoxLayout(self._log_dialog)
            self._log_view = QtWidgets.QPlainTextEdit()
            self._log_view.setReadOnly(True)
            self._log_view.setStyleSheet("font-family:Consolas; font-size:14px;")
            box.addWidget(self._log_view)
        self._log_view.setPlainText("\n".join(self._log_lines))
        self._log_view.moveCursor(QtGui.QTextCursor.MoveOperation.End)
        self._log_dialog.show()
        self._log_dialog.raise_()

    def _log(self, text: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        line = f"{stamp}  {text}"
        self._log_lines.append(line)
        if self._log_dialog is not None and self._log_dialog.isVisible():
            self._log_view.appendPlainText(line)
        self.log_list.addItem(line)
        while self.log_list.count() > MAX_LOG_LINES:
            self.log_list.takeItem(0)
        self.log_list.scrollToBottom()

    def closeEvent(self, event) -> None:
        if self.runner.active:
            self.runner.abort("dashboard closed", "abort_manual")
        self.timer.stop()
        self.link.stop()
        self.logger.stop()
        super().closeEvent(event)
