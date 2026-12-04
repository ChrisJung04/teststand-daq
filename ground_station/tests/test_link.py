"""End-to-end: simulated sensor node -> serial bridge -> UDP -> receiver, with fault injection."""
import queue
import time

from groundstation import protocol
from groundstation.link import FaultInjector, Link
from groundstation.simulator import SimulatedBoard

PORT = 47123


def run_link(seconds, injector, port_offset=0):
    board = SimulatedBoard(seed=3)
    out = queue.Queue()
    link = Link(board, injector, [out], udp_port=PORT + port_offset)
    link.receiver.stats.WARMUP_PACKETS = 0
    link.start()
    time.sleep(seconds)
    link.stop()
    packets = []
    while not out.empty():
        packets.append(out.get()[1])
    return link, board, packets


def test_clean_link_delivers_250_hz_without_loss():
    link, _, packets = run_link(1.0, FaultInjector())
    assert 200 <= len(packets) <= 300
    assert link.stats.lost == 0 and link.stats.corrupt == 0


def test_injected_faults_are_detected():
    link, _, _ = run_link(2.0, FaultInjector(drop_rate=0.05, corrupt_rate=0.05), port_offset=1)
    inj = link.injector
    assert inj.dropped > 0 and inj.corrupted > 0
    # frames still in flight when the link stops can't be counted, so allow a small tail
    assert abs(link.stats.corrupt - inj.corrupted) <= 2
    assert abs(link.stats.lost - (inj.dropped + inj.corrupted)) <= 3


def test_node_failsafe_cuts_fan_when_heartbeat_stops():
    board = SimulatedBoard(seed=4)
    board.write(protocol.cmd_power(True))
    board.write(protocol.cmd_duty(80))
    assert board.powered
    deadline = time.monotonic() + 0.8           # no heartbeat for longer than 500 ms
    while time.monotonic() < deadline:
        board.read(64)
    assert not board.powered and board.link_abort


class UnpluggedBoard(SimulatedBoard):
    """A simulated board whose USB cable gets pulled after a set number of reads."""

    def __init__(self, reads_before_unplug, **kw):
        super().__init__(**kw)
        self.reads_left = reads_before_unplug

    def read(self, size=1):
        self.reads_left -= 1
        if self.reads_left < 0:
            raise OSError("device disconnected")
        return super().read(size)


def test_link_reconnects_after_cable_is_pulled():
    out = queue.Queue()
    link = Link(UnpluggedBoard(50, seed=5), FaultInjector(), [out], udp_port=PORT + 2,
                reopen=lambda: SimulatedBoard(seed=6))
    link.start()
    time.sleep(1.5)
    out.queue.clear()
    time.sleep(0.5)
    link.stop()
    assert link.bridge.reconnects == 1
    assert not out.empty()          # packets flow again after the reconnect
