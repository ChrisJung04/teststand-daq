"""Serial link to the sensor node.

Data path (Design Spec, Figure 1):
    serial port -> SerialBridge -> FaultInjector -> UDP (localhost) -> Receiver -> consumers

The UDP hop separates reading the port from validating the data, and it is where
fault injection sits: the injector can drop or corrupt frames before the receiver
sees them, exactly like a bad link would.
"""
from __future__ import annotations

import queue
import random
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

from . import protocol

UDP_HOST = "127.0.0.1"
UDP_PORT = 47001
HEARTBEAT_PERIOD_S = 0.1   # firmware cuts the fan after 500 ms of silence
RECONNECT_PERIOD_S = 1.0   # how often to retry the serial port after the cable is pulled


@dataclass
class FaultInjector:
    drop_rate: float = 0.0
    corrupt_rate: float = 0.0
    dropped: int = 0
    corrupted: int = 0
    _rng: random.Random = field(default_factory=random.Random)

    def apply(self, frame: bytes) -> bytes | None:
        """Return the frame to forward, a corrupted copy, or None to drop it."""
        if self.drop_rate and self._rng.random() < self.drop_rate:
            self.dropped += 1
            return None
        if self.corrupt_rate and self._rng.random() < self.corrupt_rate:
            self.corrupted += 1
            data = bytearray(frame)
            idx = self._rng.randrange(2, len(data))      # leave the sync word so it reaches the CRC check
            data[idx] ^= 1 << self._rng.randrange(8)
            return bytes(data)
        return frame


class SerialBridge(threading.Thread):
    """Reads the serial port, splits frames, and forwards them over UDP.

    If the port fails (USB cable pulled) and a reopen function was given, the bridge keeps
    retrying once a second until the board is back, so the ground station doesn't need a restart.
    """

    def __init__(self, port, injector: FaultInjector, udp_port: int = UDP_PORT,
                 reopen: Callable[[], object] | None = None,
                 on_reconnect: Callable[[], None] | None = None) -> None:
        super().__init__(name="serial-bridge", daemon=True)
        self.port = port
        self.reopen = reopen
        self.on_reconnect = on_reconnect or (lambda: None)
        self.reconnects = 0
        self.injector = injector
        self.parser = protocol.FrameParser()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = (UDP_HOST, udp_port)
        self.write_lock = threading.Lock()
        self.running = True
        self.error: str | None = None

    def run(self) -> None:
        while self.running:
            if self.port is None:
                self._try_reconnect()
                continue
            try:
                waiting = getattr(self.port, "in_waiting", 0)
                data = self.port.read(waiting or 1)
            except Exception as exc:          # unplugged cable, port closed
                self.error = str(exc)
                if self.reopen is None:
                    break
                self._drop_port()
                continue
            if not data:
                continue
            for frame in self.parser.feed(data):
                out = self.injector.apply(frame)
                if out is not None:
                    self.sock.sendto(out, self.addr)

    def _drop_port(self) -> None:
        with self.write_lock:
            try:
                self.port.close()
            except Exception:
                pass
            self.port = None

    def _try_reconnect(self) -> None:
        try:
            port = self.reopen()
        except Exception as exc:
            self.error = f"link lost, retrying ({exc})"
            time.sleep(RECONNECT_PERIOD_S)
            return
        with self.write_lock:
            self.port = port
        self.parser = protocol.FrameParser()   # don't splice old bytes onto the new stream
        self.on_reconnect()
        self.reconnects += 1
        self.error = None

    def send(self, command: bytes) -> None:
        with self.write_lock:
            if self.port is None:
                return                         # no link; the board's failsafe keeps the fan off
            try:
                self.port.write(command)
            except Exception as exc:
                self.error = str(exc)

    def stop(self) -> None:
        self.running = False


class Heartbeat(threading.Thread):
    """Keeps the firmware's loss-of-link failsafe from tripping while we are connected."""

    def __init__(self, bridge: SerialBridge) -> None:
        super().__init__(name="heartbeat", daemon=True)
        self.bridge = bridge
        self.running = True

    def run(self) -> None:
        while self.running:
            self.bridge.send(protocol.cmd_heartbeat())
            time.sleep(HEARTBEAT_PERIOD_S)

    def stop(self) -> None:
        self.running = False


class Receiver(threading.Thread):
    """Validates frames (CRC + sequence gaps) and fans good packets out to every consumer queue."""

    def __init__(self, consumers: list[queue.Queue], udp_port: int = UDP_PORT) -> None:
        super().__init__(name="receiver", daemon=True)
        self.consumers = consumers
        self.stats = protocol.LinkStats()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_HOST, udp_port))
        self.sock.settimeout(0.2)
        self.running = True
        self.last_packet_time: float | None = None

    def run(self) -> None:
        while self.running:
            try:
                frame, _ = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            except OSError:
                break
            pkt = self.stats.check(frame)
            if pkt is None:
                continue
            now = time.time()
            self.last_packet_time = now
            for q in self.consumers:
                q.put((now, pkt))

    def stop(self) -> None:
        self.running = False
        self.sock.close()


class Link:
    """Owns the bridge, heartbeat and receiver threads for one connection."""

    def __init__(self, port, injector: FaultInjector, consumers: list[queue.Queue],
                 udp_port: int = UDP_PORT, reopen: Callable[[], object] | None = None) -> None:
        self.injector = injector
        self.receiver = Receiver(consumers, udp_port)
        self.bridge = SerialBridge(port, injector, udp_port, reopen,
                                   on_reconnect=self.receiver.stats.restart_warmup)
        self.heartbeat = Heartbeat(self.bridge)

    def start(self) -> None:
        self.receiver.start()
        self.bridge.start()
        self.heartbeat.start()

    def send(self, command: bytes) -> None:
        self.bridge.send(command)

    @property
    def stats(self) -> protocol.LinkStats:
        return self.receiver.stats

    def stop(self) -> None:
        # stop the heartbeat first so the board's failsafe can take over if the abort is missed
        self.heartbeat.stop()
        self.bridge.send(protocol.cmd_abort())
        self.bridge.stop()
        self.receiver.stop()
        try:
            self.bridge.port.close()
        except Exception:
            pass


def open_serial(port_name: str | None):
    """Open the Nucleo's ST-Link virtual COM port (auto-detected if no name is given)."""
    import serial
    from serial.tools import list_ports

    if port_name is None:
        candidates = [p.device for p in list_ports.comports()
                      if "STLink" in (p.description or "") or "STMicro" in (p.manufacturer or "")]
        if not candidates:
            ports = ", ".join(p.device for p in list_ports.comports()) or "none"
            raise RuntimeError(f"No ST-Link serial port found (ports: {ports}). Use --port COMx.")
        port_name = candidates[0]
    port = serial.Serial(port_name, 115200, timeout=0.05)
    port.reset_input_buffer()     # drop bytes queued before we connected
    return port
