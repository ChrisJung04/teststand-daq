"""Entry point: python -m groundstation [--port COM5] [--inject-drop 0.05] [--inject-corrupt 0.05] [--simulate]"""
from __future__ import annotations

import argparse
import os
import queue
import sys

from .link import FaultInjector, Link, open_serial
from .storage import RunStore, SampleLogger

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="groundstation", description="Test stand ground station")
    parser.add_argument("--port", help="serial port, e.g. COM5 (auto-detects the ST-Link if omitted)")
    parser.add_argument("--inject-drop", type=float, default=0.0, metavar="RATE",
                        help="fraction of packets to drop on purpose, e.g. 0.05")
    parser.add_argument("--inject-corrupt", type=float, default=0.0, metavar="RATE",
                        help="fraction of packets to corrupt on purpose, e.g. 0.05")
    parser.add_argument("--db", default=os.path.join(ROOT, "data", "teststand.db"), help="SQLite database file")
    parser.add_argument("--sequences", default=os.path.join(ROOT, "sequences"), help="folder of YAML test sequences")
    parser.add_argument("--simulate", action="store_true", help="run against the software sensor node instead of hardware")
    args = parser.parse_args(argv)

    os.makedirs(os.path.dirname(os.path.abspath(args.db)), exist_ok=True)

    simulator = None
    reopen = None
    if args.simulate:
        from .simulator import SimulatedBoard
        simulator = SimulatedBoard()
        port = simulator
    else:
        try:
            port = open_serial(args.port)
        except Exception as exc:
            print(f"Could not open serial port: {exc}", file=sys.stderr)
            return 1
        # after a pulled cable, look for the board again (it may come back on a different COM port)
        reopen = lambda: open_serial(args.port)

    gui_queue: queue.Queue = queue.Queue()
    db_queue: queue.Queue = queue.Queue()
    injector = FaultInjector(drop_rate=args.inject_drop, corrupt_rate=args.inject_corrupt)
    link = Link(port, injector, [gui_queue, db_queue], reopen=reopen)
    logger = SampleLogger(args.db, db_queue)
    store = RunStore(args.db)

    from pyqtgraph.Qt import QtWidgets
    from .dashboard import Dashboard

    app = QtWidgets.QApplication(sys.argv)
    link.start()
    logger.start()
    suffix = "  [SIMULATED SENSOR NODE]" if simulator else f"  [{getattr(port, 'port', '')}]"
    window = Dashboard(link, gui_queue, logger, store, args.sequences, suffix, simulator)
    window.showMaximized()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
