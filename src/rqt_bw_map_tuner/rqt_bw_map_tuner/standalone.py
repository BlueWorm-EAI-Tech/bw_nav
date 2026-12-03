"""Standalone window for fast iteration without loading all of rqt."""

from __future__ import annotations

import signal
import sys


def main(args=None):
    from PyQt5.QtWidgets import QApplication

    from .panel import MapTunerPanel

    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QApplication(sys.argv if args is None else list(args))
    app.setApplicationName("BW Map Tuner")
    app.setApplicationDisplayName("BW Map Tuner")
    panel = MapTunerPanel(None)
    panel.setWindowTitle("BW Map Tuner — 三维一致性地图 → PGM")
    panel.resize(1280, 840)
    panel.show()
    try:
        return app.exec_()
    finally:
        panel.shutdown()


if __name__ == "__main__":
    sys.exit(main())
