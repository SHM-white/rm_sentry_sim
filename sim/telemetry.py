"""
Real-Time Telemetry Publisher (UDP JSON for PlotJuggler / Foxglove / live_plot.py & optional CSV log).
"""

from __future__ import annotations

import csv
import json
import socket
from pathlib import Path
from typing import Any


class TelemetryPublisher:
    def __init__(
        self,
        udp_host: str = "127.0.0.1",
        udp_port: int = 9870,
        udp_enabled: bool = True,
        csv_path: Path | None = None,
    ) -> None:
        self.udp_enabled = udp_enabled
        self.addr = (udp_host, int(udp_port))
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if udp_enabled else None
        self._csv_file = None
        self._csv_writer = None
        if csv_path is not None:
            csv_path.parent.mkdir(parents=True, exist_ok=True)
            self._csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            self._csv_writer = None

    def publish(self, record: dict[str, Any]) -> None:
        if self._sock is not None:
            try:
                payload = json.dumps(record, separators=(",", ":")).encode("utf-8")
                self._sock.sendto(payload, self.addr)
            except OSError:
                pass
        if self._csv_file is not None:
            if self._csv_writer is None:
                self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=list(record.keys()))
                self._csv_writer.writeheader()
            self._csv_writer.writerow(record)

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        if self._csv_file is not None:
            self._csv_file.close()
            self._csv_file = None
