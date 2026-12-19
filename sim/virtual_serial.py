#!/usr/bin/env python3
"""
Virtual serial port pair with configurable FIFO delay queue for MCU <-> MPC closed-loop simulation.

Creates two Linux pseudo-terminals (PTYs) in raw mode and exposes stable symlinks:
  - /tmp/rm_sentry_mcu  (MCU / MuJoCo controller side)
  - /tmp/rm_sentry_mpc  (Upper-computer MPC / RM2026-AutoAim side)

Both symlinks resolve to character devices (S_ISCHR), making them directly compatible
with RM2026-AutoAim's io::ReconnectingSerial and standard termios serial libraries.
"""

from __future__ import annotations

import collections
import fcntl
import os
import pty
import selectors
import termios
import threading
import time
import tty
from pathlib import Path


def _set_raw_nonblock(fd: int) -> None:
    tty.setraw(fd, termios.TCSANOW)
    attrs = termios.tcgetattr(fd)
    # Disable echo and canonical processing completely
    attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                  termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB)
    attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)


class VirtualSerialBridge:
    """
    Bidirectional PTY bridge with independent timestamped FIFO delay queues:
      - rx_delay_ms: delay from MPC -> MCU (simulates MPC solve + UART downlink latency)
      - tx_delay_ms: delay from MCU -> MPC (simulates telemetry uplink latency)
    """

    def __init__(
        self,
        mcu_link: str = "/tmp/rm_sentry_mcu",
        mpc_link: str = "/tmp/rm_sentry_mpc",
        rx_delay_ms: float = 0.0,
        tx_delay_ms: float = 0.0,
        clocked: bool = False,
        max_queue_bytes: int = 0,
    ) -> None:
        self.mcu_link = Path(mcu_link)
        self.mpc_link = Path(mpc_link)
        self._lock = threading.Lock()
        self._rx_delay_s = max(0.0, float(rx_delay_ms) * 1e-3)
        self._tx_delay_s = max(0.0, float(tx_delay_ms) * 1e-3)
        self._max_queue_bytes = max(0, int(max_queue_bytes))

        self._mcu_master, self._mcu_slave = pty.openpty()
        self._mpc_master, self._mpc_slave = pty.openpty()
        for fd in (self._mcu_master, self._mcu_slave, self._mpc_master, self._mpc_slave):
            _set_raw_nonblock(fd)

        self.mcu_slave_name = os.ttyname(self._mcu_slave)
        self.mpc_slave_name = os.ttyname(self._mpc_slave)

        self._create_symlink(self.mcu_slave_name, self.mcu_link)
        self._create_symlink(self.mpc_slave_name, self.mpc_link)

        # Queues store (deliver_at_monotonic_s, bytes)
        self._mpc_to_mcu: collections.deque[tuple[float, bytes]] = collections.deque()
        self._mcu_to_mpc: collections.deque[tuple[float, bytes]] = collections.deque()
        self._mpc_to_mcu_bytes = 0
        self._mcu_to_mpc_bytes = 0

        self.bytes_mpc_to_mcu = 0
        self.bytes_mcu_to_mpc = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="VirtualSerialBridge", daemon=True)
        if not clocked:
            self._thread.start()

    def _enqueue(self, is_rx: bool, deliver_t: float, chunk: bytes) -> None:
        queue = self._mpc_to_mcu if is_rx else self._mcu_to_mpc
        queue.append((deliver_t, chunk))
        if is_rx:
            self._mpc_to_mcu_bytes += len(chunk)
            if self._max_queue_bytes > 0:
                while self._mpc_to_mcu_bytes > self._max_queue_bytes and len(queue) > 1:
                    _, dropped = queue.popleft()
                    self._mpc_to_mcu_bytes -= len(dropped)
        else:
            self._mcu_to_mpc_bytes += len(chunk)
            if self._max_queue_bytes > 0:
                while self._mcu_to_mpc_bytes > self._max_queue_bytes and len(queue) > 1:
                    _, dropped = queue.popleft()
                    self._mcu_to_mpc_bytes -= len(dropped)

    def step(self, now: float) -> None:
        """Poll and deliver on the shared plant/firmware clock (no host thread)."""
        for fd, is_rx, delay in ((self._mpc_master, True, self._rx_delay_s),
                                 (self._mcu_master, False, self._tx_delay_s)):
            while True:
                try:
                    chunk = os.read(fd, 4096)
                except (BlockingIOError, OSError):
                    break
                if not chunk:
                    break
                self._enqueue(is_rx, now + delay, chunk)
        self._flush_queue(self._mpc_to_mcu, self._mcu_master, now, is_rx=True)
        self._flush_queue(self._mcu_to_mpc, self._mpc_master, now, is_rx=False)

    @staticmethod
    def _create_symlink(target: str, link_path: Path) -> None:
        if link_path.exists() or link_path.is_symlink():
            link_path.unlink()
        os.symlink(target, link_path)

    def set_delay_ms(self, rx_delay_ms: float, tx_delay_ms: float | None = None) -> None:
        with self._lock:
            self._rx_delay_s = max(0.0, float(rx_delay_ms) * 1e-3)
            if tx_delay_ms is not None:
                self._tx_delay_s = max(0.0, float(tx_delay_ms) * 1e-3)

    def get_delay_ms(self) -> tuple[float, float]:
        with self._lock:
            return self._rx_delay_s * 1e3, self._tx_delay_s * 1e3

    def _run(self) -> None:
        sel = selectors.DefaultSelector()
        sel.register(self._mcu_master, selectors.EVENT_READ, data="mcu")
        sel.register(self._mpc_master, selectors.EVENT_READ, data="mpc")

        write_stalled = False
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                next_due = None
                if self._mpc_to_mcu:
                    next_due = self._mpc_to_mcu[0][0]
                if self._mcu_to_mpc and (next_due is None or self._mcu_to_mpc[0][0] < next_due):
                    next_due = self._mcu_to_mpc[0][0]
                if write_stalled and next_due is not None and next_due <= now:
                    timeout = 0.01
                else:
                    timeout = 0.02 if next_due is None else max(0.0005, min(next_due - now, 0.02))

                events = sel.select(timeout=timeout)
                now = time.monotonic()
                with self._lock:
                    rx_delay = self._rx_delay_s
                    tx_delay = self._tx_delay_s

                for key, _ in events:
                    try:
                        chunk = os.read(key.fd, 4096)
                    except BlockingIOError:
                        chunk = b""
                    except OSError:
                        chunk = b""
                    if not chunk:
                        continue
                    if key.data == "mpc":
                        self._enqueue(True, now + rx_delay, chunk)
                    else:
                        self._enqueue(False, now + tx_delay, chunk)

                mcu_stalled = self._flush_queue(self._mpc_to_mcu, self._mcu_master, now, is_rx=True)
                mpc_stalled = self._flush_queue(self._mcu_to_mpc, self._mpc_master, now, is_rx=False)
                write_stalled = mcu_stalled or mpc_stalled
        finally:
            sel.close()

    def _flush_queue(
        self,
        queue: collections.deque[tuple[float, bytes]],
        dst_fd: int,
        now: float,
        is_rx: bool,
    ) -> bool:
        while queue and queue[0][0] <= now:
            deliver_t, payload = queue[0]
            try:
                written = os.write(dst_fd, payload)
                if written <= 0:
                    break
                if is_rx:
                    self.bytes_mpc_to_mcu += written
                    self._mpc_to_mcu_bytes -= written
                else:
                    self.bytes_mcu_to_mpc += written
                    self._mcu_to_mpc_bytes -= written
                if written < len(payload):
                    queue[0] = (deliver_t, payload[written:])
                    break
                queue.popleft()
            except BlockingIOError:
                return True
            except OSError:
                _, dropped = queue.popleft()
                if is_rx:
                    self._mpc_to_mcu_bytes -= len(dropped)
                else:
                    self._mcu_to_mpc_bytes -= len(dropped)
        return False

    def close(self) -> None:
        if self._stop.is_set():
            return
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        for fd in (self._mcu_master, self._mcu_slave, self._mpc_master, self._mpc_slave):
            try:
                os.close(fd)
            except OSError:
                pass
        for link in (self.mcu_link, self.mpc_link):
            try:
                if link.is_symlink() or link.exists():
                    link.unlink()
            except OSError:
                pass

    def __enter__(self) -> "VirtualSerialBridge":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()
