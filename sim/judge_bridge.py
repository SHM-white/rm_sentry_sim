#!/usr/bin/env python3
"""
Launcher wrapper for RM-XTYF-JudgeSystem's PySide6 control panel inside MuJoCo HIL.

- Imports `rm_judge_sim` from RM-XTYF-JudgeSystem without modifying that repository.
- Keeps the virtual referee PTY path (default: /tmp/rm_sentry_ref_host) pinned in the
  port selector even after clicking Refresh.
- Optionally auto-connects and starts periodic RoboMaster 2027 V1.0.0 transmission.
- Handles SIGINT / SIGTERM cleanly so SimulatorWorker joins before exit.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import signal
import sys
import time


DEFAULT_JUDGE_ROOT = Path("/home/shm-white/RM-XTYF-JudgeSystem")


def _resolve_judge_root(cli_root: str | None) -> Path:
    raw = cli_root or os.environ.get("RM_JUDGE_SYSTEM") or str(DEFAULT_JUDGE_ROOT)
    return Path(raw).resolve()


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="MuJoCo HIL bridge launcher for RM-XTYF-JudgeSystem GUI")
    parser.add_argument("--port", default="/tmp/rm_sentry_ref_host", help="Virtual referee serial port (host side)")
    parser.add_argument(
        "--auto-connect",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Automatically connect to --port once ready",
    )
    parser.add_argument(
        "--auto-start",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Automatically start periodic sending of checked messages after connect",
    )
    parser.add_argument("--robot-id", type=int, default=7, help="Initial simulated robot ID (default: 7 red sentry)")
    parser.add_argument("--game-type", type=int, default=4, help="Initial game type (default: 4 RMUL 3V3)")
    parser.add_argument("--judge-root", default=None, help="Path to RM-XTYF-JudgeSystem repository")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    judge_root = _resolve_judge_root(args.judge_root)
    if not (judge_root / "rm_judge_sim" / "gui.py").is_file():
        print(f"[judge_bridge] 未找到 RM-XTYF-JudgeSystem: {judge_root}", file=sys.stderr, flush=True)
        return 1

    if str(judge_root) not in sys.path:
        sys.path.insert(0, str(judge_root))

    from PySide6.QtCore import QSignalBlocker, QTimer
    from PySide6.QtWidgets import QApplication
    from rm_judge_sim.gui import MainWindow
    from rm_judge_sim.protocol import PROTOCOL_VERSION, PROTOCOL_YEAR

    class SimJudgeWindow(MainWindow):
        def __init__(self, pinned_port: str) -> None:
            self._pinned_port = pinned_port
            super().__init__()
            self.setWindowTitle(
                f"巡天御风 · 裁判协议模拟器 {PROTOCOL_YEAR} V{PROTOCOL_VERSION} [MuJoCo HIL]"
            )
            self._ensure_pinned_port()

        def _ensure_pinned_port(self) -> None:
            if not self._pinned_port:
                return
            with QSignalBlocker(self.port_combo):
                if self.port_combo.findText(self._pinned_port) < 0:
                    self.port_combo.insertItem(0, self._pinned_port)
                if not self.port_combo.currentText().strip():
                    self.port_combo.setCurrentText(self._pinned_port)

        def _refresh_ports(self) -> None:
            current = self.port_combo.currentText()
            super()._refresh_ports()
            with QSignalBlocker(self.port_combo):
                if self._pinned_port and self.port_combo.findText(self._pinned_port) < 0:
                    self.port_combo.insertItem(0, self._pinned_port)
                if current:
                    self.port_combo.setCurrentText(current)
                elif self._pinned_port:
                    self.port_combo.setCurrentText(self._pinned_port)

    app = QApplication.instance() or QApplication(sys.argv[:1])
    window = SimJudgeWindow(args.port)
    window.show()

    stop_requested = [False]

    def _on_signal(_signum: int, _frame: object) -> None:
        stop_requested[0] = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    stop_timer = QTimer(window)
    stop_timer.setInterval(150)

    def _check_stop() -> None:
        if stop_requested[0]:
            stop_timer.stop()
            window.close()
            app.quit()

    stop_timer.timeout.connect(_check_stop)
    stop_timer.start()

    if args.auto_connect and args.port:
        start_deadline = time.monotonic() + 10.0
        init_done = [False]
        is_loop = args.port.startswith("loop://")
        init_timer = QTimer(window)
        init_timer.setInterval(50)

        def _try_auto_init() -> None:
            if init_done[0] or stop_requested[0]:
                init_timer.stop()
                return
            if window.worker.simulator is None:
                return
            if not is_loop and not os.path.exists(args.port):
                if time.monotonic() >= start_deadline:
                    init_done[0] = True
                    init_timer.stop()
                    window._show_error(f"等待虚拟裁判串口超时：{args.port}")
                return
            init_done[0] = True
            init_timer.stop()
            window.worker.submit("set_identity", int(args.robot_id), int(args.game_type))
            window.port_combo.setCurrentText(args.port)
            window.worker.submit("connect", args.port)
            if args.auto_start:
                enabled_ids = window._enabled_ids()
                if enabled_ids:
                    window.worker.submit("start", enabled_ids)
                window._show_notice(
                    f"已自动连接 {args.port} 并开始周期发送裁判系统数据 (RM2027 V1.0.0)。"
                )
            else:
                window._show_notice(f"已自动连接 {args.port}（未自动开启周期发送）。")

        init_timer.timeout.connect(_try_auto_init)
        init_timer.start()

    return int(app.exec())


if __name__ == "__main__":
    raise SystemExit(main())
