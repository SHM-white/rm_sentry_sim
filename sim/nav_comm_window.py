#!/usr/bin/env python3
"""
Simulated Decision/Navigation UART Communication Window for MuJoCo HIL.

Connects to the host end of the sentry_gimbal navigation UART (/tmp/rm_sentry_nav_host):
- TX (Decision/Nav -> Gimbal MCU): 9-byte `AA 06 vx vy wz XOR` velocity commands
  (single-shot or periodic 10/20/50 Hz) plus arbitrary raw HEX frames.
- RX (Gimbal MCU -> Decision/Nav): streams forwarded RoboMaster 2027 V1.0.0 referee
  frames (forwarded from Chassis MCU -> Interboard -> Gimbal MCU -> navigation UART),
  decodes all 16 commands, displays live summary & scrollable log, and writes logs to file.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import fcntl
import os
from pathlib import Path
import queue
import signal
import sys
import termios
import threading
import time
import tty
from typing import Any

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT / "sim") not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT / "sim"))

from nav_protocol import (  # noqa: E402
    GAME_PROGRESS,
    POSTURE_NAMES,
    DecodedRefereeFrame,
    RefereeStreamDecoder,
    encode_nav_velocity,
)


class _RawPtySerial:
    """Minimal fallback serial port wrapper when pyserial is unavailable."""

    def __init__(self, port: str) -> None:
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd, termios.TCSANOW)
        flags = fcntl.fcntl(self.fd, fcntl.F_GETFL)
        fcntl.fcntl(self.fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)

    def read(self, size: int = 1024) -> bytes:
        try:
            return os.read(self.fd, size)
        except (BlockingIOError, OSError):
            return b""

    def write(self, data: bytes) -> int:
        return os.write(self.fd, data)

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1


def _open_port(port: str, baud: int) -> Any:
    try:
        import serial

        return serial.serial_for_url(
            port,
            baudrate=baud,
            timeout=0.05,
            write_timeout=0.2,
        )
    except ImportError:
        return _RawPtySerial(port)


def _default_log_path() -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return PROJECT_ROOT / "build_fw" / "logs" / f"nav_comm_{stamp}.log"


class NavSerialWorker:
    """Background reader/periodic writer owning the serial handle."""

    def __init__(
        self,
        event_q: queue.Queue[tuple[str, Any]],
        *,
        log_path: Path | None,
        stdout_log: bool,
    ) -> None:
        self._event_q = event_q
        self._log_path = log_path
        self._stdout_log = stdout_log
        self._log_fh = None
        if log_path is not None:
            try:
                log_path.parent.mkdir(parents=True, exist_ok=True)
                self._log_fh = log_path.open("a", encoding="utf-8", buffering=1)
                self._write_file(f"# nav_comm_window started at {datetime.now().isoformat()}\n")
            except OSError as exc:
                self._event_q.put(("error", f"日志文件打开失败: {exc}"))

        self._lock = threading.Lock()
        self._port_obj: Any = None
        self._port_path = ""
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._decoder = RefereeStreamDecoder()
        self._periodic_enabled = False
        self._periodic_hz = 20.0
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self.tx_count = 0
        self.rx_bytes = 0

    def _write_file(self, line: str) -> None:
        if self._log_fh is not None:
            try:
                self._log_fh.write(line)
            except OSError:
                pass

    def emit_log(self, tag: str, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = f"[{ts}] [{tag}] {text}"
        self._write_file(line + "\n")
        if self._stdout_log:
            print(line, flush=True)
        self._event_q.put(("log", (tag, line)))

    def connect(self, port: str, baud: int) -> None:
        self.disconnect()
        try:
            conn = _open_port(port, baud)
        except Exception as exc:
            self._event_q.put(("status", (False, f"连接失败: {exc}")))
            self.emit_log("ERR", f"连接 {port} 失败: {exc}")
            return
        with self._lock:
            self._port_obj = conn
            self._port_path = port
            self._decoder = RefereeStreamDecoder()
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="NavSerialWorker", daemon=True)
        self._thread.start()
        self._event_q.put(("status", (True, f"已连接 {port} ({baud} 8N1)")))
        self.emit_log("SYS", f"已连接 {port} ({baud} 8N1)")

    def disconnect(self) -> None:
        self._stop.set()
        thr = self._thread
        self._thread = None
        if thr is not None and thr.is_alive():
            thr.join(timeout=1.0)
        with self._lock:
            conn, self._port_obj = self._port_obj, None
            old_port = self._port_path
            self._port_path = ""
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
            if old_port:
                self.emit_log("SYS", f"已断开 {old_port}")
        self._event_q.put(("status", (False, "未连接")))

    def is_connected(self) -> bool:
        with self._lock:
            return self._port_obj is not None

    def set_velocity(self, vx: float, vy: float, wz: float) -> None:
        with self._lock:
            self._vx = float(vx)
            self._vy = float(vy)
            self._wz = float(wz)

    def set_periodic(self, enabled: bool, hz: float) -> None:
        with self._lock:
            self._periodic_enabled = bool(enabled)
            self._periodic_hz = max(1.0, min(100.0, float(hz)))

    def send_raw(self, data: bytes, desc: str, *, log_tx: bool = True) -> bool:
        with self._lock:
            conn = self._port_obj
        if conn is None:
            self._event_q.put(("error", "串口未连接"))
            return False
        try:
            written = conn.write(data)
            if written is not None and written != len(data):
                raise OSError(f"短写 {written}/{len(data)}")
            self.tx_count += 1
            if log_tx:
                self.emit_log("TX", f"{desc} | HEX: {data.hex(' ').upper()}")
            self._event_q.put(("stats", self._stats()))
            return True
        except Exception as exc:
            self.emit_log("ERR", f"发送失败: {exc}")
            self._event_q.put(("error", f"发送失败: {exc}"))
            return False

    def send_velocity_once(self) -> bool:
        with self._lock:
            vx, vy, wz = self._vx, self._vy, self._wz
        frame = encode_nav_velocity(vx, vy, wz)
        return self.send_raw(frame, f"AA06 vx={vx:+.3f} vy={vy:+.3f} wz={wz:+.3f}", log_tx=True)

    def _stats(self) -> dict[str, int]:
        return {
            "tx": self.tx_count,
            "rx_frames": self._decoder.valid_frames,
            "rx_bytes": self.rx_bytes,
            "crc_err": self._decoder.crc8_errors + self._decoder.crc16_errors + self._decoder.length_errors,
        }

    def _loop(self) -> None:
        next_tx = time.monotonic()
        last_periodic_log = 0.0
        while not self._stop.is_set():
            with self._lock:
                conn = self._port_obj
                periodic = self._periodic_enabled
                hz = self._periodic_hz
                vx, vy, wz = self._vx, self._vy, self._wz
            if conn is None:
                break

            try:
                chunk = conn.read(1024)
            except Exception as exc:
                self.emit_log("ERR", f"读取异常: {exc}")
                self._event_q.put(("status", (False, f"读取异常: {exc}")))
                break

            if chunk:
                self.rx_bytes += len(chunk)
                frames, skipped = self._decoder.feed(chunk)
                if skipped:
                    self.emit_log("RAW", f"{len(skipped)}B HEX: {skipped.hex(' ').upper()}")
                for fr in frames:
                    self._event_q.put(("frame", fr))
                    self.emit_log(
                        "RX",
                        f"0x{fr.cmd_id:04X} {fr.name} seq={fr.seq:3d} len={len(fr.payload):2d}B | {fr.summary} | HEX={fr.frame.hex(' ').upper()}",
                    )
                self._event_q.put(("stats", self._stats()))

            now = time.monotonic()
            if periodic and now >= next_tx:
                period = 1.0 / hz
                if now - next_tx > period * 2.0:
                    next_tx = now + period
                else:
                    next_tx += period
                frame = encode_nav_velocity(vx, vy, wz)
                log_now = (now - last_periodic_log) >= 1.0
                if log_now:
                    last_periodic_log = now
                ok = self.send_raw(
                    frame,
                    f"AA06(周期{hz:g}Hz) vx={vx:+.3f} vy={vy:+.3f} wz={wz:+.3f}",
                    log_tx=log_now,
                )
                if not ok:
                    with self._lock:
                        self._periodic_enabled = False
                    self._event_q.put(("periodic_stopped", None))

            if not chunk:
                time.sleep(0.005)

    def close(self) -> None:
        self.disconnect()
        if self._log_fh is not None:
            try:
                self._log_fh.write(f"# nav_comm_window closed at {datetime.now().isoformat()}\n")
                self._log_fh.close()
            except OSError:
                pass
            self._log_fh = None


def _run_tk_ui(args: argparse.Namespace) -> int:
    import tkinter as tk
    from tkinter import scrolledtext, ttk

    log_path: Path | None
    if args.log_file and args.log_file.strip().lower() == "none":
        log_path = None
    elif args.log_file:
        log_path = Path(args.log_file)
    else:
        log_path = _default_log_path()

    event_q: queue.Queue[tuple[str, Any]] = queue.Queue()
    worker = NavSerialWorker(event_q, log_path=log_path, stdout_log=args.stdout_log)

    root = tk.Tk()
    root.title(args.title)
    root.configure(bg="#161b22")
    root.minsize(920, 720)

    bg_root = "#161b22"
    bg_card = "#21262d"
    bg_ctrl = "#2d333b"
    fg_main = "#e6edf3"
    fg_muted = "#8b949e"
    accent = "#1f6feb"
    green = "#238636"
    red = "#da3633"

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass
    style.configure("Card.TLabelframe", background=bg_card, foreground="#58a6ff", bordercolor="#30363d")
    style.configure("Card.TLabelframe.Label", background=bg_card, foreground="#58a6ff", font=("Sans", 10, "bold"))
    style.configure("TFrame", background=bg_card)
    style.configure("Root.TFrame", background=bg_root)
    style.configure("TLabel", background=bg_card, foreground=fg_main, font=("Sans", 9))
    style.configure("Muted.TLabel", background=bg_card, foreground=fg_muted, font=("Sans", 8))
    style.configure("TCheckbutton", background=bg_card, foreground=fg_main, font=("Sans", 9))
    style.configure("TRadiobutton", background=bg_card, foreground=fg_main, font=("Sans", 9))

    outer = ttk.Frame(root, style="Root.TFrame", padding=10)
    outer.pack(fill="both", expand=True)

    # ---- Top Connection Bar ----
    conn_card = ttk.Labelframe(outer, text=" 1. 决策/导航串口连接 (navigation-uart) ", style="Card.TLabelframe", padding=8)
    conn_card.pack(fill="x", pady=(0, 6))

    port_var = tk.StringVar(value=args.port)
    status_var = tk.StringVar(value="未连接")
    stats_var = tk.StringVar(value="RX帧: 0 | RX字节: 0 | TX帧: 0 | CRC错误: 0")

    row_c = ttk.Frame(conn_card)
    row_c.pack(fill="x")
    ttk.Label(row_c, text="串口路径：").pack(side="left")
    tk.Entry(
        row_c, textvariable=port_var, width=28, bg=bg_ctrl, fg=fg_main, insertbackground=fg_main, relief="flat"
    ).pack(side="left", padx=(4, 8))

    def _toggle_conn() -> None:
        if worker.is_connected():
            worker.disconnect()
        else:
            p = port_var.get().strip()
            if p:
                worker.connect(p, args.baud)

    btn_conn = tk.Button(
        row_c,
        text="连接串口",
        command=_toggle_conn,
        bg=green,
        fg="#ffffff",
        activebackground="#2ea043",
        relief="flat",
        padx=12,
        pady=3,
        font=("Sans", 9, "bold"),
    )
    btn_conn.pack(side="left", padx=(0, 10))
    status_lbl = tk.Label(row_c, textvariable=status_var, bg=bg_card, fg="#f85149", font=("Monospace", 9, "bold"))
    status_lbl.pack(side="left", padx=(0, 12))
    ttk.Label(row_c, textvariable=stats_var, style="Muted.TLabel").pack(side="right")

    log_info = f"日志文件：{log_path}" if log_path is not None else "日志文件：已禁用"
    ttk.Label(conn_card, text=log_info, style="Muted.TLabel").pack(anchor="w", pady=(4, 0))

    # ---- TX Panel (AA 06) ----
    tx_card = ttk.Labelframe(outer, text=" 2. 发送：决策/导航 -> 电控云台 (AA 06 速度协议 / 原始 HEX) ", style="Card.TLabelframe", padding=8)
    tx_card.pack(fill="x", pady=(0, 6))

    vx_var = tk.DoubleVar(value=0.0)
    vy_var = tk.DoubleVar(value=0.0)
    wz_var = tk.DoubleVar(value=0.0)
    hex_preview_var = tk.StringVar(value="")
    periodic_var = tk.BooleanVar(value=False)
    hz_var = tk.DoubleVar(value=20.0)
    raw_hex_var = tk.StringVar(value="AA 06 00 00 00 00 00 00 AC")

    def _sync_velocity(*_args: Any) -> None:
        vx, vy, wz = vx_var.get(), vy_var.get(), wz_var.get()
        worker.set_velocity(vx, vy, wz)
        frame = encode_nav_velocity(vx, vy, wz)
        hex_preview_var.set(f"帧预览 (9B): {frame.hex(' ').upper()}")

    for label_txt, var, lo, hi, res in (
        ("vx (m/s, +前):", vx_var, -3.0, 3.0, 0.05),
        ("vy (m/s, +左):", vy_var, -3.0, 3.0, 0.05),
        ("wz (rad/s, +逆):", wz_var, -6.0, 6.0, 0.1),
    ):
        r = ttk.Frame(tx_card)
        r.pack(fill="x", pady=1)
        ttk.Label(r, text=label_txt, width=16).pack(side="left")
        tk.Scale(
            r,
            from_=lo,
            to=hi,
            resolution=res,
            orient="horizontal",
            variable=var,
            showvalue=False,
            bg=bg_card,
            fg=fg_main,
            troughcolor=bg_ctrl,
            activebackground=accent,
            highlightthickness=0,
            command=lambda _v: _sync_velocity(),
        ).pack(side="left", fill="x", expand=True, padx=6)
        tk.Spinbox(
            r,
            from_=lo,
            to=hi,
            increment=res,
            width=7,
            textvariable=var,
            format="%.2f",
            bg=bg_ctrl,
            fg=fg_main,
            insertbackground=fg_main,
            relief="flat",
            command=_sync_velocity,
        ).pack(side="left")
        var.trace_add("write", _sync_velocity)

    preset_row = ttk.Frame(tx_card)
    preset_row.pack(fill="x", pady=(6, 2))

    def _set_vel(vx: float, vy: float, wz: float) -> None:
        vx_var.set(vx)
        vy_var.set(vy)
        wz_var.set(wz)
        _sync_velocity()

    for text, vals, color in (
        ("清零停止 (0,0,0)", (0.0, 0.0, 0.0), red),
        ("前进 +0.5", (0.5, 0.0, 0.0), bg_ctrl),
        ("后退 -0.5", (-0.5, 0.0, 0.0), bg_ctrl),
        ("左移 +0.5", (0.0, 0.5, 0.0), bg_ctrl),
        ("右移 -0.5", (0.0, -0.5, 0.0), bg_ctrl),
        ("左转 +1.0", (0.0, 0.0, 1.0), bg_ctrl),
        ("右转 -1.0", (0.0, 0.0, -1.0), bg_ctrl),
    ):
        tk.Button(
            preset_row,
            text=text,
            command=lambda v=vals: _set_vel(*v),
            bg=color,
            fg=fg_main,
            relief="flat",
            padx=8,
            pady=3,
            font=("Sans", 8, "bold"),
        ).pack(side="left", padx=(0, 5))

    send_row = ttk.Frame(tx_card)
    send_row.pack(fill="x", pady=(6, 2))
    tk.Button(
        send_row,
        text="单次发送 AA06",
        command=worker.send_velocity_once,
        bg=accent,
        fg="#ffffff",
        relief="flat",
        padx=12,
        pady=4,
        font=("Sans", 9, "bold"),
    ).pack(side="left", padx=(0, 10))

    def _update_periodic() -> None:
        worker.set_periodic(bool(periodic_var.get()), float(hz_var.get()))

    ttk.Checkbutton(send_row, text="周期发送", variable=periodic_var, command=_update_periodic).pack(side="left", padx=(0, 6))
    ttk.Label(send_row, text="频率:").pack(side="left")
    for hz in (10.0, 20.0, 50.0):
        ttk.Radiobutton(send_row, text=f"{int(hz)}Hz", value=hz, variable=hz_var, command=_update_periodic).pack(
            side="left", padx=3
        )
    ttk.Label(send_row, textvariable=hex_preview_var, style="Muted.TLabel").pack(side="right")

    raw_row = ttk.Frame(tx_card)
    raw_row.pack(fill="x", pady=(4, 0))
    ttk.Label(raw_row, text="原始 HEX 发送：", width=16).pack(side="left")
    tk.Entry(
        raw_row, textvariable=raw_hex_var, bg=bg_ctrl, fg=fg_main, insertbackground=fg_main, relief="flat", font=("Monospace", 9)
    ).pack(side="left", fill="x", expand=True, padx=6)

    def _send_raw_hex() -> None:
        raw_text = raw_hex_var.get().replace(" ", "").replace("0x", "").replace("0X", "")
        if not raw_text:
            return
        try:
            data = bytes.fromhex(raw_text)
        except ValueError as exc:
            worker.emit_log("ERR", f"HEX 格式无效: {exc}")
            return
        worker.send_raw(data, f"RAW({len(data)}B)")

    tk.Button(
        raw_row,
        text="发送 HEX",
        command=_send_raw_hex,
        bg=bg_ctrl,
        fg=fg_main,
        relief="flat",
        padx=10,
        pady=3,
        font=("Sans", 8, "bold"),
    ).pack(side="left")

    # ---- RX Summary Card ----
    rx_card = ttk.Labelframe(outer, text=" 3. 接收汇总：电控转发的裁判系统实时状态 (底盘 -> 板间 -> 云台 -> 导航串口) ", style="Card.TLabelframe", padding=8)
    rx_card.pack(fill="x", pady=(0, 6))

    sum_vars = {
        "robot": tk.StringVar(value="0x0201 机器人: --"),
        "power": tk.StringVar(value="0x0202 缓冲/热量: --"),
        "game": tk.StringVar(value="0x0001 比赛状态: --"),
        "hp": tk.StringVar(value="0x0003 血量/控制: --"),
        "rfid": tk.StringVar(value="0x0209 RFID: --"),
        "sentry": tk.StringVar(value="0x020D 哨兵姿态: --"),
        "map": tk.StringVar(value="0x0303 地图目标: --"),
    }
    grid_keys = list(sum_vars.keys())
    for i, key in enumerate(grid_keys):
        r = i // 2
        c = i % 2
        tk.Label(
            rx_card,
            textvariable=sum_vars[key],
            bg=bg_card,
            fg="#3fb950" if key in ("robot", "power") else fg_main,
            anchor="w",
            font=("Monospace", 9),
        ).grid(row=r, column=c, sticky="w", padx=(4, 18), pady=1)
    rx_card.columnconfigure(0, weight=1)
    rx_card.columnconfigure(1, weight=1)

    # ---- RX/TX Log Console ----
    log_card = ttk.Labelframe(outer, text=" 4. 串口收发日志 (实时解码 + 原始 HEX) ", style="Card.TLabelframe", padding=6)
    log_card.pack(fill="both", expand=True)

    ctrl_row = ttk.Frame(log_card)
    ctrl_row.pack(fill="x", pady=(0, 4))
    show_hex_var = tk.BooleanVar(value=True)
    pause_scroll_var = tk.BooleanVar(value=False)
    filter_var = tk.StringVar(value="")

    ttk.Checkbutton(ctrl_row, text="显示 HEX", variable=show_hex_var).pack(side="left", padx=(0, 10))
    ttk.Checkbutton(ctrl_row, text="暂停滚屏", variable=pause_scroll_var).pack(side="left", padx=(0, 10))
    ttk.Label(ctrl_row, text="过滤命令码(逗号分隔,如 0201,0202):").pack(side="left")
    tk.Entry(
        ctrl_row, textvariable=filter_var, width=18, bg=bg_ctrl, fg=fg_main, insertbackground=fg_main, relief="flat"
    ).pack(side="left", padx=(4, 10))

    log_box = scrolledtext.ScrolledText(
        log_card,
        height=14,
        bg="#0d1117",
        fg="#c9d1d9",
        insertbackground="#c9d1d9",
        font=("Monospace", 9),
        relief="flat",
        state="disabled",
    )
    log_box.pack(fill="both", expand=True)
    log_box.tag_config("RX", foreground="#79c0ff")
    log_box.tag_config("TX", foreground="#56d364")
    log_box.tag_config("RAW", foreground="#d29922")
    log_box.tag_config("ERR", foreground="#f85149")
    log_box.tag_config("SYS", foreground="#8b949e")

    def _clear_log() -> None:
        log_box.configure(state="normal")
        log_box.delete("1.0", "end")
        log_box.configure(state="disabled")

    tk.Button(
        ctrl_row,
        text="清空日志",
        command=_clear_log,
        bg=bg_ctrl,
        fg=fg_main,
        relief="flat",
        padx=10,
        pady=2,
        font=("Sans", 8),
    ).pack(side="right")

    def _update_summary(fr: DecodedRefereeFrame) -> None:
        f = fr.fields
        if not f:
            return
        if fr.cmd_id == 0x0201:
            sum_vars["robot"].set(
                f"0x0201 ID={f['robot_id']} HP={f['current_hp']}/{f['maximum_hp']} "
                f"P={f['chassis_power_limit']}W V={f['bullet_speed_limit']:.1f} "
                f"24V(G/C/S)={f['power_gimbal']}/{f['power_chassis']}/{f['power_shooter']}"
            )
        elif fr.cmd_id == 0x0202:
            sum_vars["power"].set(
                f"0x0202 缓冲={f['buffer_energy']}J 17mm热={f['shooter_17mm_barrel_heat']} "
                f"42mm热={f['shooter_42mm_barrel_heat']}"
            )
        elif fr.cmd_id == 0x0001:
            sum_vars["game"].set(
                f"0x0001 阶段={GAME_PROGRESS.get(f['game_progress'], f['game_progress'])} "
                f"剩余={f['stage_remain_time']}s"
            )
        elif fr.cmd_id == 0x0003:
            sum_vars["hp"].set(
                f"0x0003 哨兵={f['ally_7_robot_hp']} 基地={f['ally_base_hp']}/{f['enemy_base_hp']} "
                f"伤差={f['damage_difference']}"
            )
        elif fr.cmd_id == 0x0209:
            sum_vars["rfid"].set(
                f"0x0209 0x{f['rfid_status']:08X}/0x{f['rfid_status_2']:04X} 补给bit0={f['supply_zone']}"
            )
        elif fr.cmd_id == 0x020D:
            enh = "+强化" if f["enhanced"] else ""
            sum_vars["sentry"].set(
                f"0x020D 姿态={POSTURE_NAMES.get(f['posture'], f['posture'])}{enh} 脱战={f['out_of_combat']}"
            )
        elif fr.cmd_id == 0x0303:
            sum_vars["map"].set(f"0x0303 {fr.summary}")

    def _matches_filter(tag: str, line: str) -> bool:
        raw_filter = filter_var.get().strip().upper()
        if not raw_filter or tag != "RX":
            return True
        tokens = [t.strip().removeprefix("0X") for t in raw_filter.split(",") if t.strip()]
        if not tokens:
            return True
        return any(f"0X{tok}" in line.upper() for tok in tokens)

    def _drain_events() -> None:
        log_entries: list[tuple[str, str]] = []
        show_hex = bool(show_hex_var.get())
        for _ in range(120):
            try:
                kind, payload = event_q.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                connected, msg = payload
                status_var.set(msg)
                status_lbl.configure(fg="#3fb950" if connected else "#f85149")
                btn_conn.configure(text="断开串口" if connected else "连接串口", bg=red if connected else green)
            elif kind == "stats":
                stats_var.set(
                    f"RX帧: {payload['rx_frames']} | RX字节: {payload['rx_bytes']} | "
                    f"TX帧: {payload['tx']} | CRC错误: {payload['crc_err']}"
                )
            elif kind == "frame":
                _update_summary(payload)
            elif kind == "log":
                tag, line = payload
                if _matches_filter(tag, line):
                    if not show_hex and " | HEX=" in line:
                        line = line.split(" | HEX=", 1)[0]
                    elif not show_hex and " | HEX: " in line:
                        line = line.split(" | HEX: ", 1)[0]
                    log_entries.append((tag, line))
            elif kind == "error":
                log_entries.append(("ERR", f"[ERR] {payload}"))
            elif kind == "periodic_stopped":
                periodic_var.set(False)

        if log_entries:
            log_box.configure(state="normal")
            for tag, line in log_entries:
                log_box.insert("end", line + "\n", tag)
            line_count = int(log_box.index("end-1c").split(".")[0])
            if line_count > 1200:
                log_box.delete("1.0", f"{line_count - 1000}.0")
            if not pause_scroll_var.get():
                log_box.see("end")
            log_box.configure(state="disabled")
        root.after(50, _drain_events)

    stop_requested = [False]

    def _on_sig(_signum: int, _frame: object) -> None:
        stop_requested[0] = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    def _on_close() -> None:
        worker.close()
        root.destroy()

    def _check_stop() -> None:
        if stop_requested[0]:
            _on_close()
            return
        root.after(150, _check_stop)

    if args.auto_connect and args.port:
        deadline = time.monotonic() + 10.0

        def _try_connect() -> None:
            if stop_requested[0]:
                return
            if os.path.exists(args.port) or args.port.startswith("loop://"):
                worker.connect(args.port, args.baud)
            elif time.monotonic() < deadline:
                root.after(100, _try_connect)
            else:
                status_var.set(f"等待串口超时: {args.port}")

        root.after(100, _try_connect)

    _sync_velocity()
    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.after(50, _drain_events)
    root.after(150, _check_stop)
    try:
        root.mainloop()
    finally:
        worker.close()
    return 0


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Simulated Decision/Navigation UART Comm Window")
    parser.add_argument("--port", default="/tmp/rm_sentry_nav_host", help="Host PTY path for navigation-uart")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--auto-connect",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Automatically connect to --port on startup",
    )
    parser.add_argument(
        "--log-file",
        default="",
        help="Log file path (default: build_fw/logs/nav_comm_<timestamp>.log; 'none' disables)",
    )
    parser.add_argument("--stdout-log", action="store_true", help="Also print RX/TX log lines to stdout")
    parser.add_argument("--title", default="SkyWalker 决策/导航串口调试窗口 (AA06 / 裁判转发日志)")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    return _run_tk_ui(_parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
