#!/usr/bin/env python3
"""
Zero-Conflict Control Suite for MuJoCo HIL & Direct C++ Sentry Simulation.

Why this exists:
  MuJoCo's built-in passive viewer (`simulate`) consumes ALL 26 ASCII letters (A-Z)
  via mjVISSTRING / mjRNDSTRING, digits 0-5 (geom groups), Space, Backspace, [, ],
  Left/Right arrows, Tab, +/- and F1-F5. Binding WASD / IJKL / 1-5 / T / F / P / R
  directly on the MuJoCo GLFW window triggers wireframe, hides static floor, draws
  inertia boxes, switches cameras, etc.

This module provides three conflict-free control paths that work simultaneously:
  1. Isolated Tkinter Control Pad child process (`ControlPanelBridge`):
       - Runs in its own OS process (zero X11/Wayland/OpenGL thread conflicts with GLFW).
       - Full press-and-hold WASD (chassis) + IJKL/Arrows (gimbal aim) with X11 auto-repeat
         debounce, plus clickable buttons & familiar hotkeys (1-5, T, F, Space/P, R, [/], X).
  2. Non-blocking terminal stdin key reader (`TtyKeyReader`):
       - Works directly in the launching terminal without touching the MuJoCo window.
  3. Zero-conflict MuJoCo 3D viewer keycodes (`VIEWER_KEY_*`):
       - Only uses GLFW keys unused by MuJoCo 4.x: F6-F12, digits 6-9, Numpad, Up/Down, Delete/End.
"""

from __future__ import annotations

import argparse
import json
import os
import select
import socket
import subprocess
import sys
import termios
import tty
from pathlib import Path
from typing import Any

# GLFW keycodes confirmed unused by MuJoCo 4.x simulate viewer
VIEWER_KEY_6 = 54
VIEWER_KEY_7 = 55
VIEWER_KEY_8 = 56
VIEWER_KEY_9 = 57
VIEWER_KEY_F6 = 295
VIEWER_KEY_F7 = 296
VIEWER_KEY_F8 = 297
VIEWER_KEY_F9 = 298
VIEWER_KEY_F10 = 299
VIEWER_KEY_F11 = 300
VIEWER_KEY_F12 = 301
VIEWER_KEY_UP = 265
VIEWER_KEY_DOWN = 264
VIEWER_KEY_DELETE = 261
VIEWER_KEY_END = 269
VIEWER_KEY_KP_0 = 320
VIEWER_KEY_KP_2 = 322
VIEWER_KEY_KP_4 = 324
VIEWER_KEY_KP_5 = 325
VIEWER_KEY_KP_6 = 326
VIEWER_KEY_KP_7 = 327
VIEWER_KEY_KP_8 = 328
VIEWER_KEY_KP_9 = 329
VIEWER_KEY_KP_DECIMAL = 330
VIEWER_KEY_KP_SUBTRACT = 333
VIEWER_KEY_KP_ADD = 334


class TtyKeyReader:
    """Non-blocking terminal single-key reader in cbreak mode (keeps Ctrl+C working)."""

    def __init__(self, enabled: bool = True) -> None:
        self._fd: int | None = None
        self._old_attrs: list[Any] | None = None
        if not enabled:
            return
        try:
            if sys.stdin is not None and sys.stdin.isatty():
                fd = sys.stdin.fileno()
                self._old_attrs = termios.tcgetattr(fd)
                tty.setcbreak(fd, termios.TCSANOW)
                self._fd = fd
        except (OSError, termios.error, ValueError):
            self._fd = None
            self._old_attrs = None

    @property
    def active(self) -> bool:
        return self._fd is not None

    def poll_keys(self) -> list[str]:
        if self._fd is None:
            return []
        keys: list[str] = []
        try:
            while True:
                ready, _, _ = select.select([self._fd], [], [], 0.0)
                if not ready:
                    break
                ch = os.read(self._fd, 1)
                if not ch:
                    break
                if ch == b"\x1b":
                    # Drain ANSI escape sequence (e.g. arrow keys)
                    seq = bytearray()
                    for _ in range(4):
                        r2, _, _ = select.select([self._fd], [], [], 0.001)
                        if not r2:
                            break
                        seq.extend(os.read(self._fd, 1))
                    if seq == b"[A":
                        keys.append("UP")
                    elif seq == b"[B":
                        keys.append("DOWN")
                    elif seq == b"[C":
                        keys.append("RIGHT")
                    elif seq == b"[D":
                        keys.append("LEFT")
                else:
                    try:
                        keys.append(ch.decode("ascii"))
                    except UnicodeDecodeError:
                        pass
        except OSError:
            pass
        return keys

    def close(self) -> None:
        if self._fd is not None and self._old_attrs is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_attrs)
            except (OSError, termios.error):
                pass
        self._fd = None
        self._old_attrs = None


class ControlPanelBridge:
    """Launches the isolated Tkinter Control Pad subprocess and exchanges UDP JSON packets."""

    def __init__(self, panel_mode: str, title: str = "SkyWalker Control Pad", enabled: bool = True) -> None:
        self._cmd_sock: socket.socket | None = None
        self._state_port: int = 0
        self._proc: subprocess.Popen[bytes] | None = None
        self.active = False

        if not enabled:
            return
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            return

        # Allocate ephemeral localhost ports for simulator->panel state and panel->simulator commands
        cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        cmd_sock.bind(("127.0.0.1", 0))
        cmd_sock.setblocking(False)
        cmd_port = cmd_sock.getsockname()[1]

        probe_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe_sock.bind(("127.0.0.1", 0))
        state_port = probe_sock.getsockname()[1]
        probe_sock.close()

        script_path = Path(__file__).resolve()
        try:
            proc = subprocess.Popen(
                [
                    sys.executable,
                    str(script_path),
                    "--mode",
                    panel_mode,
                    "--cmd-port",
                    str(cmd_port),
                    "--state-port",
                    str(state_port),
                    "--title",
                    title,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except OSError:
            cmd_sock.close()
            return

        self._cmd_sock = cmd_sock
        self._state_port = state_port
        self._proc = proc
        self.active = True

    def poll_events(self) -> list[dict[str, Any]]:
        if self._cmd_sock is None:
            return []
        out: list[dict[str, Any]] = []
        for _ in range(64):
            try:
                raw, _ = self._cmd_sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(raw.decode("utf-8"))
                if isinstance(msg, dict):
                    out.append(msg)
            except (UnicodeDecodeError, json.JSONDecodeError):
                pass
        return out

    def publish_state(self, state: dict[str, Any]) -> None:
        if self._cmd_sock is None or self._state_port <= 0:
            return
        if self._proc is not None and self._proc.poll() is not None:
            self.active = False
            return
        try:
            payload = json.dumps(state, separators=(",", ":")).encode("utf-8")
            self._cmd_sock.sendto(payload, ("127.0.0.1", self._state_port))
        except OSError:
            pass

    def close(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=1.5)
            except subprocess.TimeoutExpired:
                self._proc.kill()
        self._proc = None
        if self._cmd_sock is not None:
            try:
                self._cmd_sock.close()
            except OSError:
                pass
            self._cmd_sock = None
        self.active = False


def _run_tk_panel(panel_mode: str, cmd_port: int, state_port: int, title: str) -> int:
    import tkinter as tk

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", state_port))
    sock.setblocking(False)

    def send(payload: dict[str, Any]) -> None:
        try:
            sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), ("127.0.0.1", cmd_port))
        except OSError:
            pass

    root = tk.Tk()
    root.title(title)
    root.configure(bg="#181c22")
    root.resizable(False, False)

    fg_main = "#e6edf3"
    fg_muted = "#8b949e"
    bg_card = "#21262d"
    bg_btn = "#2d333b"
    bg_btn_active = "#1f6feb"
    bg_warn = "#da3633"

    # Header + Live status card
    top_frame = tk.Frame(root, bg=bg_card, padx=10, pady=8, highlightthickness=1, highlightbackground="#30363d")
    top_frame.pack(fill="x", padx=10, pady=(10, 6))

    fw_var = tk.StringVar(value="Firmware: loading...")
    mode_var = tk.StringVar(value="Mode: ---")
    axes_var = tk.StringVar(value="Axes: vx=0.0  vy=0.0  yaw=0.0  pitch=0.0")
    flags_var = tk.StringVar(value="Spin: OFF | Fire: OFF | Delay: --ms | RUNNING")

    tk.Label(top_frame, textvariable=fw_var, fg="#58a6ff", bg=bg_card, font=("Monospace", 10, "bold"), anchor="w").pack(fill="x")
    tk.Label(top_frame, textvariable=mode_var, fg="#3fb950", bg=bg_card, font=("Monospace", 10, "bold"), anchor="w").pack(fill="x", pady=(2, 0))
    tk.Label(top_frame, textvariable=axes_var, fg=fg_main, bg=bg_card, font=("Monospace", 9), anchor="w").pack(fill="x", pady=(2, 0))
    tk.Label(top_frame, textvariable=flags_var, fg=fg_muted, bg=bg_card, font=("Monospace", 9), anchor="w").pack(fill="x", pady=(2, 0))

    # Held-key state with X11 auto-repeat debounce
    held_keys: set[str] = set()
    release_timers: dict[str, str] = {}
    last_axes: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)

    def _compute_and_send_axes(force: bool = False) -> None:
        nonlocal last_axes
        vx = (0.8 if "w" in held_keys else 0.0) - (0.8 if "s" in held_keys else 0.0)
        vy = (0.8 if "a" in held_keys else 0.0) - (0.8 if "d" in held_keys else 0.0)
        yaw = (0.8 if ("j" in held_keys or "left" in held_keys) else 0.0) - (
            0.8 if ("l" in held_keys or "right" in held_keys) else 0.0
        )
        pitch = (0.6 if ("i" in held_keys or "up" in held_keys) else 0.0) - (
            0.6 if ("k" in held_keys or "down" in held_keys) else 0.0
        )
        cur = (vx, vy, yaw, pitch)
        if force or cur != last_axes:
            last_axes = cur
            send({"type": "axes", "vx": vx, "vy": vy, "yaw": yaw, "pitch": pitch})

    def _release_all_axes() -> None:
        for tid in list(release_timers.values()):
            try:
                root.after_cancel(tid)
            except tk.TclError:
                pass
        release_timers.clear()
        held_keys.clear()
        _compute_and_send_axes(force=True)
        send({"type": "action", "action": "stop"})

    def _hold_start(key: str) -> None:
        tid = release_timers.pop(key, None)
        if tid is not None:
            try:
                root.after_cancel(tid)
            except tk.TclError:
                pass
        if key not in held_keys:
            held_keys.add(key)
            _compute_and_send_axes()

    def _hold_end_now(key: str) -> None:
        release_timers.pop(key, None)
        if key in held_keys:
            held_keys.discard(key)
            _compute_and_send_axes()

    def _hold_end_debounced(key: str) -> None:
        tid = release_timers.pop(key, None)
        if tid is not None:
            try:
                root.after_cancel(tid)
            except tk.TclError:
                pass
        release_timers[key] = root.after(75, lambda k=key: _hold_end_now(k))

    def _make_btn(parent: tk.Widget, text: str, cmd: Any, width: int = 11, bg: str = bg_btn) -> tk.Button:
        b = tk.Button(
            parent,
            text=text,
            command=cmd,
            width=width,
            bg=bg,
            fg=fg_main,
            activebackground=bg_btn_active,
            activeforeground="#ffffff",
            relief="flat",
            bd=0,
            padx=6,
            pady=5,
            font=("Sans", 9, "bold"),
            takefocus=0,
        )
        return b

    def _make_hold_btn(parent: tk.Widget, text: str, key: str, width: int = 6) -> tk.Button:
        b = tk.Button(
            parent,
            text=text,
            width=width,
            bg=bg_btn,
            fg=fg_main,
            activebackground=bg_btn_active,
            activeforeground="#ffffff",
            relief="flat",
            bd=0,
            padx=4,
            pady=6,
            font=("Monospace", 9, "bold"),
            takefocus=0,
        )
        b.bind("<ButtonPress-1>", lambda _e, k=key: _hold_start(k))
        b.bind("<ButtonRelease-1>", lambda _e, k=key: _hold_end_now(k))
        b.bind("<Leave>", lambda _e, k=key: _hold_end_now(k))
        return b

    mode_buttons: dict[str, tk.Button] = {}

    if panel_mode == "hil":
        # Mode switcher row
        mode_frame = tk.LabelFrame(root, text=" RC Mode (Keys 1-5) ", fg=fg_muted, bg="#181c22", padx=8, pady=6)
        mode_frame.pack(fill="x", padx=10, pady=4)
        for idx, (mkey, mlabel) in enumerate(
            [
                ("safe", "1: Safe"),
                ("manual", "2: Manual"),
                ("nav", "3: Nav"),
                ("cruise", "4: Cruise"),
                ("cruise_spin", "5: SpinCr"),
            ]
        ):
            btn = _make_btn(mode_frame, mlabel, lambda mk=mkey: send({"type": "mode", "mode": mk}), width=9)
            btn.grid(row=0, column=idx, padx=3, pady=2)
            mode_buttons[mkey] = btn

        # Dual D-pad (Chassis WASD + Gimbal IJKL)
        pads_frame = tk.Frame(root, bg="#181c22")
        pads_frame.pack(fill="x", padx=10, pady=4)

        left_pad = tk.LabelFrame(pads_frame, text=" Chassis (Hold WASD) ", fg=fg_muted, bg="#181c22", padx=8, pady=6)
        left_pad.pack(side="left", expand=True, fill="both", padx=(0, 5))
        _make_hold_btn(left_pad, "W ↑", "w").grid(row=0, column=1, padx=2, pady=2)
        _make_hold_btn(left_pad, "A ←", "a").grid(row=1, column=0, padx=2, pady=2)
        _make_btn(left_pad, "X 停", _release_all_axes, width=6, bg=bg_warn).grid(row=1, column=1, padx=2, pady=2)
        _make_hold_btn(left_pad, "D →", "d").grid(row=1, column=2, padx=2, pady=2)
        _make_hold_btn(left_pad, "S ↓", "s").grid(row=2, column=1, padx=2, pady=2)

        right_pad = tk.LabelFrame(pads_frame, text=" Gimbal (Hold IJKL/Arrows) ", fg=fg_muted, bg="#181c22", padx=8, pady=6)
        right_pad.pack(side="left", expand=True, fill="both", padx=(5, 0))
        _make_hold_btn(right_pad, "I 抬", "i").grid(row=0, column=1, padx=2, pady=2)
        _make_hold_btn(right_pad, "J 左", "j").grid(row=1, column=0, padx=2, pady=2)
        _make_btn(right_pad, "Stop", _release_all_axes, width=6, bg=bg_warn).grid(row=1, column=1, padx=2, pady=2)
        _make_hold_btn(right_pad, "L 右", "l").grid(row=1, column=2, padx=2, pady=2)
        _make_hold_btn(right_pad, "K 低", "k").grid(row=2, column=1, padx=2, pady=2)

        # Action toggles
        act_frame = tk.LabelFrame(root, text=" Actions & Timing ", fg=fg_muted, bg="#181c22", padx=8, pady=6)
        act_frame.pack(fill="x", padx=10, pady=4)
        _make_btn(act_frame, "T: Spin", lambda: send({"type": "action", "action": "spin"}), width=11).grid(row=0, column=0, padx=3, pady=3)
        _make_btn(act_frame, "F: Fire", lambda: send({"type": "action", "action": "fire"}), width=11).grid(row=0, column=1, padx=3, pady=3)
        _make_btn(act_frame, "Space: Pause", lambda: send({"type": "action", "action": "pause"}), width=12).grid(row=0, column=2, padx=3, pady=3)
        _make_btn(act_frame, "R: Reset", lambda: send({"type": "action", "action": "reset"}), width=11).grid(row=0, column=3, padx=3, pady=3)
        _make_btn(act_frame, "[: Delay -5ms", lambda: send({"type": "action", "action": "delay_dec"}), width=12).grid(row=1, column=0, columnspan=2, padx=3, pady=3, sticky="ew")
        _make_btn(act_frame, "]: Delay +5ms", lambda: send({"type": "action", "action": "delay_inc"}), width=12).grid(row=1, column=2, columnspan=2, padx=3, pady=3, sticky="ew")

        hint_text = (
            "Focus THIS window for WASD/IJKL/1-5/T/F/Space/R/[/] (ZERO MuJoCo conflict!).\n"
            "When focused in 3D window: F6-F10 Mode | 6 Spin | 7 Fire | 8/9 Delay | F11 Pause | F12 Reset | Numpad"
        )
    else:
        # Direct C++ sim mode
        sim_frame = tk.LabelFrame(root, text=" Sim Controls (Zero Conflict with MuJoCo) ", fg=fg_muted, bg="#181c22", padx=8, pady=6)
        sim_frame.pack(fill="x", padx=10, pady=4)
        _make_btn(sim_frame, "M: Cycle Mode", lambda: send({"type": "action", "action": "mode_next"}), width=14).grid(row=0, column=0, padx=3, pady=3)
        _make_btn(sim_frame, "T: Top-Spin", lambda: send({"type": "action", "action": "spin"}), width=13).grid(row=0, column=1, padx=3, pady=3)
        _make_btn(sim_frame, "F: Feedforward", lambda: send({"type": "action", "action": "ff"}), width=14).grid(row=0, column=2, padx=3, pady=3)
        _make_btn(sim_frame, "L: Soft Limits", lambda: send({"type": "action", "action": "limits"}), width=14).grid(row=1, column=0, padx=3, pady=3)
        _make_btn(sim_frame, "K: Ideal/Real", lambda: send({"type": "action", "action": "ideal"}), width=13).grid(row=1, column=1, padx=3, pady=3)
        _make_btn(sim_frame, "Space: Pause", lambda: send({"type": "action", "action": "pause"}), width=14).grid(row=1, column=2, padx=3, pady=3)
        _make_btn(sim_frame, "R: Reset", lambda: send({"type": "action", "action": "reset"}), width=14).grid(row=2, column=0, padx=3, pady=3)
        _make_btn(sim_frame, "[: Delay -5ms", lambda: send({"type": "action", "action": "delay_dec"}), width=13).grid(row=2, column=1, padx=3, pady=3)
        _make_btn(sim_frame, "]: Delay +5ms", lambda: send({"type": "action", "action": "delay_inc"}), width=14).grid(row=2, column=2, padx=3, pady=3)

        move_frame = tk.LabelFrame(root, text=" Chassis Translation (Hold WASD) ", fg=fg_muted, bg="#181c22", padx=8, pady=6)
        move_frame.pack(fill="x", padx=10, pady=4)
        _make_hold_btn(move_frame, "W ↑", "w", width=8).grid(row=0, column=1, padx=3, pady=2)
        _make_hold_btn(move_frame, "A ←", "a", width=8).grid(row=1, column=0, padx=3, pady=2)
        _make_btn(move_frame, "X Stop", _release_all_axes, width=8, bg=bg_warn).grid(row=1, column=1, padx=3, pady=2)
        _make_hold_btn(move_frame, "D →", "d", width=8).grid(row=1, column=2, padx=3, pady=2)
        _make_hold_btn(move_frame, "S ↓", "s", width=8).grid(row=2, column=1, padx=3, pady=2)

        hint_text = (
            "Focus THIS window for M/T/F/L/K/WASD/Space/R/[/] (ZERO MuJoCo conflict!).\n"
            "When focused in 3D window: F6 Mode | F7/6 Spin | F8/7 FF | F9 Limits | F10 Ideal | F11 Pause | F12 Reset"
        )

    tk.Label(root, text=hint_text, fg=fg_muted, bg="#181c22", font=("Sans", 8), justify="left").pack(fill="x", padx=12, pady=(4, 10))

    hold_syms = {"w", "a", "s", "d", "i", "j", "k", "l", "up", "down", "left", "right"}

    def _on_key_press(event: Any) -> None:
        ks = (event.keysym or "").lower()
        if panel_mode == "hil" and ks in hold_syms:
            _hold_start(ks)
            return
        if panel_mode == "sim" and ks in {"w", "a", "s", "d"}:
            _hold_start(ks)
            return
        if ks in ("space", "p"):
            send({"type": "action", "action": "pause"})
        elif ks == "r":
            send({"type": "action", "action": "reset"})
        elif ks == "x":
            _release_all_axes()
        elif ks == "bracketleft":
            send({"type": "action", "action": "delay_dec"})
        elif ks == "bracketright":
            send({"type": "action", "action": "delay_inc"})
        elif panel_mode == "hil":
            mode_map = {"1": "safe", "2": "manual", "3": "nav", "4": "cruise", "5": "cruise_spin"}
            if ks in mode_map:
                send({"type": "mode", "mode": mode_map[ks]})
            elif ks == "t":
                send({"type": "action", "action": "spin"})
            elif ks == "f":
                send({"type": "action", "action": "fire"})
        else:
            if ks == "m":
                send({"type": "action", "action": "mode_next"})
            elif ks == "t":
                send({"type": "action", "action": "spin"})
            elif ks == "f":
                send({"type": "action", "action": "ff"})
            elif ks == "l":
                send({"type": "action", "action": "limits"})
            elif ks == "k":
                send({"type": "action", "action": "ideal"})

    def _on_key_release(event: Any) -> None:
        ks = (event.keysym or "").lower()
        if ks in hold_syms:
            _hold_end_debounced(ks)

    root.bind_all("<KeyPress>", _on_key_press)
    root.bind_all("<KeyRelease>", _on_key_release)
    root.bind("<FocusOut>", lambda _e: _release_all_axes())

    def _poll_state() -> None:
        latest: dict[str, Any] | None = None
        for _ in range(32):
            try:
                raw, _ = sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                msg = json.loads(raw.decode("utf-8"))
                if isinstance(msg, dict):
                    latest = msg
            except (UnicodeDecodeError, json.JSONDecodeError):
                pass
        if latest is not None:
            if "fw" in latest:
                fw_var.set(str(latest["fw"]))
            if "mode_text" in latest:
                mode_var.set(str(latest["mode_text"]))
            if "axes_text" in latest:
                axes_var.set(str(latest["axes_text"]))
            if "flags_text" in latest:
                flags_var.set(str(latest["flags_text"]))
            active_m = latest.get("active_mode")
            if active_m and mode_buttons:
                for mk, btn in mode_buttons.items():
                    btn.configure(bg=bg_btn_active if mk == active_m else bg_btn)
        root.after(80, _poll_state)

    root.after(80, _poll_state)
    try:
        root.mainloop()
    finally:
        sock.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Isolated Tkinter Control Pad for rm_sentry_sim")
    parser.add_argument("--mode", choices=["hil", "sim"], required=True)
    parser.add_argument("--cmd-port", type=int, required=True)
    parser.add_argument("--state-port", type=int, required=True)
    parser.add_argument("--title", default="SkyWalker Control Pad")
    args = parser.parse_args()
    return _run_tk_panel(args.mode, args.cmd_port, args.state_port, args.title)


if __name__ == "__main__":
    sys.exit(main())
