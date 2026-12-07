#!/usr/bin/env python3
"""
Dual-Board Real Zephyr Firmware Hardware-in-the-Loop (HIL) Runner.

Launches the exact compiled Zephyr native_sim/native/64 binaries:
  - build_fw/sentry_gimbal/zephyr/zephyr.exe
  - build_fw/sentry_chassis/zephyr/zephyr.exe
and connects them to MuJoCo (1000 Hz implicitfast), Interboard UART v4 PTYs,
DR16 Remote PTY, Vision AB PTY (+ optional MPC client), Navigation PTY, and Referee PTY.
"""

from __future__ import annotations

import argparse
import collections
import fcntl
import math
import os
import pty
import selectors
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from pathlib import Path

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "sim"))

from hw_bridge import CanImuHwBridge, Dr16Emulator  # noqa: E402
from telemetry import TelemetryPublisher  # noqa: E402
from virtual_serial import VirtualSerialBridge  # noqa: E402
from visualizer import SentryVisualizer  # noqa: E402


def _set_raw_nonblock(fd: int) -> None:
    tty.setraw(fd, termios.TCSANOW)
    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)


class SinglePtyEndpoint:
    """Exposes a raw Linux PTY slave at a fixed symlink path while draining/writing master."""

    def __init__(self, link_path: str) -> None:
        self.link = Path(link_path)
        self.master, self.slave = pty.openpty()
        _set_raw_nonblock(self.master)
        _set_raw_nonblock(self.slave)
        if self.link.exists() or self.link.is_symlink():
            self.link.unlink()
        os.symlink(os.ttyname(self.slave), self.link)

    def write(self, data: bytes) -> None:
        try:
            os.write(self.master, data)
        except OSError:
            pass

    def drain(self) -> bytes:
        out = bytearray()
        for _ in range(16):
            try:
                chunk = os.read(self.master, 4096)
                if not chunk:
                    break
                out.extend(chunk)
            except (BlockingIOError, OSError):
                break
        return bytes(out)

    def close(self) -> None:
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            if self.link.is_symlink() or self.link.exists():
                self.link.unlink()
        except OSError:
            pass


def _quat_to_euler_zyx(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def main() -> int:
    parser = argparse.ArgumentParser(description="MuJoCo + Real Zephyr Dual-Board Firmware HIL Simulation")
    parser.add_argument("--model", default=str(PROJECT_ROOT / "models" / "sentry.xml"))
    parser.add_argument("--start-mode", choices=["safe", "manual", "nav", "cruise", "cruise_spin"], default="cruise_spin")
    parser.add_argument("--with-mpc", action="store_true", help="Launch TinyMPC client on /tmp/rm_sentry_mpc")
    parser.add_argument("--traj", choices=["fixed", "sine", "rect", "orbit"], default="rect")
    parser.add_argument("--mpc-rate", type=float, default=100.0)
    parser.add_argument("--delay-ms", type=float, default=10.0, help="Vision serial RX FIFO delay (ms)")
    parser.add_argument("--no-noise", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--fw-logs", action="store_true", help="Print stdout from both Zephyr executables")
    args = parser.parse_args()

    gimbal_exe = PROJECT_ROOT / "build_fw" / "sentry_gimbal" / "zephyr" / "zephyr.exe"
    chassis_exe = PROJECT_ROOT / "build_fw" / "sentry_chassis" / "zephyr" / "zephyr.exe"
    if not gimbal_exe.is_file() or not chassis_exe.is_file():
        print(
            "ERROR: Zephyr native_sim binaries not found. Run:\n"
            f"  bash {PROJECT_ROOT / 'scripts' / 'build_firmware.sh'}",
            file=sys.stderr,
        )
        return 1

    # Create all virtual serial ports BEFORE launching Zephyr processes
    ib_bridge = VirtualSerialBridge("/tmp/rm_sentry_ib_g", "/tmp/rm_sentry_ib_c", rx_delay_ms=0.5, tx_delay_ms=0.5)
    vision_bridge = VirtualSerialBridge("/tmp/rm_sentry_mcu", "/tmp/rm_sentry_mpc", rx_delay_ms=args.delay_ms, tx_delay_ms=2.0)
    rc_pty = SinglePtyEndpoint("/tmp/rm_sentry_rc")
    nav_pty = SinglePtyEndpoint("/tmp/rm_sentry_nav")
    ref_pty = SinglePtyEndpoint("/tmp/rm_sentry_ref")

    model = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    model.opt.timestep = 0.001  # 1000 Hz physics

    hw = CanImuHwBridge(model, data, noise_enabled=not args.no_noise)
    dr16 = Dr16Emulator(target_mode=args.start_mode)
    vis = SentryVisualizer(model, small_yaw_min_rel=-0.2733, small_yaw_max_rel=0.9309)
    telemetry = TelemetryPublisher(udp_host="127.0.0.1", udp_port=9870, udp_enabled=True)

    # Spawn real Zephyr firmware processes + optional MPC client
    fw_out = None if args.fw_logs else subprocess.DEVNULL
    gimbal_proc = subprocess.Popen([str(gimbal_exe)], stdout=fw_out, stderr=fw_out)
    chassis_proc = subprocess.Popen([str(chassis_exe)], stdout=fw_out, stderr=fw_out)

    mpc_proc = None
    if args.with_mpc:
        mpc_proc = subprocess.Popen(
            [
                sys.executable,
                str(PROJECT_ROOT / "sim" / "mpc_client.py"),
                "--port", "/tmp/rm_sentry_mpc",
                "--rate", str(args.mpc_rate),
                "--traj", args.traj,
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    paused = False
    reset_req = False
    delay_ms = float(args.delay_ms)
    running = True

    def _sig(_s: int, _f: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    def _print_status() -> None:
        print(
            f"[HIL] Mode={dr16.mode_label()} (target={args.start_mode if not dr16.armed else dr16.active_mode}) | "
            f"Manual(vx={dr16.vx_norm:+.1f}, vy={dr16.vy_norm:+.1f}, yaw={dr16.gimbal_yaw_norm:+.1f}, "
            f"pitch={dr16.gimbal_pitch_norm:+.1f}, spin={dr16.manual_spin}, fire={dr16.fire}) | "
            f"VisionDelay={delay_ms:.0f}ms | {'PAUSED' if paused else 'RUNNING'}",
            flush=True,
        )

    def _on_key(keycode: int) -> None:
        nonlocal paused, reset_req, delay_ms
        ch = chr(keycode).upper() if 32 <= keycode < 127 else ""
        if ch == "P" or keycode == 32:
            paused = not paused
        elif ch == "R":
            reset_req = True
        elif ch == "1":
            dr16.set_mode("safe")
        elif ch == "2":
            dr16.set_mode("manual")
        elif ch == "3":
            dr16.set_mode("nav")
        elif ch == "4":
            dr16.set_mode("cruise")
        elif ch == "5":
            dr16.set_mode("cruise_spin")
        elif ch == "W":
            dr16.vx_norm = 0.0 if dr16.vx_norm > 0.5 else 0.8
        elif ch == "S":
            dr16.vx_norm = 0.0 if dr16.vx_norm < -0.5 else -0.8
        elif ch == "A":
            dr16.vy_norm = 0.0 if dr16.vy_norm > 0.5 else 0.8
        elif ch == "D":
            dr16.vy_norm = 0.0 if dr16.vy_norm < -0.5 else -0.8
        elif ch == "J":
            dr16.gimbal_yaw_norm = 0.0 if dr16.gimbal_yaw_norm > 0.5 else 0.8
        elif ch == "L":
            dr16.gimbal_yaw_norm = 0.0 if dr16.gimbal_yaw_norm < -0.5 else -0.8
        elif ch == "I":
            dr16.gimbal_pitch_norm = 0.0 if dr16.gimbal_pitch_norm > 0.4 else 0.6
        elif ch == "K":
            dr16.gimbal_pitch_norm = 0.0 if dr16.gimbal_pitch_norm < -0.4 else -0.6
        elif ch == "T":
            if dr16.active_mode in ("cruise", "cruise_spin"):
                dr16.set_mode("cruise" if dr16.active_mode == "cruise_spin" else "cruise_spin")
            else:
                dr16.manual_spin = not dr16.manual_spin
        elif ch == "F":
            dr16.fire = not dr16.fire
        elif ch == "[":
            delay_ms = max(0.0, delay_ms - 5.0)
            vision_bridge.set_delay_ms(delay_ms)
        elif ch == "]":
            delay_ms = min(50.0, delay_ms + 5.0)
            vision_bridge.set_delay_ms(delay_ms)
        else:
            return
        _print_status()

    print("=" * 90)
    print("[HIL] Real Zephyr Dual-Board Firmware Launched:")
    print(f"  Gimbal ELF : {gimbal_exe}")
    print(f"  Chassis ELF: {chassis_exe}")
    print("  Note: Holding Safe for 2.6s while onboard BMI088 PlanarYawIntegrator calibrates...")
    if not args.headless:
        print(
            "[HOTKEYS] 1:Safe | 2:Manual | 3:Nav+AutoAim | 4:Cruise | 5:Cruise+Spin | "
            "WASD:Move | IJKL:Aim | T:Spin | F:Fire | P:Pause | R:Reset | [/]:Delay"
        )
    print("=" * 90, flush=True)

    viewer = None
    if not args.headless:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(model, data, key_callback=_on_key)
        viewer.cam.distance = 2.6
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -22.0
        viewer.cam.lookat[:] = [0.0, 0.0, 0.35]

    step_idx = 0
    wall_t0 = time.monotonic()
    last_print_t = 0.0

    try:
        while running:
            if viewer is not None and not viewer.is_running():
                break
            if gimbal_proc.poll() is not None or chassis_proc.poll() is not None:
                print(
                    f"[HIL] Firmware exited unexpectedly (gimbal={gimbal_proc.returncode}, chassis={chassis_proc.returncode})",
                    file=sys.stderr,
                )
                break

            if reset_req:
                mujoco.mj_resetData(model, data)
                mujoco.mj_forward(model, data)
                vis.reset()
                reset_req = False
                print("[HIL] Physics reset.", flush=True)

            if paused:
                if viewer is not None:
                    viewer.sync()
                time.sleep(0.02)
                wall_t0 = time.monotonic() - data.time
                continue

            # 1000 Hz physics & CAN/IMU hardware loop
            hw.poll_can_commands()
            hw.apply_controls(0.001)
            mujoco.mj_step(model, data)
            step_idx += 1

            # 500 Hz CAN/IMU feedback to both Zephyr processes
            if step_idx % 2 == 0:
                hw.publish_feedback_500hz()

            # ~71 Hz DR16 remote frames (14 ms period)
            if step_idx % 14 == 0:
                was_armed = dr16.armed
                dr16.update_startup(data.time)
                if not was_armed and dr16.armed:
                    _print_status()
                rc_pty.write(dr16.encode_frame())
                nav_pty.drain()
                ref_pty.drain()

            hq = data.sensordata[hw.s_head_quat[0] : hw.s_head_quat[1]]
            hg = data.sensordata[hw.s_head_gyro[0] : hw.s_head_gyro[1]]
            _, head_pitch, head_yaw = _quat_to_euler_zyx(hq)

            if step_idx % 15 == 0:
                vis.update_trail(data, float(data.time), float(hg[2]))

            # 200 Hz UDP telemetry
            if step_idx % 5 == 0:
                telemetry.publish(
                    {
                        "t": float(data.time),
                        "head_yaw": head_yaw,
                        "head_pitch": head_pitch,
                        "head_yaw_rate": float(hg[2]),
                        "head_pitch_rate": float(hg[1]),
                        "big_yaw_pos": float(data.qpos[hw.by_qpos]),
                        "big_yaw_vel": float(data.qvel[hw.by_qvel]),
                        "small_yaw_rel": float(data.qpos[hw.sy_qpos]),
                        "chassis_wz": float(data.qvel[5]),
                        "big_yaw_torque": float(data.ctrl[hw.act_by]),
                        "small_yaw_current": float(data.ctrl[hw.act_sy]),
                        "pitch_torque": float(data.ctrl[hw.act_p]),
                        "can_rx": hw.can_rx_count,
                        "can_tx": hw.can_tx_count,
                    }
                )

            # Keep wall-clock pacing in 4 ms chunks so CAN/IMU feedback (20 ms timeout) never starves
            if step_idx % 4 == 0:
                target_wall = wall_t0 + data.time
                now_wall = time.monotonic()
                if target_wall > now_wall:
                    time.sleep(target_wall - now_wall)
                elif now_wall - target_wall > 0.15:
                    wall_t0 = now_wall - data.time

            # 30 Hz Viewer sync + 0.5 Hz console telemetry
            if step_idx % 33 == 0:
                if viewer is not None:
                    with viewer.lock():
                        vis.render(
                            viewer.user_scn,
                            data,
                            small_yaw_rel=float(data.qpos[hw.sy_qpos]),
                            target_yaw_rad=head_yaw,
                            target_pitch_rad=head_pitch,
                            soft_limits_enabled=True,
                        )
                    viewer.sync()

                now_wall = time.monotonic()
                if now_wall - last_print_t >= 2.0:
                    last_print_t = now_wall
                    print(
                        f"[t={data.time:5.2f}s | {dr16.mode_label()}] "
                        f"head=({math.degrees(head_yaw):+6.1f}deg, {math.degrees(head_pitch):+5.1f}deg) "
                        f"wz={data.qvel[5]:+5.2f} by=({data.qpos[hw.by_qpos]:+5.2f}, {data.qvel[hw.by_qvel]:+5.2f}) "
                        f"sy={data.qpos[hw.sy_qpos]:+5.3f} can_cmd={hw.can_rx_count}",
                        flush=True,
                    )

            if args.duration > 0.0 and data.time >= args.duration:
                break
    finally:
        if viewer is not None:
            viewer.close()
        telemetry.close()
        hw.close()
        for proc in (mpc_proc, gimbal_proc, chassis_proc):
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
        for ep in (rc_pty, nav_pty, ref_pty, vision_bridge, ib_bridge):
            ep.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
