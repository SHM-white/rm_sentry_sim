#!/usr/bin/env python3
"""Run the competition HIL scene and its local vision client together."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
AUTOAIM = Path("/home/shm-white/RM2026-AutoAim")
CAMERA = Path("/tmp/rm_sentry_cam.sock")
MPC = Path("/tmp/rm_sentry_mpc")


def _arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--target-mode", choices=("static", "spin", "strafe_spin"), default="spin")
    parser.add_argument("--target-dist", type=float, default=3.2)
    parser.add_argument("--target-omega", type=float, default=3.0)
    parser.add_argument("--target-color", choices=("red", "blue"), default="red")
    parser.add_argument("--realism", type=Path, default=ROOT / "configs/realism_gimbal_real.yaml")
    parser.add_argument("--headless", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--autoaim-bin", type=Path, default=AUTOAIM / "build/auto_aim_debug_mpc")
    parser.add_argument("--autoaim-config", type=Path, default=AUTOAIM / "configs/sentry_mujoco.yaml")
    parser.add_argument("--yolo-name", default="yolov5")
    parser.add_argument("--yolo-model", default="assets/yolov5.xml")
    parser.add_argument("--camera-fps", type=float, default=30.0)
    parser.add_argument("--bullet-speed", type=float, default=15.0)
    parser.add_argument("--stats-json", type=Path, default=ROOT / "build_fw/vision_stats.json")
    return parser.parse_args()


def _hil_command(args):
    command = [
        sys.executable, str(ROOT / "sim/run_hil.py"), "--preset", "off", "--start-mode", "nav",
        "--target-car", "--camera-stream", "--no-tty-keys", "--duration", str(args.duration),
        "--realism", str(args.realism.resolve()), "--target-mode", args.target_mode,
        "--target-dist", str(args.target_dist), "--target-omega", str(args.target_omega),
        "--target-color", args.target_color, "--camera-fps", str(args.camera_fps),
        "--bullet-speed", str(args.bullet_speed), "--camera-socket", str(CAMERA),
        "--auto-calibrate-config", str(args.autoaim_config.resolve()),
        "--yolo-name", args.yolo_name, "--yolo-model", args.yolo_model,
        "--stats-json", str(args.stats_json.resolve()),
    ]
    if args.headless:
        command.append("--headless")
    return command


def _revision(path):
    try:
        stat = path.lstat()
    except FileNotFoundError:
        return None
    return stat.st_ino, stat.st_ctime_ns


def _wait_ready(hil, config, previous):
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if hil.poll() is not None:
            raise RuntimeError(f"HIL exited during startup (status {hil.returncode})")
        if (CAMERA.is_socket() and MPC.exists() and config.is_file()
                and all(_revision(path) != old for path, old in previous.items())):
            return
        time.sleep(0.05)
    raise TimeoutError("Timed out waiting for fresh calibration, camera socket and MPC PTY")


def _stop(proc, sig=signal.SIGTERM):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(sig)
    try:
        proc.wait(timeout=6.0)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def main() -> int:
    args = _arguments()
    config = args.autoaim_config.resolve()
    previous = {path: _revision(path) for path in (config, CAMERA, MPC)}
    old_stats = _revision(args.stats_json)
    hil = client = None
    try:
        hil = subprocess.Popen(_hil_command(args), cwd=ROOT, start_new_session=True)
        _wait_ready(hil, config, previous)
        client = subprocess.Popen([
            str(args.autoaim_bin.resolve()), str(config), "--headless=true",
            "--enable-control=true", "--omniscope=false",
        ], cwd=AUTOAIM, start_new_session=True)
        while hil.poll() is None:
            if client.poll() is not None and CAMERA.is_socket():
                raise RuntimeError(f"Vision client exited early (status {client.returncode})")
            time.sleep(0.05)
        return hil.returncode
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError) as exc:
        print(f"[vision] {exc}", file=sys.stderr)
        return 1
    finally:
        _stop(client, signal.SIGINT)
        _stop(hil, signal.SIGTERM)
        if args.stats_json.is_file() and _revision(args.stats_json) != old_stats:
            stats = json.loads(args.stats_json.read_text(encoding="utf-8"))
            print("[vision] Camera, geometric tracking and scoring results")
            print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    sys.exit(main())
