#!/usr/bin/env python3
"""Run the competition HIL scene and its local vision client together."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
AUTOAIM = Path(os.environ.get("RM2026_AUTOAIM", "/home/shm-white/RM2026-AutoAim"))
CAMERA = Path("/tmp/rm_sentry_cam.sock")
MPC = Path("/tmp/rm_sentry_mpc")
TRAJECTORY_FLAGS = ("--strafe-amp", "--strafe-hz", "--radial-amp", "--radial-hz")


def _arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=ROOT / "models/sentry_lite.xml")
    parser.add_argument("--start-mode", choices=("safe", "manual", "nav", "cruise", "cruise_spin"), default="nav")
    parser.add_argument("--preset", choices=("off", "bug1", "bug2", "all", "replay"), default="off")
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--target-mode", default="spin",
                        choices=("static", "spin", "strafe", "complex", "strafe_spin", "complex_spin"))
    parser.add_argument("--target-dist", type=float, default=3.2)
    parser.add_argument("--target-omega", type=float, default=3.0)
    for flag in TRAJECTORY_FLAGS:
        parser.add_argument(flag, type=float, default=None)
    parser.add_argument("--target-color", choices=("red", "blue"), default="red")
    parser.add_argument("--realism", default=str(ROOT / "configs/realism_gimbal_real.yaml"),
                        help="Realism YAML path, or 'none' to disable")
    parser.add_argument("--delay-ms", type=float, default=10.0)
    parser.add_argument("--gimbal-exe", type=Path)
    parser.add_argument("--chassis-exe", type=Path)
    parser.add_argument("--no-noise", action="store_true")
    parser.add_argument("--no-panel", action="store_true")
    parser.add_argument("--fw-logs", action="store_true")
    parser.add_argument("--judge-gui", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--nav-window", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--headless", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--vision-gui", action=argparse.BooleanOptionalAction, default=False,
                        help="Show RM2026-AutoAim OpenCV HUD window when a display is available")
    parser.add_argument("--omniscope", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--autoaim-bin", type=Path, default=AUTOAIM / "build/auto_aim_debug_mpc")
    parser.add_argument("--autoaim-config", type=Path, default=AUTOAIM / "configs/sentry_mujoco.yaml")
    parser.add_argument("--yolo-name", default="yolov8")
    parser.add_argument("--yolo-model", default="assets/yolov8.xml")
    parser.add_argument("--camera-fps", type=float, default=100.0)
    parser.add_argument("--bullet-speed", type=float, default=15.0)
    parser.add_argument("--stats-json", type=Path, default=ROOT / "build_fw/vision_stats.json")
    return parser.parse_args()


def _hil_command(args):
    command = [
        sys.executable, str(ROOT / "sim/run_hil.py"),
        "--model", str(args.model.resolve()),
        "--preset", args.preset,
        "--start-mode", args.start_mode,
        "--delay-ms", str(args.delay_ms),
        "--target-car", "--camera-stream", "--no-tty-keys",
        "--duration", str(args.duration),
        "--target-mode", args.target_mode,
        "--target-dist", str(args.target_dist),
        "--target-omega", str(args.target_omega),
        "--target-color", args.target_color,
        "--camera-fps", str(args.camera_fps),
        "--bullet-speed", str(args.bullet_speed),
        "--camera-socket", str(CAMERA),
        "--auto-calibrate-config", str(args.autoaim_config.resolve()),
        "--yolo-name", args.yolo_name,
        "--yolo-model", args.yolo_model,
        "--stats-json", str(args.stats_json.resolve()),
    ]
    for flag in TRAJECTORY_FLAGS:
        value = getattr(args, flag[2:].replace("-", "_"))
        if value is not None:
            command.extend([flag, str(value)])
    if args.gimbal_exe is not None:
        command.extend(["--gimbal-exe", str(args.gimbal_exe.resolve())])
    if args.chassis_exe is not None:
        command.extend(["--chassis-exe", str(args.chassis_exe.resolve())])
    realism_raw = (args.realism or "").strip()
    if realism_raw and realism_raw.lower() != "none":
        command.extend(["--realism", str(Path(realism_raw).resolve())])
    if args.no_noise:
        command.append("--no-noise")
    if args.no_panel:
        command.append("--no-panel")
    if args.fw_logs:
        command.append("--fw-logs")
    command.append("--judge-gui" if args.judge_gui else "--no-judge-gui")
    command.append("--nav-window" if args.nav_window else "--no-nav-window")
    if args.headless:
        command.append("--headless")
    return command


def _revision(path):
    try:
        stat = path.lstat()
    except FileNotFoundError:
        return None
    return stat.st_ino, stat.st_ctime_ns


def _wait_ready(hil, config, previous, stop_flag):
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        if stop_flag[0]:
            return False
        if hil.poll() is not None:
            raise RuntimeError(f"HIL exited during startup (status {hil.returncode})")
        if (CAMERA.is_socket() and MPC.exists() and config.is_file()
                and all(_revision(path) != old for path, old in previous.items())):
            return True
        time.sleep(0.05)
    raise TimeoutError("Timed out waiting for fresh calibration, camera socket and MPC PTY")


def _stop(proc, sig=signal.SIGTERM):
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.send_signal(sig)
    except OSError:
        return
    try:
        proc.wait(timeout=6.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except OSError:
            proc.kill()
        proc.wait()


def _port_open(host: str, port: int) -> bool:
    try:
        with socket.create_connection((host, port), timeout=0.3):
            return True
    except OSError:
        return False


def _ensure_omniscope_host(open_browser: bool):
    url = "http://127.0.0.1:8080/?feature=watch&sender=sentry_auto_aim"
    if _port_open("127.0.0.1", 8080):
        print(f"[vision] OmniScope 门户已运行: {url}", flush=True)
        return None
    starter = AUTOAIM / "third_party" / "OmniScope" / "start.sh"
    if not starter.is_file():
        print(f"[vision] 未找到 OmniScope 启动脚本: {starter}", file=sys.stderr, flush=True)
        return None
    cmd = ["bash", str(starter), "--port", "8080"]
    if not open_browser:
        cmd.append("--no-browser")
    print(f"[vision] 正在自动启动 OmniScope 门户: {url}", flush=True)
    return subprocess.Popen(cmd, cwd=starter.parent, start_new_session=True)


def main() -> int:
    args = _arguments()
    autoaim_bin = args.autoaim_bin.resolve()
    if not autoaim_bin.is_file():
        print(f"[vision] 未找到自瞄可执行文件: {autoaim_bin}", file=sys.stderr, flush=True)
        return 1

    stop_flag = [False]

    def _handle_stop(_signum, _frame):
        stop_flag[0] = True

    signal.signal(signal.SIGINT, _handle_stop)
    signal.signal(signal.SIGTERM, _handle_stop)

    config = args.autoaim_config.resolve()
    previous = {path: _revision(path) for path in (config, CAMERA, MPC)}
    old_stats = _revision(args.stats_json)
    summary_path = args.stats_json.resolve().with_suffix(".vision_summary.json")
    old_summary = _revision(summary_path)
    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    use_vision_gui = bool(args.vision_gui and has_display)
    hil = client = omni_host = None
    try:
        summary_path.parent.mkdir(parents=True, exist_ok=True)
        if args.omniscope:
            omni_host = _ensure_omniscope_host(open_browser=has_display)
        hil = subprocess.Popen(_hil_command(args), cwd=ROOT, start_new_session=True)
        if not _wait_ready(hil, config, previous, stop_flag):
            return 0
        env = os.environ.copy()
        env.setdefault("OMP_NUM_THREADS", "2")
        env.setdefault("OPENBLAS_NUM_THREADS", "1")
        env.setdefault("MKL_NUM_THREADS", "1")
        client = subprocess.Popen([
            str(autoaim_bin),
            str(config),
            f"--headless={'false' if use_vision_gui else 'true'}",
            "--enable-control=true",
            "--summary-json", str(summary_path),
            f"--omniscope={'true' if args.omniscope else 'false'}",
        ], cwd=AUTOAIM, env=env, start_new_session=True)
        while hil.poll() is None and not stop_flag[0]:
            if client.poll() is not None:
                if client.returncode == 0:
                    print("[vision] 自瞄窗口已关闭，正在结束仿真...", flush=True)
                    break
                if CAMERA.is_socket():
                    raise RuntimeError(f"Vision client exited early (status {client.returncode})")
                break
            time.sleep(0.05)
        if stop_flag[0]:
            return 0
        return hil.returncode if hil.poll() is not None else 0
    except (OSError, RuntimeError, TimeoutError) as exc:
        print(f"[vision] {exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        _stop(client, signal.SIGINT)
        _stop(hil, signal.SIGTERM)
        _stop(omni_host, signal.SIGTERM)
        if args.stats_json.is_file() and _revision(args.stats_json) != old_stats:
            stats = json.loads(args.stats_json.read_text(encoding="utf-8"))
            if client is not None and summary_path.is_file() and _revision(summary_path) != old_summary:
                try:
                    summary = json.loads(summary_path.read_text(encoding="utf-8"))
                except (OSError, ValueError) as exc:
                    print(f"[vision] Ignoring unreadable summary: {exc}", file=sys.stderr)
                else:
                    if isinstance(summary, dict):
                        stats["vision_summary"] = summary
                        args.stats_json.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
            print("[vision] Camera, geometric tracking and scoring results", flush=True)
            print(json.dumps(stats, indent=2), flush=True)


if __name__ == "__main__":
    sys.exit(main())
