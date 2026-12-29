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
import fcntl
import json
import math
import os
import pty
import queue
import signal
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path
from typing import Any

# Keep small vector operations single-threaded in HIL and spawned camera workers.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

# Spawn reimports this module before invoking the renderer worker.
if __name__ == "__mp_main__" and "--camera-stream" in sys.argv and sys.platform == "linux":
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "sim"))

from control_panel import (  # noqa: E402
    ControlPanelBridge,
    TtyKeyReader,
    VIEWER_KEY_6,
    VIEWER_KEY_7,
    VIEWER_KEY_8,
    VIEWER_KEY_9,
    VIEWER_KEY_DELETE,
    VIEWER_KEY_DOWN,
    VIEWER_KEY_END,
    VIEWER_KEY_F6,
    VIEWER_KEY_F7,
    VIEWER_KEY_F8,
    VIEWER_KEY_F9,
    VIEWER_KEY_F10,
    VIEWER_KEY_F11,
    VIEWER_KEY_F12,
    VIEWER_KEY_KP_0,
    VIEWER_KEY_KP_2,
    VIEWER_KEY_KP_4,
    VIEWER_KEY_KP_5,
    VIEWER_KEY_KP_6,
    VIEWER_KEY_KP_7,
    VIEWER_KEY_KP_8,
    VIEWER_KEY_KP_9,
    VIEWER_KEY_KP_ADD,
    VIEWER_KEY_KP_DECIMAL,
    VIEWER_KEY_KP_SUBTRACT,
    VIEWER_KEY_UP,
)
from hw_bridge import (CanImuHwBridge, Dr16Emulator, SMALL_YAW_CENTER_RAD,
                       SMALL_YAW_MIN_REL, SMALL_YAW_MAX_REL,
                       SMALL_YAW_USABLE_MIN_REL, SMALL_YAW_USABLE_MAX_REL)  # noqa: E402
from telemetry import TelemetryPublisher  # noqa: E402
from scenario import Scenario, TimelineScenario  # noqa: E402
from virtual_serial import VirtualSerialBridge  # noqa: E402
from visualizer import HILViewer  # noqa: E402
from native_clock import NativeClock  # noqa: E402

# ============================================================================
# 复现预设：单分支、运行时切换（不再需要切 git 分支）。
#   --preset / 环境变量 SIM_PRESET = off | bug1 | bug2 | all | replay（本分支默认 all）
#   off    正常仿真
#   bug1   manual + carrier BMI088 gyro z 缓慢零偏（现象1：小Yaw左漂、大Yaw附加速度）
#   bug2   manual + 大 Yaw 150ms 转矩滞后（现象2：摆头后约2Hz尾部振荡）
#   all    manual + 同时打开现象1+现象2的非理想项（一次运行可先后观察两个现象）
#   replay nav + 回放实车 MPC 指令 + replay_damped 配置
# 用法：SIM_PRESET=all ./start.sh   或   .venv/bin/python sim/run_hil.py --preset bug1
# ============================================================================
PRESET_CHOICES = ("off", "bug1", "bug2", "all", "replay")
# 单分支 sim-repro-all 默认直接复现全部；正常仿真用 SIM_PRESET=off / --preset off。
DEFAULT_PRESET = "all"
PRESET_REPLAY_CSV = PROJECT_ROOT / "data" / "real_runs" / "spinning_target_1796977276076.csv"
PRESET_BUG1_REALISM = PROJECT_ROOT / "configs" / "fidelity" / "bug1_carrier_bias.yaml"
PRESET_BUG2_REALISM = PROJECT_ROOT / "analysis" / "repro" / "configs" / "big_lag_only.yaml"
PRESET_ALL_REALISM = PROJECT_ROOT / "configs" / "fidelity" / "repro_all.yaml"
PRESET_REPLAY_REALISM = PROJECT_ROOT / "analysis" / "repro" / "configs" / "replay_damped.yaml"


def _apply_preset(args: argparse.Namespace) -> None:
    preset = (args.preset or os.environ.get("SIM_PRESET", DEFAULT_PRESET)).strip().lower() or "off"
    if preset not in PRESET_CHOICES:
        raise SystemExit(f"unknown preset: {preset} (choices: {', '.join(PRESET_CHOICES)})")
    args.preset = preset
    if preset == "off":
        return
    args.with_mpc = False  # 复现预设统一不开内置自瞄，避免和场景/回放冲突
    if preset in ("bug1", "all"):
        # 现象1：carrier BMI088 planar-yaw 零偏升温漂移，经静止锁存 reference_rate 漏进
        # 手动世界角目标 -> 小 Yaw 左漂 + allocator 中心项把 delta 变成大 Yaw 附加 world rate。
        args.start_mode = "manual"
        if not args.realism:
            args.realism = PRESET_ALL_REALISM if preset == "all" else PRESET_BUG1_REALISM
    elif preset == "bug2":
        args.start_mode = "manual"
        if not args.realism:
            args.realism = PRESET_BUG2_REALISM
    elif preset == "replay":
        args.start_mode = "nav"
        if not args.replay_csv:
            args.replay_csv = str(PRESET_REPLAY_CSV)
            args.replay_source = "mpc"
            args.delay_ms = 0.0
            if not args.realism:
                args.realism = PRESET_REPLAY_REALISM
    print(f"[HIL] preset={preset} start_mode={args.start_mode} realism={args.realism}", flush=True)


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


def _load_firmware_label() -> str:
    meta_path = PROJECT_ROOT / "build_fw" / "firmware_meta.json"
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            ref = meta.get("ref", "unknown")
            sha = meta.get("sha", "unknown")
            return f"{ref} @ {sha}"
        except (OSError, json.JSONDecodeError):
            pass
    return "unknown (rebuild with scripts/build_firmware.sh)"


def main() -> int:
    parser = argparse.ArgumentParser(description="MuJoCo + Real Zephyr Dual-Board Firmware HIL Simulation")
    parser.add_argument("--model", default=str(PROJECT_ROOT / "models" / "sentry_lite.xml"))
    parser.add_argument("--start-mode", choices=["safe", "manual", "nav", "cruise", "cruise_spin"], default="cruise_spin")
    parser.add_argument("--with-mpc", action="store_true", help="Launch TinyMPC client on /tmp/rm_sentry_mpc")
    parser.add_argument("--replay-csv")
    parser.add_argument("--replay-source", choices=("mpc", "ref"), default="mpc")
    parser.add_argument("--replay-rate", type=float, default=100.0)
    parser.add_argument("--replay-start-delay", type=float, default=3.2)
    parser.add_argument("--replay-speed", type=float, default=1.0)
    parser.add_argument("--replay-loop", action="store_true")
    parser.add_argument("--replay-log", type=Path, help="Actual send CSV plus .clock.json telemetry clock anchor")
    parser.add_argument("--log-csv")
    scenario_options = parser.add_mutually_exclusive_group()
    scenario_options.add_argument("--scenario", choices=("none", "manual_hold", "manual_sway", "manual_step", "manual_flick"), default="none")
    scenario_options.add_argument("--script", type=Path, help="JSON RC timeline in MuJoCo simulation seconds; requires manual start")
    parser.add_argument("--scenario-amp", type=float, default=0.15)
    parser.add_argument("--scenario-hz", type=float, default=0.5)
    parser.add_argument("--scenario-start", type=float, default=6.0)
    parser.add_argument("--scenario-dur", type=float, default=10.0)
    parser.add_argument("--realism", type=Path)
    parser.add_argument("--realism-scale", type=float, default=1.0,
                        help="Multiply YAML scale; only used with --realism; enabled=false and scale=0 stay disabled")
    parser.add_argument("--realism-seed", type=int, default=None, help="Override the realism RNG seed")
    parser.add_argument("--pace-steps", type=int, choices=(1, 2, 4), default=1,
                        help="Plant steps per wall-clock deadline; 1 avoids 500/250 Hz feedback bursts")
    parser.add_argument("--gimbal-exe", type=Path, default=None, help="Override the gimbal Zephyr executable")
    parser.add_argument("--chassis-exe", type=Path, default=None, help="Override the chassis Zephyr executable")
    parser.add_argument("--firmware-clock", choices=("lockstep", "wall"), default="lockstep",
                        help="Share plant time with native_sim (default); wall is for timing diagnostics")
    parser.add_argument("--diagnostic-stall-ms", type=float, default=0.0,
                        help="Host-only pause every 33 plant steps, for timing validation")
    parser.add_argument("--preset", choices=PRESET_CHOICES, default=None,
                        help="复现预设；也可用环境变量 SIM_PRESET（start.sh 直接继承）")
    parser.add_argument("--traj", choices=["fixed", "sine", "rect", "orbit"], default="rect")
    parser.add_argument("--mpc-rate", type=float, default=100.0)
    parser.add_argument("--delay-ms", type=float, default=10.0, help="Vision serial RX FIFO delay (ms)")
    parser.add_argument("--no-noise", action="store_true")
    parser.add_argument("--noise-scale", type=float, default=1.0, help="Scale factor for simulated IMU/encoder/backlash noise")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-panel", action="store_true", help="Do not launch the isolated Tkinter Control Pad")
    parser.add_argument("--no-tty-keys", action="store_true", help="Disable terminal direct keyboard controls")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--fw-logs", action="store_true", help="Print stdout from both Zephyr executables")
    vision = parser.add_argument_group("competition scene and offscreen camera")
    vision.add_argument("--target-car", action="store_true")
    vision.add_argument("--target-color", choices=("red", "blue"), default="red")
    vision.add_argument("--target-mode", default="spin",
                        choices=("static", "spin", "strafe", "complex", "strafe_spin", "complex_spin"))
    vision.add_argument("--target-dist", type=float, default=3.2)
    vision.add_argument("--target-omega", type=float, default=3.0)
    vision.add_argument("--strafe-amp", type=float, default=0.6)
    vision.add_argument("--strafe-hz", type=float, default=0.25)
    vision.add_argument("--radial-amp", type=float, default=0.45)
    vision.add_argument("--radial-hz", type=float, default=0.17)
    vision.add_argument("--camera-stream", action="store_true")
    vision.add_argument("--camera-fps", type=float, default=100.0)
    vision.add_argument("--camera-socket", default="/tmp/rm_sentry_cam.sock")
    vision.add_argument("--camera-width", type=int, default=1440)
    vision.add_argument("--camera-height", type=int, default=1080)
    vision.add_argument("--camera-noise", type=float, default=2.0)
    vision.add_argument("--auto-calibrate-config", type=Path)
    vision.add_argument("--yolo-name", default="yolov5")
    vision.add_argument("--yolo-model", default="assets/yolov5.xml")
    vision.add_argument("--bullet-speed", type=float, default=15.0)
    vision.add_argument("--stats-json", type=Path)
    comm = parser.add_argument_group("referee system and navigation UART windows")
    comm.add_argument("--judge-gui", action=argparse.BooleanOptionalAction, default=False,
                      help="Launch RM-XTYF-JudgeSystem PySide6 panel connected to /tmp/rm_sentry_ref_host")
    comm.add_argument("--judge-auto-start", action=argparse.BooleanOptionalAction, default=True,
                      help="Auto-start periodic RM2027 referee frames when --judge-gui connects")
    comm.add_argument("--nav-window", action=argparse.BooleanOptionalAction, default=False,
                      help="Launch simulated Decision/Navigation UART window connected to /tmp/rm_sentry_nav_host")
    args = parser.parse_args()
    _apply_preset(args)
    if args.camera_stream and (not math.isfinite(args.camera_fps) or args.camera_fps <= 0):
        parser.error("--camera-fps must be finite and positive")
    if args.camera_width <= 0 or args.camera_height <= 0 or args.camera_noise < 0:
        parser.error("camera dimensions must be positive and noise nonnegative")
    if not math.isfinite(args.diagnostic_stall_ms) or args.diagnostic_stall_ms < 0:
        parser.error("--diagnostic-stall-ms must be finite and nonnegative")
    if args.replay_csv and args.with_mpc:
        parser.error("--replay-csv and --with-mpc are mutually exclusive")
    if args.scenario != "none" and args.start_mode != "manual":
        parser.error("--scenario requires --start-mode manual")
    if args.script and args.start_mode != "manual":
        parser.error("--script requires --start-mode manual")
    try:
        scenario = (TimelineScenario(args.script) if args.script else
                    Scenario(args.scenario, args.scenario_amp, args.scenario_hz, args.scenario_start, args.scenario_dur))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if args.replay_csv:
        if not Path(args.replay_csv).is_file():
            parser.error(f"Replay CSV not found: {args.replay_csv}")
        if not all(math.isfinite(v) and v > 0 for v in (args.replay_rate, args.replay_speed)):
            parser.error("--replay-rate and --replay-speed must be finite and positive")
        if not math.isfinite(args.replay_start_delay) or args.replay_start_delay < 0:
            parser.error("--replay-start-delay must be finite and nonnegative")
    bridge_options = {}
    if args.realism:
        if not (PROJECT_ROOT / "sim" / "realism.py").is_file():
            parser.error("--realism requires sim/realism.py, which is not installed")
        from realism import load_realism_config
        bridge_options["realism"] = load_realism_config(args.realism, scale=args.realism_scale)
        if args.realism_seed is not None:
            bridge_options["realism"].seed = int(args.realism_seed)

    gimbal_exe = args.gimbal_exe.resolve() if args.gimbal_exe else PROJECT_ROOT / "build_fw" / "sentry_gimbal" / "zephyr" / "zephyr.exe"
    chassis_exe = args.chassis_exe.resolve() if args.chassis_exe else PROJECT_ROOT / "build_fw" / "sentry_chassis" / "zephyr" / "zephyr.exe"
    if not gimbal_exe.is_file() or not chassis_exe.is_file():
        print(
            "ERROR: Zephyr native_sim binaries not found. Run:\n"
            f"  bash {PROJECT_ROOT / 'scripts' / 'build_firmware.sh'} --ref main",
            file=sys.stderr,
        )
        return 1

    fw_label = _load_firmware_label()

    target = ballistics = camera = tracking = None
    if args.target_car or args.camera_stream or args.auto_calibrate_config:
        import target_scene

        scene_path, _ = target_scene.build_target_scene_xml(
            args.model, width=args.camera_width, height=args.camera_height,
            dist=args.target_dist, color=args.target_color, include_target=args.target_car)
        args.model = str(scene_path)

    # Create all virtual serial ports BEFORE launching Zephyr processes
    fw_clock = NativeClock() if args.firmware_clock == "lockstep" else None
    ib_bridge = VirtualSerialBridge("/tmp/rm_sentry_ib_g", "/tmp/rm_sentry_ib_c", rx_delay_ms=0.5, tx_delay_ms=0.5,
                                    clocked=fw_clock is not None)
    vision_bridge = VirtualSerialBridge("/tmp/rm_sentry_mcu", "/tmp/rm_sentry_mpc", rx_delay_ms=args.delay_ms, tx_delay_ms=2.0,
                                        clocked=fw_clock is not None)
    diag_gimbal_bridge = VirtualSerialBridge(
        "/tmp/rm_sentry_diag_gimbal_mcu",
        "/tmp/rm_sentry_diag_gimbal",
        rx_delay_ms=0.0,
        tx_delay_ms=0.0,
        clocked=False,
        max_queue_bytes=65536,
    )
    diag_chassis_bridge = VirtualSerialBridge(
        "/tmp/rm_sentry_diag_chassis_mcu",
        "/tmp/rm_sentry_diag_chassis",
        rx_delay_ms=0.0,
        tx_delay_ms=0.0,
        clocked=False,
        max_queue_bytes=65536,
    )
    rc_pty = SinglePtyEndpoint("/tmp/rm_sentry_rc")
    nav_bridge = VirtualSerialBridge(
        "/tmp/rm_sentry_nav",
        "/tmp/rm_sentry_nav_host",
        rx_delay_ms=1.0,
        tx_delay_ms=1.0,
        clocked=False,
        max_queue_bytes=65536,
    )
    ref_bridge = VirtualSerialBridge(
        "/tmp/rm_sentry_ref",
        "/tmp/rm_sentry_ref_host",
        rx_delay_ms=1.0,
        tx_delay_ms=1.0,
        clocked=False,
        max_queue_bytes=65536,
    )

    model = mujoco.MjModel.from_xml_path(args.model)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    model.opt.timestep = 0.001  # 1000 Hz physics

    if args.target_car:
        from ballistics import BallisticTracker

        target = target_scene.TargetCarController(
            model, mode=args.target_mode, omega=args.target_omega,
            strafe_amp=args.strafe_amp, strafe_hz=args.strafe_hz,
            radial_amp=args.radial_amp, radial_hz=args.radial_hz,
        )
        ballistics = BallisticTracker(bullet_speed=args.bullet_speed,
                                      mocap_ids=target_scene.get_ball_mocap_ids(model))
        ballistics.sync_mocap(data)
        muzzle_id = model.site("muzzle_site").id
    if args.auto_calibrate_config:
        calib = target_scene.compute_sim_camera_calibration(
            model, data, width=args.camera_width, height=args.camera_height)
        target_scene.write_autoaim_sim_config(
            calib, args.auto_calibrate_config, enemy_color=args.target_color,
            socket_path=args.camera_socket, bullet_speed=args.bullet_speed,
            yolo_name=args.yolo_name, model_path=args.yolo_model)
    if args.camera_stream:
        # Keep fractional ticks so 60 and 30 Hz maintain their requested average.
        camera_period = max(1.0, 1000 / args.camera_fps)
        next_camera_step = camera_period
        if target is not None:
            tracking = target_scene.TrackingStats(model, args.camera_width, args.camera_height)

    hw = CanImuHwBridge(model, data, noise_enabled=not args.no_noise, noise_scale=args.noise_scale, **bridge_options)
    dr16 = Dr16Emulator(target_mode=args.start_mode, realism=bridge_options.get("realism"))
    telemetry = TelemetryPublisher(udp_host="127.0.0.1", udp_port=9870, udp_enabled=True,
                                   csv_path=Path(args.log_csv) if args.log_csv else None)

    # Spawn real Zephyr firmware processes + optional MPC client
    fw_out = None if args.fw_logs else subprocess.DEVNULL
    if fw_clock is not None:
        gimbal_proc = fw_clock.launch(gimbal_exe, stdout=fw_out, stderr=fw_out)
        chassis_proc = fw_clock.launch(chassis_exe, stdout=fw_out, stderr=fw_out)
    else:
        gimbal_proc = subprocess.Popen([str(gimbal_exe)], stdout=fw_out, stderr=fw_out)
        chassis_proc = subprocess.Popen([str(chassis_exe)], stdout=fw_out, stderr=fw_out)
    print(f"[HIL] firmware_clock={args.firmware_clock}; physics=1000 Hz, CAN/BMI=500 Hz, head=250 Hz")
    print("[HIL] diagnostic PTYs: gimbal=/tmp/rm_sentry_diag_gimbal chassis=/tmp/rm_sentry_diag_chassis")
    print("[HIL] referee PTY=/tmp/rm_sentry_ref_host  nav PTY=/tmp/rm_sentry_nav_host")

    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    judge_proc = None
    nav_proc = None
    if not args.headless and has_display:
        if args.judge_gui:
            judge_proc = subprocess.Popen(
                [
                    sys.executable,
                    str(PROJECT_ROOT / "sim" / "judge_bridge.py"),
                    "--port", "/tmp/rm_sentry_ref_host",
                    "--auto-connect",
                    "--auto-start" if args.judge_auto_start else "--no-auto-start",
                ],
                cwd=str(PROJECT_ROOT),
            )
            print("[HIL] Launched RM-XTYF-JudgeSystem control panel -> /tmp/rm_sentry_ref_host", flush=True)
        if args.nav_window:
            nav_proc = subprocess.Popen(
                [
                    sys.executable,
                    str(PROJECT_ROOT / "sim" / "nav_comm_window.py"),
                    "--port", "/tmp/rm_sentry_nav_host",
                    "--auto-connect",
                ],
                cwd=str(PROJECT_ROOT),
            )
            print("[HIL] Launched Decision/Navigation UART window -> /tmp/rm_sentry_nav_host", flush=True)

    mpc_proc = None
    replay_proc = None
    if args.replay_csv:
        replay_proc = subprocess.Popen([
            sys.executable, str(PROJECT_ROOT / "sim" / "replay_client.py"),
            "--csv", args.replay_csv, "--port", "/tmp/rm_sentry_mpc",
            "--rate", str(args.replay_rate), "--source", args.replay_source,
            "--start-delay", str(args.replay_start_delay), "--speed", str(args.replay_speed),
        ] + (["--loop"] if args.replay_loop else [])
          + (["--log", str(args.replay_log)] if args.replay_log else []))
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
    viewer_events: queue.Queue[dict[str, Any]] = queue.Queue()

    def _sig(_s: int, _f: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    def _print_status() -> None:
        print(
            f"[HIL | {fw_label}] Mode={dr16.mode_label()} (target={dr16.target_mode}) | "
            f"Manual(vx={dr16.vx_norm:+.1f}, vy={dr16.vy_norm:+.1f}, yaw={dr16.gimbal_yaw_norm:+.1f}, "
            f"pitch={dr16.gimbal_pitch_norm:+.1f}, spin={dr16.manual_spin}, fire={dr16.fire}) | "
            f"VisionDelay={delay_ms:.0f}ms | {'PAUSED' if paused else 'RUNNING'}",
            flush=True,
        )

    def _toggle_axis(cur: float, val: float) -> float:
        if val > 0:
            return 0.0 if cur > 0.25 else val
        return 0.0 if cur < -0.25 else val

    def _apply_event(ev: dict[str, Any]) -> bool:
        nonlocal paused, reset_req, delay_ms
        etype = ev.get("type")
        if etype == "mode":
            dr16.set_mode(str(ev.get("mode", "")))
            return True
        if etype == "axes":
            dr16.vx_norm = float(ev.get("vx", 0.0))
            dr16.vy_norm = float(ev.get("vy", 0.0))
            dr16.gimbal_yaw_norm = float(ev.get("yaw", 0.0))
            dr16.gimbal_pitch_norm = float(ev.get("pitch", 0.0))
            return True
        if etype == "action":
            act = str(ev.get("action", ""))
            if act == "pause":
                paused = not paused
            elif act == "reset":
                reset_req = True
            elif act == "stop":
                dr16.stop_manual_motion()
            elif act == "spin":
                if dr16.active_mode in ("cruise", "cruise_spin"):
                    dr16.set_mode("cruise" if dr16.active_mode == "cruise_spin" else "cruise_spin")
                else:
                    dr16.manual_spin = not dr16.manual_spin
            elif act == "fire":
                dr16.fire = not dr16.fire
            elif act == "delay_dec":
                delay_ms = max(0.0, delay_ms - 5.0)
                vision_bridge.set_delay_ms(delay_ms)
            elif act == "delay_inc":
                delay_ms = min(50.0, delay_ms + 5.0)
                vision_bridge.set_delay_ms(delay_ms)
            elif act == "toggle_vx_pos":
                dr16.vx_norm = _toggle_axis(dr16.vx_norm, 0.8)
            elif act == "toggle_vx_neg":
                dr16.vx_norm = _toggle_axis(dr16.vx_norm, -0.8)
            elif act == "toggle_vy_pos":
                dr16.vy_norm = _toggle_axis(dr16.vy_norm, 0.8)
            elif act == "toggle_vy_neg":
                dr16.vy_norm = _toggle_axis(dr16.vy_norm, -0.8)
            elif act == "toggle_yaw_pos":
                dr16.gimbal_yaw_norm = _toggle_axis(dr16.gimbal_yaw_norm, 0.8)
            elif act == "toggle_yaw_neg":
                dr16.gimbal_yaw_norm = _toggle_axis(dr16.gimbal_yaw_norm, -0.8)
            elif act == "toggle_pitch_pos":
                dr16.gimbal_pitch_norm = _toggle_axis(dr16.gimbal_pitch_norm, 0.6)
            elif act == "toggle_pitch_neg":
                dr16.gimbal_pitch_norm = _toggle_axis(dr16.gimbal_pitch_norm, -0.6)
            else:
                return False
            return True
        return False

    def _on_viewer_key(keycode: int) -> None:
        # Strictly zero-conflict GLFW keys (none of A-Z, 0-5, Space, [, ], Left/Right, F1-F5).
        key_map: dict[int, dict[str, Any]] = {
            VIEWER_KEY_F6: {"type": "mode", "mode": "safe"},
            VIEWER_KEY_F7: {"type": "mode", "mode": "manual"},
            VIEWER_KEY_F8: {"type": "mode", "mode": "nav"},
            VIEWER_KEY_F9: {"type": "mode", "mode": "cruise"},
            VIEWER_KEY_F10: {"type": "mode", "mode": "cruise_spin"},
            VIEWER_KEY_F11: {"type": "action", "action": "pause"},
            VIEWER_KEY_F12: {"type": "action", "action": "reset"},
            VIEWER_KEY_6: {"type": "action", "action": "spin"},
            VIEWER_KEY_7: {"type": "action", "action": "fire"},
            VIEWER_KEY_8: {"type": "action", "action": "delay_dec"},
            VIEWER_KEY_9: {"type": "action", "action": "delay_inc"},
            VIEWER_KEY_KP_0: {"type": "action", "action": "spin"},
            VIEWER_KEY_KP_DECIMAL: {"type": "action", "action": "fire"},
            VIEWER_KEY_KP_8: {"type": "action", "action": "toggle_vx_pos"},
            VIEWER_KEY_KP_2: {"type": "action", "action": "toggle_vx_neg"},
            VIEWER_KEY_KP_4: {"type": "action", "action": "toggle_vy_pos"},
            VIEWER_KEY_KP_6: {"type": "action", "action": "toggle_vy_neg"},
            VIEWER_KEY_KP_7: {"type": "action", "action": "toggle_yaw_pos"},
            VIEWER_KEY_KP_9: {"type": "action", "action": "toggle_yaw_neg"},
            VIEWER_KEY_KP_ADD: {"type": "action", "action": "toggle_pitch_pos"},
            VIEWER_KEY_KP_SUBTRACT: {"type": "action", "action": "toggle_pitch_neg"},
            VIEWER_KEY_UP: {"type": "action", "action": "toggle_pitch_pos"},
            VIEWER_KEY_DOWN: {"type": "action", "action": "toggle_pitch_neg"},
            VIEWER_KEY_KP_5: {"type": "action", "action": "stop"},
            VIEWER_KEY_DELETE: {"type": "action", "action": "stop"},
            VIEWER_KEY_END: {"type": "action", "action": "stop"},
        }
        ev = key_map.get(keycode)
        if ev is not None:
            viewer_events.put(ev)

    def _tty_key_to_event(key: str) -> dict[str, Any] | None:
        ch = key.upper() if len(key) == 1 else key
        tty_map: dict[str, dict[str, Any]] = {
            "1": {"type": "mode", "mode": "safe"},
            "2": {"type": "mode", "mode": "manual"},
            "3": {"type": "mode", "mode": "nav"},
            "4": {"type": "mode", "mode": "cruise"},
            "5": {"type": "mode", "mode": "cruise_spin"},
            "W": {"type": "action", "action": "toggle_vx_pos"},
            "S": {"type": "action", "action": "toggle_vx_neg"},
            "A": {"type": "action", "action": "toggle_vy_pos"},
            "D": {"type": "action", "action": "toggle_vy_neg"},
            "J": {"type": "action", "action": "toggle_yaw_pos"},
            "L": {"type": "action", "action": "toggle_yaw_neg"},
            "I": {"type": "action", "action": "toggle_pitch_pos"},
            "K": {"type": "action", "action": "toggle_pitch_neg"},
            "LEFT": {"type": "action", "action": "toggle_yaw_pos"},
            "RIGHT": {"type": "action", "action": "toggle_yaw_neg"},
            "UP": {"type": "action", "action": "toggle_pitch_pos"},
            "DOWN": {"type": "action", "action": "toggle_pitch_neg"},
            "X": {"type": "action", "action": "stop"},
            "0": {"type": "action", "action": "stop"},
            "T": {"type": "action", "action": "spin"},
            "F": {"type": "action", "action": "fire"},
            "P": {"type": "action", "action": "pause"},
            " ": {"type": "action", "action": "pause"},
            "R": {"type": "action", "action": "reset"},
            "[": {"type": "action", "action": "delay_dec"},
            "]": {"type": "action", "action": "delay_inc"},
        }
        return tty_map.get(ch)

    panel = ControlPanelBridge(
        panel_mode="hil",
        title=f"SkyWalker HIL Control Pad ({fw_label})",
        enabled=(not args.headless and not args.no_panel),
    )
    tty_keys = TtyKeyReader(enabled=(not args.no_tty_keys))

    print("=" * 94)
    print(f"[HIL] Real Zephyr Dual-Board Firmware Launched ({fw_label}):")
    print(f"  Gimbal ELF : {gimbal_exe}")
    print(f"  Chassis ELF: {chassis_exe}")
    print("  Note: Holding Safe for 2.6s while onboard BMI088 PlanarYawIntegrator calibrates...")
    if panel.active:
        print("  [CONTROL PAD] Floating Control Pad opened -> Hold WASD/IJKL/Arrows, 1-5, T, F, Space, R, [/], X (ZERO MuJoCo conflict)")
    if tty_keys.active:
        print("  [TERMINAL]    Terminal direct keys active -> 1-5 Mode | WASD/IJKL Move/Aim | X Stop | T Spin | F Fire | Space Pause | R Reset | [/] Delay")
    if not args.headless:
        print("  [3D WINDOW]   Zero-conflict keys only -> F6-F10 Mode | 6 Spin | 7 Fire | 8/9 Delay | F11 Pause | F12 Reset | Numpad Move/Aim | Del Stop")
    print("=" * 94, flush=True)

    viewer = None
    if not args.headless:
        viewer = HILViewer(args.model, SMALL_YAW_MIN_REL, SMALL_YAW_MAX_REL)

    def _drain_inputs() -> None:
        changed = False
        if viewer is not None:
            for keycode in viewer.poll_keys():
                _on_viewer_key(keycode)
        while True:
            try:
                ev = viewer_events.get_nowait()
            except queue.Empty:
                break
            if _apply_event(ev):
                changed = True
        for ev in panel.poll_events():
            if _apply_event(ev):
                changed = True
        for key in tty_keys.poll_keys():
            ev = _tty_key_to_event(key)
            if ev is not None and _apply_event(ev):
                changed = True
        if changed:
            _print_status()

    def _push_ui_status(head_yaw: float, head_pitch: float) -> None:
        spin_on = dr16.manual_spin if dr16.active_mode == "manual" else (dr16.active_mode == "cruise_spin")
        panel.publish_state(
            {
                "fw": f"Firmware: {fw_label}",
                "active_mode": dr16.active_mode,
                "mode_text": f"Mode: {dr16.mode_label()}  ({'ARMED' if dr16.armed else 'DISARMED/BOOT'})",
                "axes_text": (
                    f"Axes: vx={dr16.vx_norm:+.1f}  vy={dr16.vy_norm:+.1f}  "
                    f"yaw={dr16.gimbal_yaw_norm:+.1f}  pitch={dr16.gimbal_pitch_norm:+.1f}"
                ),
                "flags_text": (
                    f"Spin: {'ON' if spin_on else 'OFF'} | Fire: {'ON' if dr16.fire else 'OFF'} | "
                    f"Delay: {delay_ms:.0f}ms | {'PAUSED' if paused else 'RUNNING'}\n"
                    f"Small Yaw delta={data.qpos[hw.sy_qpos]:+.4f} rad | "
                    f"R {SMALL_YAW_MIN_REL:+.4f} / L {SMALL_YAW_MAX_REL:+.4f}"
                ),
            }
        )
        if viewer is not None:
            left_txt = (
                f"Firmware\nMode\nManual\nSpin / Fire\nHead Y/P\nSmall Yaw delta\nLimits R / L\nAllocator R / L\nStatus"
            )
            right_txt = (
                f"{fw_label}\n"
                f"{dr16.mode_label()}\n"
                f"vx={dr16.vx_norm:+.1f} vy={dr16.vy_norm:+.1f} y={dr16.gimbal_yaw_norm:+.1f} p={dr16.gimbal_pitch_norm:+.1f}\n"
                f"{'ON' if spin_on else 'OFF'} / {'ON' if dr16.fire else 'OFF'} (Delay {delay_ms:.0f}ms)\n"
                f"{math.degrees(head_yaw):+6.1f}deg / {math.degrees(head_pitch):+5.1f}deg\n"
                f"{data.qpos[hw.sy_qpos]:+.4f} rad ({math.degrees(data.qpos[hw.sy_qpos]):+.1f}deg), + = LEFT\n"
                f"{SMALL_YAW_MIN_REL:+.4f} orange / {SMALL_YAW_MAX_REL:+.4f} blue rad\n"
                f"{SMALL_YAW_USABLE_MIN_REL:+.4f} / {SMALL_YAW_USABLE_MAX_REL:+.4f} rad (yellow ticks)\n"
                f"{'PAUSED' if paused else 'RUNNING'} | 3D: F6-F10 Mode, 6 Spin, 7 Fire, F11 Pause, F12 Reset"
            )
            viewer.set_texts(
                (
                    mujoco.mjtFontScale.mjFONTSCALE_100,
                    mujoco.mjtGridPos.mjGRID_TOPLEFT,
                    left_txt,
                    right_txt,
                )
            )

    step_idx = 0
    if fw_clock is not None:
        fw_clock.wait_ready()
    wall_t0 = time.monotonic()
    telemetry_wall_t0 = wall_t0
    if args.replay_log and args.replay_csv:
        args.replay_log.parent.mkdir(parents=True, exist_ok=True)
        Path(str(args.replay_log) + ".clock.json").write_text(
            json.dumps({"telemetry_monotonic_s": telemetry_wall_t0}) + "\n", encoding="utf-8")
    last_print_t = 0.0
    last_ui_t = 0.0
    head_yaw = 0.0
    head_pitch = 0.0
    last_feedback_wall = wall_t0 - 0.002
    feedback_gap_ms = 0.0
    feedback_skipped = 0
    wall_lag_ms = 0.0
    trq_sq_sum = 0.0
    trq_peak = 0.0
    trq_samples = 0
    sy_delta_sq_sum = 0.0
    sy_delta_peak = 0.0
    sy_delta_samples = 0
    run_start = wall_t0

    try:
        if args.camera_stream:
            from camera_server import SimCameraServer

            camera = SimCameraServer(model, width=args.camera_width, height=args.camera_height,
                                     socket_path=args.camera_socket, pixel_noise_std=args.camera_noise,
                                     model_path=args.model)
            # Exclude GL context creation from the first absolute pacing deadline.
            run_start = wall_t0 = time.monotonic()
            last_feedback_wall = wall_t0 - 0.002
        while True:
            if not running or (viewer is not None and not viewer.is_running()):
                break
            if gimbal_proc.poll() is not None or chassis_proc.poll() is not None:
                print(
                    f"[HIL] Firmware exited unexpectedly (gimbal={gimbal_proc.returncode}, chassis={chassis_proc.returncode})",
                    file=sys.stderr,
                )
                break

            if step_idx % 8 == 0 or paused:
                _drain_inputs()

            if reset_req:
                mujoco.mj_resetData(model, data)
                if ballistics is not None:
                    ballistics.clear_active(data)
                mujoco.mj_forward(model, data)
                hw.reset_realism_states()
                wall_t0 = time.monotonic() - data.time
                reset_req = False
                print("[HIL] Physics reset.", flush=True)

            if paused:
                now_wall = time.monotonic()
                if now_wall - last_ui_t >= 0.1:
                    last_ui_t = now_wall
                    _push_ui_status(head_yaw, head_pitch)
                if viewer is not None:
                    viewer.publish(data)
                time.sleep(0.02)
                wall_t0 = time.monotonic() - data.time
                continue

            if fw_clock is None:
                # Hold the previous command while catching up to wall time.
                current_step = time.monotonic() - (wall_t0 + data.time) < 0.002
                if current_step:
                    hw.poll_can_commands()
            else:
                # Latch commands before both boards advance alongside the plant.
                hw.poll_can_commands()
                clock_time = (step_idx + 1) * 0.001
                fw_clock.start_step(clock_time)

            # 1000 Hz actuator, target and physics updates
            hw.apply_controls(0.001)
            if target is not None:
                target.step(data, data.time + model.opt.timestep)
            mujoco.mj_step(model, data)
            step_idx += 1
            if hw.big_yaw_enabled:
                trq = float(hw.big_yaw_last_trq)
                trq_sq_sum += trq * trq
                trq_peak = max(trq_peak, abs(trq))
                trq_samples += 1
                delta = float(hw.small_yaw_enc_rel_rad - SMALL_YAW_CENTER_RAD)
                sy_delta_sq_sum += delta * delta
                sy_delta_peak = max(sy_delta_peak, abs(delta))
                sy_delta_samples += 1

            camera_due = camera is not None and step_idx >= next_camera_step
            if target is not None:
                step_start = data.time - model.opt.timestep
                for _ in range(hw.pop_released_shots()):
                    ballistics.spawn_from_muzzle(data, muzzle_id, step_start)
                has_active = ballistics.has_active
                if has_active or (camera_due and tracking is not None):
                    poses = target.get_panel_world_poses(data)
                if has_active or ballistics._impacts:
                    ballistics.step(model.opt.timestep, step_start, poses if has_active else [])
                ballistics.sync_mocap(data)

            if step_idx % 5 == 0 or step_idx % 33 == 0:
                hq = data.sensordata[hw.s_head_quat[0] : hw.s_head_quat[1]]
                _, head_pitch, head_yaw = _quat_to_euler_zyx(hq)

            if camera_due:
                next_camera_step += camera_period
                if tracking is not None:
                    tracking.observe(data, poses)
                camera.render_and_publish(data)

            if fw_clock is not None:
                fw_clock.finish_step()

            # 500 Hz CAN/IMU feedback to both Zephyr processes
            if step_idx % 2 == 0:
                now_feedback = time.monotonic()
                transmit = fw_clock is not None or (now_feedback - (wall_t0 + data.time) < 0.001
                                                    and now_feedback - last_feedback_wall >= 0.001)
                hw.publish_feedback_500hz(transmit=transmit)
                if transmit:
                    feedback_gap_ms = max(feedback_gap_ms, (now_feedback - last_feedback_wall) * 1000)
                    last_feedback_wall = now_feedback
                else:
                    feedback_skipped += 1

            # ~71 Hz DR16 remote frames (14 ms period)
            if step_idx % 14 == 0:
                was_label = dr16.mode_label()
                dr16.update_startup(data.time)
                scenario.apply(float(data.time), dr16)
                if dr16.mode_label() != was_label:
                    _print_status()
                rc_pty.write(dr16.encode_frame())

            if fw_clock is not None:
                # Queue serial transmissions after both boards reach the same
                # boundary, preserving FIFO latency in simulation seconds.
                ib_bridge.step(clock_time)
                vision_bridge.step(clock_time)

            # 200 Hz UDP telemetry
            if step_idx % 5 == 0:
                hg = data.sensordata[hw.s_head_gyro[0] : hw.s_head_gyro[1]]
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
                        "mode": dr16.mode_label(),
                        "rc_yaw_norm": float(dr16.gimbal_yaw_norm),
                        "small_yaw_vel": float(data.qvel[hw.sy_qvel]),
                        "sim_wall_ms": int((time.monotonic() - telemetry_wall_t0) * 1000),
                        "head_yaw_est": hw.head_yaw_est_rad,
                        "small_yaw_enc_rel": hw.small_yaw_enc_rel_rad,
                        "small_yaw_encoder_delta": hw.small_yaw_enc_rel_rad - SMALL_YAW_CENTER_RAD,
                        "small_yaw_limit_lo": SMALL_YAW_MIN_REL,
                        "small_yaw_limit_hi": SMALL_YAW_MAX_REL,
                        "small_yaw_usable_lo": SMALL_YAW_USABLE_MIN_REL,
                        "small_yaw_usable_hi": SMALL_YAW_USABLE_MAX_REL,
                        "big_yaw_cmd_world": hw.big_yaw_dir * (
                            hw.big_yaw_vel_cmd_enc if hw.big_yaw_mode == "velocity" else hw.big_yaw_mit[1]
                        ),
                        "big_yaw_pi_int": hw.big_yaw_pi_int,
                        "big_yaw_friction_nm": hw.big_yaw_friction_nm,
                        "big_yaw_vel_err": hw.big_yaw_vel_err,
                        "carrier_gyro_z": hw.carrier_gyro_z_rad_s,
                        "wall_lag_ms": wall_lag_ms,
                        "feedback_gap_ms": feedback_gap_ms,
                        "feedback_skipped": feedback_skipped,
                        "firmware_time_s": step_idx * 0.001 if fw_clock is not None else -1.0,
                        "firmware_wait_ms": fw_clock.wait_ms if fw_clock is not None else 0.0,
                        "big_yaw_enc": hw.big_yaw_enc_rad,
                        "rc_spin": dr16.manual_spin,
                        "rc_fire": dr16.fire,
                        "big_yaw_motor_pos": hw.big_yaw_motor_pos,
                        "big_yaw_motor_vel": hw.big_yaw_motor_vel,
                        "big_yaw_belt_torque": hw.big_yaw_belt_torque,
                        "big_yaw_belt_slip": hw.big_yaw_belt_slip,
                        "big_yaw_enabled": 1 if hw.big_yaw_enabled else 0,
                        "big_yaw_disable_count": hw.big_yaw_disable_count,
                    }
                )
                wall_lag_ms = 0.0
                feedback_gap_ms = 0.0

            if args.diagnostic_stall_ms and step_idx % 33 == 0:
                time.sleep(args.diagnostic_stall_ms / 1000)

            # Absolute deadlines; never hide an overrun by resetting the clock.
            if step_idx % args.pace_steps == 0:
                target_wall = wall_t0 + data.time
                now_wall = time.monotonic()
                wall_lag_ms = max(wall_lag_ms, 1000 * (now_wall - target_wall))
                if target_wall > now_wall:
                    time.sleep(target_wall - now_wall)

            # 30 Hz Viewer sync + 10 Hz HUD/Control Pad sync + 0.5 Hz console telemetry
            if step_idx % 33 == 0:
                now_wall = time.monotonic()
                if now_wall - last_ui_t >= 0.1:
                    last_ui_t = now_wall
                    _push_ui_status(head_yaw, head_pitch)

                if viewer is not None:
                    viewer.publish(data, ballistics.render_snapshot(data.time) if ballistics is not None else None)

                if now_wall - last_print_t >= 2.0:
                    last_print_t = now_wall
                    print(
                        f"[t={data.time:5.2f}s | {dr16.mode_label()}] "
                        f"head=({math.degrees(head_yaw):+6.1f}deg, {math.degrees(head_pitch):+5.1f}deg) "
                        f"wz={data.qvel[5]:+5.2f} by=({data.qpos[hw.by_qpos]:+5.2f}, {data.qvel[hw.by_qvel]:+5.2f}) "
                        f"delta={data.qpos[hw.sy_qpos]:+6.4f} "
                        f"[R {SMALL_YAW_MIN_REL:+.4f}, L {SMALL_YAW_MAX_REL:+.4f}; usable L {SMALL_YAW_USABLE_MAX_REL:+.4f}] "
                        f"can_cmd={hw.can_rx_count}",
                        flush=True,
                    )

            if args.duration > 0.0 and data.time >= args.duration:
                break
    finally:
        elapsed_s = time.monotonic() - run_start
        if camera is not None:
            camera.close()
        tty_keys.close()
        panel.close()
        if viewer is not None:
            viewer.close()
        telemetry.close()
        hw.close()
        if fw_clock is not None:
            # Release native timer waits before joining the firmware processes.
            fw_clock.close()
        for proc in (judge_proc, nav_proc, replay_proc, mpc_proc, gimbal_proc, chassis_proc):
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        for ep in (rc_pty, nav_bridge, ref_bridge, vision_bridge, ib_bridge, diag_gimbal_bridge, diag_chassis_bridge):
            ep.close()

        if ballistics is not None:
            print("[HIL] Ballistics", json.dumps(ballistics.summary()), flush=True)
        if args.stats_json:
            from math import sqrt

            stats = dict(
                runtime=dict(steps=step_idx, sim_time_s=float(data.time), wall_time_s=elapsed_s,
                             firmware_clock=args.firmware_clock, feedback_skipped=feedback_skipped),
                big_yaw=dict(
                    mode=hw.big_yaw_mode,
                    disable_count=int(hw.big_yaw_disable_count),
                    trq_rms_nm=sqrt(trq_sq_sum / trq_samples) if trq_samples else 0.0,
                    trq_peak_nm=trq_peak,
                    enabled_samples=trq_samples,
                ),
                small_yaw=dict(
                    delta_rms_rad=sqrt(sy_delta_sq_sum / sy_delta_samples) if sy_delta_samples else 0.0,
                    delta_peak_rad=sy_delta_peak,
                    enabled_samples=sy_delta_samples,
                ),
                camera=camera.summary() if camera else {},
                tracking=tracking.summary() if tracking else {},
                ballistics=ballistics.summary() if ballistics else {},
            )
            args.stats_json.parent.mkdir(parents=True, exist_ok=True)
            args.stats_json.write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")

    return 0


if __name__ == "__main__":
    sys.exit(main())
