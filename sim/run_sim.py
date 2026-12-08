#!/usr/bin/env python3
"""
Main Closed-Loop Runner for RoboMaster Dual-Yaw + Pitch Swerve Sentry Simulation.

Multi-rate architecture:
  - Physics (MuJoCo RK4):        2000 Hz (0.5 ms)
  - Embedded C++ Control Loop:   1000 Hz (1.0 ms) via _skywalker_ctrl (skywalker_code)
  - AB Feedback UART TX:          200 Hz (5.0 ms) over virtual serial PTY + delay FIFO
  - Upper-Computer TinyMPC:       100 Hz (10 ms) via sim/mpc_client.py or RM2026-AutoAim
  - 3D Viewer & UDP Telemetry:     60 Hz viewer / 200 Hz PlotJuggler/Foxglove UDP JSON
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "sim"))

import _skywalker_ctrl as ctrl_mod  # noqa: E402
from control_panel import (  # noqa: E402
    ControlPanelBridge,
    TtyKeyReader,
    VIEWER_KEY_6,
    VIEWER_KEY_7,
    VIEWER_KEY_8,
    VIEWER_KEY_9,
    VIEWER_KEY_DELETE,
    VIEWER_KEY_END,
    VIEWER_KEY_F6,
    VIEWER_KEY_F7,
    VIEWER_KEY_F8,
    VIEWER_KEY_F9,
    VIEWER_KEY_F10,
    VIEWER_KEY_F11,
    VIEWER_KEY_F12,
    VIEWER_KEY_KP_2,
    VIEWER_KEY_KP_4,
    VIEWER_KEY_KP_5,
    VIEWER_KEY_KP_6,
    VIEWER_KEY_KP_8,
)
from mpc_client import open_raw_serial  # noqa: E402
from telemetry import TelemetryPublisher  # noqa: E402
from virtual_serial import VirtualSerialBridge  # noqa: E402
from visualizer import SentryVisualizer  # noqa: E402


MODE_NAMES = {
    ctrl_mod.MODE_VISION_MPC: "VISION_MPC",
    ctrl_mod.MODE_FIXED_TARGET: "FIXED_TARGET",
    ctrl_mod.MODE_CRUISE_SCAN: "CRUISE_SCAN",
}


def _wrap_rad(a: float) -> float:
    return math.remainder(a, 2.0 * math.pi)


def _quat_to_yaw(q_wxyz: np.ndarray) -> float:
    w, x, y, z = float(q_wxyz[0]), float(q_wxyz[1]), float(q_wxyz[2]), float(q_wxyz[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SimState:
    def __init__(self, args: argparse.Namespace, cfg: dict) -> None:
        defs = cfg.get("defaults", {})
        mode_map = {
            "mpc": ctrl_mod.MODE_VISION_MPC,
            "fixed": ctrl_mod.MODE_FIXED_TARGET,
            "cruise": ctrl_mod.MODE_CRUISE_SCAN,
        }
        self.paused = False
        self.reset_requested = False
        self.spin_enabled = bool(args.spin if args.spin is not None else defs.get("spin_enabled", False))
        self.ideal_kinematics = bool(args.ideal if args.ideal is not None else defs.get("ideal_kinematics", False))
        self.feedforward_enabled = bool(
            not args.no_ff if args.no_ff else defs.get("feedforward_enabled", True)
        )
        self.soft_limits_enabled = bool(
            not args.no_limits if args.no_limits else defs.get("soft_limits_enabled", True)
        )
        self.mode = mode_map.get(args.mode or defs.get("mode", "mpc"), ctrl_mod.MODE_VISION_MPC)
        self.fixed_yaw = float(defs.get("fixed_yaw_rad", 0.60))
        self.fixed_pitch = float(defs.get("fixed_pitch_rad", -0.15))
        self.delay_ms = float(
            args.delay_ms if args.delay_ms is not None else cfg.get("serial", {}).get("rx_delay_ms", 10.0)
        )
        self.tx_delay_ms = float(cfg.get("serial", {}).get("tx_delay_ms", 2.0))
        self.chassis_vx = 0.0
        self.chassis_vy = 0.0

    def banner(self) -> str:
        return (
            f"[SIM] Mode={MODE_NAMES[self.mode]} | Spin={'ON' if self.spin_enabled else 'OFF'} | "
            f"Dynamics={'IDEAL' if self.ideal_kinematics else 'REAL'} | "
            f"FF={'ON' if self.feedforward_enabled else 'OFF'} | "
            f"Limits={'ON' if self.soft_limits_enabled else 'OFF'} | "
            f"Delay={self.delay_ms:.0f}ms | {'PAUSED' if self.paused else 'RUNNING'}"
        )


def _sensor_slice(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    if sid < 0:
        raise KeyError(f"Sensor not found in MJCF: {name}")
    adr = int(model.sensor_adr[sid])
    dim = int(model.sensor_dim[sid])
    return data.sensordata[adr : adr + dim]


def run_simulation(args: argparse.Namespace) -> int:
    cfg_path = Path(args.config) if args.config else (PROJECT_ROOT / "configs" / "sim_config.yaml")
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))

    model_path = Path(args.model) if args.model else (PROJECT_ROOT / cfg.get("model_path", "models/sentry_lite.xml"))
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    orig_frictionloss = model.dof_frictionloss.copy()

    # Resolve joint/actuator ids
    steer_jnts = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ("fl_steer_joint", "fr_steer_joint", "rl_steer_joint", "rr_steer_joint")]
    drive_jnts = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ("fl_drive_joint", "fr_drive_joint", "rl_drive_joint", "rr_drive_joint")]
    big_yaw_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "big_yaw_joint")
    small_yaw_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "small_yaw_joint")
    pitch_jnt = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "pitch_joint")

    act_names = [
        "fl_steer_motor", "fr_steer_motor", "rl_steer_motor", "rr_steer_motor",
        "fl_drive_motor", "fr_drive_motor", "rl_drive_motor", "rr_drive_motor",
        "big_yaw_motor", "small_yaw_motor", "pitch_motor",
    ]
    act_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in act_names]

    state = SimState(args, cfg)
    controller = ctrl_mod.SkywalkerController()
    controller.init()

    rates = cfg.get("rates", {})
    phys_hz = int(rates.get("physics_hz", 2000))
    ctrl_hz = int(rates.get("control_hz", 1000))
    fb_hz = int(rates.get("feedback_tx_hz", 200))
    udp_hz = int(cfg.get("telemetry", {}).get("udp_rate_hz", 200))
    dt_phys = 1.0 / phys_hz
    model.opt.timestep = dt_phys
    ctrl_div = max(1, phys_hz // ctrl_hz)
    fb_div = max(1, phys_hz // fb_hz)
    udp_div = max(1, phys_hz // udp_hz)

    noise_cfg = cfg.get("imu_noise", {})
    noise_enabled = bool(noise_cfg.get("enabled", True)) and not args.no_noise
    head_gyro_std = float(noise_cfg.get("head_gyro_std_rad_s", 0.0025))
    head_gyro_bias = np.array(noise_cfg.get("head_gyro_bias_rad_s", [0.0, 0.0, 0.0]), dtype=np.float64)
    carrier_gyro_std = float(noise_cfg.get("carrier_gyro_std_rad_s", 0.0025))
    chassis_gyro_std = float(noise_cfg.get("chassis_gyro_std_rad_s", 0.0030))
    rng = np.random.default_rng(42)

    serial_cfg = cfg.get("serial", {})
    mcu_port = serial_cfg.get("mcu_port", "/tmp/rm_sentry_mcu")
    mpc_port = serial_cfg.get("mpc_port", "/tmp/rm_sentry_mpc")

    bridge = VirtualSerialBridge(
        mcu_link=mcu_port,
        mpc_link=mpc_port,
        rx_delay_ms=state.delay_ms,
        tx_delay_ms=state.tx_delay_ms,
    )
    mcu_fd = open_raw_serial(mcu_port)

    mpc_proc = None
    plot_proc = None
    if args.with_mpc:
        mpc_rate = float(args.mpc_rate or rates.get("mpc_hz", 100))
        traj = args.traj or cfg.get("defaults", {}).get("traj", "rect")
        mpc_cmd = [
            sys.executable,
            str(PROJECT_ROOT / "sim" / "mpc_client.py"),
            "--port", mpc_port,
            "--rate", str(mpc_rate),
            "--traj", traj,
        ]
        if not state.feedforward_enabled:
            mpc_cmd.append("--no-ff")
        mpc_proc = subprocess.Popen(mpc_cmd)

    if args.live_plot:
        plot_proc = subprocess.Popen([sys.executable, str(PROJECT_ROOT / "sim" / "live_plot.py")])

    tel_cfg = cfg.get("telemetry", {})
    telemetry = TelemetryPublisher(
        udp_host=tel_cfg.get("udp_host", "127.0.0.1"),
        udp_port=int(tel_cfg.get("udp_port", 9870)),
        udp_enabled=bool(tel_cfg.get("udp_enabled", True)),
        csv_path=Path(args.csv) if args.csv else None,
    )

    vis = SentryVisualizer(
        model,
        small_yaw_min_rel=float(ctrl_mod.YAW_MIN_REL_RAD),
        small_yaw_max_rel=float(ctrl_mod.YAW_MAX_REL_RAD),
    )

    running = True
    viewer_events: queue.Queue[dict[str, Any]] = queue.Queue()
    backend_label = getattr(ctrl_mod, "CONTROL_BACKEND", "unknown")

    def _sig_handler(_sig: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    def _toggle_vel(cur: float, val: float) -> float:
        if val > 0:
            return 0.0 if cur > 0.25 else val
        return 0.0 if cur < -0.25 else val

    def _apply_event(ev: dict[str, Any]) -> bool:
        etype = ev.get("type")
        if etype == "axes":
            state.chassis_vx = float(ev.get("vx", 0.0))
            state.chassis_vy = float(ev.get("vy", 0.0))
            return True
        if etype == "action":
            act = str(ev.get("action", ""))
            if act == "pause":
                state.paused = not state.paused
            elif act == "reset":
                state.reset_requested = True
            elif act == "stop":
                state.chassis_vx = 0.0
                state.chassis_vy = 0.0
            elif act == "spin":
                state.spin_enabled = not state.spin_enabled
            elif act == "ideal":
                state.ideal_kinematics = not state.ideal_kinematics
            elif act == "ff":
                state.feedforward_enabled = not state.feedforward_enabled
            elif act == "limits":
                state.soft_limits_enabled = not state.soft_limits_enabled
            elif act == "mode_next":
                state.mode = (state.mode + 1) % 3
            elif act == "delay_dec":
                state.delay_ms = max(0.0, state.delay_ms - 5.0)
                bridge.set_delay_ms(state.delay_ms)
            elif act == "delay_inc":
                state.delay_ms = min(50.0, state.delay_ms + 5.0)
                bridge.set_delay_ms(state.delay_ms)
            elif act == "toggle_vx_pos":
                state.chassis_vx = _toggle_vel(state.chassis_vx, 0.8)
            elif act == "toggle_vx_neg":
                state.chassis_vx = _toggle_vel(state.chassis_vx, -0.8)
            elif act == "toggle_vy_pos":
                state.chassis_vy = _toggle_vel(state.chassis_vy, 0.8)
            elif act == "toggle_vy_neg":
                state.chassis_vy = _toggle_vel(state.chassis_vy, -0.8)
            else:
                return False
            return True
        return False

    def _on_key(keycode: int) -> None:
        # Strictly zero-conflict GLFW keys (none of A-Z, 0-5, Space, [, ], Left/Right, F1-F5).
        key_map: dict[int, dict[str, Any]] = {
            VIEWER_KEY_F6: {"type": "action", "action": "mode_next"},
            VIEWER_KEY_F7: {"type": "action", "action": "spin"},
            VIEWER_KEY_6: {"type": "action", "action": "spin"},
            VIEWER_KEY_F8: {"type": "action", "action": "ff"},
            VIEWER_KEY_7: {"type": "action", "action": "ff"},
            VIEWER_KEY_F9: {"type": "action", "action": "limits"},
            VIEWER_KEY_F10: {"type": "action", "action": "ideal"},
            VIEWER_KEY_F11: {"type": "action", "action": "pause"},
            VIEWER_KEY_F12: {"type": "action", "action": "reset"},
            VIEWER_KEY_8: {"type": "action", "action": "delay_dec"},
            VIEWER_KEY_9: {"type": "action", "action": "delay_inc"},
            VIEWER_KEY_KP_8: {"type": "action", "action": "toggle_vx_pos"},
            VIEWER_KEY_KP_2: {"type": "action", "action": "toggle_vx_neg"},
            VIEWER_KEY_KP_4: {"type": "action", "action": "toggle_vy_pos"},
            VIEWER_KEY_KP_6: {"type": "action", "action": "toggle_vy_neg"},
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
            "P": {"type": "action", "action": "pause"},
            " ": {"type": "action", "action": "pause"},
            "R": {"type": "action", "action": "reset"},
            "T": {"type": "action", "action": "spin"},
            "K": {"type": "action", "action": "ideal"},
            "F": {"type": "action", "action": "ff"},
            "L": {"type": "action", "action": "limits"},
            "M": {"type": "action", "action": "mode_next"},
            "[": {"type": "action", "action": "delay_dec"},
            "]": {"type": "action", "action": "delay_inc"},
            "W": {"type": "action", "action": "toggle_vx_pos"},
            "S": {"type": "action", "action": "toggle_vx_neg"},
            "A": {"type": "action", "action": "toggle_vy_pos"},
            "D": {"type": "action", "action": "toggle_vy_neg"},
            "X": {"type": "action", "action": "stop"},
            "0": {"type": "action", "action": "stop"},
        }
        return tty_map.get(ch)

    panel = ControlPanelBridge(
        panel_mode="sim",
        title=f"SkyWalker Sim Control Pad ({backend_label})",
        enabled=(not args.headless and not args.no_panel),
    )
    tty_keys = TtyKeyReader(enabled=(not args.no_tty_keys))

    print("=" * 94)
    print(f"[BACKEND] {backend_label}")
    print(state.banner())
    print(f"[SERIAL] MCU={mcu_port} <-> MPC={mpc_port} (RX delay={state.delay_ms:.1f} ms)")
    if panel.active:
        print("[CONTROL PAD] Floating Control Pad opened -> M/T/F/L/K/WASD/Space/R/[/]/X (ZERO MuJoCo conflict)")
    if tty_keys.active:
        print("[TERMINAL]    Terminal direct keys active -> M Mode | T Spin | F FF | L Limits | K Ideal | WASD Move | X Stop | Space Pause | R Reset | [/] Delay")
    if not args.headless:
        print("[3D WINDOW]   Zero-conflict keys only -> F6 Mode | F7/6 Spin | F8/7 FF | F9 Limits | F10 Ideal | F11 Pause | F12 Reset | 8/9 Delay | Numpad Move")
    print("=" * 94, flush=True)

    viewer = None
    if not args.headless:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(model, data, key_callback=_on_key)
        viewer.cam.distance = 2.6
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -22.0
        viewer.cam.lookat[:] = [0.0, 0.0, 0.35]

    def _drain_inputs() -> None:
        changed = False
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
            print(state.banner(), flush=True)

    def _push_ui_status() -> None:
        panel.publish_state(
            {
                "fw": f"Backend: {backend_label}",
                "mode_text": f"Mode: {MODE_NAMES[state.mode]} | Dynamics: {'IDEAL' if state.ideal_kinematics else 'REAL'}",
                "axes_text": f"Chassis Cmd: vx={state.chassis_vx:+.1f} m/s  vy={state.chassis_vy:+.1f} m/s",
                "flags_text": (
                    f"Spin: {'ON' if state.spin_enabled else 'OFF'} | FF: {'ON' if state.feedforward_enabled else 'OFF'} | "
                    f"Limits: {'ON' if state.soft_limits_enabled else 'OFF'} | Delay: {state.delay_ms:.0f}ms | "
                    f"{'PAUSED' if state.paused else 'RUNNING'}"
                ),
            }
        )
        if viewer is not None:
            viewer.set_texts(
                (
                    mujoco.mjtFontScale.mjFONTSCALE_100,
                    mujoco.mjtGridPos.mjGRID_TOPLEFT,
                    "Backend\nMode\nFlags\nStatus",
                    (
                        f"{backend_label}\n"
                        f"{MODE_NAMES[state.mode]} ({'IDEAL' if state.ideal_kinematics else 'REAL'})\n"
                        f"Spin={'ON' if state.spin_enabled else 'OFF'} FF={'ON' if state.feedforward_enabled else 'OFF'} "
                        f"Lim={'ON' if state.soft_limits_enabled else 'OFF'} Delay={state.delay_ms:.0f}ms\n"
                        f"{'PAUSED' if state.paused else 'RUNNING'} | 3D: F6 Mode, F7 Spin, F8 FF, F9 Lim, F10 Ideal, F11 Pause, F12 Reset"
                    ),
                )
            )

    step_idx = 0
    last_out = ctrl_mod.ControlOutput()
    wall_start = time.monotonic()
    sim_start = 0.0
    last_banner_t = 0.0
    last_ui_t = 0.0

    try:
        while running:
            if viewer is not None and not viewer.is_running():
                break

            if step_idx % 16 == 0 or state.paused:
                _drain_inputs()

            if state.reset_requested:
                mujoco.mj_resetData(model, data)
                mujoco.mj_forward(model, data)
                controller.init()
                vis.reset()
                step_idx = 0
                wall_start = time.monotonic()
                sim_start = data.time
                state.reset_requested = False
                print("[SIM] Reset complete.", flush=True)

            if state.paused:
                now_wall = time.monotonic()
                if now_wall - last_ui_t >= 0.1:
                    last_ui_t = now_wall
                    _push_ui_status()
                if viewer is not None:
                    viewer.sync()
                time.sleep(0.01)
                wall_start = time.monotonic() - (data.time - sim_start)
                continue

            # Toggle mechanical limits & friction dynamically
            model.jnt_limited[small_yaw_jnt] = 1 if state.soft_limits_enabled else 0
            model.jnt_limited[pitch_jnt] = 1 if state.soft_limits_enabled else 0
            model.dof_frictionloss[:] = 0.0 if state.ideal_kinematics else orig_frictionloss

            if step_idx % ctrl_div == 0:
                # 1. Drain virtual serial RX into C++ AbProtocol
                try:
                    rx_bytes = os.read(mcu_fd, 4096)
                    if rx_bytes:
                        controller.feed_vision_rx(rx_bytes, float(data.time))
                except BlockingIOError:
                    pass

                # 2. Sample sensors
                head_quat = _sensor_slice(model, data, "head_imu_quat").copy()
                head_gyro = _sensor_slice(model, data, "head_imu_gyro").copy()
                carrier_quat = _sensor_slice(model, data, "carrier_imu_quat")
                carrier_gyro = _sensor_slice(model, data, "carrier_imu_gyro").copy()
                chassis_gyro = _sensor_slice(model, data, "chassis_imu_gyro").copy()

                if noise_enabled and not state.ideal_kinematics:
                    head_gyro += head_gyro_bias + rng.normal(0.0, head_gyro_std, size=3)
                    carrier_gyro += rng.normal(0.0, carrier_gyro_std, size=3)
                    chassis_gyro += rng.normal(0.0, chassis_gyro_std, size=3)

                sinp = ctrl_mod.SensorInput()
                sinp.sim_time_s = float(data.time)
                sinp.chassis_steer_pos = [float(data.qpos[model.jnt_qposadr[j]]) for j in steer_jnts]
                sinp.chassis_steer_vel = [float(data.qvel[model.jnt_dofadr[j]]) for j in steer_jnts]
                sinp.chassis_drive_vel = [float(data.qvel[model.jnt_dofadr[j]]) for j in drive_jnts]
                sinp.chassis_gyro_z = float(chassis_gyro[2])
                sinp.carrier_gyro_z = float(carrier_gyro[2])
                sinp.carrier_yaw_rad = _quat_to_yaw(carrier_quat)
                sinp.big_yaw_pos_rad = float(data.qpos[model.jnt_qposadr[big_yaw_jnt]])
                sinp.big_yaw_vel_rad_s = float(data.qvel[model.jnt_dofadr[big_yaw_jnt]])
                sinp.small_yaw_pos_rad = float(data.qpos[model.jnt_qposadr[small_yaw_jnt]])
                sinp.small_yaw_vel_rad_s = float(data.qvel[model.jnt_dofadr[small_yaw_jnt]])
                sinp.pitch_pos_rad = float(data.qpos[model.jnt_qposadr[pitch_jnt]])
                sinp.pitch_vel_rad_s = float(data.qvel[model.jnt_dofadr[pitch_jnt]])
                sinp.head_quat = [float(v) for v in head_quat]
                sinp.head_gyro = [float(v) for v in head_gyro]
                sinp.chassis_vx_cmd = state.chassis_vx
                sinp.chassis_vy_cmd = state.chassis_vy
                sinp.spin_enabled = state.spin_enabled
                sinp.feedforward_enabled = state.feedforward_enabled
                sinp.soft_limits_enabled = state.soft_limits_enabled
                sinp.mode = state.mode
                sinp.fixed_yaw_target_rad = state.fixed_yaw
                sinp.fixed_pitch_target_rad = state.fixed_pitch

                last_out = controller.step(sinp, float(ctrl_div * dt_phys))

                # Apply motor commands
                for i in range(4):
                    data.ctrl[act_ids[i]] = last_out.steer_current_a[i]
                    data.ctrl[act_ids[4 + i]] = last_out.drive_current_a[i]
                data.ctrl[act_ids[8]] = last_out.big_yaw_torque_nm
                data.ctrl[act_ids[9]] = last_out.small_yaw_current_a
                data.ctrl[act_ids[10]] = last_out.pitch_torque_nm

                # Ideal Kinematics mode: eliminate tire slip & suspension bounce on chassis base
                if state.ideal_kinematics:
                    data.qpos[2] = 0.12
                    data.qvel[0] = state.chassis_vx
                    data.qvel[1] = state.chassis_vy
                    data.qvel[2] = 0.0
                    data.qvel[3] = 0.0
                    data.qvel[4] = 0.0
                    data.qvel[5] = last_out.spin_applied_rad_s

                vis.update_trail(data, float(data.time), last_out.head_yaw_rate_rad_s)

            if step_idx % fb_div == 0:
                head_quat = _sensor_slice(model, data, "head_imu_quat")
                head_gyro = _sensor_slice(model, data, "head_imu_gyro")
                ab_mode = 1 if state.mode == ctrl_mod.MODE_VISION_MPC else 0
                pkt = controller.encode_vision_tx(
                    float(data.time),
                    [float(v) for v in head_quat],
                    [float(v) for v in head_gyro],
                    ab_mode,
                    22.0,
                    0,
                )
                if pkt:
                    try:
                        os.write(mcu_fd, pkt)
                    except BlockingIOError:
                        pass

            if step_idx % udp_div == 0:
                yaw_err = _wrap_rad(last_out.target_yaw_raw_rad - last_out.head_yaw_rad)
                pitch_err = last_out.target_pitch_raw_rad - last_out.head_pitch_rad
                telemetry.publish(
                    {
                        "t": float(data.time),
                        "head_yaw": float(last_out.head_yaw_rad),
                        "head_pitch": float(last_out.head_pitch_rad),
                        "yaw_ref": float(last_out.yaw_world_ref_rad),
                        "pitch_ref": float(last_out.pitch_world_ref_rad),
                        "yaw_target_raw": float(last_out.target_yaw_raw_rad),
                        "pitch_target_raw": float(last_out.target_pitch_raw_rad),
                        "yaw_err": float(yaw_err),
                        "pitch_err": float(pitch_err),
                        "head_yaw_rate": float(last_out.head_yaw_rate_rad_s),
                        "head_pitch_rate": float(last_out.head_pitch_rate_rad_s),
                        "yaw_rate_ref": float(last_out.yaw_world_rate_rad_s),
                        "pitch_rate_ref": float(last_out.pitch_world_rate_rad_s),
                        "big_yaw_pos": float(data.qpos[model.jnt_qposadr[big_yaw_jnt]]),
                        "big_yaw_vel": float(data.qvel[model.jnt_dofadr[big_yaw_jnt]]),
                        "big_yaw_intent": float(last_out.big_yaw_world_intent_rad_s),
                        "small_yaw_rel": float(data.qpos[model.jnt_qposadr[small_yaw_jnt]]),
                        "chassis_wz": float(data.qvel[5]),
                        "spin_cmd": float(last_out.spin_applied_rad_s),
                        "big_yaw_rate_cmd": float(last_out.big_yaw_joint_rate_cmd_rad_s),
                        "big_yaw_torque": float(last_out.big_yaw_torque_nm),
                        "small_yaw_current": float(last_out.small_yaw_current_a),
                        "pitch_torque": float(last_out.pitch_torque_nm),
                        "ab_rx_frames": int(last_out.ab_rx_frames),
                        "ab_crc_errors": int(last_out.ab_crc_errors),
                    }
                )

            mujoco.mj_step(model, data)
            step_idx += 1

            # Sync viewer at ~60 Hz & pace wall clock
            if viewer is not None and step_idx % 33 == 0:
                now_wall = time.monotonic()
                if now_wall - last_ui_t >= 0.1:
                    last_ui_t = now_wall
                    _push_ui_status()

                with viewer.lock():
                    vis.render(
                        viewer.user_scn,
                        data,
                        small_yaw_rel=float(data.qpos[model.jnt_qposadr[small_yaw_jnt]]),
                        target_yaw_rad=float(last_out.yaw_world_ref_rad),
                        target_pitch_rad=float(last_out.pitch_world_ref_rad),
                        soft_limits_enabled=state.soft_limits_enabled,
                    )
                viewer.sync()

                # Real-time pacing
                target_wall = wall_start + (data.time - sim_start)
                now_wall = time.monotonic()
                if target_wall > now_wall:
                    time.sleep(target_wall - now_wall)

                if now_wall - last_banner_t >= 2.0:
                    last_banner_t = now_wall
                    yaw_err_deg = math.degrees(_wrap_rad(last_out.target_yaw_raw_rad - last_out.head_yaw_rad))
                    pitch_err_deg = math.degrees(last_out.target_pitch_raw_rad - last_out.head_pitch_rad)
                    print(
                        f"[t={data.time:6.2f}s] yaw_err={yaw_err_deg:+6.2f}deg pitch_err={pitch_err_deg:+6.2f}deg "
                        f"wz={data.qvel[5]:+5.2f} by_pos={data.qpos[model.jnt_qposadr[big_yaw_jnt]]:+6.2f} "
                        f"by_vel={data.qvel[model.jnt_dofadr[big_yaw_jnt]]:+5.2f} "
                        f"sy_rel={data.qpos[model.jnt_qposadr[small_yaw_jnt]]:+5.3f} "
                        f"ab_rx={last_out.ab_rx_frames} crc_err={last_out.ab_crc_errors}",
                        flush=True,
                    )

            if args.duration > 0.0 and data.time >= args.duration:
                break
    finally:
        tty_keys.close()
        panel.close()
        if viewer is not None:
            viewer.close()
        telemetry.close()
        if mpc_proc is not None:
            mpc_proc.terminate()
            mpc_proc.wait(timeout=3.0)
        if plot_proc is not None:
            plot_proc.terminate()
            plot_proc.wait(timeout=3.0)
        try:
            os.close(mcu_fd)
        except OSError:
            pass
        bridge.close()

    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="MuJoCo RoboMaster Dual-Yaw Sentry Simulation")
    parser.add_argument("--config", default=None, help="Path to sim_config.yaml")
    parser.add_argument("--model", default=None, help="Override MJCF model XML path")
    parser.add_argument("--mode", choices=["mpc", "fixed", "cruise"], default=None)
    parser.add_argument("--traj", choices=["fixed", "sine", "rect", "orbit"], default=None)
    parser.add_argument("--spin", action="store_true", default=None, help="Start with variable-speed top spin ON")
    parser.add_argument("--ideal", action="store_true", default=None, help="Start in Ideal Kinematics mode")
    parser.add_argument("--no-ff", action="store_true", help="Disable axis-coupling & velocity feedforward")
    parser.add_argument("--no-limits", action="store_true", help="Disable mechanical & soft joint limits")
    parser.add_argument("--no-noise", action="store_true", help="Disable virtual IMU noise/bias")
    parser.add_argument("--delay-ms", type=float, default=None, help="Initial serial RX FIFO delay in ms")
    parser.add_argument("--with-mpc", action="store_true", help="Auto-launch sim/mpc_client.py")
    parser.add_argument("--mpc-rate", type=float, default=None, help="MPC publish rate in Hz")
    parser.add_argument("--live-plot", action="store_true", help="Auto-launch sim/live_plot.py")
    parser.add_argument("--csv", default=None, help="Optional CSV output path")
    parser.add_argument("--headless", action="store_true", help="Run without OpenGL viewer")
    parser.add_argument("--no-panel", action="store_true", help="Do not launch the isolated Tkinter Control Pad")
    parser.add_argument("--no-tty-keys", action="store_true", help="Disable terminal direct keyboard controls")
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after N sim seconds (0=infinite)")
    args = parser.parse_args()
    return run_simulation(args)


if __name__ == "__main__":
    sys.exit(main())
