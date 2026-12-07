#!/usr/bin/env python3
"""
4-Stage Acceptance Verification Suite for RM Dual-Yaw + Pitch Sentry MuJoCo Simulation.

Stages:
  1. Model Verification: MJCF load, zero unwanted self-collisions, FLU right-hand torque & gravity signs.
  2. Embedded Closed-Loop Verification: _skywalker_ctrl fixed-target static & variable-speed top-spin, FF ON vs OFF.
  3. Virtual Serial + TinyMPC + 10ms Delay: PTY AB protocol zero CRC/invalid errors, FF/MPC compensation check.
  4. URDF Converter Verification: SolidWorks-like URDF -> MJCF conversion, load, and 500-step stability.
"""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT / "sim"))
sys.path.insert(0, str(PROJECT_ROOT / "tools"))

import _skywalker_ctrl as ctrl_mod  # noqa: E402
from mpc_client import open_raw_serial  # noqa: E402
from urdf_to_mjcf import convert_urdf_to_mjcf  # noqa: E402
from virtual_serial import VirtualSerialBridge  # noqa: E402


MODEL_PATH = PROJECT_ROOT / "models" / "sentry.xml"
OUT_DIR = PROJECT_ROOT / "tests" / "output"


def _wrap(a: float) -> float:
    return math.remainder(a, 2.0 * math.pi)


def _quat_to_yaw(q: np.ndarray) -> float:
    return math.atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]))


def _sensor(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    adr = int(model.sensor_adr[sid])
    dim = int(model.sensor_dim[sid])
    return data.sensordata[adr : adr + dim]


def _act_id(model: mujoco.MjModel, name: str) -> int:
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)


def _jnt_id(model: mujoco.MjModel, name: str) -> int:
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)


def stage1_model_verification() -> dict:
    print("\n[Stage 1] Verifying MuJoCo sentry.xml model & FLU signs...")
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    # Settle on floor and verify only wheel-floor contacts exist
    for _ in range(400):
        mujoco.mj_step(model, data)

    wheel_geoms = {"fl_wheel_geom", "fr_wheel_geom", "rl_wheel_geom", "rr_wheel_geom"}
    for k in range(data.ncon):
        c = data.contact[k]
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)
        pair = {g1, g2}
        assert "floor" in pair and len(pair & wheel_geoms) == 1, f"Unexpected contact pair: {g1} <-> {g2}"
    assert 4 <= data.ncon <= 16, f"Expected 4..16 wheel-floor contacts, got {data.ncon}"

    # 1a. Big Yaw +torque -> +Z CCW velocity
    mujoco.mj_resetData(model, data)
    data.ctrl[_act_id(model, "big_yaw_motor")] = 2.5
    for _ in range(300):
        mujoco.mj_step(model, data)
    by_vel = float(data.qvel[model.jnt_dofadr[_jnt_id(model, "big_yaw_joint")]])
    assert by_vel > 0.5, f"Expected big_yaw_vel > 0.5 rad/s, got {by_vel:.3f}"

    # 1b. Small Yaw +current -> +Z CCW velocity
    mujoco.mj_resetData(model, data)
    data.ctrl[_act_id(model, "small_yaw_motor")] = 1.0
    for _ in range(250):
        mujoco.mj_step(model, data)
    sy_vel = float(data.qvel[model.jnt_dofadr[_jnt_id(model, "small_yaw_joint")]])
    assert sy_vel > 0.5, f"Expected small_yaw_vel > 0.5 rad/s, got {sy_vel:.3f}"

    # 1c. Pitch gravity drop (+Y nose down) vs negative MuJoCo torque (-Y nose up)
    mujoco.mj_resetData(model, data)
    for _ in range(200):
        mujoco.mj_step(model, data)
    pitch_grav_pos = float(data.qpos[model.jnt_qposadr[_jnt_id(model, "pitch_joint")]])
    assert pitch_grav_pos > 0.02, f"Expected gravity to pull pitch nose DOWN (+Y), got {pitch_grav_pos:.4f}"

    mujoco.mj_resetData(model, data)
    data.ctrl[_act_id(model, "pitch_motor")] = -2.5
    for _ in range(200):
        mujoco.mj_step(model, data)
    pitch_lift_pos = float(data.qpos[model.jnt_qposadr[_jnt_id(model, "pitch_joint")]])
    assert pitch_lift_pos < -0.05, f"Expected -2.5 N*m to pitch nose UP (-Y), got {pitch_lift_pos:.4f}"

    # 1d. Swerve forward (+drive current -> +X displacement)
    mujoco.mj_resetData(model, data)
    for dname in ("fl_drive_motor", "fr_drive_motor", "rl_drive_motor", "rr_drive_motor"):
        data.ctrl[_act_id(model, dname)] = 4.0
    for _ in range(600):
        mujoco.mj_step(model, data)
    x_disp = float(data.qpos[0])
    assert x_disp > 0.05, f"Expected forward chassis displacement > 0.05 m, got {x_disp:.4f}"

    res = {
        "ncon": int(data.ncon),
        "big_yaw_vel": by_vel,
        "small_yaw_vel": sy_vel,
        "pitch_grav_drop": pitch_grav_pos,
        "pitch_torque_lift": pitch_lift_pos,
        "chassis_x_disp": x_disp,
    }
    print(f"  PASS: {res}")
    return res


def _run_closed_loop(
    duration_s: float,
    mode: int,
    spin_enabled: bool,
    feedforward_enabled: bool,
    fixed_yaw: float = 0.60,
    fixed_pitch: float = -0.15,
    rx_delay_ms: float = 0.0,
    with_mpc_traj: str | None = None,
) -> dict:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    steer_jnts = [_jnt_id(model, n) for n in ("fl_steer_joint", "fr_steer_joint", "rl_steer_joint", "rr_steer_joint")]
    drive_jnts = [_jnt_id(model, n) for n in ("fl_drive_joint", "fr_drive_joint", "rl_drive_joint", "rr_drive_joint")]
    by_jnt = _jnt_id(model, "big_yaw_joint")
    sy_jnt = _jnt_id(model, "small_yaw_joint")
    p_jnt = _jnt_id(model, "pitch_joint")
    act_ids = [
        _act_id(model, n)
        for n in (
            "fl_steer_motor", "fr_steer_motor", "rl_steer_motor", "rr_steer_motor",
            "fl_drive_motor", "fr_drive_motor", "rl_drive_motor", "rr_drive_motor",
            "big_yaw_motor", "small_yaw_motor", "pitch_motor",
        )
    ]

    ctrl = ctrl_mod.SkywalkerController()
    ctrl.init()

    bridge = None
    mcu_fd = -1
    mpc_proc = None
    if with_mpc_traj is not None:
        bridge = VirtualSerialBridge(rx_delay_ms=rx_delay_ms, tx_delay_ms=2.0)
        mcu_fd = open_raw_serial(str(bridge.mcu_link))
        mpc_cmd = [
            sys.executable,
            str(PROJECT_ROOT / "sim" / "mpc_client.py"),
            "--port", str(bridge.mpc_link),
            "--rate", "100",
            "--traj", with_mpc_traj,
        ]
        if not feedforward_enabled:
            mpc_cmd.append("--no-ff")
        mpc_proc = subprocess.Popen(mpc_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    phys_hz = 2000
    dt_phys = 1.0 / phys_hz
    model.opt.timestep = dt_phys
    n_steps = int(duration_s * phys_hz)

    hist_t, hist_yerr, hist_perr, hist_sy, hist_wz, hist_by = [], [], [], [], [], []
    hist_yref, hist_ymeas, hist_pref, hist_pmeas = [], [], [], []
    max_by_trq = 0.0
    max_sy_cur = 0.0
    max_p_trq = 0.0
    last_out = ctrl_mod.ControlOutput()

    t_wall0 = time.monotonic()
    try:
        for step_idx in range(n_steps):
            if with_mpc_traj is not None:
                # Pace close to real-time so external 100 Hz mpc_client + 10ms PTY FIFO stay synchronized
                target_wall = t_wall0 + step_idx * dt_phys
                now_wall = time.monotonic()
                if target_wall > now_wall + 0.0005:
                    time.sleep(target_wall - now_wall)

            if step_idx % 2 == 0:
                if mcu_fd >= 0:
                    try:
                        rx = os.read(mcu_fd, 4096)
                        if rx:
                            ctrl.feed_vision_rx(rx, float(data.time))
                    except BlockingIOError:
                        pass

                hq = _sensor(model, data, "head_imu_quat")
                hg = _sensor(model, data, "head_imu_gyro")
                cq = _sensor(model, data, "carrier_imu_quat")
                cg = _sensor(model, data, "carrier_imu_gyro")
                bg = _sensor(model, data, "chassis_imu_gyro")

                sinp = ctrl_mod.SensorInput()
                sinp.sim_time_s = float(data.time)
                sinp.chassis_steer_pos = [float(data.qpos[model.jnt_qposadr[j]]) for j in steer_jnts]
                sinp.chassis_steer_vel = [float(data.qvel[model.jnt_dofadr[j]]) for j in steer_jnts]
                sinp.chassis_drive_vel = [float(data.qvel[model.jnt_dofadr[j]]) for j in drive_jnts]
                sinp.chassis_gyro_z = float(bg[2])
                sinp.carrier_gyro_z = float(cg[2])
                sinp.carrier_yaw_rad = _quat_to_yaw(cq)
                sinp.big_yaw_pos_rad = float(data.qpos[model.jnt_qposadr[by_jnt]])
                sinp.big_yaw_vel_rad_s = float(data.qvel[model.jnt_dofadr[by_jnt]])
                sinp.small_yaw_pos_rad = float(data.qpos[model.jnt_qposadr[sy_jnt]])
                sinp.small_yaw_vel_rad_s = float(data.qvel[model.jnt_dofadr[sy_jnt]])
                sinp.pitch_pos_rad = float(data.qpos[model.jnt_qposadr[p_jnt]])
                sinp.pitch_vel_rad_s = float(data.qvel[model.jnt_dofadr[p_jnt]])
                sinp.head_quat = [float(v) for v in hq]
                sinp.head_gyro = [float(v) for v in hg]
                sinp.spin_enabled = spin_enabled
                sinp.feedforward_enabled = feedforward_enabled
                sinp.soft_limits_enabled = True
                sinp.mode = mode
                sinp.fixed_yaw_target_rad = fixed_yaw
                sinp.fixed_pitch_target_rad = fixed_pitch

                last_out = ctrl.step(sinp, 0.001)
                for i in range(4):
                    data.ctrl[act_ids[i]] = last_out.steer_current_a[i]
                    data.ctrl[act_ids[4 + i]] = last_out.drive_current_a[i]
                data.ctrl[act_ids[8]] = last_out.big_yaw_torque_nm
                data.ctrl[act_ids[9]] = last_out.small_yaw_current_a
                data.ctrl[act_ids[10]] = last_out.pitch_torque_nm

                max_by_trq = max(max_by_trq, abs(last_out.big_yaw_torque_nm))
                max_sy_cur = max(max_sy_cur, abs(last_out.small_yaw_current_a))
                max_p_trq = max(max_p_trq, abs(last_out.pitch_torque_nm))

                if step_idx % 10 == 0:
                    yerr = _wrap(last_out.target_yaw_raw_rad - last_out.head_yaw_rad)
                    perr = last_out.target_pitch_raw_rad - last_out.head_pitch_rad
                    hist_t.append(float(data.time))
                    hist_yerr.append(yerr)
                    hist_perr.append(perr)
                    hist_sy.append(float(data.qpos[model.jnt_qposadr[sy_jnt]]))
                    hist_by.append(float(data.qpos[model.jnt_qposadr[by_jnt]]))
                    hist_wz.append(float(data.qvel[5]))
                    hist_yref.append(float(last_out.target_yaw_raw_rad))
                    hist_ymeas.append(float(last_out.head_yaw_rad))
                    hist_pref.append(float(last_out.target_pitch_raw_rad))
                    hist_pmeas.append(float(last_out.head_pitch_rad))

            if mcu_fd >= 0 and step_idx % 10 == 0:
                hq = _sensor(model, data, "head_imu_quat")
                hg = _sensor(model, data, "head_imu_gyro")
                pkt = ctrl.encode_vision_tx(
                    float(data.time), [float(v) for v in hq], [float(v) for v in hg], 1, 22.0, 0
                )
                if pkt:
                    try:
                        os.write(mcu_fd, pkt)
                    except BlockingIOError:
                        pass

            mujoco.mj_step(model, data)
    finally:
        if mpc_proc is not None:
            mpc_proc.terminate()
            mpc_proc.wait(timeout=3.0)
        if mcu_fd >= 0:
            os.close(mcu_fd)
        if bridge is not None:
            bridge.close()

    t_arr = np.asarray(hist_t)
    mask = t_arr >= 2.0
    yerr_arr = np.asarray(hist_yerr)[mask]
    perr_arr = np.asarray(hist_perr)[mask]
    sy_arr = np.asarray(hist_sy)
    by_arr = np.asarray(hist_by)
    wz_arr = np.asarray(hist_wz)[mask]

    return {
        "t": t_arr,
        "yerr": np.asarray(hist_yerr),
        "perr": np.asarray(hist_perr),
        "yref": np.asarray(hist_yref),
        "ymeas": np.asarray(hist_ymeas),
        "pref": np.asarray(hist_pref),
        "pmeas": np.asarray(hist_pmeas),
        "sy": sy_arr,
        "by": by_arr,
        "by_final": float(by_arr[-1]),
        "by_abs_max": float(np.max(np.abs(by_arr))),
        "sy_final": float(sy_arr[-1]),
        "wz": np.asarray(hist_wz),
        "yaw_rms": float(np.sqrt(np.mean(yerr_arr ** 2))),
        "yaw_max": float(np.max(np.abs(yerr_arr))),
        "pitch_rms": float(np.sqrt(np.mean(perr_arr ** 2))),
        "pitch_max": float(np.max(np.abs(perr_arr))),
        "sy_min": float(np.min(sy_arr)),
        "sy_max": float(np.max(sy_arr)),
        "wz_min": float(np.min(wz_arr)),
        "wz_max": float(np.max(wz_arr)),
        "max_by_trq": max_by_trq,
        "max_sy_cur": max_sy_cur,
        "max_p_trq": max_p_trq,
        "ab_rx_frames": int(last_out.ab_rx_frames),
        "ab_crc_errors": int(last_out.ab_crc_errors),
        "ab_invalid_frames": int(last_out.ab_invalid_frames),
    }


def stage2_embedded_closed_loop(save_plots: bool) -> dict:
    print("\n[Stage 2] Verifying SkyWalker C++ closed-loop (fixed target, large-angle handover, top spin, cruise)...")
    static_res = _run_closed_loop(3.5, ctrl_mod.MODE_FIXED_TARGET, spin_enabled=False, feedforward_enabled=True)
    assert static_res["yaw_rms"] < 0.05, f"Static yaw RMS too high: {static_res['yaw_rms']:.4f}"
    assert static_res["pitch_rms"] < 0.03, f"Static pitch RMS too high: {static_res['pitch_rms']:.4f}"

    # 2a. Large-angle dual-yaw handover (target 1.5 rad > small_yaw soft limit +0.93 rad)
    handover_res = _run_closed_loop(
        4.0, ctrl_mod.MODE_FIXED_TARGET, spin_enabled=False, feedforward_enabled=True, fixed_yaw=1.5
    )
    assert handover_res["by_final"] > 1.0, f"Big yaw did not take over large angle: by_final={handover_res['by_final']:.3f}"
    assert handover_res["yaw_rms"] < 0.05, f"Large-angle yaw RMS too high: {handover_res['yaw_rms']:.4f}"
    assert abs(handover_res["sy_final"]) < 0.15, f"Small yaw failed to re-center: sy_final={handover_res['sy_final']:.3f}"

    # 2b. Variable-speed top spin: big_yaw must actively counter-rotate to hold world target
    spin_ff = _run_closed_loop(5.5, ctrl_mod.MODE_FIXED_TARGET, spin_enabled=True, feedforward_enabled=True)
    spin_noff = _run_closed_loop(5.5, ctrl_mod.MODE_FIXED_TARGET, spin_enabled=True, feedforward_enabled=False)

    assert spin_ff["by_abs_max"] > 8.0, f"Big yaw did not counter-rotate during top spin: by_abs_max={spin_ff['by_abs_max']:.3f}"
    assert spin_ff["yaw_rms"] < 0.05, f"Top-spin FF yaw RMS too high: {spin_ff['yaw_rms']:.4f}"
    assert spin_ff["pitch_rms"] < 0.03, f"Top-spin FF pitch RMS too high: {spin_ff['pitch_rms']:.4f}"
    assert spin_ff["wz_max"] > 3.5, f"Expected variable-speed spin max > 3.5 rad/s, got {spin_ff['wz_max']:.2f}"
    assert spin_ff["sy_min"] >= ctrl_mod.YAW_MIN_REL_RAD - 0.04, f"Small yaw underflow: {spin_ff['sy_min']:.4f}"
    assert spin_ff["sy_max"] <= ctrl_mod.YAW_MAX_REL_RAD + 0.04, f"Small yaw overflow: {spin_ff['sy_max']:.4f}"
    assert spin_ff["yaw_rms"] < spin_noff["yaw_rms"], (
        f"Expected FF ON ({spin_ff['yaw_rms']:.4f}) < FF OFF ({spin_noff['yaw_rms']:.4f})"
    )

    # 2c. Cruise scan: big_yaw must rotate continuously
    cruise_res = _run_closed_loop(3.0, ctrl_mod.MODE_CRUISE_SCAN, spin_enabled=False, feedforward_enabled=True)
    assert cruise_res["by_abs_max"] > 0.5, f"Big yaw stalled in cruise scan: by_abs_max={cruise_res['by_abs_max']:.3f}"

    if save_plots:
        import matplotlib.pyplot as plt
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
        axes[0].plot(spin_ff["t"], np.degrees(spin_ff["yerr"]), label=f"FF ON (RMS={math.degrees(spin_ff['yaw_rms']):.2f} deg)")
        axes[0].plot(spin_noff["t"], np.degrees(spin_noff["yerr"]), alpha=0.8, label=f"FF OFF (RMS={math.degrees(spin_noff['yaw_rms']):.2f} deg)")
        axes[0].set_ylabel("Yaw Error (deg)")
        axes[0].legend()
        axes[0].grid(True, alpha=0.3)

        axes[1].plot(spin_ff["t"], spin_ff["wz"], label="Chassis wz (rad/s)")
        axes[1].set_ylabel("Chassis Spin (rad/s)")
        axes[1].legend()
        axes[1].grid(True, alpha=0.3)

        axes[2].plot(spin_ff["t"], spin_ff["sy"], label="Small-Yaw rel (rad)")
        axes[2].axhline(ctrl_mod.YAW_MAX_REL_RAD, color="r", linestyle=":", label="Soft limits")
        axes[2].axhline(ctrl_mod.YAW_MIN_REL_RAD, color="r", linestyle=":")
        axes[2].set_ylabel("Small Yaw (rad)")
        axes[2].set_xlabel("Time (s)")
        axes[2].legend()
        axes[2].grid(True, alpha=0.3)
        fig.suptitle("Stage 2: Variable-Speed Top-Spin Disturbance Rejection (FF ON vs OFF)")
        fig.tight_layout()
        fig.savefig(OUT_DIR / "stage2_top_spin_ff.png", dpi=140)
        plt.close(fig)

    summary = {
        "static_yaw_rms_deg": math.degrees(static_res["yaw_rms"]),
        "handover_by_final_rad": handover_res["by_final"],
        "handover_sy_final_rad": handover_res["sy_final"],
        "spin_by_abs_max_rad": spin_ff["by_abs_max"],
        "spin_ff_yaw_rms_deg": math.degrees(spin_ff["yaw_rms"]),
        "spin_noff_yaw_rms_deg": math.degrees(spin_noff["yaw_rms"]),
        "cruise_by_abs_max_rad": cruise_res["by_abs_max"],
        "spin_wz_range": (spin_ff["wz_min"], spin_ff["wz_max"]),
    }
    print(f"  PASS: {summary}")
    return summary


def stage3_mpc_serial_delay(save_plots: bool) -> dict:
    print("\n[Stage 3] Verifying Virtual Serial AB Protocol + TinyMPC + 10ms Delay...")
    mpc_ff = _run_closed_loop(
        4.5, ctrl_mod.MODE_VISION_MPC, spin_enabled=True, feedforward_enabled=True,
        rx_delay_ms=10.0, with_mpc_traj="sine"
    )
    mpc_noff = _run_closed_loop(
        4.5, ctrl_mod.MODE_VISION_MPC, spin_enabled=True, feedforward_enabled=False,
        rx_delay_ms=10.0, with_mpc_traj="sine"
    )

    assert mpc_ff["ab_rx_frames"] >= 150, f"Too few AB frames received: {mpc_ff['ab_rx_frames']}"
    assert mpc_ff["ab_crc_errors"] == 0, f"Unexpected AB CRC errors: {mpc_ff['ab_crc_errors']}"
    assert mpc_ff["ab_invalid_frames"] == 0, f"Unexpected invalid AB frames: {mpc_ff['ab_invalid_frames']}"
    assert mpc_ff["yaw_rms"] < mpc_noff["yaw_rms"], (
        f"Expected 10ms-delay MPC+FF ({mpc_ff['yaw_rms']:.4f}) < NO-FF ({mpc_noff['yaw_rms']:.4f})"
    )

    if save_plots:
        import matplotlib.pyplot as plt
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
        axes[0].plot(mpc_ff["t"], np.degrees(mpc_ff["yref"]), "k--", label="MPC Yaw Ref")
        axes[0].plot(mpc_ff["t"], np.degrees(mpc_ff["ymeas"]), label="Head Yaw (FF ON)")
        axes[0].plot(mpc_noff["t"], np.degrees(mpc_noff["ymeas"]), alpha=0.75, label="Head Yaw (FF OFF)")
        axes[0].set_ylabel("World Yaw (deg)")
        axes[0].legend()
        axes[0].grid(True, alpha=0.3)

        axes[1].plot(mpc_ff["t"], np.degrees(mpc_ff["yerr"]), label=f"FF ON (RMS={math.degrees(mpc_ff['yaw_rms']):.2f} deg)")
        axes[1].plot(mpc_noff["t"], np.degrees(mpc_noff["yerr"]), alpha=0.8, label=f"FF OFF (RMS={math.degrees(mpc_noff['yaw_rms']):.2f} deg)")
        axes[1].set_ylabel("Yaw Tracking Error (deg)")
        axes[1].set_xlabel("Time (s)")
        axes[1].legend()
        axes[1].grid(True, alpha=0.3)
        fig.suptitle("Stage 3: Virtual Serial + TinyMPC + 10ms FIFO Delay (FF ON vs OFF)")
        fig.tight_layout()
        fig.savefig(OUT_DIR / "stage3_mpc_delay_10ms.png", dpi=140)
        plt.close(fig)

    summary = {
        "ab_rx_frames": mpc_ff["ab_rx_frames"],
        "ab_crc_errors": mpc_ff["ab_crc_errors"],
        "mpc_ff_yaw_rms_deg": math.degrees(mpc_ff["yaw_rms"]),
        "mpc_noff_yaw_rms_deg": math.degrees(mpc_noff["yaw_rms"]),
        "mpc_ff_pitch_rms_deg": math.degrees(mpc_ff["pitch_rms"]),
    }
    print(f"  PASS: {summary}")
    return summary


def stage4_urdf_converter() -> dict:
    print("\n[Stage 4] Verifying SolidWorks URDF -> MJCF converter...")
    urdf_xml = """<?xml version="1.0"?>
<robot name="sw_sentry_test">
  <link name="chassis">
    <inertial><origin xyz="0 0 0"/><mass value="10.0"/><inertia ixx="0.2" ixy="0" ixz="0" iyy="0.2" iyz="0" izz="0.3"/></inertial>
    <visual><geometry><box size="0.4 0.4 0.06"/></geometry></visual>
    <collision><geometry><box size="0.4 0.4 0.06"/></geometry></collision>
  </link>
  <link name="fl_wheel">
    <inertial><origin xyz="0 0 0"/><mass value="0.6"/><inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/></inertial>
    <collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="0.055" length="0.04"/></geometry></collision>
  </link>
  <joint name="fl_drive_joint" type="continuous">
    <parent link="chassis"/><child link="fl_wheel"/><origin xyz="0.2 0.2 -0.065"/><axis xyz="0 1 0"/>
  </joint>
  <link name="big_yaw">
    <inertial><origin xyz="0 0 0.04"/><mass value="3.0"/><inertia ixx="0.03" ixy="0" ixz="0" iyy="0.03" iyz="0" izz="0.05"/></inertial>
    <collision><geometry><cylinder radius="0.08" length="0.1"/></geometry></collision>
  </link>
  <joint name="big_yaw_joint" type="continuous">
    <parent link="chassis"/><child link="big_yaw"/><origin xyz="0 0 0.14"/><axis xyz="0 0 1"/>
  </joint>
  <link name="small_yaw">
    <inertial><origin xyz="0 0 0.04"/><mass value="1.8"/><inertia ixx="0.015" ixy="0" ixz="0" iyy="0.015" iyz="0" izz="0.02"/></inertial>
    <collision><geometry><box size="0.12 0.14 0.12"/></geometry></collision>
  </link>
  <joint name="small_yaw_joint" type="revolute">
    <parent link="big_yaw"/><child link="small_yaw"/><origin xyz="0 0 0.12"/><axis xyz="0 0 1"/>
    <limit lower="-0.31" upper="0.97" effort="3.0" velocity="10.0"/>
  </joint>
  <link name="pitch">
    <inertial><origin xyz="0.085 0 0"/><mass value="1.1"/><inertia ixx="0.008" ixy="0" ixz="0" iyy="0.018" iyz="0" izz="0.018"/></inertial>
    <collision><geometry><box size="0.25 0.08 0.06"/></geometry></collision>
  </link>
  <joint name="pitch_joint" type="revolute">
    <parent link="small_yaw"/><child link="pitch"/><origin xyz="0 0 0.10"/><axis xyz="0 1 0"/>
    <limit lower="-0.44" upper="0.44" effort="10.0" velocity="10.0"/>
  </joint>
</robot>
"""
    with tempfile.TemporaryDirectory() as tmpdir:
        urdf_file = Path(tmpdir) / "robot.urdf"
        out_mjcf = Path(tmpdir) / "converted_sentry.xml"
        urdf_file.write_text(urdf_xml, encoding="utf-8")
        convert_urdf_to_mjcf(urdf_file, out_mjcf)

        model = mujoco.MjModel.from_xml_path(str(out_mjcf))
        data = mujoco.MjData(model)
        for _ in range(500):
            mujoco.mj_step(model, data)

        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "imu_site") >= 0
        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "small_yaw_joint_motor") >= 0
        assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "pitch_joint_motor") >= 0
        gyro = _sensor(model, data, "head_imu_gyro")
        quat = _sensor(model, data, "head_imu_quat")
        assert np.all(np.isfinite(gyro)) and np.all(np.isfinite(quat))
        res = {"nu": int(model.nu), "nsensor": int(model.nsensor), "head_quat_norm": float(np.linalg.norm(quat))}
    print(f"  PASS: {res}")
    return res


def main() -> int:
    parser = argparse.ArgumentParser(description="Run all 4 verification stages.")
    parser.add_argument("--plots", action="store_true", help="Save diagnostic plots to tests/output/.")
    args = parser.parse_args()

    s1 = stage1_model_verification()
    s2 = stage2_embedded_closed_loop(args.plots)
    s3 = stage3_mpc_serial_delay(args.plots)
    s4 = stage4_urdf_converter()

    print("\n==================== ALL 4 STAGES PASSED ====================")
    print(f"Stage 1 (Model):   ncon={s1['ncon']}, pitch_drop={s1['pitch_grav_drop']:+.4f}, pitch_lift={s1['pitch_torque_lift']:+.4f}")
    print(
        f"Stage 2 (Control): static_yaw_rms={s2['static_yaw_rms_deg']:.2f}deg, "
        f"spin_ff_yaw_rms={s2['spin_ff_yaw_rms_deg']:.2f}deg vs no_ff={s2['spin_noff_yaw_rms_deg']:.2f}deg"
    )
    print(
        f"Stage 3 (MPC+10ms): ab_rx={s3['ab_rx_frames']}, crc_err={s3['ab_crc_errors']}, "
        f"ff_yaw_rms={s3['mpc_ff_yaw_rms_deg']:.2f}deg vs no_ff={s3['mpc_noff_yaw_rms_deg']:.2f}deg"
    )
    print(f"Stage 4 (URDF):    actuators={s4['nu']}, sensors={s4['nsensor']}, quat_norm={s4['head_quat_norm']:.6f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
