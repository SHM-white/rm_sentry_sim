"""
Hardware-in-the-Loop (HIL) Bus & Sensor Emulator for SkyWalker Zephyr Firmware.

Emulates over UDP + PTYs so unmodified sentry_gimbal & sentry_chassis ELFs run directly:
  - DJI GM6020 / M3508 / M2006 CAN frames (feedback + command decoding)
  - DM-J4310 MIT (pitch) & Native Velocity (big_yaw) CAN frames + Enable/Disable state machine
  - DM-IMU CAN3 active reporter (accel, gyro, 4x14-bit quaternion)
  - Carrier & Chassis BMI088 6-axis IMU UDP streams
  - DJI DR16 18-byte remote control + keyboard/mouse frames
"""

from __future__ import annotations

from collections import deque
import math
import socket
import struct
import time

import mujoco
import numpy as np


TWO_PI = 2.0 * math.pi
WHEEL_GEAR_RATIO = 3591.0 / 187.0

# Calibration constants matching skywalker_code/include/robotics/vehicle/calibration.hpp
SMALL_YAW_ZERO_TICKS = 5670
SMALL_YAW_CENTER_RAD = 0.35
SMALL_YAW_DIR = 1.0

PITCH_HORIZ_RAD = 3.00
PITCH_DIR = -1.0

BIG_YAW_FWD_ZERO_RAD = 0.048638
BIG_YAW_DIR = -1.0

STEER_ZEROS = [3060, 5145, 6517, 4431]  # FL(1), FR(4), RL(2), RR(3)
STEER_DIRS = [-1.0, -1.0, -1.0, -1.0]
WHEEL_DIRS = [-1.0, 1.0, 1.0, -1.0]


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _float_to_uint(val: float, lo: float, hi: float, bits: int) -> int:
    full = (1 << bits) - 1
    clamped = _clamp(val, lo, hi)
    scaled = int((clamped - lo) * full / (hi - lo))
    return max(0, min(full, scaled))


def _uint_to_float(raw: int, lo: float, hi: float, bits: int) -> float:
    full = (1 << bits) - 1
    return float(raw) * (hi - lo) / float(full) + lo


def _encode_dji_fb(ticks: int, rpm: int, current_raw: int, temp_c: int = 35) -> bytes:
    ticks_u = int(ticks) % 8192
    rpm_s = max(-32768, min(32767, int(rpm)))
    cur_s = max(-32768, min(32767, int(current_raw)))
    return struct.pack(">HhhBB", ticks_u, rpm_s, cur_s, temp_c & 0xFF, 0)


def _encode_dm_fb(motor_id: int, enabled: bool, pos_rad: float, vel_rad_s: float, trq_nm: float) -> bytes:
    # Wrap position into [-12.5, 12.5) matching physical DM-J4310 PMAX=12.5
    pos_wrapped = ((pos_rad + 12.5) % 25.0) - 12.5
    p_u = _float_to_uint(pos_wrapped, -12.5, 12.5, 16)
    v_u = _float_to_uint(vel_rad_s, -30.0, 30.0, 12)
    t_u = _float_to_uint(trq_nm, -10.0, 10.0, 12)
    status = 0x1 if enabled else 0x0
    b0 = ((status & 0x0F) << 4) | (motor_id & 0x0F)
    b1 = (p_u >> 8) & 0xFF
    b2 = p_u & 0xFF
    b3 = (v_u >> 4) & 0xFF
    b4 = ((v_u & 0x0F) << 4) | ((t_u >> 8) & 0x0F)
    b5 = t_u & 0xFF
    return bytes((b0, b1, b2, b3, b4, b5, 35, 35))


def _perturb_quat(q: np.ndarray, rot_vec: np.ndarray) -> np.ndarray:
    """Right-multiply unit quaternion wxyz by small axis-angle noise vector (rad)."""
    angle = float(np.linalg.norm(rot_vec))
    if angle < 1e-12:
        return q
    half = 0.5 * angle
    s = math.sin(half) / angle
    dq = np.array([math.cos(half), rot_vec[0] * s, rot_vec[1] * s, rot_vec[2] * s], dtype=np.float64)
    w1, x1, y1, z1 = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    w2, x2, y2, z2 = float(dq[0]), float(dq[1]), float(dq[2]), float(dq[3])
    out = np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )
    n = float(np.linalg.norm(out))
    return out / n if n > 1e-9 else q


class CanImuHwBridge:
    """Bridges MuJoCo physics state <-> Zephyr sim_can & sim_imu UDP endpoints."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        noise_enabled: bool = True,
        noise_scale: float = 1.0,
    ) -> None:
        self.model = model
        self.data = data
        self.noise_enabled = noise_enabled and noise_scale > 0.0
        self.noise_scale = max(0.0, float(noise_scale)) if self.noise_enabled else 0.0
        self.rng = np.random.default_rng(123)

        # Turn-on sensor biases (small enough to pass stationary boot calibration)
        self.head_gyro_bias = self.rng.normal(0.0, 0.004 * self.noise_scale, size=3) if self.noise_enabled else np.zeros(3)
        self.car_gyro_bias = self.rng.normal(0.0, 0.002 * self.noise_scale, size=3) if self.noise_enabled else np.zeros(3)
        self.ch_gyro_bias = self.rng.normal(0.0, 0.002 * self.noise_scale, size=3) if self.noise_enabled else np.zeros(3)

        # Realistic bus & sensor pipeline latencies when noise is enabled:
        # - CAN actuator command delay: 2 ms (2 ticks @ 1000 Hz)
        # - Head CAN3 DM-IMU active-report pipeline delay: 4 ms (2 ticks @ 500 Hz)
        self._cmd_delay_ticks = 2 if self.noise_enabled else 0
        self._head_imu_delay_ticks = 2 if self.noise_enabled else 0
        self._sy_cmd_q: deque[float] = deque([0.0] * self._cmd_delay_ticks, maxlen=max(1, self._cmd_delay_ticks))
        self._pitch_mit_q: deque[tuple[float, float, float, float, float]] = deque(
            [(0.0, 0.0, 0.0, 0.0, 0.0)] * self._cmd_delay_ticks, maxlen=max(1, self._cmd_delay_ticks)
        )
        self._head_imu_q: deque[tuple[np.ndarray, np.ndarray, np.ndarray]] = deque(
            maxlen=max(1, self._head_imu_delay_ticks + 1)
        )
        self._head_imu_div = 0
        # Pitch 1:10 planetary gearbox backlash state (output lags rotor across +/-0.002 rad play)
        self._pitch_backlash_half = 0.002 * self.noise_scale if self.noise_enabled else 0.0
        self._pitch_play_rad = 0.0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 15000))
        self.sock.setblocking(False)
        self.tx_seq = 0

        # Pre-cache MuJoCo indices (zero string lookup in hot loop)
        self.steer_qpos = [int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
                           for n in ("fl_steer_joint", "fr_steer_joint", "rl_steer_joint", "rr_steer_joint")]
        self.steer_qvel = [int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
                           for n in ("fl_steer_joint", "fr_steer_joint", "rl_steer_joint", "rr_steer_joint")]
        self.drive_qvel = [int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)])
                           for n in ("fl_drive_joint", "fr_drive_joint", "rl_drive_joint", "rr_drive_joint")]

        by_j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "big_yaw_joint")
        sy_j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "small_yaw_joint")
        p_j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "pitch_joint")
        self.by_qpos, self.by_qvel = int(model.jnt_qposadr[by_j]), int(model.jnt_dofadr[by_j])
        self.sy_qpos, self.sy_qvel = int(model.jnt_qposadr[sy_j]), int(model.jnt_dofadr[sy_j])
        self.p_qpos, self.p_qvel = int(model.jnt_qposadr[p_j]), int(model.jnt_dofadr[p_j])

        self.act_steer = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
                          for n in ("fl_steer_motor", "fr_steer_motor", "rl_steer_motor", "rr_steer_motor")]
        self.act_drive = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
                          for n in ("fl_drive_motor", "fr_drive_motor", "rl_drive_motor", "rr_drive_motor")]
        self.act_by = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "big_yaw_motor")
        self.act_sy = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "small_yaw_motor")
        self.act_p = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "pitch_motor")

        self.s_head_quat = self._sensor_slice_idx("head_imu_quat")
        self.s_head_gyro = self._sensor_slice_idx("head_imu_gyro")
        self.s_head_acc = self._sensor_slice_idx("head_imu_accel")
        self.s_car_gyro = self._sensor_slice_idx("carrier_imu_gyro")
        self.s_car_acc = self._sensor_slice_idx("carrier_imu_accel")
        self.s_ch_gyro = self._sensor_slice_idx("chassis_imu_gyro")
        self.s_ch_acc = self._sensor_slice_idx("chassis_imu_accel")

        # Motor command states
        self.steer_cmd_a = [0.0, 0.0, 0.0, 0.0]
        self.drive_cmd_a = [0.0, 0.0, 0.0, 0.0]
        self.small_yaw_cmd_a = 0.0

        # Pitch DM-J4310 MIT state
        self.pitch_enabled = False
        self.pitch_mit = (0.0, 0.0, 0.0, 0.0, 0.0)  # pos, vel, kp, kd, trq_ff
        self.pitch_last_trq = 0.0

        # Big-Yaw DM-J4310 Velocity state + internal PI controller
        self.big_yaw_enabled = False
        self.big_yaw_vel_cmd_enc = 0.0
        self.big_yaw_pi_int = 0.0
        self.big_yaw_last_trq = 0.0

        # Shooter dummy motor velocities (for ShooterExecutor health)
        self.fric_vel = [0.0, 0.0]
        self.dial_vel = 0.0
        self.dial_pos = 0.0

        self.can_rx_count = 0
        self.can_tx_count = 0

    def _sensor_slice_idx(self, name: str) -> tuple[int, int]:
        sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, name)
        adr = int(self.model.sensor_adr[sid])
        dim = int(self.model.sensor_dim[sid])
        return adr, adr + dim

    def _send_can(self, dst_port: int, board_id: int, bus_id: int, can_id: int, payload: bytes) -> None:
        self.tx_seq += 1
        pkt = struct.pack("<BBBBI8sI", board_id, bus_id, len(payload), 0, can_id, payload.ljust(8, b"\x00"), self.tx_seq)
        try:
            self.sock.sendto(pkt, ("127.0.0.1", dst_port))
            self.can_tx_count += 1
        except OSError:
            pass

    def poll_can_commands(self) -> None:
        for _ in range(128):
            try:
                pkt, _ = self.sock.recvfrom(64)
            except BlockingIOError:
                break
            except OSError:
                break
            if len(pkt) != 20:
                continue
            board_id, bus_id, dlc, _flags, can_id, raw, _seq = struct.unpack("<BBBBI8sI", pkt)
            data = raw[:dlc]
            self.can_rx_count += 1

            # Board 0 = sentry_gimbal
            if board_id == 0:
                if bus_id == 1 and can_id == 0x2FE and dlc == 8:
                    # GM6020 ID 7 is slot 2 (bytes 4..6)
                    cur_raw = struct.unpack_from(">h", data, 4)[0]
                    self.small_yaw_cmd_a = _clamp(cur_raw * 3.0 / 16384.0, -3.0, 3.0)
                elif bus_id == 2 and can_id == 0x001 and dlc == 8:
                    if data[:7] == b"\xff" * 7:
                        cmd = data[7]
                        if cmd == 0xFC:
                            self.pitch_enabled = True
                        elif cmd in (0xFD, 0xFB):
                            self.pitch_enabled = False
                    else:
                        pos_u = (data[0] << 8) | data[1]
                        vel_u = (data[2] << 4) | (data[3] >> 4)
                        kp_u = ((data[3] & 0x0F) << 8) | data[4]
                        kd_u = (data[5] << 4) | (data[6] >> 4)
                        trq_u = ((data[6] & 0x0F) << 8) | data[7]
                        self.pitch_mit = (
                            _uint_to_float(pos_u, -12.5, 12.5, 16),
                            _uint_to_float(vel_u, -30.0, 30.0, 12),
                            _uint_to_float(kp_u, 0.0, 500.0, 12),
                            _uint_to_float(kd_u, 0.0, 5.0, 12),
                            _uint_to_float(trq_u, -10.0, 10.0, 12),
                        )

            # Board 1 = sentry_chassis
            elif board_id == 1:
                if bus_id == 1 and can_id == 0x1FE and dlc == 8:
                    # Steer IDs: FL=1(slot0), FR=4(slot3), RL=2(slot1), RR=3(slot2)
                    slots = (0, 3, 1, 2)
                    for idx, sl in enumerate(slots):
                        cur_raw = struct.unpack_from(">h", data, sl * 2)[0]
                        self.steer_cmd_a[idx] = _clamp(cur_raw * 3.0 / 16384.0, -2.0, 2.0)
                elif bus_id == 2 and can_id == 0x200 and dlc == 8:
                    # Drive IDs: FL=1(slot0), FR=4(slot3), RL=2(slot1), RR=3(slot2)
                    slots = (0, 3, 1, 2)
                    for idx, sl in enumerate(slots):
                        cur_raw = struct.unpack_from(">h", data, sl * 2)[0]
                        self.drive_cmd_a[idx] = _clamp(cur_raw * 20.0 / 16384.0, -20.0, 20.0)
                elif bus_id == 3 and can_id == 0x206:
                    if dlc == 8 and data[:7] == b"\xff" * 7:
                        cmd = data[7]
                        if cmd == 0xFC:
                            self.big_yaw_enabled = True
                        elif cmd in (0xFD, 0xFB):
                            self.big_yaw_enabled = False
                            self.big_yaw_vel_cmd_enc = 0.0
                            self.big_yaw_pi_int = 0.0
                    elif dlc >= 4:
                        self.big_yaw_vel_cmd_enc = _clamp(struct.unpack_from("<f", data, 0)[0], -30.0, 30.0)

    def apply_controls(self, dt_s: float) -> None:
        # 1. Swerve Steer & Drive
        for i in range(4):
            self.data.ctrl[self.act_steer[i]] = STEER_DIRS[i] * self.steer_cmd_a[i]
            self.data.ctrl[self.act_drive[i]] = WHEEL_DIRS[i] * self.drive_cmd_a[i]

        # 2. Small Yaw (with optional CAN command delay + current ripple)
        if self._cmd_delay_ticks > 0:
            self._sy_cmd_q.append(self.small_yaw_cmd_a)
            sy_cmd = self._sy_cmd_q.popleft()
        else:
            sy_cmd = self.small_yaw_cmd_a
        if self.noise_enabled and abs(sy_cmd) > 1e-4:
            sy_cmd = _clamp(sy_cmd + float(self.rng.normal(0.0, 0.02 * self.noise_scale)), -3.0, 3.0)
        self.data.ctrl[self.act_sy] = SMALL_YAW_DIR * sy_cmd

        # 3. Pitch DM-J4310 MIT (with optional CAN delay, noisy rotor velocity in kd, torque ripple & backlash)
        q_p = float(self.data.qpos[self.p_qpos])
        qd_p = float(self.data.qvel[self.p_qvel])
        if self._cmd_delay_ticks > 0:
            self._pitch_mit_q.append(self.pitch_mit)
            pitch_mit_eff = self._pitch_mit_q.popleft()
        else:
            pitch_mit_eff = self.pitch_mit
        if self.pitch_enabled:
            enc_p = PITCH_HORIZ_RAD + PITCH_DIR * q_p
            enc_vp = PITCH_DIR * qd_p
            if self.noise_enabled:
                enc_vp += float(self.rng.normal(0.0, 0.04 * self.noise_scale))
            p_des, v_des, kp, kd, t_ff = pitch_mit_eff
            trq_motor = _clamp(kp * (p_des - enc_p) + kd * (v_des - enc_vp) + t_ff, -10.0, 10.0)
            if self.noise_enabled:
                trq_motor = _clamp(trq_motor + float(self.rng.normal(0.0, 0.025 * self.noise_scale)), -10.0, 10.0)
                if self._pitch_backlash_half > 0.0:
                    # Simple passive play model: torque softens briefly when reversing across gear teeth play
                    self._pitch_play_rad = _clamp(
                        self._pitch_play_rad + trq_motor * dt_s * 0.04,
                        -self._pitch_backlash_half,
                        self._pitch_backlash_half,
                    )
                    if abs(self._pitch_play_rad) < self._pitch_backlash_half * 0.85:
                        trq_motor *= 0.35
            self.pitch_last_trq = trq_motor
            self.data.ctrl[self.act_p] = PITCH_DIR * trq_motor
        else:
            self.pitch_last_trq = 0.0
            self.data.ctrl[self.act_p] = 0.0

        # 4. Big Yaw DM-J4310 Native Velocity Loop
        qd_by = float(self.data.qvel[self.by_qvel])
        if self.big_yaw_enabled:
            enc_vby = BIG_YAW_DIR * qd_by
            err = self.big_yaw_vel_cmd_enc - enc_vby
            cand_int = _clamp(self.big_yaw_pi_int + 15.0 * err * dt_s, -6.0, 6.0)
            trq_raw = 4.0 * err + cand_int
            if abs(trq_raw) <= 10.0 or (trq_raw > 10.0 and err < 0) or (trq_raw < -10.0 and err > 0):
                self.big_yaw_pi_int = cand_int
            trq_motor = _clamp(4.0 * err + self.big_yaw_pi_int, -10.0, 10.0)
            self.big_yaw_last_trq = trq_motor
            self.data.ctrl[self.act_by] = BIG_YAW_DIR * trq_motor
        else:
            self.big_yaw_pi_int = 0.0
            self.big_yaw_last_trq = 0.0
            self.data.ctrl[self.act_by] = 0.0

    def publish_feedback_500hz(self) -> None:
        # Gimbal CAN1: small_yaw (0x20B) + shooter dummy (0x201, 0x202, 0x204)
        q_sy = float(self.data.qpos[self.sy_qpos])
        qd_sy = float(self.data.qvel[self.sy_qvel])
        if self.noise_enabled:
            q_sy += float(self.rng.normal(0.0, 0.0005 * self.noise_scale))
            qd_sy += float(self.rng.normal(0.0, 0.05 * self.noise_scale))
        sy_enc = SMALL_YAW_CENTER_RAD + SMALL_YAW_DIR * q_sy
        sy_ticks = int(round(SMALL_YAW_ZERO_TICKS + sy_enc * 8192.0 / TWO_PI)) % 8192
        sy_rpm = int(round(SMALL_YAW_DIR * qd_sy * 60.0 / TWO_PI))
        self._send_can(15011, 0, 1, 0x20B, _encode_dji_fb(sy_ticks, sy_rpm, int(self.small_yaw_cmd_a * 16384.0 / 3.0)))
        self._send_can(15011, 0, 1, 0x201, _encode_dji_fb(0, 0, 0))
        self._send_can(15011, 0, 1, 0x202, _encode_dji_fb(0, 0, 0))
        self._send_can(15011, 0, 1, 0x204, _encode_dji_fb(0, 0, 0))

        # Gimbal CAN2: pitch DM-J4310 (0x000)
        q_p = float(self.data.qpos[self.p_qpos])
        qd_p = float(self.data.qvel[self.p_qvel])
        if self.noise_enabled:
            q_p += float(self.rng.normal(0.0, 0.0006 * self.noise_scale))
            qd_p += float(self.rng.normal(0.0, 0.035 * self.noise_scale))
        p_enc = PITCH_HORIZ_RAD + PITCH_DIR * q_p
        self._send_can(15012, 0, 2, 0x000, _encode_dm_fb(1, self.pitch_enabled, p_enc, PITCH_DIR * qd_p, self.pitch_last_trq))

        # Gimbal CAN3: Head DM-IMU (0x11) accel, gyro, quaternion
        # With noise enabled: realistic 250 Hz active-report cadence, 4 ms pipeline delay,
        # gyro/accel/quaternion noise + motor-effort-coupled structural vibration.
        hq_raw = self.data.sensordata[self.s_head_quat[0] : self.s_head_quat[1]].copy()
        hg_raw = self.data.sensordata[self.s_head_gyro[0] : self.s_head_gyro[1]].copy()
        ha_raw = self.data.sensordata[self.s_head_acc[0] : self.s_head_acc[1]].copy()
        if self.noise_enabled:
            vib = 0.004 * (abs(self.pitch_last_trq) + abs(self.small_yaw_cmd_a))
            hg_raw += self.head_gyro_bias + self.rng.normal(0.0, (0.012 + vib) * self.noise_scale, size=3)
            ha_raw += self.rng.normal(0.0, (0.15 + 0.08 * abs(self.pitch_last_trq)) * self.noise_scale, size=3)
            hq_raw = _perturb_quat(hq_raw, self.rng.normal(0.0, 0.0012 * self.noise_scale, size=3))
            self._head_imu_q.append((hq_raw, hg_raw, ha_raw))
            if len(self._head_imu_q) > self._head_imu_delay_ticks:
                hq, hg, ha = self._head_imu_q.popleft()
            else:
                hq, hg, ha = self._head_imu_q[0]
        else:
            hq, hg, ha = hq_raw, hg_raw, ha_raw

        def u16_vec(v, span, offset):
            return struct.pack(
                "<HHH",
                _float_to_uint(float(v[0]), offset, offset + span, 16),
                _float_to_uint(float(v[1]), offset, offset + span, 16),
                _float_to_uint(float(v[2]), offset, offset + span, 16),
            )

        # Real CAN3 DM-IMU active report runs ~250 Hz (every 2nd 500 Hz tick) when noise is enabled
        self._head_imu_div += 1
        if (not self.noise_enabled) or (self._head_imu_div % 2 == 0):
            self._send_can(15013, 0, 3, 0x11, bytes((1, 35)) + u16_vec(ha, 470.4, -235.2))
            self._send_can(15013, 0, 3, 0x11, bytes((2, 35)) + u16_vec(hg, 69.76, -34.88))

            qw = _float_to_uint(float(hq[0]), -1.0, 1.0, 14)
            qx = _float_to_uint(float(hq[1]), -1.0, 1.0, 14)
            qy = _float_to_uint(float(hq[2]), -1.0, 1.0, 14)
            qz = _float_to_uint(float(hq[3]), -1.0, 1.0, 14)
            q_pkt = bytes((
                4,
                (qw >> 6) & 0xFF,
                ((qw & 0x3F) << 2) | ((qx >> 12) & 0x03),
                (qx >> 4) & 0xFF,
                ((qx & 0x0F) << 4) | ((qy >> 10) & 0x0F),
                (qy >> 2) & 0xFF,
                ((qy & 0x03) << 6) | ((qz >> 8) & 0x3F),
                qz & 0xFF,
            ))
            self._send_can(15013, 0, 3, 0x11, q_pkt)

        # Chassis CAN1: Steer GM6020 (FL=0x205, FR=0x208, RL=0x206, RR=0x207)
        steer_fb_ids = (0x205, 0x208, 0x206, 0x207)
        for i in range(4):
            qs = float(self.data.qpos[self.steer_qpos[i]])
            qds = float(self.data.qvel[self.steer_qvel[i]])
            enc_s = STEER_DIRS[i] * qs
            ticks = int(round(STEER_ZEROS[i] + enc_s * 8192.0 / TWO_PI)) % 8192
            rpm = int(round(STEER_DIRS[i] * qds * 60.0 / TWO_PI))
            self._send_can(15021, 1, 1, steer_fb_ids[i], _encode_dji_fb(ticks, rpm, int(self.steer_cmd_a[i] * 16384.0 / 3.0)))

        # Chassis CAN2: Drive M3508 (FL=0x201, FR=0x204, RL=0x202, RR=0x203)
        drive_fb_ids = (0x201, 0x204, 0x202, 0x203)
        for i in range(4):
            qdd = float(self.data.qvel[self.drive_qvel[i]])
            rpm = int(round(WHEEL_DIRS[i] * WHEEL_GEAR_RATIO * qdd * 60.0 / TWO_PI))
            self._send_can(15022, 1, 2, drive_fb_ids[i], _encode_dji_fb(0, rpm, int(self.drive_cmd_a[i] * 16384.0 / 20.0)))

        # Chassis CAN3: Big Yaw DM-J4310 (0x011, motor_id=6)
        q_by = float(self.data.qpos[self.by_qpos])
        qd_by = float(self.data.qvel[self.by_qvel])
        by_enc = BIG_YAW_FWD_ZERO_RAD + BIG_YAW_DIR * q_by
        self._send_can(15023, 1, 3, 0x011, _encode_dm_fb(6, self.big_yaw_enabled, by_enc, BIG_YAW_DIR * qd_by, self.big_yaw_last_trq))

        # UDP BMI088 IMUs (carrier=15030, chassis=15031)
        cg = self.data.sensordata[self.s_car_gyro[0] : self.s_car_gyro[1]].copy()
        ca = self.data.sensordata[self.s_car_acc[0] : self.s_car_acc[1]].copy()
        bg = self.data.sensordata[self.s_ch_gyro[0] : self.s_ch_gyro[1]].copy()
        ba = self.data.sensordata[self.s_ch_acc[0] : self.s_ch_acc[1]].copy()
        if self.noise_enabled:
            cg += self.car_gyro_bias + self.rng.normal(0.0, 0.005 * self.noise_scale, size=3)
            ca += self.rng.normal(0.0, 0.08 * self.noise_scale, size=3)
            bg += self.ch_gyro_bias + self.rng.normal(0.0, 0.005 * self.noise_scale, size=3)
            ba += self.rng.normal(0.0, 0.08 * self.noise_scale, size=3)
        try:
            self.sock.sendto(struct.pack("<7f", float(ca[0]), float(ca[1]), float(ca[2]), float(cg[0]), float(cg[1]), float(cg[2]), 35.0), ("127.0.0.1", 15030))
            self.sock.sendto(struct.pack("<7f", float(ba[0]), float(ba[1]), float(ba[2]), float(bg[0]), float(bg[1]), float(bg[2]), 35.0), ("127.0.0.1", 15031))
        except OSError:
            pass

    def close(self) -> None:
        self.sock.close()


class Dr16Emulator:
    """
    Emulates DJI DR16 18-byte frames matching skywalker_code RcControlAdapter.
    Switches: 1=Up, 2=Down, 3=Middle.
    """

    MODES = {
        "safe": (2, 3, "SAFE"),
        "manual": (1, 3, "MANUAL"),
        "nav": (3, 3, "NAV+AUTOAIM"),
        "cruise": (3, 1, "CRUISE+AUTOAIM"),
        "cruise_spin": (3, 2, "CRUISE+SPIN+AUTOAIM"),
    }

    def __init__(self, target_mode: str = "cruise_spin") -> None:
        self.target_mode = target_mode if target_mode in self.MODES else "cruise_spin"
        self.active_mode = "safe"
        self.armed = False
        self._startup_done = False
        # Countdown of neutral Middle+Middle frames to cleanly re-arm on Down->Middle
        self._rearm_frames = 0

        # Manual normalized controls [-1, 1]
        self.vx_norm = 0.0
        self.vy_norm = 0.0
        self.gimbal_yaw_norm = 0.0
        self.gimbal_pitch_norm = 0.0
        self.manual_spin = False
        self.fire = False

    def stop_manual_motion(self) -> None:
        self.vx_norm = 0.0
        self.vy_norm = 0.0
        self.gimbal_yaw_norm = 0.0
        self.gimbal_pitch_norm = 0.0

    def set_mode(self, mode_key: str) -> None:
        if mode_key not in self.MODES:
            return
        self.target_mode = mode_key
        if not self._startup_done:
            return
        if mode_key == "safe":
            self.active_mode = "safe"
            self.armed = False
            self._rearm_frames = 0
            self.stop_manual_motion()
            self.manual_spin = False
            self.fire = False
        elif not self.armed or self.active_mode == "safe":
            # RcControlAdapter disarms on Left=Down and requires a neutral Down->Middle
            # edge before entering Manual/Cruise. Inject ~110 ms of neutral nav frames.
            self.stop_manual_motion()
            self.manual_spin = False
            self.fire = False
            self.active_mode = "nav"
            self._rearm_frames = 8
        else:
            self.active_mode = mode_key
            if mode_key != "manual":
                self.stop_manual_motion()

    def mode_label(self) -> str:
        if self._rearm_frames > 0:
            return f"ARMING->{self.MODES[self.target_mode][2]}"
        return self.MODES[self.active_mode][2]

    def update_startup(self, elapsed_s: float) -> None:
        # Hold neutral Safe for 2.6s while PlanarYawIntegrator & EKF complete boot calibration,
        # then pass through Middle+Middle ("nav") for 0.15s so RcControlAdapter arms on Down->Middle.
        if not self._startup_done:
            if elapsed_s >= 2.75:
                self._startup_done = True
                if self.target_mode == "safe":
                    self.armed = False
                    self.active_mode = "safe"
                else:
                    self.armed = True
                    self.active_mode = self.target_mode
            elif elapsed_s >= 2.60 and self.target_mode != "safe":
                self.active_mode = "nav"
        elif self._rearm_frames > 0:
            self._rearm_frames -= 1
            if self._rearm_frames == 0:
                self.armed = True
                self.active_mode = self.target_mode

    def encode_frame(self) -> bytes:
        s1, s2, _ = self.MODES[self.active_mode]
        if self.active_mode == "manual":
            if self.fire:
                s2 = 1  # right Up = friction + feed
            elif self.manual_spin:
                s2 = 2  # right Down = top spin

        def ch_val(norm: float) -> int:
            return max(364, min(1684, int(round(1024.0 + _clamp(norm, -1.0, 1.0) * 660.0))))

        # Channel mapping in remote.cpp / manual_command_mapper:
        # ch0 (RH): gimbal yaw, ch1 (RV): gimbal pitch, ch2 (LH): chassis vy, ch3 (LV): chassis vx
        if self.active_mode == "manual":
            ch0 = ch_val(-self.gimbal_yaw_norm)  # positive stick right -> -CCW
            ch1 = ch_val(self.gimbal_pitch_norm)
            ch2 = ch_val(-self.vy_norm)
            ch3 = ch_val(self.vx_norm)
        else:
            ch0 = ch1 = ch2 = ch3 = 1024

        wheel = 1024
        mouse_x = mouse_y = mouse_z = 0
        ml = 1 if (self.active_mode == "manual" and self.fire) else 0
        mr = 0
        kb_bits = 0
        if self.active_mode == "manual":
            if self.vx_norm > 0.1:
                kb_bits |= 1 << 0  # W
            elif self.vx_norm < -0.1:
                kb_bits |= 1 << 1  # S
            if self.vy_norm > 0.1:
                kb_bits |= 1 << 2  # A
            elif self.vy_norm < -0.1:
                kb_bits |= 1 << 3  # D

        b0 = ch0 & 0xFF
        b1 = ((ch0 >> 8) & 0x07) | ((ch1 & 0x1F) << 3)
        b2 = ((ch1 >> 5) & 0x3F) | ((ch2 & 0x03) << 6)
        b3 = (ch2 >> 2) & 0xFF
        b4 = ((ch2 >> 10) & 0x01) | ((ch3 & 0x7F) << 1)
        b5 = ((ch3 >> 7) & 0x0F) | ((s2 & 0x03) << 4) | ((s1 & 0x03) << 6)

        return struct.pack("<6BhhhBBHH", b0, b1, b2, b3, b4, b5, mouse_x, mouse_y, mouse_z, ml, mr, kb_bits, wheel)
