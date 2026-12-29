"""
Hardware-in-the-Loop (HIL) Bus & Sensor Emulator for SkyWalker Zephyr Firmware.

Emulates over UDP + PTYs so unmodified sentry_gimbal & sentry_chassis ELFs run directly:
  - DJI GM6020 / M3508 / M2006 CAN frames (feedback + command decoding)
  - DM-J4310 MIT (pitch, big_yaw) & Native Velocity (big_yaw) CAN frames + Enable/Disable state machine
  - DM-IMU CAN3 active reporter (accel, gyro, 4x14-bit quaternion)
  - Carrier & Chassis BMI088 6-axis IMU UDP streams
  - DJI DR16 18-byte remote control + keyboard/mouse frames
"""

from __future__ import annotations

from collections import deque
import heapq
import math
import socket
import struct
import time

import mujoco
import numpy as np

if __package__:
    from .realism import Backlash, FirstOrderLag, RandomWalk, RealismConfig, Stiction
else:
    from realism import Backlash, FirstOrderLag, RandomWalk, RealismConfig, Stiction


_CAN_PKT = struct.Struct("<BBBBI8sI")
TWO_PI = 2.0 * math.pi
WHEEL_GEAR_RATIO = 3591.0 / 187.0

# Calibration constants matching skywalker_code/include/robotics/vehicle/calibration.hpp
SMALL_YAW_ZERO_TICKS = 5670
SMALL_YAW_CENTER_RAD = 0.35
SMALL_YAW_DIR = 1.0
SMALL_YAW_MIN_REL = (5770 - SMALL_YAW_ZERO_TICKS) * TWO_PI / 8192 - SMALL_YAW_CENTER_RAD
SMALL_YAW_MAX_REL = (7340 - SMALL_YAW_ZERO_TICKS) * TWO_PI / 8192 - SMALL_YAW_CENTER_RAD
SMALL_YAW_USABLE_MIN_REL = SMALL_YAW_MIN_REL + 0.03 + 0.012
SMALL_YAW_USABLE_MAX_REL = SMALL_YAW_MAX_REL - 0.03 - 0.012

PITCH_HORIZ_RAD = 3.00
PITCH_DIR = -1.0

BIG_YAW_FWD_ZERO_RAD = 0.048638
BIG_YAW_DIR = -1.0
# Chassis CAN3 command ID -> mode, motor ID, feedback ID, encoder direction.
_BIG_YAW_DRIVES = {
    0x206: ("velocity", 6, 0x11, BIG_YAW_DIR),
    0x002: ("mit", 2, 0x12, 1.0),
    0x006: ("mit", 6, 0x11, BIG_YAW_DIR),
}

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


def _decode_dm_mit(data: bytes) -> tuple[float, float, float, float, float]:
    return (
        _uint_to_float((data[0] << 8) | data[1], -12.5, 12.5, 16),
        _uint_to_float((data[2] << 4) | (data[3] >> 4), -30.0, 30.0, 12),
        _uint_to_float(((data[3] & 0x0F) << 8) | data[4], 0.0, 500.0, 12),
        _uint_to_float((data[5] << 4) | (data[6] >> 4), 0.0, 5.0, 12),
        _uint_to_float(((data[6] & 0x0F) << 8) | data[7], -10.0, 10.0, 12),
    )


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


def _quat_yaw(q) -> float:
    w, x, y, z = q / np.linalg.norm(q)
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


class CanImuHwBridge:
    """Bridges MuJoCo physics state <-> Zephyr sim_can & sim_imu UDP endpoints."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        noise_enabled: bool = True,
        noise_scale: float = 1.0,
        realism: RealismConfig | None = None,
    ) -> None:
        self.model = model
        self.data = data
        self.realism = realism if (realism and realism.active()) else None
        self.noise_enabled = noise_enabled and noise_scale > 0.0
        self.noise_scale = max(0.0, float(noise_scale)) if self.noise_enabled else 0.0
        self.rng = np.random.default_rng(123)
        if self.realism is not None:
            self.realism_rng = np.random.default_rng(self.realism.seed)
        bias_rng = self.rng if self.realism is None else self.realism_rng

        # Turn-on sensor biases (small enough to pass stationary boot calibration)
        self.head_gyro_bias = bias_rng.normal(0.0, 0.004 * self.noise_scale, size=3) if self.noise_enabled else np.zeros(3)
        self.car_gyro_bias = bias_rng.normal(0.0, 0.002 * self.noise_scale, size=3) if self.noise_enabled else np.zeros(3)
        self.ch_gyro_bias = bias_rng.normal(0.0, 0.002 * self.noise_scale, size=3) if self.noise_enabled else np.zeros(3)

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

        # Big-Yaw DM-J4310 defaults to Native Velocity until a CAN3 command selects MIT.
        (self.big_yaw_mode, self.big_yaw_motor_id,
         self.big_yaw_master_id, self.big_yaw_dir) = _BIG_YAW_DRIVES[0x206]
        self.big_yaw_enabled = False
        self.big_yaw_vel_cmd_enc = 0.0
        self.big_yaw_mit = (0.0, 0.0, 0.0, 0.0, 0.0)
        self.big_yaw_pi_int = 0.0
        self.big_yaw_last_trq = 0.0
        self.big_yaw_friction_nm = 0.0
        self.big_yaw_vel_err = 0.0
        self._by_belt_active = False
        self._by_motor_pos = 0.0
        self._by_motor_vel = 0.0
        self._by_belt_torque = 0.0
        self.big_yaw_disable_count = 0

        # CAN1 rollers are direct drive. Indexer state is at the output shaft.
        self.fric_cmd_a = [0.0, 0.0]
        self.dial_cmd_a = 0.0
        self.fric_pos = [0.0, 0.0]
        self.fric_vel = [0.0, 0.0]
        self.dial_pos = 0.0
        self.dial_vel = 0.0
        self._dial_next_shot_rad = TWO_PI / 9.0
        self.shots_released = 0
        self._shots_popped = 0
        self.shooter_ready = False

        self.can_rx_count = 0
        self.can_tx_count = 0
        self._feedback_transmit = True
        self.carrier_gyro_z_rad_s = 0.0
        # Until the first successful send, initialize observations to physical
        # sensor coordinates. Thereafter hold the last transmitted wire value.
        self.head_yaw_est_rad = _quat_yaw(data.sensordata[self.s_head_quat[0]:self.s_head_quat[1]])
        self.small_yaw_enc_rel_rad = SMALL_YAW_CENTER_RAD + SMALL_YAW_DIR * float(data.qpos[self.sy_qpos])
        self.big_yaw_enc_rad = BIG_YAW_FWD_ZERO_RAD + self.big_yaw_dir * float(data.qpos[self.by_qpos])
        self._init_realism()

    def _init_realism(self) -> None:
        c = self.realism
        if c is None:
            return
        s = c.scale
        self._realism_tick = 0
        self._realism_time = 0.0
        self._realism_imu_time = 0.0
        self._head_yaw_drift_angle = 0.0
        self._head_yaw_drift_wander = 0.0
        self._can_cmd_q = []  # heap: due 1 kHz tick, receive order, decoded packet
        self._sy_cmd_q = deque()  # replace legacy fixed delay with scheduled CAN packets
        self._by_cmd_q = deque()
        self._can_due_by_bus = {}
        self._can_order = 0
        self._by_fb_q = deque()
        self._by_zero_error = float(self.realism_rng.normal(0, c.big_yaw.encoder_zero_err_rad * s))
        self._by_belt_active = c.big_yaw.belt_stiffness_nm_per_rad > 0.0
        if self._by_belt_active and c.big_yaw.motor_inertia_kg_m2 <= 0.0:
            raise ValueError("big_yaw.motor_inertia_kg_m2 must be positive with the belt model enabled")
        self._by_lag = FirstOrderLag(c.big_yaw.torque_tau_ms * s / 1000)
        self._by_vel_fb_filter = FirstOrderLag(c.big_yaw.vel_fb_tau_ms / 1000.0)
        self.reset_realism_states()
        self._sy_lag = FirstOrderLag(c.small_yaw.torque_tau_ms * s / 1000)
        self._by_friction = Stiction(c.big_yaw.coulomb_nm * s, c.big_yaw.stiction_nm * s,
                                     c.big_yaw.stribeck_vel_rad_s)
        self._by_motor_friction = Stiction(c.big_yaw.motor_coulomb_nm * s, c.big_yaw.motor_stiction_nm * s)
        self._sy_friction = Stiction(c.small_yaw.coulomb_nm * s, c.small_yaw.stiction_nm * s)
        self._steer_friction = Stiction(c.chassis.steer_coulomb_nm * s, c.chassis.steer_coulomb_nm * s)
        self._sy_encoder_play = Backlash(c.small_yaw.backlash_rad * s)
        self._steer_encoder_play = [Backlash(c.chassis.steer_backlash_rad * s) for _ in range(4)]
        self._sy_gear = float(self.model.actuator_gear[self.act_sy, 0])
        self._transmissions = {}
        transmissions = [
            ("by", self.by_qvel, c.big_yaw.backlash_rad * s),
            ("sy", self.sy_qvel, c.small_yaw.backlash_rad * s),
            *((f"steer{i}", dof, c.chassis.steer_backlash_rad * s) for i, dof in enumerate(self.steer_qvel)),
        ]
        self._realism_dofs = [self.by_qvel, self.sy_qvel, *self.steer_qvel, *self.drive_qvel]
        self._motor_cmd_queues = [self._sy_cmd_q, self._by_cmd_q]
        if c.pitch is not None:
            self._pitch_cmd_q = deque()
            self._motor_cmd_queues.append(self._pitch_cmd_q)
            self._pitch_fb_q = deque()
            self._pitch_zero_error = float(self.realism_rng.normal(0, c.pitch.encoder_zero_err_rad * s))
            self._pitch_fb = self._read_realism_pitch_feedback()
            self._pitch_lag = FirstOrderLag(c.pitch.torque_tau_ms * s / 1000)
            self._pitch_friction = Stiction(c.pitch.coulomb_nm * s, c.pitch.stiction_nm * s)
            transmissions.append(("pitch", self.p_qvel, c.pitch.backlash_rad * s))
            self._realism_dofs.append(self.p_qvel)
        for name, dof, half_play in transmissions:
            play = Backlash(half_play)
            play.transmit(0.0)
            self._transmissions[name] = {
                "play": play, "speed": 0.0, "dof": dof,
                "inertia": max(1e-4, float(self.model.dof_armature[dof])),
            }

        # All new sensor randomness shares the independently seeded generator.
        self._imu_states = {}
        for name, cfg in (("head", c.head_imu), ("carrier", c.carrier_imu or c.body_imu),
                          ("chassis", c.chassis_imu or c.body_imu)):
            rot = self.realism_rng.normal(0, cfg.gyro_misalign_mrad * s / 1000, size=3)
            angle = float(np.linalg.norm(rot))
            skew = np.array([[0, -rot[2], rot[1]], [rot[2], 0, -rot[0]], [-rot[1], rot[0], 0]])
            rotation = np.eye(3)
            if angle > 0:
                rotation += math.sin(angle) / angle * skew + (1 - math.cos(angle)) / angle**2 * (skew @ skew)
            self._imu_states[name] = {
                "config": cfg, "rot_vec": rot, "rotation": rotation.T,
                "gain": 1 + self.realism_rng.normal(0, cfg.gyro_scale_err * s, size=3),
                "gyro_rw": RandomWalk(self.realism_rng, np.full(3, cfg.gyro_bias_rw_rad_s_sqrt_s * s)),
                "accel_rw": RandomWalk(self.realism_rng, np.full(3, cfg.accel_bias_rw_m_s2_sqrt_s * s)),
                "instability": self.realism_rng.normal(0, cfg.gyro_bias_instability_rad_s * s, size=3),
            }
        self.head_gyro_bias *= s * c.head_imu.gyro_turn_on_bias_scale
        self.car_gyro_bias *= s * (c.carrier_imu or c.body_imu).gyro_turn_on_bias_scale
        self.ch_gyro_bias *= s * (c.chassis_imu or c.body_imu).gyro_turn_on_bias_scale
        if c.pitch is None:
            self._pitch_backlash_half *= s
            self._cmd_delay_ticks = int(math.ceil(self._cmd_delay_ticks * s))
            self._pitch_mit_q = deque(
                [(0.0, 0.0, 0.0, 0.0, 0.0)] * self._cmd_delay_ticks,
                maxlen=max(1, self._cmd_delay_ticks),
            )
        self._head_imu_q = deque()  # time-stamped samples, including during acquisition jitter
        self._head_imu_last = None
        self._realism_head_send = False

        # Model mutation is construction-only, strictly inside the active branch.
        tilt = math.radians(c.chassis.floor_tilt_deg * s)
        self.model.opt.gravity[:] = (9.81 * math.sin(tilt), 0.0, -9.81 * math.cos(tilt))
        for act in self.act_drive:
            jid = int(self.model.actuator_trnid[act, 0])
            bid = int(self.model.jnt_bodyid[jid])
            geoms = [g for g in range(self.model.ngeom)
                     if int(self.model.geom_bodyid[g]) == bid
                     and (self.model.geom_contype[g] or self.model.geom_conaffinity[g])]
            # Contact tire geoms are unnamed; the named Tire is visual-only.
            factor = max(1e-6, 1 + self.realism_rng.uniform(-1, 1) * c.chassis.wheel_friction_scale * s)
            for gid in geoms:
                self.model.geom_friction[gid] *= factor

    def _realism_drop(self, probability: float) -> bool:
        if self.realism is None:
            return False
        p = min(1.0, probability * self.realism.scale)
        return p > 0 and self.realism_rng.random() < p

    def _realism_quantize(self, value, lsb):
        if self.realism is None or lsb <= 0:
            return value
        step = lsb / max(self.realism.scale, 1e-6)
        if isinstance(value, (int, float)):
            return round(value / step) * step
        return np.round(value / step) * step

    def _encoder_zero_drift(self, cfg) -> float:
        # Signed rate integrated to angle; delay gates only the acceleration.
        # Rates/accelerations multiply by scale; delays deliberately do not.
        t = self._realism_time
        warm_t = max(0.0, t - cfg.encoder_zero_drift_ramp_delay_s)
        return self.realism.scale * (cfg.encoder_zero_drift_rad_s * t
                                    + 0.5 * cfg.encoder_zero_drift_ramp_rad_s2 * warm_t**2)

    def _poll_realism_can_commands(self) -> None:
        c = self.realism
        if c is None:
            return
        for _ in range(128):
            try:
                pkt, _ = self.sock.recvfrom(64)
            except (BlockingIOError, OSError):
                break
            if len(pkt) != _CAN_PKT.size:
                continue
            board_id, bus_id, dlc, _flags, can_id, raw, _seq = _CAN_PKT.unpack(pkt)
            self.can_rx_count += 1
            if dlc > 8:
                continue
            data = raw[:dlc]
            is_sy = (board_id, bus_id, can_id) == (0, 1, 0x2FE)
            is_by = (board_id, bus_id) == (1, 3) and can_id in _BIG_YAW_DRIVES
            is_pitch = (board_id, bus_id, can_id) == (0, 2, 0x001)
            cfg = c.small_yaw if is_sy else c.big_yaw
            if is_pitch and c.pitch is not None:
                cfg = c.pitch
            state_frame = dlc == 8 and data[:7] == b"\xff" * 7 and data[7] in (0xFC, 0xFD, 0xFB)
            if not state_frame and self._realism_drop(cfg.drop_prob):
                continue
            jitter = self.realism_rng.uniform(0, cfg.cmd_jitter_ms * c.scale)
            delay_ticks = int(math.ceil(cfg.cmd_delay_ms * c.scale + jitter))
            # FIFO per bus prevents jitter from reordering enable/disable commands.
            key = (board_id, bus_id)
            due = max(self._realism_tick + delay_ticks, self._can_due_by_bus.get(key, 0))
            self._can_due_by_bus[key] = due
            self._can_order += 1
            entry = (due, self._can_order, (board_id, bus_id, dlc, can_id, data))
            if is_sy:
                self._sy_cmd_q.append(entry)
            elif is_by:
                self._by_cmd_q.append(entry)
            elif is_pitch and c.pitch is not None:
                self._pitch_cmd_q.append(entry)
            else:
                heapq.heappush(self._can_cmd_q, entry)
        ready = []
        while self._can_cmd_q and self._can_cmd_q[0][0] <= self._realism_tick:
            ready.append(heapq.heappop(self._can_cmd_q))
        for queue in self._motor_cmd_queues:
            while queue and queue[0][0] <= self._realism_tick:
                ready.append(queue.popleft())
        for _, _, decoded in sorted(ready):
            self._decode_can_command(*decoded)

    def reset_realism_states(self) -> None:
        """Align the rotor with the load and discard pre-reset encoder samples."""
        self._by_motor_pos = float(self.data.qpos[self.by_qpos])
        self._by_motor_vel = float(self.data.qvel[self.by_qvel])
        self._by_belt_torque = 0.0
        self.big_yaw_pi_int = 0.0
        self.big_yaw_friction_nm = 0.0
        self.big_yaw_vel_err = 0.0
        self.big_yaw_vel_cmd_enc = 0.0
        self.big_yaw_enabled = False
        self.big_yaw_last_trq = 0.0
        self.big_yaw_disable_count = 0
        self.big_yaw_mit = (0.0, 0.0, 0.0, 0.0, 0.0)
        if self.realism is not None:
            self._by_lag.value = 0.0
            self._by_vel_fb_filter.value = 0.0
            self._by_fb_q.clear()
            self._by_cmd_q.clear()
            if hasattr(self, "_transmissions") and "by" in self._transmissions:
                self._transmissions["by"]._initialized = False
            self._by_fb = self._read_realism_big_yaw_feedback()

    @property
    def big_yaw_motor_pos(self) -> float:
        return self._by_motor_pos if self._by_belt_active else float(self.data.qpos[self.by_qpos])

    @property
    def big_yaw_motor_vel(self) -> float:
        return self._by_motor_vel if self._by_belt_active else float(self.data.qvel[self.by_qvel])

    @property
    def big_yaw_belt_torque(self) -> float:
        return self._by_belt_torque if self._by_belt_active else float(self.data.ctrl[self.act_by])

    @property
    def big_yaw_belt_slip(self) -> float:
        return self.big_yaw_motor_pos - float(self.data.qpos[self.by_qpos])

    def _read_realism_big_yaw_feedback(self):
        c = self.realism
        if c is None:
            return None
        cfg, s = c.big_yaw, c.scale
        pos = BIG_YAW_FWD_ZERO_RAD + self.big_yaw_dir * self.big_yaw_motor_pos + self._by_zero_error
        vel = self.big_yaw_dir * self.big_yaw_motor_vel
        pos += float(self.realism_rng.normal(0, cfg.fb_pos_noise_rad * s))
        vel += float(self.realism_rng.normal(0, cfg.fb_vel_noise_rad_s * s))
        return (float(self._realism_quantize(pos, cfg.fb_pos_lsb_rad)),
                float(self._realism_quantize(vel, cfg.fb_vel_lsb_rad_s)))

    def _read_realism_pitch_feedback(self) -> tuple[float, float]:
        cfg, s = self.realism.pitch, self.realism.scale
        pos = PITCH_HORIZ_RAD + PITCH_DIR * float(self.data.qpos[self.p_qpos]) + self._pitch_zero_error
        vel = PITCH_DIR * float(self.data.qvel[self.p_qvel])
        pos += float(self.realism_rng.normal(0, cfg.fb_pos_noise_rad * s))
        vel += float(self.realism_rng.normal(0, cfg.fb_vel_noise_rad_s * s))
        return (float(self._realism_quantize(pos, cfg.fb_pos_lsb_rad)),
                float(self._realism_quantize(vel, cfg.fb_vel_lsb_rad_s)))

    def _prepare_realism_step(self, dt_s: float) -> None:
        c = self.realism
        if c is None:
            return
        self._realism_tick += 1
        self._realism_time += dt_s
        # Reset every owned DOF each step; preserve freejoint/external force slots.
        self.data.qfrc_applied[self._realism_dofs] = 0.0
        due = self._realism_time + c.big_yaw.fb_delay_ms * c.scale / 1000
        self._by_fb_q.append((due, self._read_realism_big_yaw_feedback()))
        while self._by_fb_q and self._by_fb_q[0][0] <= self._realism_time + 1e-12:
            _, self._by_fb = self._by_fb_q.popleft()
        if c.pitch is not None:
            due = self._realism_time + c.pitch.fb_delay_ms * c.scale / 1000
            self._pitch_fb_q.append((due, self._read_realism_pitch_feedback()))
            while self._pitch_fb_q and self._pitch_fb_q[0][0] <= self._realism_time + 1e-12:
                _, self._pitch_fb = self._pitch_fb_q.popleft()

    def _transmit_realism_torque(self, name, demand, dt_s):
        if self.realism is None:
            return demand
        state = self._transmissions[name]
        play = state["play"]
        if play.half_play_rad == 0:
            return demand
        if demand == 0:
            state["speed"] = 0.0
            return 0.0
        # Reduced motor-side inertia takes up angular play before the load sees
        # torque. Contact dissipates take-up velocity; no joint state is edited.
        state["speed"] += demand * dt_s / state["inertia"]
        old_output = play.output
        output = play.transmit(play.input + state["speed"] * dt_s)
        if output != old_output:
            state["speed"] = 0.0
            # Only the flank in the direction of demand can transmit that torque.
            return demand if (output - old_output) * demand > 0 else 0.0
        return 0.0

    def _apply_realism_joint(self, name, demand, velocity, dt_s, friction, viscous=0.0):
        if self.realism is None:
            return
        transmitted = self._transmit_realism_torque(name, demand, dt_s)
        resistance, _stuck = friction.resist(transmitted, velocity)
        dof = self._transmissions[name]["dof"]
        # ctrl supplies motor-side torque; cancel its unloaded portion and add
        # signed passive resistance once, rather than accumulating across steps.
        self.data.qfrc_applied[dof] = transmitted - demand - resistance - viscous * velocity

    def _apply_realism_chassis(self, dt_s):
        c = self.realism
        if c is None:
            return
        for i in range(4):
            velocity = float(self.data.qvel[self.steer_qvel[i]])
            demand = float(self.data.ctrl[self.act_steer[i]] * self.model.actuator_gear[self.act_steer[i], 0])
            self._apply_realism_joint(f"steer{i}", demand, velocity, dt_s, self._steer_friction)
            qd = float(self.data.qvel[self.drive_qvel[i]])
            self.data.qfrc_applied[self.drive_qvel[i]] = -_clamp(qd / 0.01, -1, 1) * c.chassis.rolling_resistance_nm * c.scale

    def _apply_realism_small_yaw(self, dt_s):
        c = self.realism
        if c is None:
            return
        cfg, s = c.small_yaw, c.scale
        current = float(self._realism_quantize(self.small_yaw_cmd_a, cfg.current_lsb_a))
        if abs(current) < cfg.current_deadband_a * s:
            current = 0.0
        elif self.noise_enabled and abs(current) > 1e-4:
            current += float(self.realism_rng.normal(0, 0.02 * self.noise_scale * s))
        current = _clamp(current, -3.0, 3.0)
        torque = self._sy_lag.step(SMALL_YAW_DIR * current * self._sy_gear, dt_s)
        theta = float(self.data.qpos[self.sy_qpos])
        torque += 3 * abs(self._sy_gear) * cfg.cogging_frac * s * math.sin(cfg.cogging_cycles_per_rev * theta)
        torque = _clamp(torque, -3 * abs(self._sy_gear), 3 * abs(self._sy_gear))
        self.data.ctrl[self.act_sy] = torque / self._sy_gear
        self._apply_realism_joint("sy", torque, float(self.data.qvel[self.sy_qvel]), dt_s,
                                  self._sy_friction, cfg.viscous_nm_per_rad_s * s)

    def _apply_realism_pitch(self, dt_s: float) -> None:
        cfg, s = self.realism.pitch, self.realism.scale
        qd_p = float(self.data.qvel[self.p_qvel])
        if self.pitch_enabled:
            q_p = float(self.data.qpos[self.p_qpos])
            enc_p, enc_vp = self._pitch_fb
            p_des, v_des, kp, kd, t_ff = self.pitch_mit
            target = _clamp(kp * (p_des - enc_p) + kd * (v_des - enc_vp) + t_ff, -10.0, 10.0)
            torque = self._pitch_lag.step(target, dt_s)
            torque += float(self.realism_rng.normal(0, abs(torque) * cfg.torque_ripple_frac * s))
            torque += cfg.cogging_nm * s * math.sin(cfg.cogging_cycles_per_rev * q_p)
            torque = _clamp(float(self._realism_quantize(torque, cfg.torque_quant_nm)), -10.0, 10.0)
        else:
            self._pitch_lag.value = 0.0
            torque = 0.0
        self.pitch_last_trq = torque
        demand = PITCH_DIR * torque
        self.data.ctrl[self.act_p] = demand
        self._apply_realism_joint("pitch", demand, qd_p, dt_s, self._pitch_friction,
                                  cfg.viscous_nm_per_rad_s * s)

    def _big_yaw_mit_target(self, enc_p, enc_vp, torque_limit):
        p_des, v_des, kp, kd, t_ff = self.big_yaw_mit
        self.big_yaw_pi_int = 0.0
        pos_err = ((p_des - enc_p + 12.5) % 25.0) - 12.5
        self.big_yaw_vel_err = v_des - enc_vp
        return _clamp(kp * pos_err + kd * self.big_yaw_vel_err + t_ff,
                      -torque_limit, torque_limit)

    def _big_yaw_velocity_target(self, vel_fb, dt_s, kp, ki, int_lim, torque_limit):
        err = self.big_yaw_vel_cmd_enc - vel_fb
        self.big_yaw_vel_err = err
        cand_int = _clamp(self.big_yaw_pi_int + ki * err * dt_s, -int_lim, int_lim)
        trq_raw = kp * err + cand_int
        if (abs(trq_raw) <= torque_limit or self.big_yaw_pi_int * err < 0.0
                or (trq_raw > torque_limit and err < 0)
                or (trq_raw < -torque_limit and err > 0)):
            self.big_yaw_pi_int = cand_int
        return _clamp(kp * err + self.big_yaw_pi_int, -torque_limit, torque_limit)

    def _apply_realism_big_yaw(self, dt_s):
        c = self.realism
        if c is None:
            return
        cfg, s = c.big_yaw, c.scale
        torque_limit = max(0.0, cfg.torque_limit_nm)
        if self.big_yaw_enabled:
            if self.big_yaw_mode == "mit":
                enc_p, enc_vp = self._by_fb
                target = self._big_yaw_mit_target(enc_p, enc_vp, torque_limit)
            else:
                vel_fb = self._by_vel_fb_filter.step(self._by_fb[1], dt_s)
                int_lim = max(0.0, cfg.vel_int_limit_nm)
                target = self._big_yaw_velocity_target(vel_fb, dt_s, cfg.vel_kp, cfg.vel_ki,
                                                        int_lim, torque_limit)
            torque = self._by_lag.step(target, dt_s)
            torque += float(self.realism_rng.normal(0, abs(torque) * cfg.torque_ripple_frac * s))
            torque = _clamp(float(self._realism_quantize(torque, cfg.torque_quant_nm)),
                            -torque_limit, torque_limit)
        else:
            self.big_yaw_pi_int = 0.0
            self._by_lag.value = 0.0
            self._by_vel_fb_filter.value = 0.0
            self.big_yaw_vel_err = 0.0
            torque = 0.0
        self.big_yaw_last_trq = torque
        demand = self.big_yaw_dir * torque
        self.data.ctrl[self.act_by] = demand
        q_load = float(self.data.qpos[self.by_qpos])
        w_load = float(self.data.qvel[self.by_qvel])
        load_friction = self._by_friction
        if cfg.friction_ripple_nm > 0.0:
            ripple = cfg.friction_ripple_nm * s * math.sin(cfg.friction_ripple_cycles_per_rev * q_load)
            load_friction = Stiction(cfg.coulomb_nm * s + ripple, cfg.stiction_nm * s + ripple,
                                     cfg.stribeck_vel_rad_s)

        tau_assist = 0.0
        if cfg.assist_torque_nm > 0.0 and self.big_yaw_enabled:
            if abs(w_load) > 0.02:
                assist_dir = math.copysign(1.0, w_load)
            else:
                if self.big_yaw_mode == "velocity":
                    cmd = self.big_yaw_vel_cmd_enc
                else:
                    cmd = self.big_yaw_mit[1] if abs(self.big_yaw_mit[1]) > 0.05 else self.big_yaw_mit[4]
                assist_dir = math.copysign(1.0, self.big_yaw_dir * cmd) if abs(cmd) > 0.05 else 0.0
            tau_assist = assist_dir * cfg.assist_torque_nm * s

        if self._by_belt_active:
            load_torque = self._step_big_yaw_belt(cfg, s, demand, q_load, w_load, dt_s)
        else:
            load_torque = self._transmit_realism_torque("by", demand, dt_s)
        resistance, _ = load_friction.resist(load_torque + tau_assist, w_load)
        self.big_yaw_friction_nm = resistance + cfg.viscous_nm_per_rad_s * s * w_load
        # ctrl already supplies demand. Apply only the transmission correction and load forces.
        self.data.qfrc_applied[self.by_qvel] = load_torque - demand + tau_assist - self.big_yaw_friction_nm

    def _step_big_yaw_belt(self, cfg, s, demand, q_load, w_load, dt_s):
        half_play = cfg.belt_backlash_rad * s
        k_belt = cfg.belt_stiffness_nm_per_rad
        c_belt = cfg.belt_damping_nm_s_per_rad
        j_motor = max(1e-4, cfg.motor_inertia_kg_m2)
        b_motor = cfg.motor_viscous_nm_per_rad_s
        omega_max = max(math.sqrt(max(0.0, k_belt) / j_motor), max(0.0, c_belt) / j_motor)
        n_sub = max(10, int(math.ceil(dt_s * omega_max / 0.25))) if omega_max > 0.0 else 10
        h = dt_s / n_sub
        motor_friction = cfg.motor_coulomb_nm > 0.0 or cfg.motor_stiction_nm > 0.0
        theta_m, omega_m = self._by_motor_pos, self._by_motor_vel
        tau_sum = 0.0
        for step_i in range(n_sub):
            q_load_sub = q_load + w_load * ((step_i + 0.5) * h)
            dtheta = theta_m - q_load_sub
            domega = omega_m - w_load
            # Only the taut side can carry tension, even during rapid unloading.
            if dtheta > half_play:
                tau_b = max(0.0, k_belt * (dtheta - half_play) + c_belt * domega)
            elif dtheta < -half_play:
                tau_b = min(0.0, k_belt * (dtheta + half_play) + c_belt * domega)
            else:
                tau_b = 0.0
            net = demand - tau_b - b_motor * omega_m
            stuck = False
            if motor_friction:
                resistance, stuck = self._by_motor_friction.resist(net, omega_m)
                net -= resistance
            omega_m = 0.0 if stuck else _clamp(omega_m + (net / j_motor) * h, -60.0, 60.0)
            theta_m += omega_m * h
            tau_sum += tau_b

        avg_tau_b = tau_sum / n_sub
        self._by_motor_pos, self._by_motor_vel, self._by_belt_torque = theta_m, omega_m, avg_tau_b
        return avg_tau_b

    def _realism_imu_sample(self, name, gyro, accel):
        c = self.realism
        if c is None:
            return gyro, accel, True
        state = self._imu_states[name]
        cfg, dt = state["config"], 0.002
        decay = math.exp(-dt / 30.0)
        state["instability"] = (decay * state["instability"] + self.realism_rng.normal(
            0, cfg.gyro_bias_instability_rad_s * c.scale * math.sqrt(1 - decay**2), size=3))
        gyro = state["rotation"] @ (gyro * state["gain"])
        gyro += state["gyro_rw"].step(dt) + state["instability"]
        if cfg.gyro_z_bias_rad_s or cfg.gyro_z_bias_ramp_rad_s2:
            # Inject raw sensor-local z bias after mounting errors, before wire
            # quantization. Constant bias can be removed by firmware boot calibration.
            warm_t = max(0.0, self._realism_imu_time - cfg.gyro_z_bias_ramp_delay_s)
            ramp = cfg.gyro_z_bias_ramp_rad_s2 * warm_t
            if cfg.gyro_z_bias_ramp_max_rad_s > 0.0:
                ramp = _clamp(ramp, -cfg.gyro_z_bias_ramp_max_rad_s, cfg.gyro_z_bias_ramp_max_rad_s)
            gyro[2] += c.scale * (cfg.gyro_z_bias_rad_s + ramp)
        accel = state["rotation"] @ accel + state["accel_rw"].step(dt)
        # Bias states advance every publish tick, even if acquisition is missed.
        valid = not self._realism_drop(cfg.sample_jitter_ms / 2.0)
        if valid:
            valid = not self._realism_drop(cfg.drop_prob)
        return gyro, accel, valid

    def _realism_head_imu(self, quat, gyro, accel):
        c = self.realism
        if c is None:
            return quat, gyro, accel
        self._realism_imu_time += 0.002
        gyro, accel, valid = self._realism_imu_sample("head", gyro, accel)
        quat = _perturb_quat(quat, self._imu_states["head"]["rot_vec"])
        cfg = c.head_imu
        if (cfg.yaw_estimate_drift_rad_s or cfg.yaw_estimate_drift_accel_rad_s2
                or cfg.yaw_estimate_drift_wander_rad_s):
            if cfg.yaw_estimate_drift_wander_rad_s:
                decay = math.exp(-0.002 / 60.0)
                self._head_yaw_drift_wander = (
                    decay * self._head_yaw_drift_wander + self.realism_rng.normal(
                        0, abs(cfg.yaw_estimate_drift_wander_rad_s) * c.scale * math.sqrt(1 - decay**2)))
            drift = c.scale * (cfg.yaw_estimate_drift_rad_s
                               + cfg.yaw_estimate_drift_accel_rad_s2 * self._realism_imu_time)
            drift += self._head_yaw_drift_wander
        else:
            # Compatibility alias: no extra random draw with all new fields zero.
            drift = c.head_yaw_drift_rad_s * c.scale
        if drift != 0.0 or self._head_yaw_drift_angle != 0.0:
            # AHRS heading drift must agree with angular velocity. Rotate the
            # attitude about world vertical, adding that same rate in local axes.
            # Existing gyro-only bias/RW is intentionally a separate uncertainty.
            self._head_yaw_drift_angle += drift * 0.002
            w, x, y, z = quat
            # World-yaw rotation leaves world-z expressed in head axes unchanged,
            # so this is also its projection after the quaternion rotation below.
            gyro += drift * np.array([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])
            cs = math.cos(self._head_yaw_drift_angle / 2)
            sn = math.sin(self._head_yaw_drift_angle / 2)
            quat = np.array([cs*w-sn*z, cs*x-sn*y, cs*y+sn*x, cs*z+sn*w])
        if self.noise_enabled:
            vib = 0.004 * (abs(self.pitch_last_trq) + abs(self.small_yaw_cmd_a))
            gyro += self.head_gyro_bias + self.realism_rng.normal(0, (0.012 + vib) * self.noise_scale * c.scale, size=3)
            accel += self.realism_rng.normal(0, (0.15 + 0.08 * abs(self.pitch_last_trq)) * self.noise_scale * c.scale, size=3)
            quat = _perturb_quat(quat, self.realism_rng.normal(0, 0.0012 * self.noise_scale * c.scale, size=3))
        if cfg.gyro_hf_noise_rad_s > 0 or cfg.gyro_vib_torque_gain > 0:
            effort = abs(self.pitch_last_trq) + abs(self.small_yaw_cmd_a) + 0.3 * abs(self.big_yaw_last_trq)
            sigma = (cfg.gyro_hf_noise_rad_s + cfg.gyro_vib_torque_gain * effort) * c.scale
            gyro += self.realism_rng.normal(0, sigma, size=3)
        if cfg.quat_noise_rad > 0:
            quat = _perturb_quat(quat, self.realism_rng.normal(0, cfg.quat_noise_rad * c.scale, size=3))
        gyro = self._realism_quantize(gyro, cfg.gyro_lsb_rad_s)
        if valid:
            self._head_imu_q.append((self._realism_imu_time + 0.004 * c.scale, (quat, gyro, accel)))
        fresh = False
        while self._head_imu_q and self._head_imu_q[0][0] <= self._realism_imu_time + 1e-12:
            _, self._head_imu_last = self._head_imu_q.popleft()
            fresh = True
        self._realism_head_send = fresh and self._head_imu_last is not None
        return self._head_imu_last if self._head_imu_last is not None else (quat, gyro, accel)

    def _sensor_slice_idx(self, name: str) -> tuple[int, int]:
        sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, name)
        adr = int(self.model.sensor_adr[sid])
        dim = int(self.model.sensor_dim[sid])
        return adr, adr + dim

    def _send_can(self, dst_port: int, board_id: int, bus_id: int, can_id: int, payload: bytes) -> bool:
        if self.realism is not None:
            cfg = None
            if (board_id, bus_id, can_id) == (0, 1, 0x20B):
                cfg = self.realism.small_yaw
            elif (board_id, bus_id) == (1, 3) and can_id in (0x011, 0x012):
                cfg = self.realism.big_yaw
            elif (board_id, bus_id, can_id) == (0, 2, 0x000):
                cfg = self.realism.pitch
            if cfg is not None and self._realism_drop(cfg.drop_prob):
                return False
        if not self._feedback_transmit:
            return False
        self.tx_seq += 1
        pkt = _CAN_PKT.pack(board_id, bus_id, len(payload), 0, can_id, payload.ljust(8, b"\x00"), self.tx_seq)
        try:
            self.sock.sendto(pkt, ("127.0.0.1", dst_port))
            self.can_tx_count += 1
            return True
        except OSError:
            return False

    def poll_can_commands(self) -> None:
        if self.realism is not None:
            self._poll_realism_can_commands()
            return
        for _ in range(128):
            try:
                pkt, _ = self.sock.recvfrom(64)
            except BlockingIOError:
                break
            except OSError:
                break
            if len(pkt) != _CAN_PKT.size:
                continue
            board_id, bus_id, dlc, _flags, can_id, raw, _seq = _CAN_PKT.unpack(pkt)
            data = raw[:dlc]
            self.can_rx_count += 1

            self._decode_can_command(board_id, bus_id, dlc, can_id, data)

    def _decode_can_command(self, board_id, bus_id, dlc, can_id, data) -> None:
        # Board 0 = sentry_gimbal
        if board_id == 0:
            if bus_id == 1 and can_id == 0x2FE and dlc == 8:
                # GM6020 ID 7 is slot 2 (bytes 4..6)
                cur_raw = struct.unpack_from(">h", data, 4)[0]
                self.small_yaw_cmd_a = _clamp(cur_raw * 3.0 / 16384.0, -3.0, 3.0)
            elif bus_id == 1 and can_id == 0x200 and dlc == 8:
                left, right, _, dial = struct.unpack(">4h", data)
                self.fric_cmd_a[0] = _clamp(left * 20.0 / 16384.0, -20.0, 20.0)
                self.fric_cmd_a[1] = _clamp(right * 20.0 / 16384.0, -20.0, 20.0)
                self.dial_cmd_a = _clamp(dial * 10.0 / 10000.0, -10.0, 10.0)
            elif bus_id == 2 and can_id == 0x001 and dlc == 8:
                if data[:7] == b"\xff" * 7:
                    cmd = data[7]
                    if cmd == 0xFC:
                        self.pitch_enabled = True
                    elif cmd in (0xFD, 0xFB):
                        self.pitch_enabled = False
                else:
                    self.pitch_mit = _decode_dm_mit(data)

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
            elif bus_id == 3 and can_id in _BIG_YAW_DRIVES:
                mode, motor_id, master_id, direction = _BIG_YAW_DRIVES[can_id]
                if dlc < 4 or (mode == "mit" and dlc != 8):
                    return
                old_dir = self.big_yaw_dir
                if mode != self.big_yaw_mode:
                    self.big_yaw_pi_int = 0.0
                    self.big_yaw_vel_cmd_enc = 0.0
                    if self.realism is not None:
                        self._by_vel_fb_filter.value = self._by_fb[1] if self._by_fb is not None else 0.0
                self.big_yaw_mode = mode
                self.big_yaw_motor_id = motor_id
                self.big_yaw_master_id = master_id
                self.big_yaw_dir = direction
                if direction != old_dir and self.realism is not None:
                    # Delayed samples still have the old encoder sign.
                    self._by_fb_q.clear()
                    self._by_lag.value = -self._by_lag.value
                    self._by_fb = self._read_realism_big_yaw_feedback()

                special = dlc == 8 and data[:7] == b"\xff" * 7
                if special and data[7] in (0xFC, 0xFD, 0xFB):
                    enable = data[7] == 0xFC
                    if self.big_yaw_enabled and not enable:
                        self.big_yaw_disable_count += 1
                    self.big_yaw_enabled = enable
                    if mode == "mit" or not enable:
                        self.big_yaw_mit = (0.0, 0.0, 0.0, 0.0, 0.0)
                        self.big_yaw_pi_int = 0.0
                    if not enable:
                        self.big_yaw_vel_cmd_enc = 0.0
                elif mode == "mit":
                    self.big_yaw_mit = _decode_dm_mit(data)
                elif not special and dlc >= 4:
                    val = struct.unpack_from("<f", data, 0)[0]
                    if math.isfinite(val):
                        self.big_yaw_vel_cmd_enc = _clamp(val, -30.0, 30.0)

    def _step_shooter_motors(self, dt_s: float) -> None:
        for i in (0, 1):
            alpha = (0.12 * self.fric_cmd_a[i] - 0.00018 * self.fric_vel[i]) / 0.00006
            self.fric_vel[i] = _clamp(self.fric_vel[i] + alpha * dt_s, -2000.0, 2000.0)
            self.fric_pos[i] += self.fric_vel[i] * dt_s

        alpha_d = (0.55 * self.dial_cmd_a - 0.08 * self.dial_vel) / 0.004
        self.dial_vel = _clamp(self.dial_vel + alpha_d * dt_s, -30.0, 30.0)
        self.dial_pos += self.dial_vel * dt_s
        self.shooter_ready = abs(self.fric_vel[0]) >= 400.0 and abs(self.fric_vel[1]) >= 400.0
        # Consume each forward tooth crossing even when the rollers are below speed.
        while self.dial_pos >= self._dial_next_shot_rad:
            self._dial_next_shot_rad += TWO_PI / 9.0
            if self.shooter_ready:
                self.shots_released += 1

    def pop_released_shots(self) -> int:
        count = self.shots_released - self._shots_popped
        self._shots_popped = self.shots_released
        return count

    def _apply_legacy_pitch(self, dt_s: float, rng, noise_scale: float) -> None:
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
                enc_vp += float(rng.normal(0.0, 0.04 * noise_scale))
            p_des, v_des, kp, kd, t_ff = pitch_mit_eff
            trq_motor = _clamp(kp * (p_des - enc_p) + kd * (v_des - enc_vp) + t_ff, -10.0, 10.0)
            if self.noise_enabled:
                trq_motor = _clamp(trq_motor + float(rng.normal(0.0, 0.025 * noise_scale)), -10.0, 10.0)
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

    def apply_controls(self, dt_s: float) -> None:
        self._step_shooter_motors(dt_s)
        rng = self.rng if self.realism is None else self.realism_rng
        noise_scale = self.noise_scale if self.realism is None else self.noise_scale * self.realism.scale
        if self.realism is not None:
            self._prepare_realism_step(dt_s)
        # 1. Swerve Steer & Drive
        for i in range(4):
            self.data.ctrl[self.act_steer[i]] = STEER_DIRS[i] * self.steer_cmd_a[i]
            self.data.ctrl[self.act_drive[i]] = WHEEL_DIRS[i] * self.drive_cmd_a[i]

        # 2. Small Yaw (with optional CAN command delay + current ripple)
        if self.realism is not None:
            self._apply_realism_chassis(dt_s)
            self._apply_realism_small_yaw(dt_s)
        else:
            if self._cmd_delay_ticks > 0:
                self._sy_cmd_q.append(self.small_yaw_cmd_a)
                sy_cmd = self._sy_cmd_q.popleft()
            else:
                sy_cmd = self.small_yaw_cmd_a
            if self.noise_enabled and abs(sy_cmd) > 1e-4:
                sy_cmd = _clamp(sy_cmd + float(rng.normal(0.0, 0.02 * noise_scale)), -3.0, 3.0)
            self.data.ctrl[self.act_sy] = SMALL_YAW_DIR * sy_cmd

        # 3. Scheduled pitch commands have already passed through the CAN delay.
        if self.realism is not None and self.realism.pitch is not None:
            self._apply_realism_pitch(dt_s)
        else:
            self._apply_legacy_pitch(dt_s, rng, noise_scale)

        # 4. Big Yaw DM-J4310
        if self.realism is not None:
            self._apply_realism_big_yaw(dt_s)
            return
        if self.big_yaw_enabled:
            enc_vby = self.big_yaw_dir * float(self.data.qvel[self.by_qvel])
            if self.big_yaw_mode == "mit":
                enc_p = BIG_YAW_FWD_ZERO_RAD + self.big_yaw_dir * float(self.data.qpos[self.by_qpos]) + self._by_zero_error
                trq_motor = self._big_yaw_mit_target(enc_p, enc_vby, 10.0)
            else:
                trq_motor = self._big_yaw_velocity_target(enc_vby, dt_s, 4.0, 15.0, 6.0, 10.0)
            self.big_yaw_last_trq = trq_motor
            self.data.ctrl[self.act_by] = self.big_yaw_dir * trq_motor
        else:
            self.big_yaw_pi_int = 0.0
            self.big_yaw_vel_err = 0.0
            self.big_yaw_last_trq = 0.0
            self.data.ctrl[self.act_by] = 0.0

    def publish_feedback_500hz(self, transmit: bool = True) -> None:
        # Acquisition, noise and sensor pipeline time always advance. A late
        # plant step must not replay historical samples into wall-clock firmware.
        self._feedback_transmit = transmit
        rng = self.rng if self.realism is None else self.realism_rng
        noise_scale = self.noise_scale if self.realism is None else self.noise_scale * self.realism.scale
        # Gimbal CAN1: small yaw, direct-drive rollers and geared indexer.
        q_sy = float(self.data.qpos[self.sy_qpos])
        qd_sy = float(self.data.qvel[self.sy_qvel])
        if self.realism is not None:
            q_sy = self._sy_encoder_play.transmit(q_sy)
            q_sy += float(self.realism_rng.normal(0, self.realism.small_yaw.encoder_noise_rad * self.realism.scale))
        if self.noise_enabled:
            q_sy += float(rng.normal(0.0, 0.0005 * noise_scale))
            qd_sy += float(rng.normal(0.0, 0.05 * noise_scale))
        sy_enc = SMALL_YAW_CENTER_RAD + SMALL_YAW_DIR * q_sy
        if self.realism is not None:
            sy_enc += self._encoder_zero_drift(self.realism.small_yaw)
        sy_ticks = int(round(SMALL_YAW_ZERO_TICKS + sy_enc * 8192.0 / TWO_PI)) % 8192
        sy_rpm = int(round(SMALL_YAW_DIR * qd_sy * 60.0 / TWO_PI))
        if self._send_can(15011, 0, 1, 0x20B, _encode_dji_fb(sy_ticks, sy_rpm, int(self.small_yaw_cmd_a * 16384.0 / 3.0))):
            self.small_yaw_enc_rel_rad = ((sy_ticks - SMALL_YAW_ZERO_TICKS + 4096) % 8192 - 4096) * TWO_PI / 8192
        for i, can_id in enumerate((0x201, 0x202)):
            ticks = int(round(self.fric_pos[i] * 8192.0 / TWO_PI)) % 8192
            rpm = int(round(self.fric_vel[i] * 60.0 / TWO_PI))
            cur = int(self.fric_cmd_a[i] * 16384.0 / 20.0)
            self._send_can(15011, 0, 1, can_id, _encode_dji_fb(ticks, rpm, cur))
        ticks = int(round(36.0 * self.dial_pos * 8192.0 / TWO_PI)) % 8192
        rpm = int(round(36.0 * self.dial_vel * 60.0 / TWO_PI))
        cur = int(self.dial_cmd_a * 10000.0 / 10.0)
        self._send_can(15011, 0, 1, 0x204, _encode_dji_fb(ticks, rpm, cur))

        # Gimbal CAN2: pitch DM-J4310 (0x000)
        if self.realism is not None and self.realism.pitch is not None:
            p_enc, p_vel = self._pitch_fb
        else:
            q_p = float(self.data.qpos[self.p_qpos])
            qd_p = float(self.data.qvel[self.p_qvel])
            if self.noise_enabled:
                q_p += float(rng.normal(0.0, 0.0006 * noise_scale))
                qd_p += float(rng.normal(0.0, 0.035 * noise_scale))
            p_enc = PITCH_HORIZ_RAD + PITCH_DIR * q_p
            p_vel = PITCH_DIR * qd_p
        self._send_can(15012, 0, 2, 0x000, _encode_dm_fb(1, self.pitch_enabled, p_enc, p_vel, self.pitch_last_trq))

        # Gimbal CAN3: Head DM-IMU (0x11) accel, gyro, quaternion
        # With noise enabled: realistic 250 Hz active-report cadence, 4 ms pipeline delay,
        # gyro/accel/quaternion noise + motor-effort-coupled structural vibration.
        hq_raw = self.data.sensordata[self.s_head_quat[0] : self.s_head_quat[1]].copy()
        hg_raw = self.data.sensordata[self.s_head_gyro[0] : self.s_head_gyro[1]].copy()
        ha_raw = self.data.sensordata[self.s_head_acc[0] : self.s_head_acc[1]].copy()
        if self.realism is not None:
            hq, hg, ha = self._realism_head_imu(hq_raw, hg_raw, ha_raw)
        elif self.noise_enabled:
            vib = 0.004 * (abs(self.pitch_last_trq) + abs(self.small_yaw_cmd_a))
            hg_raw += self.head_gyro_bias + rng.normal(0.0, (0.012 + vib) * noise_scale, size=3)
            ha_raw += rng.normal(0.0, (0.15 + 0.08 * abs(self.pitch_last_trq)) * noise_scale, size=3)
            hq_raw = _perturb_quat(hq_raw, rng.normal(0.0, 0.0012 * noise_scale, size=3))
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
        head_send = ((not self.noise_enabled) or (self._head_imu_div % 2 == 0)) if self.realism is None else (
            self._realism_head_send and self._head_imu_div % 2 == 0)
        if head_send:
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
            if self._send_can(15013, 0, 3, 0x11, q_pkt):
                wire_q = np.array([_uint_to_float(v, -1.0, 1.0, 14) for v in (qw, qx, qy, qz)])
                self.head_yaw_est_rad = _quat_yaw(wire_q)

        # Chassis CAN1: Steer GM6020 (FL=0x205, FR=0x208, RL=0x206, RR=0x207)
        steer_fb_ids = (0x205, 0x208, 0x206, 0x207)
        for i in range(4):
            qs = float(self.data.qpos[self.steer_qpos[i]])
            qds = float(self.data.qvel[self.steer_qvel[i]])
            if self.realism is not None:
                qs = self._steer_encoder_play[i].transmit(qs)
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

        # Chassis CAN3: Big Yaw DM-J4310
        if self.realism is not None:
            by_enc, by_vel = self._by_fb
            by_enc += self._encoder_zero_drift(self.realism.big_yaw)
        else:
            by_enc = BIG_YAW_FWD_ZERO_RAD + self.big_yaw_dir * float(self.data.qpos[self.by_qpos])
            by_vel = self.big_yaw_dir * float(self.data.qvel[self.by_qvel])
        by_pkt = _encode_dm_fb(self.big_yaw_motor_id, self.big_yaw_enabled, by_enc, by_vel, self.big_yaw_last_trq)
        if self._send_can(15023, 1, 3, self.big_yaw_master_id, by_pkt):
            self.big_yaw_enc_rad = _uint_to_float((by_pkt[1] << 8) | by_pkt[2], -12.5, 12.5, 16)

        # UDP BMI088 IMUs (carrier=15030, chassis=15031)
        cg = self.data.sensordata[self.s_car_gyro[0] : self.s_car_gyro[1]].copy()
        ca = self.data.sensordata[self.s_car_acc[0] : self.s_car_acc[1]].copy()
        bg = self.data.sensordata[self.s_ch_gyro[0] : self.s_ch_gyro[1]].copy()
        ba = self.data.sensordata[self.s_ch_acc[0] : self.s_ch_acc[1]].copy()
        if self.noise_enabled:
            cg += self.car_gyro_bias + rng.normal(0.0, 0.005 * noise_scale, size=3)
            ca += rng.normal(0.0, 0.08 * noise_scale, size=3)
            bg += self.ch_gyro_bias + rng.normal(0.0, 0.005 * noise_scale, size=3)
            ba += rng.normal(0.0, 0.08 * noise_scale, size=3)
        if self.realism is not None:
            cg, ca, carrier_send = self._realism_imu_sample("carrier", cg, ca)
            bg, ba, chassis_send = self._realism_imu_sample("chassis", bg, ba)
            cg = self._realism_quantize(cg, self._imu_states["carrier"]["config"].gyro_lsb_rad_s)
            bg = self._realism_quantize(bg, self._imu_states["chassis"]["config"].gyro_lsb_rad_s)
            for send, acc, gyro, port in ((carrier_send, ca, cg, 15030), (chassis_send, ba, bg, 15031)):
                if send and transmit:
                    try:
                        self.sock.sendto(struct.pack("<7f", float(acc[0]), float(acc[1]), float(acc[2]), float(gyro[0]), float(gyro[1]), float(gyro[2]), 35.0), ("127.0.0.1", port))
                        if port == 15030:
                            self.carrier_gyro_z_rad_s = float(gyro[2])
                    except OSError:
                        pass
            return
        if not transmit:
            return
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

    def __init__(self, target_mode: str = "cruise_spin", *, realism: RealismConfig | None = None) -> None:
        self.realism = realism if (realism and realism.active()) else None
        if self.realism is not None:
            self.realism_rng = np.random.default_rng(self.realism.seed)
            self._neutral_offsets = self.realism_rng.normal(
                0, self.realism.rc.neutral_offset_counts * self.realism.scale, size=5)
            self._last_frame = None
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
        if self.realism is not None:
            cfg, scale = self.realism.rc, self.realism.scale
            if (self._last_frame is not None and
                    self.realism_rng.random() < min(1, cfg.drop_prob * scale)):
                return self._last_frame
            jitter = self.realism_rng.normal(0, cfg.jitter_counts * scale, size=5)
            ch0, ch1, ch2, ch3, wheel = (
                max(364, min(1684, int(round(value + offset + noise))))
                for value, offset, noise in zip((ch0, ch1, ch2, ch3, wheel), self._neutral_offsets, jitter)
            )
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

        if self.realism is not None:
            self._last_frame = struct.pack("<6BhhhBBHH", b0, b1, b2, b3, b4, b5, mouse_x, mouse_y, mouse_z, ml, mr, kb_bits, wheel)
            return self._last_frame
        return struct.pack("<6BhhhBBHH", b0, b1, b2, b3, b4, b5, mouse_x, mouse_y, mouse_z, ml, mr, kb_bits, wheel)
