"""Opt-in hardware uncertainty configuration and small, MuJoCo-free state models."""

from __future__ import annotations

from dataclasses import dataclass, field, fields, replace
import math
from pathlib import Path

import numpy as np
import yaml


@dataclass
class BigYawRealism:
    cmd_delay_ms: float = 1.2             # ms, CAN receive-to-command latency
    cmd_jitter_ms: float = 0.15           # ms, additional uniform jitter
    fb_delay_ms: float = 1.0              # ms, encoder feedback latency
    fb_pos_lsb_rad: float = 3.8e-4        # rad/count
    fb_vel_lsb_rad_s: float = 0.0146      # rad/s/count
    fb_pos_noise_rad: float = 2e-4        # rad, RMS
    fb_vel_noise_rad_s: float = 0.01      # rad/s, RMS
    torque_tau_ms: float = 1.5           # ms
    torque_ripple_frac: float = 0.03     # relative RMS torque ripple
    torque_quant_nm: float = 0.01        # N m/count
    coulomb_nm: float = 0.10             # N m
    stiction_nm: float = 0.15            # N m, breakaway threshold
    viscous_nm_per_rad_s: float = 0.05   # N m/(rad/s)
    backlash_rad: float = 0.002          # rad, half play
    encoder_zero_err_rad: float = 0.002  # rad, turn-on offset RMS
    encoder_zero_drift_rad_s: float = 0.0
    encoder_zero_drift_ramp_rad_s2: float = 0.0
    encoder_zero_drift_ramp_delay_s: float = 0.0
    drop_prob: float = 0.001             # probability per frame
    belt_backlash_rad: float = 0.0       # half play, scaled by realism.scale
    belt_stiffness_nm_per_rad: float = 0.0  # positive enables the two-inertia model
    belt_damping_nm_s_per_rad: float = 0.0
    motor_inertia_kg_m2: float = 0.008   # reflected rotor and driving pulley
    motor_viscous_nm_per_rad_s: float = 0.02
    stribeck_vel_rad_s: float = 0.0      # rad/s, positive enables smooth breakaway decay
    friction_ripple_nm: float = 0.0      # N m, periodic belt/pulley drag amplitude
    friction_ripple_cycles_per_rev: int = 12  # cycles per load revolution, unscaled
    motor_coulomb_nm: float = 0.0        # N m, driving pulley in the two-inertia model
    motor_stiction_nm: float = 0.0       # N m, driving pulley breakaway threshold
    assist_torque_nm: float = 0.0        # N m, external hand assist along rotation
    # Internal drive parameters are independent of realism.scale.
    vel_kp: float = 4.0                  # N m/(rad/s)
    vel_ki: float = 15.0                 # N m/rad
    vel_int_limit_nm: float = 6.0        # N m, integrator clamp
    torque_limit_nm: float = 10.0        # N m, peak motor torque
    vel_fb_tau_ms: float = 0.0           # ms, zero passes velocity feedback through


@dataclass
class SmallYawRealism:
    cmd_delay_ms: float = 1.0             # ms
    cmd_jitter_ms: float = 0.15           # ms
    current_lsb_a: float = 1e-4           # A/count
    current_deadband_a: float = 0.01     # A
    torque_tau_ms: float = 1.0           # ms
    cogging_frac: float = 0.02           # fraction of rated joint torque
    cogging_cycles_per_rev: int = 12     # cycles/revolution (not scaled)
    coulomb_nm: float = 0.035            # N m
    stiction_nm: float = 0.05            # N m
    viscous_nm_per_rad_s: float = 0.01   # N m/(rad/s)
    backlash_rad: float = 0.001          # rad, half play
    encoder_noise_rad: float = 5e-4      # rad, RMS
    encoder_zero_drift_rad_s: float = 0.0
    encoder_zero_drift_ramp_rad_s2: float = 0.0
    encoder_zero_drift_ramp_delay_s: float = 0.0
    drop_prob: float = 0.001             # probability per frame


@dataclass
class PitchRealism:
    cmd_delay_ms: float = 1.5
    cmd_jitter_ms: float = 0.25
    fb_delay_ms: float = 1.0
    fb_pos_lsb_rad: float = 3.8e-4
    fb_vel_lsb_rad_s: float = 0.0146
    fb_pos_noise_rad: float = 6.0e-4
    fb_vel_noise_rad_s: float = 0.04
    torque_tau_ms: float = 2.0
    torque_ripple_frac: float = 0.04
    torque_quant_nm: float = 0.005
    cogging_nm: float = 0.04
    cogging_cycles_per_rev: int = 12
    coulomb_nm: float = 0.06
    stiction_nm: float = 0.10
    viscous_nm_per_rad_s: float = 0.04
    backlash_rad: float = 0.002
    encoder_zero_err_rad: float = 0.002
    drop_prob: float = 0.001


@dataclass
class ImuRealism:
    gyro_bias_rw_rad_s_sqrt_s: float = 5e-4       # (rad/s)/sqrt(s)
    gyro_bias_instability_rad_s: float = 1.5e-3  # rad/s, stationary RMS, 30 s correlation
    gyro_scale_err: float = 0.005                # per-axis fractional RMS error
    gyro_misalign_mrad: float = 5.0              # mrad, mounting rotation RMS/axis
    accel_bias_rw_m_s2_sqrt_s: float = 2e-3      # (m/s^2)/sqrt(s)
    sample_jitter_ms: float = 0.5                # ms, missed sample probability = jitter/period
    drop_prob: float = 0.002                     # probability per complete sample
    gyro_lsb_rad_s: float = 0.00107              # rad/s/count, BMI088 +/-2000 dps
    yaw_estimate_drift_rad_s: float = 0.0        # signed, head world-yaw rate
    yaw_estimate_drift_accel_rad_s2: float = 0.0 # signed, head rate ramp
    yaw_estimate_drift_wander_rad_s: float = 0.0 # signed amplitude; OU sigma=abs(value), tau=60 s
    gyro_z_bias_rad_s: float = 0.0
    gyro_z_bias_ramp_rad_s2: float = 0.0
    gyro_z_bias_ramp_delay_s: float = 0.0
    # 0 保留旧版无限线性温漂；>0 时温漂在 ±该幅度处饱和（分钟级温升后恒温）
    gyro_z_bias_ramp_max_rad_s: float = 0.0
    # 上电随机常偏的保留比例；0 = 认为传感器侧已做上电零偏补偿（只留噪声/慢漂）
    gyro_turn_on_bias_scale: float = 1.0
    gyro_hf_noise_rad_s: float = 0.0  # extra head gyro RMS per axis
    gyro_vib_torque_gain: float = 0.0  # gyro RMS per unit of motor effort
    quat_noise_rad: float = 0.0  # extra head attitude RMS per axis


@dataclass
class RcRealism:
    neutral_offset_counts: float = 4.0  # counts, fixed per-channel offset RMS
    jitter_counts: float = 1.5          # counts, per-frame RMS
    drop_prob: float = 0.001            # probability per frame (hold last frame)


@dataclass
class ChassisRealism:
    floor_tilt_deg: float = 0.2           # deg, gravity tilt about y
    wheel_friction_scale: float = 0.05    # relative uniform +/- variation per tire
    rolling_resistance_nm: float = 0.25   # N m, wheel-side
    steer_coulomb_nm: float = 0.03        # N m
    steer_backlash_rad: float = 0.0005    # rad, half play


@dataclass
class RealismConfig:
    enabled: bool = False
    seed: int = 123
    scale: float = 1.0
    head_yaw_drift_rad_s: float = 0.0  # signed, coherent world-yaw attitude/gyro drift
    big_yaw: BigYawRealism = field(default_factory=BigYawRealism)
    small_yaw: SmallYawRealism = field(default_factory=SmallYawRealism)
    head_imu: ImuRealism = field(default_factory=ImuRealism)
    body_imu: ImuRealism = field(default_factory=ImuRealism)
    # Optional per-BMI088 overrides inherit body_imu in YAML, or use it unchanged
    # when absent. This keeps existing body_imu configurations/API behavior intact.
    carrier_imu: ImuRealism | None = None
    chassis_imu: ImuRealism | None = None
    rc: RcRealism = field(default_factory=RcRealism)
    chassis: ChassisRealism = field(default_factory=ChassisRealism)
    pitch: PitchRealism | None = None  # omitted sections retain legacy MIT timing and noise

    def active(self) -> bool:
        return self.enabled and self.scale > 0.0


def _override(config, values: dict, prefix: str = "") -> None:
    if not isinstance(values, dict):
        raise ValueError(f"{prefix or 'realism'} must be a mapping")
    known = {f.name for f in fields(config)}
    # Parse shared body defaults before optional per-sensor overrides regardless
    # of YAML key order. No state or random draws are created by this parsing.
    ordered = sorted(values, key=lambda name: name in ("carrier_imu", "chassis_imu"))
    for name in ordered:
        value = values[name]
        if name not in known:
            raise ValueError(f"unknown realism field: {prefix}{name}")
        previous = getattr(config, name)
        label = f"{prefix}{name}"
        if previous is None and name in ("carrier_imu", "chassis_imu"):
            previous = replace(config.body_imu)
            setattr(config, name, previous)
        elif previous is None and name == "pitch":
            previous = PitchRealism()
            setattr(config, name, previous)
        if hasattr(previous, "__dataclass_fields__"):
            _override(previous, value, label + ".")
        elif isinstance(previous, bool):
            if not isinstance(value, bool):
                raise ValueError(f"{label} must be boolean")
            setattr(config, name, value)
        else:
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{label} must be finite numeric")
            if value < 0 and name not in (
                "floor_tilt_deg", "head_yaw_drift_rad_s",
                "yaw_estimate_drift_rad_s", "yaw_estimate_drift_accel_rad_s2",
                "yaw_estimate_drift_wander_rad_s", "gyro_z_bias_rad_s",
                "gyro_z_bias_ramp_rad_s2", "gyro_z_bias_ramp_delay_s",
                "encoder_zero_drift_rad_s", "encoder_zero_drift_ramp_rad_s2",
                "encoder_zero_drift_ramp_delay_s",
            ):
                raise ValueError(f"{label} must be nonnegative")
            if isinstance(previous, int):
                if not isinstance(value, int):
                    raise ValueError(f"{label} must be an integer")
                setattr(config, name, value)
            else:
                setattr(config, name, float(value))
            if name == "drop_prob" and value > 1:
                raise ValueError(f"{label} must be in [0, 1]")


def load_realism_config(path: str | Path | None = None, scale: float = 1.0) -> RealismConfig:
    """Load partial YAML overrides; absent path keeps the feature disabled."""
    if isinstance(scale, bool) or not math.isfinite(scale) or scale < 0:
        raise ValueError("scale multiplier must be finite and nonnegative")
    config = RealismConfig()
    if path is not None:
        with Path(path).open(encoding="utf-8") as stream:
            values = yaml.safe_load(stream)
        _override(config, {} if values is None else values)
    config.scale *= scale
    if not math.isfinite(config.scale):
        raise ValueError("combined realism scale must be finite")
    return config


class RandomWalk:
    """Scalar or vector Brownian bias; sigma is per sqrt(second)."""

    def __init__(self, seed, sigma):
        self.rng = np.random.default_rng(seed)  # also accepts a shared Generator
        self.sigma = np.asarray(sigma, dtype=float)
        self.value = np.zeros_like(self.sigma)

    def step(self, dt):
        if dt > 0 and np.any(self.sigma):
            self.value += self.rng.normal(size=self.sigma.shape) * self.sigma * math.sqrt(dt)
        return self.value.copy() if self.value.ndim else float(self.value)


class FirstOrderLag:
    def __init__(self, tau):
        self.tau = max(0.0, float(tau))  # seconds; zero is exact passthrough
        self.value = 0.0

    def step(self, target, dt):
        if self.tau == 0:
            self.value = target
        elif dt > 0:
            self.value += -math.expm1(-dt / self.tau) * (target - self.value)
        return self.value


class Backlash:
    """Play operator: input and load-side output stay within +/- half_play_rad.

    Input/output must use the same units. The bridge uses angular displacement,
    then determines torque transmission from tooth contact (never rad as N m).
    """

    def __init__(self, half_play_rad):
        self.half_play_rad = max(0.0, float(half_play_rad))
        self.input = 0.0
        self.output = 0.0
        self._initialized = False

    def transmit(self, input_torque_or_pos):
        self.input = float(input_torque_or_pos)
        if not self._initialized or self.half_play_rad == 0:
            self.output = self.input
            self._initialized = True
        else:
            self.output = min(self.input + self.half_play_rad,
                              max(self.input - self.half_play_rad, self.output))
        return self.output


class Stiction:
    """Return signed resisting torque and sticking flag; subtract from demand.

    Static friction is regularized within 1e-3 rad/s; it cancels subthreshold
    demand without directly changing velocity. Zero coefficients are transparent.
    """

    def __init__(self, coulomb, stiction, stribeck_vel: float = 0.0):
        self.coulomb = max(0.0, float(coulomb))
        self.stiction = max(self.coulomb, float(stiction))
        self.stribeck_vel = max(0.0, float(stribeck_vel))

    def resist(self, demand, velocity):
        if self.coulomb == 0 and self.stiction == 0:
            return 0.0, False
        if abs(velocity) < 1e-3:
            if abs(demand) <= self.stiction:
                return demand, True
            breakaway = self.stiction if self.stribeck_vel > 0.0 else self.coulomb
            return math.copysign(breakaway, demand), False
        if self.stribeck_vel > 0.0:
            decay = math.exp(-((velocity / self.stribeck_vel) ** 2))
            return math.copysign(self.coulomb + (self.stiction - self.coulomb) * decay, velocity), False
        return math.copysign(self.coulomb, velocity), False
