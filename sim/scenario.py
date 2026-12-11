"""Deterministic manual-stick scenarios without mode or hardware side effects."""

import math


class Scenario:
    def __init__(self, kind, amp=0.15, hz=0.5, start=6.0, dur=10.0):
        if kind not in ("none", "manual_hold", "manual_sway", "manual_step"):
            raise ValueError(f"Unknown scenario: {kind}")
        self.kind = kind
        self.amp = amp
        self.hz = hz
        self.start = start
        self.dur = dur

    def apply(self, t_s: float, dr16) -> None:
        if self.kind == "none":
            return
        dr16.vx_norm = 0.0
        dr16.vy_norm = 0.0
        dr16.gimbal_yaw_norm = 0.0
        dr16.gimbal_pitch_norm = 0.0
        if self.start <= t_s < self.start + self.dur:
            if self.kind == "manual_sway":
                dr16.gimbal_yaw_norm = self.amp * math.sin(2 * math.pi * self.hz * (t_s - self.start))
            elif self.kind == "manual_step":
                dr16.gimbal_yaw_norm = self.amp
