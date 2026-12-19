"""Deterministic manual-stick scenarios without mode or hardware side effects."""

import math
import json
from pathlib import Path


class Scenario:
    def __init__(self, kind, amp=0.15, hz=0.5, start=6.0, dur=10.0):
        if kind not in ("none", "manual_hold", "manual_sway", "manual_step", "manual_flick"):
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
            elif self.kind == "manual_flick":
                phase = ((t_s - self.start) * self.hz) % 1.0
                dr16.gimbal_yaw_norm = self.amp if phase < 0.5 else -self.amp


class TimelineScenario:
    """Partial RC updates at simulation times; equal-time events keep file order."""

    AXES = {"vx": "vx_norm", "vy": "vy_norm", "yaw": "gimbal_yaw_norm", "pitch": "gimbal_pitch_norm"}
    FLAGS = {"spin": "manual_spin", "fire": "fire"}
    MODES = ("manual", "nav", "cruise", "cruise_spin", "safe")

    def __init__(self, path):
        events = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(events, list):
            raise ValueError("RC script must be a JSON array")
        for event in events:
            if not isinstance(event, dict) or "t" not in event:
                raise ValueError("each RC event must be an object with t (seconds)")
            unknown = event.keys() - ({"t", "mode"} | self.AXES.keys() | self.FLAGS.keys())
            if unknown:
                raise ValueError(f"unknown RC event keys: {sorted(unknown)}")
            for key in ("t", *self.AXES):
                if key in event:
                    value = event[key]
                    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                        raise ValueError(f"RC {key} must be finite numeric")
                    if (key == "t" and value < 0) or (key != "t" and not -1 <= value <= 1):
                        raise ValueError(f"RC {key} out of range")
            if "mode" in event and event["mode"] not in self.MODES:
                raise ValueError(f"unknown RC mode: {event['mode']}")
            for key in self.FLAGS:
                if key in event and not isinstance(event[key], bool):
                    raise ValueError(f"RC {key} must be boolean")
        self.events = sorted(events, key=lambda event: event["t"])
        self._next = 0
        self._state = {}

    def apply(self, t_s: float, dr16) -> None:
        while self._next < len(self.events) and self.events[self._next]["t"] <= t_s:
            event = self.events[self._next]
            if "mode" in event:
                dr16.set_mode(event["mode"])
            self._state.update(event)
            self._next += 1
        for key, attr in (*self.AXES.items(), *self.FLAGS.items()):
            if key in self._state:
                setattr(dr16, attr, self._state[key])
