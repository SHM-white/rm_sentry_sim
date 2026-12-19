"""Score released competition balls using swept center segments in panel frames."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class _Ball:
    position: np.ndarray
    velocity: np.ndarray
    released_at: float
    nearest: float = math.inf


def _entry(start, delta, half_extents):
    """First segment parameter in a closed axis-aligned box, or infinity."""
    enter, leave = 0.0, 1.0
    for p, d, half in zip(start, delta, half_extents):
        if d == 0:
            if abs(p) > half:
                return math.inf
            continue
        lo, hi = (-half - p) / d, (half - p) / d
        if lo > hi:
            lo, hi = hi, lo
        enter, leave = max(enter, lo), min(leave, hi)
        if enter > leave:
            return math.inf
    return enter


class BallisticTracker:
    def __init__(self, bullet_speed=15.0, speed_std=0.25, spread_rad=0.003,
                 gravity=9.7833, max_flight_s=1.2, seed=456):
        self.bullet_speed = bullet_speed
        self.speed_std = speed_std
        self.spread_rad = spread_rad
        self.gravity = gravity
        self.max_flight_s = max_flight_s
        self._rng = np.random.default_rng(seed)
        self._active: list[_Ball] = []
        self.shots_fired = self.hits_plate = self.hits_lightbar = self.hits_chassis = 0
        self.hits_by_panel = {i: 0 for i in range(4)}
        self._miss_sum = 0.0
        self._miss_count = 0

    def spawn_from_muzzle(self, data, muzzle_site_id, sim_time_s):
        origin = data.site_xpos[muzzle_site_id].copy()
        axes = data.site_xmat[muzzle_site_id].reshape(3, 3)
        speed = self._rng.normal(self.bullet_speed, self.speed_std)
        offsets = self._rng.normal(0, self.spread_rad, 2)
        direction = axes[:, 0] + axes[:, 1:] @ np.tan(offsets)
        velocity = direction * (speed / np.linalg.norm(direction))
        self._active.append(_Ball(origin, velocity, sim_time_s))
        self.shots_fired += 1

    def _score_segment(self, ball, delta, panels):
        first, hit, lightbar = math.inf, None, False
        length_sq = float(delta @ delta)
        for panel in panels:
            relative = ball.position - panel["center_world"]
            t = min(1., max(0., -(relative @ delta) / length_sq)) if length_sq else 0.
            closest = relative + t * delta
            ball.nearest = min(ball.nearest, math.sqrt(closest @ closest))

            # Only front-face impacts (travel along +X_local inward normal) score.
            to_local = panel["R_panel2world"].T
            start, travel = to_local @ relative, to_local @ delta
            if travel[0] <= 0.0:
                continue
            entry = _entry(start, travel, panel["half_extents_plate"])
            if entry < first:
                first = entry
                hit = panel["panel_id"]
                lightbar = math.isfinite(_entry(start, travel, panel["half_extents_lightbar"]))
        # Stop balls that strike the opaque target chassis before any panel.
        if panels:
            car_center = np.mean([p["center_world"] for p in panels], axis=0)
            car_center[2] = min(p["center_world"][2] for p in panels) - 0.06
            chassis_entry = _entry(ball.position - car_center, delta, (0.17, 0.17, 0.16))
            if chassis_entry < first:
                self.hits_chassis += 1
                if math.isfinite(ball.nearest):
                    self._miss_sum += ball.nearest
                    self._miss_count += 1
                return True
        if hit is None:
            return False
        self.hits_by_panel[hit] += 1
        self.hits_plate += 1
        self.hits_lightbar += int(lightbar)
        return True

    def step(self, dt_s, sim_time_s, target_panels):
        """Integrate the interval starting at sim_time_s, stopping at floor or timeout."""
        remaining = []
        for ball in self._active:
            lifetime = ball.released_at + self.max_flight_s - sim_time_s
            dt = max(0., min(dt_s, lifetime))
            ball.velocity[2] -= self.gravity * dt
            delta = dt * ball.velocity
            z = ball.position[2]
            floor = z + delta[2] <= 0
            if floor and z > 0:
                delta *= -z / delta[2]
            if z > 0 and dt > 0 and self._score_segment(ball, delta, target_panels):
                continue
            if floor or z <= 0 or lifetime <= dt_s:
                if math.isfinite(ball.nearest):
                    self._miss_sum += ball.nearest
                    self._miss_count += 1
            else:
                ball.position += delta
                remaining.append(ball)
        self._active = remaining

    def active_positions(self) -> list[np.ndarray]:
        return [ball.position.copy() for ball in self._active]

    def clear_active(self):
        self._active.clear()

    def summary(self) -> dict:
        return dict(shots_fired=self.shots_fired, hits_plate=self.hits_plate,
                    hits_lightbar=self.hits_lightbar, hits_chassis=self.hits_chassis,
                    hits_by_panel=self.hits_by_panel.copy(),
                    hit_rate_plate=self.hits_plate / self.shots_fired if self.shots_fired else 0.,
                    hit_rate_lightbar=self.hits_lightbar / self.shots_fired if self.shots_fired else 0.,
                    mean_miss_cm=100 * self._miss_sum / self._miss_count if self._miss_count else 0.,
                    active_projectiles=len(self._active))
