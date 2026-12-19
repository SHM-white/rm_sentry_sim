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
                 gravity=9.7833, max_flight_s=1.2, seed=456, mocap_ids=None, impact_ttl_s=0.45):
        self.bullet_speed = bullet_speed
        self.speed_std = speed_std
        self.spread_rad = spread_rad
        self.gravity = gravity
        self.max_flight_s = max_flight_s
        self._rng = np.random.default_rng(seed)
        self._active: list[_Ball] = []
        self._mocap_ids = list(mocap_ids) if mocap_ids else []
        self._mocap_dirty = True
        self._impact_ttl_s = float(impact_ttl_s)
        self._impacts: list[tuple[np.ndarray, str, float]] = []
        self.shots_fired = self.hits_plate = self.hits_lightbar = self.hits_chassis = 0
        self.hits_by_panel = {i: 0 for i in range(4)}
        self._miss_sum = 0.0
        self._miss_count = 0

    @property
    def has_active(self) -> bool:
        return bool(self._active)

    def spawn_from_muzzle(self, data, muzzle_site_id, sim_time_s):
        origin = data.site_xpos[muzzle_site_id].copy()
        axes = data.site_xmat[muzzle_site_id].reshape(3, 3)
        speed = self._rng.normal(self.bullet_speed, self.speed_std)
        offsets = self._rng.normal(0, self.spread_rad, 2)
        direction = axes[:, 0] + axes[:, 1:] @ np.tan(offsets)
        velocity = direction * (speed / np.linalg.norm(direction))
        self._active.append(_Ball(origin, velocity, sim_time_s))
        self._mocap_dirty = True
        self.shots_fired += 1

    def _score_segment(self, ball, delta, panels, impact_time_s):
        if not panels:
            return False

        length_sq = float(delta @ delta)
        outside_car = False
        if len(panels) == 4:
            p0, p1, p2, p3 = panels
            car_center = (p0["center_world"] + p1["center_world"]
                          + p2["center_world"] + p3["center_world"]) * 0.25
            rel_car = ball.position - car_center
            car_dist_sq = float(rel_car @ rel_car)
            seg_len = math.sqrt(length_sq) if length_sq > 0 else 0.0
            # The four panels and chassis fit within 0.45 m of the panel mean.
            outside_car = car_dist_sq > (0.45 + seg_len) ** 2
            if outside_car and math.sqrt(car_dist_sq) - 0.45 - seg_len >= ball.nearest:
                return False
        else:
            car_center = np.mean([p["center_world"] for p in panels], axis=0)

        first, hit, lightbar = math.inf, None, False
        for panel in panels:
            relative = ball.position - panel["center_world"]
            t = min(1., max(0., -(relative @ delta) / length_sq)) if length_sq else 0.
            closest = relative + t * delta
            ball.nearest = min(ball.nearest, math.sqrt(closest @ closest))
            if outside_car:
                continue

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
        if outside_car:
            return False

        # Stop balls that strike the opaque target chassis before any panel.
        car_center[2] = min(p["center_world"][2] for p in panels) - 0.06
        chassis_entry = _entry(ball.position - car_center, delta, (0.17, 0.17, 0.16))
        if chassis_entry < first:
            self._impacts.append(((ball.position + chassis_entry * delta).copy(), "chassis", impact_time_s))
            self.hits_chassis += 1
            if math.isfinite(ball.nearest):
                self._miss_sum += ball.nearest
                self._miss_count += 1
            return True
        if hit is None:
            return False
        self._impacts.append(((ball.position + first * delta).copy(), "plate", impact_time_s))
        self.hits_by_panel[hit] += 1
        self.hits_plate += 1
        self.hits_lightbar += int(lightbar)
        return True

    def step(self, dt_s, sim_time_s, target_panels):
        """Integrate the interval starting at sim_time_s, stopping at floor or timeout."""
        if self._active:
            self._mocap_dirty = True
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
            if z > 0 and dt > 0 and self._score_segment(ball, delta, target_panels, sim_time_s + dt):
                continue
            if floor or z <= 0 or lifetime <= dt_s:
                if floor or z <= 0:
                    self._impacts.append(((ball.position + delta).copy(), "miss", sim_time_s + dt))
                if math.isfinite(ball.nearest):
                    self._miss_sum += ball.nearest
                    self._miss_count += 1
            else:
                ball.position += delta
                remaining.append(ball)
        self._active = remaining
        end_time = sim_time_s + dt_s
        self._impacts = [impact for impact in self._impacts[-32:]
                         if end_time - impact[2] <= self._impact_ttl_s]

    def active_positions(self) -> list[np.ndarray]:
        return [ball.position.copy() for ball in self._active]

    def sync_mocap(self, data) -> None:
        if not self._mocap_ids or (not self._active and not self._mocap_dirty):
            return
        visible = self._active[-len(self._mocap_ids):]
        for idx, mid in enumerate(self._mocap_ids):
            data.mocap_pos[mid] = visible[idx].position if idx < len(visible) else (0.0, 0.0, -10.0)
        self._mocap_dirty = bool(self._active)

    def clear_active(self, data=None):
        self._active.clear()
        self._mocap_dirty = True
        self._impacts.clear()
        if data is not None:
            self.sync_mocap(data)

    def render_snapshot(self, sim_time_s: float) -> dict:
        trails = []
        for ball in self._active[-24:]:
            tail_dt = min(0.035, max(0.002, sim_time_s - ball.released_at))
            tail = ball.position - tail_dt * ball.velocity
            trails.append([tail.tolist(), ball.position.tolist()])
        impacts = [
            [float(p[0]), float(p[1]), float(p[2]), kind,
             min(1.0, max(0.0, (sim_time_s - t) / self._impact_ttl_s))]
            for p, kind, t in self._impacts[-16:] if sim_time_s - t <= self._impact_ttl_s
        ]
        return dict(trails=trails, impacts=impacts,
                    stats=[self.shots_fired, self.hits_plate, self.hits_chassis])

    def summary(self) -> dict:
        return dict(shots_fired=self.shots_fired, hits_plate=self.hits_plate,
                    hits_lightbar=self.hits_lightbar, hits_chassis=self.hits_chassis,
                    hits_by_panel=self.hits_by_panel.copy(),
                    hit_rate_plate=self.hits_plate / self.shots_fired if self.shots_fired else 0.,
                    hit_rate_lightbar=self.hits_lightbar / self.shots_fired if self.shots_fired else 0.,
                    mean_miss_cm=100 * self._miss_sum / self._miss_count if self._miss_count else 0.,
                    active_projectiles=len(self._active))
