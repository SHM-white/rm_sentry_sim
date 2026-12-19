"""
3D MuJoCo Overlay Visualizer for the Dual-Yaw + Pitch Sentry Simulation.

Draws in viewer.user_scn:
  1. Muzzle sight-line 3D spatial trajectory trail (color-coded: cyan/green for forward
     yaw scan d_yaw >= 0, orange/magenta for reverse sweep d_yaw < 0).
  2. Small-Yaw mechanical/software limit sector fan attached to the big_yaw carrier frame,
     plus a live indicator ray turning red when approaching the soft limit margin.
  3. Chassis heading dial ring (360-deg circle with 30-deg/90-deg ticks & forward arrow).
  4. Target 3D sphere + reference sightline along (target_yaw, target_pitch).
  5. Competition ball trails and fading impact markers.
"""

from __future__ import annotations

import collections
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time

import mujoco
import numpy as np


_MAT_IDENTITY = np.eye(3, dtype=np.float64).ravel()
_IMPACT_COLORS = {
    "plate": (0.15, 1.0, 0.35),
    "chassis": (1.0, 0.58, 0.12),
    "miss": (1.0, 0.22, 0.22),
}


def _add_line(
    scn: mujoco.MjvScene,
    p0: np.ndarray,
    p1: np.ndarray,
    width: float,
    rgba: tuple[float, float, float, float],
    geom_type: int = int(mujoco.mjtGeom.mjGEOM_LINE),
) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        g,
        geom_type,
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        _MAT_IDENTITY,
        np.asarray(rgba, dtype=np.float32),
    )
    line_width = max(1.5, float(width) * 650.0) if geom_type == int(mujoco.mjtGeom.mjGEOM_LINE) else float(width)
    mujoco.mjv_connector(g, geom_type, line_width, np.asarray(p0, dtype=np.float64), np.asarray(p1, dtype=np.float64))
    scn.ngeom += 1


def _add_sphere(
    scn: mujoco.MjvScene,
    pos: np.ndarray,
    radius: float,
    rgba: tuple[float, float, float, float],
) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        g,
        int(mujoco.mjtGeom.mjGEOM_SPHERE),
        np.array([radius, 0.0, 0.0], dtype=np.float64),
        np.asarray(pos, dtype=np.float64),
        _MAT_IDENTITY,
        np.asarray(rgba, dtype=np.float32),
    )
    scn.ngeom += 1


class SentryVisualizer:
    """Maintains ring-buffered 3D sight-line trail and renders overlay geoms each frame."""

    def __init__(
        self,
        model: mujoco.MjModel,
        small_yaw_min_rel: float,
        small_yaw_max_rel: float,
        trail_len: int = 180,
        ray_range_m: float = 2.4,
    ) -> None:
        self.muzzle_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "muzzle_site")
        # All shipped models share joint names, but the URDF models use
        # base_link / large_yaw_link instead of chassis / big_yaw.
        by_joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "big_yaw_joint")
        self.small_yaw_joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "small_yaw_joint")
        self.big_yaw_body_id = int(model.jnt_bodyid[by_joint])
        self.chassis_body_id = int(model.body_parentid[self.big_yaw_body_id])
        self.small_yaw_min_rel = float(small_yaw_min_rel)
        self.small_yaw_max_rel = float(small_yaw_max_rel)
        self.ray_range_m = float(ray_range_m)

        # Each entry: (point_3d, is_forward_scan)
        self.trail: collections.deque[tuple[np.ndarray, bool]] = collections.deque(maxlen=trail_len)
        self._last_sample_t = -1.0

    def reset(self) -> None:
        self.trail.clear()
        self._last_sample_t = -1.0

    def update_trail(self, data: mujoco.MjData, sim_time_s: float, head_yaw_rate: float) -> None:
        if self.muzzle_site_id < 0:
            return
        if self._last_sample_t >= 0.0 and (sim_time_s - self._last_sample_t) < 0.015:
            return
        self._last_sample_t = sim_time_s
        origin = data.site_xpos[self.muzzle_site_id].copy()
        rot = data.site_xmat[self.muzzle_site_id].reshape(3, 3)
        fwd = rot[:, 0]
        tip = origin + self.ray_range_m * fwd
        self.trail.append((tip, head_yaw_rate >= 0.0))

    def render(
        self,
        scn: mujoco.MjvScene,
        data: mujoco.MjData,
        small_yaw_rel: float,
        target_yaw_rad: float,
        target_pitch_rad: float,
        soft_limits_enabled: bool,
        ballistics_state: dict | None = None,
    ) -> None:
        scn.ngeom = 0

        # 1. Muzzle live sightline + 3D trajectory trail (forward=cyan/green, reverse=orange/magenta)
        if self.muzzle_site_id >= 0:
            origin = data.site_xpos[self.muzzle_site_id]
            rot = data.site_xmat[self.muzzle_site_id].reshape(3, 3)
            tip = origin + self.ray_range_m * rot[:, 0]
            _add_line(scn, origin, tip, 0.0025, (0.2, 0.95, 0.4, 0.85))

            pts = list(self.trail)
            for i in range(1, len(pts)):
                p0, _ = pts[i - 1]
                p1, fwd_scan = pts[i]
                alpha = 0.20 + 0.75 * (i / len(pts))
                rgba = (0.10, 0.90, 0.75, alpha) if fwd_scan else (1.00, 0.42, 0.15, alpha)
                _add_line(scn, p0, p1, 0.004, rgba)

            # Target sphere & reference sightline
            cp = math.cos(target_pitch_rad)
            t_dir = np.array(
                [
                    cp * math.cos(target_yaw_rad),
                    cp * math.sin(target_yaw_rad),
                    -math.sin(target_pitch_rad),
                ],
                dtype=np.float64,
            )
            target_pt = origin + self.ray_range_m * t_dir
            _add_sphere(scn, target_pt, 0.042, (1.0, 0.18, 0.25, 0.90))
            _add_line(scn, origin, target_pt, 0.0018, (1.0, 0.25, 0.30, 0.45))

        # 2. Chassis heading dial ring (z = 0.03 m above floor)
        if self.chassis_body_id >= 0:
            c_pos = data.xpos[self.chassis_body_id]
            c_rot = data.xmat[self.chassis_body_id].reshape(3, 3)
            c_yaw = math.atan2(c_rot[1, 0], c_rot[0, 0])
            z_ring = 0.035
            R_dial = 0.44
            n_seg = 36
            for k in range(n_seg):
                a0 = c_yaw + 2.0 * math.pi * k / n_seg
                a1 = c_yaw + 2.0 * math.pi * (k + 1) / n_seg
                p0 = np.array([c_pos[0] + R_dial * math.cos(a0), c_pos[1] + R_dial * math.sin(a0), z_ring])
                p1 = np.array([c_pos[0] + R_dial * math.cos(a1), c_pos[1] + R_dial * math.sin(a1), z_ring])
                is_major = (k % 3) == 0
                rgba = (0.85, 0.88, 0.95, 0.65) if is_major else (0.45, 0.52, 0.65, 0.40)
                _add_line(scn, p0, p1, 0.003, rgba)
                if is_major:
                    tick_len = 0.055 if (k % 9) == 0 else 0.03
                    pt_in = np.array(
                        [c_pos[0] + (R_dial - tick_len) * math.cos(a0), c_pos[1] + (R_dial - tick_len) * math.sin(a0), z_ring]
                    )
                    _add_line(scn, pt_in, p0, 0.003, (0.95, 0.85, 0.30, 0.75) if k == 0 else rgba)
            # Chassis forward arrow
            arr_start = np.array([c_pos[0], c_pos[1], z_ring])
            arr_end = np.array([c_pos[0] + (R_dial + 0.14) * math.cos(c_yaw), c_pos[1] + (R_dial + 0.14) * math.sin(c_yaw), z_ring])
            _add_line(scn, arr_start, arr_end, 0.005, (0.15, 0.90, 1.0, 0.85))

        # 3. Small-Yaw limit sector fan in Big-Yaw carrier frame
        if self.big_yaw_body_id >= 0:
            b_pos = data.xanchor[self.small_yaw_joint_id]
            b_rot = data.xmat[self.big_yaw_body_id].reshape(3, 3)
            b_yaw = math.atan2(b_rot[1, 0], b_rot[0, 0])
            z_fan = b_pos[2] + 0.065
            R_fan = 0.36
            center = np.array([b_pos[0], b_pos[1], z_fan])

            lo = self.small_yaw_min_rel if soft_limits_enabled else -math.pi
            hi = self.small_yaw_max_rel if soft_limits_enabled else math.pi

            # Boundary spokes
            if soft_limits_enabled:
                for ang, col, label in [
                    (lo, (1.0, 0.45, 0.12, 1.0), f"R {lo:+.4f}"),
                    (hi, (0.2, 0.65, 1.0, 1.0), f"L {hi:+.4f}"),
                    (0.0, (0.8, 0.8, 0.8, 0.65), ""),
                ]:
                    w_ang = b_yaw + ang
                    edge = np.array([b_pos[0] + R_fan * math.cos(w_ang), b_pos[1] + R_fan * math.sin(w_ang), z_fan])
                    _add_line(scn, center, edge, 0.004, col, int(mujoco.mjtGeom.mjGEOM_CAPSULE))
                    if label:
                        _add_sphere(scn, edge, 0.006, col)
                        scn.geoms[scn.ngeom - 1].label = label
                # Firmware allocator removes margin + tolerance from EACH end.
                for ang in (lo + 0.042, hi - 0.042):
                    direction = np.array([math.cos(b_yaw + ang), math.sin(b_yaw + ang), 0.0])
                    _add_line(scn, center + 0.85 * R_fan * direction,
                              center + 1.08 * R_fan * direction, 0.003,
                              (1.0, 0.95, 0.3, 1.0), int(mujoco.mjtGeom.mjGEOM_CAPSULE))

            # Arc along [lo, hi]
            steps = 20
            for i in range(steps):
                a0 = b_yaw + lo + (hi - lo) * i / steps
                a1 = b_yaw + lo + (hi - lo) * (i + 1) / steps
                p0 = np.array([b_pos[0] + R_fan * math.cos(a0), b_pos[1] + R_fan * math.sin(a0), z_fan])
                p1 = np.array([b_pos[0] + R_fan * math.cos(a1), b_pos[1] + R_fan * math.sin(a1), z_fan])
                _add_line(scn, p0, p1, 0.003, (1.0, 0.70, 0.20, 0.65) if soft_limits_enabled else (0.4, 0.7, 1.0, 0.35))

            # Current Small-Yaw needle inside the fan
            near_limit = soft_limits_enabled and (
                (small_yaw_rel - lo) < 0.05 or (hi - small_yaw_rel) < 0.05
            )
            sy_ang = b_yaw + small_yaw_rel
            sy_tip = np.array([b_pos[0] + (R_fan * 1.1) * math.cos(sy_ang), b_pos[1] + (R_fan * 1.1) * math.sin(sy_ang), z_fan])
            _add_line(scn, center, sy_tip, 0.0055, (1.0, 0.15, 0.15, 0.95) if near_limit else (0.25, 1.0, 0.45, 0.95))

        if ballistics_state:
            for p0, p1 in ballistics_state.get("trails", ()):
                _add_line(scn, np.asarray(p0, dtype=np.float64), np.asarray(p1, dtype=np.float64),
                          0.0035, (0.85, 1.0, 0.25, 0.85))
            for x, y, z, kind, age in ballistics_state.get("impacts", ()):
                rgb = _IMPACT_COLORS[kind]
                _add_sphere(scn, np.array([x, y, z], dtype=np.float64), 0.032 - 0.014 * age,
                            (*rgb, 0.90 * (1.0 - age)))


class HILViewer:
    """Latest-state UDP display; OpenGL and overlay work never hold the HIL loop."""

    def __init__(self, model_path: str, min_rel: float, max_rel: float) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.setblocking(False)
        self.addr = None
        self.texts = None
        env = os.environ.copy()
        # Interactive viewer always uses desktop GLFW even when HIL uses EGL offscreen.
        env.pop("MUJOCO_GL", None)
        # Mesa's default llvmpipe pool can monopolize CPUs on WSL. These limits
        # apply only to the display process, including its small numpy workload.
        env.setdefault("LP_NUM_THREADS", "2")
        env["OPENBLAS_NUM_THREADS"] = "1"
        self.proc = subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve()), "--hil-viewer", model_path,
             str(self.sock.getsockname()[1]), str(min_rel), str(max_rel)], env=env)

    def is_running(self) -> bool:
        return self.proc.poll() is None

    def poll_keys(self) -> list[int]:
        keys = []
        while True:
            try:
                packet, self.addr = self.sock.recvfrom(1024)
            except BlockingIOError:
                break
            event = json.loads(packet)
            if "keycode" in event:
                keys.append(event["keycode"])
        return keys

    def set_texts(self, texts) -> None:
        self.texts = (int(texts[0]), int(texts[1]), texts[2], texts[3])

    def publish(self, data: mujoco.MjData, ballistics_state: dict | None = None) -> None:
        if self.addr is not None:
            packet = {"t": float(data.time), "qpos": data.qpos.tolist(),
                      "qvel": data.qvel.tolist(), "texts": self.texts}
            if data.mocap_pos.size > 0:
                packet["mocap_pos"] = data.mocap_pos.tolist()
                packet["mocap_quat"] = data.mocap_quat.tolist()
            if ballistics_state is not None:
                packet["ballistics"] = ballistics_state
            try:
                self.sock.sendto(json.dumps(packet).encode(), self.addr)
            except BlockingIOError:
                pass  # An old display frame has no control-loop value.

    def close(self) -> None:
        if self.is_running():
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.sock.close()


def _hil_viewer_main() -> None:
    from mujoco import viewer as mj_viewer

    model_path, port, lo, hi = sys.argv[2:]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.connect(("127.0.0.1", int(port)))
    sock.setblocking(False)
    model = mujoco.MjModel.from_xml_path(model_path)
    model.vis.quality.shadowsize = 0
    model.vis.quality.offsamples = 0
    data = mujoco.MjData(model)
    vis = SentryVisualizer(model, float(lo), float(hi))
    sy_qpos = int(model.jnt_qposadr[vis.small_yaw_joint_id])
    def key_callback(keycode):
        sock.send(json.dumps({"keycode": keycode}).encode())

    with mj_viewer.launch_passive(model, data, key_callback=key_callback) as viewer:
        if model.nmocap > 0:
            viewer.cam.distance = 4.6
            viewer.cam.azimuth = 142.0
            viewer.cam.elevation = -18.0
            viewer.cam.lookat[:] = [1.5, 0.0, 0.35]
        else:
            viewer.cam.distance = 2.6
            viewer.cam.azimuth = 135.0
            viewer.cam.elevation = -22.0
            viewer.cam.lookat[:] = [0.0, 0.0, 0.35]
        sock.send(b'{"ready":true}')
        frame_interval = 1 / 20
        last_frame = time.monotonic()
        last_time = -1.0
        peak_delta = 0.0
        while viewer.is_running():
            packet = None
            while True:
                try:
                    packet = sock.recv(65536)
                except BlockingIOError:
                    break
            if packet is not None:
                state = json.loads(packet)
                data.qpos[:] = state["qpos"]
                data.qvel[:] = state["qvel"]
                if "mocap_pos" in state and data.mocap_pos.size > 0:
                    data.mocap_pos[:] = state["mocap_pos"]
                    data.mocap_quat[:] = state["mocap_quat"]
                data.time = state["t"]
                mujoco.mj_forward(model, data)
                if data.time < last_time:
                    vis.reset()
                    peak_delta = 0.0
                last_time = data.time
                peak_delta = max(peak_delta, float(data.qpos[sy_qpos]))
                rot = data.site_xmat[vis.muzzle_site_id].reshape(3, 3)
                head_yaw = math.atan2(rot[1, 0], rot[0, 0])
                head_pitch = -math.asin(float(np.clip(rot[2, 0], -1.0, 1.0)))
                vis.update_trail(data, data.time, float(data.sensor("head_imu_gyro").data[2]))
                ball_state = state.get("ballistics")
                if state["texts"]:
                    font, grid, left, right = state["texts"]
                    left += "\nDisplayed delta peak"
                    right += f"\n{peak_delta:+.4f} rad (since reset)"
                    if ball_state and "stats" in ball_state:
                        shots, hits, chassis = ball_state["stats"]
                        rate = (100.0 * hits / shots) if shots else 0.0
                        left += "\nScoring (plate/shots)"
                        right += f"\n{hits}/{shots} ({rate:.1f}%) | body {chassis}"
                    viewer.set_texts((font, grid, left, right))
                with viewer.lock():
                    vis.render(viewer.user_scn, data, float(data.qpos[sy_qpos]),
                               head_yaw, head_pitch, True, ballistics_state=ball_state)
            viewer.sync()
            last_frame += frame_interval
            time.sleep(max(0.0, last_frame - time.monotonic()))
            last_frame = max(last_frame, time.monotonic() - frame_interval)


if __name__ == "__main__":
    _hil_viewer_main()
