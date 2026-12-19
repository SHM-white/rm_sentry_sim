"""Asynchronous MuJoCo offscreen renderer and Unix-socket BGR8 frame publisher."""

from __future__ import annotations

import errno
from pathlib import Path
import socket
import struct
import threading
import time

import mujoco
import numpy as np


HEADER = struct.Struct("<IIIIQQ")
MAGIC = 0x524D4341


class SimCameraServer:
    """Renders 1440x1080 frames on a dedicated GL thread so 1 kHz HIL stays real-time."""

    def __init__(self, model, camera_name="head_camera", width=1440, height=1080,
                 socket_path="/tmp/rm_sentry_cam.sock", pixel_noise_std=2.0, seed=123):
        self.model = model
        self.camera_name = camera_name
        self.width, self.height = width, height
        self.path = Path(socket_path)
        self.frames_rendered = self.frames_sent = self.frames_dropped = 0
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        self._ready = threading.Event()
        self._init_error: BaseException | None = None
        self._rng = np.random.default_rng(seed)
        self._noise = None
        if pixel_noise_std > 0:
            samples = self._rng.normal(0, pixel_noise_std, (65536, 16))
            self._noise = np.rint(samples).clip(-255, 255).astype(np.int16)
            self._scratch = np.empty((height, width, 3), np.int16)

        self._listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            if self.path.is_socket():
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
                    probe.setblocking(False)
                    if probe.connect_ex(str(self.path)) == errno.ECONNREFUSED:
                        self.path.unlink()
            self._listener.bind(str(self.path))
            self._inode = self.path.lstat().st_ino
            self._listener.listen(1)
            self._listener.setblocking(False)
        except OSError:
            self._listener.close()
            raise

        self._worker = threading.Thread(target=self._render_and_send_loop, name="camera-worker", daemon=True)
        self._worker.start()
        self._ready.wait(timeout=10.0)
        if self._init_error is not None:
            self.close()
            raise self._init_error

    def render_and_publish(self, data, capture_monotonic_ns: int | None = None) -> None:
        """Snapshot kinematics on the 1 kHz thread (<10 us) and wake the render thread."""
        if capture_monotonic_ns is None:
            capture_monotonic_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        snapshot = (
            data.qpos.copy(),
            data.mocap_pos.copy() if self.model.nmocap > 0 else None,
            data.mocap_quat.copy() if self.model.nmocap > 0 else None,
            capture_monotonic_ns,
        )
        with self._condition:
            if self._pending is not None:
                self.frames_dropped += 1
            self._pending = snapshot
            self._condition.notify()

    def _render_and_send_loop(self) -> None:
        renderer = None
        client = None
        try:
            render_data = mujoco.MjData(self.model)
            options = mujoco.MjvOption()
            options.sitegroup[:] = 0  # Hide IMU and muzzle debug markers.
            renderer = mujoco.Renderer(self.model, height=self.height, width=self.width)
        except BaseException as exc:
            self._init_error = exc
            self._ready.set()
            return
        self._ready.set()

        try:
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._pending is not None or self._closed)
                    if self._closed or self._pending is None:
                        break
                    qpos, mocap_pos, mocap_quat, capture_ns = self._pending
                    self._pending = None

                render_data.qpos[:] = qpos
                if mocap_pos is not None:
                    render_data.mocap_pos[:] = mocap_pos
                    render_data.mocap_quat[:] = mocap_quat
                mujoco.mj_kinematics(self.model, render_data)
                mujoco.mj_camlight(self.model, render_data)
                renderer.update_scene(render_data, camera=self.camera_name, scene_option=options)
                rgb = renderer.render()
                bgr = np.ascontiguousarray(rgb[:, :, ::-1])
                if self._noise is not None:
                    indices = self._rng.integers(65536, size=(bgr.size + 15) // 16, dtype=np.uint16)
                    noise = self._noise[indices].ravel()[:bgr.size].reshape(bgr.shape)
                    np.add(bgr, noise, out=self._scratch)
                    np.clip(self._scratch, 0, 255, out=self._scratch)
                    bgr[:] = self._scratch

                seq = self.frames_rendered
                self.frames_rendered += 1
                header = HEADER.pack(MAGIC, self.width, self.height, 3, seq, capture_ns)
                payload = bgr.tobytes()
                try:
                    if client is None:
                        client, _ = self._listener.accept()
                        client.settimeout(0.5)
                    client.sendall(header)
                    client.sendall(payload)
                    self.frames_sent += 1
                except OSError:
                    if client is not None:
                        client.close()
                        client = None
                    with self._condition:
                        self.frames_dropped += 1
        finally:
            if client is not None:
                client.close()
            if renderer is not None:
                renderer.close()

    def summary(self):
        return dict(frames_rendered=self.frames_rendered, frames_sent=self.frames_sent,
                    frames_dropped=self.frames_dropped)

    def close(self):
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._condition.notify()
        if self.path.is_socket() and self.path.lstat().st_ino == self._inode:
            self.path.unlink(missing_ok=True)
        self._worker.join(timeout=5.0)
        self._listener.close()
