"""Asynchronous MuJoCo offscreen renderer and Unix-socket BGR8 frame publisher."""

from __future__ import annotations

import errno
import multiprocessing
import os
from pathlib import Path
import queue
import signal
import socket
import struct
import threading
import time

import numpy as np


HEADER = struct.Struct("<IIIIQQ")
MAGIC = 0x524D4341


class _FrameSlot:
    """One replaceable snapshot. A single lock protects the arrays and metadata."""

    def __init__(self, ctx, model):
        self.pose_lock = ctx.Lock()
        self.pose_cond = ctx.Condition(self.pose_lock)
        self.qpos = ctx.Array("d", model.nq, lock=False)
        self.mocap_pos = ctx.Array("d", model.nmocap * 3, lock=False)
        self.mocap_quat = ctx.Array("d", model.nmocap * 4, lock=False)
        self.capture_ns = ctx.Value("Q", 0, lock=False)
        self.has_pending = ctx.Value("i", 0, lock=False)
        self.next_seq = ctx.Value("i", 0, lock=False)
        self.frames_rendered = ctx.Value("i", 0, lock=False)
        self.frames_sent = ctx.Value("i", 0, lock=False)
        self.frames_dropped = ctx.Value("i", 0, lock=False)
        self.stop = ctx.Event()

    def views(self):
        # Construct the NumPy views separately on each side of spawn.
        return (np.frombuffer(self.qpos, dtype=np.float64),
                np.frombuffer(self.mocap_pos, dtype=np.float64).reshape(-1, 3),
                np.frombuffer(self.mocap_quat, dtype=np.float64).reshape(-1, 4))


def _send_frame(slot, listener, client, width, height, seq, capture_ns, payload):
    slot.frames_rendered.value += 1
    header = HEADER.pack(MAGIC, width, height, 3, seq, capture_ns)
    try:
        if client is None:
            client, _ = listener.accept()
            client.settimeout(0.5)
        client.sendall(header)
        client.sendall(payload)
        slot.frames_sent.value += 1
    except OSError:
        if client is not None:
            client.close()
            client = None
        with slot.pose_lock:
            slot.frames_dropped.value += 1
    return client


def _render_loop(slot, startup, camera_name, width, height, pixel_noise_std, seed,
                 *, model=None, listener=None, model_path=None, wid=0, buf=None,
                 buf_free=None, ready_q=None):
    terminating = False
    started = False

    def request_stop(_signum, _frame):
        nonlocal terminating
        terminating = True

    if model_path is not None:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, request_stop)
        os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
        os.environ.setdefault("OMP_NUM_THREADS", "1")
        os.environ.setdefault("MUJOCO_GL", "egl")
        os.environ.setdefault("LP_NUM_THREADS", str(max(2, min(3, (os.cpu_count() or 4) // 4))))

    renderer = client = None
    try:
        import mujoco

        if model_path is not None:
            model = mujoco.MjModel.from_xml_path(str(model_path))
            model.vis.quality.offsamples = 0
            model.vis.quality.shadowsize = 0

        data = mujoco.MjData(model)
        qpos, mocap_pos, mocap_quat = slot.views()
        options = mujoco.MjvOption()
        options.sitegroup[:] = 0  # Hide IMU and muzzle debug markers.
        renderer = mujoco.Renderer(model, height=height, width=width)
        if model_path is not None:
            flags = mujoco.mjtRndFlag
            for flag in (flags.mjRND_SHADOW, flags.mjRND_REFLECTION, flags.mjRND_HAZE,
                         flags.mjRND_FOG, flags.mjRND_SKYBOX):
                renderer.scene.flags[flag] = 0

        rgb_buf = np.empty((height, width, 3), dtype=np.uint8)
        if buf is None:
            bgr = np.empty_like(rgb_buf)
            payload = memoryview(bgr)
        else:
            bgr = np.frombuffer(buf, dtype=np.uint8).reshape(rgb_buf.shape)
        flat = bgr.ravel()
        supports_out = True

        if pixel_noise_std > 0:
            rng = np.random.default_rng(seed + wid if model_path is not None else seed)
            samples = rng.normal(0, pixel_noise_std, flat.size + 65536)
            np.rint(samples, out=samples)
            np.clip(samples, -12, 12, out=samples)
            pos_ring = np.maximum(samples, 0).astype(np.uint8)
            neg_ring = np.maximum(-samples, 0).astype(np.uint8)
            # Cache the upper limit for saturating addition outside the frame loop.
            limit_ring = 255 - pos_ring
            del samples

        startup.put(None)
        started = True
        while not terminating and not slot.stop.is_set():
            # Wait for the previous send before claiming a new pose.
            if buf_free is not None and not buf_free.wait(timeout=0.05):
                continue
            with slot.pose_cond:
                while not slot.has_pending.value and not terminating and not slot.stop.is_set():
                    slot.pose_cond.wait(timeout=0.05)
                if terminating or slot.stop.is_set():
                    break
                data.qpos[:] = qpos
                if model.nmocap:
                    data.mocap_pos[:] = mocap_pos
                    data.mocap_quat[:] = mocap_quat
                seq = slot.next_seq.value
                slot.next_seq.value = seq + 1
                capture_ns = slot.capture_ns.value
                slot.has_pending.value = 0

            mujoco.mj_kinematics(model, data)
            mujoco.mj_camlight(model, data)
            renderer.update_scene(data, camera=camera_name, scene_option=options)
            if supports_out:
                try:
                    renderer.render(out=rgb_buf)
                    rgb = rgb_buf
                except TypeError:
                    supports_out = False
                    rgb = renderer.render()
            else:
                rgb = renderer.render()
            bgr[:, :, 0] = rgb[:, :, 2]
            bgr[:, :, 1] = rgb[:, :, 1]
            bgr[:, :, 2] = rgb[:, :, 0]
            if pixel_noise_std > 0:
                off = int(rng.integers(0, 65536))
                end = off + flat.size
                pos = pos_ring[off:end]
                neg = neg_ring[off:end]
                np.minimum(limit_ring[off:end], flat, out=flat)
                flat += pos
                np.maximum(neg, flat, out=flat)
                flat -= neg

            if ready_q is None:
                client = _send_frame(slot, listener, client, width, height, seq, capture_ns, payload)
            else:
                buf_free.clear()
                ready_q.put((seq, wid, capture_ns))
    except BaseException as exc:
        if started:
            raise
        startup.put(f"{type(exc).__name__}: {exc}")
    finally:
        if client is not None:
            client.close()
        if renderer is not None:
            renderer.close()


class SimCameraServer:
    """Render in spawned processes, or on a single GL thread for in-memory models."""

    def __init__(self, model, camera_name="head_camera", width=1440, height=1080,
                 socket_path="/tmp/rm_sentry_cam.sock", pixel_noise_std=2.0, seed=123,
                 model_path: str | Path | None = None, num_workers=None):
        self.model = model
        self.camera_name = camera_name
        self.width, self.height = width, height
        self.path = Path(socket_path)
        self._closed = False
        self._process = model_path is not None
        ctx = multiprocessing.get_context("spawn") if self._process else multiprocessing.get_context()
        self._slot = _FrameSlot(ctx, model)
        self._qpos, self._mocap_pos, self._mocap_quat = self._slot.views()
        self._listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._inode = None
        self._workers = []
        self._sender = None
        self._bufs = []
        self._buf_free = []
        self._ready_q = None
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

            startup = ctx.Queue() if self._process else queue.Queue()
            args = (self._slot, startup, camera_name, width, height, pixel_noise_std, seed)
            try:
                if self._process:
                    if num_workers is None:
                        num_workers = 2 if (os.cpu_count() or 4) >= 8 else 1
                    else:
                        num_workers = max(1, num_workers)
                    self._bufs = [ctx.RawArray("B", width * height * 3) for _ in range(num_workers)]
                    self._buf_free = [ctx.Event() for _ in range(num_workers)]
                    self._ready_q = ctx.Queue()
                    for wid in range(num_workers):
                        self._buf_free[wid].set()
                        worker = ctx.Process(
                            target=_render_loop, name=f"camera-worker-{wid}", daemon=True,
                            args=args, kwargs=dict(model_path=model_path, wid=wid,
                                                  buf=self._bufs[wid], buf_free=self._buf_free[wid],
                                                  ready_q=self._ready_q),
                        )
                        worker.start()
                        self._workers.append(worker)
                else:
                    worker = threading.Thread(
                        target=_render_loop, name="camera-worker", daemon=True,
                        args=args, kwargs=dict(model=model, listener=self._listener),
                    )
                    worker.start()
                    self._workers.append(worker)
                self._wait_for_startup(startup)
            finally:
                if self._process:
                    startup.close()
            if self._process:
                sender = threading.Thread(target=self._sender_loop, name="camera-sender", daemon=True)
                sender.start()
                self._sender = sender
        except BaseException:
            self.close()
            raise

    def _wait_for_startup(self, startup):
        deadline = time.monotonic() + 10.0
        remaining = len(self._workers)
        while remaining:
            timeout = deadline - time.monotonic()
            if timeout <= 0:
                raise TimeoutError("Camera renderers did not initialize within 10 seconds")
            try:
                error = startup.get(timeout=min(timeout, 0.05))
            except queue.Empty:
                for worker in self._workers:
                    if not worker.is_alive():
                        raise RuntimeError(f"{worker.name} exited during camera initialization")
                continue
            if error is not None:
                raise RuntimeError(f"Camera renderer initialization failed: {error}")
            remaining -= 1

    def _sender_loop(self):
        client = None
        next_send_seq = 0
        pending: dict[int, tuple[int, int]] = {}
        payloads = [memoryview(buf) for buf in self._bufs]
        try:
            while not self._slot.stop.is_set():
                try:
                    seq, wid, capture_ns = self._ready_q.get(timeout=0.05)
                except queue.Empty:
                    continue
                pending[seq] = (wid, capture_ns)
                # With all buffers pending, no worker can still deliver a missing sequence.
                if len(pending) >= len(payloads) and next_send_seq not in pending:
                    next_send_seq = min(pending)
                while next_send_seq in pending and not self._slot.stop.is_set():
                    wid, capture_ns = pending.pop(next_send_seq)
                    try:
                        client = _send_frame(self._slot, self._listener, client, self.width,
                                             self.height, next_send_seq, capture_ns, payloads[wid])
                    finally:
                        self._buf_free[wid].set()
                        next_send_seq += 1
        finally:
            if client is not None:
                client.close()

    def render_and_publish(self, data, capture_monotonic_ns: int | None = None) -> None:
        """Publish only the latest pose, without putting images or arrays on a queue."""
        if capture_monotonic_ns is None:
            capture_monotonic_ns = time.monotonic_ns()
        slot = self._slot
        with slot.pose_cond:
            self._qpos[:] = data.qpos
            if self.model.nmocap:
                self._mocap_pos[:] = data.mocap_pos
                self._mocap_quat[:] = data.mocap_quat
            slot.capture_ns.value = capture_monotonic_ns
            if slot.has_pending.value:
                slot.frames_dropped.value += 1
            else:
                slot.has_pending.value = 1
                slot.pose_cond.notify()

    @property
    def frames_rendered(self):
        return self._slot.frames_rendered.value

    @property
    def frames_sent(self):
        return self._slot.frames_sent.value

    @property
    def frames_dropped(self):
        return self._slot.frames_dropped.value

    def summary(self) -> dict:
        return dict(frames_rendered=self.frames_rendered, frames_sent=self.frames_sent,
                    frames_dropped=self.frames_dropped)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._slot.stop.set()
        with self._slot.pose_cond:
            self._slot.pose_cond.notify_all()
        for free in self._buf_free:
            free.set()
        if self._sender is not None:
            self._sender.join(timeout=2.0)
        for worker in self._workers:
            worker.join(timeout=3.0)
            if self._process and worker.is_alive():
                worker.terminate()
                worker.join(timeout=1.0)
                if worker.is_alive():
                    worker.kill()
                    worker.join()
        if self._ready_q is not None:
            self._ready_q.close()
        self._listener.close()
        try:
            if self._inode is not None and self.path.lstat().st_ino == self._inode:
                self.path.unlink()
        except FileNotFoundError:
            pass
