#!/usr/bin/env python3
"""
Upper-Computer TinyMPC Trajectory Planner Client over Virtual Serial (AB Protocol).

Implements the exact RM2026-AutoAim TinyMPC formulation (tasks/auto_aim/planner/planner.cpp
& tests/planning/gimbal_mpc_response_test.cpp) and communicates over the 29B/43B 'AB' binary
serial protocol with CRC16-0x8408 at 50~200 Hz (default 100 Hz).
"""

from __future__ import annotations

import argparse
import fcntl
import math
import os
import select
import signal
import struct
import sys
import termios
import time
import tty
from pathlib import Path

import numpy as np
import yaml

DT_MPC = 0.01
HALF_HORIZON = 50
HORIZON = HALF_HORIZON * 2

# CRC16-0x8408 table matching RM2026-AutoAim/tools/crc.cpp & skywalker_code AbProtocol::crc16
def _build_crc16_table() -> list[int]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if (crc & 1) else (crc >> 1)
        table.append(crc)
    return table


_CRC16_TABLE = _build_crc16_table()


def crc16_ab(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc = (crc >> 8) ^ _CRC16_TABLE[(crc ^ b) & 0xFF]
    return crc


def limit_rad(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


class TinyMpc1D:
    """
    Exact Python/NumPy implementation of TinyMPC ADMM for double-integrator axis:
      x_{k+1} = [[1, dt], [0, 1]] x_k + [[0], [dt]] u_k,   |u_k| <= max_acc
    """

    def __init__(
        self,
        q_diag: tuple[float, float],
        r_val: float,
        max_acc: float,
        dt: float = DT_MPC,
        horizon: int = HORIZON,
        max_iter: int = 10,
        rho: float = 1.0,
    ) -> None:
        self.dt = float(dt)
        self.N = int(horizon)
        self.max_iter = int(max_iter)
        self.rho = float(rho)
        self.max_acc = float(max_acc)

        self.A = np.array([[1.0, self.dt], [0.0, 1.0]], dtype=np.float64)
        self.B = np.array([[0.0], [self.dt]], dtype=np.float64)

        Q = np.diag([float(q_diag[0]), float(q_diag[1])])
        R = np.array([[float(r_val)]], dtype=np.float64)

        Q1 = Q + self.rho * np.eye(2)
        R1 = R + self.rho * np.eye(1)
        self.Q1_diag = np.diag(Q1)
        self.R1_diag = np.diag(R1)

        # Solve infinite-horizon DARE via Riccati iteration (matching tiny_precompute_and_set_cache)
        P = Q1.copy()
        K = np.zeros((1, 2), dtype=np.float64)
        for _ in range(1000):
            K_next = np.linalg.solve(R1 + self.B.T @ P @ self.B, self.B.T @ P @ self.A)
            P_next = Q1 + self.A.T @ P @ (self.A - self.B @ K_next)
            if np.max(np.abs(P_next - P)) < 1e-10:
                K, P = K_next, P_next
                break
            K, P = K_next, P_next

        self.Pinf = P
        self.Kinf = K
        self.Quu_inv = float(1.0 / (R1 + self.B.T @ P @ self.B)[0, 0])
        self.AmBKt = (self.A - self.B @ K).T

        # Workspace arrays
        self.x = np.zeros((2, self.N), dtype=np.float64)
        self.u = np.zeros((1, self.N - 1), dtype=np.float64)
        self.v = np.zeros((2, self.N), dtype=np.float64)
        self.vnew = np.zeros((2, self.N), dtype=np.float64)
        self.z = np.zeros((1, self.N - 1), dtype=np.float64)
        self.znew = np.zeros((1, self.N - 1), dtype=np.float64)
        self.g = np.zeros((2, self.N), dtype=np.float64)
        self.y = np.zeros((1, self.N - 1), dtype=np.float64)
        self.p = np.zeros((2, self.N), dtype=np.float64)
        self.d = np.zeros((1, self.N - 1), dtype=np.float64)
        self.q = np.zeros((2, self.N), dtype=np.float64)
        self.r = np.zeros((1, self.N - 1), dtype=np.float64)

    def reset(self) -> None:
        self.x.fill(0.0)
        self.u.fill(0.0)
        self.v.fill(0.0)
        self.vnew.fill(0.0)
        self.z.fill(0.0)
        self.znew.fill(0.0)
        self.g.fill(0.0)
        self.y.fill(0.0)

    def solve(self, x0: np.ndarray, xref: np.ndarray, max_vel: float = 10.0) -> tuple[float, float, float]:
        """
        Solve horizon starting at x0 (shape (2,)) tracking xref (shape (2, N)).
        Returns (pos, vel, acc) at command index HALF_HORIZON.
        """
        self.x[:, 0] = x0
        N = self.N
        dt = self.dt
        rho = self.rho
        BT = self.B.T
        KT = self.Kinf.T
        Quu_inv = self.Quu_inv
        AmBKt = self.AmBKt
        A = self.A
        B = self.B

        for _ in range(self.max_iter):
            # 1. Update linear cost
            self.q = -(xref * self.Q1_diag[:, None]) - rho * (self.vnew - self.g)
            self.r = -rho * (self.znew - self.y)
            self.p[:, N - 1] = -(self.Pinf @ xref[:, N - 1]) - rho * (self.vnew[:, N - 1] - self.g[:, N - 1])

            # 2. Riccati backward pass
            for i in range(N - 2, -1, -1):
                p_next = self.p[:, i + 1]
                r_i = self.r[:, i]
                self.d[0, i] = Quu_inv * (BT @ p_next + r_i)[0]
                self.p[:, i] = self.q[:, i] + AmBKt @ p_next - KT[:, 0] * r_i[0]

            # 3. LQR forward pass
            for i in range(N - 1):
                u_i = -self.Kinf @ self.x[:, i] - self.d[:, i]
                self.u[:, i] = u_i
                self.x[:, i + 1] = A @ self.x[:, i] + B[:, 0] * u_i[0]

            # 4. Slack update (projection onto box constraints)
            self.vnew = self.x + self.g
            self.vnew[1, :] = np.clip(self.vnew[1, :], -max_vel, max_vel)
            self.znew = np.clip(self.u + self.y, -self.max_acc, self.max_acc)

            # 5. Dual update
            self.g += self.x - self.vnew
            self.y += self.u - self.znew
            self.v[:] = self.vnew
            self.z[:] = self.znew

        pos = float(self.x[0, HALF_HORIZON])
        vel = float(self.x[1, HALF_HORIZON])
        acc = float(np.clip(self.u[0, HALF_HORIZON], -self.max_acc, self.max_acc))
        return pos, vel, acc


def _rectangle_point(t: float, width: float, height: float, freq: float, rounding: float = 0.4) -> tuple[float, float, float, float]:
    """
    Rounded-rectangle trajectory matching RM2026-AutoAim/tests/planning/gimbal_mpc_response_test.cpp.
    Returns (yaw, yaw_vel, pitch, pitch_vel).
    """
    if t <= 0.0:
        return -width / 2.0 + width / 2.0 * min(width, height) * 0.0, 0.0, 0.0, 0.0
    r = 0.5 * min(width, height) * max(0.01, min(1.0, rounding))
    horiz = max(0.0, width - 2.0 * r)
    vert = max(0.0, height - 2.0 * r)
    arc = 0.5 * math.pi * r
    lengths = [horiz, arc, vert, arc, horiz, arc, vert, arc]
    perim = 2.0 * (horiz + vert) + 4.0 * arc
    speed = perim * freq
    dist = (speed * t) % perim
    seg = 0
    while seg < 7 and dist >= lengths[seg]:
        dist -= lengths[seg]
        seg += 1
    if (seg & 1) == 0:
        starts = [
            (-width / 2.0 + r, -height / 2.0),
            (width / 2.0, -height / 2.0 + r),
            (width / 2.0 - r, height / 2.0),
            (-width / 2.0, height / 2.0 - r),
        ]
        dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
        k = seg // 2
        py = starts[k][0] + dist * dirs[k][0]
        pp = starts[k][1] + dist * dirs[k][1]
        vy = speed * dirs[k][0]
        vp = speed * dirs[k][1]
    else:
        corner = seg // 2
        centers = [
            (width / 2.0 - r, -height / 2.0 + r),
            (width / 2.0 - r, height / 2.0 - r),
            (-width / 2.0 + r, height / 2.0 - r),
            (-width / 2.0 + r, -height / 2.0 + r),
        ]
        ang = -0.5 * math.pi + corner * 0.5 * math.pi + dist / r
        nx, ny = math.cos(ang), math.sin(ang)
        py = centers[corner][0] + r * nx
        pp = centers[corner][1] + r * ny
        vy = -speed * ny
        vp = speed * nx
    return py, vy, pp, vp


class TrajectoryGenerator:
    """Generates target reference (yaw, yaw_vel, pitch, pitch_vel) at arbitrary time t."""

    def __init__(self, kind: str = "rect", center_yaw: float = 0.35, center_pitch: float = -0.10) -> None:
        self.kind = kind
        self.center_yaw = center_yaw
        self.center_pitch = center_pitch

    def eval(self, t: float) -> tuple[float, float, float, float]:
        if self.kind == "fixed":
            return limit_rad(self.center_yaw), 0.0, self.center_pitch, 0.0
        if self.kind == "sine":
            wy = 2.0 * math.pi * 0.45
            wp = 2.0 * math.pi * 0.70
            ay = 0.55
            ap = 0.18
            yaw = limit_rad(self.center_yaw + ay * math.sin(wy * t))
            yaw_vel = ay * wy * math.cos(wy * t)
            pitch = self.center_pitch + ap * math.sin(wp * t)
            pitch_vel = ap * wp * math.cos(wp * t)
            return yaw, yaw_vel, pitch, pitch_vel
        if self.kind == "orbit":
            # Moving armored target orbiting at R=3.2m around (0,0) at 1.2 rad/s
            omega = 1.2
            R = 3.2
            x = R * math.cos(omega * t)
            y = R * math.sin(omega * t)
            z = 0.35 + 0.15 * math.sin(1.6 * t)
            vx = -R * omega * math.sin(omega * t)
            vy = R * omega * math.cos(omega * t)
            vz = 0.15 * 1.6 * math.cos(1.6 * t)
            r2 = x * x + y * y
            dist = math.sqrt(r2 + z * z)
            yaw = math.atan2(y, x)
            yaw_vel = (x * vy - y * vx) / max(r2, 1e-4)
            pitch = -math.atan2(z, math.sqrt(r2))
            pitch_vel = -vz / max(dist, 1e-4)
            return limit_rad(yaw), yaw_vel, pitch, pitch_vel
        # Default: "rect" matching gimbal_mpc_response_test.cpp (12 deg x 6 deg @ 0.5 Hz)
        w = math.radians(24.0)
        h = math.radians(10.0)
        freq = 0.45
        ramp = 0.8
        dy, vy, dp, vp = _rectangle_point(max(0.0, t), w, h, freq)
        if t < ramp and t > 0.0:
            u = t / ramp
            gain = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            dy *= gain
            dp *= gain
            vy *= gain
            vp *= gain
        elif t <= 0.0:
            dy, vy, dp, vp = 0.0, 0.0, 0.0, 0.0
        return limit_rad(self.center_yaw + dy), vy, self.center_pitch + dp, vp


def open_raw_serial(path: str) -> int:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd, termios.TCSANOW)
    attrs = termios.tcgetattr(fd)
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    flags = fcntl.fcntl(fd, fcntl.F_GETFL)
    fcntl.fcntl(fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)
    return fd


def encode_vision_to_gimbal(
    mode: int,
    yaw: float,
    yaw_vel: float,
    yaw_acc: float,
    pitch: float,
    pitch_vel: float,
    pitch_acc: float,
) -> bytes:
    body = struct.pack(
        "<2sB6f",
        b"AB",
        mode & 0xFF,
        float(yaw),
        float(yaw_vel),
        float(yaw_acc),
        float(pitch),
        float(pitch_vel),
        float(pitch_acc),
    )
    crc = crc16_ab(body)
    return body + struct.pack("<H", crc)


def parse_gimbal_to_vision(buf: bytearray) -> list[dict]:
    frames = []
    while len(buf) >= 2:
        if buf[0] != 0x41:  # 'A'
            del buf[0]
            continue
        if buf[1] != 0x42:  # 'B'
            del buf[0]
            continue
        if len(buf) < 43:
            break
        raw = bytes(buf[:43])
        rx_crc = struct.unpack_from("<H", raw, 41)[0]
        if crc16_ab(raw[:41]) != rx_crc:
            del buf[0]
            continue
        mode, qw, qx, qy, qz, yaw, yaw_vel, pitch, pitch_vel, bspeed, bcount = struct.unpack_from(
            "<B9fH", raw, 2
        )
        frames.append(
            {
                "mode": mode,
                "q": (qw, qx, qy, qz),
                "yaw": yaw,
                "yaw_vel": yaw_vel,
                "pitch": pitch,
                "pitch_vel": pitch_vel,
                "bullet_speed": bspeed,
                "bullet_count": bcount,
            }
        )
        del buf[:43]
    return frames


class MpcPlannerRunner:
    """Reusable MPC planner + AB protocol codec (can run in-process or as standalone CLI)."""

    def __init__(
        self,
        autoaim_cfg_path: Path = Path("/home/shm-white/RM2026-AutoAim/configs/sentry.yaml"),
        trajectory: str = "rect",
        disable_ff: bool = False,
        center_yaw: float = 0.35,
        center_pitch: float = -0.10,
    ) -> None:
        cfg = yaml.safe_load(autoaim_cfg_path.read_text(encoding="utf-8"))
        self.yaw_solver = TinyMpc1D(
            q_diag=(cfg["Q_yaw"][0], cfg["Q_yaw"][1]),
            r_val=cfg["R_yaw"][0],
            max_acc=cfg["max_yaw_acc"],
        )
        self.pitch_solver = TinyMpc1D(
            q_diag=(cfg["Q_pitch"][0], cfg["Q_pitch"][1]),
            r_val=cfg["R_pitch"][0],
            max_acc=cfg["max_pitch_acc"],
        )
        self.fire_thresh = float(cfg.get("fire_thresh", 0.0035))
        self.traj = TrajectoryGenerator(trajectory, center_yaw=center_yaw, center_pitch=center_pitch)
        self.disable_ff = disable_ff

    def step(self, t: float, control: bool = True) -> tuple[bytes, dict]:
        xref_yaw = np.zeros((2, HORIZON), dtype=np.float64)
        xref_pitch = np.zeros((2, HORIZON), dtype=np.float64)
        y0, _, _, _ = self.traj.eval(t - HALF_HORIZON * DT_MPC)
        for i in range(HORIZON):
            ti = t + (i - HALF_HORIZON) * DT_MPC
            yi, vyi, pi, vpi = self.traj.eval(ti)
            xref_yaw[0, i] = limit_rad(yi - y0)
            xref_yaw[1, i] = vyi
            xref_pitch[0, i] = pi
            xref_pitch[1, i] = vpi

        self.yaw_solver.reset()
        y_rel, vy, ay = self.yaw_solver.solve(xref_yaw[:, 0], xref_yaw, max_vel=5.0)
        p_cmd, vp, ap = self.pitch_solver.solve(xref_pitch[:, 0], xref_pitch, max_vel=4.0)
        yaw_cmd = limit_rad(y_rel + y0)

        if self.disable_ff:
            vy, ay, vp, ap = 0.0, 0.0, 0.0, 0.0

        y_ref_now, _, p_ref_now, _ = self.traj.eval(t)
        fire = math.hypot(limit_rad(y_ref_now - yaw_cmd), p_ref_now - p_cmd) < self.fire_thresh
        mode = (2 if fire else 1) if control else 0
        pkt = encode_vision_to_gimbal(mode, yaw_cmd, vy, ay, p_cmd, vp, ap)
        info = {
            "yaw": yaw_cmd,
            "yaw_vel": vy,
            "yaw_acc": ay,
            "pitch": p_cmd,
            "pitch_vel": vp,
            "pitch_acc": ap,
            "ref_yaw": y_ref_now,
            "ref_pitch": p_ref_now,
            "fire": fire,
        }
        return pkt, info


def main() -> int:
    parser = argparse.ArgumentParser(description="Standalone TinyMPC upper-computer client over virtual serial.")
    parser.add_argument("--port", default="/tmp/rm_sentry_mpc", help="Serial port path.")
    parser.add_argument("--rate", type=float, default=100.0, help="MPC publish rate in Hz (50..200).")
    parser.add_argument("--traj", choices=["fixed", "sine", "rect", "orbit"], default="rect")
    parser.add_argument("--center-yaw", type=float, default=0.35)
    parser.add_argument("--center-pitch", type=float, default=-0.10)
    parser.add_argument("--no-ff", action="store_true", help="Zero velocity & acceleration feedforward.")
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("/home/shm-white/RM2026-AutoAim/configs/sentry.yaml"),
    )
    args = parser.parse_args()

    # Wait briefly for virtual serial symlink if launched concurrently
    deadline = time.monotonic() + 5.0
    while not os.path.exists(args.port) and time.monotonic() < deadline:
        time.sleep(0.05)
    if not os.path.exists(args.port):
        print(f"[mpc_client] Serial port not found: {args.port}", file=sys.stderr)
        return 1

    fd = open_raw_serial(args.port)
    planner = MpcPlannerRunner(
        autoaim_cfg_path=args.config,
        trajectory=args.traj,
        disable_ff=args.no_ff,
        center_yaw=args.center_yaw,
        center_pitch=args.center_pitch,
    )

    running = True

    def _stop(_sig: int, _frame: object) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    rx_buf = bytearray()
    latest_fb = None
    tx_count = 0
    rx_count = 0
    period = 1.0 / max(10.0, args.rate)
    t0 = time.monotonic()
    next_tick = t0

    print(f"[mpc_client] Connected to {args.port} @ {args.rate:.1f} Hz | traj={args.traj} | ff={not args.no_ff}")
    try:
        while running:
            now = time.monotonic()
            timeout = max(0.0, min(0.005, next_tick - now))
            rlist, _, _ = select.select([fd], [], [], timeout)
            if rlist:
                try:
                    data = os.read(fd, 4096)
                    if data:
                        rx_buf.extend(data)
                        for fb in parse_gimbal_to_vision(rx_buf):
                            latest_fb = fb
                            rx_count += 1
                except BlockingIOError:
                    pass

            now = time.monotonic()
            if now >= next_tick:
                t_rel = now - t0
                pkt, _ = planner.step(t_rel, control=True)
                try:
                    os.write(fd, pkt)
                    tx_count += 1
                except BlockingIOError:
                    pass
                next_tick += period
                if next_tick < now - period:
                    next_tick = now + period
    finally:
        os.close(fd)
        print(f"[mpc_client] Stopped. tx={tx_count}, rx={rx_count}, last_fb={latest_fb is not None}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
