#!/usr/bin/env python3
"""
Real-Time Matplotlib Telemetry Dashboard subscribing to UDP JSON on 127.0.0.1:9870.

Displays:
  1. World Yaw & Pitch Angles + Tracking Errors
  2. World Yaw & Pitch Angular Velocities + Big-Yaw / Chassis Spin Rates
  3. Small-Yaw Relative Joint Angle & Soft Limits
  4. Motor Output Torques / Currents (Big Yaw, Small Yaw, Pitch)
"""

from __future__ import annotations

import argparse
import collections
import json
import socket

import matplotlib.animation as animation
import matplotlib.pyplot as plt


def main() -> int:
    parser = argparse.ArgumentParser(description="Live UDP telemetry plotter for rm_sentry_sim.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9870)
    parser.add_argument("--window", type=float, default=10.0, help="Rolling window in seconds.")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.host, args.port))
    sock.setblocking(False)

    buf: collections.deque[dict] = collections.deque(maxlen=4000)

    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True)
    fig.suptitle("RM Dual-Yaw + Pitch Sentry Simulation Telemetry", fontsize=13)

    ax_ang, ax_rate = axes[0, 0], axes[0, 1]
    ax_rel, ax_trq = axes[1, 0], axes[1, 1]

    (l_yaw_ref,) = ax_ang.plot([], [], "--", label="yaw_ref (rad)")
    (l_yaw_meas,) = ax_ang.plot([], [], label="head_yaw (rad)")
    (l_pitch_ref,) = ax_ang.plot([], [], "--", label="pitch_ref (rad)")
    (l_pitch_meas,) = ax_ang.plot([], [], label="head_pitch (rad)")
    ax_ang.set_ylabel("World Angle (rad)")
    ax_ang.legend(loc="upper right", fontsize=8)
    ax_ang.grid(True, alpha=0.3)

    (l_wy_meas,) = ax_rate.plot([], [], label="head_wz (rad/s)")
    (l_wy_ref,) = ax_rate.plot([], [], "--", label="ref_wz (rad/s)")
    (l_ch_wz,) = ax_rate.plot([], [], label="chassis_wz (rad/s)")
    (l_by_rate,) = ax_rate.plot([], [], label="big_yaw_cmd (rad/s)")
    ax_rate.set_ylabel("Angular Rate (rad/s)")
    ax_rate.legend(loc="upper right", fontsize=8)
    ax_rate.grid(True, alpha=0.3)

    (l_sy_rel,) = ax_rel.plot([], [], label="small_yaw_rel (rad)")
    (l_yaw_err,) = ax_rel.plot([], [], label="yaw_err (rad)")
    (l_pitch_err,) = ax_rel.plot([], [], label="pitch_err (rad)")
    ax_rel.axhline(0.9309, color="r", linestyle=":", alpha=0.6, label="sy_max")
    ax_rel.axhline(-0.2733, color="r", linestyle=":", alpha=0.6, label="sy_min")
    ax_rel.set_ylabel("Joint / Error (rad)")
    ax_rel.set_xlabel("Sim Time (s)")
    ax_rel.legend(loc="upper right", fontsize=8)
    ax_rel.grid(True, alpha=0.3)

    (l_trq_by,) = ax_trq.plot([], [], label="big_yaw (N*m)")
    (l_cur_sy,) = ax_trq.plot([], [], label="small_yaw (A)")
    (l_trq_p,) = ax_trq.plot([], [], label="pitch (N*m)")
    ax_trq.set_ylabel("Effort (N*m / A)")
    ax_trq.set_xlabel("Sim Time (s)")
    ax_trq.legend(loc="upper right", fontsize=8)
    ax_trq.grid(True, alpha=0.3)

    def _update(_frame: int):
        while True:
            try:
                raw, _ = sock.recvfrom(8192)
                buf.append(json.loads(raw.decode("utf-8")))
            except BlockingIOError:
                break
            except Exception:
                break

        if not buf:
            return ()

        t_max = buf[-1]["t"]
        t_min = t_max - args.window
        data = [d for d in buf if d["t"] >= t_min]
        if not data:
            return ()

        ts = [d["t"] for d in data]
        l_yaw_ref.set_data(ts, [d["yaw_ref"] for d in data])
        l_yaw_meas.set_data(ts, [d["head_yaw"] for d in data])
        l_pitch_ref.set_data(ts, [d["pitch_ref"] for d in data])
        l_pitch_meas.set_data(ts, [d["head_pitch"] for d in data])

        l_wy_meas.set_data(ts, [d["head_yaw_rate"] for d in data])
        l_wy_ref.set_data(ts, [d["yaw_rate_ref"] for d in data])
        l_ch_wz.set_data(ts, [d["chassis_wz"] for d in data])
        l_by_rate.set_data(ts, [d["big_yaw_rate_cmd"] for d in data])

        l_sy_rel.set_data(ts, [d["small_yaw_rel"] for d in data])
        l_yaw_err.set_data(ts, [d["yaw_err"] for d in data])
        l_pitch_err.set_data(ts, [d["pitch_err"] for d in data])

        l_trq_by.set_data(ts, [d["big_yaw_torque"] for d in data])
        l_cur_sy.set_data(ts, [d["small_yaw_current"] for d in data])
        l_trq_p.set_data(ts, [d["pitch_torque"] for d in data])

        for ax in (ax_ang, ax_rate, ax_rel, ax_trq):
            ax.set_xlim(max(0.0, t_max - args.window), max(args.window, t_max + 0.1))
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
        return ()

    _ani = animation.FuncAnimation(fig, _update, interval=50, cache_frame_data=False)
    plt.tight_layout()
    plt.show()
    sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
