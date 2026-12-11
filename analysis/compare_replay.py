#!/usr/bin/env python3
"""Align HIL telemetry with a real run and compare responses at 100 Hz."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


RATE = 100.0


def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError(f"Empty CSV: {path}")
    return rows


def column(rows, name):
    return np.array([float(row[name]) for row in rows])


def align(st, sv, rt, rv, coarse):
    """Positive offset means sim t = real-relative t + offset.

    Use the first active RC mode as the coarse origin, when available, to
    exclude SAFE boot. Search the requested +/-3 s about that origin.
    Each lag uses only its true overlap, with independent mean removal.
    """
    offsets = coarse + np.arange(-300, 301) / RATE
    scores = np.full(len(offsets), -np.inf)
    for i, offset in enumerate(offsets):
        lo = max(rt[0], st[0] - offset, 0.0)
        hi = min(rt[-1], st[-1] - offset)
        if hi - lo < 2.0:
            continue
        grid = np.arange(lo, hi, 1.0 / RATE)
        a = np.interp(grid + offset, st, sv)
        b = np.interp(grid, rt, rv)
        a -= a.mean()
        b -= b.mean()
        norm = np.linalg.norm(a) * np.linalg.norm(b)
        if norm > 0:
            scores[i] = np.dot(a, b) / norm
    best = int(np.argmax(scores))
    if not np.isfinite(scores[best]):
        raise ValueError("Insufficient overlap or velocity variation for cross-correlation")
    alternatives = scores[np.abs(offsets - offsets[best]) > 0.1]
    return float(offsets[best]), float(scores[best]), float(np.max(alternatives)), best in (0, len(scores) - 1)


def spectrum(values):
    """Band RMS = sqrt(integrated one-sided FFT power), in deg/s."""
    n = len(values)
    frequency = np.fft.rfftfreq(n, 1.0 / RATE)
    power = np.abs(np.fft.rfft(values - np.mean(values)) / n) ** 2
    power[1:] *= 2.0
    if n % 2 == 0:
        power[-1] *= 0.5
    bounds = [("<1", 0, 1), ("1-2", 1, 2), ("2-5", 2, 5),
              ("5-10", 5, 10), (">10", 10, np.inf)]
    bands = {label: float(np.sqrt(power[(frequency >= lo) & (frequency < hi)].sum()))
             for label, lo, hi in bounds}
    peaks = [i for i in range(1, len(power) - 1)
             if power[i] > power[i - 1] and power[i] >= power[i + 1]]
    peaks.sort(key=lambda i: power[i], reverse=True)
    return bands, [float(frequency[i]) for i in peaks[:5]]


def error_deg(target, response):
    return (target - response + 180.0) % 360.0 - 180.0


def rms(values):
    return float(np.sqrt(np.mean(values ** 2)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--real", required=True, type=Path)
    parser.add_argument("--sim", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--json", required=True, type=Path)
    args = parser.parse_args()
    real, sim = read_csv(args.real), read_csv(args.sim)
    rt = column(real, "t_s")
    real_origin = float(rt[0])
    rt -= real_origin
    st = column(sim, "t")
    sy = np.rad2deg(np.unwrap(column(sim, "head_yaw")))
    ry = np.rad2deg(np.unwrap(np.deg2rad(column(real, "yaw_rx_deg"))))
    sv = np.rad2deg(column(sim, "head_yaw_rate"))
    rv = column(real, "yaw_rx_vel_dps")
    sp = np.rad2deg(column(sim, "head_pitch"))
    rp = column(real, "pitch_rx_deg")
    sim_valid = np.isfinite(st) & np.isfinite(sy) & np.isfinite(sv) & np.isfinite(sp)
    real_valid = np.isfinite(rt) & np.isfinite(ry) & np.isfinite(rv) & np.isfinite(rp)
    for name in ("yaw_mpc_deg", "yaw_ref_deg"):
        real_valid &= np.isfinite(column(real, name))
    st, sy, sv, sp = [a[sim_valid] for a in (st, sy, sv, sp)]
    rt, ry, rv, rp = [a[real_valid] for a in (rt, ry, rv, rp)]
    if np.any(np.diff(st) <= 0) or np.any(np.diff(rt) <= 0):
        raise ValueError("CSV timestamps must increase strictly (reset runs must be split)")
    # SAFE boot is not part of the recorded command stream. This coarse origin
    # leaves the +/-3 s scan to estimate replay startup plus response latency.
    coarse = 0.0
    active = [float(row["t"]) for row in sim if row.get("mode", "SAFE") != "SAFE"]
    if active:
        coarse = active[0]
    offset, correlation, alternative, boundary = align(st, sv, rt, rv, coarse)
    lo = max(rt[0], st[0] - offset, 0.0)
    hi = min(rt[-1], st[-1] - offset)
    grid = np.arange(lo, hi, 1.0 / RATE)
    sim_yaw, sim_vel, sim_pitch = [np.interp(grid + offset, st, a) for a in (sy, sv, sp)]
    real_yaw, real_vel, real_pitch = [np.interp(grid, rt, a) for a in (ry, rv, rp)]
    real_cmd = np.interp(grid, rt, column(real, "yaw_mpc_deg")[real_valid])
    real_ref = np.interp(grid, rt, column(real, "yaw_ref_deg")[real_valid])
    command = real_cmd
    method = "aligned_real_yaw_mpc_deg_fallback"
    # Command echoes, if present, must describe the actual transmitted command.
    for name, scale in (("yaw_cmd_deg", 1.0), ("yaw_cmd", 180.0 / np.pi),
                        ("command_yaw", 180.0 / np.pi)):
        if name in sim[0]:
            command = np.interp(grid + offset, st, column(sim, name)[sim_valid] * scale)
            method = f"sim_telemetry_{name}"
            break
    sim_error = error_deg(command, sim_yaw)
    real_cmd_error = error_deg(real_cmd, real_yaw)
    real_ref_error = error_deg(real_ref, real_yaw)
    sim_ref_error = error_deg(real_ref, sim_yaw)
    sim_bands, sim_peaks = spectrum(sim_vel)
    real_bands, real_peaks = spectrum(real_vel)
    report = {
        "alignment": {
            "offset_s": offset,
            "convention": "sim_t = (real_t_s - real_origin_t_s) + offset_s",
            "real_origin_t_s": real_origin,
            "coarse_active_mode_origin_s": coarse,
            "residual_offset_s": offset - coarse,
            "search_half_width_s": 3.0,
            "correlation": correlation,
            "alternative_peak_correlation_outside_100ms": alternative,
            "peak_margin": correlation - alternative,
            "search_boundary_peak": boundary,
            "overlap_duration_s": float(hi - lo),
            "samples": len(grid), "resample_hz": RATE,
        },
        "yaw_std_deg": {"sim": float(np.std(sim_yaw)), "real": float(np.std(real_yaw))},
        "yaw_vel_std_dps": {"sim": float(np.std(sim_vel)), "real": float(np.std(real_vel))},
        "ref_rx_error_rms_deg": {"sim": rms(sim_error), "real": rms(real_ref_error)},
        "ref_rx_error_method": {
            "sim": method, "real": "aligned_real_yaw_ref_deg_minus_yaw_rx_deg",
            "note": "Requested sim ref_rx metric uses replay command; see yaw_ref_rx for target-reference comparison.",
        },
        "cmd_rx_error_rms_deg": {"sim": rms(sim_error), "real": rms(real_cmd_error)},
        "yaw_ref_rx_error_rms_deg": {"sim": rms(sim_ref_error), "real": rms(real_ref_error)},
        "yaw_vel_band_energy_dps": {"sim": sim_bands, "real": real_bands},
        "band_energy_method": "sqrt(sum one-sided rfft bin power), mean removed; units deg/s RMS; Nyquist 50 Hz",
        "dominant_freqs_hz": {"sim": sim_peaks, "real": real_peaks},
        "pitch_mean_deg": {"sim": float(np.mean(sim_pitch)), "real": float(np.mean(real_pitch))},
        "real_reference_values": {
            "yaw_std_deg": 1.33, "yaw_vel_std_dps": 31.94,
            "yaw_ref_rx_error_rms_deg": 0.94, "cmd_rx_error_rms_deg": 0.31,
            "reference_frequency_hz": 3.82, "reference_peak_to_peak_deg": 7.0,
            "pitch_mean_deg": -4.57,
        },
    }
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    relative = grid - grid[0]
    for ax, a, b, label in zip(axes, (sim_yaw, sim_vel, sim_error, sim_pitch),
                              (real_yaw, real_vel, real_cmd_error, real_pitch),
                              ("Yaw (deg)", "Yaw velocity (deg/s)", "Command - yaw (deg)", "Pitch (deg)")):
        ax.plot(relative, b, label="Real", alpha=0.8, linewidth=0.9)
        ax.plot(relative, a, label="HIL", alpha=0.8, linewidth=0.9)
        ax.set_ylabel(label)
        ax.grid(alpha=0.25)
        ax.legend(loc="upper right")
    axes[-1].set_xlabel("Aligned relative time (s)")
    fig.suptitle(f"Replay comparison: offset={offset:+.3f}s, correlation={correlation:.4f}")
    fig.tight_layout()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=150)
    plt.close(fig)
    args.json.parent.mkdir(parents=True, exist_ok=True)
    args.json.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    print(f"对齐偏移 {offset:+.3f} s，归一化互相关 {correlation:.4f}，次峰 {alternative:.4f}，共有 {hi-lo:.2f} s")
    print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
    print(f"PNG: {args.out}\nJSON: {args.json}")


if __name__ == "__main__":
    main()
