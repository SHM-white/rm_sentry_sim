"""Summarize recorded HIL runs; does not launch or retry experiments."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def summarize(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]
         if k not in ("mode", "rc_spin", "rc_fire")}
    t, delta = d["t"], d["small_yaw_rel"]
    v = d["big_yaw_vel"] + d["chassis_wz"]
    peak = np.maximum.accumulate(delta)
    returns = np.flatnonzero((peak > 0.05) & (delta < peak - 0.05))
    reached = np.flatnonzero(delta >= 0.885)
    result = {"csv": str(path), "duration_s": float(t[-1]),
              "first_limit_s": float(t[reached[0]]) if reached.size else None,
              "first_limit_wall_s": float(d["sim_wall_ms"][reached[0]] / 1000) if reached.size else None,
              "delta_min_rad": float(delta.min()), "delta_max_rad": float(delta.max()),
              "modes_after_3s": sorted({r["mode"] for r in rows if float(r["t"]) >= 3}),
              "first_return": None, "settled_s": None, "settled_wall_s": None, "settled_delta_rad": None}
    if returns.size:
        k = int(returns[0])
        p = int(np.argmax(delta[:k + 1]))
        result["first_return"] = {"peak_t_s": float(t[p]), "peak_delta_rad": float(delta[p]),
                                  "peak_wall_s": float(d["sim_wall_ms"][p] / 1000),
                                  "drop_0_05_t_s": float(t[k]),
                                  "encoder_delta_at_peak_rad": float(d["small_yaw_enc_rel"][p] - 0.35)}
        # Recovery = speed remains below 0.08 rad/s for the following 0.5 s.
        n = int(round(0.5 / np.median(np.diff(t))))
        quiet = np.convolve((np.abs(v) < 0.08).astype(int), np.ones(n, dtype=int), "valid") == n
        settled = np.flatnonzero(quiet & (t[:len(quiet)] > t[k]))
        if settled.size:
            result["settled_s"] = float(t[settled[0]])
            result["settled_wall_s"] = float(d["sim_wall_ms"][settled[0]] / 1000)
            result["settled_delta_rad"] = float(delta[settled[0]])
    result["first_cycle_reached_positive_limit"] = bool(
        returns.size and reached.size and reached[0] < returns[0])
    result["max_abs_rc_yaw"] = float(np.max(np.abs(d["rc_yaw_norm"])))
    result["encoder_delta_error_rms_rad"] = float(np.sqrt(np.mean(
        (d["small_yaw_enc_rel"] - 0.35 - delta) ** 2)))
    # Old CSV has only millisecond wall timestamps, recorded before pacing.
    lag = np.maximum(0, d.get("wall_lag_ms", d["sim_wall_ms"] - 1000*t))
    result["wall_lag_ms"] = dict(zip(("p50", "p99", "max"), map(float, np.percentile(lag, [50, 99, 100]))))
    result["wall_offset_end_ms"] = float(d["sim_wall_ms"][-1] - 1000*t[-1])
    if "feedback_gap_ms" in d:
        result["feedback_gap_window_ms"] = dict(zip(("p50", "p99", "max"), map(
            float, np.percentile(d["feedback_gap_ms"], [50, 99, 100]))))
    if "feedback_skipped" in d:
        result["feedback_skipped"] = int(d["feedback_skipped"][-1])
    result["negative_calibration_limit_crossed"] = bool(np.any(delta < -0.2733))
    result["manual_180s_acceptance"] = bool(
        t[-1] >= 180 - 1e-6 and result["first_cycle_reached_positive_limit"]
        and result["modes_after_3s"] == ["MANUAL"] and result["max_abs_rc_yaw"] == 0
        and not result["negative_calibration_limit_crossed"])
    negative_hit = np.flatnonzero(delta <= -0.228)
    result["first_negative_usable_neighborhood_s"] = float(t[negative_hit[0]]) if negative_hit.size else None
    result["world_rate_max_abs_after_3s"] = float(np.max(np.abs(v[t >= 3])))
    result["world_rate_mean_5_20s"] = float(np.mean(v[(t >= 5) & (t < 20)]))
    result["world_rate_mean_60_90s"] = float(np.mean(v[(t >= 60) & (t < 90)])) if t[-1] >= 90 else None
    if "bug2" in path.stem:
        m = (t >= 16) & (t < 20)
        y = v[m] - np.mean(v[m])
        freq = np.fft.rfftfreq(len(y), np.median(np.diff(t)))
        power = np.abs(np.fft.rfft(y * np.hanning(len(y))))
        band = (freq >= 1) & (freq <= 3)
        result["tail_peak_hz"] = float(freq[band][np.argmax(power[band])])
        result["tail_peak_abs_rad_s"] = float(np.max(np.abs(y)))
        tail = np.flatnonzero((t >= 16) & (np.abs(v) > 0.05))
        result["tail_last_over_0_05_s_after_release"] = float(t[tail[-1]] - 16) if tail.size else 0.0
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="+", type=Path)
    args = parser.parse_args()
    for path in args.csv:
        result = summarize(path)
        path.with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result))
