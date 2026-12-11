#!/usr/bin/env python3
"""Analyze existing spin CSVs offline; no simulator or firmware imports."""

import argparse
import csv
import glob
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


SIGNALS = ("big_yaw_vel", "big_yaw_pos", "head_yaw_rate")
REQUIRED = ("t", *SIGNALS, "chassis_wz")
HALF_WINDOW = 0.25
PERIOD = 2.5


def boolean(value):
    value = value.strip().lower()
    if value in ("true", "1", "1.0"):
        return True
    if value in ("false", "0", "0.0"):
        return False
    raise ValueError(f"invalid rc_spin value: {value!r}")


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        missing = set(REQUIRED) - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f"missing CSV columns: {sorted(missing)}")
        rows = list(reader)
    if len(rows) < 16:
        raise ValueError("need at least 16 telemetry samples")
    data = {key: np.asarray([float(row[key]) for row in rows]) for key in REQUIRED}
    if "rc_yaw_norm" in rows[0]:
        data["rc_yaw_norm"] = np.asarray([float(row["rc_yaw_norm"]) for row in rows])
    if any(not np.all(np.isfinite(values)) for values in data.values()):
        raise ValueError("CSV contains non-finite values")
    if np.any(np.diff(data["t"]) <= 0):
        raise ValueError("t must be strictly increasing (one uninterrupted run)")
    if "rc_spin" in rows[0]:
        data["rc_spin"] = np.asarray([boolean(row["rc_spin"]) for row in rows])
    return data


def detrend(values):
    """Remove a local straight line, including its mean."""
    x = np.linspace(-1.0, 1.0, len(values))
    slope, offset = np.polyfit(x, values, 1)
    return values - (slope * x + offset)


def spectrum_metrics(values, dt):
    residual = detrend(values)
    n = len(values)
    taper = np.hanning(n)
    transformed = np.fft.rfft(residual * taper)
    frequency = np.fft.rfftfreq(n, dt)
    band = (frequency >= 5.0 - 1e-9) & (frequency <= 50.0 + 1e-9)
    # One-sided Parseval energy, normalized for the Hann window's power.
    weights = np.full(len(transformed), 2.0)
    weights[0] = 1.0
    if n % 2 == 0:
        weights[-1] = 1.0
    power = np.sum(weights[band] * np.abs(transformed[band]) ** 2)
    rms = np.sqrt(power / (n * np.sum(taper ** 2)))
    # Untapered inverse FFT gives a time-domain bandpass for p2p and crossings.
    bandpassed = np.fft.irfft(np.fft.rfft(residual) * band, n=n)
    nonzero = np.sign(bandpassed)
    nonzero = nonzero[nonzero != 0]
    crossings = int(np.count_nonzero(nonzero[1:] != nonzero[:-1]))
    return {"hf_rms": float(rms), "p2p": float(np.ptp(residual)),
            "hf_p2p": float(np.ptp(bandpassed)), "zero_crossings": crossings,
            "zero_crossings_per_s": crossings / ((n - 1) * dt),
            "fft_bin_hz": 1.0 / (n * dt)}


def highpass(values, dt):
    # Reflect-pad one second to reduce circular FFT seams at the log endpoints.
    n_pad = min(len(values) - 1, max(1, int(round(1.0 / dt))))
    padded = np.pad(detrend(values), n_pad, mode="reflect")
    transformed = np.fft.rfft(padded)
    transformed[np.fft.rfftfreq(len(padded), dt) < 5.0] = 0
    return np.fft.irfft(transformed, n=len(padded))[n_pad:-n_pad]


def spin_bounds(data, fallback, warnings):
    t = data["t"]
    if "rc_spin" in data and np.any(data["rc_spin"]):
        first = int(np.flatnonzero(data["rc_spin"])[0])
        off = np.flatnonzero(~data["rc_spin"][first:])
        stop = float(t[first + off[0]]) if len(off) else float(t[-1])
        if len(off) and np.any(data["rc_spin"][first + off[0]:]):
            warnings.append("Multiple spin episodes: analyze only the first continuous request.")
        if first == 0:
            warnings.append("rc_spin is already true at the first sample; onset is a lower-bound observation.")
        return float(t[first]), stop, "rc_spin:first_true"
    reason = "rc_spin missing" if "rc_spin" not in data else "rc_spin has no true samples"
    warnings.append(f"{reason}; using --spin-start={fallback:g} s.")
    return fallback, float(t[-1]), "--spin-start"


def stick_triggers(data):
    if "rc_yaw_norm" not in data:
        return []
    t, yaw = data["t"], data["rc_yaw_norm"]
    active = np.abs(yaw) > 1e-6
    starts = np.flatnonzero(active & ~np.r_[False, active[:-1]])
    ends = np.flatnonzero(active & ~np.r_[active[1:], False])
    events = []
    for start, end in zip(starts, ends):
        pulse = yaw[start:end + 1]
        events.append({"start_s": float(t[start]),
                       "end_s": float(t[end + 1]) if end + 1 < len(t) else float(t[end]),
                       "yaw_extreme": float(pulse[np.argmax(np.abs(pulse))])})
    return events


def make_windows(t, data, start, stop, dt):
    windows = {"peak": [], "slow": []}
    for phase, offset in (("peak", 1.25), ("slow", 0.0)):
        k = 0
        while start + offset + PERIOD * k <= stop + HALF_WINDOW:
            center = start + offset + PERIOD * k
            nominal_lo, nominal_hi = center - HALF_WINDOW, center + HALF_WINDOW
            lo, hi = max(start, nominal_lo, t[0]), min(stop, nominal_hi, t[-1])
            k += 1
            mask = (t >= lo - 1e-9) & (t <= hi + 1e-9)
            if hi <= lo or np.count_nonzero(mask) < 12:
                continue
            complete = (nominal_lo >= max(start, t[0]) - dt / 2 and
                        nominal_hi <= min(stop, t[-1]) + dt / 2)
            window = {"center_s": center, "start_s": lo, "end_s": hi,
                      "complete": bool(complete), "samples": int(mask.sum()),
                      "exposure_s": float(t[mask][-1] - t[mask][0]),
                      "stick_active": bool(np.any(np.abs(data.get("rc_yaw_norm", np.zeros(len(t)))[mask]) > 1e-6)),
                      "signals": {key: spectrum_metrics(data[key][mask], dt) for key in SIGNALS}}
            windows[phase].append(window)
    return windows


def burst_times(t, filtered, threshold, start, stop):
    above = (np.abs(filtered) > threshold) & (t >= start) & (t <= stop)
    starts = np.flatnonzero(above & ~np.r_[False, above[:-1]])
    ends = np.flatnonzero(above & ~np.r_[above[1:], False])
    accepted = []
    for lo, hi in zip(starts, ends):
        index = lo + int(np.argmax(np.abs(filtered[lo:hi + 1])))
        event_t = float(t[index])
        if not accepted or event_t - accepted[-1] > 0.05 + 1e-9:
            accepted.append(event_t)
    return accepted


def summarize(windows):
    if not windows:
        return {"window_count": 0, "bursts": 0, "signals": {key: None for key in SIGNALS}}
    weights = np.asarray([window["samples"] for window in windows])
    exposure = sum(window["exposure_s"] for window in windows)
    signals = {}
    for key in SIGNALS:
        metrics = [window["signals"][key] for window in windows]
        signals[key] = {
            "hf_rms": float(np.sqrt(np.average([m["hf_rms"] ** 2 for m in metrics], weights=weights))),
            "p2p_mean": float(np.average([m["p2p"] for m in metrics], weights=weights)),
            "p2p_max": max(m["p2p"] for m in metrics),
            "hf_p2p_max": max(m["hf_p2p"] for m in metrics),
            "zero_crossings_per_s": sum(m["zero_crossings"] for m in metrics) / exposure,
        }
    count = sum(window["bursts"] for window in windows)
    return {"window_count": len(windows), "exposure_s": exposure,
            "bursts": count, "bursts_per_s": count / exposure, "signals": signals}


def phase_summary(windows, active_only=False):
    selected = {phase: [w for w in values if w["complete"] and
                       (not active_only or w["stick_active"])]
                for phase, values in windows.items()}
    result = {phase: summarize(values) for phase, values in selected.items()}
    ratios = {}
    for key in SIGNALS:
        peak, slow = (result[phase]["signals"][key] for phase in ("peak", "slow"))
        ratios[key] = (peak["hf_rms"] / slow["hf_rms"]
                       if peak and slow and slow["hf_rms"] > 1e-12 else None)
    result["peak_slow_hf_ratio"] = ratios
    return result


def rate_stats(values):
    if not len(values):
        return None
    return {"peak": float(np.max(values)), "peak_abs": float(np.max(np.abs(values))),
            "mean": float(np.mean(values)), "mean_abs": float(np.mean(np.abs(values)))}


def plot_result(t, data, filtered, result, output):
    fig, axes = plt.subplots(4, 1, figsize=(13, 10), sharex=True)
    axes[0].plot(t, data["big_yaw_vel"], lw=0.8)
    axes[0].set_ylabel("big yaw velocity\nrad/s")
    axes[1].plot(t, filtered, lw=0.8)
    for value in (-result["burst_threshold_rad_s"], result["burst_threshold_rad_s"]):
        axes[1].axhline(value, color="tab:red", ls="--", lw=0.7)
    for event_t in result["burst_times_s"]:
        axes[1].axvline(event_t, color="tab:red", alpha=0.25, lw=0.7)
    axes[1].set_ylabel("big yaw HP >=5 Hz\nrad/s")
    axes[2].plot(t, data["big_yaw_pos"], lw=0.8)
    axes[2].set_ylabel("big yaw position\nrad")
    axes[3].plot(t, data["chassis_wz"], lw=0.8, label="measured chassis wz")
    start, stop = result["spin_start_s"], result["spin_end_s"]
    spin_mask = (t >= start) & (t <= stop)
    elapsed = t[spin_mask] - start
    axes[3].plot(t[spin_mask], 6.0 * (0.4 + 0.6 * np.sin(np.pi * 0.4 * elapsed) ** 2),
                 ls="--", lw=0.9, label="nominal curve (request clock)")
    axes[3].set_ylabel("chassis wz\nrad/s")
    axes[3].legend(loc="upper right")
    for axis in axes:
        for index, window in enumerate(result["windows"]["peak"]):
            axis.axvspan(window["start_s"], window["end_s"], color="tab:orange", alpha=0.18,
                         label="nominal peak +/-0.25 s" if index == 0 and axis is axes[0] else None)
        for trigger in result["rc_yaw_triggers"]:
            axis.axvline(trigger["start_s"], color="tab:green", ls=":", alpha=0.6)
        axis.grid(alpha=0.25)
    axes[0].legend(loc="upper right")
    axes[3].set_xlabel("simulation time (s)")
    fig.suptitle(f"{result['name']} | peak/slow HF ratio: {display(result['summary']['peak_slow_hf_ratio']['big_yaw_vel'])}")
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def analyze(path, args, json_path, png_path):
    original = read_csv(path)
    warnings = []
    start, stop, source = spin_bounds(original, args.spin_start, warnings)
    if stop <= start:
        raise ValueError("no post-spin data; check --spin-start / rc_spin")
    delta = np.diff(original["t"])
    dt = float(np.median(delta))
    if 0.5 / dt < 50.0 - 1e-6:
        raise ValueError("sample rate must be >=100 Hz for the full 5-50 Hz band")
    if np.max(delta) > 1.5 * dt:
        warnings.append("Telemetry gaps detected; FFT uses linear interpolation across gaps.")
    if "rc_yaw_norm" not in original:
        warnings.append("rc_yaw_norm missing; stick trigger / active-window classification unavailable.")
    # FFT assumes uniform sampling. RC flags/axes use zero-order hold, not interpolation.
    count = int(round((original["t"][-1] - original["t"][0]) / dt)) + 1
    t = np.linspace(original["t"][0], original["t"][-1], count)
    dt = float(t[1] - t[0])
    data = {key: np.interp(t, original["t"], original[key]) for key in (*SIGNALS, "chassis_wz")}
    if "rc_yaw_norm" in original:
        indices = np.maximum(0, np.searchsorted(original["t"], t, side="right") - 1)
        data["rc_yaw_norm"] = original["rc_yaw_norm"][indices]
    windows = make_windows(t, data, start, stop, dt)
    filtered = highpass(data["big_yaw_vel"], dt)
    slow_mask = np.zeros(len(t), dtype=bool)
    for window in windows["slow"]:
        if window["complete"]:
            slow_mask |= (t >= window["start_s"] - 1e-9) & (t <= window["end_s"] + 1e-9)
    slow_std = float(np.std(filtered[slow_mask])) if np.any(slow_mask) else None
    if args.threshold is None and slow_std is None:
        raise ValueError("no complete slow window for threshold estimation; supply --threshold")
    threshold = args.threshold if args.threshold is not None else max(3.0 * slow_std, 1e-12)
    bursts = burst_times(t, filtered, threshold, start, stop)
    for values in windows.values():
        for window in values:
            window["burst_times_s"] = [event for event in bursts
                                       if window["start_s"] <= event <= window["end_s"]]
            window["bursts"] = len(window["burst_times_s"])
            mask = (t >= window["start_s"]) & (t <= window["end_s"])
            window["chassis_wz"] = rate_stats(data["chassis_wz"][mask])
    if not windows["peak"] or not windows["slow"]:
        warnings.append("Missing peak or slow windows; unavailable ratios are null.")
    triggers = stick_triggers(original)
    result = {
        "name": path.stem, "csv": str(path), "samples": len(t), "sample_rate_hz": 1.0 / dt,
        "spin_start_s": start, "spin_end_s": stop, "spin_start_source": source,
        "spin_clock_note": "RC request time, not firmware phase confirmation; rising target is slew limited.",
        "definitions": {
            "phase": "peak=start+1.25+2.5k; slow=start+2.5k; both +/-0.25 s",
            "hf_rms": "local linear detrend; Hann FFT one-sided 5-50 Hz power; window-power corrected RMS",
            "p2p": "peak-to-peak of local linearly detrended signal, original units",
            "hf_p2p_and_crossings": "untapered local 5-50 Hz FFT reconstruction; crossings per second (not cycles/s)",
            "summary": "complete windows only; HF RMS pools energies weighted by sample count",
            "stick_active_summary": "complete windows containing nonzero RC yaw; use across matched runs",
            "burst": "whole-record >=5 Hz FFT highpass, reflect-padded 1 s; threshold episodes at max |x|, >50 ms apart",
            "threshold": "override or max(3 * complete slow-window highpass std, 1e-12), rad/s",
            "null_ratio": "missing phase or slow HF RMS <=1e-12; never infinity",
        },
        "slow_highpass_std_rad_s": slow_std, "burst_threshold_rad_s": threshold,
        "burst_threshold_source": "--threshold" if args.threshold is not None else "3*slow_std (floor 1e-12)",
        "burst_times_s": bursts, "windows": windows,
        "summary": phase_summary(windows), "stick_active_summary": phase_summary(windows, active_only=True),
        "chassis_wz": rate_stats(original["chassis_wz"][(original["t"] >= start) & (original["t"] <= stop)]),
        "rc_yaw_triggers": triggers, "warnings": warnings,
    }
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    plot_result(t, data, filtered, result, png_path)
    summary = result["summary"]
    peak, slow = (summary[phase]["signals"]["big_yaw_vel"] for phase in ("peak", "slow"))
    print(f"{path.stem}, peak_hf={display(peak['hf_rms'] if peak else None)}, "
          f"slow_hf={display(slow['hf_rms'] if slow else None)}, "
          f"ratio={display(summary['peak_slow_hf_ratio']['big_yaw_vel'])}, "
          f"bursts={summary['peak']['bursts']}/{summary['slow']['bursts']} (peak/slow)")
    chassis = result["chassis_wz"]
    print(f"  spin_start={start:.6f}s ({source}); chassis_wz peak={chassis['peak']:.6g}, "
          f"mean={chassis['mean']:.6g} rad/s; rc_yaw_triggers="
          + json.dumps(triggers, ensure_ascii=False))
    for warning in warnings:
        print(f"  WARNING: {warning}", file=sys.stderr)


def display(value):
    return f"{value:.6g}" if value is not None else "null"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", "--log-csv", action="append", type=Path, default=[],
                        help="input CSV, repeat for batch analysis")
    parser.add_argument("--glob", action="append", default=[], help="quoted input glob, repeatable")
    parser.add_argument("--spin-start", type=float, default=6.0,
                        help="fallback request onset when rc_spin cannot supply one (s)")
    parser.add_argument("--threshold", type=float, help="override burst |velocity HP| threshold (rad/s)")
    parser.add_argument("--json", type=Path, help="single-input JSON path; default INPUT.json")
    parser.add_argument("--png", type=Path, help="single-input PNG path; default INPUT.png")
    args = parser.parse_args()
    if not math.isfinite(args.spin_start) or args.spin_start < 0:
        parser.error("--spin-start must be finite and nonnegative")
    if args.threshold is not None and (not math.isfinite(args.threshold) or args.threshold <= 0):
        parser.error("--threshold must be finite and positive")
    paths = list(args.csv)
    for pattern in args.glob:
        matches = sorted(glob.glob(pattern))
        if not matches:
            parser.error(f"no files match {pattern!r}")
        paths.extend(Path(match) for match in matches)
    paths = list(dict.fromkeys(path.resolve() for path in paths))
    if not paths:
        parser.error("provide --csv / --log-csv or --glob")
    if len(paths) > 1 and (args.json or args.png):
        parser.error("--json/--png require one CSV; batches write beside each CSV")
    outputs = [(path, (args.json or path.with_suffix(".json")).resolve(),
                (args.png or path.with_suffix(".png")).resolve()) for path in paths]
    inputs = set(paths)
    destinations = [destination for _, json_path, png_path in outputs for destination in (json_path, png_path)]
    if inputs.intersection(destinations) or len(set(destinations)) != len(destinations):
        parser.error("output paths must be distinct and must not overwrite input CSVs")
    failures = 0
    for path, json_path, png_path in outputs:
        try:
            analyze(path, args, json_path, png_path)
        except (OSError, ValueError, csv.Error) as error:
            failures += 1
            print(f"ERROR {path}: {error}", file=sys.stderr)
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
