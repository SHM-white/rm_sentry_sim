"""Serial, bounded Task F HIL runs and truth/measurement analysis (no firmware edits)."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import os
import shlex
import signal
import subprocess
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "analysis/fidelity/out"
OUT.mkdir(exist_ok=True)
PATTERN = r"(^|/)(python[0-9.]* .*sim/run_hil[.]py|zephyr[.]exe)( |$)"


def processes():
    p = subprocess.run(["pgrep", "-af", PATTERN], capture_output=True, text=True)
    if p.returncode not in (0, 1):
        raise RuntimeError(p.stderr)
    return p.stdout.strip()


def fit(x, y):
    if len(x) < 3 or np.std(x) < 1e-10:
        return {"slope": None, "intercept": None, "r2": None}
    a, b = np.polyfit(x, y, 1)
    residual = y - (a*x+b)
    den = np.sum((y-y.mean())**2)
    return {"slope": float(a), "intercept": float(b),
            "r2": float(1-np.sum(residual**2)/den) if den > 1e-20 else None}


def load(name):
    with (OUT / f"{name}.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    keys = [k for k in rows[0] if k not in ("mode", "rc_spin", "rc_fire")]
    d = {k: np.array([float(r[k]) for r in rows]) for k in keys}
    d["delta_m"] = np.unwrap(d["small_yaw_enc_rel"]) - 0.35
    d["H"] = np.unwrap(d["head_yaw"])
    d["Hm"] = np.unwrap(d["head_yaw_est"])
    d["V"] = d["big_yaw_vel"] + d["chassis_wz"]
    return d


def analyze(name):
    d = load(name)
    t, q, m, v = (d[k] for k in ("t", "small_yaw_rel", "delta_m", "V"))
    result = {"name": name, "samples": len(t), "last_t": float(t[-1]), "windows": {}}
    for lo, hi in [(6, 16), (8, 18), (20, 30), (30, 40), (40, 60), (10, 60), (6, 60)]:
        take = (t >= lo) & (t < hi)
        if take.sum() < 100:
            continue
        x = t[take]
        result["windows"][f"{lo}_{hi}"] = {
            "delta_p_rate": fit(x, q[take])["slope"],
            "delta_m_rate": fit(x, m[take])["slope"],
            "delta_p_mean": float(q[take].mean()), "delta_m_mean": float(m[take].mean()),
            "delta_p_range": [float(q[take].min()), float(q[take].max())],
            "V_mean": float(v[take].mean()), "V_peak_abs": float(np.abs(v[take]).max()),
            "V_std": float(v[take].std()), "V_rate": fit(x, v[take])["slope"],
            "beta_rate": fit(x, (d["Hm"]-d["H"])[take])["slope"],
            "encoder_residual_rate": fit(x, (m-q)[take])["slope"],
            "V_vs_delta_p": fit(q[take], v[take]),
            "V_vs_delta_m": fit(m[take], v[take]),
        }
    # One-second means suppress CAN/physics jitter; all fits retain intercept.
    bins = []
    for lo in range(6, int(t[-1])):
        take = (t >= lo) & (t < lo+1)
        bins.append([lo+0.5, q[take].mean(), m[take].mean(), v[take].mean()])
    bins = np.asarray(bins)
    result["one_second_means"] = bins.tolist()
    for tag, lo, hi in [("all", 6, 60), ("late", 20, 60)]:
        sel = (bins[:, 0] >= lo) & (bins[:, 0] < hi)
        result[f"binned_{tag}_V_vs_delta_p"] = fit(bins[sel, 1], bins[sel, 3])
        result[f"binned_{tag}_V_vs_delta_m"] = fit(bins[sel, 2], bins[sel, 3])
    if "sine" in name:
        sel = (t >= 9) & (t < 18)
        tx = t[sel]-8
        X = np.column_stack([np.ones(sel.sum()), tx-tx.mean(), np.sin(np.pi*tx), np.cos(np.pi*tx)])
        result["sine_9_18"] = {}
        for key in ["rc_yaw_norm", "V", "small_yaw_rel", "H"]:
            y = d[key][sel]
            coef = np.linalg.lstsq(X, y, rcond=None)[0]
            result["sine_9_18"][key] = {
                "baseline_at_13_5": float(coef[0]), "trend": float(coef[1]),
                "amplitude": float(np.hypot(coef[2], coef[3])),
                "phase_rad": float(np.arctan2(coef[3], coef[2])),
                "residual_rms": float(np.sqrt(np.mean((y-X@coef)**2))),
            }
    # Independent orientation check: H = carrier_world + physical_delta.
    result["world_sign_check"] = {
        "carrier_angle_rate_10_end": fit(t[t >= 10], (d["H"]-q)[t >= 10])["slope"],
        "world_V_mean_10_end": float(v[t >= 10].mean()),
        "max_chassis_wz": float(np.abs(d["chassis_wz"][t >= 6]).max()),
    }
    (OUT / f"{name}.json").write_text(json.dumps(result, indent=2)+"\n")
    fig, ax = plt.subplots(2, 2, figsize=(12, 7))
    ax[0, 0].plot(t, q, label="physical delta")
    ax[0, 0].plot(t, m, label="encoder delta (minus 0.35)", alpha=.7)
    ax[0, 0].set_ylabel("rad"); ax[0, 0].legend()
    ax[0, 1].plot(t, v, label="world V = big joint rate + chassis wz")
    ax[0, 1].set_ylabel("rad/s"); ax[0, 1].legend()
    ax[1, 0].plot(t, d["H"], label="physical head yaw, unwrapped")
    ax[1, 0].plot(t, d["Hm"], label="sent head estimate, unwrapped")
    ax[1, 0].set_ylabel("rad"); ax[1, 0].legend()
    ax[1, 1].scatter(bins[:, 1], bins[:, 3], c=bins[:, 0], s=12)
    ax[1, 1].set_xlabel("physical delta (rad), 1 s means")
    ax[1, 1].set_ylabel("world V (rad/s)")
    for a in ax.flat:
        a.grid(alpha=.3)
    ax[0, 0].set_xlabel("t (s)"); ax[0, 1].set_xlabel("t (s)"); ax[1, 0].set_xlabel("t (s)")
    fig.suptitle(name); fig.tight_layout(); fig.savefig(OUT / f"{name}.png", dpi=130); plt.close(fig)
    return result


def run(spec):
    ledger = OUT / "runs.jsonl"
    previous = [json.loads(x) for x in ledger.read_text().splitlines()] if ledger.exists() else []
    if len(previous) >= 24:
        raise RuntimeError("Task F limit: 24 HIL runs")
    if any(r["name"] == spec["name"] for r in previous):
        raise RuntimeError("Refusing to overwrite an existing run")
    if processes():
        raise RuntimeError("HIL already running: " + processes())
    name = spec["name"]
    cmd = [str(ROOT / ".venv/bin/python"), "sim/run_hil.py", "--headless", "--no-panel", "--no-tty-keys",
           "--start-mode", spec.get("mode", "manual"), "--realism", spec["config"],
           "--realism-scale", "1", "--duration", str(spec.get("duration", 60)),
           "--log-csv", str((OUT / f"{name}.csv").relative_to(ROOT))]
    if spec.get("script"):
        cmd += ["--script", spec["script"]]
    record = dict(spec, command=shlex.join(cmd), duration_s=spec.get("duration", 60),
                  csv=str((OUT / f"{name}.csv").relative_to(ROOT)), started_wall=time.time())
    with ledger.open("a") as stream:
        stream.write(json.dumps(record)+"\n")
    print(f"START {len(previous)+1}/24 {name}", flush=True)
    start = time.monotonic()
    with (OUT / f"{name}.log").open("w") as log:
        proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rc = proc.wait(timeout=spec.get("duration", 60)*3+30)
        except BaseException:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=5)
            raise
    remaining = processes()
    if remaining:
        # Only clean descendants in this run's own process group; never other sessions.
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        raise RuntimeError("Processes remain after run: " + remaining)
    if rc:
        raise RuntimeError(f"HIL failed {name}: {rc}; inspect log")
    r = analyze(name)
    r["execution"] = {"returncode": rc, "wall_s": time.monotonic()-start, "pgrep_after": remaining}
    (OUT / f"{name}.json").write_text(json.dumps(r, indent=2)+"\n")
    print("DONE " + name + " " + json.dumps(r["windows"].get("40_60", r["windows"]["20_30"])), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("plan", type=Path, nargs="?")
    parser.add_argument("--analyze", nargs="*")
    args = parser.parse_args()
    if args.analyze is not None:
        for name in args.analyze:
            analyze(name)
    else:
        for spec in json.loads(args.plan.read_text()):
            run(spec)
