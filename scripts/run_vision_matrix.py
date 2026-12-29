#!/usr/bin/env python3
"""Run a sequential matrix of headless vision loops and report scoring and tracking metrics."""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
MODES = ("static", "spin", "strafe", "complex", "strafe_spin", "complex_spin")
METRICS = ("shots", "hits", "hit_rate", "in_frame_rate", "mean_center_error_px", "elapsed_s")


def _arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--modes", nargs="+", choices=MODES, default=MODES)
    parser.add_argument("--omegas", nargs="+", type=float, default=[3.0],
                        help="Angular speeds in rad/s for spinning modes only (default: 3.0)")
    parser.add_argument("--realism-configs", nargs="+", default=["configs/realism_gimbal_real.yaml"],
                        help="Realism YAML paths relative to the repository root, or 'none'")
    parser.add_argument("--duration", type=float, default=12.0, help="Seconds per run (default: 12)")
    parser.add_argument("--out-md", type=Path)
    parser.add_argument("--out-json", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be finite and positive")
    if not all(math.isfinite(speed) for speed in args.omegas):
        parser.error("--omegas must be finite")
    return args


def _read_metrics(path):
    stats = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(stats, dict):
        raise ValueError("expected a JSON object")
    # Accept both top-level metrics and grouped scoring/tracking results.
    groups = [stats] + [value for value in stats.values() if isinstance(value, dict)]
    metrics = {}
    for key in METRICS:
        for group in groups:
            if key in group:
                value = group[key]
                if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
                    raise ValueError(f"invalid {key}")
                metrics[key] = value
                break
    return metrics


def _markdown(rows):
    columns = ("mode", "omega", "realism", *METRICS, "status")

    def cell(value):
        if value is None:
            return "—"
        if isinstance(value, float):
            return f"{value:.5g}"
        return str(value).replace("|", "\\|").replace("\n", " ")

    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for row in rows:
        lines.append("| " + " | ".join(cell(row[key]) for key in columns) + " |")
    return "\n".join(lines) + "\n"


def main():
    args = _arguments()
    base = ROOT / "build_fw/matrix_runs"
    base.mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix="matrix-", dir=base))
    print(f"Run logs and stats: {directory}", file=sys.stderr)

    interrupted = None
    active = None

    def stop(signum, _frame):
        nonlocal interrupted
        interrupted = signum
        if active is not None:
            active.terminate()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    cases = (
        (config, mode, omega)
        for config in args.realism_configs
        for mode in dict.fromkeys(args.modes)
        for omega in (dict.fromkeys(args.omegas) if mode.endswith("spin") else (0.0,))
    )
    rows = []
    for index, (config, mode, omega) in enumerate(cases, 1):
        if interrupted:
            break
        path = directory / f"{index:03d}-{mode}.json"
        command = [
            sys.executable, str(ROOT / "sim/run_vision_loop.py"), "--headless", "--no-panel",
            "--preset", "off", "--realism", config, "--duration", str(args.duration),
            "--target-mode", mode, "--target-omega", str(omega), "--stats-json", str(path),
        ]
        print(f"[{index}] {mode} omega={omega} {config}", file=sys.stderr, flush=True)
        row = dict.fromkeys(METRICS)
        row.update(mode=mode, omega=omega, realism=config, duration=args.duration,
                   stats_json=str(path), returncode=None, status="ok")
        try:
            with path.with_suffix(".log").open("w") as log:
                active = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
                if interrupted:
                    active.terminate()
                row["returncode"] = active.wait()
                active = None
            if row["returncode"]:
                row["status"] = f"exit {row['returncode']}"
            metrics = _read_metrics(path)
            row.update(metrics)
            if len(metrics) < len(METRICS) and row["status"] == "ok":
                row["status"] = "incomplete stats"
        except (OSError, ValueError) as exc:
            row["error"] = str(exc)
            if row["status"] == "ok":
                row["status"] = "launch failed" if row["returncode"] is None else "stats error"
        if interrupted:
            row["status"] = "interrupted"
        rows.append(row)

    table = _markdown(rows)
    print(table, end="")
    if args.out_md:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(table, encoding="utf-8")
    if args.out_json:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    if interrupted:
        return 128 + interrupted
    return int(any(row["status"] != "ok" for row in rows))


if __name__ == "__main__":
    sys.exit(main())
