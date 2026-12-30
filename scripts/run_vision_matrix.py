#!/usr/bin/env python3
"""Run a sequential matrix of headless vision loops and report scoring and tracking metrics."""

import argparse
import csv
import json
import math
from pathlib import Path
import signal
from statistics import mean
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
MODES = ("static", "spin", "strafe", "complex", "strafe_spin", "complex_spin")
TRAJECTORY_FLAGS = ("--strafe-amp", "--strafe-hz", "--radial-amp", "--radial-hz")
# Report column -> HIL section, field, and legacy flat key.
METRIC_SOURCES = {
    "shots": ("ballistics", "shots_fired", "shots"),
    "hits_plate": ("ballistics", "hits_plate", "hits"),
    "plate_rate": ("ballistics", "hit_rate_plate", "hit_rate"),
    "hits_lightbar": ("ballistics", "hits_lightbar", "hits_lightbar"),
    "lightbar_rate": ("ballistics", "hit_rate_lightbar", "lightbar_rate"),
    "hits_chassis": ("ballistics", "hits_chassis", "hits_chassis"),
    "mean_miss_cm": ("ballistics", "mean_miss_cm", "mean_miss_cm"),
    "in_frame_rate": ("tracking", "in_frame_rate", "in_frame_rate"),
    "center_err_px": ("tracking", "mean_center_error_px", "mean_center_error_px"),
    "by_trq_rms": ("big_yaw", "trq_rms_nm", "by_trq_rms"),
    "by_trq_peak": ("big_yaw", "trq_peak_nm", "by_trq_peak"),
    "by_disables": ("big_yaw", "disable_count", "by_disables"),
    "sy_delta_rms": ("small_yaw", "delta_rms_rad", "sy_delta_rms"),
    "sy_delta_peak": ("small_yaw", "delta_peak_rad", "sy_delta_peak"),
    "vision_empty_rate": ("vision_summary", "empty_detect_rate", "vision_empty_rate"),
    "vision_temp_lost": ("vision_summary", "temp_lost_entries", "vision_temp_lost"),
    "elapsed_s": ("runtime", "sim_time_s", "elapsed_s"),
}
METRICS = tuple(METRIC_SOURCES)
REQUIRED_METRICS = {"shots", "hits_plate", "plate_rate", "in_frame_rate", "elapsed_s"}


def _arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--modes", nargs="+", choices=MODES, default=MODES, help="Target motion scenarios to evaluate (default: all 6 modes)")
    parser.add_argument("--omegas", nargs="+", type=float, default=[3.0],
                        help="Angular speeds in rad/s for spinning modes only (default: 3.0)")
    for flag in TRAJECTORY_FLAGS:
        parser.add_argument(flag, type=float, default=None)
    parser.add_argument("--bullet-speeds", nargs="+", type=float, default=None,
                        help="Sphere speeds in m/s to sweep for each case")
    parser.add_argument("--realism-configs", nargs="+", default=["configs/realism_gimbal_real.yaml"],
                        help="Realism YAML paths relative to the repository root, or 'none'")
    parser.add_argument("--autoaim-config", type=Path, default=None,
                        help="Forward custom visual-servoing YAML config to run_vision_loop.py")
    parser.add_argument("--duration", type=float, default=12.0, help="Seconds per run (default: 12)")
    parser.add_argument("--backend", choices=("native", "mit"), default=None,
                        help="Set default firmware paths and result label for this backend")
    parser.add_argument("--gimbal-exe", type=Path, help="Override pan-tilt firmware executable path")
    parser.add_argument("--chassis-exe", type=Path, help="Override chassis firmware executable path")
    parser.add_argument("--delay-ms", type=float, help="Additional simulated communication/latency delay in milliseconds")
    parser.add_argument("--label", help="Tag each result row")
    parser.add_argument("--out-md", type=Path, help="Write matrix summary report as Markdown")
    parser.add_argument("--out-json", type=Path, help="Write matrix summary and raw rows as JSON")
    parser.add_argument("--out-csv", type=Path, default=None, help="Write benchmark rows as CSV")
    parser.add_argument("--compare", type=Path, default=None,
                        help="Compare against a baseline matrix saved by --out-json")
    args = parser.parse_args()
    if args.backend is not None:
        fw_root = ROOT / ("build_fw_mit" if args.backend == "mit" else "build_fw")
        if args.gimbal_exe is None:
            args.gimbal_exe = fw_root / "sentry_gimbal/zephyr/zephyr.exe"
        if args.chassis_exe is None:
            args.chassis_exe = fw_root / "sentry_chassis/zephyr/zephyr.exe"
        if args.label is None:
            args.label = args.backend
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be finite and positive")
    if args.delay_ms is not None and (not math.isfinite(args.delay_ms) or args.delay_ms < 0):
        parser.error("--delay-ms must be finite and non-negative")
    if not all(math.isfinite(speed) for speed in args.omegas):
        parser.error("--omegas must be finite")
    for flag in TRAJECTORY_FLAGS:
        value = getattr(args, flag[2:].replace("-", "_"))
        if value is not None and (not math.isfinite(value) or value < 0):
            parser.error(f"{flag} must be finite and non-negative")
    if args.bullet_speeds is not None and not all(
            math.isfinite(speed) and speed > 0 for speed in args.bullet_speeds):
        parser.error("--bullet-speeds must be finite and positive")
    return args


def _read_metrics(path):
    stats = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(stats, dict):
        raise ValueError("expected a JSON object")
    metrics = {}
    for key, (section, field, legacy) in METRIC_SOURCES.items():
        group = stats.get(section)
        if isinstance(group, dict) and field in group:
            value = group[field]
        elif legacy in stats:
            value = stats[legacy]
        elif key in stats:
            value = stats[key]
        else:
            continue
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
            raise ValueError(f"invalid {key}")
        metrics[key] = value
    return metrics


def _write_csv(path, rows, comparisons=None):
    columns = ("mode", "omega", "bullet_speed", "realism", "label", *METRICS,
               "returncode", "status", "stats_json")
    if comparisons is not None:
        compare_columns = ("before_plate", "delta_plate", "before_miss_cm",
                           "before_trq_rms", "delta_trq_rms")
        columns += compare_columns
        rows = (
            {**row, **{key: comparisons[i][key] for key in compare_columns}}
            for i, row in enumerate(rows)
        )
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def _markdown(rows):
    label = ("label",) if rows and "label" in rows[0] else ()
    speed = ("bullet_speed",) if rows and "bullet_speed" in rows[0] else ()
    metrics = [key for key in METRICS
               if not key.startswith(("by_", "sy_", "vision_"))
               or any(row.get(key) is not None for row in rows)]
    columns = ("mode", "omega", *speed, "realism", *label, *metrics, "status")
    return _markdown_table(columns, rows)


def _summary(rows):
    ok = [row for row in rows if row["status"] == "ok"]
    rates = [row["plate_rate"] for row in ok if row.get("plate_rate") is not None]
    misses = [row["mean_miss_cm"] for row in ok if row.get("mean_miss_cm") is not None]
    torques = [row["by_trq_rms"] for row in ok if row.get("by_trq_rms") is not None]
    empty_rates = [row["vision_empty_rate"] for row in ok if row.get("vision_empty_rate") is not None]
    temp_lost = [row["vision_temp_lost"] for row in ok if row.get("vision_temp_lost") is not None]
    summary = {"runs": len(rows)}
    fields = []
    for name, values, aggregate, fmt in (
        ("mean_plate_rate", rates, mean, ".3f"),
        ("min_plate_rate", rates, min, ".3f"),
        ("mean_miss_cm", misses, mean, ".5g"),
        ("max_by_trq_rms", torques, max, ".5g"),
        ("mean_vision_empty_rate", empty_rates, mean, ".3f"),
        ("mean_vision_temp_lost", temp_lost, mean, ".1f"),
    ):
        value = aggregate(values) if values else None
        summary[name] = value
        if value is not None or name in ("mean_plate_rate", "min_plate_rate", "mean_miss_cm"):
            fields.append(f"{name}=" + (format(value, fmt) if value is not None else "—"))
    return summary, "**Summary** " + ", ".join(fields) + "\n"


def _markdown_table(columns, rows):
    def cell(key, value):
        if value is None:
            return "—"
        if key == "delta_plate":
            return f"{value:+.3f}"
        if key == "delta_trq_rms":
            return f"{value:+.2f}"
        if key.endswith("_rate") or key in ("before_plate", "after_plate"):
            return f"{value:.3f}"
        if isinstance(value, float):
            return f"{value:.5g}"
        return str(value).replace("|", "\\|").replace("\n", " ")

    lines = ["| " + " | ".join(columns) + " |", "|" + "---|" * len(columns)]
    for row in rows:
        lines.append("| " + " | ".join(cell(key, row.get(key)) for key in columns) + " |")
    return "\n".join(lines) + "\n"


def _load_matrix_rows(path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(data, dict) and "rows" in data:
        return data["rows"]
    return data


def _comparison_summary(matched):
    def delta(metric, aggregate):
        pairs = [(before[metric], after[metric]) for before, after in matched
                 if before.get(metric) is not None and after.get(metric) is not None]
        if not pairs:
            return None
        before, after = zip(*pairs)
        return aggregate(after) - aggregate(before)

    summary = {"matched_cases": len(matched)}
    fields = [f"matched={len(matched)}"]
    for name, metric, aggregate, precision in (
        ("delta_mean_plate_rate", "plate_rate", mean, 3),
        ("delta_min_plate_rate", "plate_rate", min, 3),
        ("delta_mean_miss_cm", "mean_miss_cm", mean, 2),
        ("delta_max_by_trq_rms", "by_trq_rms", max, 2),
        ("delta_mean_vision_empty_rate", "vision_empty_rate", mean, 3),
        ("delta_mean_vision_temp_lost", "vision_temp_lost", mean, 1),
    ):
        value = delta(metric, aggregate)
        if metric in ("vision_empty_rate", "vision_temp_lost") and value is None:
            continue
        summary[name] = value
        if value is not None or metric != "by_trq_rms":
            fields.append(f"{name}=" + (f"{value:+.{precision}f}" if value is not None else "—"))
    return summary, "**Compare Summary** " + ", ".join(fields) + "\n"


def _comparison_markdown(baseline_rows, rows):
    def key(row):
        return row["mode"], float(row["omega"]), row["realism"], row.get("bullet_speed")

    baseline = {key(row): row for row in baseline_rows}
    speed = ("bullet_speed",) if rows and "bullet_speed" in rows[0] else ()
    has_torque = any(row.get("by_trq_rms") is not None
                     for group in (baseline_rows, rows) for row in group)
    torque = ("before_trq_rms", "after_trq_rms", "delta_trq_rms") if has_torque else ()
    columns = ("mode", "omega", *speed, "realism", "before_plate", "after_plate", "delta_plate",
               "before_miss_cm", "after_miss_cm", *torque, "status")
    comparisons = []
    matched = []
    for row in rows:
        case = key(row)
        mode, omega, realism, bullet_speed = case
        previous = baseline.get(case, {})
        if previous.get("status") == row.get("status") == "ok":
            matched.append((previous, row))
        before, after = previous.get("plate_rate"), row.get("plate_rate")
        before_trq, after_trq = previous.get("by_trq_rms"), row.get("by_trq_rms")
        status = row.get("status", "ok")
        if not previous:
            status = f"no baseline → {status}"
        elif previous.get("status", "ok") != "ok":
            status = f"{previous['status']} → {status}"
        comparisons.append(dict(
            mode=mode, omega=omega, realism=realism, bullet_speed=bullet_speed,
            before_plate=before, after_plate=after,
            delta_plate=after - before if before is not None and after is not None else None,
            before_miss_cm=previous.get("mean_miss_cm"), after_miss_cm=row.get("mean_miss_cm"),
            before_trq_rms=before_trq, after_trq_rms=after_trq,
            delta_trq_rms=(after_trq - before_trq
                           if before_trq is not None and after_trq is not None else None),
            status=status,
        ))
    summary, line = _comparison_summary(matched)
    return _markdown_table(columns, comparisons) + "\n" + line, summary, comparisons


def main():
    args = _arguments()
    baseline_rows = None
    if args.compare is not None:
        baseline_rows = _load_matrix_rows(args.compare)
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
    options = []
    if args.gimbal_exe is not None:
        options.extend(["--gimbal-exe", str(args.gimbal_exe.resolve())])
    if args.chassis_exe is not None:
        options.extend(["--chassis-exe", str(args.chassis_exe.resolve())])
    if args.delay_ms is not None:
        options.extend(["--delay-ms", str(args.delay_ms)])
    for flag in TRAJECTORY_FLAGS:
        value = getattr(args, flag[2:].replace("-", "_"))
        if value is not None:
            options.extend([flag, str(value)])
    cases = (
        (config, mode, omega, bullet_speed)
        for config in args.realism_configs
        for mode in dict.fromkeys(args.modes)
        for omega in (dict.fromkeys(args.omegas) if mode.endswith("spin") else (0.0,))
        for bullet_speed in (dict.fromkeys(args.bullet_speeds) if args.bullet_speeds is not None else (None,))
    )
    rows = []
    for index, (config, mode, omega, bullet_speed) in enumerate(cases, 1):
        if interrupted:
            break
        path = directory / f"{index:03d}-{mode}.json"
        command = [
            sys.executable, str(ROOT / "sim/run_vision_loop.py"), "--headless", "--no-panel",
            "--preset", "off", "--realism", config, "--duration", str(args.duration),
            "--target-mode", mode, "--target-omega", str(omega), "--stats-json", str(path),
            *options,
        ]
        if args.autoaim_config is not None:
            command.extend(["--autoaim-config", str(args.autoaim_config)])
        row = dict.fromkeys(METRICS)
        progress = f"[{index}] {mode} omega={omega} {config}"
        if bullet_speed is not None:
            command.extend(["--bullet-speed", str(bullet_speed)])
            row["bullet_speed"] = bullet_speed
            progress += f" bullet_speed={bullet_speed}"
        print(progress, file=sys.stderr, flush=True)
        row.update(mode=mode, omega=omega, realism=config, duration=args.duration,
                   stats_json=str(path), returncode=None, status="ok")
        if args.label is not None:
            row["label"] = args.label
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
            if not REQUIRED_METRICS.issubset(metrics) and row["status"] == "ok":
                row["status"] = "incomplete stats"
        except (OSError, ValueError) as exc:
            row["error"] = str(exc)
            if row["status"] == "ok":
                row["status"] = "launch failed" if row["returncode"] is None else "stats error"
        if interrupted:
            row["status"] = "interrupted"
        rows.append(row)

    table = _markdown(rows)
    output = rows
    comparisons = None
    if baseline_rows is not None:
        comparison, compare_summary, comparisons = _comparison_markdown(baseline_rows, rows)
        table += "\n" + comparison
        output = {"rows": rows, "compare_summary": compare_summary}
    if len(rows) > 1:
        _, summary_line = _summary(rows)
        table += "\n" + summary_line
        groups = {}
        for row in rows:
            groups.setdefault(row["realism"], []).append(row)
        if len(groups) > 1:
            by_realism = []
            for realism, group_rows in groups.items():
                summary, _ = _summary(group_rows)
                by_realism.append({"realism": realism, **summary})
            table += "\n### By Realism\n\n" + _markdown_table(tuple(by_realism[0]), by_realism)
            if baseline_rows is None:
                output = {"rows": rows}
            output["by_realism_summary"] = by_realism
    print(table, end="")
    if args.out_md:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(table, encoding="utf-8")
    if args.out_json:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    if args.out_csv:
        _write_csv(args.out_csv, rows, comparisons)
    if interrupted:
        return 128 + interrupted
    return int(any(row["status"] != "ok" for row in rows))


if __name__ == "__main__":
    sys.exit(main())
