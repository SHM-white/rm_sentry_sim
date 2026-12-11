#!/usr/bin/env python3
"""把一次 HIL 遥测 CSV 画成四联图（小 Yaw / 大 Yaw 速度 / 大 Yaw 角度 / 头部世界角）。

用法：
  .venv/bin/python analysis/repro/plot_timeseries.py --csv analysis/repro/out/visual_bug1.csv
输出：与 CSV 同名的 .png。
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def load(path: Path) -> dict[str, np.ndarray]:
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    data: dict[str, np.ndarray] = {}
    for key in rows[0]:
        if key == "mode":
            continue
        data[key] = np.array([float(row[key]) for row in rows])
    return data


def plot(csv_path: Path, out_path: Path | None = None, title: str = "") -> Path:
    d = load(csv_path)
    t = d["t"]
    out_path = out_path or csv_path.with_suffix(".png")
    fig, axes = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
    axes[0].plot(t, d["small_yaw_rel"], "C0", lw=1.0)
    axes[0].set_ylabel("small yaw rel (rad)")
    axes[0].grid(alpha=0.3)

    axes[1].plot(t, d["big_yaw_vel"], "C1", lw=1.0)
    axes[1].axhline(0.15, color="r", ls=":", lw=0.8)
    axes[1].axhline(-0.15, color="r", ls=":", lw=0.8)
    axes[1].set_ylabel("big yaw rate (rad/s)")
    axes[1].grid(alpha=0.3)

    axes[2].plot(t, np.rad2deg(d["big_yaw_pos"]), "C2", lw=1.0)
    axes[2].set_ylabel("big yaw pos (deg)")
    axes[2].grid(alpha=0.3)

    axes[3].plot(t, np.rad2deg(d["head_yaw"]), "C3", lw=0.8)
    axes[3].set_ylabel("head world yaw (deg)")
    axes[3].set_xlabel("simulation t (s)")
    axes[3].grid(alpha=0.3)

    fig.suptitle(title or csv_path.stem)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=130)
    plt.close(fig)
    print(f"[plot_timeseries] {out_path}")
    return out_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--title", default="")
    args = parser.parse_args()
    if not args.csv.is_file():
        parser.error(f"CSV not found: {args.csv}")
    plot(args.csv, args.out, args.title)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
