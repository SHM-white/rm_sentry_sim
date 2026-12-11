#!/usr/bin/env python3
"""Replay recorded upper-computer commands over the existing AB serial protocol."""

from __future__ import annotations

import argparse
import csv
import math
import os
from pathlib import Path
import signal
import time

from mpc_client import encode_vision_to_gimbal, open_raw_serial


def main() -> int:
    launched = time.monotonic()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, type=Path)
    parser.add_argument("--port", default="/tmp/rm_sentry_mpc")
    parser.add_argument("--rate", type=float, default=100.0)
    parser.add_argument("--source", choices=("mpc", "ref"), default="mpc")
    parser.add_argument("--start-delay", type=float, default=3.2)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--log", type=Path, help="Sent values in radians; t_wall is seconds since client startup")
    args = parser.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.rate, args.speed)):
        parser.error("--rate and --speed must be finite and positive")
    if not math.isfinite(args.start_delay) or args.start_delay < 0:
        parser.error("--start-delay must be finite and nonnegative")

    columns = [f"{axis}_{args.source}_{unit}" for axis in ("yaw", "pitch")
               for unit in ("deg", "vel_dps", "acc_dps2")]
    rows = []
    with args.csv.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        missing = set(["t_s", "control", *columns]) - set(reader.fieldnames or [])
        if missing:
            parser.error(f"missing CSV columns: {sorted(missing)}")
        for row in reader:
            try:
                values = [float(row[name]) for name in ["t_s", "control", *columns]]
                valid = all(math.isfinite(v) for v in values) and 0 <= values[1] <= 255
                rows.append((values[0], int(values[1]), *map(math.radians, values[2:])) if valid else None)
            except ValueError:
                rows.append(None)
    if not rows:
        parser.error("CSV has no data rows")

    running = True

    def stop(_sig, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    fd = open_raw_serial(args.port)
    log_stream = None
    sent = skipped = 0
    period = 1.0 / (args.rate * args.speed)
    origin = launched + args.start_delay
    try:
        writer = None
        if args.log:
            args.log.parent.mkdir(parents=True, exist_ok=True)
            log_stream = args.log.open("w", newline="", encoding="utf-8")
            writer = csv.writer(log_stream)
            writer.writerow(["t_wall", "row_t", "mode", "yaw", "yaw_vel", "yaw_acc",
                             "pitch", "pitch_vel", "pitch_acc", "monotonic_s"])
        index = 0
        while running:
            now = time.monotonic()
            # Drain firmware feedback so the PTY remains writable during long replays.
            try:
                os.read(fd, 65536)
            except BlockingIOError:
                pass
            target = origin + index * period
            if now < target:
                time.sleep(min(target - now, 0.002))
                continue
            if now - target > 2 * period:
                next_index = min(len(rows), int((now - origin) / period))
                skipped += next_index - index
                index = next_index
            if index >= len(rows):
                if not args.loop:
                    break
                index = 0
                origin += len(rows) * period
                continue
            row = rows[index]
            if row is None:
                skipped += 1
            else:
                row_t, mode, *command = row
                os.write(fd, encode_vision_to_gimbal(mode, *command))
                if writer:
                    sent_at = time.monotonic()
                    writer.writerow([sent_at - launched, row_t, mode, *command, sent_at])
                sent += 1
            index += 1
            if index == len(rows):
                if not args.loop:
                    break
                index = 0
                origin += len(rows) * period
    finally:
        os.close(fd)
        if log_stream:
            log_stream.close()
        print(f"回放 {sent} 帧、跳过 {skipped} 行、实际耗时 {time.monotonic() - launched:.3f} s", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
