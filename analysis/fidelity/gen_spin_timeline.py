#!/usr/bin/env python3
"""Write manual RC timelines only; never launch the simulator or firmware."""

import argparse
import json
from pathlib import Path


SPIN_START = 6.0
DURATION = 30.0
PEAKS = [SPIN_START + 1.25 + 2.5 * k for k in range(4)]
TROUGHS = [SPIN_START + 2.5 * k for k in range(1, 4)]
DEFAULT_OUT = Path(__file__).resolve().parent / "out" / "spin_timelines"


def timeline(centers, amplitude):
    events = [
        {"t": 0.0, "mode": "manual", "vx": 0.0, "vy": 0.0,
         "yaw": 0.0, "pitch": 0.0, "spin": False, "fire": False},
        {"t": SPIN_START, "spin": True},
    ]
    for center in centers:
        # A symmetric 1 s pulse: ramp .3 s, hold .4 s, release .3 s.
        # 30 ms steps are wider than the 14 ms DR16 consumption interval.
        events.append({"t": round(center - 0.5, 6), "yaw": 0.0})
        for step in range(1, 11):
            events.append({"t": round(center - 0.5 + 0.03 * step, 6),
                           "yaw": round(amplitude * step / 10, 6)})
        events.append({"t": round(center + 0.2, 6), "yaw": amplitude})
        for step in range(1, 11):
            events.append({"t": round(center + 0.2 + 0.03 * step, 6),
                           "yaw": round(amplitude * (1 - step / 10), 6)})
    # Timeline state persists; duration is enforced by the run command.
    events.append({"t": DURATION, "yaw": 0.0})
    return sorted(events, key=lambda event: event["t"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    specifications = [
        ("baseline_no_stick", [], 0.0),
        ("max_reverse", PEAKS, -0.8),
        ("slow_reverse", TROUGHS, -0.8),
        ("max_reverse_half", PEAKS, -0.4),
    ]
    for name, centers, amplitude in specifications:
        events = timeline(centers, amplitude)
        path = args.out_dir / f"{name}.json"
        path.write_text(json.dumps(events, indent=2, allow_nan=False) + "\n",
                        encoding="utf-8")
        print(f"{path}: events={len(events)}, peak_times_s={PEAKS}, "
              f"pulse_centers_s={centers}, yaw={amplitude}, duration_s={DURATION:g}")


if __name__ == "__main__":
    main()
