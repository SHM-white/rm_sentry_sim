#!/usr/bin/env python3
"""Run analysis/fidelity/spin_plan.json serially, then analyze each output CSV."""
from __future__ import annotations

import json
import shlex
import subprocess
import sys
import time
from pathlib import Path

import os

ROOT = Path(__file__).resolve().parents[2]
PLAN = ROOT / "analysis/fidelity/spin_plan.json"
OUT = ROOT / "analysis/fidelity/out"
LOG = OUT / "spin_runs.jsonl"


def main() -> int:
    plan_path = Path(sys.argv[1]) if len(sys.argv) > 1 else PLAN
    plan = json.loads(plan_path.read_text())
    os.chdir(ROOT)
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a") as ledger:
        for index, step in enumerate(plan, 1):
            cmd = shlex.split(step["command"])
            started = time.time()
            print(f"START {index}/{len(plan)} {step['name']}", flush=True)
            ledger.write(json.dumps({"event": "start", **step, "index": index, "started": started}) + "\n")
            ledger.flush()
            with (OUT / f"spin_{step['name']}.console.log").open("w") as stream:
                proc = subprocess.run(cmd, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT)
            csv_path = ROOT / step["log_csv"]
            rows = 0
            if csv_path.exists():
                with csv_path.open() as stream:
                    rows = sum(1 for _ in stream) - 1
            result = {"event": "finish", "name": step["name"], "returncode": proc.returncode,
                      "rows": rows, "wall_s": round(time.time() - started, 2)}
            ledger.write(json.dumps(result) + "\n")
            ledger.flush()
            print("FINISH " + json.dumps(result), flush=True)
    print("SPIN_PLAN_DONE", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
