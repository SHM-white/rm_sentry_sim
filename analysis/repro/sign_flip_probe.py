#!/usr/bin/env python3
"""Throw-away probe: run HIL with big-yaw direction sign flipped (calibration-mismatch hypothesis)."""
import sys
from pathlib import Path

ROOT = Path("/home/shm-white/rm_sentry_sim")
sys.path.insert(0, str(ROOT / "sim"))

import hw_bridge  # noqa: E402

hw_bridge.BIG_YAW_DIR = 1.0  # pretend installed J4310 direction opposes calibration

import run_hil  # noqa: E402
sys.argv = [sys.argv[0]] + sys.argv[1:]
sys.exit(run_hil.main())
