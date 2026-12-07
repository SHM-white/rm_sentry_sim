#!/usr/bin/env bash
set -euo pipefail

# Optional standalone socat virtual serial pair for external RM2026-AutoAim testing.
# Note: sim/run_sim.py automatically starts VirtualSerialBridge with FIFO delay injection;
# use this script only if you want an external zero-delay socat PTY pair.

MCU_LINK="${1:-/tmp/rm_sentry_mcu}"
MPC_LINK="${2:-/tmp/rm_sentry_mpc}"

if ! command -v socat >/dev/null 2>&1; then
  echo "socat is not installed (sudo apt install socat). You can still use sim/virtual_serial.py (pure Python PTY)." >&2
  exit 1
fi

rm -f "$MCU_LINK" "$MPC_LINK"
echo "Creating virtual serial pair: $MCU_LINK <-> $MPC_LINK"
exec socat -d -d "pty,raw,echo=0,link=${MCU_LINK}" "pty,raw,echo=0,link=${MPC_LINK}"
