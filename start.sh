#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${ROOT_DIR}/.venv/bin/python"

if [ ! -x "${PY}" ]; then
  echo "[start] 未找到 ${PY}，正在初始化环境..."
  bash "${ROOT_DIR}/scripts/setup.sh" --ref main
fi

exec "${PY}" "${ROOT_DIR}/sim/launcher.py" "$@"
