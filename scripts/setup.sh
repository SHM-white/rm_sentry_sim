#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV_DIR="${ROOT_DIR}/.venv"
SKYWALKER_ROOT="${SKYWALKER_ROOT:-/home/shm-white/skywalker_ws/skywalker_code}"

echo "[setup] Project root: ${ROOT_DIR}"
echo "[setup] SkyWalker firmware root: ${SKYWALKER_ROOT}"

if [ ! -d "${SKYWALKER_ROOT}" ]; then
  echo "ERROR: SkyWalker firmware repo not found at ${SKYWALKER_ROOT}" >&2
  echo "Set SKYWALKER_ROOT=/path/to/skywalker_code and re-run." >&2
  exit 1
fi

if [ ! -d "${VENV_DIR}" ]; then
  echo "[setup] Creating Python venv at ${VENV_DIR}..."
  python3 -m venv "${VENV_DIR}"
fi

PY="${VENV_DIR}/bin/python"
PIP="${VENV_DIR}/bin/pip"

echo "[setup] Installing Python requirements..."
"${PIP}" install -r "${ROOT_DIR}/requirements.txt"

if [ "${WITH_MATPLOTLIB:-0}" = "1" ]; then
  echo "[setup] Installing optional matplotlib..."
  "${PIP}" install matplotlib
fi

PYBIND_DIR="$("${PY}" -c 'import pybind11; print(pybind11.get_cmake_dir())')"

echo "[setup] Configuring and building _skywalker_ctrl C++20 extension..."
cmake -S "${ROOT_DIR}/cpp" -B "${ROOT_DIR}/cpp/build" -G Ninja \
  -Dpybind11_DIR="${PYBIND_DIR}" \
  -DSKYWALKER_ROOT="${SKYWALKER_ROOT}" \
  -Wno-dev

cmake --build "${ROOT_DIR}/cpp/build" -j"$(nproc)"

echo "[setup] Verifying imports..."
"${PY}" -c "import sys; sys.path.insert(0, '${ROOT_DIR}/sim'); import mujoco, _skywalker_ctrl; print('mujoco:', mujoco.__version__, '| _skywalker_ctrl: OK')"
echo "[setup] Done! Run: ${PY} ${ROOT_DIR}/sim/run_sim.py --with-mpc --traj rect --spin --delay-ms 10"
