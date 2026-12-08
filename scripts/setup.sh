#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV_DIR="${ROOT_DIR}/.venv"
SKYWALKER_ROOT="${SKYWALKER_ROOT:-/home/shm-white/skywalker_ws/skywalker_code}"
SKYWALKER_REF="${SKYWALKER_REF:-main}"
SKIP_PIP=0

while [ $# -gt 0 ]; do
  case "$1" in
    --ref)
      SKYWALKER_REF="${2:?--ref requires an argument}"
      shift 2
      ;;
    --ref=*)
      SKYWALKER_REF="${1#*=}"
      shift
      ;;
    --skip-pip)
      SKIP_PIP=1
      shift
      ;;
    *)
      echo "Usage: $(basename "$0") [--ref <git-ref|worktree>] [--skip-pip]" >&2
      exit 1
      ;;
  esac
done

echo "[setup] Project root: ${ROOT_DIR}"
echo "[setup] SkyWalker firmware repo: ${SKYWALKER_ROOT} (ref: ${SKYWALKER_REF})"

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

if [ "${SKIP_PIP}" != "1" ]; then
  echo "[setup] Installing Python requirements..."
  "${PIP}" install -r "${ROOT_DIR}/requirements.txt"

  if [ "${WITH_MATPLOTLIB:-0}" = "1" ]; then
    echo "[setup] Installing optional matplotlib..."
    "${PIP}" install matplotlib
  fi
fi

if [ "${SKYWALKER_REF}" = "worktree" ]; then
  SRC_DIR="${SKYWALKER_ROOT}"
else
  RESOLVED_FULL="$(git -C "${SKYWALKER_ROOT}" rev-parse --verify "${SKYWALKER_REF}^{commit}")"
  RESOLVED_SHA="$(git -C "${SKYWALKER_ROOT}" rev-parse --short "${RESOLVED_FULL}")"
  SRC_DIR="${ROOT_DIR}/build_fw/src"
  CURRENT_ARCHIVE_SHA=""
  if [ -f "${SRC_DIR}/.git_archive_sha" ]; then
    CURRENT_ARCHIVE_SHA="$(cat "${SRC_DIR}/.git_archive_sha")"
  fi
  if [ "${CURRENT_ARCHIVE_SHA}" != "${RESOLVED_FULL}" ] || [ ! -d "${SRC_DIR}/include" ]; then
    echo "[setup] Exporting read-only archive of skywalker_code '${SKYWALKER_REF}' (${RESOLVED_SHA}) -> ${SRC_DIR}"
    rm -rf "${SRC_DIR}"
    mkdir -p "${SRC_DIR}"
    git -C "${SKYWALKER_ROOT}" archive "${RESOLVED_FULL}" | tar -x -C "${SRC_DIR}"
    printf '%s\n' "${RESOLVED_FULL}" > "${SRC_DIR}/.git_archive_sha"
  fi
fi

PYBIND_DIR="$("${PY}" -c 'import pybind11; print(pybind11.get_cmake_dir())')"

echo "[setup] Configuring and building _skywalker_ctrl C++20 extension from ${SRC_DIR}..."
cmake -S "${ROOT_DIR}/cpp" -B "${ROOT_DIR}/cpp/build" -G Ninja \
  -Dpybind11_DIR="${PYBIND_DIR}" \
  -DSKYWALKER_ROOT="${SRC_DIR}" \
  -Wno-dev

cmake --build "${ROOT_DIR}/cpp/build" -j"$(nproc)"

echo "[setup] Verifying imports..."
"${PY}" -c "import sys; sys.path.insert(0, '${ROOT_DIR}/sim'); import mujoco, _skywalker_ctrl; print('mujoco:', mujoco.__version__, '| _skywalker_ctrl:', _skywalker_ctrl.CONTROL_BACKEND)"
echo "[setup] Done! Run: ${PY} ${ROOT_DIR}/sim/run_sim.py --with-mpc --traj rect --spin --delay-ms 10"
