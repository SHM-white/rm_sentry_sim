#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKYWALKER_WS="${SKYWALKER_WS:-/home/shm-white/skywalker_ws}"
SKYWALKER_CODE="${SKYWALKER_CODE:-${SKYWALKER_WS}/skywalker_code}"
WEST="${SKYWALKER_WS}/.venv/bin/west"
BUILD_ROOT="${ROOT_DIR}/build_fw"
BIG_YAW_BACKEND="native"
HIL_MODULE_DIR="${ROOT_DIR}/hil_module"
SKYWALKER_REF="${SKYWALKER_REF:-main}"
FORCE_PRISTINE=0
PY_BIN="${ROOT_DIR}/.venv/bin/python"
if [ ! -x "${PY_BIN}" ]; then PY_BIN="python3"; fi
MANIFEST="${ROOT_DIR}/sim/run_manifest.py"

usage() {
  cat <<EOF
Usage: $(basename "$0") [--ref <git-ref|worktree>] [-p|--pristine]
       [--big-yaw-backend <native|mit>] [--build-root <dir>]
  --ref <ref>    Build skywalker_code from a git ref via read-only git archive (default: main).
                 Pass '--ref worktree' to compile the live working tree in ${SKYWALKER_CODE}.
  -p, --pristine Force pristine Zephyr rebuild.
  --big-yaw-backend <native|mit>  Big yaw backend for both boards (default: native).
  --build-root <dir>              Firmware output directory (default: ${ROOT_DIR}/build_fw).
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    -p|--pristine)
      FORCE_PRISTINE=1
      shift
      ;;
    --ref)
      SKYWALKER_REF="${2:?--ref requires an argument}"
      shift 2
      ;;
    --ref=*)
      SKYWALKER_REF="${1#*=}"
      shift
      ;;
    --big-yaw-backend)
      BIG_YAW_BACKEND="${2:?--big-yaw-backend requires an argument}"
      shift 2
      ;;
    --build-root)
      BUILD_ROOT="${2:?--build-root requires an argument}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: Unknown argument: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

BACKEND_FLAGS=()
case "${BIG_YAW_BACKEND}" in
  native) ;;
  mit) BACKEND_FLAGS=(-DEXTRA_CXXFLAGS=-DSKYWALKER_BIG_YAW_BACKEND_MODE=1) ;;
  *)
    echo "ERROR: --big-yaw-backend must be native or mit" >&2
    exit 1
    ;;
esac

if [ ! -x "${WEST}" ]; then
  echo "ERROR: west not found at ${WEST}" >&2
  exit 1
fi

if [ ! -d "${SKYWALKER_CODE}" ]; then
  echo "ERROR: skywalker_code not found at ${SKYWALKER_CODE}" >&2
  exit 1
fi

mkdir -p -- "${BUILD_ROOT}"
BUILD_ROOT="$(CDPATH= cd -P -- "${BUILD_ROOT}" && pwd)"
META_FILE="${BUILD_ROOT}/firmware_meta.json"
PREV_FULL_SHA=""
PREV_REF=""
PREV_SOURCE_DIR=""
PREV_BACKEND=""
if [ -f "${META_FILE}" ]; then
  prev_meta="$("${PY_BIN}" - "${META_FILE}" <<'PYMETA'
import json
import sys
try:
    with open(sys.argv[1], encoding="utf-8") as f:
        meta = json.load(f)
except (ValueError, OSError):
    meta = {}
for field in ("full_sha", "ref", "source_dir", "big_yaw_backend"):
    print(meta.get(field, "") if isinstance(meta, dict) else "")
PYMETA
)"
  mapfile -t previous <<< "${prev_meta}"
  PREV_FULL_SHA="${previous[0]:-}"
  PREV_REF="${previous[1]:-}"
  PREV_SOURCE_DIR="${previous[2]:-}"
  PREV_BACKEND="${previous[3]:-}"
fi
if [ "${PREV_BACKEND}" != "${BIG_YAW_BACKEND}" ]; then
  FORCE_PRISTINE=1
fi

if [ "${SKYWALKER_REF}" = "worktree" ]; then
  SRC_DIR="${SKYWALKER_CODE}"
  wt_info="$("${PY_BIN}" "${MANIFEST}" --worktree-info "${SKYWALKER_CODE}" --hil-module "${HIL_MODULE_DIR}" |
    "${PY_BIN}" -c '
import json, sys
state = json.load(sys.stdin)
print(state["head_sha"])
print(state["short_sha"])
print(int(state["dirty"]))
print(state["fingerprint"])
print(json.dumps(state["changed_files"]))
print(state["hil_module_fingerprint"])
')"
  mapfile -t wt <<< "${wt_info}"
  HEAD_SHA="${wt[0]}"
  SHORT_SHA="${wt[1]}"
  WORKTREE_DIRTY="${wt[2]}"
  WORKTREE_FP="${wt[3]}"
  WORKTREE_CHANGED_JSON="${wt[4]}"
  HIL_MODULE_FP="${wt[5]}"
  RESOLVED_FULL="${HEAD_SHA}+worktree:${WORKTREE_FP}"
  RESOLVED_SHA="${SHORT_SHA}+wt:${WORKTREE_FP}"
  # Ninja tracks edits within the same live source tree.
  if [ "${PREV_REF}" != "worktree" ] || [ "${PREV_SOURCE_DIR}" != "${SRC_DIR}" ]; then
    FORCE_PRISTINE=1
  fi
  echo "[build_firmware] Using live working tree: ${SRC_DIR} (${RESOLVED_SHA})"
else
  RESOLVED_FULL="$(git -C "${SKYWALKER_CODE}" rev-parse --verify "${SKYWALKER_REF}^{commit}")"
  RESOLVED_SHA="$(git -C "${SKYWALKER_CODE}" rev-parse --short "${RESOLVED_FULL}")"
  SRC_DIR="${BUILD_ROOT}/src"
  CURRENT_ARCHIVE_SHA=""
  if [ -f "${SRC_DIR}/.git_archive_sha" ]; then
    CURRENT_ARCHIVE_SHA="$(cat "${SRC_DIR}/.git_archive_sha")"
  elif [ -e "${SRC_DIR}" ] && ! rmdir -- "${SRC_DIR}" 2>/dev/null; then
    echo "ERROR: Refusing to replace unmarked source directory: ${SRC_DIR}" >&2
    exit 1
  fi
  if [ "${FORCE_PRISTINE}" = "1" ] || [ "${CURRENT_ARCHIVE_SHA}" != "${RESOLVED_FULL}" ] || [ ! -d "${SRC_DIR}/applications/sentry_gimbal" ]; then
    echo "[build_firmware] Exporting read-only archive of skywalker_code '${SKYWALKER_REF}' (${RESOLVED_SHA}) -> ${SRC_DIR}"
    rm -rf "${SRC_DIR}"
    mkdir -p "${SRC_DIR}"
    git -C "${SKYWALKER_CODE}" archive "${RESOLVED_FULL}" | tar -x -C "${SRC_DIR}"
    printf '%s\n' "${RESOLVED_FULL}" > "${SRC_DIR}/.git_archive_sha"
    FORCE_PRISTINE=1
  else
    echo "[build_firmware] Reusing archived skywalker_code '${SKYWALKER_REF}' (${RESOLVED_SHA}) in ${SRC_DIR}"
  fi
  if [ "${PREV_FULL_SHA}" != "${RESOLVED_FULL}" ]; then
    FORCE_PRISTINE=1
  fi
  HEAD_SHA="${RESOLVED_FULL}"
  WORKTREE_DIRTY="0"
  WORKTREE_FP="archive"
  WORKTREE_CHANGED_JSON="[]"
  HIL_MODULE_FP="$("${PY_BIN}" "${MANIFEST}" --hil-module "${HIL_MODULE_DIR}")"
fi

if [ ! -f "${BUILD_ROOT}/sentry_gimbal/build.ninja" ] || [ ! -f "${BUILD_ROOT}/sentry_chassis/build.ninja" ]; then
  FORCE_PRISTINE=1
fi
PRISTINE_FLAG=""
USED_PRISTINE=0
if [ "${FORCE_PRISTINE}" = "1" ]; then
  PRISTINE_FLAG="-p always"
  USED_PRISTINE=1
fi

# Explicitly enumerate Zephyr modules so west uses the archived skywalker_code
# ref plus our decoupled hil_module without modifying skywalker_ws/skywalker_code.
ZEPHYR_MODULES_LIST="${SRC_DIR};${HIL_MODULE_DIR}"
for extra_mod in \
  "${SKYWALKER_WS}/modules/hal/cmsis" \
  "${SKYWALKER_WS}/modules/lib/cmsis-dsp" \
  "${SKYWALKER_WS}/modules/hal/cmsis_6" \
  "${SKYWALKER_WS}/modules/hal/st" \
  "${SKYWALKER_WS}/modules/hal/stm32" \
  "${SKYWALKER_WS}/bootloader/mcuboot" \
  "${SKYWALKER_WS}/modules/debug/segger"; do
  if [ -d "${extra_mod}" ]; then
    ZEPHYR_MODULES_LIST="${ZEPHYR_MODULES_LIST};${extra_mod}"
  fi
done

echo "[build_firmware] Building sentry_gimbal (native_sim/native/64) from ${SKYWALKER_REF} @ ${RESOLVED_SHA}..."
(
  cd "${SKYWALKER_WS}"
  "${WEST}" build ${PRISTINE_FLAG} -b native_sim/native/64 \
    -d "${BUILD_ROOT}/sentry_gimbal" \
    "${SRC_DIR}/applications/sentry_gimbal" -- \
    "${BACKEND_FLAGS[@]}" \
    -DZEPHYR_MODULES="${ZEPHYR_MODULES_LIST}" \
    -DSKYWALKER_CODE_SRC="${SRC_DIR}" \
    -DEXTRA_CONF_FILE="${HIL_MODULE_DIR}/boards/sentry_gimbal_native_sim.conf" \
    -DDTC_OVERLAY_FILE="${HIL_MODULE_DIR}/boards/sentry_gimbal_native_sim.overlay"
)

echo "[build_firmware] Building sentry_chassis (native_sim/native/64) from ${SKYWALKER_REF} @ ${RESOLVED_SHA}..."
(
  cd "${SKYWALKER_WS}"
  "${WEST}" build ${PRISTINE_FLAG} -b native_sim/native/64 \
    -d "${BUILD_ROOT}/sentry_chassis" \
    "${SRC_DIR}/applications/sentry_chassis" -- \
    "${BACKEND_FLAGS[@]}" \
    -DZEPHYR_MODULES="${ZEPHYR_MODULES_LIST}" \
    -DSKYWALKER_CODE_SRC="${SRC_DIR}" \
    -DEXTRA_CONF_FILE="${HIL_MODULE_DIR}/boards/sentry_chassis_native_sim.conf" \
    -DDTC_OVERLAY_FILE="${HIL_MODULE_DIR}/boards/sentry_chassis_native_sim.overlay"
)

"${PY_BIN}" "${MANIFEST}" --write-fw-meta "${META_FILE}" \
  --ref "${SKYWALKER_REF}" --sha "${RESOLVED_SHA}" --full-sha "${RESOLVED_FULL}" \
  --source-dir "${SRC_DIR}" --head-sha "${HEAD_SHA}" --dirty "${WORKTREE_DIRTY}" \
  --fingerprint "${WORKTREE_FP}" --changed-files-json "${WORKTREE_CHANGED_JSON}" \
  --hil-fp "${HIL_MODULE_FP}" --pristine "${USED_PRISTINE}" \
  --gimbal-exe "${BUILD_ROOT}/sentry_gimbal/zephyr/zephyr.exe" \
  --chassis-exe "${BUILD_ROOT}/sentry_chassis/zephyr/zephyr.exe"

"${PY_BIN}" - "${META_FILE}" "${BIG_YAW_BACKEND}" <<'PYMETA'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
meta = json.loads(path.read_text(encoding="utf-8"))
meta["big_yaw_backend"] = sys.argv[2]
path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
PYMETA

echo "[build_firmware] Built (${SKYWALKER_REF} @ ${RESOLVED_SHA}):"
echo "  - ${BUILD_ROOT}/sentry_gimbal/zephyr/zephyr.exe"
echo "  - ${BUILD_ROOT}/sentry_chassis/zephyr/zephyr.exe"
