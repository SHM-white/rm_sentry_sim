#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKYWALKER_WS="${SKYWALKER_WS:-/home/shm-white/skywalker_ws}"
SKYWALKER_CODE="${SKYWALKER_CODE:-${SKYWALKER_WS}/skywalker_code}"
WEST="${SKYWALKER_WS}/.venv/bin/west"
BUILD_ROOT="${ROOT_DIR}/build_fw"
HIL_MODULE_DIR="${ROOT_DIR}/hil_module"
SKYWALKER_REF="${SKYWALKER_REF:-main}"
FORCE_PRISTINE=0
PY_BIN="${ROOT_DIR}/.venv/bin/python"
if [ ! -x "${PY_BIN}" ]; then PY_BIN="python3"; fi
MANIFEST="${ROOT_DIR}/sim/run_manifest.py"

usage() {
  cat <<EOF
Usage: $(basename "$0") [--ref <git-ref|worktree>] [-p|--pristine]
  --ref <ref>    Build skywalker_code from a git ref via read-only git archive (default: main).
                 Pass '--ref worktree' to compile the live working tree in ${SKYWALKER_CODE}.
  -p, --pristine Force pristine Zephyr rebuild.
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

if [ ! -x "${WEST}" ]; then
  echo "ERROR: west not found at ${WEST}" >&2
  exit 1
fi

if [ ! -d "${SKYWALKER_CODE}" ]; then
  echo "ERROR: skywalker_code not found at ${SKYWALKER_CODE}" >&2
  exit 1
fi

mkdir -p "${BUILD_ROOT}"
META_FILE="${BUILD_ROOT}/firmware_meta.json"
PREV_FULL_SHA=""
PREV_REF=""
PREV_SOURCE_DIR=""
if [ -f "${META_FILE}" ]; then
  prev_meta="$("${PY_BIN}" - "${META_FILE}" <<'PYMETA'
import json
import sys
try:
    with open(sys.argv[1], encoding="utf-8") as f:
        meta = json.load(f)
except (ValueError, OSError):
    meta = {}
for field in ("full_sha", "ref", "source_dir"):
    print(meta.get(field, "") if isinstance(meta, dict) else "")
PYMETA
)"
  mapfile -t previous <<< "${prev_meta}"
  PREV_FULL_SHA="${previous[0]:-}"
  PREV_REF="${previous[1]:-}"
  PREV_SOURCE_DIR="${previous[2]:-}"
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

echo "[build_firmware] Built (${SKYWALKER_REF} @ ${RESOLVED_SHA}):"
echo "  - ${BUILD_ROOT}/sentry_gimbal/zephyr/zephyr.exe"
echo "  - ${BUILD_ROOT}/sentry_chassis/zephyr/zephyr.exe"
