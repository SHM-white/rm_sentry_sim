#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKYWALKER_WS="${SKYWALKER_WS:-/home/shm-white/skywalker_ws}"
SKYWALKER_CODE="${SKYWALKER_CODE:-${SKYWALKER_WS}/skywalker_code}"
WEST="${SKYWALKER_WS}/.venv/bin/west"
BUILD_ROOT="${ROOT_DIR}/build_fw"

if [ ! -x "${WEST}" ]; then
  echo "ERROR: west not found at ${WEST}" >&2
  exit 1
fi

PRISTINE_FLAG=""
if [ "${1:-}" = "-p" ] || [ ! -f "${BUILD_ROOT}/sentry_gimbal/build.ninja" ] || [ ! -f "${BUILD_ROOT}/sentry_chassis/build.ninja" ]; then
  PRISTINE_FLAG="-p always"
fi

mkdir -p "${BUILD_ROOT}"

echo "[build_firmware] Building sentry_gimbal (native_sim/native/64)..."
(
  cd "${SKYWALKER_CODE}"
  "${WEST}" build ${PRISTINE_FLAG} -b native_sim/native/64 \
    -d "${BUILD_ROOT}/sentry_gimbal" \
    applications/sentry_gimbal -- \
    -DEXTRA_CONF_FILE="${SKYWALKER_CODE}/applications/sentry_gimbal/boards/native_sim_native_64.conf" \
    -DDTC_OVERLAY_FILE="${SKYWALKER_CODE}/applications/sentry_gimbal/boards/native_sim_native_64.overlay"
)

echo "[build_firmware] Building sentry_chassis (native_sim/native/64)..."
(
  cd "${SKYWALKER_CODE}"
  "${WEST}" build ${PRISTINE_FLAG} -b native_sim/native/64 \
    -d "${BUILD_ROOT}/sentry_chassis" \
    applications/sentry_chassis -- \
    -DEXTRA_CONF_FILE="${SKYWALKER_CODE}/applications/sentry_chassis/boards/native_sim_native_64.conf" \
    -DDTC_OVERLAY_FILE="${SKYWALKER_CODE}/applications/sentry_chassis/boards/native_sim_native_64.overlay"
)

echo "[build_firmware] Built:"
echo "  - ${BUILD_ROOT}/sentry_gimbal/zephyr/zephyr.exe"
echo "  - ${BUILD_ROOT}/sentry_chassis/zephyr/zephyr.exe"
