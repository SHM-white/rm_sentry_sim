#!/usr/bin/env bash
set -euo pipefail

# rm_sentry_sim 唯一默认一键启动入口：始终无参运行 `./start.sh` 即可。
# 自动完成 Python 虚拟环境、依赖补齐与图形/终端启动器拉起。

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${ROOT_DIR}/.venv/bin/python"
PIP="${ROOT_DIR}/.venv/bin/pip"
SKYWALKER_ROOT="${SKYWALKER_ROOT:-/home/shm-white/skywalker_ws/skywalker_code}"

_default_fw_ref() {
  if [ -d "${SKYWALKER_ROOT}" ] && git -C "${SKYWALKER_ROOT}" rev-parse --verify "dev^{commit}" >/dev/null 2>&1; then
    echo "dev"
  else
    echo "main"
  fi
}

if [ ! -x "${PY}" ]; then
  DEFAULT_REF="$(_default_fw_ref)"
  echo "[start] 未找到 ${PY}，正在自动初始化仿真环境 (ref=${DEFAULT_REF})..."
  bash "${ROOT_DIR}/scripts/setup.sh" --ref "${DEFAULT_REF}"
elif ! "${PY}" -c "import mujoco, numpy, yaml, PIL, serial, PySide6" >/dev/null 2>&1; then
  echo "[start] 检测到 Python 依赖不完整，正在自动补齐 requirements.txt..."
  "${PIP}" install -q -r "${ROOT_DIR}/requirements.txt"
fi

# 避免外部 shell 遗留的 SIM_PRESET 环境变量意外劫持启动器内选定的场景/逼真度配置
unset SIM_PRESET || true

exec "${PY}" "${ROOT_DIR}/sim/launcher.py" "$@"
