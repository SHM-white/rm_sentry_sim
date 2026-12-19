# rm_sentry_sim 项目代理规范 (`AGENTS.md`)

## 1. 核心硬性规范：永远保持一键无参启动 (`./start.sh`)

本仓库面向用户的**唯一默认启动入口是根目录的 `./start.sh`**。所有后续功能开发、重构、场景扩展与缺陷修复，必须严格遵守以下启动规范：

1. **零参数一键启动**：用户只需在仓库根目录执行 `./start.sh`，**禁止要求用户手动传入任何命令行参数或设置前置环境变量**（如 `--preset`、`--target-car`、`--camera-stream`、`--realism`、`SIM_PRESET=...` 等）。
2. **新能力必须同步接入启动器**：凡新增仿真模式、靶车/视觉闭环选项、物理逼真度配置（`configs/realism*.yaml`、`configs/fidelity/*.yaml`）、机器人模型或外部联动能力，必须**同步更新 `sim/launcher.py`（GUI 与 TUI 两套界面均需覆盖）**并给出开箱即用的默认值；禁止只提供需要记忆命令行参数的启动方式。
3. **前置依赖与编译全自动**：Python `.venv`、`requirements.txt` 依赖校验、双板 Zephyr 固件（`scripts/build_firmware.sh`）、C++ 控制扩展（`scripts/setup.sh`）以及联动自瞄程序（`RM2026-AutoAim/build/auto_aim_debug_mpc`）的缺失/版本过期检测与自动构建，必须收敛在 `start.sh` 与 `sim/launcher.py` 内部自动完成，不得要求用户手动依次执行多条准备命令。
4. **底层 CLI 仅服务于自动化与测试**：`sim/run_hil.py`、`sim/run_vision_loop.py`、`sim/run_sim.py` 的命令行参数仅用于自动化回归测试、批量基准评测与脚本编排；日常调试与演示入口统一走 `./start.sh`。
5. **配置显式下发与持久化迁移**：
   - `sim/launcher.py` 调用底层脚本时必须显式传递 `--preset`、`--realism` 等关键参数，避免外部环境变量或脚本隐式默认预设劫持用户在启动器中的选择。
   - 若修改默认场景或 `launcher_prefs.json` 字段语义，必须递增 `PREFS_VERSION` 完成平滑升级，防止旧缓存把新默认能力遮蔽。
6. **多环境兼容与子进程干净回收**：
   - 桌面环境运行 `./start.sh` 打开图形启动器（支持 3D 视图 + 1440×1080 离屏 EGL 相机渲染并发，互不冲突）；SSH/无桌面环境自动回退为交互式终端启动器（支持直接回车按默认/上次配置一键启动）。
   - 经启动器拉起的所有子进程树（双板 Zephyr、`HILViewer`、控制面板、`RM2026-AutoAim`）必须响应 `SIGTERM`/`SIGINT` 完整退出，不得遗留孤儿进程或锁死 `/tmp/rm_sentry_*` 套接字。

## 2. 默认启动场景与联动仓库

- **默认场景**：全套视觉自瞄闭环（双板实固件 HIL + 4 装甲板旋转靶车 + 1440×1080 离屏相机自动标定 + 自动拉起 `RM2026-AutoAim` YOLO/MPC + 实车云台逼真度 `configs/realism_gimbal_real.yaml` + 退出时自动输出弹道命中率统计）。
- **电控固件仓库**：`/home/shm-white/skywalker_ws/skywalker_code`（可通过 `SKYWALKER_ROOT` / `SKYWALKER_CODE` 覆盖；`build_firmware.sh` 与 `setup.sh` 以只读 `git archive` 方式导出，禁止在本仓库脚本中改写 `skywalker_code` 工作区）。
- **视觉自瞄仓库**：`/home/shm-white/RM2026-AutoAim`（可通过 `RM2026_AUTOAIM` 覆盖；默认二进制 `build/auto_aim_debug_mpc`，自动标定配置写入 `configs/sentry_mujoco.yaml`）。

## 3. 修改启动链路后的必做校验

每次修改 `start.sh`、`sim/launcher.py`、`sim/run_vision_loop.py`、`sim/run_hil.py` 或 `sim/visualizer.py` 后，提交前必须确认：

1. `bash -n start.sh` 与 `.venv/bin/python -m py_compile` 全部通过；
2. 无参运行 `./start.sh` 时的默认配置（`launcher._load_prefs()`）与生成命令（`launcher._run_cmd()`）正确，无隐式 preset 冲突；
3. 至少验证一次启动与 `SIGTERM` 停止流程，确认所有子进程（含 `zephyr.exe` 与 `auto_aim_debug_mpc`）均能干净退出。
