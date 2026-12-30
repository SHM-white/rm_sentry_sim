# RoboMaster 双 Yaw + Pitch 舵轮哨兵 MuJoCo 仿真平台 (`rm_sentry_sim`)

基于 MuJoCo 的 RoboMaster 双 Yaw + Pitch 全向舵轮哨兵闭环仿真环境，支持 **Zephyr 双板真实固件在环仿真（HIL）** 与 **直连 C++ 控制器仿真**，并可直接对接外部自瞄上位机、导航端及实时波形工具。

---

## 1. 联动项目与生态接口

本仓库作为物理仿真与硬件桥接底座，与以下外部项目及工具直接联动：

### ① 电控固件：`skywalker_code`
- **默认路径**：`/home/shm-white/skywalker_ws/skywalker_code`（可通过环境变量 `SKYWALKER_ROOT` 或 `SKYWALKER_CODE` 覆盖）
- **联动方式**：
  - **HIL 双板固件仿真（推荐）**：`scripts/build_firmware.sh` 通过只读 `git archive` 导出 `skywalker_code` 指定分支（`main` / `dev` / `worktree`），结合本仓库的 `hil_module/` 虚拟驱动编译为 Zephyr `native_sim/native/64` 可执行文件（`build_fw/sentry_gimbal` 与 `build_fw/sentry_chassis`），在**不修改 `skywalker_code` 工作区**的前提下直接运行真实电控代码。
  - **直连 C++ 控制器**：`scripts/setup.sh` 将 `skywalker_code` 的核心控制算法编译为 Python C++ 扩展（`sim/_skywalker_ctrl*.so`），供 `sim/run_sim.py` 以 1000 Hz 闭环调用。

### ② 自瞄上位机：`RM2026-AutoAim`
- **默认路径**：`/home/shm-white/RM2026-AutoAim`
- **联动方式**：
  - 不加 `--with-mpc` 启动 `sim/run_hil.py` 或 `sim/run_sim.py` 时，仿真器会创建虚拟串口 `/tmp/rm_sentry_mpc`（MCU 端为 `/tmp/rm_sentry_mcu`，支持可调收发延迟）。
  - 将 `RM2026-AutoAim/configs/sentry.yaml` 中的 `com_port` 修改为 `"/tmp/rm_sentry_mpc"`（参考 [`configs/rm2026_autoaim_sentry_sim.yaml`](configs/rm2026_autoaim_sentry_sim.yaml)），即可使用 AB 协议与仿真云台进行闭环联调。
  - 离线对比测试时，可加上 `--with-mpc` 启动内置的 [`sim/mpc_client.py`](sim/mpc_client.py)（复现了 `RM2026-AutoAim` 的 TinyMPC 规划器，并读取其 `configs/sentry.yaml` 参数）。

### ③ 导航上位机 / 裁判系统 / 板间通信（虚拟串口 PTY）
在 HIL 模式（[`sim/run_hil.py`](sim/run_hil.py)）下，仿真器自动创建以下虚拟串口端点供外部模块或脚本接入：

| 虚拟串口路径 | 用途 |
|---|---|
| `/tmp/rm_sentry_mpc` | 自瞄上位机（`RM2026-AutoAim` / `mpc_client.py`）↔ 云台板 AB 协议串口 |
| `/tmp/rm_sentry_nav` | 外部导航上位机 → 底盘/云台导航控制串口 |
| `/tmp/rm_sentry_rc` | DR16 遥控器虚拟输入通道（18 字节标准帧） |
| `/tmp/rm_sentry_ref` | 裁判系统状态虚拟输入通道 |
| `/tmp/rm_sentry_ib_g` ↔ `/tmp/rm_sentry_ib_c` | `sentry_gimbal` 与 `sentry_chassis` 双板间内部通信桥 |

### ④ 遥测与波形分析：PlotJuggler / 内置实时绘图
- 仿真器默认以 200 Hz 向 `127.0.0.1:9870` 发送 UDP JSON 遥测数据（详见 [`sim/telemetry.py`](sim/telemetry.py) 与 [`configs/sim_config.yaml`](configs/sim_config.yaml)）。
- **PlotJuggler**：打开 PlotJuggler → 选择 `UDP Server` 监听端口 `9870`，或直接导入布局文件 [`configs/plotjuggler_sentry_sim.xml`](configs/plotjuggler_sentry_sim.xml)。
- **内置轻量绘图**：运行 `sim/run_sim.py --live-plot` 启动 [`sim/live_plot.py`](sim/live_plot.py)。

---

## 2. 一键无参启动（唯一推荐入口）

```bash
cd ~/rm_sentry_sim
./start.sh
```

无需传任何启动参数或环境变量。`start.sh` 会自动补齐 Python 依赖并打开 [`sim/launcher.py`](sim/launcher.py) 图形化启动器（SSH/无桌面环境下自动回退为终端交互菜单，直接回车即可一键开跑），默认预选**全套视觉自瞄闭环**：
- **仿真场景**：全套视觉自瞄闭环（双板实固件 HIL + 4 装甲板靶车 + 1440×1080 离屏相机自动标定 + 自动拉起 `RM2026-AutoAim` YOLO/MPC + 弹道命中率统计）、独立双板 HIL 或直连 C++ 控制器
- **物理逼真度**：默认加载实车云台噪声模型（`configs/realism_gimbal_real.yaml`），亦可一键切换标准物理仿真或现象复现预设（`repro_all` / `bug1` / `bug2` / `replay`）
- **电控固件与自瞄自动编译**：一键切换 `skywalker_code` 分支（`dev` / `main` / `worktree`），启动前自动检测并编译缺失/过期固件与 `RM2026-AutoAim`
- **自瞄配置（可选）**：`sim/launcher.py` 支持用 `--autoaim-config <path>` 覆盖默认自瞄配置。
- **记忆上次配置**：点击「🚀 一键启动仿真」后自动记住配置，停止时自动回收所有子进程并输出命中率统计（启动规范见 [`AGENTS.md`](AGENTS.md)）

---

## 3. 手动初始化与命令行运行

### 3.1 环境准备与固件编译

```bash
cd ~/rm_sentry_sim

# 1. 编译 C++ 控制扩展 _skywalker_ctrl（默认拉取 skywalker_code 'main'，可选 --ref dev / --ref worktree）
bash scripts/setup.sh --ref main

# 2. 编译 Zephyr 双板仿真固件（sentry_gimbal + sentry_chassis）
bash scripts/build_firmware.sh --ref main
```

### 3.2 运行 HIL 双板真实固件仿真

```bash
# 默认加载 models/sentry_lite.xml + 内置 TinyMPC（rect 轨迹，10ms 串口延迟）
.venv/bin/python sim/run_hil.py --with-mpc --traj rect --delay-ms 10

# 不启动内置 TinyMPC，等待外部 RM2026-AutoAim 连接 /tmp/rm_sentry_mpc
.venv/bin/python sim/run_hil.py --delay-ms 10

# 直接以遥控器手动模式启动
.venv/bin/python sim/run_hil.py --start-mode manual
```

### 3.3 运行直连 C++ 仿真

```bash
.venv/bin/python sim/run_sim.py --with-mpc --traj rect
# 无头模式限时运行（适合自动化测试）
.venv/bin/python sim/run_sim.py --mode fixed --headless --no-panel --no-tty-keys --duration 2.0
```

---

## 4. 机器人模型与 SolidWorks URDF 导入

当前系统默认模型已设置为 [`models/sentry_lite.xml`](models/sentry_lite.xml)（已在 [`configs/sim_config.yaml`](configs/sim_config.yaml)、[`sim/run_hil.py`](sim/run_hil.py) 与 [`sim/run_sim.py`](sim/run_sim.py) 中设为默认）。如需临时切换回内置占位模型，可在启动时指定 `--model models/sentry.xml`。

### 导入新的 SolidWorks URDF

使用 [`tools/urdf_to_mjcf.py`](tools/urdf_to_mjcf.py) 将 SolidWorks 导出的 URDF 转换为仿真器可直接加载的 MJCF：

```bash
.venv/bin/python tools/urdf_to_mjcf.py \
  --urdf /path/to/robot.urdf \
  --meshdir /path/to/meshes \
  --output models/sentry_cad.xml \
  --sim-names \
  --base-z 0.005

# 使用新生成的模型启动仿真
.venv/bin/python sim/run_hil.py --model models/sentry_cad.xml --with-mpc
```

- `--sim-names`：自动将 `front_left_steer_joint` / `front_left_wheel_joint` / `large_yaw_joint` 等 SolidWorks 关节与执行器映射为仿真器标准名称（`fl_steer_joint` / `fl_drive_joint` / `big_yaw_joint` 等），并自动注入 `head_imu`、`carrier_imu`、`chassis_imu` 传感器与 `muzzle_site`。
- `--base-z`：设置自动添加的 `freejoint` 初始离地高度（m）。

---

## 5. 零冲突交互控制说明

MuJoCo 3D 视图窗口会占用 `A-Z`、`0-5`、`Space`、`[`、`]`、`Left/Right`、`F1-F5` 等原生快捷键。为此仿真器同时提供三套互不干扰的控制通道：

1. **独立悬浮控制面板（默认自动弹出，可用 `--no-panel` 关闭）**：支持长按 `WASD`（底盘移动）与 `IJKL` / 方向键（云台瞄准），以及 `1-5` 切模式、`T`（小陀螺）、`F`（开火）、`X`（急停）、`Space`/`P`（暂停）、`R`（复位）、`[`/`]`（串口延迟调节）。
2. **终端直连按键（聚焦启动终端即可使用，可用 `--no-tty-keys` 关闭）**：按键映射与悬浮面板一致。
3. **MuJoCo 3D 窗口专用无冲突按键**：

| 3D 窗口按键 | HIL 模式 (`run_hil.py`) | 直连仿真 (`run_sim.py`) |
|---|---|---|
| `F6` / `F7` / `F8` / `F9` / `F10` | `Safe` / `Manual` / `Nav` / `Cruise` / `Cruise+Spin` | `Mode` / `Spin` / `FF` / `Limits` / `Ideal/Real` |
| `6` / `7` | 切换小陀螺 / 切换开火 | 切换小陀螺 / 切换前馈 |
| `8` / `9` | 视觉串口延迟 `-5ms` / `+5ms` | 视觉串口延迟 `-5ms` / `+5ms` |
| `F11` / `F12` | 暂停-继续 / 重置物理状态 | 暂停-继续 / 重置物理状态 |
| `Numpad 8/2/4/6` | 底盘前 / 后 / 左 / 右移动 | 底盘前 / 后 / 左 / 右移动 |
| `Numpad 7/9` & `Up/Down` (或 `KP +/-`) | 云台 Yaw 左/右 & Pitch 上/下 | — |
| `Numpad 5` / `Delete` / `End` | 停止所有手动运动与瞄准 | 停止底盘运动 |
| `Numpad 0` / `Numpad .` | 切换小陀螺 / 切换开火 | — |

---

## 6. 全链路自动化验证

运行四阶段回归测试（模型极性检查、C++ 闭环控制、虚拟串口 AB 协议 + TinyMPC 延迟对比、URDF 转换校验）：

```bash
.venv/bin/python tests/verify_all.py
```

- **视觉闭环批量评测**：[`scripts/run_vision_matrix.py`](scripts/run_vision_matrix.py) 可用 `--autoaim-config <path>` 指定自瞄配置。
  - 同时评测多种物理逼真度时，按预设分组汇总到 Markdown 的 `### By Realism` 和 JSON 的 `by_realism_summary`。
  - 同时使用 `--compare` 和 `--out-csv` 时，导出的 CSV 包含相对基线的差值列。
- [**Sim2Real 基准实验 A–H**](docs/sim2real_benchmark.md)（每轮 12 秒）：在 `nominal` 和 `gap` 预设下，`Hybrid MIT kd=1.90` 优于 `NativeVelocity`。
  - 台架验证完成前，实车仍默认使用 `NativeVelocity`，严重机械故障下也优先使用该模式。

---

## 7. 目录结构

```text
rm_sentry_sim/
├── configs/                 # 仿真参数、RM2026-AutoAim 串口配置、PlotJuggler 布局
├── cpp/                     # _skywalker_ctrl pybind11 封装源码
├── hil_module/              # Zephyr native_sim MuJoCo HIL 虚拟硬件驱动
├── models/                  # MuJoCo 模型（默认 sentry_lite.xml、原版 sentry.xml 等）
├── scripts/                 # setup.sh / build_firmware.sh / create_socat_pty.sh
├── sim/                     # run_hil.py / run_sim.py / hw_bridge.py / launcher.py 等
├── tests/                   # verify_all.py 全链路自动化测试
├── tools/                   # urdf_to_mjcf.py SolidWorks URDF 转换工具
└── start.sh                 # 一键图形化/终端启动入口
```
