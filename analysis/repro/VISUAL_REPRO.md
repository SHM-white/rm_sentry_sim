# 可视化复现入口（MuJoCo 3D 窗口）

> 想用 **start.sh + 切 git 分支** 直接复现、并自己操作的话，见 [BRANCHES.md](BRANCHES.md)。

前提：仓库已按 README 编译好 `build_fw/`（两个 Zephyr `zephyr.exe`）和 `.venv`；在有显示的环境
（本机桌面 / WSLg）直接运行会在 MuJoCo 3D 窗口里看到机器人。所有命令都在仓库根目录执行。

## 一键运行

```bash
# 现象 1：手动档无指令，大 Yaw 方向/编码器符号接反 → 约 26 s 后自转失控
.venv/bin/python analysis/repro/visual_repro.py bug1

# 现象 2：手动档右摇杆 1 Hz 小幅摆头 → 停杆后大 Yaw 约 2 Hz 来回振荡约 3 s
.venv/bin/python analysis/repro/visual_repro.py bug2

# 实车上位机轨迹：回放 data/real_runs/ 的实车 MPC 指令，与实车 3.833 Hz 响应叠图
.venv/bin/python analysis/repro/visual_repro.py replay

# 自由驾驶：自己控制仿真里的车（控制面板 + 终端按键 + 3D 窗口快捷键，一直跑到关窗口/Ctrl+C）
.venv/bin/python analysis/repro/visual_repro.py drive
```

- 默认时长：`bug1 = 70 s`、`bug2 = 24 s`、`replay = 34 s`；可用 `--duration 30` 覆盖。
- 3D 窗口快捷键（不占用 MuJoCo 原生键位）：`F6`~`F10` 切模式、`F11` 暂停、`F12` 复位、
  `6` 小陀螺、`8/9` 视觉串口延迟、`Numpad` 底盘/云台、`Del/End` 停止手动运动。
  也可以直接用终端按键（`P` 暂停、`R` 复位、`X` 停、`1`~`5` 模式）。
- 不加 `--headless` 时开窗口；加 `--headless` 则不弹窗、仍然跑完整时长并自动出图，适合远程/录数据：
  ```bash
  .venv/bin/python analysis/repro/visual_repro.py bug1 --headless
  ```

## 怎么控制仿真里的车

`bug1` / `bug2` / `replay` 三个 case 为了复现实验，遥控输入被场景脚本锁定了（否则你打杆会破坏复现），
所以它们不能手动开车。想自己驾驶用 **`drive`**，或直接运行：

```bash
.venv/bin/python sim/run_hil.py --start-mode manual
# 或 ./start.sh 启动器里选 HIL + 初始模式 Manual
```

`drive` 模式启动后约 2.6 s 会完成 SAFE 姿态标定并自动切到 `MANUAL`，之后有三套互不冲突的通道
（`run_hil.py` 默认全部开启）：

| 通道 | 底盘 | 云台瞄准 | 模式/动作 |
|---|---|---|---|
| 悬浮控制面板（默认自动弹出的独立窗口） | 长按 `W/A/S/D` | 长按 `I/J/K/L` 或方向键 | `1`~`5` 模式、`T` 小陀螺、`F` 开火、`X` 急停、`Space`/`P` 暂停、`R` 复位、`[`/`]` 视觉延迟 |
| 启动它的终端（需聚焦终端） | `W/A/S/D` | `I/J/K/L`/方向键 | 同上 |
| MuJoCo 3D 窗口（零冲突键，窗口要获得焦点） | `Numpad 8/2/4/6` 前/后/左/右 | `Numpad 7/9` yaw 左/右，`Up/Down` 或 `KP +/-` pitch | `F6`~`F10` Safe/Manual/Nav/Cruise/Cruise+Spin、`6` 小陀螺、`7` 开火、`8/9` 延迟、`F11` 暂停、`F12` 复位、`Numpad 5`/`Del`/`End` 停 |

注意：

- 控制只在 **MANUAL** 模式有效；如果面板/窗口显示的不是 `MANUAL`，按 `F7` 或面板 `2`。
- 底盘平移是"车体速度"指令，按一下按住的时长决定走多远；云台 yaw 会同时带动大/小 Yaw。
- `drive --headless` 必须带 `--duration`（无窗口时没有退出条件），例如：
  `.venv/bin/python analysis/repro/visual_repro.py drive --headless --duration 10`。
- `--no-panel` / `--no-tty-keys` 会分别关掉面板/终端通道；不加就是全开。

## 每个 case 看什么

### bug1：现象 1（方向符号翻反，正反馈失控）

`visual_repro.py bug1` 在 `import run_hil` 前把仿真桥里的 `hw_bridge.BIG_YAW_DIR` 从 `-1` 翻成 `+1`，
模拟"实际电机/编码器方向与固件 `reference_big_yaw.direction = -1` 相反"。预期：

| 时间 | 现象 |
|---|---|
| 0–26 s | 机器人基本不动；终端 `sy=` 缓慢漂移（约 +0.013 rad） |
| ~26.2 s | 大 Yaw 在约 1 s 内从 0 加速到 **−7.6 rad/s** 并饱和 |
| 之后 | 小 Yaw 被顶到 **+0.89 rad** 软限位；70 s 内不再自停（实车"最后自己停"还需另一路超时/限位，见 `BUG1_SIGN_HYPOTHESIS.md`） |

退出后自动生成 `analysis/repro/out/visual_bug1.png`（四联图：小 Yaw、大 Yaw 速度/角度、头部世界角）。
对照已存的实验结果：[bug1_sign_flip.png](out/bug1_sign_flip.png)。

### bug2：现象 2（停杆后的 2 Hz 尾部振荡）

`visual_repro.py bug2` 使用 `configs/big_lag_only.yaml`：只打开大 Yaw 转矩一阶滞后 **150 ms**，
其余非理想项显式归零（这是找到的最小等效复现条件，**不是**实车辨识参数）。预期：

- 6–16 s：右摇杆 0.2 幅值 1 Hz 正弦，云台/大 Yaw 跟着摆；
- 16 s 停杆后：大 Yaw 以约 **2 Hz** 继续来回振荡，速度包络 `max|big_yaw_vel| > 0.05 rad/s`
  持续约 **2.96 s**，峰速约 0.415 rad/s，然后收敛；
- 无 realism 基线（`--realism` 不传）停杆 0.2 s 内就收敛。
- 终端每 2 s 的 `by=(角度, 速度)` 能看到尾部振荡；退出后自动生成
  `analysis/repro/out/visual_bug2.png`。对照：[sway_comparison.png](out/sway_comparison.png)。

### replay：实车 MPC 轨迹复现

`visual_repro.py replay` 把 `data/real_runs/spinning_target_1796977276076.csv` 里的
`yaw_mpc/yaw_mpc_vel/yaw_mpc_acc`、`pitch_mpc/*` 按 100 Hz 通过既有 AB 协议发给云台，
并用 `configs/replay_damped.yaml`（realism + 小 Yaw 粘滞 0.30）跑 HIL。预期云台按 3.833 Hz
锯齿跟踪（±3.5° 左右）。退出后自动调用 `compare_run.py`，生成
`out/visual_replay.png`（与实车 yaw_rx/ yaw_rx_vel / 误差 / pitch 叠图）和 `out/visual_replay.json`
（对齐相关系数、各指标）。对照：[replay_damped.png](out/replay_damped.png)。

## 只关心曲线、不想开窗口

```bash
# 完整无头跑 + 自动出图（三个 case 都可以加 --headless）
.venv/bin/python analysis/repro/visual_repro.py replay --headless

# 对已有 CSV 单独画图
.venv/bin/python analysis/repro/plot_timeseries.py --csv analysis/repro/out/visual_bug1.csv --title "bug1"
```

## 说明与边界

- 这些脚本只改仿真侧：`hw_bridge.BIG_YAW_DIR`（仅 bug1 探针，运行期赋值）、realism 配置、回放
  输入；**不改固件仓库、不改 MuJoCo 模型 XML**。
- 不传 `--realism` 时仿真与改动前行为一致；默认路径没有被打开的不确定性。
- bug1 的"方向接反"是当前最强的**可复现假设**，是否真实车根因需要按
  `BUG1_SIGN_HYPOTHESIS.md` 里的低速方向自检确认；sim 里只复现了"漂移→加速失控"，实车"最后自己停"
  未在 sim 中复现。
- 完整实验矩阵、指标和命令见 [REPORT.md](REPORT.md)。
