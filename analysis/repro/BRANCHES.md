# 单分支复现（`sim-repro-all`）：不再切分支，运行时用预设选择现象

所有可复现的现象都在 **`sim-repro-all`** 一个分支里；用 `--preset` 或环境变量 `SIM_PRESET`
切换，不需要 checkout 多个 git 分支。启动方式仍是 `./start.sh`（或直接跑 `sim/run_hil.py`）。

> 固件已对齐并重编到 `skywalker_code` 当前 worktree（`031b740+worktree`），
> `./start.sh` 不会再自动重编；所有预设共用同一套固件，只改仿真传感器/输入与输出配置。

## 用法

```bash
git checkout sim-repro-all

# 用 start.sh 启动（预设用环境变量传，launcher 会继承）
SIM_PRESET=bug1   ./start.sh   # 现象1
SIM_PRESET=bug2   ./start.sh   # 现象2
SIM_PRESET=all    ./start.sh   # 现象1+2 同时具备（推荐日常用这个）
SIM_PRESET=replay ./start.sh   # 实车 MPC 轨迹回放（自动 Nav）

# 或者直接跑 run_hil
.venv/bin/python sim/run_hil.py --preset bug1 --start-mode manual
```

launcher 里选 **HIL 双板实固件**、模型 `sentry_lite.xml`、**Manual**；TinyMPC 不用勾
（预设会自动关掉并强制正确 start-mode）。

## 预设一览

| 预设 | start-mode | 加载的 realism 配置 | 复现内容 | 启动后怎么操作 |
|---|---|---|---|---|
| `off` | 由 launcher/参数决定 | 无（旧行为） | 正常仿真/自由驾驶 | 正常开 |
| `bug1` | manual | `configs/fidelity/bug1_carrier_bias.yaml` | 现象1：carrier BMI088 gyro z 有界温漂 → 小 Yaw 左漂、大 Yaw 附加速度随偏角增大、到软限位后恢复并重复 | 别碰摇杆，静置约 70 s 首轮到软限位，约 76 s 恢复 |
| `bug2` | manual | `analysis/repro/configs/big_lag_only.yaml` | 现象2：大 Yaw 150 ms 转矩滞后 → 摆头停手后约 2 Hz 尾部振荡 | 面板 `J/L` 约 1 Hz 来回摆 5–10 s，松手 |
| `all` | manual | `configs/fidelity/repro_all.yaml`（上面两者叠加） | 现象1+现象2 同时具备：静置看自转；摆杆看尾部振荡；两个效应都在同一套固件里 | 先静置看 bug1；再 `J/L` 摆头看 bug2；打杆会叠加到 bug1 速度上 |
| `replay` | nav | `analysis/repro/configs/replay_damped.yaml` + 实车 CSV | 实车 MPC 轨迹回放（3.833 Hz 锯齿） | 直接启动，自动回放 30 s，只看 |

可直接加 `--realism-seed {123,456,789}` 换种子、`--pace-steps {1,2,4}` 切换墙钟节拍（默认 1）；
`--preset` 命令行参数优先级高于 `SIM_PRESET`；两者都没给时 **= `all`**（本分支默认直接复现两个现象，
想看正常仿真/自由驾驶用 `SIM_PRESET=off ./start.sh` 或 `--preset off`）。

**GUI 时序校准更新（2026-12-12）**：默认使用 `--firmware-clock lockstep`，让 MuJoCo 与两块
native_sim 共用仿真时间；墙钟落后只降低播放速度，不再改变控制器接收节拍。
viewer 已移到独立进程，精简模型也显示左右不对称限位与 δ HUD。
首次启动会用 `cc` 编译仿真计时适配器到 `sim/__pycache__`，不重编/修改 `build_fw`。
旧版“每步 sleep 1 ms”的 headless 记录不能代表 GUI 验收；最新六组与负载对照见
[GUI_TIMING_CALIBRATION.md](../fidelity/GUI_TIMING_CALIBRATION.md)。

## 现象 1（bug1）触发条件与预期

必需（2026-12-12 校准后）：
- carrier BMI088 raw gyro z 有界温漂：`gyro_z_bias_ramp_rad_s2=5e-4`、4 s 后开始、约 84 s 饱和在
  `gyro_z_bias_ramp_max_rad_s=0.04`；等效"温升后恒温"激励，不是实车实测温度曲线；
- `head_imu.gyro_turn_on_bias_scale=0`：认为头部传感器侧已做上电常偏补偿，只保留噪声/慢漂；
- `run_hil.py` 默认逐 1 ms 墙钟节拍（`--pace-steps 1`），避免 500/250 Hz 反馈被 4 ms 突发投递；
- 手动档 + RC 零输入（右摇杆可随时叠加，不会破坏现象）。

180 s 实测（`configs/fidelity/bug1_carrier_bias.yaml`，`--realism-seed 789` 一次代表）：
- 0–30 s：δ≈0.014，大 Yaw ≈0（静止锁存）；
- 30–40 s：δ 开始增长；40–50 s δ→0.16、V→0.26 rad/s；
- 50–60 s：δ→0.39、V→1.3；60–70 s：δ→0.67、V→2.46；
- 70–72 s：δ→0.88（软限位 δ≈0.8889），V≈2.5；
- 72–76 s：到限位后才恢复（V 峰值≈2.8，dwell≈4–5 s）；80 s 后进入下一轮，180 s 内约 4 个循环。

验收（repo HIL，180 s）：seed 789：δmax 0.8887、72.0 s 到 0.885、76.38 s 恢复、无提前、pass；
seed 123：δmax 0.8882、72.18 s、76.12 s、无提前、pass。bench 台架另验 seed 456 与 0.3 ms 负载，
四组均 pass（见 `/home/shm-white/servo_bench/REPORT.md`）。

模式与摇杆（repo HIL）：nav（`--preset off --realism ... --start-mode nav`）3 s 后 max|V|=0.0079 rad/s；
cruise 5–20 s 均值 0.5995 rad/s（≈0.6 巡航基速），60–90 s 均值 1.755（0.6 + bug 叠加）；
右摇杆叠加沿用 bench 回归（0.5 Hz 头部角速度幅值约 0.217 rad/s）。

> 旧版在 δ≈0.4–0.6 提前恢复，根因是 1 kHz 植物/500 Hz 反馈被 4 ms 批量墙钟节拍 + 上电随机常偏
> 共同触发了低速锁存/重播种分支；改为逐 1 ms 节拍、头部上电常偏标定 + 有界温漂后，首轮稳定到软限位。

单独注入 head yaw 估计漂移 / 小 Yaw 编码器零漂 / chassis 零偏 都复现不出该规律；
大 Yaw 方向反接是错误复现，已彻底删除。

## 现象 2（bug2）触发条件与预期

必需：`bug2`/`all` 配置里大 Yaw 转矩一阶滞后 150 ms（其余非理想项 0）+ 手动档 + 右摇杆约 1 Hz
小幅来回摆后松手。停手后约 2 Hz 尾部振荡，速度包络 >0.05 rad/s 持续约 1–2 s（随摆幅）。
滞后 ≥172 ms 会变成不衰减极限环，所以保持 150 ms。

## 小陀螺满速反向抖：尚未复现

7 组单因素/组合实验都只得到 0.1° 级大 Yaw 高频抖动，达不到实车"肉眼可见抖"；
详见 [SPIN_JITTER.md](../fidelity/SPIN_JITTER.md)。未放进任何预设，等你按
[CAPTURE_CHECKLIST.md](../fidelity/CAPTURE_CHECKLIST.md) 录实车视频/数据后再定标。

## 产物/参考

- 现象1详细数据/机理：[BUG1_REPRO.md](../fidelity/BUG1_REPRO.md)
- 机理只读分析：[DRIFT_MECHANISM.md](../fidelity/DRIFT_MECHANISM.md)
- 实车录制清单：[CAPTURE_CHECKLIST.md](../fidelity/CAPTURE_CHECKLIST.md)
