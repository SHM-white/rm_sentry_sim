# 现象 1 复现结论（F 实验，2026-12-11，新固件 031b740+worktree）

> **最新 GUI/headless 验收见 [GUI_TIMING_CALIBRATION.md](GUI_TIMING_CALIBRATION.md)**。
> 本文保留历史实验。后续证实逐 1 ms 墙钟 sleep 仍会受 GUI/主机负载影响；当前默认改为
> 植物与两个 native_sim 同步仿真时钟，保留同一固件、温漂和 150 ms 大 Yaw 滞后。

**结论：实车"小 Yaw 单向左漂 + 大 Yaw 速度=指令+bug 速度、随偏角增大"可以用同一套固件在仿真里复现，
触发量是云台板 carrier BMI088 的 raw gyro z 零偏缓慢升温漂移（不是大 Yaw 方向接反）。**
配置：`configs/fidelity/bug1_carrier_bias.yaml`（只开 `body_imu.gyro_z_bias_ramp_rad_s2 = 3.571e-4`，
ramp_start 4 s，≈0.02 rad/s @60 s；其余 realism 全 0，旧噪声保留，seed 123）。固件/控制参数未改。

## 1. 单因素筛选（`analysis/fidelity/out/f1_*.json`，manual 60 s，40–60 s 窗口）

| 注入（单因素） | 物理 δ 速率 rad/s | 大 Yaw 世界速度 mean/peak rad/s | 是否符合实车 |
|---|---:|---:|---|
| 小 Yaw 编码器零漂 0.002 / 0.005 / 0.01 | −0.002 / −0.004 / 0（撞小侧限位） | 0.003 / 0.013 / 0.49 | 否：物理 δ 向**右**，与实车左漂相反 |
| head DM-IMU yaw 估计漂移 −0.002 / −0.005 / −0.01 | ≈0（δ 稳定在 0.013–0.015） | 0.0026 / 0.005 / 0.01 | 方向对但**有界**，无"随偏角加速" |
| carrier BMI088 gyro z ramp 0.01 | ≈0 | 0.003 | 未触发（幅度不够） |
| **carrier BMI088 gyro z ramp 0.02** | **+0.0169（左）** | **0.30 / 0.99（40–60 s），之后 1.5–2.0** | **是** |
| chassis BMI088 gyro z ramp 0.01/0.02 | ≈0 | −0.014 / −0.014 | 否，量级可忽略 |

> δ = `small_yaw_rel`（MuJoCo 小 Yaw 相对角）；大 Yaw 世界速度 = `big_yaw_vel + chassis_wz`。

## 2. carrier 0.02 的 90 s 时间线（`out/f2_carrier_manual_90.*`）

| 时间 | 小 Yaw δ (rad) | 大 Yaw 世界速度 mean (peak) rad/s | 现象 |
|---|---:|---:|---|
| 6–42 s | 0.005 → 0.016 | 0.000 → 0.003 | 缓慢左漂、大 Yaw 基本不动（静止锁存） |
| 42–48 s | 0.016 → 0.076 | 0.112 (0.21) | 解锁，开始追 δ |
| 48–60 s | 0.076 → 0.287 | 0.31 → 0.67 (1.06) | 速度随 δ 增大 |
| 60–66 s | 0.414 | 1.52 (2.0) | "越转越快"（接近 center 上限 2.5） |
| 66–78 s | 0.414 → 0.022 | 0.30 → 0.00 | **减速、自己停下** |
| 78–90 s | 0.022 → 0.302 | 0.19 → 0.76 | **间隔后重复**同一过程 |

V 与 δ 关系：`V ≈ 2.2–2.5·δ`（corr 0.98，r²≈0.72–0.97），与 allocator 中心项
`center_kp=2（小偏角）/7（>0.26 rad）` 一致；即"大 Yaw 实际速度 = 摇杆指令 + f(δ)"。

## 3. 三条模式与"右摇杆仍可控"（关键验收）

| 场景 | 结果 | 对应实车规律 |
|---|---|---|
| manual 90 s | 如上；δ 左漂、大 Yaw 左转、加速→停→重复 | R1 |
| manual + 55–85 s 右摇杆 0.15/0.5 Hz 正弦（`out/f2_carrier_stick_late.*`） | 摇杆 0.5 Hz 分量 **0.428 rad/s** 叠加在 bug 基线上（mean V 1.76 vs 无摇杆 0.53），小 Yaw 仍随摇杆摆动 | R1"右摇杆能控、bug 速度叠加" |
| nav 90 s（自动不开巡航，`out/f3_carrier_nav_90.*`） | δ 以 **0.0017 rad/s 左漂**，大 Yaw 世界速度 **−0.002 rad/s ≈ 0** | R2 |
| cruise 90 s（自动巡航，`out/f3_carrier_cruise_90.*`） | δ 0.0155 rad/s；40–60 s V = **0.83 rad/s**；无注入巡航基线 V = **0.602 rad/s**，即 0.6 + bug(δ) | R3"巡航方向与 bug 同向叠加" |
| 固件/控制参数 | 未修改；只改仿真传感器输入 | R4 |

## 4. 机理（与 `analysis/fidelity/DRIFT_MECHANISM.md` 第 3 节一致）

1. carrier BMI088 raw gyro z 有上电后残差（温漂），固件 `PlanarYawIntegrator` 把它积分成
   世界航向估计 `Ĉ = C + γ(t)`，当前仿真用 `gyro_z_bias_rad_s + gyro_z_bias_ramp_rad_s2` 注入
   （ramp_delay 4 s 避开上电静止标定）。
2. MANUAL 下静止锁存路径 `reference_rate = carrier + d·joint_rate`（joint_rate=0），
   该参考速率被积进手动世界角目标 `Rh`；head-direct 跟踪 `Rh` → 小 Yaw **物理**跟随 γ 左漂；
   `δ` 以约 `γ̇` 增长。
3. allocator 中心项把测量 δ 转成大 Yaw 世界意图：`r ≈ slow + f(δ)`，`f(δ)≈2δ (δ<0.26)`；
   行驶中 `V ≈ u + f(δ)`，摇杆 u 与 bug 项自然叠加。
4. δ 增大到一定值/状态切换（锁存、捕获、滤波饱和）后中心项与参考重播种使速度回落，
   回到静止锁存，γ 继续积累 → 重复。
5. NAV 下 allocator `enabled=false`，只有小 Yaw 的 head-direct 路径，δ 仅缓慢增长、无中心项 →
   大 Yaw 不转；CRUISE 下 allocator 开启，`u=+0.6` 与 `f(δ)` 叠加。

## 5. 与实车一致性/差距

- 一致：δ 方向（左/CCW/朝 yaw_max 大余量侧）、大 Yaw 同向、速度随 δ 增大、加速后自己停并重复、
  nav 不转、cruise 叠加、右摇杆可控叠加。
- 待标定：carrier gyro z 零偏**量级与升温斜率**目前是等效拟合（0.02 rad/s@60 s 偏大；
  实车 DM-IMU/BMI088 零漂可能只有 0.2–2 °/s，对应 bug 速度更小）。δ 停止/重复的准确触发点
  及其固件状态（capture/latch 计数）未直接观测。
- 其他机制不采用：大 Yaw 方向接反（右摇杆失控，已废弃）、head 估计漂移单独（有界）、
  小 Yaw 编码器零漂（物理 δ 方向反）。

## 6. 复跑命令

```bash
cd ~/rm_sentry_sim
# 单因素 60 s（carrier 0.02）
.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --start-mode manual \
  --realism configs/fidelity/bug1_carrier_bias.yaml --duration 90 \
  --log-csv analysis/fidelity/out/repro_bug1_manual.csv
# nav / cruise
.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --start-mode nav \
  --realism configs/fidelity/bug1_carrier_bias.yaml --duration 90 --log-csv /tmp/nav.csv
.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --start-mode cruise \
  --realism configs/fidelity/bug1_carrier_bias.yaml --duration 90 --log-csv /tmp/cruise.csv
# 右摇杆叠加（时间线脚本：55–85 s 0.15/0.5 Hz 正弦）
.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --start-mode manual \
  --realism configs/fidelity/bug1_carrier_bias.yaml --duration 90 \
  --script analysis/fidelity/out/right_stick_late.json \
  --log-csv analysis/fidelity/out/repro_bug1_stick.csv
```

分支：`sim-repro-bug1` 的 `BRANCH_PRESET="bug1"` 会自动套用该配置并强制手动档，
`./start.sh` 后静置约 40–60 s 即可看到（不要打杆；打杆会叠加，不会消失）。

---

## 2026-12-12 v2 校准：首轮稳定到小 Yaw 软限位

**问题**：旧配置在部分 run 中 δ 只到 0.4–0.6 rad 就提前恢复；实车要偏到小 Yaw 正侧软限位
（δ≈0.8889 rad，固件关节 1.2389 rad）才恢复。

**根因（codex 台架诊断 + repo 验证）**：
1. 旧 `run_hil` 每 4 个 1 ms 植物步才做一次墙钟对齐，500 Hz/250 Hz 反馈被以 4 ms 突发投递，
   native 控制器按墙钟消费，低速锁存/重播种分支对输入相位敏感 → 部分 seed/负载下提前回转。
2. 头部上电随机常偏未做传感器侧标定，放大了该相位敏感区。

**修改（仅仿真侧）**：
- `run_hil.py` 默认逐 1 ms 墙钟节拍（`--pace-steps 1`），并提供 `--realism-seed`；
- `realism.py`/`hw_bridge.py`：IMU 温漂支持饱和（`gyro_z_bias_ramp_max_rad_s`），上电常偏可标定
  （`gyro_turn_on_bias_scale`）；
- `configs/fidelity/bug1_carrier_bias.yaml` / `repro_all.yaml`：
  carrier z 温漂 `5e-4 rad/s²`（4 s 延迟，约 84 s 饱和到 0.04 rad/s），
  `head_imu.gyro_turn_on_bias_scale=0`；bug2 的 150 ms 大 Yaw 转矩滞后保持。
固件/模型/控制器参数未改。

**repo HIL 验收（180 s，手动零输入）**：

| seed | 首次 δ≥0.885 | δ_max | V 峰值 | 首次恢复 | 提前恢复 | analyze.py |
|---|---:|---:|---:|---:|---|---|
| 123 | 72.18 s | 0.8882 | 2.80 rad/s | 76.12 s | 否 | pass |
| 789 | 72.00 s | 0.8887 | 2.81 rad/s | 76.38 s | 否 | pass |
| 456 / 789+0.3ms（bench） | 70.7 / 71.7 s | 0.889 / 0.888 | 2.93 / 2.80 | 74.8 / 75.6 s | 否 | pass |

回归：nav 3 s 后 max|V|=0.0079 rad/s；cruise 5–20 s 均值 0.5995、60–90 s 均值 1.755
（0.6 + bug 叠加）；bug2 预设 24 s 摆头尾部约 2 Hz/1.3 s 仍存在。详细台架报告见
`/home/shm-white/servo_bench/REPORT.md`（独立去标识化台架，同一控制器二进制）。

复跑：
```bash
# 单分支默认 all；也可只跑 bug1
.venv/bin/python sim/run_hil.py --preset all --realism-seed 789 --headless --no-panel \
  --no-tty-keys --duration 180 --log-csv analysis/fidelity/out/bug1_v2_789.csv
```
