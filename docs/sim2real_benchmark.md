# Sim2Real 双板 HIL 基准

日常仿真从仓库根目录运行 `./start.sh`。以下命令仅用于批量评测。

## 工况

靶车轨迹包括静止 `static`、自旋 `spin`、横移 `strafe`、复合移动 `complex`、横移叠加自旋 `strafe_spin`、复合移动叠加自旋 `complex_spin`。

| 逼真度预设（位于 `configs/`） | 用途 |
| --- | --- |
| `realism_gimbal_real.yaml` | 实车云台基线，包含噪声、摩擦和振动 |
| `realism_big_yaw_belt_play.yaml` | 评估同步带虚位与弹性冲击 |
| `realism_sim2real_gap.yaml` | 评估仿真与实车差异 |
| `realism_big_yaw_tensioner_drag.yaml` | 复现张紧块高阻力下的抖动 |

## 双后端构建与矩阵对比

日常启动时，可通过 `sim/launcher.py` 的 `big_yaw_backend` 选择 `native` 或 `mit`。批量对比时，用同一份固件工作树分别构建两个后端，构建目录分开保存。

```bash
scripts/build_firmware.sh --ref worktree --big-yaw-backend native --build-root build/native
scripts/build_firmware.sh --ref worktree --big-yaw-backend mit --build-root build/mit
```

下面以自旋工况为例。将两个路径占位符替换为同一构建目录下对应板的可执行文件。

```bash
python3 scripts/run_vision_matrix.py \
  --modes spin --omegas 6.28 \
  --realism-configs configs/realism_sim2real_gap.yaml \
  --gimbal-exe "<云台板路径>" --chassis-exe "<底盘板路径>" \
  --label native --out-md native.md --out-json native.json
```

对每组轨迹、角速度和预设保持相同输入。切换到 MIT 的双板文件，改用 `--label mit --out-md mit.md --out-json mit.json`，并用 `--compare` 对照基线结果。逐工况查看大 yaw 扭矩均方根 `by_trq_rms`、峰值 `by_trq_peak` 和失能次数 `by_disables`。

`scripts/run_vision_matrix.py` 支持用 `--bullet-speeds` 扫描多档球速，用 `--strafe-amp`、`--strafe-hz` 设置横移振幅和频率，用 `--radial-amp`、`--radial-hz` 设置径向运动振幅和频率。报告新增小 yaw 差值的均方根 `sy_delta_rms` 和峰值 `sy_delta_peak`，并自动生成 `**Summary**` 汇总行。

## DM-J4310 HIL 实测摘要

| 控制参数或后端 | 工况 | 扭矩 RMS（N·m） | 峰值（N·m） |
| --- | --- | ---: | ---: |
| `kp=3.0`、`ki=28.0`，限幅 ±3.0 N·m | `tensioner_drag` | 4.09–4.44 | 7.0 |
| `kp=2.0`、`ki=18.0`，限幅 ±2.5 N·m | `sim2real_gap` | 3.93–4.02 | 6.55–6.78 |
| `NativeVelocity` | `gimbal_real`、`sim2real_gap`、`tensioner_drag` | 0.36–1.97 | — |

两组 PI 参数下的扭矩 RMS 均超过 DM-J4310 的连续额定扭矩 3.0 N·m。机械阻力降低前，实车建议继续使用 `NativeVelocity`。

地平面 EKF 调参时，将水平参数 `ekf_v1`、`ekf_v1_moving_max` 与垂直参数解耦。调整水平参数时保持 `ekf_v1_z = 0.25`。

## 6 工况闭环 HIL 基准结果（基线 vs 优化后）

| 工况 | ω (rad/s) | 基线 plate% | 优化后 plate% | Δ | 优化后 lightbar% | 基线 miss (cm) | 优化后 miss (cm) | 大Yaw RMS (N·m) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `static` | 0 | 95.7% | 97.2% | +1.5% | 97.2% | 0.00 | 0.00 | 0.07 |
| `spin` | 3 | 86.8% | 80.0% | -6.8% | 77.1% | 11.55 | 7.91 | 0.94 |
| `spin` | 7 | 72.7% | 50.7% | -22.0% | 47.8% | 11.57 | 9.43 | 1.39 |
| `strafe` | 0 | 19.2% | 42.5% | +23.3% | 37.0% | 8.67 | 8.74 | 0.48 |
| `complex` | 0 | 20.8% | 34.7% | +13.9% | 33.3% | 9.90 | 8.53 | 0.54 |
| `strafe_spin` | 3 | 21.4% | 52.9% | +31.4% | 42.9% | 10.08 | 10.50 | 1.24 |
| `strafe_spin` | 7 | 26.6% | 45.7% | +19.2% | 37.1% | 11.67 | 9.05 | 1.85 |
| `complex_spin` | 3 | 26.8% | 34.8% | +8.0% | 20.3% | 13.80 | 9.89 | 1.24 |
| `complex_spin` | 7 | 30.3% | 37.1% | +6.8% | 21.4% | 15.53 | 12.93 | 1.93 |

- 6 类工况共 9 组测量，平均装甲板命中率从 44.5% 提升至 52.8%，但两组纯自旋（`spin`）的命中率均下降。
- 使用 `NativeVelocity` 时，`in_frame_rate = 1.000`，`by_disables = 0`，大 yaw 扭矩均方根 `by_trq_rms = 0.07–1.93 N·m`。

## Window #5 开环加速度前馈与球速鲁棒性实测

`w5_gain28` 采用 `ekf_accel_lead_gain=2.8`、`tau_s=0.16`、`max=2.0`，共运行 9 次。相较基线，`mean_plate_rate` 从 0.445 升至 0.557（+11.2 个百分点），`min_plate_rate` 从 0.192 升至 0.371。`mean_miss_cm = 8.64 cm`，`max_by_trq_rms = 1.79 N·m`。

| 重点工况（@ 后为角速度，单位 rad/s） | 基线命中率 | `w5_gain28` 命中率 | 增幅（百分点） |
| --- | ---: | ---: | ---: |
| `static` | 95.7% | 97.1% | +1.4 |
| `strafe` | 19.2% | 56.9% | +37.8 |
| `complex` | 20.8% | 45.2% | +24.4 |
| `strafe_spin@7` | 26.6% | 47.1% | +20.6 |
| `complex_spin@7` | 30.3% | 40.0% | +9.7 |

增幅沿用实测汇总值，与表中已舍入的命中率之差最多相差 0.1 个百分点。

**球速鲁棒性**三档球速下，`static` 命中率均超过 94%，`strafe` 的命中率波动最大。

| 工况 | 13 m/s | 15 m/s | 17 m/s |
| --- | ---: | ---: | ---: |
| `static` | 94.5% | 97.2% | 95.9% |
| `spin@3` | 75.7% | 82.9% | 81.4% |
| `strafe` | 41.1% | 61.1% | 56.9% |

球速扫描汇总为 `mean_plate_rate = 0.763`，`mean_miss_cm = 6.39 cm`，`max_by_trq_rms = 1.50 N·m`。
