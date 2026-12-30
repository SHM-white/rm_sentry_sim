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

Window #5 起，启动器在 `big_yaw_backend` 选项旁直接显示固件就绪状态。`native: build_fw` 对应原生速度后端，`mit: build_fw_mit` 对应 MIT 后端。

使用上述默认构建目录时，`--backend` 自动选择双板固件并设置结果标签。先保存原生后端基线，再对比 MIT 后端。

```bash
python3 scripts/run_vision_matrix.py --backend native --out-json native.json --out-csv native.csv
python3 scripts/run_vision_matrix.py --backend mit --compare native.json --out-md mit.md
```

`--out-csv` 可与 `--out-md`、`--out-json` 同时使用，按工况逐行导出 UTF-8 CSV，便于用电子表格分析或绘图。

如需自定义构建目录，可按以下示例构建并显式指定双板路径。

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

当至少一个状态为 `ok` 的工况有非空的视觉统计值 `vision_empty_rate` 时，`**Summary**` 行会列出这些值的平均数 `mean_vision_empty_rate`。同理，若至少一个状态为 `ok` 的工况有非空的 `vision_temp_lost`，汇总行也会列出其非空值的平均数 `mean_vision_temp_lost`，保留一位小数。

Window #5 起，使用 `--compare native.json` 时，Markdown 报告会追加 `**Compare Summary**` 行，列出当前矩阵相对基线的汇总差值（当前值 − 基线值）。`--out-json` 的输出格式取决于是否启用对比。

| 运行方式 | JSON 顶层结构 |
| --- | --- |
| 不带 `--compare` | 保持原有的逐工况列表 `[...]`，兼容已有读取脚本 |
| 带 `--compare` | 对象 `{"rows": ..., "compare_summary": ...}`，其中 `rows` 为逐工况列表，`compare_summary` 为汇总差值 |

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

## Window #5 双板闭环 HIL 对比（Hybrid MIT vs NativeVelocity）

Hybrid MIT 采用驱动侧速度反馈 `mit_velocity_kd=1.55`，外环设为 `kp=0.0`、`ki=24.0`，扭矩限幅为 ±2.0/±2.2 N·m。以 `NativeVelocity` 为基线，在 4 个预设下共运行 22 次，每次 8 s。全部 22 次均为 `by_disables = 0`、`in_frame_rate = 1.000`。本次对比采用的 DM-J4310 连续额定扭矩为 3.0 N·m，峰值扭矩为 7.0 N·m。

### 各预设汇总

| 逼真度预设 | 次数 | NativeVelocity 矩阵 | Hybrid MIT 矩阵 |
| --- | ---: | --- | --- |
| `configs/realism_gimbal_real.yaml` | 9 | `matrix` | `matrix-81ruei5e` |
| `configs/realism_sim2real_gap.yaml` | 7 | `matrix-4hjbda1d` | `matrix-dtcd6zw_` |
| `configs/realism_big_yaw_tensioner_drag.yaml` | 3 | `matrix-tiysys_h` | `matrix-po1nr9af` |
| `configs/realism_big_yaw_belt_play.yaml` | 3 | `matrix-xpw7omhx` | `matrix-9g2t87hp` |

各列按 `NativeVelocity → Hybrid MIT（Δ）` 排列。Δ 沿用对比报告的原始差值，可能与表中已舍入的数值相减略有出入。各预设覆盖的工况不同，应在同一预设内比较后端。

| 预设 | `mean_plate_rate` | `min_plate_rate` | `mean_miss_cm`（cm） | `max_by_trq_rms`（N·m） |
| --- | ---: | ---: | ---: | ---: |
| `gimbal_real` | 0.549 → 0.561 (+0.012) | 0.304 → 0.357 (+0.053) | 8.87 → 8.22 (-0.65) | 2.07 → 1.07 (-1.00) |
| `sim2real_gap` | 0.577 → 0.641 (+0.064) | 0.310 → 0.444 (+0.135) | 8.15 → 8.61 (+0.46) | 1.29 → 1.27 (-0.02) |
| `tensioner_drag` | 0.778 → 0.742 (-0.036) | 0.548 → 0.438 (-0.110) | 6.79 → 5.89 (-0.90) | 2.03 → 2.04 (+0.00) |
| `belt_play` | 0.781 → 0.754 (-0.027) | 0.582 → 0.559 (-0.023) | 6.77 → 5.40 (-1.36) | 0.50 → 0.99 (+0.48) |

### Hybrid MIT 逐工况装甲板命中率

`@` 后为角速度（rad/s），Δ 为相对 `NativeVelocity` 的百分点变化。“—”表示未提供差值。`tensioner_drag` 和 `belt_play` 均只测了 `static`、`spin@3`、`strafe` 三组，结果见上表。

| 工况 | `gimbal_real` | Δ（百分点） | `sim2real_gap` | Δ（百分点） |
| --- | ---: | ---: | ---: | ---: |
| `static` | 97.2%（70/72） | — | 97.2% | +0.0 |
| `spin@3` | 88.6% | — | 82.9% | -1.6 |
| `spin@7` | 66.7% | +5.8 | 75.4% | +11.6 |
| `strafe` | 63.0% | -6.8 | 58.3% | +1.4 |
| `complex` | 41.7% | +4.2 | 44.4% | +5.6 |
| `strafe_spin@3` | 36.6% | -4.0 | 44.9% | +13.9 |
| `strafe_spin@7` | 38.6% | +0.9 | 45.7% | +14.3 |
| `complex_spin@3` | 37.1% | +3.8 | 未测 | 未测 |
| `complex_spin@7` | 35.7% | +5.3 | 未测 | 未测 |

### 扭矩与后端选择

Window #4 的纯扭矩 MIT（`kp=2.0`、`ki=18.0`、限幅 ±2.5 N·m）在 `sim2real_gap` 下出现饱和，`by_trq_rms` 为 3.93–4.02 N·m，峰值为 6.55–6.78 N·m。Hybrid MIT 将该预设的最大扭矩 RMS 从 4.02 降至 1.27 N·m，降幅约 68%。在 `tensioner_drag` 下，纯扭矩 MIT 的 RMS 为 2.05–3.82 N·m，Hybrid MIT 的最大值为 2.04 N·m。

Hybrid MIT 将速度反馈放在驱动侧，消除了抑制约 17.8 Hz 同步带虚位抖动时的 CAN 往返延迟。4 个预设中，大 yaw 扭矩 RMS 最高为 2.04 N·m，低于连续额定值 3.0 N·m，留有 0.96 N·m 余量。

**仿真选型**建议在 `gimbal_real` 和 `sim2real_gap` 下优先使用 Hybrid MIT。两者的平均和最低命中率均优于 `NativeVelocity`，但 `sim2real_gap` 的平均脱靶距离增加了 0.46 cm。在 `tensioner_drag` 和 `belt_play` 下，Hybrid MIT 的平均脱靶距离缩短，平均命中率却分别下降了 3.6 和 2.7 个百分点。

**实车默认仍用 `NativeVelocity`。** 切换前须在台架上核实 DM-J4310 实物的 `PMAX/VMAX/TMAX` 和驱动侧 `kd=1.55` 的实际缩放关系。

### 横移幅频鲁棒性扫描（`--strafe-amp` / `--strafe-hz`）

Window #5 在 `configs/realism_gimbal_real.yaml` 下扫描两组正弦横移（`strafe`）工况，每次 8 s。4 次运行均为 `by_disables = 0`、`in_frame_rate = 1.000`。表中带正负号的数值为 Hybrid MIT 相对同工况 `NativeVelocity` 的变化量。

**振幅 0.45 m，频率 0.25 Hz（`a_peak ≈ 1.11 m/s²`）**

| 后端 | 矩阵 | `plate_rate` | `lightbar` | `mean_miss_cm`（cm） | `by_trq_rms`（N·m） | `by_trq_peak`（N·m） |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| NativeVelocity | `matrix-riax4kvf` | 0.620（44/71） | 0.620 | 8.95 | 0.55 | 2.80 |
| Hybrid MIT | `matrix-epmlbt5s` | 0.576（38/66，-0.044） | 0.530 | 9.45（+0.50） | 0.35（-0.20，-36%） | 1.71 |

**振幅 0.80 m，频率 0.40 Hz（`a_peak ≈ 5.05 m/s²`）**

| 后端 | 矩阵 | `plate_rate` | `center_err_px`（px） | `mean_miss_cm`（cm） | `by_trq_rms`（N·m） | `by_trq_peak`（N·m） |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| NativeVelocity | `matrix-8x23iz7o` | 0.139（10/72） | 285.6 | 12.09 | 1.36 | 4.75 |
| Hybrid MIT | `matrix-pj5g3pkw` | 0.137（10/73，-0.002） | 291.1 | 10.45（-1.64） | 0.76（-0.60，-44%） | 3.87 |

横移峰值加速度达到 5.05 m/s² 时，11 维 CV-EKF 开环提前量观测器的加速度限幅（`ekf_accel_lead_max_m_s2 = 2.0`）限制了跟踪提前量。两组正弦换向负载下，Hybrid MIT 分别将大 yaw 扭矩 RMS 降低了 **36% 和 44%**。

### EKF 加速度前馈扫参（Window #6，Hybrid MIT）

本轮 HIL 使用 Hybrid MIT 后端和 `configs/realism_gimbal_real.yaml`，每次运行 8 s。表中 `max` 指 `ekf_accel_lead_max_m_s2`（m/s²），两表中同名配置的参数相同。

**极端横移 `strafe`（`amp=0.80 m, hz=0.40 Hz, a_peak ≈ 5.05 m/s²`）**

| 配置 | `max` / `gain` / `tau` | 矩阵 | `plate` | `lightbar` | `miss`（cm） | `center_err`（px） | `by_trq_rms`（N·m） | `sy_delta_rms` |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `base_2p0_g2p8` | 2.0 / 2.8 / 0.16 | `matrix-lvu1drmz` | 0.194（14/72） | 0.153 | 14.03 | 296.0 | 0.99 | 0.106 |
| `max_4p0_g2p8` | 4.0 / 2.8 / 0.16 | `matrix-baq5ddmm` | 0.111（8/72） | 0.083 | 10.92 | 289.9 | 0.73 | 0.100 |
| `max_6p0_g2p8` | 6.0 / 2.8 / 0.16 | `matrix-kh3pf3kj` | 0.192（14/73） | 0.137 | 12.76 | 280.3 | 0.96 | 0.095 |
| `max_5p5_g3p6` | 5.5 / 3.6 / 0.12 | `matrix-vjxffo44` | 0.205（15/73） | 0.205 | 12.30 | 281.8 | 0.84 | 0.093 |

**四动态工况汇总（`strafe / complex / strafe_spin / complex_spin`，`omega=3.0`）**

| 配置 | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `mean_vision_temp_lost` |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `base_2p0_g2p8` | `matrix-acs1e5fy` | 0.414 | 0.380 | 10.05 | 1.10 | 126.5 |
| `max_4p0_g2p8` | `matrix-46iuzjui` | 0.387 | 0.286 | 9.80 | 1.19 | 124.5 |
| `max_5p5_g3p6` | `matrix-uq53v4d6` | 0.382 | 0.300 | 8.98 | 1.04 | 113.5 |

**结论**：放宽 `ekf_accel_lead_max_m_s2` 明显降低了脱靶距离（`10.05 → 8.98 cm`）、像素中心误差（`296.0 → 281.8 px`）和暂失次数（`126.5 → 113.5`），但未带来 `mean_plate_rate` 提升（`0.414 → 0.382`），默认配置暂保留 `max=2.0, gain=2.8, tau=0.16`，后续优先排查 `predict_time` / `max_yaw_acc` 相位滞后。

### MPC 延迟、加速度上限与前馈增益扫参（Window #6，Hybrid MIT）

实验 B、C 均使用 Hybrid MIT 后端和 `configs/realism_gimbal_real.yaml`，每次 HIL 运行 8 s。两表均汇总四个动态工况（`strafe / complex / strafe_spin / complex_spin`，`omega=3.0`）。

**实验 B（偏航加速度上限）**

`predict_time` 仅用于 `auto_buff`，本实验实际调整 `max_yaw_acc`。

| `max_yaw_acc` | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 35 | `matrix-a_ouun5g` | 0.414 | 0.324 | 9.93 | 1.10 | 126.0 |
| 70 | `matrix-l4d9_7st` | 0.446 | 0.371 | 9.45 | 1.05 | 131.8 |
| 70 | `matrix-ygpjj5qc` | 0.444 | 0.352 | 9.65 | 1.13 | 127.2 |

极端横移 `strafe`（`amp=0.80 m, hz=0.40 Hz`）下，`max_yaw_acc=35` 时 `plate=0.110`（`matrix-v0szq334`），调至 70 后两次分别为 0.181（`matrix-bx3yk77k`）和 0.139（`matrix-7kherz22`）。

**实验 C（`delay_time` × `ekf_accel_lead_gain` × `max_yaw_acc`）**

配置名中，`d` 表示 `low_speed_delay_time` 与 `high_speed_delay_time` 的共同取值（ms），`a` 表示 `max_yaw_acc`，`g` 表示前馈增益的 10 倍。

| 配置 | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） |
| --- | --- | ---: | ---: | ---: | ---: |
| `base_d025_a35_g28` | `matrix-pvq1u0_9` | 0.479 | 0.400 | 10.29 | 1.15 |
| `d025_a70_g00`（关闭前馈） | `matrix-li8hyocv` | 0.405 | 0.377 | 9.79 | 1.12 |
| `d025_a70_g14` | `matrix-on8znjir` | 0.439 | 0.357 | 9.25 | 1.04 |
| `d055_a70_g28` | `matrix-g7vjmgx5` | 0.402 | 0.323 | 9.88 | 1.11 |
| `d085_a70_g28` | `matrix-byk3891l` | 0.405 | 0.324 | 9.86 | 1.03 |
| `d025_a110_g28` | `matrix-we5dxi9y` | 0.427 | 0.362 | 10.03 | 1.08 |

**结论**

- 关闭前馈（`ekf_accel_lead_gain=2.8 → 0.0`）并将 `max_yaw_acc` 从 35 调至 70 后，`mean_plate_rate` 比基线低 7.4 个百分点（`0.479 → 0.405`）。`delay_time` 增至 55/85 ms 时也出现明显过预测（命中率约 0.40），默认保持 `0.025 s`。
- 8 s 单次运行的射击采样波动约为 `±0.03`（`base` 为 `0.414–0.479`），后续 Hybrid MIT `kd` 对比改为每次运行 12 s，以提高统计稳定性。

### 实验 D（Hybrid MIT `mit_velocity_kd` 扫参，每次 12 s，共 27 次）

Hybrid MIT 固定 `kp=0.0`、`ki=24.0`、限幅 ±2.0/±2.2 N·m，按 `mit_velocity_kd`（下文简写为 `kd`）取值 1.25、1.55、1.90 分别隔离构建。每个构建均在以下 3 个预设下运行 `spin`（`omega=3.0`）、`strafe`（`omega=0.0`）和 `complex`（`omega=0.0`）三种工况。

- `tensioner_drag`（`configs/realism_big_yaw_tensioner_drag.yaml`）
- `belt_play`（`configs/realism_big_yaw_belt_play.yaml`）
- `sim2real_gap`（`configs/realism_sim2real_gap.yaml`）

27 次 HIL 运行均为 `ok`，每次均满足 `in_frame_rate=1.000`、**`by_disables=0`**。

**九组工况汇总（括号内为相对基线 `kd=1.55` 的变化量）**

| `kd` | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `mean_vision_empty` | `temp_lost` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1.25 | `matrix-d9t729th` | 0.579（-0.001） | 0.379（+0.023） | 9.33（+0.19） | 2.03（+0.04） | 0.388（+0.002） | 205.7（+0.0） |
| 1.55（基线） | `matrix-_fbnjt8s` | 0.580 | 0.356 | 9.14 | 1.99 | 0.386 | 205.7 |
| 1.90 | `matrix-sxevaay1` | 0.587（+0.007） | 0.356（+0.000） | 9.38（+0.24） | 2.01（+0.02） | 0.383（-0.003） | 201.9（-3.8） |

**逐工况命中率、大 yaw 扭矩与小 yaw 振荡（`kd=1.55 → 1.90`）**

| 预设 | 工况 | `plate` | `by_trq_rms`（N·m） | `sy_delta_rms` |
| --- | --- | ---: | ---: | ---: |
| `tensioner_drag` | `spin` | 0.827 → 0.829 | 1.07 → 1.01（-5%） | 0.046 → 0.038（-18%） |
| `tensioner_drag` | `strafe` | 0.508 → 0.592（+8.4 个百分点） | 1.99 → 2.01（+1%） | 0.112 → 0.108 |
| `tensioner_drag` | `complex` | 0.364 → 0.356 | 1.96 → 1.84（-6%） | 0.138 → 0.120（-13%） |
| `belt_play` | `spin` | 0.814 → 0.831 | **0.54 → 0.22（-60%）** | **0.065 → 0.042（-36%）** |
| `belt_play` | `strafe` | 0.576 → 0.447（-12.9 个百分点） | 0.88 → 0.75（-15%） | 0.081 → 0.073（-10%） |
| `belt_play` | `complex` | 0.356 → 0.417（+6.1 个百分点） | **1.08 → 0.73（-32%）** | 0.095 → 0.081（-15%） |
| `sim2real_gap` | `spin` | 0.853 → 0.844 | **0.53 → 0.41（-24%）** | **0.060 → 0.038（-37%）** |
| `sim2real_gap` | `strafe` | 0.523 → 0.500 | 1.23 → 1.17（-5%） | 0.077 → 0.081 |
| `sim2real_gap` | `complex` | 0.402 → 0.470（+6.8 个百分点） | 1.24 → 1.22（-2%） | 0.091 → 0.088 |

**结论**

- 将 `mit_velocity_kd` 从 1.55 提至 1.90 后，9 组工况中有 8 组的大 yaw 扭矩 RMS 下降，降幅最大的是 `belt_play` 的 `spin`（60%）和 `complex`（32%），其次为 `sim2real_gap` 的 `spin`（24%）。小 yaw 的 `sy_delta_rms` 也在 8 组工况中下降，最大降幅为 37%。
- `mean_plate` 略有提高（`0.580 → 0.587`），`by_disables=0`，但 `belt_play` 下的 `strafe` 命中率下降了 12.9 个百分点。提高 `kd` 可增强速度内环阻尼，有助于抑制同步带虚位引起的极限环振荡。**实车在完成台架验证前仍默认使用 `NativeVelocity`。**

### 实验 E（12 s/run 低方差复核：`max_yaw_acc = 35 vs 70`，6 工况 × 2 预设，共 24 次）

Hybrid MIT 固定 `kd=1.55`，分别在 `gimbal_real`（`configs/realism_gimbal_real.yaml`）和 `sim2real_gap`（`configs/realism_sim2real_gap.yaml`）下运行表中 6 种工况，自旋角速度设为 `omega=3.0`。每个 `max_yaw_acc` 取值各运行 12 次，每次 12 s。24 次 HIL 运行均为 `ok`，每次均满足 `in_frame_rate=1.000`、**`by_disables=0`**。

**球速说明**：A/B 两组配置快照均使用 `default_bullet_speed=15.0`，可在相同球速下直接比较。实验结束后已将 `default_bullet_speed` 恢复为 `17.0`。

**12 组工况汇总（括号内为相对基线 `max_yaw_acc=35` 的变化量，pp 表示百分点）**

| `max_yaw_acc` | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 35（基线） | `matrix-8wuojsvy` | 0.589 | 0.328 | 8.35 | 1.21 | 198.2 |
| 70 | `matrix-_riubmns` | 0.602（+1.3 pp） | 0.364（+3.6 pp） | 8.55（+0.21） | 1.27（+0.06） | 196.6（-1.6） |

**逐工况装甲板命中率（`max_yaw_acc=35 → 70`）**

| 工况 | `gimbal_real` | `sim2real_gap` |
| --- | ---: | ---: |
| `static` | 0.985 → 0.985 | 0.992 → 0.969（-2.3 pp） |
| `spin` | 0.859 → 0.814（-4.5 pp） | 0.868 → 0.814（-5.4 pp） |
| `strafe` | 0.485 → 0.516（+3.1 pp） | 0.598 → 0.556（-4.2 pp） |
| `complex` | 0.424 → 0.364（-6.1 pp） | 0.402 → 0.432（+3.0 pp） |
| `strafe_spin` | **0.380 → 0.558（+17.8 pp）** | **0.372 → 0.421（+4.9 pp）** |
| `complex_spin` | **0.328 → 0.414（+8.6 pp）** | 0.375 → 0.379（+0.4 pp） |

**结论**

- 将 `max_yaw_acc` 从 35 提至 70 后，平移换向叠加自旋时的命中率在两个预设下均有提高。按 `gimbal_real`、`sim2real_gap` 的顺序，`strafe_spin` 分别提高 17.8 和 4.9 个百分点，`complex_spin` 分别提高 8.6 和 0.4 个百分点。纯自旋 `spin` 则分别下降 4.5 和 5.4 个百分点。
- **默认保持 `max_yaw_acc=35`**，待实验 G 在 `default_bullet_speed=17.0` 下复核后再决定是否调整。

### 实验 F（高阻尼区间 `mit_velocity_kd = 1.90 / 2.35 / 2.80`，12 s/run，共 27 次；合并实验 D 构成 5 点 54 次扫参曲线）

Hybrid MIT 固定 `kp=0.0`、`ki=24.0`、限幅 ±2.0/±2.2 N·m，按三个 `kd` 取值分别隔离构建。全程使用恢复后的 `default_bullet_speed=17.0`。每个构建均在 `tensioner_drag`、`belt_play` 和 `sim2real_gap` 三个预设下运行 `spin`（`omega=3.0`）、`strafe`（`omega=0.0`）和 `complex`（`omega=0.0`）。27 次 HIL 运行均为 `ok`，每次均满足 `in_frame_rate=1.000`、**`by_disables=0`**。

**九组工况汇总（括号内为相对实验 F 基线 `kd=1.90` 的变化量）**

| `kd` | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 1.90（基线） | `matrix-ygw_gxnu` | 0.587 | 0.439 | 9.27 | 2.01 | 203.6 |
| 2.35 | `matrix-pk8csqsc` | 0.585（-0.002） | 0.424（-0.015） | 9.30（+0.03） | 2.04（+0.03） | 201.2（-2.3） |
| 2.80 | `matrix-9fr8st8z` | 0.567（-0.020） | 0.348（-0.091） | 9.22（-0.05） | 2.02（+0.01） | 200.8（-2.8） |

**各预设的平均装甲板命中率（括号内为该预设下大 yaw 扭矩 RMS 的最大值，单位 N·m）**

| `kd` | `tensioner_drag` | `belt_play` | `sim2real_gap` |
| ---: | ---: | ---: | ---: |
| 1.90 | 0.565（2.01） | 0.582（0.80） | 0.614（1.24） |
| 2.35 | 0.572（2.04） | 0.560（0.68） | 0.623（1.21） |
| 2.80 | 0.612（2.02） | 0.536（0.66） | 0.554（1.19） |

**实验 D + F 的五点扫参曲线（6 个独立矩阵，每个矩阵 9 次，共 54 次，每次 12 s）**

| `kd` | 实验 D `mean_plate` | 实验 F `mean_plate` | 矩阵（按 D、F 顺序） |
| ---: | ---: | ---: | --- |
| 1.25 | 0.579 | — | `matrix-d9t729th` |
| 1.55 | 0.580 | — | `matrix-_fbnjt8s` |
| **1.90** | **0.587** | **0.587** | `matrix-sxevaay1` / `matrix-ygw_gxnu` |
| 2.35 | — | 0.585 | `matrix-pk8csqsc` |
| 2.80 | — | 0.567 | `matrix-9fr8st8z` |

**结论**

- **`mit_velocity_kd=1.90` 是五个取值中表现最好的阻尼设置**。实验 D 和 F 的两次独立测量均得到五点中最高的 `mean_plate=0.587`。在实验 F 中，该设置的 `min_plate` 最高（0.439），`max_by_trq_rms` 最低（2.01 N·m），且 `by_disables=0`。
- `kd` 从 1.90 依次升至 2.35、2.80 时，`belt_play` 下的平均命中率单调下降（`0.582 → 0.560 → 0.536`），与过度阻尼引起的跟踪滞后相符。
- `skywalker_code` 的 `include/robotics/vehicle/big_yaw_profile.hpp` 已将 Hybrid MIT 的 `c.mit_velocity_kd` 从 `1.55f` 调至 `1.90f`。**实车在完成台架验证前仍默认使用 `NativeVelocity`。**

### 实验 G（统一 `default_bullet_speed=17.0`、12 s/run、6 工况 × 2 预设，复核 `NativeVelocity` vs Hybrid MIT `kd=1.90` 与 `max_yaw_acc=35 vs 70`，共 48 次）

固件直接从 `skywalker_code` 的 `dev` 分支（`ef90fcb`，`mit_velocity_kd=1.90f`）构建。全程固定 `default_bullet_speed=17.0`，自旋角速度设为 `omega=3.0`。每个矩阵在 `gimbal_real`（`configs/realism_gimbal_real.yaml`）和 `sim2real_gap`（`configs/realism_sim2real_gap.yaml`）下各跑 6 种工况，每次 12 s。4 个矩阵共 48 次 HIL 运行均为 `ok`，每次均满足 `in_frame_rate=1.000`、**`by_disables=0`**。

以下两组对比分别使用独立矩阵。括号内的变化量沿用实验记录，可能与表中舍入值直接相减的结果略有差异。pp 表示百分点。

#### G1　后端对比（`NativeVelocity` → Hybrid MIT `kd=1.90`）

| 后端 | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `NativeVelocity` | `matrix-czynb2gc` | 0.558 | 0.304 | 8.24 | 1.38 | 198.7 |
| Hybrid MIT `kd=1.90` | `matrix-f5nmat_l` | 0.582（+2.4 pp） | 0.354（+5.0 pp） | 8.01（-0.23） | **1.22（-0.16，-12%）** | 200.9（+2.2） |

**分预设汇总**

| 预设 | `mean_plate` | `min_plate` | `max_by_trq_rms`（N·m） |
| --- | ---: | ---: | ---: |
| `gimbal_real` | 0.552 → 0.588（+3.6 pp） | 0.304 → 0.354 | 1.38 → 1.07（-23%） |
| `sim2real_gap` | 0.564 → 0.576（+1.2 pp） | 0.333 → 0.367 | 1.25 → 1.22（-3%） |

**逐工况装甲板命中率与大 yaw 扭矩 RMS**

| 工况 | `gimbal_real` 命中率 | `sim2real_gap` 命中率 | `gimbal_real` 扭矩 RMS（N·m） |
| --- | ---: | ---: | ---: |
| `static` | 0.985 → 0.985 | 0.977 → 0.985 | — |
| `spin` | 0.845 → 0.860（+1.6 pp） | 0.829 → 0.815 | — |
| `strafe` | 0.492 → 0.469 | 0.463 → 0.484 | 1.11 → 0.56（-49%） |
| `complex` | 0.356 → 0.402（+4.5 pp） | 0.358 → 0.379 | 1.11 → 0.68 |
| `strafe_spin` | **0.328 → 0.457（+12.9 pp）** | 0.422 → 0.425 | 1.38 → 0.91 |
| `complex_spin` | 0.304 → 0.354（+5.0 pp） | 0.333 → 0.367 | 1.27 → 1.07 |

Hybrid MIT 在 12 组配对工况中 **9 组命中率提高、1 组持平**。仅 `gimbal_real` 的 `strafe` 和 `sim2real_gap` 的 `spin` 下降。提升最大的是 `gimbal_real` 的 `strafe_spin`，命中率提高 12.9 个百分点，扭矩 RMS 同时从 1.38 降至 0.91 N·m。

#### G2　加速度上限复核（Hybrid MIT 固定 `kd=1.90`，`max_yaw_acc=35 → 70`）

| `max_yaw_acc` | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 35（基线） | `matrix-ye5sxgkc` | 0.595 | 0.318 | 8.04 | 1.31 | 202.8 |
| 70 | `matrix-69xkx66b` | **0.581（-1.3 pp）** | 0.320（+0.2 pp） | 8.31（+0.27） | 1.27（-0.04） | 200.2（-2.7） |

**各预设的平均装甲板命中率及两种预设下均出现回退的三项工况**

| 指标或工况 | `gimbal_real` | `sim2real_gap` |
| --- | ---: | ---: |
| `mean_plate`（全部 6 工况） | 0.601 → 0.583 | 0.589 → 0.579 |
| `static` | 1.000 → 0.984 | 0.991 → 0.985 |
| `spin` | 0.798 → 0.754 | 0.860 → 0.817 |
| `strafe` | 0.606 → 0.523 | 0.576 → 0.523 |

**实验 G 结论**

1. **HIL 中，Hybrid MIT `kd=1.90` 在命中率、偏差和扭矩三方面均优于 `NativeVelocity`**。平均和最低装甲板命中率分别提高 2.4 和 5.0 个百分点，平均偏差减小 0.23 cm，大 yaw 扭矩 RMS 最大值降低 12%。两后端均为 `by_disables=0`，Hybrid MIT 的 `temp_lost` 增加 2.2。**实车仍默认使用 `NativeVelocity`**，待台架确认寄存器取值范围、空载阻尼方向，并通过带载温升与扭矩 RMS 检查后再评估切换。
2. 在 `default_bullet_speed=17.0`、`kd=1.90` 下，`max_yaw_acc` 从 35 提至 70 后，两个预设的平均命中率均下降，总体下降 1.3 个百分点，平均偏差增加 0.27 cm。**`RM2026-AutoAim` 保持默认 `max_yaw_acc=35`。**

### 实验 H（机械故障预设对比：`tensioner_drag` + `belt_play`，`NativeVelocity` vs Hybrid MIT `kd=1.90`，12 s/run × 6 工况 × 2 预设，共 24 次）

固件从 `skywalker_code` 的 `ef90fcb`（`mit_velocity_kd=1.90f`）构建，沿用未改动的 `default_bullet_speed=17.0`，自旋角速度设为 `omega=3.0`。两个后端分别在 `configs/realism_big_yaw_tensioner_drag.yaml` 和 `configs/realism_big_yaw_belt_play.yaml` 下运行 `static`、`spin`、`strafe`、`complex`、`strafe_spin`、`complex_spin` 六种工况，每次 12 s。全部 24 次 HIL 运行均为 `ok`，每次均满足 `in_frame_rate=1.000`、**`by_disables=0`**。

#### H1　后端对比（`NativeVelocity` → Hybrid MIT `kd=1.90`）

| 后端 | 矩阵 | `mean_plate` | `min_plate` | `mean_miss`（cm） | `max_by_trq_rms`（N·m） | `temp_lost` |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `NativeVelocity` | `matrix-qaxqel0i` | 0.587 | 0.326 | 8.13 | 2.02 | 197.7 |
| Hybrid MIT `kd=1.90` | `matrix-stveyfns` | 0.576（-1.1 pp） | 0.289（-3.7 pp） | 7.98（-0.15） | 2.03（+0.02） | 199.2（+1.5） |

括号内的变化量沿用实验记录，可能与表中舍入值直接相减的结果略有差异。pp 表示百分点。

#### H2　分预设对比

| 预设 | `mean_plate` | `min_plate` | `max_by_trq_rms`（N·m） |
| --- | ---: | ---: | ---: |
| `tensioner_drag` | 0.583 → 0.563（-2.0 pp） | 0.326 → 0.289 | 2.02 → 2.03 |
| `belt_play` | 0.591 → 0.589（-0.2 pp） | **0.341 → 0.395（+5.4 pp）** | 0.93 → 1.20 |

**张紧器阻滞（`tensioner_drag`）** 下，Hybrid MIT 在四种移动工况中均抑制了小 yaw 振荡，`sy_delta_rms` 下降约 18%～20%，但平均和最低装甲板命中率均下降。

| 工况 | `strafe` | `complex` | `strafe_spin` | `complex_spin` |
| --- | ---: | ---: | ---: | ---: |
| `sy_delta_rms` | 0.135 → 0.107 | 0.149 → 0.122 | 0.130 → 0.105 | 0.148 → 0.118 |

**皮带回差（`belt_play`）** 下，Hybrid MIT 的平均命中率基本持平，两种移动叠加自旋工况的命中率均提高。`strafe_spin` 从 0.394 升至 0.437（+4.3 pp），`complex_spin` 从 0.341 升至 0.395（+5.4 pp）。同时，大 yaw 扭矩 RMS 最大值从 0.93 升至 1.20 N·m，可能与积分作用下回差引起的冲击扭矩增大有关。

**实验 G + H 综合结论**

在实验 G 的标称和中等偏差预设下，Hybrid MIT `kd=1.90` 的平均和最低命中率、平均偏差及大 yaw 扭矩 RMS 最大值均优于 `NativeVelocity`，其中平均命中率提高 2.4 个百分点，扭矩 RMS 最大值降低 12%。在实验 H 的严重机械故障预设下，Hybrid MIT 仍能减轻张紧器阻滞时的小 yaw 振荡，并提高皮带回差时两种移动叠加自旋工况的命中率。综合两个故障预设，`NativeVelocity` 的平均命中率略高（0.587 vs 0.576），在 `belt_play` 下的扭矩 RMS 最大值也更低（0.93 vs 1.20 N·m）。

**优先修复张紧器阻滞和皮带回差问题。硬件台架验证完成前，实车继续默认使用 `NativeVelocity`。**
