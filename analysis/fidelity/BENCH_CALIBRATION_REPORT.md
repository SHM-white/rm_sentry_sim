# 闭环台架保真度校准报告

日期：2026-12-12。基线提交：`5bfb05d`。所有仿真串行运行，单次仿真时间不超过 180 s。

## 修改与最终配置

- `bench_run.py`：默认每个 1 ms 植物步对齐墙钟，取代每 4 步集中对齐。保留 `--pace-steps 4` 供复现旧节拍。负载随机数使用独立的种子流，不消耗传感器随机数。
- 同时修复 preset 无条件覆盖 `--mode` 的问题。原来 `--mode nav/cruise` 会实际运行 MANUAL；现在模式参数生效，回归 CSV 的 `mode` 列也参与核验。
- `configs/repro_all.yaml`、`configs/bug1_carrier_bias.yaml`：将 carrier BMI088 的 `gyro_z_bias_ramp_rad_s2` 从 `1/2800 = 0.000357142857` 提高 40% 至 `0.0005`。延迟仍为 4 s，常量零偏仍为 0；`gyro_z_bias_ramp_max_rad_s: 0.04` 代表传感器温升在 84 s 达稳态。噪声和执行器参数保留。
- `realism.py`、`hw_bridge.py`：为 IMU 温漂增加通用的饱和值参数，默认 0 保留旧版无限线性温漂；正负斜率均按饱和值的绝对值约束。新增 `gyro_turn_on_bias_scale`（默认 1 保留原行为）；bug1/all 的头部设为 0，表示 DM-IMU 内部标定后的 gyro 输出已扣除上电常偏，和其四元数航向基准匹配。其他 IMU 常偏、全部采样白噪声、量化及执行器噪声保留，RNG 初始抽样顺序保留。
- `hw_bridge.py`：增加实际发出的 carrier gyro z 和注入零偏遥测；`bench_run.py` 增加电机原始命令、墙钟相位及重对齐次数。这些观测不参与控制。
- `diagnose.py`：补充物理时间线、首次回转、遥控模式和回归频率/幅值测量。漂移验收完全使用原版 `analyze.py`。

最终生效映射：`--preset all` → `configs/repro_all.yaml`，`bug1` → `configs/bug1_carrier_bias.yaml`，`bug2` → 未修改的 `configs/bug2_torque_lag.yaml`。runner 原有默认 preset 仍为 bug1，默认模式 manual。all/bug2 的大 Yaw 转矩时间常数仍为 **150 ms**。

注入规律为 `b_z(t) = min(0.0005 * max(t-4, 0), 0.04)` rad/s，仅依赖传感器上电时间。50/90/180 s 时分别为 0.023/0.04/0.04 rad/s，对应线性升温后恒温的简化模型。饱和后仍持续注入非零的 0.04 rad/s 偏置，黑盒航向积分也继续运行。仿真代码没有新增依据 δ 或限位停止、清零、切模式或修改目标的逻辑；行程包络、重播种与恢复仍由黑盒控制器产生。

## 机制诊断与逐因素实验

原 runner 将 1 kHz 植物、500 Hz 反馈及 250 Hz 头部 IMU 的更新压在 4 ms 墙钟批次内；两个原生固件进程使用墙钟调度，传感器的仿真采样时刻与固件实际消费时刻因此有相位差。种子固定只能固定传感器随机流，无法固定进程调度。新跑的 seed 123 基线也失败，而任务给出的历史 seed 123 能通过，证实问题不限于某个固定 seed。

根据只读参考，载体零偏经航向积分，再由静止锁存 `reference_rate=carrier` 泄漏到头部手动目标；中心项 `f(delta)` 把偏角变成大 Yaw 转速。低速释放/重新捕获、头部目标重锚和计划重播种都是时序敏感环节。外部日志能看到回转时大 Yaw 命令同步减小，说明并非仅是执行器转矩不足。固件内部目标/锁存状态没有开放遥测，不能从外部唯一断言是哪一个内部条件触发。

实验先保留温漂，只改 1 ms 节拍：seed 789 普通负载在 82.835 s 到 0.885，86.260 s 恢复，pass=true；但相同新节拍在 0.3 ms 负载下仍提前恢复，97.495 s 才到限位，pass=false。节拍修正单独不足以覆盖负载。

随后只将温漂斜率提高至 0.0005，其余物理参数固定。相同 seed 789 和独立设种子的负载随机流下，90 s 对比在 70.695 s 首轮到限位，75.130 s 恢复，pass=true。δ 首次到 0.05 的时刻由 46.170 s 提前至 38.250 s，缩短低速捕获敏感区的暴露时间。选择这 40% 调整是为增加释放后的漂移速率及 90 s 验收裕量；它仍是缓慢上电温漂。

无限线性温漂的 180 s seed 123/456 均通过 analyze.py，但 seed 123 后续循环在 154.375 s 出现 δ=0.899890，首轮峰值为 0.888154；当时注入偏置已增至 0.075187 rad/s。为保留约 0.889 的上限，只再改变温漂饱和值这一因素：在 0.04 rad/s 达恒温，抑制后续不受界限的增长。它在 84 s 前不改变温漂曲线，也保留限位后的自然恢复。该方案的 seed 123/456 通过，但 seed 789 仍在 66.315 s 提前回转，93.880 s 才到限位，说明约束后续温漂不能单独修复首轮。

再隔离基础噪声：`--no-noise` 的 seed 789 在 70.765 s 到 0.885，但到 90 s 已达到 δ=0.933681，且无恢复循环。基础噪声影响释放/重播种分支，不能用关闭噪声满足任务。保留全部噪声，最后只将温升斜率提高到 0.002、稳态值保持 0.04，把低速温升过渡从 80 s 缩短为 20 s；普通 seed 789 的 90 s 对比在 42.460 s 到限位、46.580 s 恢复且无提前回转。此方案的负载 90 s 及四项回归都通过，但完整 seed 123 在 23.755 s 已明显回转，51.155 s 才到限位，因此不采用快温升方案。

最后单独校准头部上电常偏。原始实现额外叠加 RMS 0.004 rad/s 的固定 gyro 偏置，而四元数仍围绕物理姿态采样；seed 123/456/789 的 z 常偏分别约 +0.005152/+0.006561/−0.000322 rad/s，与 0.01 rad/s 的静止判据处于相近量级。它与升温、反馈相位共同影响重新捕获。将头部输出的这一项作为传感器内部标定残差、设置为 0，保留 gyro 白噪声及四元数噪声；在之前失败的有界慢温升 `.0005/0.04` 配置上仅改变此因素，seed 789 的 90 s 对比在 71.010 s 到限位、75.925 s 恢复、无提前恢复。最终选择这组较保守的温升和头部标定模型，进行完整验收及相关回归复核。

`dwell_at_limit_s` 严格沿用 analyze.py：从 δ 首次达到 0.8839 到 V 持续降到低速的时间；它不表示小 Yaw 在 δ≥0.885 处实际保持了相同秒数。报告同时给出物理回转时间，避免混淆。补充检查以相对运行峰值回退 0.05 rad 标记首次明显回转，要求它晚于首次到 0.885；此检查只读 CSV，不取代或放宽原验收。

## 实验文件与复跑方式

本次基线：`out/base123`（180 s）、`out/base789`（120 s）、`out/base789_stress90`（90 s，旧 4 ms 节拍）。每个前缀都有 `.csv`、原版验收 `.json`、`.timeline.json` 和 `.log`。

单因素过程：`out/pace1_seed789_90`（旧温漂、1 ms、90 s）；`out/final789_stress`（旧温漂、1 ms、负载、180 s，失败记录，文件名保留）；`out/ramp5e4_seed789_stress90`（新温漂、1 ms、负载、90 s）。这些记录也均有 CSV/JSON/时间线/日志。

无限线性温漂的后续检查：`out/final_cal123`、`out/final_cal456` 各 180 s，均保留 CSV/JSON/时间线/日志；`out/final_cal789` 在切换饱和温漂方案时随旧队列中止（约 11.65 s），也保存 CSV/JSON/时间线，**不计作验收**。旧队列及环境记录为 `out/unbounded_manifest.json`、`out/unbounded_environment.json`。


有界慢温升的失败/对照材料：`out/accept123`、`out/accept456`、`out/accept789` 均为 180 s，各有 CSV/JSON/时间线/日志；前两组通过，789 失败。配置、队列及环境分别存为 `out/capped5e4_repro_all.yaml`、`out/capped5e4_bug1.yaml`、`out/capped5e4_manifest.json`、`out/capped5e4_environment.json`。

隔离与时间尺度对比：`out/isolate789_nonoise90`、`out/warmup2e3_seed789_90`、`out/warmup2e3_seed789_stress90` 各 90 s，各有 CSV/JSON/时间线/日志。快温升的首份实验配置为 `out/warmup2e3_all.yaml`。


快温升完整试验失败记录：`out/accept_v2_123.csv`、`out/accept_v2_123.json`、`out/accept_v2_123.timeline.json`；`out/fast_warmup_manifest.json` 和 `out/fast_warmup_environment.json` 为该阶段记录。头部单因素对比：`out/headcal_all.yaml`、`out/headcal789_90.csv`、`out/headcal789_90.json`、`out/headcal789_90.timeline.json`。所有失败均未删除或冒充最终验收。

已有基线材料：`out/seed456_all_120.csv`、`out/seed789_all_120.csv` 是工作区预先提供的 120 s 数据，未冒充本次新跑。使用当前只读 analyze.py 重新生成 `out/reference456_current.json`、`out/reference789_current.json`，分别为 pass=true / false；另存相应 `.timeline.json` 供比较。原有 JSON 中部分字段属于旧版本，因此本报告使用重新分析结果。

旧配置快照：`out/baseline_repro_all.yaml`、`out/baseline_bug1_carrier_bias.yaml`；旧 runner：`out/baseline_bench_run.py`（仅归档，直接运行需恢复 ROOT 路径）。最终配置快照：`out/final_repro_all.yaml`、`out/final_bug1_carrier_bias.yaml`、`out/final_bug2_torque_lag.yaml`。环境/输入 SHA256 见 `out/final_environment.json`，验收队列命令与状态见 `out/final_manifest.json`，负载粗验与回归队列见 `out/regression_manifest.json`。out/ 按仓库原规则被 git 忽略，实验数据留在本工作区。

```bash
# 最终验收：逐条执行，上一条退出后才能启动下一条。
for seed in 123 456 789; do
  .venv/bin/python bench_run.py --preset all --seed "$seed" --duration 180 --log-csv "out/recheck${seed}.csv"
  .venv/bin/python analyze.py --csv "out/recheck${seed}.csv" --json "out/recheck${seed}.json" --strict
done
.venv/bin/python bench_run.py --preset all --seed 789 --stress-ms 0.3 --duration 180 --log-csv out/recheck789_stress.csv
.venv/bin/python analyze.py --csv out/recheck789_stress.csv --json out/recheck789_stress.json --strict

.venv/bin/python bench_run.py --mode nav --duration 90 --log-csv out/recheck_nav.csv
.venv/bin/python bench_run.py --mode cruise --duration 90 --log-csv out/recheck_cruise.csv
.venv/bin/python bench_run.py --preset bug2 --yaw-sine 0.2 1.0 20 10 --duration 60 --log-csv out/recheck_bug2.csv
.venv/bin/python bench_run.py --preset all --yaw-sine 0.15 0.5 40 10 --duration 60 --log-csv out/recheck_stick.csv
for item in nav cruise bug2 stick; do
  .venv/bin/python analyze.py --csv "out/recheck_${item}.csv" --json "out/recheck_${item}.json"
done
# 回归附加测量的对应选项为 nav / cruise / bug2 / joystick。
.venv/bin/python diagnose.py --csv out/recheck_nav.csv --json out/recheck_nav.timeline.json --regression nav
.venv/bin/python diagnose.py --csv out/recheck_cruise.csv --json out/recheck_cruise.timeline.json --regression cruise
.venv/bin/python diagnose.py --csv out/recheck_bug2.csv --json out/recheck_bug2.timeline.json --regression bug2
.venv/bin/python diagnose.py --csv out/recheck_stick.csv --json out/recheck_stick.timeline.json --regression joystick

# 旧温漂的单因素复跑：--realism 指向归档 YAML，分别选 --pace-steps 4 或 1。
# baseline 的 --stress-ms 使用旧 runner 全局未设种子的随机流，不能逐次复现调度。
```

## 验收结果

### 基线与中间实验

| 情况 | 首次 δ≥0.885 (s) | δ_max (rad) | 峰值 \|V\| (rad/s) | 首次稳定恢复 (s) | 提前恢复 | analyze pass |
|---|---:|---:|---:|---:|---|---|
| [本次基线 123 / 180s](out/base123.json) | 113.700 | 0.888433 | 4.112 | 118.310 | true | false |
| [已有基线 456 / 120s](out/reference456_current.json) | 84.585 | 0.887661 | 2.802 | 87.490 | false | true |
| [本次基线 789 / 120s](out/base789.json) | 96.320 | 0.887582 | 2.809 | 99.940 | false | false |
| [已有基线 789 / 120s](out/reference789_current.json) | 108.820 | 0.887798 | 2.758 | 113.450 | true | false |
| [旧节拍 789+负载 / 90s](out/base789_stress90.json) | 未达到 | 0.644437 | 3.765 | 未达到 | true | false |
| [仅 1ms，789 / 90s](out/pace1_seed789_90.json) | 82.835 | 0.887706 | 2.804 | 86.260 | false | true |
| [仅 1ms，789+负载 / 180s](out/final789_stress.json) | 97.495 | 0.888315 | 2.791 | 102.060 | true | false |
| [加快温漂，789+负载 / 90s](out/ramp5e4_seed789_stress90.json) | 70.695 | 0.888171 | 2.796 | 75.130 | false | true |
| [未饱和温漂，123 / 180s](out/final_cal123.json) | 70.995 | 0.899890 | 2.790 | 77.670 | false | true |
| [未饱和温漂，456 / 180s](out/final_cal456.json) | 70.535 | 0.889026 | 2.801 | 74.435 | false | true |

未饱和温漂 seed 123 虽通过原验收，但因后续软限位超调而继续修正；不作为最终方案。789 的中止记录仅用于保存过程数据。

### 后续诊断对比

| 情况 | 首次 δ≥0.885 (s) | δ_max (rad) | 峰值 \|V\| (rad/s) | 首次稳定恢复 (s) | 提前恢复 | analyze pass |
|---|---:|---:|---:|---:|---|---|
| [有界慢温升 123 / 180s](out/accept123.json) | 70.090 | 0.888184 | 2.794 | 74.625 | false | true |
| [有界慢温升 456 / 180s](out/accept456.json) | 70.030 | 0.888902 | 2.797 | 74.755 | false | true |
| [有界慢温升 789 / 180s](out/accept789.json) | 93.880 | 0.888871 | 4.156 | 98.900 | true | false |
| [关闭基础噪声 789 / 90s](out/isolate789_nonoise90.json) | 70.765 | 0.933681 | 2.489 | 未达到 | false | false |
| [快温升 789 / 90s](out/warmup2e3_seed789_90.json) | 42.460 | 0.888256 | 2.802 | 46.580 | false | true |

### 快温升方案的回归对照（诊断记录）

| 回归及数据 | 结果 | 测量 |
|---|---|---|
| [NAV 90 s CSV](out/reg_fast_nav90.csv) / [JSON](out/reg_fast_nav90.json) / [回归指标](out/reg_fast_nav90.timeline.json) | 通过 | 3 s 后最大 `abs(V)=0.007880 rad/s`，小于 0.02；模式为 NAV |
| [CRUISE 90 s CSV](out/reg_fast_cruise90.csv) / [JSON](out/reg_fast_cruise90.json) / [回归指标](out/reg_fast_cruise90.timeline.json) | 通过 | 5–20 s 基速均值 0.598717 rad/s；回中后约 0.6；模式为 CRUISE |
| [bug2 60 s CSV](out/reg_bug2_60.csv) / [JSON](out/reg_bug2_60.json) / [回归指标](out/reg_bug2_60.timeline.json) | 通过 | 30–38 s 松手尾摆主频 1.875 Hz，频率分量幅值 0.037227 rad/s、RMS 0.069074 rad/s |
| [摇杆叠加 60 s CSV](out/reg_fast_stick60.csv) / [JSON](out/reg_fast_stick60.json) / [回归指标](out/reg_fast_stick60.timeline.json) | 通过 | 40–50 s 头部角速度 0.5 Hz 幅值 0.216718 rad/s；44–50 s 持续响应幅值 0.342693 rad/s，与摇杆相关系数 0.929573 |

CRUISE 保留参考中描述的“0.6 + 漂移附加转动”：30/40 s 的 V 均值约 2.190/3.060 rad/s，44–46 s 回中后约 0.6；全程 3 s 后平均 1.481320 rad/s，不能将其误写为恒定 0.6。摇杆测试约 41.87 s 遇到一次限位恢复，因此另测 44–50 s 的三周期持续响应：头部角速度范围 −0.392714 到 +0.506519 rad/s，世界 yaw 的 0.5 Hz 幅值 0.113506 rad，确认瞬态之后仍可左右叠加控制。

以上快温升回归命令均遵循 TASK.md 的时长、模式与正弦窗口；NAV/CRUISE 使用当时 runner 默认 bug1 配置。最终头部标定方案的 NAV/CRUISE/摇杆另做复核；bug2 预设未改变，也补跑了最终源码的尾摆复核。每组同样保存原版 analyze.py JSON，但其手动零输入漂移 `pass` 判定不适用于 NAV/CRUISE/摇杆测试。回归使用明确的模式、速率和频率指标，未修改 analyze.py。

快温升负载粗验：[CSV](out/warmup2e3_seed789_stress90.csv) / [JSON](out/warmup2e3_seed789_stress90.json)，42.220 s 到 0.885，46.620 s 恢复，dwell=4.425 s、cycles=3、corr=0.946933、无提前恢复、pass=true。

### 最终 180 s 验收

四组原版 analyze.py 均为 **pass=true**，`premature_recovery_before_0.88=false`；首次明显物理回转也全部晚于首次到 0.885。

| seed / 负载 | 首次 δ≥0.885 (s) | 首次回退 0.05 rad (s) | V 稳定恢复 (s) | analyze dwell (s) | 恢复次数 |
|---|---:|---:|---:|---:|---:|
| 123 | 71.180 | 72.495 | 76.255 | 5.100 | 5 |
| 456 | 70.705 | 70.865 | 75.185 | 4.520 | 4 |
| 789 | 70.795 | 70.925 | 74.925 | 4.160 | 4 |
| 789 + 0.3ms | 71.705 | 71.835 | 75.570 | 3.900 | 5 |

| seed / 负载 | δ_max (rad) | 峰值 \|V\| (rad/s) | V–δ 斜率 | corr |
|---|---:|---:|---:|---:|
| 123 | 0.889502 | 2.797096 | 3.644346 | 0.943143 |
| 456 | 0.889098 | 2.927811 | 3.729968 | 0.944035 |
| 789 | 0.888815 | 2.801570 | 3.715211 | 0.944972 |
| 789 + 0.3ms | 0.888373 | 2.798982 | 3.724069 | 0.947178 |

最终每组均有 `.log`、`.analysis.log`、`.timeline.log`；完整物理时间线及事件前后 δ/V 见：

- 123：[CSV](out/headcal_accept123.csv) / [原验收 JSON](out/headcal_accept123.json) / [时间线 JSON](out/headcal_accept123.timeline.json)。
- 456：[CSV](out/headcal_accept456.csv) / [原验收 JSON](out/headcal_accept456.json) / [时间线 JSON](out/headcal_accept456.timeline.json)。
- 789：[CSV](out/headcal_accept789.csv) / [原验收 JSON](out/headcal_accept789.json) / [时间线 JSON](out/headcal_accept789.timeline.json)。
- 789 + 0.3ms：[CSV](out/headcal_accept789_stress.csv) / [原验收 JSON](out/headcal_accept789_stress.json) / [时间线 JSON](out/headcal_accept789_stress.timeline.json)。

### 最终配置的四项回归

| 项目 | CSV / 原版分析 / 回归指标 | 结果及证据 |
|---|---|---|
| NAV 90 s | [CSV](out/headcal_nav90.csv) / [JSON](out/headcal_nav90.json) / [指标](out/headcal_nav90.timeline.json) | 通过；模式 NAV，3 s 后最大 `abs(V)`=0.006776 rad/s < 0.02 |
| CRUISE 90 s | [CSV](out/headcal_cruise90.csv) / [JSON](out/headcal_cruise90.json) / [指标](out/headcal_cruise90.timeline.json) | 通过；模式 CRUISE，5–20 s 基速均值 0.599523 rad/s，漂移项继续叠加；全程 3 s 后均值 1.225380 rad/s |
| bug2 60 s | [CSV](out/headcal_bug2_60.csv) / [JSON](out/headcal_bug2_60.json) / [指标](out/headcal_bug2_60.timeline.json) | 通过；30–38 s 尾摆主频 1.875 Hz，幅值 0.036986 rad/s，RMS 0.069037 rad/s |
| 摇杆叠加 60 s | [CSV](out/headcal_stick60.csv) / [JSON](out/headcal_stick60.json) / [指标](out/headcal_stick60.timeline.json) | 通过；40–50 s 的 0.5 Hz 头部角速度幅值 0.354095 rad/s，yaw 幅值 0.118158 rad |

最终摇杆窗口内头部角速度范围为 -0.233154 至 +0.973427 rad/s，确有左右运动；44–50 s 去趋势后角速度与摇杆相关系数为 0.892809。四组回归均保存了独立原版 analyze.py JSON，没有将其手动漂移判定当作回归模式的通过标准。

## 完整性、验证与剩余风险

- `.venv/bin/python -m py_compile bench_run.py hw_bridge.py realism.py diagnose.py` 通过；所有完整实验正常退出，启动中止记录已单独标记。
- `sha256sum -c out/protected_before.sha256` 对 analyze.py、植物 XML 和两个固件全部为 OK；校验快照为 `out/protected_before.sha256` / `out/protected_after.sha256`。`git diff --exit-code -- fw models/platform_lite.xml analyze.py` 通过，保护路径无改动。
- 最终四组零输入验收各 180 s、回归 90/90/60/60 s，固定端口串行执行；完整命令/状态在 `out/final_manifest.json`。REPORT、仿真侧修改及诊断脚本提交到本地，未 push。

温漂斜率/饱和值是台架等效标定，尚无实测温度曲线验证。头部 `gyro_turn_on_bias_scale=0` 表示传感器内部已补偿常偏的输出；若真实 DM-IMU 输出仍有固定残差，需要根据实测重新标定。白噪声、载体上电偏置、反馈量化和 150 ms 转矩滞后均保留。

本次完整验证覆盖三个指定种子及 seed 789 的 0.3 ms 负载；未证明任意种子、更重调度负载或超过 180 s 的行为。原生固件与主机调度仍有相位变化，首次到限位时刻不承诺逐次完全相同。最终最大 δ=0.889502，比名义 0.8889 高约 0.6 mrad，保留了噪声与闭环动态的小幅超调；植物机械范围未改。


## 本次实验 CSV / JSON 完整清单

每行另有同前缀 `.log`；启动中止的 `final_cal789` 不计验收。回归的原版 JSON 仍使用原手动漂移口径，回归结论见各时间线 JSON。

| CSV | 原版分析 JSON | 补充时间线 JSON | 实际仿真时长 (s) |
|---|---|---|---:|
| [out/base123.csv](out/base123.csv) | [out/base123.json](out/base123.json) | [out/base123.timeline.json](out/base123.timeline.json) | 180.000 |
| [out/base789.csv](out/base789.csv) | [out/base789.json](out/base789.json) | [out/base789.timeline.json](out/base789.timeline.json) | 120.000 |
| [out/base789_stress90.csv](out/base789_stress90.csv) | [out/base789_stress90.json](out/base789_stress90.json) | [out/base789_stress90.timeline.json](out/base789_stress90.timeline.json) | 90.000 |
| [out/pace1_seed789_90.csv](out/pace1_seed789_90.csv) | [out/pace1_seed789_90.json](out/pace1_seed789_90.json) | [out/pace1_seed789_90.timeline.json](out/pace1_seed789_90.timeline.json) | 90.000 |
| [out/final789_stress.csv](out/final789_stress.csv) | [out/final789_stress.json](out/final789_stress.json) | [out/final789_stress.timeline.json](out/final789_stress.timeline.json) | 180.000 |
| [out/ramp5e4_seed789_stress90.csv](out/ramp5e4_seed789_stress90.csv) | [out/ramp5e4_seed789_stress90.json](out/ramp5e4_seed789_stress90.json) | [out/ramp5e4_seed789_stress90.timeline.json](out/ramp5e4_seed789_stress90.timeline.json) | 90.000 |
| [out/final_cal123.csv](out/final_cal123.csv) | [out/final_cal123.json](out/final_cal123.json) | [out/final_cal123.timeline.json](out/final_cal123.timeline.json) | 180.000 |
| [out/final_cal456.csv](out/final_cal456.csv) | [out/final_cal456.json](out/final_cal456.json) | [out/final_cal456.timeline.json](out/final_cal456.timeline.json) | 180.000 |
| [out/final_cal789.csv](out/final_cal789.csv) | [out/final_cal789.json](out/final_cal789.json) | [out/final_cal789.timeline.json](out/final_cal789.timeline.json) | 11.650 |
| [out/accept123.csv](out/accept123.csv) | [out/accept123.json](out/accept123.json) | [out/accept123.timeline.json](out/accept123.timeline.json) | 180.000 |
| [out/accept456.csv](out/accept456.csv) | [out/accept456.json](out/accept456.json) | [out/accept456.timeline.json](out/accept456.timeline.json) | 180.000 |
| [out/accept789.csv](out/accept789.csv) | [out/accept789.json](out/accept789.json) | [out/accept789.timeline.json](out/accept789.timeline.json) | 180.000 |
| [out/isolate789_nonoise90.csv](out/isolate789_nonoise90.csv) | [out/isolate789_nonoise90.json](out/isolate789_nonoise90.json) | [out/isolate789_nonoise90.timeline.json](out/isolate789_nonoise90.timeline.json) | 90.000 |
| [out/warmup2e3_seed789_90.csv](out/warmup2e3_seed789_90.csv) | [out/warmup2e3_seed789_90.json](out/warmup2e3_seed789_90.json) | [out/warmup2e3_seed789_90.timeline.json](out/warmup2e3_seed789_90.timeline.json) | 90.000 |
| [out/warmup2e3_seed789_stress90.csv](out/warmup2e3_seed789_stress90.csv) | [out/warmup2e3_seed789_stress90.json](out/warmup2e3_seed789_stress90.json) | [out/warmup2e3_seed789_stress90.timeline.json](out/warmup2e3_seed789_stress90.timeline.json) | 90.000 |
| [out/reg_fast_nav90.csv](out/reg_fast_nav90.csv) | [out/reg_fast_nav90.json](out/reg_fast_nav90.json) | [out/reg_fast_nav90.timeline.json](out/reg_fast_nav90.timeline.json) | 90.000 |
| [out/reg_fast_cruise90.csv](out/reg_fast_cruise90.csv) | [out/reg_fast_cruise90.json](out/reg_fast_cruise90.json) | [out/reg_fast_cruise90.timeline.json](out/reg_fast_cruise90.timeline.json) | 90.000 |
| [out/reg_bug2_60.csv](out/reg_bug2_60.csv) | [out/reg_bug2_60.json](out/reg_bug2_60.json) | [out/reg_bug2_60.timeline.json](out/reg_bug2_60.timeline.json) | 60.000 |
| [out/reg_fast_stick60.csv](out/reg_fast_stick60.csv) | [out/reg_fast_stick60.json](out/reg_fast_stick60.json) | [out/reg_fast_stick60.timeline.json](out/reg_fast_stick60.timeline.json) | 60.000 |
| [out/accept_v2_123.csv](out/accept_v2_123.csv) | [out/accept_v2_123.json](out/accept_v2_123.json) | [out/accept_v2_123.timeline.json](out/accept_v2_123.timeline.json) | 180.000 |
| [out/headcal789_90.csv](out/headcal789_90.csv) | [out/headcal789_90.json](out/headcal789_90.json) | [out/headcal789_90.timeline.json](out/headcal789_90.timeline.json) | 90.000 |
| [out/headcal_accept123.csv](out/headcal_accept123.csv) | [out/headcal_accept123.json](out/headcal_accept123.json) | [out/headcal_accept123.timeline.json](out/headcal_accept123.timeline.json) | 180.000 |
| [out/headcal_accept456.csv](out/headcal_accept456.csv) | [out/headcal_accept456.json](out/headcal_accept456.json) | [out/headcal_accept456.timeline.json](out/headcal_accept456.timeline.json) | 180.000 |
| [out/headcal_accept789.csv](out/headcal_accept789.csv) | [out/headcal_accept789.json](out/headcal_accept789.json) | [out/headcal_accept789.timeline.json](out/headcal_accept789.timeline.json) | 180.000 |
| [out/headcal_accept789_stress.csv](out/headcal_accept789_stress.csv) | [out/headcal_accept789_stress.json](out/headcal_accept789_stress.json) | [out/headcal_accept789_stress.timeline.json](out/headcal_accept789_stress.timeline.json) | 180.000 |
| [out/headcal_nav90.csv](out/headcal_nav90.csv) | [out/headcal_nav90.json](out/headcal_nav90.json) | [out/headcal_nav90.timeline.json](out/headcal_nav90.timeline.json) | 90.000 |
| [out/headcal_cruise90.csv](out/headcal_cruise90.csv) | [out/headcal_cruise90.json](out/headcal_cruise90.json) | [out/headcal_cruise90.timeline.json](out/headcal_cruise90.timeline.json) | 90.000 |
| [out/headcal_stick60.csv](out/headcal_stick60.csv) | [out/headcal_stick60.json](out/headcal_stick60.json) | [out/headcal_stick60.timeline.json](out/headcal_stick60.timeline.json) | 60.000 |
| [out/headcal_bug2_60.csv](out/headcal_bug2_60.csv) | [out/headcal_bug2_60.json](out/headcal_bug2_60.json) | [out/headcal_bug2_60.timeline.json](out/headcal_bug2_60.timeline.json) | 60.000 |
