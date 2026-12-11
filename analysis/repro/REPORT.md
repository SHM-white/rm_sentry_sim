# C3 实车轨迹与双 Yaw 现象复现实验

结论：轨迹幅值最接近的是 `replay_damped`；默认 realistic/harsh 并非越强越接近实车。现象 2 **已复现停杆后衰减振荡**；现象 1 **未复现完整三阶段**。
共 24/24 次 HIL，有效 23 次；无效 1 次。原始数据全部保留；没有改固件、重编译、修改模型 XML、运行测试或提交。
无效记录：hold_head_drift_pos 计划60 s，被SIGTERM中断（来源未定）；实际结束时间/行数见ledger，CSV仍保留，不参与完整复现判定。为守24次上限未重跑；其余三组定向试验完成。

## 轨迹校核（相同实车相对时间 [2,20) s，1800 点、100 Hz）

| 参数组 | yaw std ° | 速度 std °/s | ref−rx RMS ° | cmd−rx RMS ° | >10 Hz RMS °/s | 主频 Hz | pitch均值 ° |
|---|---:|---:|---:|---:|---:|---:|---:|
| 实车（本区间） | 1.320 | 31.585 | 0.939 | 0.317 | 7.235 | 3.833 | -4.585 |
| replay_s0 | 1.673 | 37.774 | 0.916 | 0.410 | 2.255 | 3.833 | -4.437 |
| replay_s1 | 1.858 | 41.307 | 1.081 | 0.760 | 2.789 | 3.833 | -4.532 |
| replay_s2 | 2.639 | 59.858 | 1.765 | 1.666 | 4.201 | 3.833 | -4.214 |
| replay_damped | 1.292 | 28.215 | 1.079 | 0.550 | 1.917 | 3.833 | -4.333 |

| 参数组 | 粗偏移（sim s） | 微调（wall s） | 主峰相关 | 次候选相关 | 裕度 % | 幅值误差 std / 速度 % |
|---|---:|---:|---:|---:|---:|---:|
| replay_s0 | 3.3050 | +0.008 | 0.9645 | -0.3582 | 137.1 | +26.8 / +19.6 |
| replay_s1 | 3.2959 | +0.010 | 0.9568 | -0.3403 | 135.6 | +40.8 / +30.8 |
| replay_s2 | 3.3424 | +0.015 | 0.8704 | -0.2880 | 133.1 | +100.0 / +89.5 |
| replay_damped | 3.2924 | +0.011 | 0.9657 | -0.3185 | 133.0 | -2.1 / -10.7 |

对齐：第一帧实际发送 monotonic_s 减 `.clock.json` 中遥测原点，利用 sim_wall_ms↔t 得粗偏移；随后仅在 ±0.15 s 内、1 ms 步进做速度相关。逐点使用 wall↔sim 映射，避免把调度漂移当固定相移。
次候选定义：距离主峰 ≥0.10 s 的其他局部极大值或搜索端点中最大值；裕度=(主−次)/|主|。这里端点常为负相关，故裕度可>100%；它证明时钟约束窗口内没有竞争周期峰，不声称 ±3 s 全局唯一。各 `_alignment.png` 展示完整搜索窗。
响应指标来自遥测真值。ref−rx 使用目标 yaw_ref；cmd−rx 使用实际发送日志（零阶保持），两者明确分开。误差取对应发送时刻的参考，避免相关微调抹掉实际控制延迟。频带“能量”采用 C1 定义：单边 FFT 功率积分后开方，单位 °/s RMS。
默认 s1 提高了高频量，却加重幅值/跟踪误差；s2 高频达到 ≥4，但相关低于 0.9、幅值严重变差，不能接受为轨迹匹配参数。保留失败结果。实车摘要 1.33/31.94 与本表区间不同，不能直接混用。
“最匹配”只按 yaw std、速度std 的相对绝对误差之和选择。阻尼调参使两者均进入±15%，并保留3.833 Hz及≥0.9相关；但>10 Hz降至约1.92，ref/cmd误差仍大于基线，未同时达成高频≥4目标，不能称全指标最优。
最匹配参数详见 `configs/replay_damped.yaml`（若基线则不传 --realism）。对应 `out/replay_damped.csv/.json/.png`。阻尼调参仅改变 small_yaw.viscous_nm_per_rad_s=0.30，其余同 realistic，不改变固件控制器。
调参覆盖片段（其余沿用原 configs/realism.yaml；完整文件为 configs/replay_damped.yaml）：
```yaml
enabled: true
scale: 1.0
small_yaw:
  viscous_nm_per_rad_s: 0.30
```

## 现象 2：小幅摆头后的尾部响应

全部输入 start=6 s、dur=10 s，总长24 s。env 为过去0.2 s内 max|大Yaw速度|；持续条件为连续 env>0.05 超过2 s，或明确衰减拟合 τ>1.5 s。零星尖峰不拼接计时；噪声平台不拟合为超长 τ。
| 参数组 | 连续超阈 s | 最后超阈距停杆 s | τ s | 尾部2–20 Hz峰 | 相位° | 尾部末2s RMS | 阈值命中 |
|---|---:|---:|---:|---:|---:|---:|---|
| sway_a0.15_f0.5_s0 | 0.210 | 0.215 | — | 3.250 | -17.6 | 0.0007 | 否 |
| sway_a0.15_f0.5_s1 | 0.215 | 0.220 | — | 2.125 | -21.7 | 0.0038 | 否 |
| sway_a0.15_f0.5_s2 | 0.800 | 0.805 | 0.603 | 4.125 | -25.6 | 0.0002 | 否 |
| sway_a0.2_f1.0_s0 | 0.355 | 0.360 | — | 6.125 | -48.3 | 0.0004 | 否 |
| sway_a0.2_f1.0_s1 | 0.390 | 0.395 | — | 2.375 | -51.7 | 0.0001 | 否 |
| sway_a0.2_f1.0_s2 | 0.420 | 6.190 | — | 4.000 | -54.7 | 0.0044 | 否 |
| sway_big_friction_only | 0.390 | 0.395 | — | 2.000 | -55.4 | 0.0000 | 否 |
| sway_big_lag_only | 2.960 | 2.965 | 1.442 | 2.000 | -34.1 | 0.0002 | 是 |

相位为输入稳态段（8–15.8 s）在输入频率上的大Yaw速度/RC复振幅相位，包裹到±180°；不是把2–20 Hz弱谱峰当成输入频率。峰频受限于题定频带，基线也会输出噪声峰，不构成振荡证据。
单因素对照：`big_friction_only.yaml` 仅新增大Yaw静摩擦0.6/动摩擦0.3 N·m；`big_lag_only.yaml` 仅新增电磁/驱动转矩一阶滞后150 ms。其余新增量归零，仍保留 active 分支的旧传感器噪声/4 ms head管线。单因素与无realism的随机数消费不同，不能视为逐样本同噪声实验。
最小已试成功因素集合：单一大Yaw转矩滞后150 ms，`out/sway_big_lag_only.csv/.json/.png`；与无 realism 对照见 `out/sway_comparison.png`。默认harsh出现的零星延迟尖峰没有计作持续振荡。
成功单因素的停杆峰速约0.415 rad/s、2.0 Hz，env连续超阈2.96 s后衰减；τ约1.44 s（R²约0.979），末2 s速度RMS约0.00018 rad/s。对照快速收敛，符合“来回震荡、过一段时间才稳定”。这是最小已试因素集合，不是已辨识的实车参数，也未搜索最小临界τ。
驱动单因素片段（configs/big_lag_only.yaml 中其余新增非理想项均显式为0；不能只把片段当完整配置）：
```yaml
enabled: true
seed: 123
scale: 1.0
big_yaw:
  torque_tau_ms: 150
```

## 现象 1：零输入漂移—追击—停止

基础矩阵：scale=1/2 × seed=123/456/789，各60 s，配置不覆盖原 YAML。去除t<6 s启动段；|小Yaw角|按0.5 s均值判断单调增长≥0.05 rad，容许相邻下降≤0.002 rad；其余阈值沿题设。停止采用0.2 s包络<0.02，避免把过零点误判停机。
| 参数组 | 单调幅值增长 rad | 小Yaw范围 rad | 大Yaw峰速 rad/s | 追击 | 漂移≥0.05 | 随后停止 | 完整复现 |
|---|---:|---:|---:|---|---|---|---|
| hold_s1_seed123 | 0.0171 | -0.000…0.018 | 0.023 | 否 | 否 | — | 否 |
| hold_s1_seed456 | 0.0170 | -0.022…-0.000 | 0.031 | 否 | 否 | — | 否 |
| hold_s1_seed789 | 0.0158 | -0.016…0.015 | 0.022 | 否 | 否 | — | 否 |
| hold_s2_seed123 | 0.0227 | -0.028…0.040 | 0.058 | 否 | 否 | — | 否 |
| hold_s2_seed456 | 0.0277 | -0.049…0.025 | 0.069 | 否 | 否 | — | 否 |
| hold_s2_seed789 | 0.0307 | -0.032…0.031 | 0.057 | 否 | 否 | — | 否 |
| hold_head_drift_neg | 0.0138 | 0.009…0.025 | 0.034 | 否 | 否 | — | 否 |
| hold_big_stiction_1nm | 0.0092 | -0.013…-0.003 | 0.001 | 否 | 否 | — | 否 |
| hold_big_can_10ms | 0.0162 | -0.004…0.017 | 0.027 | 否 | 否 | — | 否 |

最接近轨迹：`out/hold_s2_seed789.csv/.json/.png`；与C1对照为 `out/hold_comparison.png`。所有输入 rc_yaw_norm 的检查见各 JSON；该字段为场景命令，不是解码后的固件RC遥测，默认RC中位噪声仍需区别。定向对照关闭新增RC误差。
C0预期静止锁存 δ̇≈bc−φ̇h，但回中约在0.0137 rad附近释放；因此普通bias可能只产生小偏移/慢周期，难达到题设0.05 rad并继续加速。原有head gyro随机游走未同步进入四元数，不能等同一致航向漂移；本次单独增加一致漂移做定向对照。
定向矩阵：相对默认s1，统一把RC新增项归零，再分别只改一致head漂移+0.01/−0.01 rad/s、只改大Yaw静摩擦1 N·m、只改大Yaw命令/反馈CAN延迟10 ms。未同时叠加IMU/摩擦/延迟，不宣称穷尽参数空间。
其中负向一致漂移的有效60 s实验，在t=6–60 s大Yaw累计转动约0.521 rad，平均速度约0.00966 rad/s；支持“偏置可驱动低速跟随”，但没有>0.15的追击和随后停止。单独对照见 out/hold_drift_comparison.png；正向中断组不用于数值结论。
一致漂移片段（相对原YAML，完整配置见 configs/head_drift_pos.yaml；负向文件取−0.01）：
```yaml
head_yaw_drift_rad_s: 0.01
rc: {neutral_offset_counts: 0, jitter_counts: 0, drop_prob: 0}
```
唯一新增物理量为 head_yaw_drift_rad_s，默认0：积分成世界竖直轴航向误差并左乘head四元数；同一角速度投影到head局部轴后加入gyro。它补齐“只有gyro偏置而姿态不漂”的缺口，不直接给关节施力、不注入振荡、不修改控制/门控。默认0不增加随机数抽样。

## 接线、参数语义与限制

P0：8 s正常退出，1600行；t=6–8 s大Yaw速度std 0.001711，C1 0.000539 rad/s，已有可见差异。完整值见 `out/p0_evidence.json`。
`--realism FILE --realism-scale F` 的有效scale=YAML.scale×F；未传文件时scale不生效，enabled=false或有效scale=0保持旧路径。默认不打开realism。LSB随scale相除（沿现有模型语义），其余振幅/时间常数相乘，概率截到1，seed/频率不缩放。
`--replay-log PATH` 输出实际发送CSV及 PATH.clock.json，monotonic_s为write之后的时间戳；不是宣称获得串口实际接收/固件生效时刻。所有响应仍以 --log-csv 为准。固件构建标签为 worktree @ 0793a43+worktree；只读源码机制不等同于已核实实车烧录版本。
限制：回放调参只覆盖seed=123，不能当实车辨识结果。实车yaw_rx_vel与HIL真实传感器速度的滤波口径可能不同；此次未新增固件遥测，不能直接确认latch、capture、age在每次转折的状态。
下一步：①实测J4310负载速度阶跃和反转，辨识内部速度闭环、转矩滞后与回差，避免拿150 ms转矩极点替代已知速度常数；②同步记录head四元数/gyro与carrier标定后gyro，辨识一致差分漂移和锁存释放；③测两Yaw脱粘力矩/柔性及板间实际age，把减速时刻与C0捕获机制对应，不改安全门控。

## 命令与产物

在仓库根运行；以下按实际次序列出全部HIL命令。每条结束后必须等其子进程退出再运行下一条；串行复跑和24次限制由 `run_matrix.py` 记录。已有ledger时拒绝重名，独立复跑可直接用下列命令并修改输出名。
```bash
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 8 --log-csv analysis/repro/out/p0_manual_s1.csv --start-mode manual --realism configs/realism.yaml --realism-scale 1
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_s0.csv --start-mode nav --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_s0.csv.replay.csv
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_s1.csv --start-mode nav --realism configs/realism.yaml --realism-scale 1 --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_s1.csv.replay.csv
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_s2.csv --start-mode nav --realism configs/realism.yaml --realism-scale 2 --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_s2.csv.replay.csv
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.15_f0.5_s0.csv --start-mode manual --scenario manual_sway --scenario-amp 0.15 --scenario-hz 0.5 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.15_f0.5_s1.csv --start-mode manual --realism configs/realism.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.15 --scenario-hz 0.5 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.15_f0.5_s2.csv --start-mode manual --realism configs/realism.yaml --realism-scale 2 --scenario manual_sway --scenario-amp 0.15 --scenario-hz 0.5 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.2_f1.0_s0.csv --start-mode manual --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1.0 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.2_f1.0_s1.csv --start-mode manual --realism configs/realism.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1.0 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.2_f1.0_s2.csv --start-mode manual --realism configs/realism.yaml --realism-scale 2 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1.0 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s1_seed123.csv --start-mode manual --realism analysis/repro/configs/seed_123.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s1_seed456.csv --start-mode manual --realism analysis/repro/configs/seed_456.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s1_seed789.csv --start-mode manual --realism analysis/repro/configs/seed_789.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s2_seed123.csv --start-mode manual --realism analysis/repro/configs/seed_123.yaml --realism-scale 2 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s2_seed456.csv --start-mode manual --realism analysis/repro/configs/seed_456.yaml --realism-scale 2 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s2_seed789.csv --start-mode manual --realism analysis/repro/configs/seed_789.yaml --realism-scale 2 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_damped.csv --start-mode nav --realism analysis/repro/configs/replay_damped.yaml --realism-scale 1 --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_damped.csv.replay.csv
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_big_friction_only.csv --start-mode manual --realism analysis/repro/configs/big_friction_only.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_big_lag_only.csv --start-mode manual --realism analysis/repro/configs/big_lag_only.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1 --scenario-start 6 --scenario-dur 10
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_head_drift_pos.csv --start-mode manual --realism analysis/repro/configs/head_drift_pos.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_head_drift_neg.csv --start-mode manual --realism analysis/repro/configs/head_drift_neg.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_big_stiction_1nm.csv --start-mode manual --realism analysis/repro/configs/big_stiction_1nm.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_big_can_10ms.csv --start-mode manual --realism analysis/repro/configs/big_can_10ms.yaml --realism-scale 1 --scenario manual_hold
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 6 --log-csv analysis/repro/out/final_default_smoke.csv --start-mode manual
.venv/bin/python analysis/repro/summarize.py
```

产物：`out/runs.jsonl` 全部尝试/退出码/行数/进程残留；`commands.sh` 完整命令；`initial.json/sway.json/hold.json/targeted.json/hold_targeted.json/hold_remaining.json/final.json` 实验矩阵；`configs/*.yaml` 完整冻结配置；`out/*.csv` 遥测与发送记录；`out/*.log` 控制台；`out/*.json` 指标/时钟/汇总；`out/*.png` 每组曲线、对齐曲线及对照图。
分析复跑只需上面的 summarize.py，会重算所有指标和图；CSV不改写。summary.json保存机器可读完整值。最后一项HIL为不带realism的6 s冒烟，结果见ledger；此后不再运行HIL或其他验证。
