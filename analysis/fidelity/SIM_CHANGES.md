# 任务 E：仿真漂移与 RC 时间线

仅修改仿真；同一套 `build_fw` 固件直接使用，不编译、不改固件/模型。

- `head_imu.yaw_estimate_drift_rad_s / yaw_estimate_drift_accel_rad_s2 / yaw_estimate_drift_wander_rad_s`：head AHRS 世界 yaw 速率初值、线性温漂、OU 速率游走（sigma 取绝对值，tau 固定 60 s，初态 0）。每 2 ms 以 `rate=base+accel*t+wander` 更新，再 `angle+=rate*0.002`；姿态左乘世界 z 旋转，同速率投影到 head 局部 gyro。旧顶层 `head_yaw_drift_rad_s` 仅在这三个新字段均为 0 时作为常速率别名。
- `ImuRealism.gyro_z_bias_rad_s / gyro_z_bias_ramp_rad_s2 / gyro_z_bias_ramp_delay_s`：raw 局部 z 零偏 `scale*(base+ramp*max(0,t-delay))`，在挂载误差之后、量化之前注入。`carrier_imu` / `chassis_imu` 是可选独立配置；YAML 中继承 `body_imu` 后覆盖，省略时继续共用原 `body_imu` 配置。
- `small_yaw` / `big_yaw` 的 `encoder_zero_drift_rad_s / encoder_zero_drift_ramp_rad_s2 / encoder_zero_drift_ramp_delay_s`：编码角偏移 `scale*(base*t+0.5*ramp*max(0,t-delay)^2)`，只加到反馈，不改物理关节、head 真值或速度反馈。delay 仅延迟 ramp，常速漂移从上电起生效。
- 所有新字段均接受 signed 有限数；速率、加速度、OU sigma 乘 scale，delay 不缩放；负 delay 表示 ramp 在初始化前已开始。时间从 realism 初始化起算，不随物理 reset 清零。全新字段为 0 不增加 RNG 消费；不传 realism/disabled/scale=0 保持原桥路径。

`--log-csv` 保留原字段名/单位，追加 rad 列 `head_yaw_est`、`small_yaw_enc_rel`、`big_yaw_enc`，对应桥缓存 `head_yaw_est_rad`、`small_yaw_enc_rel_rad`、`big_yaw_enc_rad`。三者记录最后成功发送的量化值，丢帧/延迟时保持；第一帧发送前以初始物理传感器坐标初始化。无 realism 时也记录旧模型原有噪声/量化/延迟后的值，所以与物理值接近而非逐位相等：

- head：14-bit 四元数解码并归一化后的世界 yaw，范围 ±π。
- small：ticks 减零位并 wrap 到 ±π 的固件 joint 坐标，约 `0.35 + q_sim + drift`（方向常量为 +1），不能直接和 `small_yaw_rel=q_sim` 相减而漏掉 0.35。
- big：DM 16-bit 解码的原始电机编码坐标（±12.5 rad），约 `0.048638 - q_sim + drift`，包含原零位误差/延迟；不能直接当成 `big_yaw_pos=q_sim`。

`--script PATH` 接受 JSON 事件数组，与显式 `--scenario` 互斥且要求 `--start-mode manual`。按 `data.time` 排序，每 14 ms DR16 帧前消费到期事件，同一时刻保留文件顺序；未指定状态持续。键为必填非负 `t`（s）、`mode`（manual/nav/cruise/cruise_spin/safe）、`vx/vy/yaw/pitch`（[-1,1]）和 `spin/fire`（bool）。mode 调原 `set_mode()`；轴和标志持续重施，启动/重解锁仍走原 DR16 状态机。启动阶段事件照常消费，safe/解锁帧遵从现有固件协议。新增 `rc_spin` / `rc_fire` 遥测列观测 DR16 请求标志，`mode` 仍为 DR16 模式标签而非固件内部模式确认。

```json
[
  {"t": 0, "mode": "manual"},
  {"t": 4, "spin": true},
  {"t": 6, "yaw": -0.8},
  {"t": 8, "yaw": 0.0},
  {"t": 10, "spin": false}
]
```

`configs/fidelity/` 的五份单因素模板将其余可选 realism 扰动设为 0，仍保留旧 `--noise-scale` 噪声。gyro 常值偏置可能在上电标定中扣掉；要观察标定后漂移，使用非零 ramp 且 delay >3 s。head ramp 模板是前 10 s 从 0 增至 0.01 rad/s，10 s 后继续增长，无平台截断。

验证范围限定为编译、配置读取、四次串行短 HIL 与 CSV 数值检查；未单独验证 carrier/chassis ramp、大 Yaw 编码漂移、OU 长期统计、负值/scale 扫描和 head 四元数与 gyro 的数值一致性。量化、旧噪声、丢帧和固件调度会使短 HIL 的闭环表现随运行略变。

本次实际验证：`py_compile` 输出 `COMPILE_OK`；`PYTHONPATH=sim` 配置读取输出 `True 0.01`。四次运行退出码均为 0，CSV 位于 `/tmp/codex_task/e_fidelity/`。

| 运行 | 实测证据（rad，速率另标） |
|---|---|
| default，8 s / 1600 行 | 三项观测均有限；相对对应物理传感器坐标的最大差 head=0.005235、small=0.001712、big=0.000381，包含旧噪声/量化/延迟 |
| encdrift，12 s / 2400 行 | small 编码观测 0.349748→0.362019（Δ+0.012272）；small 物理角约 0→−0.106721；观测−物理−0.35 的尾值=0.118741，首尾增长 0.118993；big 物理角约 0→+0.107390，尾速 +0.008949 rad/s |
| headdrift，12 s / 2400 行 | head 观测 0→+0.022379，物理约 0→−0.099179，尾端差=0.121558；small 物理变化 −0.013003，big 物理变化 −0.086184 |
| timeline，12 s / 2400 行 | mode：2.605 s NAV、2.760 s MANUAL；4.005 s spin=true、6.010 s yaw=−0.8、8.010 s yaw=0、10.010 s spin=false；5.9 s chassis_wz=+4.730154 rad/s，11.9 s 约 −0.000018 rad/s |

编码器场景的闭环补偿使 small 物理角也移动，未出现“物理角基本不动、编码观测增加完整 0.12 rad”的预想；新增观测能区分注入与闭环响应。默认路径通过运行与量级检查，未与修改前版本做逐位数据对照。未增加测试/运行 verify_all、lint/format 或 git commit；未修改并行任务的 `DRIFT_MECHANISM.md`。

## 2026-12-12 追加（仿真保真度校准）

- `ImuRealism.gyro_z_bias_ramp_max_rad_s`（默认 0）：>0 时 raw gyro z 温漂线性增长到该幅度后饱和；
  0 保留旧版无限线性温漂。适用于 carrier/chassis/head 的 `gyro_z_bias_rad_s + ramp` 注入。
- `ImuRealism.gyro_turn_on_bias_scale`（默认 1）：上电随机常偏的保留比例；0 = 认为传感器侧已做上电
  零偏补偿，只保留噪声/慢漂；配置里 `head_imu.gyro_turn_on_bias_scale: 0` 用于现象1校准。
- `run_hil.py --realism-seed N`：覆盖 realism RNG seed（不同 seed 复现验收用）。
- `run_hil.py --pace-steps {1,2,4}`（默认 1）：每几个 1 ms 植物步做一次墙钟对齐；默认逐 1 ms 对齐，
  避免 500/250 Hz 反馈被 4 ms 批量投递造成固件输入突发。
