# 实车运行数据

`spinning_target_1796977276076.csv`

- 来源：实车运行时上位机（TinyMPC 自瞄）录制，2026-12-11 提供，100 Hz / 3000 行 / 30 s。
- 场景：`TX FOLLOW: tracking spinning target`，4 装甲目标自旋 6 rad/s，距离 3.5 m，
  半径 0.26/0.2 m，dz 0.06 m，弹速 15 m/s。
- 关键列：`t_s`、`yaw_ref_deg`（目标参考）、`yaw_mpc_*`（上位机发给 MCU 的指令）、
  `yaw_rx_*`（云台回传响应）、`pitch_*` 同理；详细列见表头。
- 用途：`analysis/repro/visual_repro.py replay` 通过 AB 协议原样回放 `yaw_mpc/pitch_mpc`，
  与仿真响应对比；参考指标见 `analysis/repro/REPORT.md`。
- 说明：实车固件烧录版本未核实；本仓库 HIL 使用 `build_fw/firmware_meta.json` 记录的构建
  （worktree @ 0793a43+worktree）。对比的是轨迹/响应特征，不是逐采样复现。
