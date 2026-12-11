# 现象 1 复现结论：大 Yaw 方向/编码器符号接反才是"越转越快"的触发条件

日期：2026-12-11 · 执行：codex C3 + 规划者补充实验
相关：`analysis/firmware_notes.md`、`analysis/repro/REPORT.md`

## 结论

1. **只加"现实噪声/摩擦/延迟/量化"复现不出"大 Yaw 越转越快"。**
   C3 的 6 组基础 60 s + 3 组定向 60 s 里（realism scale 1/2、3 个 seed、大 Yaw 静摩擦 1 N·m、
   CAN 延迟 10 ms、一致 head 漂移 ±0.01 rad/s），无指令下小 Yaw 单调偏移最大 0.031 rad，
   大 Yaw 峰速最大 0.069 rad/s，没有追击加速，也没有随后停止。规划者补充的 90 s 定向实验
   （150 ms 大 Yaw 转矩滞后；150 ms 滞后+0.01 rad/s 一致漂移；1 N·m 静摩擦+0.01 rad/s 漂移）
   也只得到**恒速**慢跟随（约 0.010 rad/s），没有加速。
2. **把大 Yaw 的执行+编码器方向符号翻反后，仿真一次就跑出了现象 1 的完整"漂移→失控自转"特征。**
   手动档、RC 恒零、无任何指令：
   - t=0–26.2 s：小 Yaw 缓慢漂移（`small_yaw_rel` 到 +0.013 rad），大 Yaw 基本不动；
   - t≈26.2 s：进入正反馈，约 1 s 内大 Yaw 从 0 加速到 **−7.6 rad/s** 并饱和；
   - 小 Yaw 同时被推到软限位 **+0.889 rad**（固件关节坐标 ≈1.239 rad，正好是可执行上限）；
   - 70 s 内未自行停止（实车"最后自己停"还需另一条件，见下）。
   证据：`out/hold_flip_bigyaw.csv`、`out/bug1_sign_flip.png`、`sign_flip_probe.py`。
3. 结合 `analysis/firmware_notes.md` 的符号推导：正常符号下回中是负反馈
   （δ↑→center_rate→大 Yaw 转→头部世界角变化→小 Yaw 反向补偿→δ↓）；一旦大 Yaw 实际方向
   与标定相反，δ 的变化方向也反过来，回中变成正反馈，闭环增益 >1，只能靠饱和/限位/超时收敛。
   这解释了为什么"用手定住小 Yaw 能暂时阻止"（切断 δ 的积累）以及"越转越快"（正反馈）。

## 复现命令（无头、直接跑完整场景，非冒烟）

```bash
cd /home/shm-white/rm_sentry_sim
# 探针把 hw_bridge.BIG_YAW_DIR 从 -1 翻成 +1，模拟"实际电机/编码器方向与固件标定相反"
.venv/bin/python analysis/repro/sign_flip_probe.py --headless --no-panel --no-tty-keys \
  --duration 70 --start-mode manual --scenario manual_hold \
  --log-csv analysis/repro/out/hold_flip_bigyaw.csv
```

探针只改仿真桥里的方向符号，不改固件、不改模型 XML；不传该探针时行为与旧仿真一致。

## 对实车的直接建议（按优先级）

1. **低速方向自检**（最可能根因）：
   - 手动档下发一个很小的正世界速率（例如小杆推到约 0.05 rad/s），观察大 Yaw 实际转向、
     编码器/速度反馈符号、头部世界角变化方向；三者必须同号。
   - 交叉核对固件当前生效标定：`include/robotics/vehicle/calibration.hpp` 的
     `big_yaw`（ID2/master0x12/dir +1）与 `reference_big_yaw`（ID6/master0x11/dir −1），
     以及 `motion_profile.hpp` 的 `big_yaw_native_velocity_profile_confirmed`/backend 选择；
     确认实车电机 ID、安装方向、编码器零位与编译进固件的那一组一致。
   - 同样的符号自检也做一遍小 Yaw 方向、头部 DM-IMU yaw 方向、载体 BMI088 z 轴方向。
2. **确认"最后自己停"的机制**：实车复现时记录 `capture_count/reason`、`zero_generation`、
   follower 的 heading error/限幅、大 Yaw drive status、小 Yaw 限位/制动包络状态；
   仿真里方向翻反后是饱和持续，说明实车的停止来自另一路（超时/失能/限位/手动打断），
   需要日志区分而不是继续加噪声。
3. 如果符号确认无误，再按 `REPORT.md` 下一步做 J4310 负载速度阶跃/反转辨识、head 与 carrier
   一致漂移辨识。

## 产物

- `out/hold_flip_bigyaw.csv`：70 s、200 Hz 遥测
- `out/bug1_sign_flip.png`：四联图（小 Yaw、大 Yaw 速度、大 Yaw 角度、头部世界角）
- `sign_flip_probe.py`：方向翻反探针（只改仿真常量 `BIG_YAW_DIR`）
- 噪声/摩擦/延迟复现失败的全部数据：`out/runs.jsonl`、`out/hold_*.json/.png`
