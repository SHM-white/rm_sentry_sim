# 复现分支与触发条件（start.sh 工作流，2026-12-11 更新）

目标：**切 git 分支 → `./start.sh` → 选 Manual → 自己操作/观察**，不需要记参数。
每个复现分支相对基线分支只改 `sim/run_hil.py` 里 `BRANCH_PRESET` 一行。

> 固件已对齐并重编到 `skywalker_code` 当前 worktree（`031b740+worktree`），
> `build_fw/firmware_meta.json` 与 HEAD 一致，`./start.sh` 不会再自动重编（除非 skywalker_code 又有新提交）。
> 所有复现使用同一套固件，只改仿真传感器/输入。

## 分支一览（更新后）

| 分支 | base | 预设 | 复现内容 | start.sh 后怎么操作 |
|---|---|---|---|---|
| `feature/firmware-fidelity` | - | off | 基线：回放/realism/零漂/时间线/可视化工具 | 选 Manual 正常开 |
| `sim-repro-bug1` | fidelity | `bug1` | **现象1（新机理）**：carrier BMI088 gyro z 缓慢零偏 → 小 Yaw 左漂 → 大 Yaw 附加速度随偏角增大、加速后自己停再重复 | 选 Manual，**别碰摇杆**，静置约 40–60 s |
| `sim-repro-bug2` | fidelity | `bug2` | 现象2：右摇杆小幅摆头后大 Yaw 约 2 Hz 尾部振荡 | 选 Manual，面板 `J/L` 约 1 Hz 来回摆 5–10 s 后松手 |
| `sim-repro-replay` | fidelity | `replay` | 实车 MPC 轨迹回放（3.833 Hz 锯齿） | 直接启动，自动 Nav + 回放，只看 |
| `main` | - | - | 原始仓库 | 正常使用 |

`sim-repro-bug1` 的旧版本（大 Yaw 方向翻反）已废弃并在本次更新中重建；
`sim-repro-bug2` / `sim-repro-replay` 也一并基于新基线重建（内容不变，兼容新的 drift/script 代码）。

切换到某个场景：

```bash
cd ~/rm_sentry_sim
git checkout sim-repro-bug1 && ./start.sh
```

launcher 里选 **HIL 双板实固件**、模型 `sentry_lite.xml`、**Manual**；TinyMPC 不用勾（预设会自动关）。

-------------------------------------------------------------------------------

## 现象 1 的触发条件（2026-12-11 复现成功，同一固件）

| 条件 | 必需？ | 说明 |
|---|---|---|
| **carrier BMI088 raw gyro z 的上电后缓慢零偏漂移** | **必需（触发）** | 预设加载 `configs/fidelity/bug1_carrier_bias.yaml`：`gyro_z_bias_ramp_rad_s2=3.571e-4`、ramp_delay=4 s（≈0.02 rad/s @60 s）。这是等效"温漂"参数，不是实车实测值；**不是**大 Yaw 方向反接 |
| 手动档 + RC 零输入（或右摇杆摆动） | 必需 | 右摇杆**可以正常控**小 Yaw 摆头，bug 速度叠加在指令速度上 |
| 静置约 40 s 后进入加速段 | 现象 | 90 s 内：6–42 s δ 0.005→0.016、大 Yaw≈0；42–66 s δ→0.41、大 Yaw 世界速度 0.1→2.0 rad/s；66–78 s 减速归零；78–90 s 重复 |
| 大 Yaw 速度关系 | 现象 | `V ≈ 摇杆指令 + f(δ)`，`f≈2.2–2.5·δ`（corr 0.98），与 allocator center_kp=2/7 一致 |

三条模式（同一配置）：
- **manual**：δ 左漂、大 Yaw 同向左转、速度随 δ 增大、加速后停再重复；右摇杆 0.5 Hz 分量 0.428 rad/s 叠加；
- **nav（自动不开巡航）**：δ 以 0.0017 rad/s 左漂，大 Yaw 世界速度 ≈ −0.002 rad/s（基本不转）；
- **cruise（自动巡航）**：无注入巡航基线 V=0.60 rad/s；注入后 40–60 s V=0.83 rad/s（0.6+bug 项）。

**单独注入（都复现不出该规律）**：head DM-IMU yaw 估计漂移（δ 有界 0.013–0.015）、
小 Yaw 编码器零漂（物理 δ 向**右**）、chassis BMI088 零偏（≈0）、大 Yaw 方向翻反（右摇杆失控，已删）。

详细数据/机理/复跑命令：[analysis/fidelity/BUG1_REPRO.md](../fidelity/BUG1_REPRO.md)、
机理分析 [DRIFT_MECHANISM.md](../fidelity/DRIFT_MECHANISM.md)。

## 现象 2 的触发条件（2026-12-11，原地小摆头版）

| 条件 | 必需？ | 说明 |
|---|---|---|
| 大 Yaw 转矩一阶滞后 150 ms | 必需（最小已试组合） | 预设加载 `analysis/repro/configs/big_lag_only.yaml`；等效参数不是实车辨识值 |
| 手动档 + 右摇杆约 1 Hz 来回摆后松手 | 必需激励 | 停手后约 2 Hz 尾部，env>0.05 rad/s 持续约 1–2 s（随摆幅） |
| 加大滞后 ≥172 ms | 注意 | 会变成不衰减极限环，不是"过一会稳定"，所以预设保持 150 ms |

## 正弦小陀螺满速反向抖（现象 2 的新问题）：**尚未复现**

已跑 7 组单因素/组合（baseline / max_reverse / tau80 / fbdelay5 / backlash / wheelslip / combined），
满速窗口本来有约 0.027 rad/s 的 5–50 Hz 底噪，各因素只到 0.028–0.060 rad/s，大 Yaw 角度 HF 仅
0.001–0.002 rad（0.1° 级），达不到实车"肉眼可见抖"。详见
[SPIN_JITTER.md](../fidelity/SPIN_JITTER.md)。**没有为它建复现分支**；下一步需要实车视频/数据定标
（抖幅、频率、是否与 0.4 Hz 调制同相），再补高转速特有的物理量（轮胎滑移纹波/转向柔性、转速相关摩擦、
高速 CAN/速度环量化等）。

## 实车录制

需要你按 [CAPTURE_CHECKLIST.md](../fidelity/CAPTURE_CHECKLIST.md) 录：
手动 bug（静置 + 摇杆叠加）、auto 不巡航、巡航、小陀螺满速反向抖；
画面同时带遥控器与机器人，标注固件版本/上电时长/温度。拿到视频/日志后用于标定
carrier 零偏量级/斜率、bug 速度 vs δ 的斜率、抖动频率与幅值。

## 备注

- 只改仿真侧：`sim/`、`configs/`、`analysis/`；固件仓库、MuJoCo 模型 XML 未改。
- 不传 `--realism` 时行为与旧版一致；复现分支的预设会自动加载对应配置并强制正确模式。
