# 现象 2 复现结果（正弦小陀螺满速反向抖，2026-12-11，同一固件 031b740+worktree）

**结论：用当前 7 个单因素/组合 realism 参数没有复现实车"满速反向时大 Yaw 可见多次抖动"。
仿真在满速窗口本来就有约 0.027 rad/s 的 5–50 Hz 高频底噪（大 Yaw 反向 6 rad/s 旋转引起），
各因素只把这个底噪改到 0.028–0.060 rad/s；大 Yaw 角度高频幅度仅 0.001–0.002 rad（约 0.06–0.11°），
达不到"肉眼可见摇头"的量级。附完整数据，作为下一轮定向建模的基线。**

## 实验设置（同一固件，未改控制参数）

- `--script` 时间线：t=6 s 右拨杆下开小陀螺（0.4 Hz sin² 调制，2.4–6.0 rad/s）；
  峰值窗口中心 7.25/9.75/12.25/14.75 s，在峰窗口把 yaw 摇杆 0.3 s 斜坡到 **−0.8**（反向）、
  0.4 s 保持、0.3 s 回零；对照为满速不打杆（`spin_baseline_no_stick`）与低谷窗口反向。
- 7 组 run：baseline / max_reverse / tau80 / fbdelay5 / backlash / wheelslip / combined（各 30 s）。
- 指标：峰值窗口与低谷窗口的 5–50 Hz 带通 RMS、burst 数（>3×慢窗 std）、大 Yaw 角度 HF 幅度。

## 结果（`analysis/fidelity/out/spin_*.json`，analyze_spin.py 汇总）

| run | 峰值窗 big_yaw_vel HF RMS (rad/s) | 低谷窗 | 比值 | 峰值窗 big_yaw_pos HF RMS (rad) | bursts peak/slow |
|---|---:|---:|---:|---:|---:|
| baseline_no_stick | 0.0258 | 0.0061 | 4.3 | 0.0011 | — |
| max_reverse | 0.0295 | 0.0062 | 4.7 | 0.0016 | 15/4 |
| tau80 | 0.0287 | 0.0051 | 5.6 | 0.0016 | 33/1 |
| fbdelay5 | 0.0307 | 0.0118 | 2.6 | 0.0017 | 0/1 |
| backlash | 0.0299 | 0.0061 | 4.9 | 0.0016 | 25/2 |
| **wheelslip** | **0.0602** | 0.0057 | 10.5 | **0.0019** | 9/3 |
| combined | 0.0320 | 0.0065 | 4.9 | 0.0019 | 18/0 |

- 满速时底盘 `chassis_wz` 峰值 6.70 rad/s（已到 6 rad/s 目标），不是转速没起来。
- wheelslip（`wheel_friction_scale=0.25, rolling_resistance=0.5`）把峰值窗 HF 速度 RMS 提高约 2.3×、
  比值 10.5×，但大 Yaw 角度 HF 仅 +0.0008 rad；仍不足以解释"抖挺多下"。
- `fbdelay5` 反而把低谷窗 HF 抬高、峰值窗 burst 归零（时间线/相位错位），不是复现。

## 下一步建议（需要实车视频/数据定标）

1. **先量化实车**：满速反向时大 Yaw 抖动的角度峰峰值（肉眼估计/视频逐帧）、频率（数一下每秒几下）、
   持续多久、是否与 0.4 Hz 调制同相；这决定阈值与目标量级（当前仿真的 HF 只有 0.1° 级）。
2. 在仿真里补这些**高转速特有**的物理量（按优先级）：
   - 底盘小陀螺 6 rad/s 下轮胎滑移/转向轴柔性与回差引起的 `chassis_wz` 纹波（当前 wheelslip 只做了
    摩擦系数缩放，没有周期性滑移/几何误差）；
   - 大 Yaw 反向相对转速 ~6 rad/s 时齿轮/轴承摩擦-回差与驱动电流饱和（可加转速相关 Coulomb/粘滞）；
   - 500 Hz 反馈 + 2 ms CAN 在高速下的相位/丢帧非对称（当前固定延迟/抖动可能不够）；
   - 大 Yaw 电机速度环在高速反向时的量化/滤波（12-bit 速度、驱动内部滤波）。
3. 拿到实车抖动频率后，优先找**同频**的机械/控制源（例如轮胎每转 N 次的几何误差、舵向伺服极限环），
   不要继续盲扫 single-factor。

## 复跑命令

```bash
cd ~/rm_sentry_sim
.venv/bin/python analysis/fidelity/gen_spin_timeline.py            # 生成 4 份时间线
.venv/bin/python analysis/fidelity/run_spin_plan.py analysis/fidelity/out/spin_plan_subset.json
.venv/bin/python analysis/fidelity/analyze_spin.py --glob 'analysis/fidelity/out/spin_*.csv'
```
