# G-prep 交付报告

1. 新增文件：`analysis/fidelity/gen_spin_timeline.py`、`analyze_spin.py`、`spin_plan.json`、`SPIN_PREP.md`（67 行）、本报告；`out/spin_timelines/` 下 baseline_no_stick / max_reverse / slow_reverse / max_reverse_half 共 4 份 JSON；`configs/fidelity/` 下 spin_tau10 / tau30 / tau80 / fbdelay3 / fbdelay5 / backlash / velquant / wheelslip / syfriction / combined 共 10 份 YAML（均带 spin_ 前缀）。
2. 峰值脉冲中心 7.25 / 9.75 / 12.25 / 14.75 s，低谷对照 8.5 / 11 / 13.5 s；每次 0.3 s 斜坡到 −0.8、保持 0.4 s、0.3 s 回零，斜坡每 30 ms 一步；half 版幅值 −0.4。
3. 分析指标：请求时钟峰/谷各 ±0.25 s，三信号局部去趋势后作 Hann FFT，积分 5–50 Hz 得 RMS；输出去趋势峰峰值、带通峰峰值/过零次数每秒、速度 ≥5 Hz 高通阈值事件数（默认 3×低谷 std，间隔 >50 ms）、峰谷比、实测底盘速率及打杆时段。支持批量 JSON/四联 PNG；完整窗口聚合，另列有打杆窗口统计。
4. 矩阵：2 次无 realism 对照 + 9 次独立机制 + combined 的满速反向/慢速反向/无打杆各 1 次，共 14 run；30 s × 14 = 420 s（7 分钟）仿真时间，启动退出开销另计。每行含完整命令及独立 CSV 路径；half 版未列入矩阵。
5. 未验证：未运行任何 HIL 或固件进程，闭环抖动、约 6 rad/s 满速达成、峰值相位、分析器数值/绘图输出及阈值效果均待后续实际 CSV 验证。未新增测试、lint/format、重编或 commit。全部请求字段存在，无替换；wheel_friction_scale=0.25 实为每轮摩擦系数 ±25% 随机偏差。

自检：`.venv/bin/python -m py_compile` 两个脚本通过，`analyze_spin.py --help` 正常，时间线文件 4 个（`json.load` 全部通过），配置文件 10 个，计划 JSON 为 14 run / 420 s。
