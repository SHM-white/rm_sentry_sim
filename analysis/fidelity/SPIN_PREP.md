# G-prep：正弦小陀螺满速反向抖实验

本任务只准备工具；未运行 HIL、未启动固件、未改固件或重编。
以下命令均从仓库根执行。矩阵留给规划者，在现有实验结束、端口释放后串行运行。

## 生成时间线
```bash
.venv/bin/python analysis/fidelity/gen_spin_timeline.py
# 可选：--out-dir analysis/fidelity/out/spin_timelines
```
生成 baseline_no_stick / max_reverse / slow_reverse / max_reverse_half 共 4 份 JSON。
均 t=0 manual、t=6 spin=true，运行时长由 --duration 30 保证；spin 持续到结束。
正 spin 配负 yaw；max_reverse=-0.8，half=-0.4；平移、pitch、fire 归零。
峰值脉冲中心：7.25 / 9.75 / 12.25 / 14.75 s。
低谷脉冲中心：8.5 / 11 / 13.5 s。
每个脉冲 [中心−0.5, 中心+0.5] s：0.3 s 上坡、0.4 s 保持、0.3 s 回零。
斜坡 10 步，每步 30 ms；DR16 每 14 ms 消费，实际触发以 CSV 为准。

## 运行矩阵（本任务不执行）
spin_plan.json 是 14 行数组：2 次无 realism 对照 + 9 次独立机制 + 3 次 combined。
全部 30 s，总计 420 s 仿真时间；另加启动/退出开销。half 时间线不占矩阵次数。
每行含 name/config/duration/mode/script/log_csv/cwd/command_argv/command。
两项对照 config=null，命令省略 --realism；所有行使用相同 --noise-scale 1。
不要直接交给 run_bug1_experiments.py：其 run() 对 config 无条件追加 --realism。
规划者应采用每行完整 command_argv；该矩阵未绑定旧任务的 ledger 或分析逻辑。
单次命令模板（独立 CSV、manual、禁止面板与终端干预）：
```bash
.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --start-mode manual --duration 30 --script analysis/fidelity/out/spin_timelines/max_reverse.json --noise-scale 1 --realism configs/fidelity/spin_tau30.yaml --realism-scale 1 --log-csv analysis/fidelity/out/spin_tau30_max_reverse.csv
```
规划者确认端口空闲后，可按如下方式串行执行；再次执行前先保存已有同名日志：
```python
import json, subprocess
from pathlib import Path
for run in json.loads(Path("analysis/fidelity/spin_plan.json").read_text()):
    print(run["command"], flush=True)
    subprocess.run(run["command_argv"], cwd=run["cwd"], check=True)
```

## 离线分析
```bash
.venv/bin/python analysis/fidelity/analyze_spin.py --csv analysis/fidelity/out/spin_max_reverse.csv --spin-start 6 --json analysis/fidelity/out/spin_max_reverse.json --png analysis/fidelity/out/spin_max_reverse.png
.venv/bin/python analysis/fidelity/analyze_spin.py --glob 'analysis/fidelity/out/spin_*.csv'
# 也支持 --csv a.csv --csv b.csv；批量逐个生成同名 JSON/PNG；--log-csv 是 --csv 别名。
```
优先取 rc_spin 首次 true 时间，仅分析第一个连续 spin 请求；缺失或全 false 时回退 --spin-start。
以请求时钟划分峰 1.25+2.5k、谷 2.5k，各 ±0.25 s；截断窗口保留但不参与聚合。
big_yaw_vel / big_yaw_pos / head_yaw_rate 各自局部线性去趋势，Hann FFT 积分 5–50 Hz。
RMS 按 Hann 功率归一，聚合按样本数平均能量；位置单位 rad，两个速率单位 rad/s。
p2p 是去趋势原信号峰峰值；另存带通信号峰峰值和过零次数/s（并非振荡周期数/s）。
0.5 s 窗口频率分辨率约 2 Hz；只积分落入 5–50 Hz 的频点，采样率须 ≥100 Hz。
burst 用整段速度 ≥5 Hz FFT 高通（两端反射 1 s），超阈值连续段的绝对峰为候选事件。
相邻计数事件须相隔 >50 ms；默认阈值 max(3×完整低谷窗口高通 std, 1e-12) rad/s。
--threshold 可固定跨场景阈值；JSON 保存每个窗口、burst 时刻/计数、峰谷比及底盘速率。
summary 汇总完整窗口；stick_active_summary 只汇总有非零 yaw 的完整窗口，避免无输入段稀释。
打印一行 name/peak_hf/slow_hf/ratio/bursts，另打印底盘峰值/均值和 yaw 脉冲触发时段。
PNG 四联图显示速度、高通抖动、位置、底盘角速率；橙色为目标峰窗口，绿线为打杆起点。

## 判据与模型边界
候选现象：峰窗速度 5–50 Hz RMS ≥低谷 2 倍，峰窗 ≥2 次 burst，位置亦有可见重复抖动。
结合 combined 的 max_reverse / slow_reverse / baseline_no_stick 三行，确认满速反向明显、慢速更轻。
慢速反向行应查看低谷打杆窗口；可比两行 stick_active_summary 并固定 --threshold，避免阈值随噪声变化。
无打杆是否抖尚未知，baseline 只作观测；不要预设结论或将所有反向瞬态等同于故障抖动。
固件加速限幅为 4 rad/s²，物理峰值可能滞后目标曲线；先核对实测 chassis_wz 是否接近 +6 rad/s。
所有请求字段均存在，无字段替换。wheel_friction_scale=0.25 是每轮摩擦随机偏差 ±25%，不是摩擦乘 0.25。
backlash_rad 为半间隙；backlash / wheelslip / syfriction 是按要求打包的单机制，combined 为多因素探索。
其余可选 realism 扰动显式归零；cogging_cycles_per_rev=12 在 cogging_frac=0 时不生效。
未验证闭环响应、5–50 Hz 判别能力、满速相位吻合或阈值适用性；需后续实际 CSV 再判断。
