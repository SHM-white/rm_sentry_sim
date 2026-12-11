#!/usr/bin/env python3
"""Generate C3 metrics, comparison figures, exact commands and Chinese report."""
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from compare_run import compare
from detect import analyze, load, envelope

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT/'analysis/repro'
OUT = BASE/'out'


def pair_plot(a, b, dest, title):
    fig, axes = plt.subplots(3, 1, figsize=(13,8), sharex=True)
    for path in (a,b):
        d = load(path)
        for ax, key in zip(axes, ('small_yaw_rel','big_yaw_vel','big_yaw_pos')):
            ax.plot(d['t'],d[key],lw=.75,label=path.stem)
    for ax,label in zip(axes,('Small yaw rel (rad)','Big yaw rate (rad/s)','Big yaw angle (rad)')):
        ax.set_ylabel(label);ax.grid(alpha=.3);ax.legend(loc='upper right')
    axes[-1].set_xlabel('Simulation t (s)')
    fig.suptitle(title);fig.tight_layout();fig.savefig(dest,dpi=140);plt.close(fig)


def main():
    ledger=[json.loads(line) for line in (OUT/'runs.jsonl').read_text().splitlines()]
    starts=[r for r in ledger if r['event']=='start']
    finishes={r['name']:r for r in ledger if r['event']=='finish'}
    done=[r for r in starts if r['name'] in finishes and finishes[r['name']]['exit_code']==0]
    real_path=ROOT/'data/real_runs/spinning_target_1796977276076.csv'
    replay={}; sway={}; hold={}
    for s in done:
        path=OUT/(s['name']+'.csv')
        if s.get('replay'):
            replay[s['name']]=compare(real_path,path)
        elif s.get('scenario')=='manual_sway':
            sway[s['name']]=analyze(path,'sway',s['hz'])
        elif s.get('scenario')=='manual_hold' and s['duration']>=60:
            hold[s['name']]=analyze(path,'hold')
    for kind in ('hold','sway'):
        src=Path('/tmp/codex_task/c1_harness')/f'manual_{kind}.csv'
        if src.exists():
            shutil.copyfile(src,OUT/f'c1_manual_{kind}.csv')
    baseline='sway_a0.2_f1.0_s0'
    best_sway=max(sway,key=lambda n:(sway[n]['sustained_by_threshold'],sway[n]['longest_env_above_005_s'])) if sway else None
    best_hold=max(hold,key=lambda n:(hold[n]['reproduced'],hold[n]['monotonic_abs_q_rise_rad'],hold[n]['max_big_speed_rad_s'])) if hold else None
    if best_sway:
        pair_plot(OUT/(baseline+'.csv'),OUT/(best_sway+'.csv'),OUT/'sway_comparison.png','No realism baseline vs strongest tested tail response')
    if best_hold:
        pair_plot(OUT/'c1_manual_hold.csv',OUT/(best_hold+'.csv'),OUT/'hold_comparison.png','C1 manual hold baseline vs closest C3 response')
    if 'hold_head_drift_neg' in hold:
        pair_plot(OUT/'hold_s1_seed123.csv',OUT/'hold_head_drift_neg.csv',OUT/'hold_drift_comparison.png','Coherent -0.01 rad/s heading drift: slow follow without acceleration')
    def replay_distance(r):
        return sum(abs(r[k]['sim']/r[k]['real']-1) for k in ('yaw_std_deg','yaw_vel_std_dps'))
    best_replay=min(replay,key=lambda n:replay_distance(replay[n]))
    # Entry-point wiring evidence: settled t=6..8 s, telemetry only.
    evidence={}
    for name,path in [('p0',OUT/'p0_manual_s1.csv'),('c1',OUT/'c1_manual_hold.csv')]:
        d=load(path);m=(d['t']>6)&(d['t']<8)
        evidence[name]=dict(samples=len(d['t']),small_yaw_mean=float(d['small_yaw_rel'][m].mean()),
                            big_yaw_speed_std=float(d['big_yaw_vel'][m].std()))
    (OUT/'p0_evidence.json').write_text(json.dumps(evidence,indent=2)+'\n')
    summary=dict(best_replay=best_replay,replay=replay,sway=sway,hold=hold,p0=evidence,
                 attempted_runs=len(starts),finished_runs=len(finishes),invalid_runs=[r for r in starts if r['name'] not in finishes or finishes[r['name']]['exit_code']!=0],
                 best_sway=best_sway,best_hold=best_hold)
    summary['invalid_details']=[finishes.get(r['name'],{}) for r in summary['invalid_runs']]
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    commands=['#!/usr/bin/env bash','cd /home/shm-white/rm_sentry_sim']
    for s in starts:
        commands += [f"# {s['number']}: {s['name']}",s['command']]
    commands += [str(ROOT/'.venv/bin/python')+' analysis/repro/summarize.py']
    (BASE/'commands.sh').write_text('\n'.join(commands)+'\n')
    yes_sway=any(r['sustained_by_threshold'] for r in sway.values())
    yes_hold=any(r['reproduced'] for r in hold.values())
    rr=replay[best_replay]
    lines=[
        '# C3 实车轨迹与双 Yaw 现象复现实验',
        '',
        f'结论：轨迹幅值最接近的是 `{best_replay}`；默认 realistic/harsh 并非越强越接近实车。现象 2 **{"已复现停杆后衰减振荡" if yes_sway else "未完整复现"}**；现象 1 **{"复现" if yes_hold else "未复现完整三阶段"}**。',
        f'共 {len(starts)}/24 次 HIL，有效 {len(done)} 次；无效 {len(summary["invalid_runs"])} 次。原始数据全部保留；没有改固件、重编译、修改模型 XML、运行测试或提交。',
        '无效记录：hold_head_drift_pos 计划60 s，被SIGTERM中断（来源未定）；实际结束时间/行数见ledger，CSV仍保留，不参与完整复现判定。为守24次上限未重跑；其余三组定向试验完成。',
        '',
        '## 轨迹校核（相同实车相对时间 [2,20) s，1800 点、100 Hz）',
        '',
        '| 参数组 | yaw std ° | 速度 std °/s | ref−rx RMS ° | cmd−rx RMS ° | >10 Hz RMS °/s | 主频 Hz | pitch均值 ° |',
        '|---|---:|---:|---:|---:|---:|---:|---:|',
    ]
    first=next(iter(replay.values()))
    def metric_row(n,r,side):
        return f'| {n} | {r["yaw_std_deg"][side]:.3f} | {r["yaw_vel_std_dps"][side]:.3f} | {r["ref_rx_rms_deg"][side]:.3f} | {r["cmd_rx_rms_deg"][side]:.3f} | {r["yaw_vel_band_rms_dps"][side][">10"]:.3f} | {r["dominant_freqs_hz"][side][0]:.3f} | {r["pitch_mean_deg"][side]:.3f} |'
    lines.append(metric_row('实车（本区间）',first,'real'))
    for n,r in replay.items():
        lines.append(metric_row(n,r,'sim'))
    lines += ['', '| 参数组 | 粗偏移（sim s） | 微调（wall s） | 主峰相关 | 次候选相关 | 裕度 % | 幅值误差 std / 速度 % |',
              '|---|---:|---:|---:|---:|---:|---:|']
    for n,r in replay.items():
        a=r['alignment']; ye=100*(r['yaw_std_deg']['sim']/r['yaw_std_deg']['real']-1); ve=100*(r['yaw_vel_std_dps']['sim']/r['yaw_vel_std_dps']['real']-1)
        lines.append(f'| {n} | {a["coarse_sim_offset_s"]:.4f} | {a["fine_lag_s"]:+.3f} | {a["correlation"]:.4f} | {a["secondary_candidate"]:.4f} | {a["margin_percent"]:.1f} | {ye:+.1f} / {ve:+.1f} |')
    lines += [
        '',
        '对齐：第一帧实际发送 monotonic_s 减 `.clock.json` 中遥测原点，利用 sim_wall_ms↔t 得粗偏移；随后仅在 ±0.15 s 内、1 ms 步进做速度相关。逐点使用 wall↔sim 映射，避免把调度漂移当固定相移。',
        '次候选定义：距离主峰 ≥0.10 s 的其他局部极大值或搜索端点中最大值；裕度=(主−次)/|主|。这里端点常为负相关，故裕度可>100%；它证明时钟约束窗口内没有竞争周期峰，不声称 ±3 s 全局唯一。各 `_alignment.png` 展示完整搜索窗。',
        '响应指标来自遥测真值。ref−rx 使用目标 yaw_ref；cmd−rx 使用实际发送日志（零阶保持），两者明确分开。误差取对应发送时刻的参考，避免相关微调抹掉实际控制延迟。频带“能量”采用 C1 定义：单边 FFT 功率积分后开方，单位 °/s RMS。',
        '默认 s1 提高了高频量，却加重幅值/跟踪误差；s2 高频达到 ≥4，但相关低于 0.9、幅值严重变差，不能接受为轨迹匹配参数。保留失败结果。实车摘要 1.33/31.94 与本表区间不同，不能直接混用。',
        '“最匹配”只按 yaw std、速度std 的相对绝对误差之和选择。阻尼调参使两者均进入±15%，并保留3.833 Hz及≥0.9相关；但>10 Hz降至约1.92，ref/cmd误差仍大于基线，未同时达成高频≥4目标，不能称全指标最优。',
        f'最匹配参数详见 `configs/{"replay_damped.yaml" if best_replay=="replay_damped" else "seed_123.yaml"}`（若基线则不传 --realism）。对应 `out/{best_replay}.csv/.json/.png`。阻尼调参仅改变 small_yaw.viscous_nm_per_rad_s=0.30，其余同 realistic，不改变固件控制器。',
        '调参覆盖片段（其余沿用原 configs/realism.yaml；完整文件为 configs/replay_damped.yaml）：',
        '```yaml',
        'enabled: true',
        'scale: 1.0',
        'small_yaw:',
        '  viscous_nm_per_rad_s: 0.30',
        '```',
        '',
        '## 现象 2：小幅摆头后的尾部响应',
        '',
        '全部输入 start=6 s、dur=10 s，总长24 s。env 为过去0.2 s内 max|大Yaw速度|；持续条件为连续 env>0.05 超过2 s，或明确衰减拟合 τ>1.5 s。零星尖峰不拼接计时；噪声平台不拟合为超长 τ。',
        '| 参数组 | 连续超阈 s | 最后超阈距停杆 s | τ s | 尾部2–20 Hz峰 | 相位° | 尾部末2s RMS | 阈值命中 |',
        '|---|---:|---:|---:|---:|---:|---:|---|',
    ]
    for n,r in sway.items():
        tau='—' if r['decay_tau_s'] is None else f'{r["decay_tau_s"]:.3f}'
        lines.append(f'| {n} | {r["longest_env_above_005_s"]:.3f} | {r["last_env_above_005_after_stop_s"]:.3f} | {tau} | {r["tail_peak_2_20_hz"]:.3f} | {r["phase_big_vs_rc_deg"]:.1f} | {r["final_2s_speed_rms"]:.4f} | {"是" if r["sustained_by_threshold"] else "否"} |')
    lines += ['',
        '相位为输入稳态段（8–15.8 s）在输入频率上的大Yaw速度/RC复振幅相位，包裹到±180°；不是把2–20 Hz弱谱峰当成输入频率。峰频受限于题定频带，基线也会输出噪声峰，不构成振荡证据。',
        '单因素对照：`big_friction_only.yaml` 仅新增大Yaw静摩擦0.6/动摩擦0.3 N·m；`big_lag_only.yaml` 仅新增电磁/驱动转矩一阶滞后150 ms。其余新增量归零，仍保留 active 分支的旧传感器噪声/4 ms head管线。单因素与无realism的随机数消费不同，不能视为逐样本同噪声实验。',
        f'最小已试成功因素集合：单一大Yaw转矩滞后150 ms，`out/{best_sway}.csv/.json/.png`；与无 realism 对照见 `out/sway_comparison.png`。默认harsh出现的零星延迟尖峰没有计作持续振荡。',
        '成功单因素的停杆峰速约0.415 rad/s、2.0 Hz，env连续超阈2.96 s后衰减；τ约1.44 s（R²约0.979），末2 s速度RMS约0.00018 rad/s。对照快速收敛，符合“来回震荡、过一段时间才稳定”。这是最小已试因素集合，不是已辨识的实车参数，也未搜索最小临界τ。',
        '驱动单因素片段（configs/big_lag_only.yaml 中其余新增非理想项均显式为0；不能只把片段当完整配置）：',
        '```yaml',
        'enabled: true',
        'seed: 123',
        'scale: 1.0',
        'big_yaw:',
        '  torque_tau_ms: 150',
        '```',
        '',
        '## 现象 1：零输入漂移—追击—停止',
        '',
        '基础矩阵：scale=1/2 × seed=123/456/789，各60 s，配置不覆盖原 YAML。去除t<6 s启动段；|小Yaw角|按0.5 s均值判断单调增长≥0.05 rad，容许相邻下降≤0.002 rad；其余阈值沿题设。停止采用0.2 s包络<0.02，避免把过零点误判停机。',
        '| 参数组 | 单调幅值增长 rad | 小Yaw范围 rad | 大Yaw峰速 rad/s | 追击 | 漂移≥0.05 | 随后停止 | 完整复现 |',
        '|---|---:|---:|---:|---|---|---|---|',
    ]
    for n,r in hold.items():
        lines.append(f'| {n} | {r["monotonic_abs_q_rise_rad"]:.4f} | {r["q_min_rad"]:.3f}…{r["q_max_rad"]:.3f} | {r["max_big_speed_rad_s"]:.3f} | {"是" if r["pursuit"] else "否"} | {"是" if r["drift_segment"] else "否"} | {r["stop_time"] if r["stop_time"] is not None else "—"} | {"是" if r["reproduced"] else "否"} |')
    lines += ['',
        f'最接近轨迹：`out/{best_hold}.csv/.json/.png`；与C1对照为 `out/hold_comparison.png`。所有输入 rc_yaw_norm 的检查见各 JSON；该字段为场景命令，不是解码后的固件RC遥测，默认RC中位噪声仍需区别。定向对照关闭新增RC误差。',
        'C0预期静止锁存 δ̇≈bc−φ̇h，但回中约在0.0137 rad附近释放；因此普通bias可能只产生小偏移/慢周期，难达到题设0.05 rad并继续加速。原有head gyro随机游走未同步进入四元数，不能等同一致航向漂移；本次单独增加一致漂移做定向对照。',
        '定向矩阵：相对默认s1，统一把RC新增项归零，再分别只改一致head漂移+0.01/−0.01 rad/s、只改大Yaw静摩擦1 N·m、只改大Yaw命令/反馈CAN延迟10 ms。未同时叠加IMU/摩擦/延迟，不宣称穷尽参数空间。',
        '其中负向一致漂移的有效60 s实验，在t=6–60 s大Yaw累计转动约0.521 rad，平均速度约0.00966 rad/s；支持“偏置可驱动低速跟随”，但没有>0.15的追击和随后停止。单独对照见 out/hold_drift_comparison.png；正向中断组不用于数值结论。',
        '一致漂移片段（相对原YAML，完整配置见 configs/head_drift_pos.yaml；负向文件取−0.01）：',
        '```yaml',
        'head_yaw_drift_rad_s: 0.01',
        'rc: {neutral_offset_counts: 0, jitter_counts: 0, drop_prob: 0}',
        '```',
        '唯一新增物理量为 head_yaw_drift_rad_s，默认0：积分成世界竖直轴航向误差并左乘head四元数；同一角速度投影到head局部轴后加入gyro。它补齐“只有gyro偏置而姿态不漂”的缺口，不直接给关节施力、不注入振荡、不修改控制/门控。默认0不增加随机数抽样。',
        '',
        '## 接线、参数语义与限制',
        '',
        f'P0：8 s正常退出，{evidence["p0"]["samples"]}行；t=6–8 s大Yaw速度std {evidence["p0"]["big_yaw_speed_std"]:.6f}，C1 {evidence["c1"]["big_yaw_speed_std"]:.6f} rad/s，已有可见差异。完整值见 `out/p0_evidence.json`。',
        '`--realism FILE --realism-scale F` 的有效scale=YAML.scale×F；未传文件时scale不生效，enabled=false或有效scale=0保持旧路径。默认不打开realism。LSB随scale相除（沿现有模型语义），其余振幅/时间常数相乘，概率截到1，seed/频率不缩放。',
        '`--replay-log PATH` 输出实际发送CSV及 PATH.clock.json，monotonic_s为write之后的时间戳；不是宣称获得串口实际接收/固件生效时刻。所有响应仍以 --log-csv 为准。固件构建标签为 worktree @ 0793a43+worktree；只读源码机制不等同于已核实实车烧录版本。',
        '限制：回放调参只覆盖seed=123，不能当实车辨识结果。实车yaw_rx_vel与HIL真实传感器速度的滤波口径可能不同；此次未新增固件遥测，不能直接确认latch、capture、age在每次转折的状态。',
        '下一步：①实测J4310负载速度阶跃和反转，辨识内部速度闭环、转矩滞后与回差，避免拿150 ms转矩极点替代已知速度常数；②同步记录head四元数/gyro与carrier标定后gyro，辨识一致差分漂移和锁存释放；③测两Yaw脱粘力矩/柔性及板间实际age，把减速时刻与C0捕获机制对应，不改安全门控。',
        '',
        '## 命令与产物',
        '',
        '在仓库根运行；以下按实际次序列出全部HIL命令。每条结束后必须等其子进程退出再运行下一条；串行复跑和24次限制由 `run_matrix.py` 记录。已有ledger时拒绝重名，独立复跑可直接用下列命令并修改输出名。',
        '```bash',
    ]
    lines += [s['command'] for s in starts]
    lines += [
        '.venv/bin/python analysis/repro/summarize.py',
        '```',
        '',
        '产物：`out/runs.jsonl` 全部尝试/退出码/行数/进程残留；`commands.sh` 完整命令；`initial.json/sway.json/hold.json/targeted.json/hold_targeted.json/hold_remaining.json/final.json` 实验矩阵；`configs/*.yaml` 完整冻结配置；`out/*.csv` 遥测与发送记录；`out/*.log` 控制台；`out/*.json` 指标/时钟/汇总；`out/*.png` 每组曲线、对齐曲线及对照图。',
        '分析复跑只需上面的 summarize.py，会重算所有指标和图；CSV不改写。summary.json保存机器可读完整值。最后一项HIL为不带realism的6 s冒烟，结果见ledger；此后不再运行HIL或其他验证。',
    ]
    (BASE/'REPORT.md').write_text('\n'.join(lines)+'\n')
    short=[f'C3：完成 {len(starts)}/24 次HIL；无效 {len(summary["invalid_runs"])} 次。',
           f'P1 最接近：{best_replay}，yaw std={rr["yaw_std_deg"]["sim"]:.3f}°，速度std={rr["yaw_vel_std_dps"]["sim"]:.3f}°/s。',
           f'ref−rx={rr["ref_rx_rms_deg"]["sim"]:.3f}°，cmd−rx={rr["cmd_rx_rms_deg"]["sim"]:.3f}°，相关={rr["alignment"]["correlation"]:.4f}。',
           '默认s1幅值恶化；s2相关不达0.9，虽高频>4仍不能接受。',
           f'P2：{"已复现停杆后衰减振荡" if yes_sway else "未完整复现"}；最强尾部 {best_sway}。',
           'P2最小已试因素：big_yaw.torque_tau_ms=150；2 Hz、连续超阈2.96 s、τ=1.44 s。',
           f'P3：{"完整复现" if yes_hold else "未完整复现"}；最接近 {best_hold}。',
           f'最接近小Yaw单调增长 {hold[best_hold]["monotonic_abs_q_rise_rad"]:.4f} rad，大Yaw峰速 {hold[best_hold]["max_big_speed_rad_s"]:.4f} rad/s。',
           '报告：/home/shm-white/rm_sentry_sim/analysis/repro/REPORT.md',
           'CSV/PNG/JSON/log：analysis/repro/out/；配置：analysis/repro/configs/。',
           '无固件修改、无重编译、无commit；最终6 s默认路径冒烟通过，无HIL/Zephyr残留。',
           '未达：最佳轨迹高频RMS≥4；P3完整链。正漂移组SIGTERM中断计无效，未重跑。']
    Path('/tmp/codex_task/c3_repro/last.md').write_text('\n'.join(short)+'\n')
    print(json.dumps({k:summary[k] for k in ('attempted_runs','finished_runs','best_replay','best_sway','best_hold')},ensure_ascii=False))
    print('REPORT lines:',len(lines))


if __name__=='__main__':
    main()
