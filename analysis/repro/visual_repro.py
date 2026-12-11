#!/usr/bin/env python3
"""可视化复现入口：开 MuJoCo 3D 窗口，手动看两个实车现象和实车 MPC 轨迹。

用法（在仓库根目录）：
  .venv/bin/python analysis/repro/visual_repro.py bug1     # 现象1：大 Yaw 方向符号翻反 → 26 s 后自转失控
  .venv/bin/python analysis/repro/visual_repro.py bug2     # 现象2：右摇杆 1 Hz 摆头 → 停杆后 2 Hz 尾部振荡
  .venv/bin/python analysis/repro/visual_repro.py replay   # 实车上位机指令回放 → 与实车 3.833 Hz 轨迹对比
  .venv/bin/python analysis/repro/visual_repro.py bug1 --headless   # 不开窗口，跑完自动出图/CSV

默认时长：bug1=70 s，bug2=24 s，replay=34 s。窗口内可按 P 暂停、R 复位、X 停止所有手动运动
（run_hil 的零冲突快捷键见 README）。程序退出后自动调用分析脚本，在
analysis/repro/out/visual_<case>.png 生成曲线；replay 还会生成 .json 指标。
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / "sim"
OUT = ROOT / "analysis" / "repro" / "out"
REAL_CSV = ROOT / "data" / "real_runs" / "spinning_target_1796977276076.csv"
BUG2_CONFIG = ROOT / "analysis" / "repro" / "configs" / "big_lag_only.yaml"
REPLAY_CONFIG = ROOT / "analysis" / "repro" / "configs" / "replay_damped.yaml"

DEFAULT_DURATION = {"bug1": 70.0, "bug2": 24.0, "replay": 34.0}

BANNERS = {
    "bug1": (
        "现象 1：手动档 + RC 恒零 + 大 Yaw 方向/编码器符号翻反（模拟实车安装方向与固件标定相反）。\n"
        "预期时间线：0-26 s 机器人基本不动、小 Yaw 缓慢漂移；约 26.2 s 后大 Yaw 突然加速到约 -7.6 rad/s，\n"
        "小 Yaw 被顶到约 +0.89 rad 限位。这是正反馈失控，不是噪声。"
    ),
    "bug2": (
        "现象 2：手动档 + 右摇杆 0.2 幅值 1 Hz 正弦摆头 10 s，大 Yaw 只打开 150 ms 转矩一阶滞后\n"
        "（analysis/repro/configs/big_lag_only.yaml，等效参数不是实车辨识值）。\n"
        "预期：6-16 s 跟随摆头；16 s 停杆后大 Yaw 以约 2 Hz 继续来回振荡约 3 s 才停。\n"
        "窗口里看大 Yaw 总成，或看终端每 2 s 的 by=(角度, 速度) 打印。"
    ),
    "replay": (
        "实车 MPC 指令回放：把 data/real_runs/spinning_target_1796977276076.csv 的 yaw_mpc/pitch_mpc\n"
        "按 100 Hz 原样发给云台，并用 replay_damped.yaml（realism + 小 Yaw 粘滞 0.30）跑 HIL。\n"
        "预期：云台 Yaw 按 3.833 Hz 锯齿跟踪（约 ±3.5°），退出后 visual_replay.png 给出与实车的叠图。"
    ),
}


def _run(cmd: list[str]) -> int:
    print(f"[visual_repro] $ {' '.join(cmd)}", flush=True)
    return subprocess.call(cmd, cwd=str(ROOT))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("case", choices=("bug1", "bug2", "replay"))
    parser.add_argument("--headless", action="store_true", help="不开 MuJoCo 窗口（仍会跑完整仿真并出图）")
    parser.add_argument("--duration", type=float, default=None, help="覆盖默认仿真时长（s）")
    args = parser.parse_args()

    os.chdir(ROOT)
    OUT.mkdir(parents=True, exist_ok=True)
    duration = float(args.duration) if args.duration is not None else DEFAULT_DURATION[args.case]
    csv_path = OUT / f"visual_{args.case}.csv"
    replay_log = Path(str(csv_path) + ".replay.csv")

    # 现象 1 的复现需要在 import run_hil 之前翻转仿真桥的方向常量。
    if args.case == "bug1":
        sys.path.insert(0, str(SIM))
        import hw_bridge  # noqa: E402

        hw_bridge.BIG_YAW_DIR = 1.0  # 实际电机/编码器方向与固件 reference_big_yaw.direction=-1 相反
        print("[visual_repro] BIG_YAW_DIR 已翻反（-1 -> +1），用于复现现象 1", flush=True)

    sys.path.insert(0, str(SIM))
    import run_hil  # noqa: E402

    sim_args = ["--no-panel", "--log-csv", str(csv_path.relative_to(ROOT)), "--duration", str(duration)]
    if args.headless:
        sim_args += ["--headless", "--no-tty-keys"]
    else:
        sim_args += ["--no-tty-keys"]  # 3D 窗口快捷键仍可用；避免终端被按键读取干扰

    if args.case == "bug1":
        sim_args += ["--start-mode", "manual", "--scenario", "manual_hold"]
    elif args.case == "bug2":
        sim_args += [
            "--start-mode", "manual",
            "--scenario", "manual_sway",
            "--scenario-amp", "0.2",
            "--scenario-hz", "1.0",
            "--scenario-start", "6",
            "--scenario-dur", "10",
            "--realism", str(BUG2_CONFIG.relative_to(ROOT)),
        ]
    else:  # replay
        if not REAL_CSV.is_file():
            print(f"[visual_repro] 缺少实车数据：{REAL_CSV}", file=sys.stderr)
            return 2
        sim_args += [
            "--start-mode", "nav",
            "--replay-csv", str(REAL_CSV.relative_to(ROOT)),
            "--replay-source", "mpc",
            "--delay-ms", "0",
            "--replay-log", str(replay_log.relative_to(ROOT)),
            "--realism", str(REPLAY_CONFIG.relative_to(ROOT)),
        ]

    print("\n" + "=" * 90)
    print(BANNERS[args.case])
    print("=" * 90 + "\n", flush=True)

    sys.argv = [sys.argv[0]] + sim_args
    code = run_hil.main()

    # 退出后自动生成曲线/指标，方便对照预期。
    if code == 0 and csv_path.is_file():
        if args.case == "replay":
            _run([sys.executable, str(ROOT / "analysis" / "repro" / "compare_run.py"), "--sim", str(csv_path)])
        else:
            title = "BUG-1 sign-flip runaway" if args.case == "bug1" else "BUG-2 post-sway 2 Hz tail"
            _run([
                sys.executable, str(ROOT / "analysis" / "repro" / "plot_timeseries.py"),
                "--csv", str(csv_path), "--title", title,
            ])
        print(f"\n[visual_repro] CSV: {csv_path}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
