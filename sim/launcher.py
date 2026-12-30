#!/usr/bin/env python3
"""
One-Click Interactive GUI & Terminal Launcher for rm_sentry_sim.

Always invoked via `./start.sh` with zero CLI arguments required:
- Defaults to the full Vision Auto-Aim Closed-Loop (Dual-Board Zephyr HIL +
  4-armor target car + 1440x1080 auto-calibrated offscreen camera +
  RM2026-AutoAim YOLO/MPC + real-vehicle gimbal realism + hit-rate stats).
- Also supports standalone Dual-Board HIL (manual / TinyMPC / target car /
  fidelity reproduction presets) and Direct C++ controller mode.
- Automatically builds/switches firmware and RM2026-AutoAim when needed,
  persists user preferences, and cleanly terminates child process trees.
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable

if __package__:
    from .run_manifest import (
        autoaim_build_status, autoaim_source_fingerprint, binary_info, compute_hil_module_fingerprint,
        compute_repo_brief, compute_worktree_state, create_run_manifest, finalize_run_manifest,
        read_metadata, write_json_atomic,
    )
else:
    from run_manifest import (
        autoaim_build_status, autoaim_source_fingerprint, binary_info, compute_hil_module_fingerprint,
        compute_repo_brief, compute_worktree_state, create_run_manifest, finalize_run_manifest,
        read_metadata, write_json_atomic,
    )

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SKYWALKER_CODE = Path(os.environ.get("SKYWALKER_CODE", "/home/shm-white/skywalker_ws/skywalker_code"))
AUTOAIM_ROOT = Path(os.environ.get("RM2026_AUTOAIM", "/home/shm-white/RM2026-AutoAim"))
AUTOAIM_BIN = AUTOAIM_ROOT / "build" / "auto_aim_debug_mpc"
BUILD_FW = PROJECT_ROOT / "build_fw"
RUNS_DIR = PROJECT_ROOT / "data" / "runs"
AUTOAIM_META_FILE = BUILD_FW / "autoaim_meta.json"
CPP_EXT_META_FILE = BUILD_FW / "cpp_ext_meta.json"
HIL_MODULE_DIR = PROJECT_ROOT / "hil_module"
PREFS_FILE = BUILD_FW / "launcher_prefs.json"

PREFS_VERSION = 5

BIG_YAW_BACKENDS = [("native", "native（默认）"), ("mit", "MIT")]

# (key, display_label, hil_preset, realism_rel_path_for_preset_off)
REALISM_PROFILES: list[tuple[str, str, str, str | None]] = [
    ("gimbal_real", "实车云台逼真度（推荐，含云台噪声/摩擦/振动）", "off", "configs/realism_gimbal_real.yaml"),
    ("big_yaw_belt_play", "大Yaw同步带虚位（未张紧皮带间隙+弹性冲击）", "off", "configs/realism_big_yaw_belt_play.yaml"),
    ("sim2real_gap", "仿真与实车差异（Sim2Real 对比基准）", "off", "configs/realism_sim2real_gap.yaml"),
    ("big_yaw_tensioner_drag", "大Yaw张紧块高阻力（1Hz正速抖动复现与调参基准）", "off", "configs/realism_big_yaw_tensioner_drag.yaml"),
    ("standard", "标准物理仿真（基础噪声，无额外复现项）", "off", None),
    ("repro_all", "故障复现全集（现象1零漂 + 现象2大Yaw滞后）", "all", "configs/fidelity/repro_all.yaml"),
    ("repro_bug1", "复现现象1（carrier IMU 零偏漂移）", "bug1", "configs/fidelity/bug1_carrier_bias.yaml"),
    ("repro_bug2", "复现现象2（大 Yaw 150ms 转矩滞后）", "bug2", "analysis/repro/configs/big_lag_only.yaml"),
    ("repro_replay", "实车 MPC 日志回放（仅 HIL 模式）", "replay", None),
]
REALISM_BY_KEY = {k: (lbl, preset, rel) for k, lbl, preset, rel in REALISM_PROFILES}

TARGET_MODES: list[tuple[str, str]] = [
    ("static", "静止靶车 (static)"),
    ("spin", "原地小陀螺 (spin)"),
    ("strafe", "横向平移 (strafe)"),
    ("complex", "复合变速平移 (complex)"),
    ("strafe_spin", "平移+小陀螺 (strafe_spin)"),
    ("complex_spin", "复合变速平移+小陀螺 (complex_spin)"),
]

TARGET_COLORS: list[tuple[str, str]] = [
    ("red", "红方装甲板 (red)"),
    ("blue", "蓝方装甲板 (blue)"),
]

VISION_DURATIONS: list[tuple[int, str]] = [
    (0, "持续运行（手动停止）"),
    (20, "20s 自动统计命中率"),
    (60, "60s 长时间评测"),
]

CAMERA_FPS_OPTIONS: list[tuple[int, str]] = [
    (100, "100 Hz (推荐，高速自瞄)"),
    (60, "60 Hz (均衡)"),
    (30, "30 Hz (节能/兼容)"),
]

YOLO_MODEL_OPTIONS: list[tuple[str, str, str]] = [
    ("yolov8", "assets/yolov8.xml", "YOLOv8 416 INT8 (推荐，高速高精度)"),
    ("yolov5", "assets/yolov5.xml", "YOLOv5 640 FP16 (通用)"),
]


def _git_info(ref: str) -> tuple[str, str]:
    """Return (full_sha, 'short_sha subject') for a skywalker_code ref (read-only)."""
    if not SKYWALKER_CODE.is_dir():
        return "", "(skywalker_code 未找到)"
    target = "HEAD" if ref == "worktree" else ref
    try:
        full = subprocess.check_output(
            ["git", "-C", str(SKYWALKER_CODE), "rev-parse", "--verify", f"{target}^{{commit}}"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        summary = subprocess.check_output(
            ["git", "-C", str(SKYWALKER_CODE), "log", "-1", "--format=%h %s", full],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        if ref == "worktree":
            fp = compute_worktree_state(SKYWALKER_CODE)["fingerprint"]
            return f"{full}+worktree:{fp}", f"{summary} [worktree:{fp}]"
        return full, summary
    except (OSError, subprocess.CalledProcessError):
        return "", "(引用不存在)"


def _default_fw_ref() -> str:
    if SKYWALKER_CODE.is_dir():
        try:
            status = subprocess.check_output(
                ["git", "-C", str(SKYWALKER_CODE), "status", "--porcelain", "--untracked-files=no"],
                stderr=subprocess.DEVNULL,
                env={**os.environ, "GIT_OPTIONAL_LOCKS": "0"},
            )
            if status.strip():
                return "worktree"
        except (OSError, subprocess.CalledProcessError):
            pass
    return "dev" if _git_info("dev")[0] else "main"


def _make_default_prefs() -> dict[str, Any]:
    return {
        "prefs_version": PREFS_VERSION,
        "sim_type": "vision_hil",
        "fw_ref": _default_fw_ref(),
        "big_yaw_backend": "native",
        "model_path": "models/sentry_lite.xml",
        "realism_profile": "gimbal_real",
        "target_car": True,
        "target_mode": "spin",
        "target_color": "red",
        "target_dist": 3.2,
        "target_omega": 3.0,
        "vision_duration": 0,
        "camera_fps": 100,
        "yolo_profile": "yolov8",
        "autoaim_config": "",
        "show_3d_viewer": True,
        "show_vision_gui": True,
        "enable_omniscope": False,
        "enable_judge_gui": True,
        "enable_nav_window": True,
        "hil_mode": "nav",
        "sim_mode": "mpc",
        "with_mpc": False,
        "traj": "rect",
        "delay_ms": 10,
        "spin": True,
        "ideal": False,
        "live_plot": False,
        "use_panel": True,
        "use_noise": True,
        "fw_logs": False,
        "force_rebuild": False,
    }


def _firmware_root(prefs: dict[str, Any]) -> Path:
    return PROJECT_ROOT / "build_fw_mit" if prefs.get("big_yaw_backend") == "mit" else BUILD_FW


def _read_built_meta(root: Path) -> dict[str, Any]:
    return read_metadata(root / "firmware_meta.json")


def _firmware_label(meta: dict[str, Any]) -> str:
    label = f"{meta.get('ref', '?')} @ {meta.get('sha', '?')}"
    if "worktree_fingerprint" in meta:
        label += f"  (指纹={meta['worktree_fingerprint']}, dirty={meta.get('worktree_dirty', '?')})"
    return label


def _hil_binaries_exist(root: Path) -> bool:
    return (
        (root / "sentry_gimbal" / "zephyr" / "zephyr.exe").is_file()
        and (root / "sentry_chassis" / "zephyr" / "zephyr.exe").is_file()
    )


def _sim_extension_exists() -> bool:
    return any((PROJECT_ROOT / "sim").glob("_skywalker_ctrl*.so"))


def _hil_mtimes_match(meta: dict[str, Any], root: Path) -> bool:
    binaries = meta.get("binaries", {})
    for board in ("sentry_gimbal", "sentry_chassis"):
        recorded = binaries.get(board, {}).get("mtime")
        path = root / board / "zephyr" / "zephyr.exe"
        if not isinstance(recorded, (float, int)) or abs(recorded - path.stat().st_mtime) > 1e-3:
            return False
    return True


def _needs_build(sim_type: str, fw_ref: str, force_rebuild: bool, root: Path = BUILD_FW) -> tuple[bool, str]:
    if force_rebuild:
        return True, "已勾选强制重新编译"
    if sim_type in ("vision_hil", "hil"):
        if not _hil_binaries_exist(root):
            return True, "未找到已编译的双板固件"
        meta = _read_built_meta(root)
        hil_fp = compute_hil_module_fingerprint(HIL_MODULE_DIR)
        if fw_ref == "worktree":
            wt = compute_worktree_state(SKYWALKER_CODE)
            version = f"{wt['short_sha']}:{wt['fingerprint']}"
            if (meta.get("ref") == "worktree" and meta.get("source_dir") == str(SKYWALKER_CODE)
                    and meta.get("head_sha") == wt["head_sha"]
                    and meta.get("worktree_fingerprint") == wt["fingerprint"]
                    and meta.get("hil_module_fingerprint") == hil_fp and _hil_mtimes_match(meta, root)):
                return False, f"worktree 固件与当前源码一致 ({version})"
            return True, f"worktree 本地源码或 HIL 模块已变更 ({version})，将执行增量构建"
        target_full, _ = _git_info(fw_ref)
        if not target_full or meta.get("full_sha") != target_full or meta.get("hil_module_fingerprint") != hil_fp:
            return True, f"已编译版本 ({meta.get('ref', '?')}@{meta.get('sha', '?')}) 与所选 {fw_ref} 或 HIL 模块不一致"
        return False, "固件已是所选版本"

    if not _sim_extension_exists():
        return True, "未找到 _skywalker_ctrl 扩展"
    if fw_ref == "worktree":
        wt = compute_worktree_state(SKYWALKER_CODE)
        meta = read_metadata(CPP_EXT_META_FILE)
        if meta.get("head_sha") == wt["head_sha"] and meta.get("worktree_fingerprint") == wt["fingerprint"]:
            return False, f"C++ 扩展与当前源码一致 ({wt['short_sha']}:{wt['fingerprint']})"
        return True, "worktree 源码已变更，将增量重新编译 C++ 扩展"
    target_full, _ = _git_info(fw_ref)
    sha_file = BUILD_FW / "src" / ".git_archive_sha"
    cur_sha = sha_file.read_text(encoding="utf-8").strip() if sha_file.is_file() else ""
    ext_meta = read_metadata(CPP_EXT_META_FILE)
    if not target_full or cur_sha != target_full or (ext_meta and (
        ext_meta.get("head_sha") != target_full or ext_meta.get("ref") == "worktree"
    )):
        return True, f"当前 C++ 扩展源码与所选 {fw_ref} 不一致"
    return False, "C++ 扩展已是所选版本"


def _autoaim_build_info(sim_type: str) -> tuple[bool, str, bool]:
    if sim_type != "vision_hil":
        return False, "", False
    return autoaim_build_status(AUTOAIM_ROOT, AUTOAIM_BIN, AUTOAIM_META_FILE)


def _needs_autoaim_build(sim_type: str) -> tuple[bool, str]:
    needs_build, reason, _ = _autoaim_build_info(sim_type)
    return needs_build, reason


def _record_autoaim_meta() -> None:
    write_json_atomic(AUTOAIM_META_FILE, {
        "head_sha": compute_repo_brief(AUTOAIM_ROOT)["head_sha"],
        "fingerprint": autoaim_source_fingerprint(AUTOAIM_ROOT),
        "binary_mtime": AUTOAIM_BIN.stat().st_mtime,
        "built_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    })


def _record_cpp_ext_meta(fw_ref: str) -> None:
    if fw_ref == "worktree":
        wt = compute_worktree_state(SKYWALKER_CODE)
        meta = {"head_sha": wt["head_sha"], "worktree_fingerprint": wt["fingerprint"],
                "worktree_dirty": wt["dirty"], "worktree_changed_files": wt["changed_files"]}
    else:
        sha_file = BUILD_FW / "src" / ".git_archive_sha"
        meta = {"head_sha": sha_file.read_text(encoding="utf-8").strip(),
                "worktree_fingerprint": "archive", "worktree_dirty": False, "worktree_changed_files": []}
    meta.update(ref=fw_ref, built_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                binaries={p.name: binary_info(p) for p in (PROJECT_ROOT / "sim").glob("_skywalker_ctrl*.so")})
    write_json_atomic(CPP_EXT_META_FILE, meta)


def _load_prefs() -> dict[str, Any]:
    prefs = _make_default_prefs()
    if PREFS_FILE.is_file():
        try:
            saved = json.loads(PREFS_FILE.read_text(encoding="utf-8"))
            if isinstance(saved, dict):
                if int(saved.get("prefs_version", 1)) >= PREFS_VERSION:
                    prefs.update(saved)
                else:
                    # Apply current defaults while keeping a valid robot model selection.
                    model_rel = saved.get("model_path")
                    if isinstance(model_rel, str) and (PROJECT_ROOT / model_rel).is_file():
                        prefs["model_path"] = model_rel
        except (OSError, json.JSONDecodeError):
            pass
    if prefs.get("sim_type") not in ("vision_hil", "hil", "sim"):
        prefs["sim_type"] = "vision_hil"
    if prefs.get("realism_profile") not in REALISM_BY_KEY:
        prefs["realism_profile"] = "gimbal_real"
    if prefs.get("big_yaw_backend") not in ("native", "mit"):
        prefs["big_yaw_backend"] = "native"
    if prefs.get("fw_ref") not in ("main", "dev", "worktree"):
        prefs["fw_ref"] = _default_fw_ref()
    if prefs.get("camera_fps") not in dict(CAMERA_FPS_OPTIONS):
        prefs["camera_fps"] = 100
    yolo_profile = prefs.get("yolo_profile")
    if not isinstance(yolo_profile, str) or yolo_profile not in {k for k, _, _ in YOLO_MODEL_OPTIONS}:
        prefs["yolo_profile"] = "yolov8"
    if not isinstance(prefs.get("autoaim_config"), str):
        prefs["autoaim_config"] = ""
    prefs["prefs_version"] = PREFS_VERSION
    return prefs


def _save_prefs(prefs: dict[str, Any]) -> None:
    try:
        BUILD_FW.mkdir(parents=True, exist_ok=True)
        out = dict(prefs)
        out["prefs_version"] = PREFS_VERSION
        PREFS_FILE.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    except OSError:
        pass


def _build_cmd(prefs: dict[str, Any]) -> list[str]:
    fw_ref = prefs["fw_ref"]
    if prefs["sim_type"] in ("vision_hil", "hil"):
        cmd = [
            "bash", str(PROJECT_ROOT / "scripts" / "build_firmware.sh"), "--ref", fw_ref,
            "--big-yaw-backend", prefs.get("big_yaw_backend", "native"),
            "--build-root", str(_firmware_root(prefs)),
        ]
        if prefs.get("force_rebuild"):
            cmd.append("-p")
        return cmd
    return ["bash", str(PROJECT_ROOT / "scripts" / "setup.sh"), "--ref", fw_ref, "--skip-pip"]


def _autoaim_build_cmds(needs_configure: bool = True) -> list[list[str]]:
    build_dir = AUTOAIM_ROOT / "build"
    jobs = str(max(1, os.cpu_count() or 4))
    commands = []
    if needs_configure:
        commands.append(["cmake", "-S", str(AUTOAIM_ROOT), "-B", str(build_dir), "-DCMAKE_BUILD_TYPE=Release"])
    commands.append(["cmake", "--build", str(build_dir), "--config", "Release",
                     "--target", "auto_aim_debug_mpc", f"-j{jobs}"])
    return commands


def _available_models() -> list[tuple[str, str]]:
    """Return available MJCF models under models/ as (rel_path, label)."""
    known = [
        ("models/sentry_lite.xml", "sentry_lite.xml (URDF 简化几何体，默认)"),
        ("models/sentry_cad.xml", "sentry_cad.xml (SolidWorks 完整 STL 网格)"),
        ("models/sentry.xml", "sentry.xml (内置占位几何体)"),
    ]
    out: list[tuple[str, str]] = []
    seen: set[str] = set()
    for rel, label in known:
        if (PROJECT_ROOT / rel).is_file():
            out.append((rel, label))
            seen.add(rel)
    models_dir = PROJECT_ROOT / "models"
    if models_dir.is_dir():
        for p in sorted(models_dir.glob("*.xml")):
            rel = f"models/{p.name}"
            if rel not in seen:
                out.append((rel, p.name))
    return out or [("models/sentry_lite.xml", "sentry_lite.xml")]


def _run_cmd(prefs: dict[str, Any], from_gui: bool, has_display: bool) -> list[str]:
    py = sys.executable
    model_rel = str(prefs.get("model_path", "models/sentry_lite.xml"))
    model_arg = str(PROJECT_ROOT / model_rel)
    profile_key = str(prefs.get("realism_profile", "gimbal_real"))
    _, hil_preset, realism_rel = REALISM_BY_KEY.get(profile_key, REALISM_BY_KEY["gimbal_real"])
    firmware_args = []
    if prefs.get("big_yaw_backend") == "mit":
        root = _firmware_root(prefs)
        firmware_args = [
            "--gimbal-exe", str(root / "sentry_gimbal" / "zephyr" / "zephyr.exe"),
            "--chassis-exe", str(root / "sentry_chassis" / "zephyr" / "zephyr.exe"),
        ]

    if prefs["sim_type"] == "vision_hil":
        # Full closed-loop vision requires start_mode=nav on /tmp/rm_sentry_mpc,
        # so apply realism YAML directly with --preset off (repro_replay falls back to gimbal_real).
        if profile_key == "repro_replay":
            realism_rel = REALISM_BY_KEY["gimbal_real"][2]
        realism_arg = str(PROJECT_ROOT / realism_rel) if realism_rel else "none"
        show_3d = bool(prefs.get("show_3d_viewer", True)) and has_display
        show_vis_gui = bool(prefs.get("show_vision_gui", True)) and has_display
        yolo_profile = prefs.get("yolo_profile", "yolov8")
        yolo_name, yolo_model, _ = next(
            (option for option in YOLO_MODEL_OPTIONS if option[0] == yolo_profile),
            YOLO_MODEL_OPTIONS[0],
        )
        cmd = [
            py,
            str(PROJECT_ROOT / "sim" / "run_vision_loop.py"),
            *firmware_args,
            "--model", model_arg,
            "--start-mode", "nav",
            "--preset", "off",
            "--realism", realism_arg,
            "--target-mode", str(prefs.get("target_mode", "spin")),
            "--target-color", str(prefs.get("target_color", "red")),
            "--target-dist", str(float(prefs.get("target_dist", 3.2))),
            "--target-omega", str(float(prefs.get("target_omega", 3.0))),
            "--delay-ms", str(int(prefs.get("delay_ms", 10))),
            "--duration", str(float(prefs.get("vision_duration", 0))),
            "--camera-fps", str(int(prefs.get("camera_fps", 100))),
            "--yolo-name", yolo_name,
            "--yolo-model", yolo_model,
            "--autoaim-bin", str(AUTOAIM_BIN),
            "--no-headless" if show_3d else "--headless",
            "--vision-gui" if show_vis_gui else "--no-vision-gui",
            "--omniscope" if prefs.get("enable_omniscope", False) else "--no-omniscope",
            "--judge-gui" if (prefs.get("enable_judge_gui", True) and show_3d) else "--no-judge-gui",
            "--nav-window" if (prefs.get("enable_nav_window", True) and show_3d) else "--no-nav-window",
        ]
        cfg = str(prefs.get("autoaim_config", "")).strip()
        if cfg:
            cmd.extend(["--autoaim-config", cfg])
        if not prefs.get("use_noise", True):
            cmd.append("--no-noise")
        if not prefs.get("use_panel", True) or not show_3d:
            cmd.append("--no-panel")
        if prefs.get("fw_logs", False):
            cmd.append("--fw-logs")
        return cmd

    if prefs["sim_type"] == "hil":
        cmd = [
            py,
            str(PROJECT_ROOT / "sim" / "run_hil.py"),
            *firmware_args,
            "--model", model_arg,
            "--preset", hil_preset,
            "--start-mode", str(prefs["hil_mode"]),
            "--traj", str(prefs["traj"]),
            "--delay-ms", str(prefs["delay_ms"]),
        ]
        if hil_preset == "off" and realism_rel:
            cmd.extend(["--realism", str(PROJECT_ROOT / realism_rel)])
        if prefs.get("with_mpc") and hil_preset == "off":
            cmd.append("--with-mpc")
        if prefs.get("target_car"):
            cmd.extend([
                "--target-car",
                "--target-mode", str(prefs.get("target_mode", "spin")),
                "--target-color", str(prefs.get("target_color", "red")),
                "--target-dist", str(float(prefs.get("target_dist", 3.2))),
                "--target-omega", str(float(prefs.get("target_omega", 3.0))),
            ])
        if not has_display:
            cmd.append("--headless")
        cmd.append("--judge-gui" if (prefs.get("enable_judge_gui", True) and has_display) else "--no-judge-gui")
        cmd.append("--nav-window" if (prefs.get("enable_nav_window", True) and has_display) else "--no-nav-window")
        if not prefs["use_noise"]:
            cmd.append("--no-noise")
        if not prefs["use_panel"]:
            cmd.append("--no-panel")
        if prefs["fw_logs"]:
            cmd.append("--fw-logs")
        if from_gui:
            cmd.append("--no-tty-keys")
        return cmd

    cmd = [
        py,
        str(PROJECT_ROOT / "sim" / "run_sim.py"),
        "--model", model_arg,
        "--mode", str(prefs["sim_mode"]),
        "--traj", str(prefs["traj"]),
        "--delay-ms", str(prefs["delay_ms"]),
    ]
    if prefs["with_mpc"]:
        cmd.append("--with-mpc")
    if prefs["spin"]:
        cmd.append("--spin")
    if prefs["ideal"]:
        cmd.append("--ideal")
    if prefs["live_plot"]:
        cmd.append("--live-plot")
    if not has_display:
        cmd.append("--headless")
    if not prefs["use_noise"]:
        cmd.append("--no-noise")
    if not prefs["use_panel"]:
        cmd.append("--no-panel")
    if from_gui:
        cmd.append("--no-tty-keys")
    return cmd


def _run_with_manifest(
    prefs: dict[str, Any], cmd: list[str], launch: Callable[[], int], log: Callable[[str], None],
) -> int:
    sim_type = prefs["sim_type"]
    realism_file = None
    if "--realism" in cmd:
        arg = cmd[cmd.index("--realism") + 1]
        if arg != "none":
            realism_file = Path(arg)
    elif sim_type == "hil":
        rel = REALISM_BY_KEY[prefs["realism_profile"]][2]
        if rel:
            realism_file = PROJECT_ROOT / rel

    firmware = read_metadata(CPP_EXT_META_FILE) if sim_type == "sim" else _read_built_meta(_firmware_root(prefs))
    manifest = create_run_manifest(
        RUNS_DIR, sim_type=sim_type, fw_ref=prefs["fw_ref"], command=cmd, prefs=prefs,
        project_root=PROJECT_ROOT, firmware_meta=firmware, realism_file=realism_file,
        autoaim_root=AUTOAIM_ROOT, autoaim_bin=AUTOAIM_BIN,
    )
    log(f"[LAUNCHER] 运行清单：{manifest}\n")
    stats = PROJECT_ROOT / "data" / "vision_hil_stats.json" if sim_type == "vision_hil" else None
    started_wall = time.time()
    t0 = time.monotonic()
    rc = 1
    try:
        rc = launch()
        return rc
    except KeyboardInterrupt:
        rc = -signal.SIGINT
        raise
    finally:
        finalize_run_manifest(manifest, exit_code=rc, duration_s=time.monotonic() - t0,
                              stats_path=stats, started_wall=started_wall)


def _run_gui(prefs: dict[str, Any]) -> int:
    import tkinter as tk
    from tkinter import scrolledtext, ttk

    root = tk.Tk()
    root.title("SkyWalker 哨兵 MuJoCo 仿真一键启动器")
    root.configure(bg="#161b22")
    root.minsize(780, 760)

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass

    bg_root = "#161b22"
    bg_card = "#21262d"
    bg_ctrl = "#2d333b"
    fg_main = "#e6edf3"
    fg_muted = "#8b949e"
    accent = "#1f6feb"
    green = "#238636"
    red = "#da3633"

    style.configure("Card.TLabelframe", background=bg_card, foreground="#58a6ff", bordercolor="#30363d")
    style.configure("Card.TLabelframe.Label", background=bg_card, foreground="#58a6ff", font=("Sans", 10, "bold"))
    style.configure("TFrame", background=bg_card)
    style.configure("Root.TFrame", background=bg_root)
    style.configure("TLabel", background=bg_card, foreground=fg_main, font=("Sans", 9))
    style.configure("Muted.TLabel", background=bg_card, foreground=fg_muted, font=("Sans", 9))
    style.configure("TRadiobutton", background=bg_card, foreground=fg_main, font=("Sans", 9))
    style.map("TRadiobutton", background=[("active", bg_ctrl)])
    style.configure("TCheckbutton", background=bg_card, foreground=fg_main, font=("Sans", 9))
    style.map("TCheckbutton", background=[("active", bg_ctrl)])

    container = ttk.Frame(root, style="Root.TFrame", padding=10)
    container.pack(fill="both", expand=True)

    # ---- Variables ----
    sim_type_var = tk.StringVar(value=str(prefs["sim_type"]))
    fw_ref_var = tk.StringVar(value=str(prefs["fw_ref"]))
    models = _available_models()
    model_keys = [m[0] for m in models]
    saved_model = str(prefs.get("model_path", "models/sentry_lite.xml"))
    if saved_model not in model_keys:
        saved_model = model_keys[0]
    model_var = tk.StringVar(value=saved_model)
    realism_var = tk.StringVar(value=str(prefs.get("realism_profile", "gimbal_real")))
    backend_var = tk.StringVar(value=prefs["big_yaw_backend"])

    target_car_var = tk.BooleanVar(value=bool(prefs.get("target_car", True)))
    target_mode_var = tk.StringVar(value=str(prefs.get("target_mode", "spin")))
    target_color_var = tk.StringVar(value=str(prefs.get("target_color", "red")))
    target_dist_var = tk.StringVar(value=f"{float(prefs.get('target_dist', 3.2)):.1f}")
    target_omega_var = tk.StringVar(value=f"{float(prefs.get('target_omega', 3.0)):.1f}")
    vision_dur_var = tk.IntVar(value=int(prefs.get("vision_duration", 0)))
    camera_fps_var = tk.IntVar(value=int(prefs["camera_fps"]))
    yolo_var = tk.StringVar(value=str(prefs["yolo_profile"]))
    show_3d_var = tk.BooleanVar(value=bool(prefs.get("show_3d_viewer", True)))
    show_vis_gui_var = tk.BooleanVar(value=bool(prefs.get("show_vision_gui", True)))
    omniscope_var = tk.BooleanVar(value=bool(prefs.get("enable_omniscope", False)))
    judge_gui_var = tk.BooleanVar(value=bool(prefs.get("enable_judge_gui", True)))
    nav_win_var = tk.BooleanVar(value=bool(prefs.get("enable_nav_window", True)))

    hil_mode_var = tk.StringVar(value=str(prefs["hil_mode"]))
    sim_mode_var = tk.StringVar(value=str(prefs["sim_mode"]))
    with_mpc_var = tk.BooleanVar(value=bool(prefs["with_mpc"]))
    traj_var = tk.StringVar(value=str(prefs["traj"]))
    delay_var = tk.IntVar(value=int(prefs["delay_ms"]))
    spin_var = tk.BooleanVar(value=bool(prefs["spin"]))
    ideal_var = tk.BooleanVar(value=bool(prefs["ideal"]))
    live_plot_var = tk.BooleanVar(value=bool(prefs["live_plot"]))
    use_panel_var = tk.BooleanVar(value=bool(prefs["use_panel"]))
    use_noise_var = tk.BooleanVar(value=bool(prefs["use_noise"]))
    fw_logs_var = tk.BooleanVar(value=bool(prefs["fw_logs"]))
    force_rebuild_var = tk.BooleanVar(value=bool(prefs["force_rebuild"]))

    status_var = tk.StringVar(value="就绪 — 直接点击「一键启动仿真」即可，无需任何启动参数")
    built_info_var = tk.StringVar(value="")
    build_hint_var = tk.StringVar(value="")

    # ---- Section 1: Simulation Mode & Realism ----
    mode_card = ttk.Labelframe(container, text=" 1. 仿真场景与物理逼真度 ", style="Card.TLabelframe", padding=8)
    mode_card.pack(fill="x", pady=(0, 6))

    ttk.Radiobutton(
        mode_card,
        text="全套视觉自瞄闭环（默认：双板 HIL + 4装甲板靶车 + 1440×1080 自动标定 + RM2026-AutoAim YOLO + 命中率统计）",
        value="vision_hil",
        variable=sim_type_var,
    ).pack(anchor="w", pady=1)
    ttk.Radiobutton(
        mode_card,
        text="双板实固件 HIL（真实 Zephyr sentry_gimbal + sentry_chassis，可选内置 TinyMPC / 靶车 / 复现预设）",
        value="hil",
        variable=sim_type_var,
    ).pack(anchor="w", pady=1)
    ttk.Radiobutton(
        mode_card,
        text="直连 C++ 控制器（run_sim.py + _skywalker_ctrl）",
        value="sim",
        variable=sim_type_var,
    ).pack(anchor="w", pady=1)

    combo_row = ttk.Frame(mode_card)
    combo_row.pack(fill="x", pady=(6, 0))
    ttk.Label(combo_row, text="机器人模型：").pack(side="left")
    model_labels = {rel: lbl for rel, lbl in models}
    model_combo = ttk.Combobox(
        combo_row,
        state="readonly",
        values=[model_labels[rel] for rel, _ in models],
        width=32,
    )
    model_combo.set(model_labels.get(model_var.get(), models[0][1]))
    model_combo.pack(side="left", padx=(4, 14))

    def _on_model_combo(_evt: Any = None) -> None:
        sel = model_combo.get()
        for rel, lbl in models:
            if lbl == sel:
                model_var.set(rel)
                break

    model_combo.bind("<<ComboboxSelected>>", _on_model_combo)

    backend_combo = ttk.Combobox(
        combo_row, state="readonly", textvariable=backend_var,
        values=[key for key, _ in BIG_YAW_BACKENDS], width=7,
    )
    backend_combo.pack(side="right")
    ttk.Label(combo_row, text="大Yaw 后端：").pack(side="right", padx=(10, 0))

    ttk.Label(combo_row, text="物理逼真度：").pack(side="left")
    realism_labels = {k: lbl for k, lbl, _, _ in REALISM_PROFILES}
    realism_combo = ttk.Combobox(
        combo_row,
        state="readonly",
        values=[lbl for _, lbl, _, _ in REALISM_PROFILES],
        width=38,
    )
    realism_combo.set(realism_labels.get(realism_var.get(), REALISM_PROFILES[0][1]))
    realism_combo.pack(side="left", padx=(4, 0), fill="x", expand=True)

    def _on_realism_combo(_evt: Any = None) -> None:
        sel = realism_combo.get()
        for k, lbl, _, _ in REALISM_PROFILES:
            if lbl == sel:
                realism_var.set(k)
                break

    realism_combo.bind("<<ComboboxSelected>>", _on_realism_combo)

    # ---- Section 2: Firmware Branch ----
    fw_card = ttk.Labelframe(container, text=" 2. 电控固件分支 (只读导出，不改动 skywalker_code 工作区) ", style="Card.TLabelframe", padding=8)
    fw_card.pack(fill="x", pady=(0, 6))

    ttk.Label(fw_card, textvariable=built_info_var, foreground="#3fb950", font=("Monospace", 9, "bold")).pack(anchor="w")
    ttk.Label(fw_card, textvariable=build_hint_var, style="Muted.TLabel").pack(anchor="w", pady=(1, 4))

    ref_row = ttk.Frame(fw_card)
    ref_row.pack(fill="x")
    for ref_key, label_prefix in [("dev", "dev 分支"), ("main", "main 分支"), ("worktree", "本地 worktree")]:
        _, summary = _git_info(ref_key)
        short_desc = summary if len(summary) <= 58 else summary[:55] + "..."
        ttk.Radiobutton(
            ref_row,
            text=f"{label_prefix}  —  {short_desc}",
            value=ref_key,
            variable=fw_ref_var,
        ).pack(anchor="w", pady=1)

    ttk.Checkbutton(fw_card, text="启动前强制重新编译固件 (-p)", variable=force_rebuild_var).pack(anchor="w", pady=(3, 0))

    # ---- Section 3: Mode-Specific Parameters ----
    param_card = ttk.Labelframe(container, text=" 3. 场景参数与开关 ", style="Card.TLabelframe", padding=8)
    param_card.pack(fill="x", pady=(0, 6))

    # 3A: Vision closed-loop frame
    vision_sub = ttk.Frame(param_card)
    v_row1 = ttk.Frame(vision_sub)
    v_row1.pack(fill="x", pady=(0, 3))
    ttk.Label(v_row1, text="靶车运动：").grid(row=0, column=0, rowspan=2)
    for index, (mk, ml) in enumerate(TARGET_MODES):
        ttk.Radiobutton(v_row1, text=ml, value=mk, variable=target_mode_var).grid(
            row=index // 3, column=1 + index % 3, sticky="w", padx=4)

    v_row2 = ttk.Frame(vision_sub)
    v_row2.pack(fill="x", pady=2)
    ttk.Label(v_row2, text="敌方颜色：").pack(side="left")
    for ck, cl in TARGET_COLORS:
        ttk.Radiobutton(v_row2, text=cl, value=ck, variable=target_color_var).pack(side="left", padx=4)
    ttk.Label(v_row2, text="  距离(m)：").pack(side="left")
    tk.Spinbox(
        v_row2, from_=1.5, to=8.0, increment=0.2, width=5, textvariable=target_dist_var,
        bg=bg_ctrl, fg=fg_main, insertbackground=fg_main, relief="flat",
    ).pack(side="left", padx=3)
    ttk.Label(v_row2, text="转速(rad/s)：").pack(side="left")
    tk.Spinbox(
        v_row2, from_=0.0, to=10.0, increment=0.5, width=5, textvariable=target_omega_var,
        bg=bg_ctrl, fg=fg_main, insertbackground=fg_main, relief="flat",
    ).pack(side="left", padx=3)

    v_row3 = ttk.Frame(vision_sub)
    v_row3.pack(fill="x", pady=2)
    ttk.Label(v_row3, text="运行时长：").pack(side="left")
    for dur_val, dur_lbl in VISION_DURATIONS:
        ttk.Radiobutton(v_row3, text=dur_lbl, value=dur_val, variable=vision_dur_var).pack(side="left", padx=4)

    fps_row = ttk.Frame(vision_sub)
    fps_row.pack(fill="x", pady=2)
    ttk.Label(fps_row, text="相机帧率：").pack(side="left")
    for fps, label in CAMERA_FPS_OPTIONS:
        ttk.Radiobutton(fps_row, text=label, value=fps, variable=camera_fps_var).pack(side="left", padx=4)

    yolo_row = ttk.Frame(vision_sub)
    yolo_row.pack(fill="x", pady=2)
    ttk.Label(yolo_row, text="检测模型：").pack(side="left")
    for key, _, label in YOLO_MODEL_OPTIONS:
        ttk.Radiobutton(yolo_row, text=label, value=key, variable=yolo_var).pack(side="left", padx=4)

    v_row4 = ttk.Frame(vision_sub)
    v_row4.pack(fill="x", pady=(3, 0))
    ttk.Checkbutton(v_row4, text="MuJoCo 3D 视图", variable=show_3d_var).pack(side="left", padx=(0, 10))
    ttk.Checkbutton(v_row4, text="自瞄 OpenCV 调试画面", variable=show_vis_gui_var).pack(side="left", padx=(0, 10))
    ttk.Checkbutton(v_row4, text="OmniScope 遥测", variable=omniscope_var).pack(side="left")

    # 3B: Standalone HIL frame
    hil_sub = ttk.Frame(param_card)
    h_row1 = ttk.Frame(hil_sub)
    h_row1.pack(fill="x")
    ttk.Label(h_row1, text="HIL 初始档位：").pack(side="left")
    for mk, ml in [
        ("nav", "导航+自瞄"),
        ("manual", "手动"),
        ("cruise_spin", "巡航+小陀螺"),
        ("cruise", "巡航"),
        ("safe", "安全档"),
    ]:
        ttk.Radiobutton(h_row1, text=ml, value=mk, variable=hil_mode_var).pack(side="left", padx=4)

    h_row2 = ttk.Frame(hil_sub)
    h_row2.pack(fill="x", pady=(4, 0))
    ttk.Checkbutton(h_row2, text="场景放置 4 装甲板靶车", variable=target_car_var).pack(side="left", padx=(0, 12))
    ttk.Checkbutton(h_row2, text="启用内置 TinyMPC 模拟自瞄", variable=with_mpc_var).pack(side="left")

    h_row3 = ttk.Frame(hil_sub)
    h_row3.pack(fill="x", pady=(3, 0))
    ttk.Label(h_row3, text="内置轨迹：").pack(side="left")
    for tk_key, tk_lbl in [("rect", "矩形"), ("sine", "正弦"), ("orbit", "圆周"), ("fixed", "定点")]:
        ttk.Radiobutton(h_row3, text=tk_lbl, value=tk_key, variable=traj_var).pack(side="left", padx=5)

    # 3C: Direct Sim frame
    sim_sub = ttk.Frame(param_card)
    sim_row1 = ttk.Frame(sim_sub)
    sim_row1.pack(fill="x")
    ttk.Label(sim_row1, text="直连初始模式：").pack(side="left")
    for mk, ml in [("mpc", "视觉 MPC"), ("fixed", "定点目标"), ("cruise", "巡航扫描")]:
        ttk.Radiobutton(sim_row1, text=ml, value=mk, variable=sim_mode_var).pack(side="left", padx=6)
    sim_row2 = ttk.Frame(sim_sub)
    sim_row2.pack(fill="x", pady=(4, 0))
    ttk.Checkbutton(sim_row2, text="启用内置 TinyMPC", variable=with_mpc_var).pack(side="left", padx=(0, 10))
    ttk.Checkbutton(sim_row2, text="启动即开小陀螺", variable=spin_var).pack(side="left", padx=(0, 10))
    ttk.Checkbutton(sim_row2, text="理想运动学", variable=ideal_var).pack(side="left", padx=(0, 10))
    ttk.Checkbutton(sim_row2, text="实时波形窗口", variable=live_plot_var).pack(side="left")

    # Shared bottom rows inside Section 3
    delay_row = ttk.Frame(param_card)
    delay_row.pack(fill="x", pady=(6, 2))
    delay_lbl_var = tk.StringVar(value=f"视觉串口延迟：{delay_var.get()} ms")
    ttk.Label(delay_row, textvariable=delay_lbl_var, width=18).pack(side="left")
    tk.Scale(
        delay_row,
        from_=0,
        to=50,
        resolution=5,
        orient="horizontal",
        variable=delay_var,
        showvalue=False,
        bg=bg_card,
        fg=fg_main,
        highlightthickness=0,
        troughcolor=bg_ctrl,
        activebackground=accent,
        command=lambda v: delay_lbl_var.set(f"视觉串口延迟：{int(float(v))} ms"),
    ).pack(side="left", fill="x", expand=True, padx=6)

    opts_row = ttk.Frame(param_card)
    opts_row.pack(fill="x", pady=(2, 0))
    ttk.Checkbutton(opts_row, text="自动弹出零冲突控制面板", variable=use_panel_var).pack(side="left", padx=(0, 12))
    ttk.Checkbutton(opts_row, text="启用 IMU/编码器噪声", variable=use_noise_var).pack(side="left", padx=(0, 12))
    fw_logs_chk = ttk.Checkbutton(opts_row, text="输出固件日志", variable=fw_logs_var)
    fw_logs_chk.pack(side="left")

    comm_row = ttk.Frame(param_card)
    comm_row.pack(fill="x", pady=(2, 0))
    judge_gui_chk = ttk.Checkbutton(comm_row, text="模拟裁判系统面板 (RM2027)", variable=judge_gui_var)
    judge_gui_chk.pack(side="left", padx=(0, 12))
    nav_win_chk = ttk.Checkbutton(comm_row, text="决策/导航串口窗口 (AA06/裁判日志)", variable=nav_win_var)
    nav_win_chk.pack(side="left")

    # ---- Action Buttons ----
    btn_row = ttk.Frame(container, style="Root.TFrame")
    btn_row.pack(fill="x", pady=(2, 6))

    def _safe_float(raw: str, fallback: float, lo: float, hi: float) -> float:
        try:
            v = float(raw)
            return max(lo, min(hi, v))
        except ValueError:
            return fallback

    def _collect_prefs() -> dict[str, Any]:
        return {
            "prefs_version": PREFS_VERSION,
            "sim_type": sim_type_var.get(),
            "fw_ref": fw_ref_var.get(),
            "big_yaw_backend": backend_var.get(),
            "model_path": model_var.get(),
            "realism_profile": realism_var.get(),
            "target_car": bool(target_car_var.get()),
            "target_mode": target_mode_var.get(),
            "target_color": target_color_var.get(),
            "target_dist": _safe_float(target_dist_var.get(), 3.2, 1.0, 15.0),
            "target_omega": _safe_float(target_omega_var.get(), 3.0, 0.0, 15.0),
            "vision_duration": int(vision_dur_var.get()),
            "camera_fps": camera_fps_var.get(),
            "yolo_profile": yolo_var.get(),
            "autoaim_config": prefs["autoaim_config"],
            "show_3d_viewer": bool(show_3d_var.get()),
            "show_vision_gui": bool(show_vis_gui_var.get()),
            "enable_omniscope": bool(omniscope_var.get()),
            "enable_judge_gui": bool(judge_gui_var.get()),
            "enable_nav_window": bool(nav_win_var.get()),
            "hil_mode": hil_mode_var.get(),
            "sim_mode": sim_mode_var.get(),
            "with_mpc": bool(with_mpc_var.get()),
            "traj": traj_var.get(),
            "delay_ms": int(delay_var.get()),
            "spin": bool(spin_var.get()),
            "ideal": bool(ideal_var.get()),
            "live_plot": bool(live_plot_var.get()),
            "use_panel": bool(use_panel_var.get()),
            "use_noise": bool(use_noise_var.get()),
            "fw_logs": bool(fw_logs_var.get()),
            "force_rebuild": bool(force_rebuild_var.get()),
        }

    def _reset_defaults() -> None:
        d = _make_default_prefs()
        prefs["autoaim_config"] = d["autoaim_config"]
        sim_type_var.set(str(d["sim_type"]))
        fw_ref_var.set(str(d["fw_ref"]))
        backend_var.set(d["big_yaw_backend"])
        model_var.set(str(d["model_path"]))
        model_combo.set(model_labels.get(d["model_path"], models[0][1]))
        realism_var.set(str(d["realism_profile"]))
        realism_combo.set(realism_labels.get(d["realism_profile"], REALISM_PROFILES[0][1]))
        target_car_var.set(bool(d["target_car"]))
        target_mode_var.set(str(d["target_mode"]))
        target_color_var.set(str(d["target_color"]))
        target_dist_var.set(f"{d['target_dist']:.1f}")
        target_omega_var.set(f"{d['target_omega']:.1f}")
        vision_dur_var.set(int(d["vision_duration"]))
        camera_fps_var.set(d["camera_fps"])
        yolo_var.set(d["yolo_profile"])
        show_3d_var.set(bool(d["show_3d_viewer"]))
        show_vis_gui_var.set(bool(d["show_vision_gui"]))
        omniscope_var.set(bool(d["enable_omniscope"]))
        judge_gui_var.set(bool(d["enable_judge_gui"]))
        nav_win_var.set(bool(d["enable_nav_window"]))
        hil_mode_var.set(str(d["hil_mode"]))
        sim_mode_var.set(str(d["sim_mode"]))
        with_mpc_var.set(bool(d["with_mpc"]))
        traj_var.set(str(d["traj"]))
        delay_var.set(int(d["delay_ms"]))
        delay_lbl_var.set(f"视觉串口延迟：{int(d['delay_ms'])} ms")
        spin_var.set(bool(d["spin"]))
        ideal_var.set(bool(d["ideal"]))
        live_plot_var.set(bool(d["live_plot"]))
        use_panel_var.set(bool(d["use_panel"]))
        use_noise_var.set(bool(d["use_noise"]))
        fw_logs_var.set(bool(d["fw_logs"]))
        force_rebuild_var.set(False)
        _save_prefs(d)
        status_var.set("已恢复默认一键全套视觉闭环配置")

    # ---- Log Console ----
    log_card = ttk.Labelframe(container, text=" 运行、编译与命中率统计日志 ", style="Card.TLabelframe", padding=6)
    log_card.pack(fill="both", expand=True)

    log_box = scrolledtext.ScrolledText(
        log_card,
        height=10,
        bg="#0d1117",
        fg="#c9d1d9",
        insertbackground="#c9d1d9",
        font=("Monospace", 9),
        relief="flat",
        state="disabled",
    )
    log_box.pack(fill="both", expand=True)

    status_bar = tk.Label(container, textvariable=status_var, bg=bg_root, fg="#58a6ff", anchor="w", font=("Monospace", 9))
    status_bar.pack(fill="x", pady=(4, 0))

    log_q: queue.Queue[str] = queue.Queue()
    state_lock = threading.Lock()
    active_proc: list[subprocess.Popen[str] | None] = [None]
    worker_busy = [False]

    def _enqueue_log(line: str) -> None:
        log_q.put(line)

    def _refresh_status_labels(*_args: Any) -> None:
        st = sim_type_var.get()
        for f in (vision_sub, hil_sub, sim_sub):
            f.pack_forget()
        if st == "vision_hil":
            vision_sub.pack(fill="x", before=delay_row)
            fw_logs_chk.configure(state="normal")
            judge_gui_chk.configure(state="normal")
            nav_win_chk.configure(state="normal")
            realism_combo.configure(state="readonly")
        elif st == "hil":
            hil_sub.pack(fill="x", before=delay_row)
            fw_logs_chk.configure(state="normal")
            judge_gui_chk.configure(state="normal")
            nav_win_chk.configure(state="normal")
            realism_combo.configure(state="readonly")
        else:
            sim_sub.pack(fill="x", before=delay_row)
            fw_logs_chk.configure(state="disabled")
            judge_gui_chk.configure(state="disabled")
            nav_win_chk.configure(state="disabled")
            realism_combo.configure(state="disabled")

        backend_combo.configure(state="disabled" if st == "sim" else "readonly")
        fw_root = _firmware_root({"big_yaw_backend": backend_var.get()})
        meta = _read_built_meta(fw_root)
        built = _hil_binaries_exist(fw_root)
        backend_tag = f" [后端={backend_var.get()}: {fw_root.name}]" if st != "sim" else ""
        if built and meta:
            built_info = f"{_firmware_label(meta)}  (时间: {meta.get('built_at', '-')})"
        elif built:
            built_info = "存在（无版本元数据）"
        else:
            built_info = "尚未编译，启动时将自动编译" if st != "sim" else "尚未编译"
        if st != "sim" and backend_var.get() == "mit":
            built_info += "\nHybrid MIT（kd=1.55）仿真已验证；实车默认仍推荐 NativeVelocity"
        built_info_var.set(f"已编译 HIL 固件{backend_tag}：{built_info}")

        need_fw, fw_reason = _needs_build(st, fw_ref_var.get(), bool(force_rebuild_var.get()), fw_root)
        need_aa, aa_reason = _needs_autoaim_build(st)
        parts: list[str] = []
        parts.append(("▶ 将自动编译固件：" if need_fw else "✓ ") + fw_reason)
        if aa_reason:
            parts.append(("▶ " if need_aa else "✓ ") + aa_reason)
        build_hint_var.set("  |  ".join(parts))

    sim_type_var.trace_add("write", _refresh_status_labels)
    fw_ref_var.trace_add("write", _refresh_status_labels)
    backend_var.trace_add("write", _refresh_status_labels)
    force_rebuild_var.trace_add("write", _refresh_status_labels)

    def _set_buttons(busy: bool) -> None:
        btn_start.configure(state="disabled" if busy else "normal")
        btn_build.configure(state="disabled" if busy else "normal")
        btn_reset.configure(state="disabled" if busy else "normal")
        btn_stop.configure(state="normal" if busy else "disabled")

    shutting_down = threading.Event()

    def _terminate_active() -> None:
        with state_lock:
            p = active_proc[0]
        if p is not None and p.poll() is None:
            _enqueue_log("\n[LAUNCHER] 正在停止当前任务并汇总统计...\n")
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
            except (OSError, ProcessLookupError):
                try:
                    p.terminate()
                except OSError:
                    pass

    def _run_subprocess_streaming(cmd: list[str], stage_name: str, cwd: Path = PROJECT_ROOT) -> int:
        if shutting_down.is_set():
            return -signal.SIGTERM
        _enqueue_log(f"\n[LAUNCHER] >>> {stage_name}: {' '.join(cmd)}\n")
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=str(cwd),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
        except OSError as exc:
            _enqueue_log(f"[LAUNCHER] 启动失败: {exc}\n")
            return 1

        with state_lock:
            active_proc[0] = proc

        assert proc.stdout is not None
        for line in proc.stdout:
            _enqueue_log(line)
        rc = proc.wait()
        with state_lock:
            active_proc[0] = None
        return rc

    def _launch_worker(build_only: bool) -> None:
        p = _collect_prefs()
        _save_prefs(p)
        try:
            need_fw, reason = _needs_build(p["sim_type"], p["fw_ref"], p["force_rebuild"], _firmware_root(p))
            if build_only or need_fw:
                root.after(0, lambda: status_var.set(f"正在编译固件 {p['fw_ref']} ({reason})..."))
                bcmd = _build_cmd(p)
                rc = _run_subprocess_streaming(bcmd, f"编译固件 {p['fw_ref']}")
                if rc != 0:
                    _enqueue_log(f"[LAUNCHER] 固件编译失败 (exit={rc})\n")
                    root.after(0, lambda: status_var.set(f"固件编译失败 (exit={rc})"))
                    return
                if p["sim_type"] == "sim":
                    _record_cpp_ext_meta(p["fw_ref"])
                _enqueue_log("[LAUNCHER] 固件编译完成！\n")
                root.after(0, _refresh_status_labels)

            need_aa, aa_reason, needs_configure = _autoaim_build_info(p["sim_type"])
            if need_aa:
                if not AUTOAIM_ROOT.is_dir():
                    _enqueue_log(f"[LAUNCHER] 错误：{aa_reason}\n")
                    root.after(0, lambda: status_var.set("缺少 RM2026-AutoAim 仓库"))
                    return
                root.after(0, lambda: status_var.set("正在自动编译 RM2026-AutoAim (auto_aim_debug_mpc)..."))
                for acmd in _autoaim_build_cmds(needs_configure=needs_configure):
                    rc = _run_subprocess_streaming(acmd, "编译 RM2026-AutoAim", cwd=AUTOAIM_ROOT)
                    if rc != 0:
                        _enqueue_log(f"[LAUNCHER] RM2026-AutoAim 编译失败 (exit={rc})\n")
                        root.after(0, lambda: status_var.set(f"自瞄编译失败 (exit={rc})"))
                        return
                _record_autoaim_meta()
                _enqueue_log("[LAUNCHER] RM2026-AutoAim 编译完成！\n")
                root.after(0, _refresh_status_labels)

            if build_only:
                root.after(0, lambda: status_var.set("编译完成，可随时一键启动仿真"))
                return

            mode_tag = {"vision_hil": "全套视觉闭环", "hil": "双板 HIL", "sim": "直连 C++"}.get(p["sim_type"], p["sim_type"])
            root.after(0, lambda: status_var.set(f"仿真运行中 ({mode_tag} | {p['fw_ref']})..."))
            rcmd = _run_cmd(p, from_gui=True, has_display=True)
            rc = _run_with_manifest(
                p, rcmd, lambda: _run_subprocess_streaming(rcmd, f"启动仿真 ({mode_tag})"), _enqueue_log,
            )
            _enqueue_log(f"[LAUNCHER] 仿真已退出 (exit={rc})\n")
            root.after(0, lambda: status_var.set(f"已停止 (exit={rc})，可直接再次启动或调整参数"))
        except (OSError, subprocess.CalledProcessError) as exc:
            _enqueue_log(f"[LAUNCHER] {exc}\n")
            root.after(0, lambda: status_var.set("运行失败，请查看日志"))
        finally:
            root.after(0, lambda: _set_buttons(False))
            root.after(0, _refresh_status_labels)
            worker_busy[0] = False

    def _on_start(build_only: bool = False) -> None:
        if worker_busy[0]:
            return
        worker_busy[0] = True
        _set_buttons(True)
        threading.Thread(target=_launch_worker, args=(build_only,), daemon=True).start()

    btn_start = tk.Button(
        btn_row,
        text="🚀 一键启动仿真",
        command=lambda: _on_start(False),
        bg=green,
        fg="#ffffff",
        activebackground="#2ea043",
        activeforeground="#ffffff",
        font=("Sans", 10, "bold"),
        relief="flat",
        padx=18,
        pady=7,
    )
    btn_start.pack(side="left", padx=(0, 8))

    btn_build = tk.Button(
        btn_row,
        text="🔨 仅编译",
        command=lambda: _on_start(True),
        bg=accent,
        fg="#ffffff",
        activebackground="#388bfd",
        activeforeground="#ffffff",
        font=("Sans", 10, "bold"),
        relief="flat",
        padx=12,
        pady=7,
    )
    btn_build.pack(side="left", padx=(0, 8))

    btn_stop = tk.Button(
        btn_row,
        text="⏹ 停止",
        command=_terminate_active,
        bg=red,
        fg="#ffffff",
        activebackground="#f85149",
        activeforeground="#ffffff",
        font=("Sans", 10, "bold"),
        relief="flat",
        padx=12,
        pady=7,
        state="disabled",
    )
    btn_stop.pack(side="left", padx=(0, 8))

    btn_reset = tk.Button(
        btn_row,
        text="恢复默认",
        command=_reset_defaults,
        bg=bg_ctrl,
        fg=fg_main,
        activebackground="#444c56",
        activeforeground="#ffffff",
        font=("Sans", 9),
        relief="flat",
        padx=10,
        pady=7,
    )
    btn_reset.pack(side="left")

    def _clear_log() -> None:
        log_box.configure(state="normal")
        log_box.delete("1.0", "end")
        log_box.configure(state="disabled")

    tk.Button(
        btn_row,
        text="清空日志",
        command=_clear_log,
        bg=bg_ctrl,
        fg=fg_main,
        activebackground="#444c56",
        activeforeground="#ffffff",
        font=("Sans", 9),
        relief="flat",
        padx=10,
        pady=7,
    ).pack(side="right")

    def _drain_logs() -> None:
        chunks: list[str] = []
        for _ in range(120):
            try:
                chunks.append(log_q.get_nowait())
            except queue.Empty:
                break
        if chunks:
            log_box.configure(state="normal")
            log_box.insert("end", "".join(chunks))
            log_box.see("end")
            log_box.configure(state="disabled")
        root.after(80, _drain_logs)

    def _on_close() -> None:
        _save_prefs(_collect_prefs())
        shutting_down.set()

    stopped_proc = None
    def _finish_close() -> None:
        nonlocal stopped_proc
        if shutting_down.is_set():
            if not worker_busy[0]:
                root.destroy()
                return
            # Keep Tk alive until the worker has finalized the manifest.
            if active_proc[0] is not None and active_proc[0] is not stopped_proc:
                stopped_proc = active_proc[0]
                _terminate_active()
        root.after(250, _finish_close)

    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.after(250, _finish_close)
    _refresh_status_labels()
    root.after(80, _drain_logs)
    previous = {sig: signal.signal(sig, lambda *_: shutting_down.set())
                for sig in (signal.SIGTERM, signal.SIGINT)}
    try:
        root.mainloop()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return 0


def _ask_choice(prompt: str, options: list[tuple[str, str]], default_key: str) -> str:
    print(f"\n{prompt}")
    default_idx = 1
    for i, (key, label) in enumerate(options, 1):
        mark = " (默认)" if key == default_key else ""
        if key == default_key:
            default_idx = i
        print(f"  [{i}] {label}{mark}")
    while True:
        raw = input(f"请选择 [1-{len(options)}] (直接回车={default_idx}): ").strip()
        if not raw:
            return default_key
        if raw.isdigit():
            idx = int(raw)
            if 1 <= idx <= len(options):
                return options[idx - 1][0]
        print("输入无效，请重新输入。")


def _ask_yes_no(prompt: str, default: bool) -> bool:
    hint = "Y/n" if default else "y/N"
    raw = input(f"{prompt} [{hint}]: ").strip().lower()
    if not raw:
        return default
    return raw in ("y", "yes", "1")


def _run_tui(prefs: dict[str, Any]) -> int:
    def print_readiness(fw_root: Path) -> None:
        built = _hil_binaries_exist(fw_root)
        status = "已就绪" if built else "未编译"
        meta = _read_built_meta(fw_root) if built else None
        version = f"  {_firmware_label(meta)}" if meta else ""
        print(f"HIL 固件 [后端={prefs['big_yaw_backend']}: {fw_root.name}]：{status}{version}")

    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    print("=" * 72)
    print("  SkyWalker 哨兵 MuJoCo 仿真 — 交互式终端启动器 (零参数一键启动)")
    print("=" * 72)
    fw_root = _firmware_root(prefs)
    print_readiness(fw_root)
    mode_desc = {
        "vision_hil": (f"全套视觉闭环 (靶车={prefs['target_mode']}/{prefs['target_color']}, "
                       f"相机={prefs['camera_fps']} Hz, 模型={prefs['yolo_profile']}, "
                       f"逼真度={prefs['realism_profile']})"),
        "hil": f"双板 HIL (档位={prefs['hil_mode']}, 逼真度={prefs['realism_profile']})",
        "sim": f"直连 C++ (模式={prefs['sim_mode']})",
    }.get(prefs["sim_type"], prefs["sim_type"])
    if prefs["sim_type"] in ("vision_hil", "hil"):
        mode_desc += f" | 大Yaw 后端={prefs['big_yaw_backend']} ({fw_root.name})"
    print(
        f"当前已保存配置: {mode_desc} | 固件={prefs['fw_ref']} | 机器人模型={prefs['model_path']} | "
        f"裁判面板={'开' if prefs.get('enable_judge_gui', True) else '关'} | "
        f"导航窗口={'开' if prefs.get('enable_nav_window', True) else '关'}"
    )

    quick = _ask_choice(
        "启动方式:",
        [
            ("quick", "直接按当前/默认配置一键启动"),
            ("custom", "自定义本次仿真场景与参数"),
        ],
        "quick",
    )

    force = False
    if quick == "custom":
        prefs["sim_type"] = _ask_choice(
            "1) 选择仿真场景:",
            [
                ("vision_hil", "全套视觉自瞄闭环（双板 HIL + 4装甲板靶车 + RM2026-AutoAim YOLO）"),
                ("hil", "双板实固件 HIL（真实 Zephyr sentry_gimbal + sentry_chassis）"),
                ("sim", "直连 C++ 控制器 (run_sim.py)"),
            ],
            str(prefs["sim_type"]),
        )
        dev_desc = _git_info("dev")[1]
        main_desc = _git_info("main")[1]
        prefs["fw_ref"] = _ask_choice(
            "2) 选择电控固件分支:",
            [
                ("dev", f"dev   — {dev_desc}"),
                ("main", f"main  — {main_desc}"),
                ("worktree", "worktree (skywalker_code 当前本地代码)"),
            ],
            str(prefs["fw_ref"]),
        )
        models = _available_models()
        model_keys = [m[0] for m in models]
        cur_model = str(prefs.get("model_path", "models/sentry_lite.xml"))
        if cur_model not in model_keys:
            cur_model = model_keys[0]
        prefs["model_path"] = _ask_choice("3) 选择机器人模型:", models, cur_model)

        if prefs["sim_type"] in ("vision_hil", "hil"):
            profile_opts = [(k, lbl) for k, lbl, _, _ in REALISM_PROFILES
                            if prefs["sim_type"] == "hil" or k != "repro_replay"]
            cur_prof = str(prefs.get("realism_profile", "gimbal_real"))
            if cur_prof not in {k for k, _ in profile_opts}:
                cur_prof = "gimbal_real"
            prefs["realism_profile"] = _ask_choice("4) 选择物理逼真度 / 预设:", profile_opts, cur_prof)
            prefs["big_yaw_backend"] = _ask_choice(
                "选择大Yaw 电机 DM-J4310 后端:", BIG_YAW_BACKENDS, prefs["big_yaw_backend"],
            )
            selected_root = _firmware_root(prefs)
            if selected_root != fw_root:
                fw_root = selected_root
                print_readiness(fw_root)
            prefs["enable_judge_gui"] = _ask_yes_no("是否自动启动模拟裁判系统面板 (RM2027)?", bool(prefs.get("enable_judge_gui", True)))
            prefs["enable_nav_window"] = _ask_yes_no("是否自动启动决策/导航串口窗口 (AA06/裁判日志)?", bool(prefs.get("enable_nav_window", True)))

        if prefs["sim_type"] == "vision_hil":
            prefs["target_mode"] = _ask_choice("5) 选择靶车运动模式:", TARGET_MODES, str(prefs["target_mode"]))
            prefs["target_color"] = _ask_choice("6) 选择敌方装甲板颜色:", TARGET_COLORS, str(prefs["target_color"]))
            dur_opts = [(str(v), lbl) for v, lbl in VISION_DURATIONS]
            cur_dur = str(int(prefs.get("vision_duration", 0)))
            if cur_dur not in {k for k, _ in dur_opts}:
                cur_dur = "20" if not has_display else "0"
            prefs["vision_duration"] = int(_ask_choice("7) 选择运行时长:", dur_opts, cur_dur))
            fps_opts = [(str(fps), label) for fps, label in CAMERA_FPS_OPTIONS]
            prefs["camera_fps"] = int(_ask_choice("8) 选择相机帧率:", fps_opts, str(prefs["camera_fps"])))
            yolo_opts = [(key, label) for key, _, label in YOLO_MODEL_OPTIONS]
            prefs["yolo_profile"] = _ask_choice("9) 选择检测模型:", yolo_opts, str(prefs["yolo_profile"]))
        elif prefs["sim_type"] == "hil":
            prefs["hil_mode"] = _ask_choice(
                "5) 选择 HIL 启动档位:",
                [
                    ("nav", "导航+自瞄 (Nav+AutoAim)"),
                    ("manual", "手动档 (Manual)"),
                    ("cruise_spin", "巡航+小陀螺 (Cruise+Spin)"),
                    ("cruise", "巡航 (Cruise)"),
                    ("safe", "安全档 (Safe)"),
                ],
                str(prefs["hil_mode"]),
            )
            prefs["target_car"] = _ask_yes_no("是否在场景中放置 4 装甲板靶车?", bool(prefs.get("target_car", False)))
            if prefs["target_car"]:
                prefs["target_mode"] = _ask_choice("   靶车运动模式:", TARGET_MODES, str(prefs["target_mode"]))
                prefs["target_color"] = _ask_choice("   敌方颜色:", TARGET_COLORS, str(prefs["target_color"]))
            prefs["with_mpc"] = _ask_yes_no("启用内置 TinyMPC 模拟自瞄?", bool(prefs["with_mpc"]))
            if prefs["with_mpc"]:
                prefs["traj"] = _ask_choice(
                    "   选择自瞄目标轨迹:",
                    [("rect", "矩形 (rect)"), ("sine", "正弦 (sine)"), ("orbit", "圆周 (orbit)"), ("fixed", "定点 (fixed)")],
                    str(prefs["traj"]),
                )
        else:
            prefs["sim_mode"] = _ask_choice(
                "4) 选择直连仿真模式:",
                [("mpc", "视觉 MPC"), ("fixed", "定点目标"), ("cruise", "巡航扫描")],
                str(prefs["sim_mode"]),
            )
            prefs["spin"] = _ask_yes_no("启动即开小陀螺?", bool(prefs["spin"]))
            prefs["with_mpc"] = _ask_yes_no("启用内置 TinyMPC 模拟自瞄?", bool(prefs["with_mpc"]))

        need_check, _ = _needs_build(prefs["sim_type"], prefs["fw_ref"], False, fw_root)
        if not need_check:
            force = _ask_yes_no("固件已是所选版本，是否强制重新编译?", False)

    prefs["force_rebuild"] = force
    _save_prefs(prefs)

    need_fw, reason = _needs_build(prefs["sim_type"], prefs["fw_ref"], force, fw_root)
    if need_fw or force:
        print(f"\n[编译] 固件需要编译：{reason}")
        rc = subprocess.call(_build_cmd(prefs), cwd=str(PROJECT_ROOT))
        if rc != 0:
            return rc
        if prefs["sim_type"] == "sim":
            _record_cpp_ext_meta(prefs["fw_ref"])

    need_aa, aa_reason, needs_configure = _autoaim_build_info(prefs["sim_type"])
    if need_aa:
        if not AUTOAIM_ROOT.is_dir():
            print(f"[错误] {aa_reason}", file=sys.stderr)
            return 1
        print(f"\n[编译] {aa_reason}")
        for acmd in _autoaim_build_cmds(needs_configure=needs_configure):
            rc = subprocess.call(acmd, cwd=str(AUTOAIM_ROOT))
            if rc != 0:
                return rc
        _record_autoaim_meta()

    cmd = _run_cmd(prefs, from_gui=False, has_display=has_display)
    backend_info = ""
    if prefs["sim_type"] in ("vision_hil", "hil"):
        backend = prefs["big_yaw_backend"]
        backend_name = "Hybrid MIT" if backend == "mit" else "NativeVelocity"
        backend_info = f"大Yaw 后端={backend} ({backend_name}, {fw_root.name})\n"
    print(f"\n[启动] {backend_info}{' '.join(cmd)}\n")

    def launch() -> int:
        # Forward launcher signals and wait for the child to finish writing its stats.
        proc = subprocess.Popen(cmd, cwd=str(PROJECT_ROOT))
        previous = {sig: signal.signal(sig, lambda signum, _: proc.send_signal(signum))
                    for sig in (signal.SIGTERM, signal.SIGINT)}
        try:
            return proc.wait()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)

    return _run_with_manifest(prefs, cmd, launch, lambda msg: print(msg, end="", flush=True))


def main() -> int:
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument("--tui", action="store_true")
    parser.add_argument("--autoaim-config")
    args, _ = parser.parse_known_args()
    prefs = _load_prefs()
    if args.autoaim_config is not None:
        prefs["autoaim_config"] = args.autoaim_config.strip()

    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    if has_display and not args.tui:
        try:
            return _run_gui(prefs)
        except Exception as exc:
            print(f"[launcher] GUI 不可用 ({exc})，自动切换终端交互菜单...", file=sys.stderr)
    try:
        return _run_tui(prefs)
    except (KeyboardInterrupt, EOFError):
        print("\n[launcher] 已取消启动。")
        return 0


if __name__ == "__main__":
    sys.exit(main())
