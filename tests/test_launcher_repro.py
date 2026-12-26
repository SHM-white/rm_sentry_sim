from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT / "sim"))

import launcher
import run_manifest


def _git(repo: Path, *args: str) -> str:
    return subprocess.check_output(["git", "-C", str(repo), *args], text=True).strip()


def _init_temp_fw_repo(tmp_path: Path) -> Path:
    repo = tmp_path / "fw"
    (repo / "lib").mkdir(parents=True)
    (repo / "docs").mkdir(parents=True)
    (repo / "lib" / "ctrl.cpp").write_text("int k = 1;\n", encoding="utf-8")
    (repo / "docs" / "note.md").write_text("hello\n", encoding="utf-8")
    _git(repo, "init")
    _git(repo, "config", "user.email", "test@example.com")
    _git(repo, "config", "user.name", "Test")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "initial")
    return repo


def test_consecutive_uncommitted_edits_change_fingerprint_and_trigger_rebuild(tmp_path: Path, monkeypatch) -> None:
    repo = _init_temp_fw_repo(tmp_path)
    build_fw = tmp_path / "build_fw"
    hil_dir = tmp_path / "hil_module"
    hil_dir.mkdir()
    (hil_dir / "module.conf").write_text("CONFIG_FOO=y\n", encoding="utf-8")
    gimbal_exe = build_fw / "sentry_gimbal" / "zephyr" / "zephyr.exe"
    chassis_exe = build_fw / "sentry_chassis" / "zephyr" / "zephyr.exe"
    gimbal_exe.parent.mkdir(parents=True)
    chassis_exe.parent.mkdir(parents=True)
    gimbal_exe.write_bytes(b"g1")
    chassis_exe.write_bytes(b"c1")

    monkeypatch.setattr(launcher, "SKYWALKER_CODE", repo)
    monkeypatch.setattr(launcher, "BUILD_FW", build_fw)
    monkeypatch.setattr(launcher, "META_FILE", build_fw / "firmware_meta.json")
    monkeypatch.setattr(launcher, "HIL_MODULE_DIR", hil_dir)

    def record_meta(state: dict) -> None:
        run_manifest.write_json_atomic(
            launcher.META_FILE,
            {
                "ref": "worktree",
                "sha": f"{state['short_sha']}+wt:{state['fingerprint']}",
                "full_sha": f"{state['head_sha']}+worktree:{state['fingerprint']}",
                "source_dir": str(repo),
                "built_at": "2026-12-27T00:00:00+00:00",
                "head_sha": state["head_sha"],
                "worktree_dirty": state["dirty"],
                "worktree_fingerprint": state["fingerprint"],
                "worktree_changed_files": state["changed_files"],
                "hil_module_fingerprint": run_manifest.compute_hil_module_fingerprint(hil_dir),
                "binaries": {
                    "sentry_gimbal": run_manifest.binary_info(gimbal_exe),
                    "sentry_chassis": run_manifest.binary_info(chassis_exe),
                },
            },
        )

    # Clean state built once -> reused when nothing changed.
    clean = run_manifest.compute_worktree_state(repo)
    assert clean["dirty"] is False
    assert clean["fingerprint"] == "clean"
    record_meta(clean)
    assert launcher._needs_build("hil", "worktree", False)[0] is False

    # Edit #1 (no commit) -> same HEAD, new fingerprint -> must rebuild!
    (repo / "lib" / "ctrl.cpp").write_text("int k = 2;\n", encoding="utf-8")
    wt1 = run_manifest.compute_worktree_state(repo)
    assert wt1["head_sha"] == clean["head_sha"]
    assert wt1["dirty"] is True
    assert wt1["fingerprint"] != clean["fingerprint"]
    assert launcher._needs_build("hil", "worktree", False)[0] is True
    record_meta(wt1)
    assert launcher._needs_build("hil", "worktree", False)[0] is False

    # Edit #2 (no commit) -> STILL same HEAD, DIFFERENT fingerprint -> must rebuild!
    (repo / "lib" / "ctrl.cpp").write_text("int k = 3;\n", encoding="utf-8")
    wt2 = run_manifest.compute_worktree_state(repo)
    assert wt2["head_sha"] == wt1["head_sha"]
    assert wt2["fingerprint"] != wt1["fingerprint"]
    assert launcher._needs_build("hil", "worktree", False)[0] is True

    # Docs-only edit must not change firmware fingerprint once ctrl.cpp matches.
    record_meta(wt2)
    (repo / "docs" / "note.md").write_text("updated doc\n", encoding="utf-8")
    assert run_manifest.compute_worktree_state(repo)["fingerprint"] == wt2["fingerprint"]
    assert launcher._needs_build("hil", "worktree", False)[0] is False


def test_autoaim_build_status_detects_updated_source_without_reconfigure(tmp_path: Path) -> None:
    aa = tmp_path / "vision"
    (aa / "build").mkdir(parents=True)
    (aa / "src").mkdir(parents=True)
    (aa / "build" / "CMakeCache.txt").write_text("CMAKE_BUILD_TYPE:STRING=Release\n", encoding="utf-8")
    (aa / "build" / "Makefile").write_text("all:\n", encoding="utf-8")
    bin_path = aa / "build" / "auto_aim_debug_mpc"
    src_path = aa / "src" / "main.cpp"
    src_path.write_text("int main(){return 0;}\n", encoding="utf-8")
    bin_path.write_bytes(b"elf")
    old = time.time() - 10
    os.utime(src_path, (old, old))
    os.utime(bin_path, (old + 2, old + 2))
    meta = tmp_path / "autoaim_meta.json"

    assert run_manifest.autoaim_build_status(aa, bin_path, meta) == (
        False, "companion vision binary up to date (Release)", False
    )

    # Touch C++ source newer than binary -> incremental rebuild (needs_configure=False).
    now = time.time()
    os.utime(src_path, (now, now))
    need, reason, need_cfg = run_manifest.autoaim_build_status(aa, bin_path, meta)
    assert need is True
    assert "src/main.cpp" in reason
    assert need_cfg is False

    # Touch CMakeLists.txt newer than binary -> reconfigure required.
    cmake_path = aa / "CMakeLists.txt"
    cmake_path.write_text("cmake_minimum_required(VERSION 3.20)\n", encoding="utf-8")
    os.utime(cmake_path, (now + 2, now + 2))
    need, _, need_cfg = run_manifest.autoaim_build_status(aa, bin_path, meta)
    assert need is True
    assert need_cfg is True


def test_run_manifest_create_finalize_and_compare(tmp_path: Path) -> None:
    runs_dir = tmp_path / "runs"
    realism = tmp_path / "realism.yaml"
    realism.write_text("scale: 1.0\n", encoding="utf-8")
    stats = tmp_path / "stats.json"
    stats.write_text(json.dumps({"hits": 5}), encoding="utf-8")

    m1 = run_manifest.create_run_manifest(
        runs_dir, sim_type="hil", fw_ref="worktree", command=["python3", "sim/run_hil.py"],
        prefs={"realism_profile": "gimbal_real", "camera_fps": 100},
        project_root=PROJECT_ROOT,
        firmware_meta={"head_sha": "abc", "worktree_fingerprint": "111111111111", "worktree_dirty": True},
        realism_file=realism,
    )
    d1 = run_manifest.finalize_run_manifest(m1, exit_code=0, duration_s=1.5, stats_path=stats)
    assert d1["status"] == "completed"
    assert d1["stats"] == {"hits": 5}

    m2 = run_manifest.create_run_manifest(
        runs_dir, sim_type="hil", fw_ref="worktree", command=["python3", "sim/run_hil.py"],
        prefs={"realism_profile": "gimbal_real", "camera_fps": 60},
        project_root=PROJECT_ROOT,
        firmware_meta={"head_sha": "abc", "worktree_fingerprint": "222222222222", "worktree_dirty": True},
        realism_file=realism,
    )
    d2 = run_manifest.finalize_run_manifest(m2, exit_code=0, duration_s=2.0)

    diff = run_manifest.compare_runs(d1, d2)
    assert diff["same_firmware"] is False
    assert diff["same_realism"] is True
    assert diff["same_prefs"] is False
    assert "firmware.worktree_fingerprint" in diff["differences"]
    assert "prefs.camera_fps" in diff["differences"]
    index_lines = (runs_dir / "index.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(index_lines) == 2


def test_launcher_default_prefs_and_run_cmd() -> None:
    prefs = launcher._load_prefs()
    cmd = launcher._run_cmd(prefs, from_gui=False, has_display=False)
    assert isinstance(cmd, list) and len(cmd) >= 2
    assert prefs["sim_type"] in ("vision_hil", "hil", "sim")

