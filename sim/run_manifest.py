"""Build identities and experiment records for the simulation launcher."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shlex
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

SOURCE_SUBPATHS = ("applications", "include", "lib", "boards", "zephyr", "CMakeLists.txt", "Kconfig", "west.yml")
VISION_DIRS = ("src", "tasks", "io", "tools", "calibration", "include")
VISION_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hpp", ".cmake"}
DEFAULT_RUNS_DIR = Path(__file__).resolve().parents[1] / "data" / "runs"


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _git(repo: Path, *args: str) -> bytes:
    return subprocess.check_output(
        ["git", "-C", str(repo), *args], env={**os.environ, "GIT_OPTIONAL_LOCKS": "0"},
        stderr=subprocess.DEVNULL,
    )


def _revision(repo: Path) -> dict[str, str]:
    return {
        "head_sha": _git(repo, "rev-parse", "HEAD").decode().strip(),
        "short_sha": _git(repo, "rev-parse", "--short", "HEAD").decode().strip(),
        "branch": os.fsdecode(_git(repo, "rev-parse", "--abbrev-ref", "HEAD")).strip(),
    }


def compute_repo_brief(repo_dir: Path) -> dict[str, Any]:
    try:
        revision = _revision(repo_dir)
        status = _git(repo_dir, "status", "--porcelain=v1", "--untracked-files=normal")
        return {**revision, "dirty": bool(status)}
    except (OSError, subprocess.CalledProcessError):
        # A source distribution may have no Git metadata.
        return {"head_sha": None, "short_sha": None, "branch": None, "dirty": None}


def compute_worktree_state(repo_dir: Path) -> dict[str, Any]:
    revision = _revision(repo_dir)
    status = _git(repo_dir, "status", "--porcelain=v1", "--untracked-files=normal", "-z", "--no-renames")
    tracked = {
        os.fsdecode(entry[3:]) for entry in status.split(b"\0")
        if entry and not entry.startswith(b"?? ")
    }
    # Include removed source roots too, even if the last file was deleted.
    roots = {name for name in SOURCE_SUBPATHS if (repo_dir / name).exists()}
    roots.update(name.split("/", 1)[0] for name in tracked)
    paths = [name for name in SOURCE_SUBPATHS if name in roots]
    changed = {name for name in tracked if name.split("/", 1)[0] in paths}
    digest = hashlib.sha256()
    if paths:
        digest.update(_git(repo_dir, "diff", "--binary", "--no-renames", "HEAD", "--", *paths))
        others = _git(repo_dir, "ls-files", "--others", "--exclude-standard", "-z", "--", *paths)
        for raw in sorted(filter(None, others.split(b"\0"))):
            name = os.fsdecode(raw)
            path = repo_dir / name
            if path.is_symlink():
                checksum = hashlib.sha256(os.fsencode(os.readlink(path))).digest()
            elif path.is_file():
                checksum = bytes.fromhex(file_sha256(path))
            else:
                continue
            changed.add(name)
            digest.update(raw + b"\0" + checksum)
    return {
        **revision, "dirty": bool(changed),
        "fingerprint": digest.hexdigest()[:12] if changed else "clean",
        "changed_files": sorted(changed)[:50],
    }


def compute_hil_module_fingerprint(hil_module_dir: Path) -> str:
    if not hil_module_dir.is_dir():
        return "missing"
    paths = []
    for root, dirs, files in os.walk(hil_module_dir):
        dirs[:] = [d for d in dirs if d not in {"build", "__pycache__"}]
        for name in files:
            path = Path(root) / name
            if path.suffix != ".pyc" and not path.is_symlink() and path.is_file():
                paths.append(path.relative_to(hil_module_dir).as_posix())
    digest = hashlib.sha256()
    for rel in sorted(paths):
        digest.update(os.fsencode(rel) + b"\0")
        digest.update(bytes.fromhex(file_sha256(hil_module_dir / rel)))
    return digest.hexdigest()[:12]


def binary_info(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {"path": str(path), "exists": False}
    st = path.stat()
    return {"path": str(path), "exists": True, "size": st.st_size,
            "mtime": st.st_mtime, "sha256": file_sha256(path)}


def _vision_sources(root: Path):
    cmake = root / "CMakeLists.txt"
    if cmake.is_file():
        yield cmake
    for name in VISION_DIRS:
        directory = root / name
        if directory.is_dir():
            for path in sorted(directory.rglob("*")):
                if (path.name == "CMakeLists.txt" or path.suffix in VISION_SUFFIXES) and path.is_file():
                    yield path


def autoaim_source_fingerprint(root: Path) -> str:
    """Include the source inventory so deletions also invalidate a previous build."""
    digest = hashlib.sha256()
    for path in _vision_sources(root):
        st = path.stat()
        digest.update(os.fsencode(path.relative_to(root).as_posix()) + b"\0")
        digest.update(f"{st.st_mtime_ns}:{st.st_size}\n".encode())
    return digest.hexdigest()[:12]


def autoaim_build_status(autoaim_root: Path, autoaim_bin: Path, meta_path: Path) -> tuple[bool, str, bool]:
    if not autoaim_root.is_dir():
        return True, f"companion vision repo missing: {autoaim_root}", True
    build = autoaim_root / "build"
    cache = build / "CMakeCache.txt"
    is_release = cache.is_file() and "CMAKE_BUILD_TYPE:STRING=Release" in cache.read_text(
        encoding="utf-8", errors="ignore"
    ).splitlines()
    has_build_file = (build / "Makefile").is_file() or (build / "build.ninja").is_file()
    if not autoaim_bin.is_file():
        return True, "auto_aim_debug_mpc missing, will build", not (is_release and has_build_file)
    if not is_release or not has_build_file:
        return True, "build config is not Release or missing generator file, will reconfigure", True

    mtime = autoaim_bin.stat().st_mtime
    updated = None
    for path in _vision_sources(autoaim_root):
        if path.stat().st_mtime > mtime + 1e-3:
            rel = path.relative_to(autoaim_root).as_posix()
            if path.name == "CMakeLists.txt" or path.suffix == ".cmake":
                return True, f"source updated: {rel}", True
            updated = updated or rel
    if updated:
        return True, f"source updated: {updated}", False

    meta = read_metadata(meta_path)
    if meta.get("head_sha") and meta["head_sha"] != compute_repo_brief(autoaim_root)["head_sha"]:
        return True, "vision repo commit changed, will run incremental build", False
    if meta.get("fingerprint") and meta["fingerprint"] != autoaim_source_fingerprint(autoaim_root):
        return True, "vision sources changed, will run incremental build", False
    return False, "companion vision binary up to date (Release)", False


def read_metadata(path: Path) -> dict[str, Any]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def write_json_atomic(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = tempfile.NamedTemporaryFile(dir=path.parent, mode="w", encoding="utf-8", delete=False)
    try:
        with tmp:
            json.dump(data, tmp, indent=2, ensure_ascii=False)
            tmp.write("\n")
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def create_run_manifest(
    runs_dir: Path, *, sim_type: str, fw_ref: str, command: list[str], prefs: dict[str, Any],
    project_root: Path, firmware_meta: dict[str, Any], realism_file: Path | None = None,
    autoaim_root: Path | None = None, autoaim_bin: Path | None = None,
) -> Path:
    now = datetime.now(timezone.utc)
    base = f"{now:%Y%m%d_%H%M%S}_{sim_type}_{fw_ref}".replace("/", "_")
    run_dir = runs_dir / base
    suffix = 0
    while True:
        try:
            run_dir.mkdir(parents=True)
            break
        except FileExistsError:
            suffix += 1
            run_dir = runs_dir / f"{base}_{suffix}"

    data = {
        "schema": "sim-run-manifest-v1", "run_id": run_dir.name, "started_at": now.isoformat(),
        "sim_type": sim_type, "fw_ref": fw_ref, "command": command, "prefs": prefs,
        "realism_profile": prefs.get("realism_profile"),
        "realism_file": str(realism_file) if realism_file else None,
        "realism_sha256": file_sha256(realism_file) if realism_file and realism_file.is_file() else None,
        "sim_repo": compute_repo_brief(project_root), "firmware": dict(firmware_meta),
        "status": "running",
    }
    if sim_type == "vision_hil":
        companion = compute_repo_brief(autoaim_root) if autoaim_root else {}
        if autoaim_bin:
            companion["binary"] = binary_info(autoaim_bin)
        data["autoaim"] = companion
    manifest_path = run_dir / "manifest.json"
    write_json_atomic(manifest_path, data)
    return manifest_path


def _summary(data: dict[str, Any]) -> dict[str, Any]:
    keys = ("run_id", "started_at", "sim_type", "fw_ref", "realism_profile", "exit_code", "duration_s")
    firmware = data["firmware"]
    return {**{key: data.get(key) for key in keys}, "fw_sha": firmware.get("head_sha"),
            "fw_fingerprint": firmware.get("worktree_fingerprint")}


def finalize_run_manifest(
    manifest_path: Path, *, exit_code: int, duration_s: float,
    stats_path: Path | None = None, started_wall: float | None = None,
) -> dict[str, Any]:
    data = json.loads(manifest_path.read_text(encoding="utf-8"))
    data.update(finished_at=datetime.now(timezone.utc).isoformat(), duration_s=duration_s,
                exit_code=exit_code, status="completed" if exit_code == 0 else "failed")
    if stats_path and stats_path.is_file() and (started_wall is None or stats_path.stat().st_mtime >= started_wall - 1.0):
        try:
            data["stats"] = json.loads(stats_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            data["stats_error"] = str(exc)
    write_json_atomic(manifest_path, data)
    with (manifest_path.parent.parent / "index.jsonl").open("a", encoding="utf-8") as index:
        index.write(json.dumps(_summary(data), ensure_ascii=False) + "\n")
    return data


def compare_runs(run_a: dict[str, Any], run_b: dict[str, Any]) -> dict[str, Any]:
    firmware = ("fw_ref", "firmware.head_sha", "firmware.worktree_fingerprint", "firmware.worktree_dirty")
    realism = ("realism_profile", "realism_sha256")
    differences = {}

    def value(run, key):
        for part in key.split("."):
            run = (run or {}).get(part)
        return run

    for key in (*firmware, *realism, "sim_type", "sim_repo.head_sha", "autoaim.binary.sha256", "exit_code", "duration_s"):
        a, b = value(run_a, key), value(run_b, key)
        if a != b:
            differences[key] = {"a": a, "b": b}
    prefs_a, prefs_b = run_a.get("prefs", {}), run_b.get("prefs", {})
    for key in sorted(prefs_a.keys() | prefs_b.keys()):
        if key not in prefs_a or key not in prefs_b or prefs_a[key] != prefs_b[key]:
            differences[f"prefs.{key}"] = {"a": prefs_a.get(key), "b": prefs_b.get(key)}
    return {"differences": differences, "same_firmware": differences.keys().isdisjoint(firmware),
            "same_realism": differences.keys().isdisjoint(realism), "same_prefs": prefs_a == prefs_b}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worktree-info", type=Path)
    parser.add_argument("--hil-module", type=Path)
    parser.add_argument("--write-fw-meta", type=Path)
    for name in ("ref", "sha", "full-sha", "source-dir", "head-sha", "fingerprint", "changed-files-json", "hil-fp"):
        parser.add_argument("--" + name)
    parser.add_argument("--dirty", choices=("0", "1"))
    parser.add_argument("--pristine", choices=("0", "1"))
    parser.add_argument("--gimbal-exe", type=Path)
    parser.add_argument("--chassis-exe", type=Path)
    commands = parser.add_subparsers(dest="action")
    for action in ("list", "show", "compare", "repro-cmd"):
        cmd = commands.add_parser(action)
        cmd.add_argument("--runs-dir", type=Path, default=DEFAULT_RUNS_DIR)
        if action == "compare":
            cmd.add_argument("run_a")
            cmd.add_argument("run_b")
        elif action != "list":
            cmd.add_argument("run_id")
    args = parser.parse_args()

    if args.worktree_info:
        result = compute_worktree_state(args.worktree_info)
        result["hil_module_fingerprint"] = compute_hil_module_fingerprint(args.hil_module) if args.hil_module else "missing"
        print(json.dumps(result))
    elif args.hil_module:
        print(compute_hil_module_fingerprint(args.hil_module))
    elif args.write_fw_meta:
        for key, val in vars(args).items():
            if val is None and key not in {"action", "worktree_info", "hil_module"}:
                parser.error(f"--{key.replace('_', '-')} is required with --write-fw-meta")
        write_json_atomic(args.write_fw_meta, {
            "ref": args.ref, "sha": args.sha, "full_sha": args.full_sha, "source_dir": args.source_dir,
            "built_at": datetime.now(timezone.utc).isoformat(timespec="seconds"), "head_sha": args.head_sha,
            "worktree_dirty": args.dirty == "1", "worktree_fingerprint": args.fingerprint,
            "worktree_changed_files": json.loads(args.changed_files_json), "hil_module_fingerprint": args.hil_fp,
            "pristine": args.pristine == "1", "binaries": {
                "sentry_gimbal": binary_info(args.gimbal_exe), "sentry_chassis": binary_info(args.chassis_exe),
            },
        })
    elif args.action == "list":
        for path in sorted(args.runs_dir.glob("*/manifest.json")):
            data = json.loads(path.read_text(encoding="utf-8"))
            print(json.dumps({**_summary(data), "status": data["status"]}, ensure_ascii=False))
    elif args.action:
        def load(run_id: str) -> dict[str, Any]:
            path = args.runs_dir / run_id / "manifest.json"
            if Path(run_id).name != run_id or run_id == ".." or not path.is_file():
                parser.error(f"unknown run: {run_id}")
            return json.loads(path.read_text(encoding="utf-8"))

        if args.action == "repro-cmd":
            print(shlex.join(load(args.run_id)["command"]))
        else:
            result = compare_runs(load(args.run_a), load(args.run_b)) if args.action == "compare" else load(args.run_id)
            print(json.dumps(result, indent=2, ensure_ascii=False))
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
