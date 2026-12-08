# RoboMaster Dual-Yaw + Pitch Swerve Sentry MuJoCo Simulation

MuJoCo closed-loop simulation environment at `/home/shm-white/rm_sentry_sim`, running **both real Zephyr firmware binaries** (`sentry_gimbal` + `sentry_chassis` from `/home/shm-white/skywalker_ws/skywalker_code` compiled for `native_sim/native/64`) directly against MuJoCo physics and `/home/shm-white/RM2026-AutoAim` over virtual serial PTYs.

The MuJoCo HIL Zephyr drivers live in `hil_module/` inside this repository, so `build_firmware.sh` and `setup.sh` can build **unmodified `main`, `dev`, or any git ref** of `skywalker_code` via read-only `git archive` without modifying the `skywalker_code` working tree.

## 0. One-Click Interactive Launcher (Recommended — Zero CLI Flags)

```bash
cd ~/rm_sentry_sim
./start.sh
```

Opens a graphical interactive launcher (or falls back to an interactive terminal menu over SSH) where you can choose the firmware branch (`main` / `dev` / `worktree`), HIL vs Direct C++ mode, startup RC mode, TinyMPC trajectory, serial delay, and start/stop or rebuild firmware with one click.

## 1. Manual CLI Initialization & Firmware Build (Optional)

```bash
cd ~/rm_sentry_sim

# Build _skywalker_ctrl C++ extension from skywalker_code 'main' (or --ref dev / --ref worktree)
bash scripts/setup.sh --ref main

# Compile real Zephyr sentry_gimbal & sentry_chassis ELFs from 'main' (default)
bash scripts/build_firmware.sh --ref main

# Switch back to 'dev' anytime for A/B comparison:
# bash scripts/build_firmware.sh --ref dev
```

## 2. Run Full Dual-Board Firmware HIL Simulation (Recommended)

```bash
cd ~/rm_sentry_sim

# Launch real sentry_gimbal + sentry_chassis + MuJoCo + TinyMPC + floating Control Pad
.venv/bin/python sim/run_hil.py --with-mpc --traj rect --delay-ms 10

# Start directly in Manual mode
.venv/bin/python sim/run_hil.py --start-mode manual
```

### Zero-Conflict Controls (Why MuJoCo shortcuts no longer interfere)

MuJoCo's 3D viewer permanently reserves `A-Z`, `0-5`, `Space`, `[`, `]`, `Left/Right`, and `F1-F5`. To prevent wireframe/floor-hide/inertia-box/camera conflicts, `run_hil.py` and `run_sim.py` provide **three conflict-free control paths** simultaneously:

1. **Floating Control Pad Window (Recommended, auto-launched; disable with `--no-panel`)**:
   - Focus the Control Pad window or click its buttons — **zero MuJoCo shortcut interference**!
   - Supports true **press-and-hold** `WASD` (chassis) and `IJKL` / Arrow keys (gimbal aim), plus `1-5`, `T` (Spin), `F` (Fire), `X` (Stop All), `Space`/`P` (Pause), `R` (Reset), `[`/`]` (Vision delay).
2. **Terminal Direct Keys (focus the launching terminal; disable with `--no-tty-keys`)**:
   - Same familiar keys (`1-5`, `WASD`, `IJKL`, `X`/`0` Stop, `T`, `F`, `Space`/`P`, `R`, `[`/`]`) without touching the MuJoCo window.
3. **MuJoCo 3D Window (Strictly Conflict-Free Keys Only)**:

| 3D Window Key | HIL Action (`run_hil.py`) | Direct Sim Action (`run_sim.py`) |
|---|---|---|
| `F6` / `F7` / `F8` / `F9` / `F10` | `Safe` / `Manual` / `Nav` / `Cruise` / `Cruise+Spin` | `Mode` / `Spin` / `FF` / `Limits` / `Ideal/Real` |
| `6` / `7` | Toggle Spin / Toggle Fire | Toggle Spin / Toggle Feedforward |
| `8` / `9` | Vision delay `-5ms` / `+5ms` | Vision delay `-5ms` / `+5ms` |
| `F11` / `F12` | Pause-Resume / Reset physics | Pause-Resume / Reset physics |
| `Numpad 8/2/4/6` | Chassis Forward / Back / Left / Right | Chassis Forward / Back / Left / Right |
| `Numpad 7/9` & `Up/Down` (or `KP +/-`) | Gimbal Yaw Left/Right & Pitch Up/Down | — |
| `Numpad 5` / `Delete` / `End` | Stop all manual motion & aim | Stop chassis motion |
| `Numpad 0` / `Numpad .` | Toggle Spin / Toggle Fire | — |

## 3. Connect Real `RM2026-AutoAim` Upper Computer
Run `sim/run_hil.py` without `--with-mpc` and set `com_port: "/tmp/rm_sentry_mpc"` in `RM2026-AutoAim/configs/sentry.yaml` (see `configs/rm2026_autoaim_sentry_sim.yaml`). Navigation commands can likewise be sent to `/tmp/rm_sentry_nav`.

## 4. SolidWorks URDF Replacement
```bash
.venv/bin/python tools/urdf_to_mjcf.py --urdf /path/to/robot.urdf --meshdir /path/to/meshes --output models/sentry_cad.xml
.venv/bin/python sim/run_hil.py --model models/sentry_cad.xml --with-mpc
```
