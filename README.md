# RoboMaster Dual-Yaw + Pitch Swerve Sentry MuJoCo Simulation

MuJoCo closed-loop simulation environment at `/home/shm-white/rm_sentry_sim`, running **both real Zephyr firmware binaries** (`sentry_gimbal` + `sentry_chassis` from `/home/shm-white/skywalker_ws/skywalker_code` compiled for `native_sim/native/64`) directly against MuJoCo physics and `/home/shm-white/RM2026-AutoAim` over virtual serial PTYs.

Whenever you edit `skywalker_code`, run `bash scripts/build_firmware.sh` — the simulation and real STM32 firmware execute the exact same `applications/sentry_gimbal/src/main.cpp` and `applications/sentry_chassis/src/main.cpp`!

## 1. Initialization & Firmware Build

```bash
cd ~/rm_sentry_sim

# Install Python deps & optional pybind11 bridge
bash scripts/setup.sh

# Compile real Zephyr sentry_gimbal & sentry_chassis ELFs for native_sim
bash scripts/build_firmware.sh
```

## 2. Run Full Dual-Board Firmware HIL Simulation (Recommended)

```bash
cd ~/rm_sentry_sim

# Launch real sentry_gimbal + sentry_chassis + MuJoCo + TinyMPC (Cruise+Spin+AutoAim after 2.2s IMU calibration)
.venv/bin/python sim/run_hil.py --with-mpc --traj rect --delay-ms 10

# Start directly in Manual mode (WASD + IJKL + T spin + F fire)
.venv/bin/python sim/run_hil.py --start-mode manual
```

### HIL Viewer Hotkeys (Full Behavior Control via Real DR16 + CommandArbiter)
| Key | Action |
|---|---|
| `1` / `2` / `3` / `4` / `5` | Switch RC Mode: `Safe` / `Manual` / `Nav+AutoAim` / `Cruise` / `Cruise+Spin` |
| `W` / `A` / `S` / `D` | Toggle Chassis Forward / Left / Back / Right (in `Manual` mode) |
| `I` / `K` / `J` / `L` | Toggle Gimbal Pitch / Yaw manual rate (in `Manual` mode) |
| `T` | Toggle Top-Spin (`Manual` right-Down or `Cruise` <-> `Cruise+Spin`) |
| `F` | Toggle Fire / Friction wheels (`Manual` mode) |
| `P` / `Space` | Pause / Resume physics |
| `R` | Reset physics |
| `[` / `]` | Decrease / Increase Vision serial RX FIFO delay by 5 ms |

## 3. Connect Real `RM2026-AutoAim` Upper Computer
Run `sim/run_hil.py` without `--with-mpc` and set `com_port: "/tmp/rm_sentry_mpc"` in `RM2026-AutoAim/configs/sentry.yaml` (see `configs/rm2026_autoaim_sentry_sim.yaml`). Navigation commands can likewise be sent to `/tmp/rm_sentry_nav`.

## 4. SolidWorks URDF Replacement
```bash
.venv/bin/python tools/urdf_to_mjcf.py --urdf /path/to/robot.urdf --meshdir /path/to/meshes --output models/sentry_cad.xml
.venv/bin/python sim/run_hil.py --model models/sentry_cad.xml --with-mpc
```
