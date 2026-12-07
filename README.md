# RoboMaster Dual-Yaw + Pitch Swerve Sentry MuJoCo Simulation

MuJoCo closed-loop simulation environment at `/home/shm-white/rm_sentry_sim`, reusing the production Zephyr C/C++ flight control algorithms from `/home/shm-white/skywalker_ws/skywalker_code` (compiled via `pybind11` into `_skywalker_ctrl`) and communicating with `/home/shm-white/RM2026-AutoAim` TinyMPC planners over a virtual PTY serial port using the exact 29B/43B `'AB'` CRC16 protocol.

## Project Initialization

```bash
cd ~/rm_sentry_sim
bash scripts/setup.sh
```

Set `WITH_MATPLOTLIB=1 bash scripts/setup.sh` if you want to use `sim/live_plot.py` or `tests/verify_all.py --plots`. If `skywalker_code` is located elsewhere, pass `SKYWALKER_ROOT=/path/to/skywalker_code`.

## Architecture
- **`models/sentry.xml`**: Placeholder classic 4-wheel swerve + `big_yaw` + `small_yaw` + `pitch` MJCF in unified right-handed FLU (`+X` forward, `+Y` left, `+Z` up) with hardware gear ratios, joint damping/frictionloss, mechanical limits, and 3 IMU sites (`imu_site`, `carrier_imu_site`, `chassis_imu_site`).
- **`cpp/skywalker_bridge.cpp`**: Directly compiles `skywalker_code` (`lib/control/*.c`, `dual_yaw_motion_allocator.cpp`, `head_imu_vision_controller.cpp`, `big_yaw_heading_follower.cpp`, `swerve.cpp`, `vision_ab_protocol.cpp`, and `include/robotics/vehicle/*.hpp`) into `sim/_skywalker_ctrl*.so`.
- **`sim/virtual_serial.py`**: Raw Linux PTY bridge (`/tmp/rm_sentry_mcu` <-> `/tmp/rm_sentry_mpc`) with runtime-adjustable FIFO delay queues (0~50 ms).
- **`sim/mpc_client.py`**: Standalone TinyMPC ADMM planner (`DT=0.01`, `HORIZON=100`, `HALF_HORIZON=50`) loading `Q/R/max_acc` from `/home/shm-white/RM2026-AutoAim/configs/sentry.yaml`.
- **`sim/visualizer.py` & `sim/telemetry.py`**: 3D MuJoCo overlays (color-coded forward/reverse muzzle trail, small-yaw limit fan, chassis dial) + UDP JSON stream (`127.0.0.1:9870`) for `sim/live_plot.py`, PlotJuggler (`configs/plotjuggler_sentry_sim.xml`), or Foxglove.
- **`tools/urdf_to_mjcf.py`**: Converts SolidWorks-exported `robot.urdf` + STL meshes (`balanceinertia="true"`) into a clean MJCF ready for `run_sim.py --model`.

## Quick Start
```bash
cd ~/rm_sentry_sim

# 1. Interactive 3D simulation with TinyMPC + variable-speed top spin + 10ms serial delay
.venv/bin/python sim/run_sim.py --with-mpc --traj rect --spin --delay-ms 10

# 2. Optional live Matplotlib curve dashboard (in a second terminal)
.venv/bin/python sim/live_plot.py

# 3. Connect real RM2026-AutoAim C++ binary directly:
#    Start sim without --with-mpc, and point RM2026-AutoAim's sentry.yaml com_port to /tmp/rm_sentry_mpc
.venv/bin/python sim/run_sim.py --mode mpc --spin --delay-ms 10

# 4. Run full 4-stage automated verification suite
.venv/bin/python tests/verify_all.py
```

## Viewer Hotkeys
| Key | Action |
|---|---|
| `P` / `Space` | Pause / Resume simulation |
| `R` | Reset simulation & C++ controller state |
| `T` | Toggle variable-speed top spin |
| `K` | Toggle Ideal Kinematics vs Real Dynamics |
| `F` | Toggle axis-coupling & velocity feedforward |
| `L` | Toggle mechanical & software joint limits |
| `M` | Cycle mode (`VISION_MPC` -> `FIXED_TARGET` -> `CRUISE_SCAN`) |
| `[` / `]` | Decrease / Increase serial FIFO delay by 5 ms |

## SolidWorks URDF Replacement
```bash
.venv/bin/python tools/urdf_to_mjcf.py --urdf /path/to/robot.urdf --meshdir /path/to/meshes --output models/sentry_cad.xml
.venv/bin/python sim/run_sim.py --model models/sentry_cad.xml --with-mpc
```
