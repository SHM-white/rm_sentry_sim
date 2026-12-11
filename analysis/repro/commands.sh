#!/usr/bin/env bash
cd /home/shm-white/rm_sentry_sim
# 1: p0_manual_s1
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 8 --log-csv analysis/repro/out/p0_manual_s1.csv --start-mode manual --realism configs/realism.yaml --realism-scale 1
# 2: replay_s0
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_s0.csv --start-mode nav --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_s0.csv.replay.csv
# 3: replay_s1
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_s1.csv --start-mode nav --realism configs/realism.yaml --realism-scale 1 --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_s1.csv.replay.csv
# 4: replay_s2
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_s2.csv --start-mode nav --realism configs/realism.yaml --realism-scale 2 --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_s2.csv.replay.csv
# 5: sway_a0.15_f0.5_s0
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.15_f0.5_s0.csv --start-mode manual --scenario manual_sway --scenario-amp 0.15 --scenario-hz 0.5 --scenario-start 6 --scenario-dur 10
# 6: sway_a0.15_f0.5_s1
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.15_f0.5_s1.csv --start-mode manual --realism configs/realism.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.15 --scenario-hz 0.5 --scenario-start 6 --scenario-dur 10
# 7: sway_a0.15_f0.5_s2
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.15_f0.5_s2.csv --start-mode manual --realism configs/realism.yaml --realism-scale 2 --scenario manual_sway --scenario-amp 0.15 --scenario-hz 0.5 --scenario-start 6 --scenario-dur 10
# 8: sway_a0.2_f1.0_s0
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.2_f1.0_s0.csv --start-mode manual --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1.0 --scenario-start 6 --scenario-dur 10
# 9: sway_a0.2_f1.0_s1
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.2_f1.0_s1.csv --start-mode manual --realism configs/realism.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1.0 --scenario-start 6 --scenario-dur 10
# 10: sway_a0.2_f1.0_s2
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_a0.2_f1.0_s2.csv --start-mode manual --realism configs/realism.yaml --realism-scale 2 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1.0 --scenario-start 6 --scenario-dur 10
# 11: hold_s1_seed123
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s1_seed123.csv --start-mode manual --realism analysis/repro/configs/seed_123.yaml --realism-scale 1 --scenario manual_hold
# 12: hold_s1_seed456
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s1_seed456.csv --start-mode manual --realism analysis/repro/configs/seed_456.yaml --realism-scale 1 --scenario manual_hold
# 13: hold_s1_seed789
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s1_seed789.csv --start-mode manual --realism analysis/repro/configs/seed_789.yaml --realism-scale 1 --scenario manual_hold
# 14: hold_s2_seed123
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s2_seed123.csv --start-mode manual --realism analysis/repro/configs/seed_123.yaml --realism-scale 2 --scenario manual_hold
# 15: hold_s2_seed456
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s2_seed456.csv --start-mode manual --realism analysis/repro/configs/seed_456.yaml --realism-scale 2 --scenario manual_hold
# 16: hold_s2_seed789
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_s2_seed789.csv --start-mode manual --realism analysis/repro/configs/seed_789.yaml --realism-scale 2 --scenario manual_hold
# 17: replay_damped
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 25 --log-csv analysis/repro/out/replay_damped.csv --start-mode nav --realism analysis/repro/configs/replay_damped.yaml --realism-scale 1 --replay-csv data/real_runs/spinning_target_1796977276076.csv --replay-source mpc --delay-ms 0 --replay-log analysis/repro/out/replay_damped.csv.replay.csv
# 18: sway_big_friction_only
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_big_friction_only.csv --start-mode manual --realism analysis/repro/configs/big_friction_only.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1 --scenario-start 6 --scenario-dur 10
# 19: sway_big_lag_only
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 24 --log-csv analysis/repro/out/sway_big_lag_only.csv --start-mode manual --realism analysis/repro/configs/big_lag_only.yaml --realism-scale 1 --scenario manual_sway --scenario-amp 0.2 --scenario-hz 1 --scenario-start 6 --scenario-dur 10
# 20: hold_head_drift_pos
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_head_drift_pos.csv --start-mode manual --realism analysis/repro/configs/head_drift_pos.yaml --realism-scale 1 --scenario manual_hold
# 21: hold_head_drift_neg
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_head_drift_neg.csv --start-mode manual --realism analysis/repro/configs/head_drift_neg.yaml --realism-scale 1 --scenario manual_hold
# 22: hold_big_stiction_1nm
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_big_stiction_1nm.csv --start-mode manual --realism analysis/repro/configs/big_stiction_1nm.yaml --realism-scale 1 --scenario manual_hold
# 23: hold_big_can_10ms
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 60 --log-csv analysis/repro/out/hold_big_can_10ms.csv --start-mode manual --realism analysis/repro/configs/big_can_10ms.yaml --realism-scale 1 --scenario manual_hold
# 24: final_default_smoke
/home/shm-white/rm_sentry_sim/.venv/bin/python sim/run_hil.py --headless --no-panel --no-tty-keys --duration 6 --log-csv analysis/repro/out/final_default_smoke.csv --start-mode manual
/home/shm-white/rm_sentry_sim/.venv/bin/python analysis/repro/summarize.py
