#!/usr/bin/env python3
"""Two-stage replay alignment on logged wall time, avoiding periodic cycle aliases."""
import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from compare_replay import read_csv, column, spectrum, error_deg, rms


def compare(real_path, sim_path, lo=2.0, hi=20.0):
    real, sim = read_csv(real_path), read_csv(sim_path)
    replay_path = Path(str(sim_path) + '.replay.csv')
    replay = read_csv(replay_path)
    anchor = json.loads(Path(str(replay_path) + '.clock.json').read_text())['telemetry_monotonic_s']
    st, wt = column(sim, 't'), column(sim, 'sim_wall_ms') / 1000
    rt = column(real, 't_s')
    origin = rt[0]
    rt -= origin
    first_wall = float(replay[0]['monotonic_s']) - anchor
    first_real = float(replay[0]['row_t']) - origin
    coarse = first_wall - first_real
    coarse_sim = float(np.interp(first_wall, wt, st)) - first_real
    sy = np.rad2deg(np.unwrap(column(sim, 'head_yaw')))
    sv = np.rad2deg(column(sim, 'head_yaw_rate'))
    sp = np.rad2deg(column(sim, 'head_pitch'))
    ry = np.rad2deg(np.unwrap(np.deg2rad(column(real, 'yaw_rx_deg'))))
    rv = column(real, 'yaw_rx_vel_dps')
    # Same real interval in all runs; excludes first 2 s of replay acquisition.
    hi = min(hi, rt[-1], wt[-1] - coarse - .15)
    grid = np.arange(lo, hi, .01)
    real_vel = np.interp(grid, rt, rv)
    lags = np.arange(-150, 151) / 1000
    def corr(lag):
        values = np.interp(grid + coarse + lag, wt, sv)
        return float(np.corrcoef(values, real_vel)[0, 1])
    scores = np.array([corr(lag) for lag in lags])
    best = int(np.argmax(scores))
    peaks = [i for i in range(1, len(scores)-1) if scores[i] >= scores[i-1] and scores[i] > scores[i+1]]
    alternatives = [i for i in peaks + [0, len(scores)-1] if abs(lags[i] - lags[best]) >= .10]
    second = max((float(scores[i]) for i in alternatives), default=None)
    lag = float(lags[best])
    query = grid + coarse + lag
    sim_yaw, sim_vel, sim_pitch = [np.interp(query, wt, a) for a in (sy, sv, sp)]
    real_yaw = np.interp(grid, rt, ry)
    real_pitch = np.interp(grid, rt, column(real, 'pitch_rx_deg'))
    ref = np.interp(grid, rt, column(real, 'yaw_ref_deg'))
    cmd = np.interp(grid, rt, column(real, 'yaw_mpc_deg'))
    # Compare tracking errors against what was actually sent at this wall time.
    # Correlation fine lag aligns responses; it must not erase plant latency
    # from command/reference errors by shifting their target backwards too.
    send_wall = column(replay, 'monotonic_s') - anchor
    sent_index = np.clip(np.searchsorted(send_wall, query, side='right')-1, 0, len(replay)-1)
    sent_real_t = column(replay, 'row_t')[sent_index] - origin
    sent_cmd = np.rad2deg(column(replay, 'yaw')[sent_index])
    sent_ref = np.interp(sent_real_t, rt, column(real, 'yaw_ref_deg'))
    sim_error, real_error = error_deg(sent_ref, sim_yaw), error_deg(ref, real_yaw)
    bands, freqs = spectrum(sim_vel)
    rbands, rfreqs = spectrum(real_vel)
    def metric(a, b):
        return {'sim': float(a), 'real': float(b)}
    sim_t_query = np.interp(query, wt, st)
    report = {
        'alignment': {
            'method': 'first actual send monotonic timestamp + sim_wall_ms, then +/-0.15 s wall-time correlation',
            'first_send_wall_s': first_wall, 'first_send_real_relative_s': first_real,
            'coarse_wall_offset_s': coarse, 'coarse_sim_offset_s': coarse_sim,
            'fine_lag_s': lag, 'correlation': float(scores[best]), 'secondary_candidate': second,
            'margin_percent': 100 * (scores[best]-second)/abs(scores[best]) if second is not None else None,
            'secondary_definition': 'strongest other local maximum or search boundary, >=0.10 s from main; constrained window only',
            'at_boundary': best in (0, len(scores)-1), 'real_interval_s': [float(grid[0]), float(grid[-1])],
            'sim_interval_s': [float(sim_t_query[0]), float(sim_t_query[-1])],
            'sim_minus_wall_range_s': [float(np.min(st-wt)), float(np.max(st-wt))],
            'time_mapping': 'each query interpolates logged wall->sim times; no drift assumed constant',
            'sent_frames': len(replay), 'samples': len(grid)},
        'yaw_std_deg': metric(np.std(sim_yaw), np.std(real_yaw)),
        'yaw_vel_std_dps': metric(np.std(sim_vel), np.std(real_vel)),
        'ref_rx_rms_deg': metric(rms(sim_error), rms(real_error)),
        'cmd_rx_rms_deg': metric(rms(error_deg(sent_cmd, sim_yaw)), rms(error_deg(cmd, real_yaw))),
        'common_target_aligned_ref_rms_deg': metric(rms(error_deg(ref, sim_yaw)), rms(real_error)),
        'yaw_vel_band_rms_dps': {'sim': bands, 'real': rbands},
        'dominant_freqs_hz': {'sim': freqs, 'real': rfreqs},
        'pitch_mean_deg': metric(np.mean(sim_pitch), np.mean(real_pitch)),
        'yaw_peak_to_peak_deg': metric(np.ptp(sim_yaw), np.ptp(real_yaw)),
        'metric_note': 'responses from telemetry; same real [2,20) s; sim errors use actual sent command/associated ref at query wall time; band RMS, not squared energy',
    }
    fig, axes = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
    for ax, a, b, label in zip(axes, (sim_yaw, sim_vel, sim_error, sim_pitch),
                               (real_yaw, real_vel, real_error, real_pitch),
                               ('Yaw (deg)', 'Yaw rate (deg/s)', 'Reference - yaw (deg)', 'Pitch (deg)')):
        ax.plot(grid, b, label='Real', lw=.8)
        ax.plot(grid, a, label=sim_path.stem, lw=.8, alpha=.8)
        ax.set_ylabel(label)
        ax.grid(alpha=.3)
        ax.legend(loc='upper right')
    axes[-1].set_xlabel('Real recording relative time (s)')
    fig.suptitle(f'{sim_path.stem}: correlation={scores[best]:.4f}, fine lag={lag:+.3f} s')
    fig.tight_layout()
    fig.savefig(sim_path.with_suffix('.png'), dpi=140)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 3))
    ax.plot(lags, scores)
    ax.axvline(lag, color='r', linestyle='--')
    ax.set(xlabel='Fine lag about send-clock anchor (s)', ylabel='Velocity correlation')
    ax.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(sim_path.with_name(sim_path.stem + '_alignment.png'), dpi=140)
    plt.close(fig)
    sim_path.with_suffix('.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--real', type=Path, default=Path('data/real_runs/spinning_target_1796977276076.csv'))
    p.add_argument('--sim', type=Path, required=True)
    a = p.parse_args()
    print(json.dumps(compare(a.real, a.sim), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
