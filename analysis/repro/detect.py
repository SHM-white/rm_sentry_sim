#!/usr/bin/env python3
"""C3 detectors: physical response metrics only, never alter simulation inputs."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load(path):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != 'mode'}


def spans(mask, t):
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return [(int(a), int(b-1), float(t[b-1]-t[a])) for a, b in zip(np.flatnonzero(edges==1), np.flatnonzero(edges==-1))]


def envelope(t, v, window=.2):
    return np.array([np.max(np.abs(v[np.searchsorted(t, x-window):i+1])) for i, x in enumerate(t)])


def peak_hz(t, v, lo=2, hi=20):
    grid = np.arange(t[0], t[-1], .005)
    x = np.interp(grid, t, v)
    f = np.fft.rfftfreq(len(x), .005)
    power = np.abs(np.fft.rfft((x-x.mean()) * np.hanning(len(x))))**2
    select = (f >= lo) & (f <= hi)
    return float(f[select][np.argmax(power[select])])


def sway(d, start=6, duration=10, hz=.5):
    t, v, rc = d['t'], d['big_yaw_vel'], d['rc_yaw_norm']
    env = envelope(t, v)
    end = start+duration
    tail = t > end
    tt, ee, vv = t[tail], env[tail], v[tail]
    high = spans(ee > .05, tt)
    longest = max((s[2] for s in high), default=0.)
    last_high = float(tt[np.flatnonzero(ee > .05)[-1]]-end) if np.any(ee > .05) else 0.
    # Fit only a decaying transient, not a noise floor or limit-cycle plateau.
    bt = np.arange(end+.2, min(t[-1], end+5), .2)
    be = np.interp(bt, t, env)
    sel = (be > .05) & (be > .15 * max(be.max(), 1e-12))
    tau, fit_r2 = None, None
    if sel.sum() >= 4 and be[sel].max() > 2*be[sel].min():
        fit = np.polyfit(bt[sel]-end, np.log(be[sel]), 1)
        pred = np.polyval(fit, bt[sel]-end)
        fit_r2 = float(1-np.sum((pred-np.log(be[sel]))**2)/np.sum((np.log(be[sel])-np.log(be[sel]).mean())**2))
        if fit[0] < 0 and fit_r2 > .5:
            tau = float(-1/fit[0])
    drive = (t > start+2) & (t < end-.2)
    basis = np.exp(-2j*np.pi*hz*t[drive])
    a = np.sum((v[drive]-v[drive].mean())*basis)
    b = np.sum((rc[drive]-rc[drive].mean())*basis)
    phase = float(np.angle(a/b, deg=True))
    crossings = int(np.sum(vv[:-1]*vv[1:] < 0))
    return dict(sustained_by_threshold=bool(longest > 2 or tau is not None and tau > 1.5),
                longest_env_above_005_s=longest, last_env_above_005_after_stop_s=last_high,
                decay_tau_s=tau, decay_fit_r2=fit_r2,
                tail_peak_2_20_hz=peak_hz(tt, vv), active_peak_2_20_hz=peak_hz(t[drive], v[drive]),
                tail_peak_02_20_hz=peak_hz(tt, vv, .2, 20),
                phase_big_vs_rc_deg=phase, phase_reference='scenario rc_yaw_norm; emulator and firmware sign conversions included',
                tail_zero_crossings=crossings, tail_max_speed_rad_s=float(np.max(np.abs(vv))),
                final_2s_speed_rms=float(np.sqrt(np.mean(v[t>t[-1]-2]**2)))), env


def hold(d):
    # Discard SAFE/calibration transient: compare to settled manual at t=6 s.
    use = d['t'] >= 6
    t, q, v, rc = [d[k][use] for k in ('t', 'small_yaw_rel', 'big_yaw_vel', 'rc_yaw_norm')]
    env = envelope(t, v)
    # Monotonicity judged on 0.5 s means (raw noisy traces are not strictly monotonic).
    bt = np.arange(t[0], t[-1]-.5, .5)
    bq = np.array([q[(t>=x)&(t<x+.5)].mean() for x in bt])
    mag = np.abs(bq)
    drift = None
    largest_rise = 0.
    for a in range(len(bt)):
        for b in range(a+1, len(bt)):
            rise = mag[b]-mag[a]
            if rise > 0 and np.all(np.diff(mag[a:b+1]) >= -.002):
                largest_rise = max(largest_rise, float(rise))
                if (rise >= .05 and np.all(rc[(t>=bt[a])&(t<=bt[b]+.5)]==0)
                        and (drift is None or bt[b]+.5 < drift[1])):
                    drift = [float(bt[a]), float(bt[b]+.5), float(rise)]
    pursuit_spans = [s for s in spans(np.abs(v)>.15, t) if s[2]>1.]
    growth = []
    for i in np.flatnonzero(np.abs(v)>.15):
        before = (t>=t[i]-3) & (t<t[i])
        if np.any(np.abs(v[before])<.05):
            growth.append(float(t[i]))
            break
    pursuit = bool(pursuit_spans or growth)
    stop_time = None
    for a, b, _ in pursuit_spans:
        after = (t>t[b]) & (t<=t[b]+5)
        if np.any(env[after]<.02):
            stop_time = float(t[after][np.flatnonzero(env[after]<.02)[0]])
            break
    if not pursuit_spans and growth:
        after = (t>growth[0]) & (t<=growth[0]+5)
        if np.any(env[after]<.02):
            stop_time = float(t[after][np.flatnonzero(env[after]<.02)[0]])
    ordered = False
    events = [(float(t[a]), float(t[b])) for a,b,_ in pursuit_spans] + [(g,g) for g in growth]
    for onset, end in events:
        if drift is not None and onset >= drift[1]:
            after = (t>end) & (t<=end+5)
            if np.any(env[after]<.02):
                stop_time = float(t[after][np.flatnonzero(env[after]<.02)[0]])
                ordered = True
                break
    result = dict(reproduced=bool(ordered and np.all(rc==0)), rc_yaw_norm_always_zero=bool(np.all(rc==0)),
                  drift_segment=drift, monotonic_abs_q_rise_rad=largest_rise,
                  drift_definition='0.5 s mean |q| increasing, <=0.002 rad step tolerance; exclude t<6 s',
                  pursuit=pursuit, pursuit_intervals=[[float(t[a]),float(t[b])] for a,b,_ in pursuit_spans],
                  growth_first_time=growth[0] if growth else None, stop_time=stop_time,
                  q_min_rad=float(q.min()), q_max_rad=float(q.max()),
                  max_big_speed_rad_s=float(np.max(np.abs(v))),
                  mean_big_speed_rad_s=float(np.mean(v)),
                  end_big_displacement_rad=float(d['big_yaw_pos'][use][-1]-d['big_yaw_pos'][use][0]),
                  max_big_displacement_rad=float(np.max(np.abs(d['big_yaw_pos'][use]-d['big_yaw_pos'][use][0]))))
    return result, envelope(d['t'], d['big_yaw_vel'])


def analyze(path, kind, hz=.5):
    d = load(path)
    result, env = sway(d, hz=hz) if kind=='sway' else hold(d)
    fig, ax = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
    t = d['t']
    ax[0].plot(t, d['small_yaw_rel']); ax[0].set_ylabel('Small yaw rel (rad)')
    ax[1].plot(t, d['big_yaw_vel'], lw=.6, label='Big yaw rate')
    ax[1].plot(t, env, lw=.8, label='0.2 s max |rate|')
    ax[1].axhline(.05, color='r', ls='--'); ax[1].legend(); ax[1].set_ylabel('rad/s')
    ax[2].plot(t, d['big_yaw_pos']); ax[2].set_ylabel('Big yaw (rad)')
    ax[3].plot(t, d['rc_yaw_norm']); ax[3].set_ylabel('RC yaw norm'); ax[3].set_xlabel('Simulation t (s)')
    if kind=='sway':
        for a in ax:
            a.axvline(16, color='k', ls='--', alpha=.4)
    for a in ax:
        a.grid(alpha=.3)
    fig.suptitle(path.stem)
    fig.tight_layout(); fig.savefig(path.with_suffix('.png'), dpi=140); plt.close(fig)
    path.with_suffix('.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv', type=Path)
    p.add_argument('--kind', choices=['sway','hold'], required=True)
    p.add_argument('--hz', type=float, default=.5)
    a = p.parse_args()
    print(json.dumps(analyze(a.csv, a.kind, a.hz), indent=2))


if __name__ == '__main__':
    main()
