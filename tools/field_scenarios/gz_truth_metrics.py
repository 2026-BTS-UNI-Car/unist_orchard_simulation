#!/usr/bin/env python3
"""Turned-start metrics from the ground-truth log of gz_cam_grab.py (truth.csv: base_footprint in the world frame,
x = s along the row / corridor, y = d left +, yaw = heading error to the row axis). 자리값 기반 SIM 결과; truth for
evaluation only.

settle (the definition of the 11/27-29 centre study, docs/steering/CENTRE_STUDY_KO.md): the first travelled distance
from the start at which |d| < 0.10 m and |heading| < 2 deg hold for the next 2 m of travel. first entry: the first
travelled distance with |d| < 0.20 m and |heading| < 4 deg (no hold).
usage: python -I -B tools/field_scenarios/gz_truth_metrics.py <run folder with truth.csv> [--plot]
"""
import argparse
import json
import math
import os
import sys

import numpy as np

SETTLE_D_M, SETTLE_PSI_DEG, SETTLE_HOLD_M = .10, 2., 2.
ENTRY_D_M, ENTRY_PSI_DEG = .20, 4.


def metrics(path):
    a = np.genfromtxt(path, delimiter=',', names=True)
    if a.size < 10:
        raise SystemExit('too few truth samples in %s' % path)
    t, x, y, yaw = a['t_s'], a['x_m'], a['y_m'], a['yaw_rad']
    order = np.argsort(t)
    t, x, y, yaw = t[order], x[order], y[order], yaw[order]
    step = np.hypot(np.diff(x), np.diff(y))
    dist = np.concatenate([[0.], np.cumsum(step)])
    moving = np.flatnonzero(dist > .005)              # the start = the last sample before 5 mm of travel
    i0 = max(0, (moving[0] - 1) if len(moving) else 0)
    psi = np.degrees((yaw + math.pi) % (2 * math.pi) - math.pi)
    s_rel = dist - dist[i0]
    ok = (np.abs(y) < SETTLE_D_M) & (np.abs(psi) < SETTLE_PSI_DEG)
    entry = next((i for i in range(i0, len(t)) if abs(y[i]) < ENTRY_D_M and abs(psi[i]) < ENTRY_PSI_DEG), None)
    settle = None
    for i in range(i0, len(t)):
        if not ok[i]:
            continue
        j = np.searchsorted(s_rel, s_rel[i] + SETTLE_HOLD_M)
        if j >= len(t):
            break
        if ok[i:j + 1].all():
            settle = i
            break
    after = slice(i0, None)
    sign0 = np.sign(y[i0]) if abs(y[i0]) > .02 else 0.
    cross = np.flatnonzero(np.sign(y[i0:]) == -sign0) if sign0 else np.array([], int)
    overshoot = float(np.max(np.abs(y[i0 + cross[0]:]))) if len(cross) else 0.
    return dict(
        source=os.path.basename(path), samples=int(len(t)), label='참값(평가 전용) · 자리값 기반 SIM 결과',
        start=dict(t_s=round(float(t[i0]), 3), s_m=round(float(x[i0]), 3), d_m=round(float(y[i0]), 4),
                   heading_deg=round(float(psi[i0]), 2)),
        end=dict(t_s=round(float(t[-1]), 3), s_m=round(float(x[-1]), 3), d_m=round(float(y[-1]), 4),
                 heading_deg=round(float(psi[-1]), 2), travelled_m=round(float(s_rel[-1]), 2)),
        first_entry=None if entry is None else dict(travelled_m=round(float(s_rel[entry]), 2),
                                                    s_m=round(float(x[entry]), 2),
                                                    t_after_start_s=round(float(t[entry] - t[i0]), 2)),
        first_entry_rule='|d| < %.2f m and |heading| < %.0f deg (no hold)' % (ENTRY_D_M, ENTRY_PSI_DEG),
        settle=None if settle is None else dict(travelled_m=round(float(s_rel[settle]), 2),
                                                s_m=round(float(x[settle]), 2),
                                                t_after_start_s=round(float(t[settle] - t[i0]), 2)),
        settle_rule='|d| < %.2f m and |heading| < %.0f deg held for %.0f m of travel' % (SETTLE_D_M, SETTLE_PSI_DEG,
                                                                                        SETTLE_HOLD_M),
        max_abs_d_m=round(float(np.max(np.abs(y[after]))), 4), overshoot_after_crossing_m=round(overshoot, 4),
        max_abs_heading_deg=round(float(np.max(np.abs(psi[after]))), 2),
        rms_d_after_settle_m=None if settle is None else round(float(np.sqrt(np.mean(y[settle:] ** 2))), 4),
        arrays=dict(s=x, d=y, psi=psi, travelled=s_rel, i0=i0, settle=settle))


def plot(m, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import field_data as FD
    plt.rcParams.update({'font.family': FD.korean_font(), 'axes.unicode_minus': False, 'font.size': 9})
    a = m['arrays']
    fig, ax = plt.subplots(2, 1, figsize=(11, 5.5), sharex=True)
    ax[0].plot(a['s'], a['d'] * 100., color='#2a78d6', lw=1.2)
    ax[0].axhspan(-10, 10, color='#1baf7a', alpha=.12)
    ax[0].set_ylabel('d [cm] (왼쪽 +)')
    ax[1].plot(a['s'], a['psi'], color='#eb6834', lw=1.2)
    ax[1].axhspan(-2, 2, color='#1baf7a', alpha=.12)
    ax[1].set_ylabel('방향 오차 [°]')
    ax[1].set_xlabel('s [m]')
    if a['settle'] is not None:
        for k in ax:
            k.axvline(a['s'][a['settle']], color='#52514e', ls='--', lw=.8)
    ax[0].set_title('틀어 놓은 출발 · 참값 경로 (가운데 찾음: %s)' % (
        '%.2f m 주행 뒤' % m['settle']['travelled_m'] if m['settle'] else '못 찾음'), loc='left')
    fig.text(.01, .01, '출처: SIM 참값(/sim/ground_truth, gz_cam_grab.py) · 자리값 기반 SIM 결과 · 현장 성능 아님',
             fontsize=7.5, color='#52514e')
    fig.tight_layout(rect=(0, .03, 1, 1))
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('folder')
    p.add_argument('--plot', action='store_true')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(encoding='utf-8')
    m = metrics(os.path.join(args.folder, 'truth.csv'))
    if args.plot:
        plot(m, os.path.join(args.folder, 'truth_metrics.png'))
    out = {k: v for k, v in m.items() if k != 'arrays'}
    with open(os.path.join(args.folder, 'TRUTH_METRICS.json'), 'wb') as fh:
        fh.write((json.dumps(out, indent=1, ensure_ascii=False) + '\n').encode('utf-8'))
    print(json.dumps(out, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
