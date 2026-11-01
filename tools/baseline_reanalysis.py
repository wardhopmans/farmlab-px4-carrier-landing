#!/usr/bin/env python3
"""Re-read the inherited stack's campaign with the columns its own report left unused.

The campaign logged, per run, the camera rate and real-time factor it achieved and the
altitude at which the tag was last seen. Those vary by an order of magnitude run to run,
and the touchdown error tracks them. This script reports the correlations and re-scores
the headline cells on the subset where the camera kept up, so that what the environment
caused can be told apart from what the control law caused.

    usage: baseline_reanalysis.py <campaign_final.csv> [min_fps]
"""
import csv, sys
import numpy as np
from scipy import stats

L, S, HX, HY = 0.250, 0.264, 0.325, 0.275       # X500 skids; deck half-extents


def num(r, k):
    try:
        return float(r[k])
    except (ValueError, KeyError):
        return np.nan


def skid_outside(x, y, yaw_deg):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    return max(max(abs(x + c*ex - s*ey) - HX, abs(y + s*ex + c*ey) - HY)
               for ex in (-L/2, L/2) for ey in (-S/2, S/2))


def main(path, min_fps=3.0):
    rows = [r for r in csv.DictReader(open(path)) if r['validity'] != 'void_no_arm']
    T = [r for r in rows if r['outcome'] in ('captured', 'miss')
         and not np.isnan(num(r, 'touchdown_x')) and not np.isnan(num(r, 'touchdown_yaw_err'))]
    fps = np.array([num(r, 'camera_fps_achieved') for r in T])
    pos = np.array([np.hypot(num(r, 'touchdown_x'), num(r, 'touchdown_y')) for r in T])
    yaw = np.abs([num(r, 'touchdown_yaw_err') for r in T])
    alt = np.array([num(r, 'last_tag_detection_alt') for r in T])
    cell = np.array([num(r, 'yaw_rate_cmd') for r in T])

    print(f'{len(rows)} clean runs, {len(T)} touchdowns; camera {fps.min():.1f}-{fps.max():.1f} fps\n')
    print('What the error tracks (Spearman):')
    for v, name in ((fps, 'camera rate'), (alt, 'altitude of the last tag'),
                    (np.array([num(r, 'blind_window_duration') for r in T]), 'blind-window duration'),
                    (np.array([num(r, 'gate_entry_err') for r in T]), 'error at commitment')):
        m = ~np.isnan(v)
        rho, p = stats.spearmanr(v[m], pos[m])
        print(f'  position error vs {name:26s} rho {rho:+.2f}  p {p:.1e}')
    print()
    for keep, label in ((fps >= 0, 'all runs, as reported'), (fps >= min_fps, f'camera {min_fps:g} fps or better')):
        print(label)
        for c in (0.0, 0.15):
            for only_base, name in ((True, 'shipped MPC'), (False, 'all variants')):
                m = keep & (cell == c)
                if only_base:
                    m = m & np.array(['_baseline_' in r['run_id'] for r in T])
                if m.sum() < 4:
                    continue
                out = np.array([skid_outside(num(r, 'touchdown_x'), num(r, 'touchdown_y'),
                                             num(r, 'touchdown_yaw_err')) for r in np.array(T)[m]])
                cen = sum(abs(num(r, 'touchdown_x')) <= HX and abs(num(r, 'touchdown_y')) <= HY
                          for r in np.array(T)[m])
                print(f'  yaw {c:4}  {name:12s} n {int(m.sum()):3d}  median err {np.median(pos[m])*1000:5.0f} mm'
                      f'  centre {cen:3d}/{int(m.sum()):<3d}  skids {int((out <= 0).sum()):3d}/{int(m.sum()):<3d}'
                      f'  |heading| {np.median(yaw[m]):5.1f} deg')
        print()


if __name__ == '__main__':
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 3.0)
