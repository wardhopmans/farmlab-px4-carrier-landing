#!/usr/bin/env python3
"""Error against time to contact, every run of a cell overlaid.

Endpoint statistics say where a landing finished; this says whether the loop was
settling when it got there. Reads this stack's run logs and, with --inherited, the
inherited stack's truth logs, so the two can be drawn on one set of axes.

    usage: convergence.py <out.png> [--inherited <charac_logs_dir>]
"""
import glob, os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
HALF = 0.315                                   # deck half-width, along the carrier


def ours(law, tag, d='results/campaign_offset'):
    for f in sorted(glob.glob(f'{HERE}/{d}/{law}_{tag}_off_r*.csv')):
        r = pd.read_csv(f)
        r = r[r.phase.isin(('track', 'descend'))]
        e = np.hypot(r.e_n, r.e_e)
        seen = r.marker != -1
        if seen.sum() < 20 or np.nanmax(e[seen]) > 3:      # a lost carrier is not a convergence story
            continue
        yield (r.t_sim - r.t_sim.iloc[-1])[seen], e[seen]


def inherited(root, yaw, min_fps=3.0):
    """The inherited harness logs ground truth per run; error is drone minus rover."""
    for f in sorted(glob.glob(f'{root}/truth/truth_C_baseline_{yaw}_*.csv')):
        d = pd.read_csv(f)
        if 'state' not in d or len(d) < 40:
            continue
        land = d.index[d.state == 'LANDED']
        if not len(land):
            continue
        fps = (d.img_count.max() - d.img_count.min()) / (d.t_sim.max() - d.t_sim.min())
        if fps < min_fps:                                   # runs whose camera stalled are not control data
            continue
        v = d.t_sim <= d.t_sim.loc[land[0]]
        e = np.hypot(d.dx - d.rx, d.dy - d.ry)[v]
        if np.nanmax(e) > 8:
            continue
        yield d.t_sim[v] - d.t_sim.loc[land[0]], e


def wobble(pairs, window=15.0):
    """Residual about a rolling trend in the last `window` seconds, and its period."""
    rms, per = [], []
    for t, e in pairs:
        m = t > -window
        if m.sum() < 40:
            continue
        y = pd.Series(np.asarray(e)[np.asarray(m)])
        res = (y - y.rolling(31, center=True, min_periods=5).mean()).dropna().values
        rms.append(np.std(res))
        dt = np.median(np.diff(np.asarray(t)[np.asarray(m)]))
        if len(res) > 48:
            fr = np.fft.rfftfreq(len(res), dt); P = np.abs(np.fft.rfft(res - res.mean()))
            b = (fr > 0.03) & (fr < 3.0)
            if b.any():
                per.append(1 / fr[b][np.argmax(P[b])])
    return (np.median(rms) if rms else np.nan, np.median(per) if per else np.nan, len(rms))


if __name__ == '__main__':
    out = sys.argv[1]
    root = sys.argv[sys.argv.index('--inherited') + 1] if '--inherited' in sys.argv else None
    rows = []
    if root:
        rows.append(('inherited MPC', [list(inherited(root, '0p0')), list(inherited(root, '0p15'))], '#c0392b'))
    rows += [('new stack, MPC law', [list(ours('mpc', 'yaw0p0')), list(ours('mpc', 'yaw0p15'))], '#7f7f7f'),
             ('new stack, PID law', [list(ours('pid', 'yaw0p0')), list(ours('pid', 'yaw0p15'))], '#1f77b4')]
    fig, axs = plt.subplots(len(rows), 2, figsize=(13, 3.5 * len(rows)), sharex=True, sharey=True, squeeze=False)
    for r, (name, cells, col) in enumerate(rows):
        for c, (pairs, lab) in enumerate(zip(cells, ('straight carrier', 'turning carrier 0.15 rad/s'))):
            ax = axs[r][c]
            for t, e in pairs:
                ax.plot(t, e, color=col, lw=1.0, alpha=.7)
            ax.axhline(HALF, color='#2a7f2a', ls='--', lw=1.3); ax.grid(alpha=.3)
            ax.set_title(f'{name}, {lab}  ({len(pairs)} runs)', fontsize=9.5)
            ax.set_xlim(-20, 0); ax.set_ylim(0, 1.2)
            if r == len(rows) - 1: ax.set_xlabel('seconds before contact')
            if c == 0: ax.set_ylabel('horizontal error (m)')
            w, p, n = wobble(pairs)
            print(f'{name:22s} {lab:28s} n {n:3d}  wobble {w*1000:5.0f} mm rms  period {p:5.2f} s')
    fig.suptitle('Convergence: same carrier, same deck, same airframe, same machine', fontsize=12)
    fig.savefig(out, dpi=135, bbox_inches='tight')
    print('wrote', out)
