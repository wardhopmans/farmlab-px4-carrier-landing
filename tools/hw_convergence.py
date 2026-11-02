#!/usr/bin/env python3
"""The vehicle's landings on the simulation's axes: offset against time to touchdown.

Each flight CSV is one line, labelled by its file name; behind them the band of the
simulated PID runs on the straight carrier (5th to 95th percentile over time to contact),
so the lab's two or ten landings are read against the claim of the control-law chapter.
Same sizing and style as convergence.py. Prints the offset at 5, 2 and 0 s before touchdown
for each flight, for the table.

    usage: hw_convergence.py <out.png> <flight.csv> [<flight.csv> ...] [--width mm]
"""
import os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from convergence import style, ours, HALF, INK

PALETTE = ['#0072B2', '#D55E00', '#009E73', '#CC79A7', '#E69F00', '#56B4E9', '#000000']


def flight(path):
    r = pd.read_csv(path)
    r = r[r.phase.isin(('track', 'descend'))]
    seen = r.marker != -1
    t = (r.t - r.t.iloc[-1])[seen].values
    e = np.hypot(r.e_n, r.e_e)[seen].values
    return t, e


def band(pairs, grid):
    rows = []
    for t, e in pairs:
        o = np.argsort(t)
        rows.append(np.interp(grid, t[o], e[o], left=np.nan, right=np.nan))
    a = np.array(rows)
    return np.nanpercentile(a, 5, axis=0), np.nanpercentile(a, 95, axis=0)


if __name__ == '__main__':
    out, files = sys.argv[1], [a for a in sys.argv[2:] if a.endswith('.csv')]
    width = float(sys.argv[sys.argv.index('--width') + 1]) if '--width' in sys.argv else 107.0
    style(width, 1)
    fig, ax = plt.subplots(figsize=(width / 25.4, 0.62 * width / 25.4))
    grid = np.linspace(-20, 0, 201)
    lo, hi = band(list(ours('pid', 'yaw0p0')), grid)
    ax.fill_between(grid, np.maximum(lo, 3e-3), np.maximum(hi, 3e-3), color=INK['pid'], alpha=0.18, lw=0,
                    label='simulation, PID, straight carrier (5–95 %)')
    for k, f in enumerate(files):
        t, e = flight(f)
        name = os.path.splitext(os.path.basename(f))[0]
        ax.plot(t, np.maximum(e, 3e-3), color=PALETTE[k % len(PALETTE)], lw=1.0, label=f'flight {name}')
        at = lambda s: float(np.interp(-s, t, e)) if t.min() <= -s else float('nan')
        print(f'{name}: offset {at(5)*100:.0f} cm at -5 s, {at(2)*100:.0f} cm at -2 s, {e[-1]*100:.0f} cm at touchdown; '
              f'{len(t)} detections over {-t.min():.0f} s')
    ax.axhline(HALF, color=INK['deck'], ls=(0, (4, 2)), lw=0.9, zorder=5)
    ax.set_yscale('log'); ax.set_ylim(5e-3, 4); ax.set_xlim(-20, 0)
    ax.set_xlabel('time relative to touchdown (s)'); ax.set_ylabel('offset to the aim point (m)')
    ax.grid(alpha=0.25, lw=0.4, which='both'); ax.legend(loc='upper right', fontsize=7, frameon=False)
    fig.tight_layout(pad=0.2); fig.savefig(out); print('wrote', out)
