#!/usr/bin/env python3
"""Render the trajectory panel for the presentation clip, one PNG per recorded frame.

A 3D view in the world frame - grid floor, the carrier's deck drawn to scale at its
current pose, the drone's trail and the carrier's track - rendered from the run CSV
after the flight, so it costs the simulation nothing. Frames are named by simulation
time exactly like the camera recordings, so make_video.sh can align all three.

    usage: trajectory_panel.py <run.csv> <recdir> [fps]
"""
import csv, glob, math, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
PANEL = (1.090, 0.670, 0.230)              # v1 deck: length, width, forward offset


def main(csv_path, recdir, fps=10.0):
    rows = [r for r in csv.DictReader(open(csv_path)) if r['phase'] not in ('connect',)]
    f = lambda k: np.array([float(r[k]) if r[k] not in ('', 'nan') else np.nan for r in rows])
    ts = f('t_sim')
    dn, de, dd = f('gt_dn'), f('gt_de'), f('gt_dd')
    cn, ce, cd, cyaw = f('gt_cn'), f('gt_ce'), f('gt_cd'), f('gt_cyaw')
    # plot in ENU for a natural view: x east, y north, z up
    dx, dy, dz = de, dn, -dd
    cx, cy = ce, cn
    # one frame per recorded camera stamp, so the panels line up
    stamps = sorted(float(os.path.basename(p)[:-4]) for p in glob.glob(os.path.join(recdir, 'cam', '*.png')))
    out = os.path.join(recdir, 'traj'); os.makedirs(out, exist_ok=True)
    # a window that rides with the carrier: the whole track is 14 m long and a fixed
    # box left the deck and the vehicle as specks in one corner
    HALF = 2.5
    for st in stamps:
        i = int(np.searchsorted(ts, st)); i = min(max(i, 1), len(ts) - 1)
        lim = (cx[i] - HALF, cx[i] + HALF, cy[i] - HALF, cy[i] + HALF)
        fig = plt.figure(figsize=(6.4, 6.4), facecolor='#202020')
        ax = fig.add_subplot(111, projection='3d', facecolor='#202020')
        ax.plot(cx[:i], cy[:i], np.zeros(i), color='#9a9a9a', lw=1.2)
        ax.plot(dx[:i], dy[:i], dz[:i], color='#3b7dff', lw=2.2)
        ax.plot([dx[i], dx[i]], [dy[i], dy[i]], [0, dz[i]], color='#3b7dff', lw=0.8, ls=':')
        # deck at the carrier's current pose (ENU yaw = pi/2 - NED yaw)
        yaw = math.pi / 2 - cyaw[i]; c_, s_ = math.cos(yaw), math.sin(yaw)
        L, W, off = PANEL; z = -cd[i] + g('vehicle.deck_top')
        cor = [(off - L/2, -W/2), (off + L/2, -W/2), (off + L/2, W/2), (off - L/2, W/2), (off - L/2, -W/2)]
        ax.plot([cx[i] + a*c_ - b*s_ for a, b in cor], [cy[i] + a*s_ + b*c_ for a, b in cor],
                [z]*5, color='#5ad66a', lw=2.2)
        ax.scatter([dx[i]], [dy[i]], [dz[i]], color='#ff4040', s=60, depthshade=False)
        ax.set_xlim(lim[0], lim[1]); ax.set_ylim(lim[2], lim[3]); ax.set_zlim(0, 3.5)
        ax.set_box_aspect((2*HALF, 2*HALF, 3.5))
        ax.view_init(elev=28, azim=-60)
        for a in (ax.xaxis, ax.yaxis, ax.zaxis):
            a.set_pane_color((0.16, 0.16, 0.16, 1)); a.label.set_color('#bbbbbb')
        ax.tick_params(colors='#888888', labelsize=7); ax.grid(True)
        ax.set_xlabel('east (m)'); ax.set_ylabel('north (m)'); ax.set_zlabel('up (m)')
        ax.set_title(f'{rows[i]["phase"]}   t = {st:5.1f} s', color='#dddddd', fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(out, f'{st:09.3f}.png'), dpi=100, facecolor=fig.get_facecolor())
        plt.close(fig)
    print(f'[traj] {len(stamps)} frames -> {out}')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 10.0)
