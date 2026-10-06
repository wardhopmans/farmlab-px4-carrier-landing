#!/usr/bin/env python3
"""Landing footprint and distribution for a campaign, in the carrier frame.

Top row: the deck to scale, the capture rectangle (black), the markers (grey), and
every run's two skids and centre at first contact, coloured by law; the arrow is the
carrier heading. Bottom row: centre offset from the aim point per law, median as a
cross. No text inside the panels - the caption carries it; score.py has the numbers.

    usage: footprint.py [results/campaign] [docs/figures/footprint.png]   (a .pdf is written alongside)
"""
import glob, json, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
AIM = (g('aim.x'), g('aim.y')); CAP = (g('mechanism.capture_x'), g('mechanism.capture_y'))
PANEL = (1.090, 0.670, 0.230)
LAWS = [('p', 'P', '#1f77b4'), ('pi', 'PI', '#d62728'), ('pid', 'PID', '#2ca02c')]
MOTIONS = [('0p0', 'straight carrier'), ('0p15', 'turning carrier, 0.15 rad/s')]
plt.rcParams.update({'font.size': 10, 'axes.titlesize': 12, 'axes.labelsize': 11})


def load(d, law, yaw):
    out = []
    for f in sorted(glob.glob(os.path.join(d, f'{law}_yaw{yaw}_r*_contact.json'))):
        c = json.load(open(f))
        if not c.get('miss'):
            out.append(c)
    return out


def deck(ax):
    L, W, off = PANEL
    ax.add_patch(Rectangle((off - L/2 - AIM[0], -W/2 - AIM[1]), L, W, fc='#f0f0f0', ec='#999', lw=1.0, zorder=1))
    ax.add_patch(Rectangle((-CAP[0]/2, -CAP[1]/2), *CAP, fill=False, ec='k', lw=1.8, zorder=5))
    for m in g('markers'):
        s = m['size']; x, y = m['x'] - AIM[0], m['y'] - AIM[1]
        ax.add_patch(Rectangle((x - s/2, y - s/2), s, s, fc='k', ec='k', alpha=0.25, zorder=3))
    ax.plot(0, 0, '+', ms=12, color='k', mew=1.6, zorder=9)
    ax.annotate('', xy=(0.56, 0.43), xytext=(0.38, 0.43), arrowprops=dict(arrowstyle='-|>', color='k', lw=1.2))
    ax.set_aspect('equal'); ax.set_xlim(-0.62, 0.62); ax.set_ylim(-0.45, 0.50); ax.grid(alpha=0.15, lw=0.5)


def main(d='results/campaign', out='docs/figures/footprint.png'):
    fig, axes = plt.subplots(2, 2, figsize=(11, 8.8), sharey='row')
    for col, (yaw, mlabel) in enumerate(MOTIONS):
        ax = axes[0, col]; deck(ax); ax.set_title(mlabel)
        for law, label, colour in LAWS:
            recs = load(d, law, yaw)
            for r in recs:
                for side in ('left', 'right'):
                    (x0, y0), (x1, y1) = r['skids'][side]
                    ax.plot([x0 - AIM[0], x1 - AIM[0]], [y0 - AIM[1], y1 - AIM[1]], color=colour, lw=2.2, alpha=0.30,
                            solid_capstyle='butt', zorder=6)
                cx, cy = r['centre_xy']; ax.plot(cx - AIM[0], cy - AIM[1], 'o', ms=3, color=colour, alpha=0.9, zorder=8)
            ax.plot([], [], color=colour, lw=2.5, label=label)
        ax.set_xlabel('along the carrier (m)')
        ax = axes[1, col]
        for law, label, colour in LAWS:
            recs = load(d, law, yaw)
            if not recs:
                continue
            a = np.array([r['centre_xy'][0] - AIM[0] for r in recs]) * 1000
            l = np.array([r['centre_xy'][1] - AIM[1] for r in recs]) * 1000
            ax.scatter(a, l, s=28, color=colour, alpha=0.75, zorder=5)
            ax.plot(np.median(a), np.median(l), 'x', ms=11, mew=2.2, color=colour, zorder=7)
        ax.plot(0, 0, '+', ms=12, color='k', mew=1.6, zorder=9)
        ax.set_aspect('equal'); ax.set_xlim(-90, 90); ax.set_ylim(-70, 70); ax.grid(alpha=0.2, lw=0.5)
        ax.set_xlabel('along the carrier (mm)')
    axes[0, 0].set_ylabel('left of heading (m)'); axes[1, 0].set_ylabel('left of heading (mm)')
    axes[0, 0].legend(loc='lower left', frameon=False)
    fig.tight_layout()
    fig.savefig(out, dpi=200); fig.savefig(os.path.splitext(out)[0] + '.pdf'); print(f'wrote {out} (+ .pdf)')


if __name__ == '__main__':
    main(*sys.argv[1:3])
