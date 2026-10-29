#!/usr/bin/env python3
"""Landing footprint and distribution for a campaign, in the carrier frame, one panel per file.

<out>/straight, turning: the deck to scale, the capture rectangle (black), the markers (grey),
every run's two skids and centre at first contact coloured by law; the arrow is the carrier
heading. <out>/distribution_straight, distribution_turning: centre offset from the aim point
per law, median as a cross. No text inside the panels - the caption carries it; score.py has
the numbers. Every panel is written as .png and .pdf.

    usage: footprint.py [results/campaign] [docs/figures/footprint]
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
AIM = config.aim(C, {int(m['id']): m for m in g(os.environ.get('MARKERS', 'markers'))}); CAP = (g('mechanism.capture_x'), g('mechanism.capture_y'))
PANEL = (1.090, 0.670, 0.230)
LAWS = [('p', 'P', '#1f77b4'), ('pi', 'PI', '#d62728'), ('pid', 'PID', '#2ca02c'), ('mpc', 'MPC', '#7f7f7f')]
MOTIONS = [('0p0', 'straight'), ('0p15', 'turning')]
plt.rcParams.update({'font.size': 10, 'axes.labelsize': 11})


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
    ax.set_xlabel('along the carrier (m)'); ax.set_ylabel('left of heading (m)')


def save(fig, stem):
    fig.tight_layout(); fig.savefig(stem + '.png', dpi=200); fig.savefig(stem + '.pdf'); plt.close(fig)
    print(f'wrote {stem}.png (+ .pdf)')


def main(d='results/campaign', out='docs/figures/footprint'):
    os.makedirs(out, exist_ok=True)
    for yaw, name in MOTIONS:
        fig, ax = plt.subplots(figsize=(6.4, 5.1)); deck(ax)
        for law, label, colour in LAWS:
            recs = load(d, law, yaw)
            for r in recs:
                for side in ('left', 'right'):
                    (x0, y0), (x1, y1) = r['skids'][side]
                    ax.plot([x0 - AIM[0], x1 - AIM[0]], [y0 - AIM[1], y1 - AIM[1]], color=colour, lw=2.2, alpha=0.30,
                            solid_capstyle='butt', zorder=6)
                cx, cy = r['centre_xy']; ax.plot(cx - AIM[0], cy - AIM[1], 'o', ms=3, color=colour, alpha=0.9, zorder=8)
            ax.plot([], [], color=colour, lw=2.5, label=label)
        ax.legend(loc='lower left', frameon=False)
        save(fig, os.path.join(out, name))

        fig, ax = plt.subplots(figsize=(5.4, 4.4))
        for law, label, colour in LAWS:
            recs = load(d, law, yaw)
            if not recs:
                continue
            a = np.array([r['centre_xy'][0] - AIM[0] for r in recs]) * 1000
            l = np.array([r['centre_xy'][1] - AIM[1] for r in recs]) * 1000
            ax.scatter(a, l, s=28, color=colour, alpha=0.75, zorder=5, label=label)
            ax.plot(np.median(a), np.median(l), 'x', ms=11, mew=2.2, color=colour, zorder=7)
        ax.plot(0, 0, '+', ms=12, color='k', mew=1.6, zorder=9)
        ax.set_aspect('equal'); ax.set_xlim(-90, 90); ax.set_ylim(-70, 70); ax.grid(alpha=0.2, lw=0.5)
        ax.set_xlabel('along the carrier (mm)'); ax.set_ylabel('left of heading (mm)')
        ax.legend(loc='upper left', frameon=False)
        save(fig, os.path.join(out, f'distribution_{name}'))


if __name__ == '__main__':
    main(*sys.argv[1:3])
