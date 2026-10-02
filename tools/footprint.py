#!/usr/bin/env python3
"""Landing footprint and distribution for a campaign, in the carrier frame.

Top row: the deck to scale, the capture rectangle, the markers, and every run's two
skids and centre at first contact, coloured by law. Bottom row: the landing
distribution - centre offset from the aim point per law with its median.

    usage: footprint.py [results/campaign] [docs/figures/footprint.png]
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
LAWS = [('p', 'P + feedforward', '#1f77b4'), ('pi', 'PI + feedforward', '#d62728'), ('pid', 'PID + feedforward', '#2ca02c')]
MOTIONS = [('0p0', 'straight carrier'), ('0p15', 'turning carrier, 0.15 rad/s')]


def mad(a): a = np.asarray(a, float); return float(np.median(np.abs(a - np.median(a))))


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
    ax.text(CAP[0]/2 - 0.005, CAP[1]/2 + 0.012, f'capture {CAP[0]*1000:.0f} x {CAP[1]*1000:.0f} mm', ha='right', fontsize=7)
    for m in g('markers'):
        s = m['size']; x, y = m['x'] - AIM[0], m['y'] - AIM[1]
        ax.add_patch(Rectangle((x - s/2, y - s/2), s, s, fc='k', ec='k', alpha=0.25, zorder=3))
        ax.text(x, y, f"{s*1000:.0f}", color='k', fontsize=6, ha='center', va='center', zorder=4)
    ax.plot(0, 0, '+', ms=12, color='k', mew=1.6, zorder=9); ax.text(0.015, -0.03, 'aim', fontsize=7)
    ax.annotate('', xy=(0.50, 0.42), xytext=(0.30, 0.42), arrowprops=dict(arrowstyle='-|>', color='k', lw=1.2))
    ax.text(0.40, 0.44, 'carrier heading', ha='center', fontsize=7)
    ax.set_aspect('equal'); ax.set_xlim(-0.62, 0.62); ax.set_ylim(-0.45, 0.50)
    ax.set_xlabel('along the carrier (m)'); ax.set_ylabel('left of heading (m)'); ax.grid(alpha=0.15, lw=0.5)


def main(d='results/campaign', out='docs/figures/footprint.png'):
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 11.5), gridspec_kw={'height_ratios': [1.25, 1]})
    for col, (yaw, mlabel) in enumerate(MOTIONS):
        ax = axes[0, col]; deck(ax); ax.set_title(f'skids at first contact - {mlabel}', fontsize=11)
        for law, label, colour in LAWS:
            recs = load(d, law, yaw)
            for r in recs:
                for side in ('left', 'right'):
                    (x0, y0), (x1, y1) = r['skids'][side]
                    ax.plot([x0 - AIM[0], x1 - AIM[0]], [y0 - AIM[1], y1 - AIM[1]], color=colour, lw=2.2, alpha=0.30,
                            solid_capstyle='butt', zorder=6)
                cx, cy = r['centre_xy']; ax.plot(cx - AIM[0], cy - AIM[1], 'o', ms=3, color=colour, alpha=0.9, zorder=8)
            ax.plot([], [], color=colour, lw=2.2, alpha=0.6, label=f'{label}   n={len(recs)}')
        ax.legend(loc='lower left', fontsize=7.5, framealpha=0.92)
        ax = axes[1, col]
        ax.add_patch(Rectangle((-CAP[0]/2*1000, -CAP[1]/2*1000), CAP[0]*1000, CAP[1]*1000, fill=False, ec='k', lw=1.2, zorder=2))
        for law, label, colour in LAWS:
            recs = load(d, law, yaw)
            if not recs: continue
            a = np.array([r['centre_xy'][0] - AIM[0] for r in recs]) * 1000
            l = np.array([r['centre_xy'][1] - AIM[1] for r in recs]) * 1000
            dist = np.hypot(a, l)
            ax.scatter(a, l, s=28, color=colour, alpha=0.75, zorder=5,
                       label=f'{label}: median {np.median(dist):.0f} mm, MAD {mad(dist):.0f}, max {dist.max():.0f}')
            ax.plot(np.median(a), np.median(l), 'x', ms=11, mew=2.2, color=colour, zorder=7)
        ax.plot(0, 0, '+', ms=12, color='k', mew=1.6, zorder=9)
        ax.set_aspect('equal'); ax.set_xlim(-90, 90); ax.set_ylim(-70, 70)
        ax.set_xlabel('along the carrier (mm)'); ax.set_ylabel('left of heading (mm)'); ax.grid(alpha=0.2, lw=0.5)
        ax.set_title(f'centre offset from the aim point - {mlabel}', fontsize=11)
        ax.legend(loc='upper left', fontsize=7.2, framealpha=0.92)
    fig.suptitle('Landing footprint and distribution, carrier frame relative to the aim point\n'
                 'x500 skids 250 mm long, 264 mm apart; ground truth at first skid contact; '
                 'carrier starts 10 m away and moving; no ground truth in the loop', fontsize=10.5)
    fig.tight_layout(rect=(0, 0, 1, 0.95)); fig.savefig(out, dpi=140); print(f'wrote {out}')


if __name__ == '__main__':
    main(*sys.argv[1:3])
