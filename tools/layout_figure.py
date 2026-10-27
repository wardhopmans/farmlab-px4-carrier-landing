#!/usr/bin/env python3
"""Top view of the marker layout at true relative scale, the markers drawn as they must appear from
above with "forward" up the page - the pattern orientation IS the instruction. Positions from
config.yaml, relative to the aim marker; forward is the carrier's direction of travel and the
direction the vehicle's nose points for the bench check.

    usage: layout_figure.py [docs/print/layout.png]
"""
import os, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
MS = g(os.environ.get('MARKERS', 'markers'))                     # MARKERS=markers_avular: the two-marker deck
aim = next((m['x'], m['y']) for m in MS if m.get('aim'))         # the aim point is the terminal marker
HERE = os.path.dirname(os.path.abspath(__file__))


def main(out='docs/print/layout.png'):
    fig, ax = plt.subplots(figsize=(8, 8))
    for m in MS:
        sheet = m['size'] * 8 / 6 * 100                                  # cm, with the quiet zone
        ahead, left = (m['x'] - aim[0]) * 100, (m['y'] - aim[1]) * 100   # cm from the aim marker
        px, py = -left, ahead                                            # page: x = right, y = forward (up)
        img = cv2.imread(os.path.join(HERE, '..', 'sim', 'carrier', f'marker_{m["id"]}.png'), 0)
        ax.imshow(img, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
                  extent=[px - sheet/2, px + sheet/2, py - sheet/2, py + sheet/2], zorder=2)
        ax.plot(px, py, '+', color='#d62728', ms=11, mew=1.6, zorder=4)
        if m.get('aim'):
            ax.annotate(f'{m["size"]*1000:.0f} mm, the aim marker', xy=(px, py), xytext=(14, -16), textcoords='offset points',
                        fontsize=10, color='#d62728', va='top')
        else:
            ax.plot([0, px], [0, 0], '--', color='#d62728', lw=0.9, zorder=3); ax.plot([px, px], [0, py], '--', color='#d62728', lw=0.9, zorder=3)
            ax.annotate(f'{m["size"]*1000:.0f} mm: {ahead:.0f} cm ahead, {abs(left):.1f} cm {"left" if left > 0 else "right"}',
                        xy=(px, py + sheet/2), xytext=(0, 6), textcoords='offset points', ha='center', fontsize=10, color='#d62728')
    ax.annotate('', xy=(44, 30), xytext=(44, 8), arrowprops=dict(arrowstyle='-|>', lw=2.2, color='k'))
    ax.text(46, 19, 'forward\n= the carrier\'s direction of travel\n= the vehicle\'s nose for the bench check\n= the top of every marker pattern', va='center', fontsize=9.5)
    ax.text(-36, -12.5, 'top view, true relative scale; lay each pattern exactly as drawn (none is symmetric)', fontsize=9, color='#555')
    ax.set_xlim(-38, 74); ax.set_ylim(-15, 60); ax.set_aspect('equal')
    ax.set_xlabel('<- left of the carrier        cm        right of the carrier ->')
    ax.set_ylabel('<- behind        cm        ahead ->')
    ax.grid(alpha=0.25, lw=0.5); ax.set_xticks(range(-30, 71, 10)); ax.set_yticks(range(-10, 61, 10))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.tight_layout(); fig.savefig(out, dpi=170); print(f'wrote {out}')


if __name__ == '__main__':
    main(*sys.argv[1:2])
