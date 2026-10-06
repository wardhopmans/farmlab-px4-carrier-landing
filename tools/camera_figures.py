#!/usr/bin/env python3
"""Lab camera characterisation, one panel per file: decode floor and motion-blur limit.

Measured 2026-10-06 with tools/cam_check.py: Logitech C920 PRO on the Raspberry Pi 4,
1280x720 MJPG, fx 933, the 50 mm marker printed from docs/print, lab lighting. Points are
the fraction of frames decoded, bars the 95 % Wilson interval (n per point printed below).

    usage: camera_figures.py [docs/figures/camera]
"""
import math, os, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import NullFormatter

plt.rcParams.update({'font.size': 10, 'axes.labelsize': 11})

# decode floor, still marker: (apparent px, decoded, frames)
AUTO = [(93.4, 166, 166), (46.6, 158, 158), (30.9, 172, 172), (22.7, 151, 151), (17.7, 139, 143)]
OVER = [(93.3, 141, 141), (29.3, 355, 564), (21.9, 2, 282), (17.6, 1, 282), (13.8, 1, 282)]   # hand-set, overexposed
SIM_FLOOR = 18.0
# motion: marker carried across the view, binned by apparent angular rate (deg/s): (decoded, frames)
BINS = ['0-2', '2-5', '5-10', '10-20', '20-40', '40-80']
AT23 = [(40, 42), (32, 41), (14, 22), (14, 31), (10, 10), None]          # ~23 px, 2 m
AT30 = [(31, 31), (48, 48), (43, 45), (41, 47), (39, 51), (2, 22)]       # ~30 px, 1.5 m


def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, p - (c - h)), max(0.0, (c + h) - p)


def save(fig, stem):
    fig.tight_layout(); fig.savefig(stem + '.png', dpi=200); fig.savefig(stem + '.pdf'); plt.close(fig)
    print(f'wrote {stem}.png (+ .pdf)')


def main(out='docs/figures/camera'):
    os.makedirs(out, exist_ok=True)
    fig, ax = plt.subplots(figsize=(5.6, 4.0))
    for series, label, colour, mk in ((AUTO, 'automatic exposure', '#d62728', 'o'), (OVER, 'fixed exposure, overexposed', '#7f7f7f', 's')):
        for px, k, n in series:
            p, lo, hi = wilson(k, n)
            ax.errorbar(px, p, yerr=[[lo], [hi]], fmt=mk, color=colour, ms=6, capsize=3, lw=1)
        ax.plot([], [], mk, color=colour, label=label)
    ax.axvline(SIM_FLOOR, color='k', lw=0.8, ls='--')
    ax.set_xscale('log'); ax.set_xticks([15, 20, 30, 50, 100]); ax.set_xticklabels(['15', '20', '30', '50', '100'])
    ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_xlim(12, 110); ax.set_ylim(-0.03, 1.05); ax.grid(alpha=0.2, lw=0.5)
    ax.set_xlabel('apparent marker size (px)'); ax.set_ylabel('frames decoded (fraction)')
    ax.legend(loc='lower right', frameon=False)
    save(fig, os.path.join(out, 'decode_floor'))

    fig, ax = plt.subplots(figsize=(5.6, 4.0))
    for series, label, colour, mk, dx in ((AT23, '23 px, 2 m', '#1f77b4', 'o', -0.1), (AT30, '30 px, 1.5 m', '#d62728', 's', 0.1)):
        for i, kn in enumerate(series):
            if kn is None:
                continue
            p, lo, hi = wilson(*kn)
            ax.errorbar(i + dx, p, yerr=[[lo], [hi]], fmt=mk, color=colour, ms=6, capsize=3, lw=1)
        ax.plot([], [], mk, color=colour, label=label)
    ax.set_xticks(range(len(BINS))); ax.set_xticklabels(BINS)
    ax.set_ylim(-0.03, 1.05); ax.grid(alpha=0.2, lw=0.5)
    ax.set_xlabel('apparent angular rate (deg/s)'); ax.set_ylabel('frames decoded (fraction)')
    ax.legend(loc='lower left', frameon=False)
    save(fig, os.path.join(out, 'motion_blur'))

    print('decode floor, automatic exposure:', ', '.join(f'{px} px {k}/{n}' for px, k, n in AUTO))
    print('decode floor, overexposed:       ', ', '.join(f'{px} px {k}/{n}' for px, k, n in OVER))
    print('motion 23 px:', ', '.join(f'{b} {k}/{n}' for b, kn in zip(BINS, AT23) if kn for k, n in [kn]))
    print('motion 30 px:', ', '.join(f'{b} {k}/{n}' for b, kn in zip(BINS, AT30) if kn for k, n in [kn]))


if __name__ == '__main__':
    main(*sys.argv[1:2])
