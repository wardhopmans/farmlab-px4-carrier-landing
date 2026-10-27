#!/usr/bin/env python3
"""Touchdown figures for a campaign over laws and carrier approaches, one minimal panel per file.

<out>/law_<p|pi|pid>: every landing of that law, marker shape by approach.
<out>/approach_<away|turning|headon|crossing|winding>: every landing of that approach, colour by law.
All panels share the same axes (centimetres from the aim point, carrier frame: along, across),
the 50 mm marker at the origin, the capture rectangle in black. A minimal legend in each panel;
<out>/summary.md carries the numbers (captures, median and 95th-percentile offset, heading).

    usage: campaign_figures.py [results/campaign] [docs/figures/approaches] [half_width_cm]
"""
import glob, json, os, re, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
CAP = (g('mechanism.capture_x'), g('mechanism.capture_y'))
LAWS = [('p', 'P', '#1f77b4', 'o'), ('pi', 'PI', '#d62728', 's'), ('pid', 'PID', '#2ca02c', '^'), ('mpc', 'MPC', '#7f7f7f', 'D')]
APPROACHES = [('away', 'o'), ('turning', 's'), ('headon', '^'), ('crossing', 'D'), ('winding', 'v')]
plt.rcParams.update({'font.size': 10, 'axes.labelsize': 11})


def approach_of(tag):
    if '_rnd' in tag: return 'winding'            # RANDOM_TURNS: the yaw rate redrawn every 5 s within the cell's maximum
    if '_hdg3p14' in tag: return 'headon'
    if '_hdg1p57' in tag: return 'crossing'
    return 'turning' if '_yaw0p15' in tag else 'away'


def load(d):
    runs = []
    for f in sorted(glob.glob(os.path.join(d, '*_contact.json'))):
        tag = os.path.basename(f)[:-len('_contact.json')]
        c = json.load(open(f)); law = tag.split('_')[0]
        off = (np.array(c['centre_xy']) - np.array(c['aim_xy'])) * 100.0
        runs.append(dict(law=law, approach=approach_of(tag), miss=bool(c.get('miss')), x=off[0], y=off[1],
                         mm=c['centre_to_marker_mm'], hdg=c.get('heading_rel_carrier_deg', float('nan'))))
    return runs


def panel(half):
    fig, ax = plt.subplots(figsize=(5.3, 4.2))
    ax.add_patch(Rectangle((-CAP[0] * 50, -CAP[1] * 50), CAP[0] * 100, CAP[1] * 100, fill=False, ec='k', lw=1.0, zorder=2))
    ax.text(CAP[0] * 50 - 1, -CAP[1] * 50 + 1, f'capture area {CAP[0]*100:.0f} x {CAP[1]*100:.0f} cm', ha='right', va='bottom', fontsize=6.5, color='k')
    sl, ss = C['vehicle']['skid_len'] * 100, C['vehicle']['skid_sep'] * 100     # the vehicle's skids, centred on the aim point, for scale
    for y in (-ss / 2, ss / 2):
        ax.plot([-sl / 2, sl / 2], [y, y], color='#999', lw=2.2, solid_capstyle='round', zorder=1)
    ax.text(0, ss / 2 + 1, 'vehicle skids at a perfect landing', ha='center', va='bottom', fontsize=6.5, color='#777')
    ax.add_patch(Rectangle((-2.5, -2.5), 5, 5, fc='#dddddd', ec='#888', lw=0.8, zorder=1))
    ax.set_aspect('equal'); ax.set_xlim(-half, half); ax.set_ylim(-half, half); ax.grid(alpha=0.2, lw=0.5)
    ax.set_xlabel('along the carrier, cm'); ax.set_ylabel('across, cm')
    return fig, ax


def save(fig, stem):
    fig.tight_layout(); fig.savefig(stem + '.png', dpi=200); fig.savefig(stem + '.pdf'); plt.close(fig)


def main(d='results/campaign', out='docs/figures/approaches', half=40.0):
    runs = load(d); os.makedirs(out, exist_ok=True); half = float(half)
    for law, label, colour, _ in LAWS:
        if not any(r['law'] == law for r in runs): continue          # no empty panels
        fig, ax = panel(half)
        for ap, mk in APPROACHES:
            pts = [r for r in runs if r['law'] == law and r['approach'] == ap and not r['miss']]
            if pts:
                ax.scatter([r['x'] for r in pts], [r['y'] for r in pts], s=28, c=colour, marker=mk, alpha=0.8, lw=0.5, ec='k', zorder=3, label=ap)
        ax.legend(title=label, fontsize=7, title_fontsize=8, loc='upper left', bbox_to_anchor=(1.02, 1.0), frameon=False)
        save(fig, os.path.join(out, f'law_{law}'))
    for ap, _ in APPROACHES:
        if not any(r['approach'] == ap for r in runs): continue
        fig, ax = panel(half)
        for law, label, colour, mk in LAWS:
            pts = [r for r in runs if r['law'] == law and r['approach'] == ap and not r['miss']]
            if pts:
                ax.scatter([r['x'] for r in pts], [r['y'] for r in pts], s=28, c=colour, marker=mk, alpha=0.8, lw=0.5, ec='k', zorder=3, label=label)
        ax.legend(title=ap, fontsize=7, title_fontsize=8, loc='upper left', bbox_to_anchor=(1.02, 1.0), frameon=False)
        save(fig, os.path.join(out, f'approach_{ap}'))
    lines = ['| law | approach | n | captured | median offset mm | 95th pct mm | mean heading deg |', '|---|---|---|---|---|---|---|']
    for law, label, _, _ in LAWS:
        for ap, _ in APPROACHES:
            cell = [r for r in runs if r['law'] == law and r['approach'] == ap]
            hit = [r for r in cell if not r['miss']]
            if cell:
                mm = np.array([r['mm'] for r in hit]) if hit else np.array([np.nan])
                hd = np.array([abs(r['hdg']) for r in hit]) if hit else np.array([np.nan])
                lines.append(f'| {label} | {ap} | {len(cell)} | {len(hit)} | {np.nanmedian(mm):.0f} | {np.nanpercentile(mm, 95):.0f} | {np.nanmean(hd):.1f} |')
    open(os.path.join(out, 'summary.md'), 'w').write('\n'.join(lines) + '\n'); print('\n'.join(lines))


if __name__ == '__main__':
    main(*sys.argv[1:4])
