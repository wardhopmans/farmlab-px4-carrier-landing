#!/usr/bin/env python3
"""Where the landing gear lands, and at what heading, for both stacks on one deck.

A capture mechanism holds the skids, so position alone does not say whether a landing
is catchable: a footprint rotated far enough cannot fit the deck however well centred
it is. Each run is drawn as its two skid segments, so offset and orientation are both
readable, and the heading-error distribution is given beside them.

    usage: footprints.py <out.png> <raptor_campaign.csv> [--width mm]
            [--only inherited|laws|all]   one figure per claim; default all
"""
import csv, glob, json, os, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, HERE)
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
L, S = g('vehicle.skid_len'), g('vehicle.skid_sep')
HX, HY = g('mechanism.capture_x') / 2, g('mechanism.capture_y') / 2
INK = {'inherited': '#D55E00', 'mpc': '#666666', 'pid': '#0072B2', 'deck': '#009E73'}


def skids(x, y, yaw_deg):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    side = lambda ey: [(x + c*ex - s*ey, y + s*ex + c*ey) for ex in (-L/2, L/2)]
    return side(-S/2), side(S/2)


def inherited(path, yaw):
    for r in csv.DictReader(open(path)):
        if r['validity'] == 'void_no_arm' or '_baseline_' not in r['run_id'] or r['yaw_rate_cmd'] != yaw:
            continue
        if r['touchdown_x'] in ('', 'nan') or r['touchdown_yaw_err'] in ('', 'nan'):
            continue
        yield float(r['touchdown_x']), float(r['touchdown_y']), float(r['touchdown_yaw_err'])


def ours(law, tag):
    for f in sorted(glob.glob(f'{HERE}/results/campaign_offset/{law}_{tag}_off_r*_contact.json')):
        r = json.load(open(f)); a = r['aim_xy']
        yield r['centre_xy'][0] - a[0], r['centre_xy'][1] - a[1], r['heading_rel_carrier_deg']


if __name__ == '__main__':
    out, raptor = sys.argv[1], sys.argv[2]
    width = float(sys.argv[sys.argv.index('--width') + 1]) if '--width' in sys.argv else 161.0
    plt.rcParams.update({'font.family': 'serif', 'font.serif': ['DejaVu Serif'],
                         'mathtext.fontset': 'dejavuserif', 'font.size': 8.5,
                         'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5, 'axes.linewidth': 0.6,
                         'figure.dpi': 350, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.01})
    only = sys.argv[sys.argv.index('--only') + 1] if '--only' in sys.argv else 'all'
    inh = [('inherited MPC', INK['inherited'], lambda y: inherited(raptor, y))]
    law = [('MPC law, this stack', INK['mpc'], lambda y: ours('mpc', 'yaw' + y.replace('.', 'p'))),
           ('PID law, this stack', INK['pid'], lambda y: ours('pid', 'yaw' + y.replace('.', 'p')))]
    series = inh if only == 'inherited' else law if only == 'laws' else inh + law
    nc = len(series) + 1
    fig, axs = plt.subplots(2, nc, figsize=(width / 25.4, width / 25.4 * (0.52 if nc > 3 else 0.72)),
                            gridspec_kw={'width_ratios': [1] * len(series) + [0.75]})
    letters = iter('abcdefgh')
    for row, (yaw, lab) in enumerate((('0.0', 'straight carrier'), ('0.15', 'turning, 0.15 rad/s'))):
        head = {}
        for col, (name, colour, gen) in enumerate(series):
            ax = axs[row][col]
            ax.add_patch(Rectangle((-HX, -HY), 2*HX, 2*HY, fc='none', ec=INK['deck'], lw=1.0, zorder=1))
            hs, on = [], 0
            for x, y, h in gen(yaw):
                a, b = skids(x, y, h); hs.append(abs(h))
                inside = all(abs(px) <= HX and abs(py) <= HY for seg in (a, b) for px, py in seg)
                on += inside
                for seg in (a, b):
                    ax.plot(*zip(*seg), color=colour, lw=0.8, alpha=0.8,
                            zorder=3 if inside else 2)
            head[name] = hs
            ax.text(0.03, 0.95, f'({next(letters)})', transform=ax.transAxes, va='top', fontsize=8)
            ax.text(0.97, 0.95, f'{on}/{len(hs)}', transform=ax.transAxes, ha='right', va='top', fontsize=7.5)
            ax.set_aspect('equal'); ax.set_xlim(-0.85, 0.85); ax.set_ylim(-0.75, 0.75)
            ax.set_xticks([-0.5, 0, 0.5]); ax.set_yticks([-0.5, 0, 0.5]); ax.grid(alpha=0.25, lw=0.4)
            if row == 0: ax.set_title(name, fontsize=8)
            if row == 1: ax.set_xlabel('along the carrier (m)')
            if col == 0: ax.set_ylabel(f'{lab}\nacross (m)', fontsize=8)
        ax = axs[row][len(series)]
        short = {'inherited MPC': 'inh.', 'MPC law, this stack': 'MPC', 'PID law, this stack': 'PID'}
        ax.boxplot([head[n] for n, _, _ in series], vert=True, widths=0.55,
                   labels=[short[n] for n, _, _ in series], medianprops=dict(color='k', lw=1.0),
                   flierprops=dict(marker='.', ms=3, mec='#888'))
        ax.set_yscale('symlog', linthresh=10); ax.set_ylim(0, 200)
        ax.set_ylabel('heading error (deg)', fontsize=8); ax.grid(alpha=0.25, lw=0.4, axis='y')
        ax.text(0.04, 0.95, f'({next(letters)})', transform=ax.transAxes, va='top', fontsize=8)
        ax.tick_params(labelsize=7)
        print(f'{lab}: ' + '  '.join(f'{n} median |yaw| {np.median(v):.1f} deg' for n, v in head.items()))
    fig.tight_layout(pad=0.4, h_pad=0.8, w_pad=0.7)
    fig.savefig(out); print('wrote', out)
