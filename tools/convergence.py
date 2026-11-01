#!/usr/bin/env python3
"""Error against time to contact, every run of a cell overlaid.

Endpoint statistics say where a landing finished; this says whether the loop was
settling when it got there. Reads this stack's run logs and, with --inherited, the
inherited stack's truth logs, so both are drawn on one set of axes from one code path.

Sized for kaobook: 107 mm of text, 161 mm including the margin. Writes PNG at 350 dpi,
which is final size for the document, and prints the numbers for the caption.

    usage: convergence.py <out.png> [--inherited <dir>] [--width mm] [--vs-altitude]
            [--only inherited|laws|all]   one figure per claim; default all
"""
import glob, os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
HALF = 0.315                                   # deck half-width along the carrier, m
INK = {'inherited': '#D55E00', 'mpc': '#666666', 'pid': '#0072B2', 'deck': '#009E73'}  # Okabe-Ito
CELLS = (('0p0', 'yaw0p0', r'straight carrier'), ('0p15', 'yaw0p15', r'turning carrier, $0.15$ rad/s'))


def style(width_mm, rows):
    plt.rcParams.update({
        'font.family': 'serif', 'font.serif': ['DejaVu Serif'], 'mathtext.fontset': 'dejavuserif',
        'font.size': 8.5, 'axes.labelsize': 8.5, 'axes.titlesize': 8.5,
        'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5, 'legend.fontsize': 7.5,
        'axes.linewidth': 0.6, 'xtick.major.width': 0.6, 'ytick.major.width': 0.6,
        'axes.spines.top': False, 'axes.spines.right': False,
        'figure.dpi': 350, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.01,
        'pdf.fonttype': 42,
    })
    return (width_mm / 25.4, 1.55 * rows)


def ours(law, tag, d='results/campaign_offset', by_alt=False):
    for f in sorted(glob.glob(f'{HERE}/{d}/{law}_{tag}_off_r*.csv')):
        r = pd.read_csv(f)
        r = r[r.phase.isin(('track', 'descend'))]
        e = np.hypot(r.e_n, r.e_e)
        seen = r.marker != -1
        if seen.sum() < 20 or np.nanmax(e[seen]) > 3:      # a lost carrier is not a convergence story
            continue
        x = r.alt if by_alt else (r.t_sim - r.t_sim.iloc[-1])
        yield x[seen].values, e[seen].values


def inherited(root, yaw, min_fps=3.0, by_alt=False):
    """The inherited harness logs ground truth per run; error is drone minus rover."""
    for f in sorted(glob.glob(f'{root}/truth/truth_C_baseline_{yaw}_*.csv')):
        d = pd.read_csv(f)
        if 'state' not in d or len(d) < 40:
            continue
        land = d.index[d.state == 'LANDED']
        if not len(land):
            continue
        fps = (d.img_count.max() - d.img_count.min()) / (d.t_sim.max() - d.t_sim.min())
        v = d.t_sim <= d.t_sim.loc[land[0]]
        e = np.hypot(d.dx - d.rx, d.dy - d.ry)[v]
        if np.nanmax(e) > 8:
            continue
        x = (d.dz - d.rz)[v] if by_alt else (d.t_sim[v] - d.t_sim.loc[land[0]])
        yield x.values, e.values, fps


def wobble(pairs, window=15.0):
    """Residual about a rolling trend over the last `window` seconds, and its period."""
    rms, per = [], []
    for t, e in pairs:
        m = np.asarray(t) > -window
        if m.sum() < 40:
            continue
        y = pd.Series(np.asarray(e)[m])
        res = (y - y.rolling(31, center=True, min_periods=5).mean()).dropna().values
        rms.append(np.std(res))
        dt = np.median(np.diff(np.asarray(t)[m]))
        if len(res) > 48:
            fr = np.fft.rfftfreq(len(res), dt); P = np.abs(np.fft.rfft(res - res.mean()))
            b = (fr > 0.03) & (fr < 3.0)
            if b.any():
                per.append(1 / fr[b][np.argmax(P[b])])
    return (np.median(rms) if rms else np.nan, np.median(per) if per else np.nan, len(rms))


def panel(ax, pairs, colour, tag, name, by_alt=False):
    """Log error against time to contact: the range spans two decades, so a linear
    axis either clips the inherited runs or flattens this stack's."""
    for t, e in pairs:
        ax.plot(t, np.maximum(np.asarray(e), 3e-3), color=colour, lw=0.7, alpha=0.75,
                solid_joinstyle='round')
    ax.axhline(HALF, color=INK['deck'], ls=(0, (4, 2)), lw=0.9, zorder=5)
    w, p, n = wobble(pairs)
    ax.text(0.025, 0.93, tag, transform=ax.transAxes, ha='left', va='top', fontsize=8)
    ax.text(0.975, 0.93, f'$n={n}$', transform=ax.transAxes, ha='right', va='top', fontsize=7.5)
    ax.set_yscale('log'); ax.set_ylim(5e-3, 4)
    ax.set_xlim((2.6, 0) if by_alt else (-20, 0))
    ax.grid(alpha=0.25, lw=0.4, which='both')
    return w, p, n


if __name__ == '__main__':
    out = sys.argv[1]
    root = sys.argv[sys.argv.index('--inherited') + 1] if '--inherited' in sys.argv else None
    width = float(sys.argv[sys.argv.index('--width') + 1]) if '--width' in sys.argv else 161.0
    only = sys.argv[sys.argv.index('--only') + 1] if '--only' in sys.argv else (
        'inherited' if '--baseline-only' in sys.argv else 'all')
    by_alt = '--vs-altitude' in sys.argv

    inh = [('inherited MPC', None, INK['inherited'])] if root else []
    law = [('MPC law, this stack', 'mpc', INK['mpc']), ('PID law, this stack', 'pid', INK['pid'])]
    rows = inh if only == 'inherited' else law if only == 'laws' else inh + law
    base_only = only == 'inherited'
    w, h = style(width, len(rows))
    fig, axs = plt.subplots(len(rows), 2, figsize=(w, h * 1.0), sharex=True, sharey=True, squeeze=False)
    letters = iter('abcdefgh')
    if not by_alt:
        print(f'{"series":24s} {"cell":26s} {"n":>3s} {"wobble":>9s} {"period":>8s}')
    for r, (name, law, colour) in enumerate(rows):
        for c, (yawi, yawo, lab) in enumerate(CELLS):
            if law is None:
                raw = list(inherited(root, yawi, by_alt=by_alt))
                pairs = [(t, e) for t, e, f in raw if f >= 3.0]
                if base_only:                       # show the stalled-camera runs too, in grey
                    for t, e, f in raw:
                        if f < 3.0:
                            axs[r][c].plot(t, e, color='#BBBBBB', lw=0.7, alpha=0.9, zorder=1)
            else:
                pairs = list(ours(law, yawo, by_alt=by_alt))
            wb, pe, n = panel(axs[r][c], pairs, colour, f'({next(letters)})', name, by_alt)
            if r == 0:
                axs[r][c].set_title(lab, fontsize=8.5, pad=4)
            if c == 1:                                   # series identified once, on the right edge
                axs[r][c].text(1.015, 0.5, name, transform=axs[r][c].transAxes, rotation=270,
                               ha='left', va='center', fontsize=8)
            if r == len(rows) - 1:
                axs[r][c].set_xlabel('height above the deck (m)' if by_alt else 'time relative to contact (s)')
            if c == 0:
                axs[r][c].set_ylabel('horizontal error (m)')
            if not by_alt:          # the wobble window is in seconds; meaningless on an altitude axis
                print(f'{name:24s} {lab:26s} {n:3d} {wb*1000:7.0f} mm {pe:6.2f} s')
    axs[0][0].annotate('deck half-width, 0.315 m', xy=(1.5 if by_alt else -11.5, HALF * 1.25), fontsize=6.8,
                       color=INK['deck'], va='bottom')
    fig.tight_layout(pad=0.4, h_pad=0.9, w_pad=1.0)
    fig.savefig(out)
    print('wrote', out)
