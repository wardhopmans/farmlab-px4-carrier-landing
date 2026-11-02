#!/usr/bin/env python3
"""Landing success against the detection rate the loop actually achieved.

The rate is measured per run as detections per second of simulation time during the
tracking and descent phases, not read from the DETECT_HZ setting: an earlier throttle
aliased the requested rate to divisions of the camera's, so the setting is not the
condition. Every attempt counts, including runs that never acquired the carrier and so
wrote no contact record, because those are failures of the rate and not missing data.

    usage: rate_figure.py <out.png> [--width mm]
"""
import glob, json, os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, HERE)
import importlib.util
spec = importlib.util.spec_from_file_location('cs', os.path.join(HERE, 'tools', 'compare_stacks.py'))
cs = importlib.util.module_from_spec(spec); spec.loader.exec_module(cs)
INK = {'pid': '#0072B2', 'mpc': '#666666'}

# every clean source of rate data: (directory glob, tag prefix for the law, condition)
SOURCES = [('results/campaign_rate33', '{law}_yaw0p0',      'straight'),
           ('results/campaign_rate33', '{law}_yaw0p15',     'turning'),
           ('results/rate_s3p33',      '{law}_yaw0p0_off',  'straight'),
           ('results/rate_s7p5',       '{law}_yaw0p0_off',  'straight'),
           ('results/rate2_s11',       '{law}_yaw0p0_off',  'straight'),
           ('results/rate2_s15',       '{law}_yaw0p0_off',  'straight'),
           ('results/rate2_s20',       '{law}_yaw0p0_off',  'straight'),
           ('results/rate2_s25',       '{law}_yaw0p0_off',  'straight'),
           ('results/campaign_offset', '{law}_yaw0p0_off',  'straight'),
           ('results/campaign_offset', '{law}_yaw0p15_off', 'turning')] + \
          [(f'results/campaign_hz{h}', 'pid_yaw0p0_off', 'straight')
           for h in ('5', '7p5', '10', '15', '20', '25', '30')] + \
          [('results/campaign_k18', 'pid_yaw0p0_off', 'straight'),
           ('results/campaign_k21', 'pid_yaw0p0_off', 'straight')]


def cell(d, tag):
    """(median achieved rate, attempts, landings with every skid on the deck, median error)."""
    rates, on, err, att = [], 0, [], 0
    for c in sorted(glob.glob(f'{HERE}/{d}/{tag}_r*.csv')):
        if '_world' in c:
            continue
        att += 1
        try:
            f = pd.read_csv(c)
        except Exception:
            att -= 1; continue                      # unreadable log: not an attempt we can rate
        tr = f[f.phase.isin(('track', 'descend'))]
        if len(tr) > 10 and tr.t_sim.max() > tr.t_sim.min():
            rates.append((tr.n_frames.max() - tr.n_frames.min()) / (tr.t_sim.max() - tr.t_sim.min()))
        j = c[:-4] + '_contact.json'
        if not os.path.exists(j):
            continue
        try:
            r = json.load(open(j))
        except Exception:
            continue
        if 'aim_xy' not in r or 'skids' not in r:
            continue
        a = r['aim_xy']; o = np.array(r['centre_xy']) - a
        if cs.outside([(p[0] - a[0], p[1] - a[1]) for s in r['skids'].values() for p in s]) <= 0:
            on += 1; err.append(float(np.hypot(*o)))
    if not rates or not att:
        return None
    return np.median(rates), att, on, (np.median(err) * 1000 if err else np.nan)


if __name__ == '__main__':
    out = sys.argv[1]
    width = float(sys.argv[sys.argv.index('--width') + 1]) if '--width' in sys.argv else 161.0
    plt.rcParams.update({'font.family': 'serif', 'font.serif': ['DejaVu Serif'],
                         'mathtext.fontset': 'dejavuserif', 'font.size': 8.5,
                         'axes.labelsize': 8.5, 'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5,
                         'legend.fontsize': 7.5, 'axes.linewidth': 0.6,
                         'axes.spines.top': False, 'axes.spines.right': False,
                         'figure.dpi': 350, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.01})
    data = {}
    for d, tagf, cond in SOURCES:
        for law in ('pid', 'mpc'):
            tag = tagf.format(law=law)
            if tagf.startswith('pid') and law != 'pid':
                continue
            r = cell(d, tag)
            if r:
                data.setdefault((cond, law), []).append(r)
    fig, axs = plt.subplots(1, 2, figsize=(width / 25.4, width / 25.4 * 0.42))
    print(f"{'cond':9s} {'law':4s} {'rate':>6s} {'att':>4s} {'on deck':>8s} {'med err':>9s}")
    for (cond, law), rows in sorted(data.items()):
        # cells at the same achieved rate come from separate campaigns; pool them
        pooled = {}
        for rt, att, on, e in rows:
            k = round(rt)
            a, o, es = pooled.get(k, (0, 0, []))
            pooled[k] = (a + att, o + on, es + ([e] if not np.isnan(e) else []))
        pts = sorted((k, v[0], v[1], np.median(v[2]) if v[2] else np.nan) for k, v in pooled.items())
        pts = [p for p in pts if p[1] >= 4]                 # a cell of fewer than four attempts says nothing
        for rt, att, on, e in pts:
            print(f'{cond:9s} {law:4s} {rt:6.0f} {att:4d} {on:4d}/{att:<3d} '
                  f'{"" if np.isnan(e) else f"{e:7.0f} mm"}')
        if not pts:
            continue
        # the turning arm has only two measured rates, so its points are not joined:
        # a line between them would draw a curve that was never measured
        style = dict(ms=3.5, lw=1.2, color=INK[law])
        marker = 'o-' if cond == 'straight' else 's'
        axs[0].plot([p[0] for p in pts], [100 * p[2] / p[1] for p in pts], marker,
                    label=f'{law.upper()}, {cond}', **style)
        ok = [(p[0], p[3]) for p in pts if not np.isnan(p[3])]
        if ok:
            axs[1].plot([v[0] for v in ok], [v[1] for v in ok], marker, **style)
    for ax, lab in ((axs[0], 'landings with every skid on the deck (%)'),
                    (axs[1], 'median error at contact (mm)')):
        ax.set_xlabel('detections per second achieved'); ax.set_ylabel(lab)
        ax.grid(alpha=0.25, lw=0.4); ax.set_xscale('log')
        ax.set_xticks([3, 5, 10, 20, 30]); ax.set_xticklabels(['3', '5', '10', '20', '30'])
    axs[0].set_ylim(-5, 105); axs[1].set_yscale('log')
    axs[0].axvspan(10.4, 11.4, color='#D55E00', alpha=0.15)
    axs[0].text(10.9, 52, 'the vehicle\ntoday', ha='center', fontsize=6.8, color='#D55E00')
    axs[0].legend(loc='upper left', frameon=False)
    axs[0].text(0.02, 0.97, '(a)', transform=axs[0].transAxes, va='top', fontsize=8)
    axs[1].text(0.02, 0.97, '(b)', transform=axs[1].transAxes, va='top', fontsize=8)
    fig.tight_layout(pad=0.4, w_pad=1.2)
    fig.savefig(out); print('wrote', out)
