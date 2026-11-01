#!/usr/bin/env python3
"""Score the inherited stack and this one on the same deck, by the SKIDS, not the centre.

A capture mechanism holds the landing gear, so the question is where the gear lands.
The inherited campaign logs only the touchdown centre and yaw, so its four skid ends are
reconstructed from the shared X500 geometry; this stack records them directly.

    usage: compare_stacks.py <raptor_campaign.csv> <dir>:<law>_yaw<rate> [...]
"""
import csv, glob, json, os, sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
L, S = g('vehicle.skid_len'), g('vehicle.skid_sep')
HX, HY = g('mechanism.capture_x') / 2, g('mechanism.capture_y') / 2


def ends(x, y, yaw_deg):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    return [(x + c*ex - s*ey, y + s*ex + c*ey) for ex in (-L/2, L/2) for ey in (-S/2, S/2)]


def outside(pts):
    """How far the worst skid end sits outside the deck, metres; negative is margin."""
    return max(max(abs(px) - HX, abs(py) - HY) for px, py in pts)


def raptor(path, yaw):
    for r in csv.DictReader(open(path)):
        if r['validity'] == 'void_no_arm' or '_baseline_' not in r['run_id'] or r['yaw_rate_cmd'] != yaw:
            continue
        if r['touchdown_x'] in ('', 'nan') or r['touchdown_yaw_err'] in ('', 'nan'):
            continue
        x, y = float(r['touchdown_x']), float(r['touchdown_y'])
        yield (x, y), float(r['touchdown_yaw_err']), ends(x, y, float(r['touchdown_yaw_err']))


def ours(d, tag):
    for f in sorted(glob.glob(f'{d}/{tag}_r*_contact.json')):
        r = json.load(open(f)); a = np.array(r['aim_xy'])
        c = np.array(r['centre_xy']) - a
        yield tuple(c), r['heading_rel_carrier_deg'], [(p[0]-a[0], p[1]-a[1]) for s in r['skids'].values() for p in s]


def report(name, runs):
    runs = list(runs)
    if not runs:
        return
    o = np.array([outside(e) for _, _, e in runs])
    cen = sum(abs(c[0]) <= HX and abs(c[1]) <= HY for c, _, _ in runs)
    yaw = np.median([abs(y) for _, y, _ in runs])
    print(f'{name:32s} n {len(runs):3d}   centre on deck {cen:3d}/{len(runs):<3d}   '
          f'SKIDS on deck {int((o <= 0).sum()):3d}/{len(runs):<3d}   '
          f'median worst skid {o.mean()*0+np.median(o)*1000:+6.0f} mm   median |yaw| {yaw:5.1f} deg')


if __name__ == '__main__':
    print(f'deck {2*HX:.3f} x {2*HY:.3f} m, X500 skids {L:.3f} m long, {S:.3f} m apart\n')
    csv_path = sys.argv[1]
    for yaw in ('0.0', '0.15'):
        report(f'inherited MPC, yaw {yaw}', raptor(csv_path, yaw))
    for spec in sys.argv[2:]:
        d, tag = spec.split(':')
        report(f'{tag} [{os.path.basename(d)}]', ours(d, tag))
