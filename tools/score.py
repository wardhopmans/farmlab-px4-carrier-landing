#!/usr/bin/env python3
"""Score a directory of runs: centre-to-marker at first contact, and skids inside the capture area.

    usage: score.py results/<set>
"""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config

def mad(a):
    a = np.asarray(a, float); return float(np.median(np.abs(a - np.median(a))))

def inside(rec, hx, hy):
    """Both skids within the capture rectangle, which is centred on the AIM point (the skids are
    recorded in the carrier frame, whose origin is the rover, 0.25 m behind the aim)."""
    ax, ay = rec['aim_xy']
    return all(abs(x - ax) <= hx and abs(y - ay) <= hy
               for side in rec['skids'].values() for x, y in side)

def main(d):
    C = config.load(); g = lambda k: config.get(C, k)
    hx, hy = g('mechanism.capture_x') / 2, g('mechanism.capture_y') / 2
    recs = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(d, '*_contact.json')))]
    if not recs:
        print(f'no contact records in {d}'); return
    b = [r['centre_to_marker_mm'] for r in recs]
    n_in = sum(inside(r, hx, hy) for r in recs)
    hd = [r['heading_rel_carrier_deg'] for r in recs]
    print(f'{d}:  n={len(recs)}')
    print(f'  centre -> marker at first contact   median {np.median(b):6.1f} mm   MAD {mad(b):5.1f}')
    print(f'  both skids inside {g("mechanism.capture_x")*1000:.0f} x {g("mechanism.capture_y")*1000:.0f} mm   {n_in}/{len(recs)}')
    print(f'  heading relative to carrier         median {np.median(hd):+6.1f} deg  range {min(hd):+.0f}..{max(hd):+.0f}')

if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'results')
