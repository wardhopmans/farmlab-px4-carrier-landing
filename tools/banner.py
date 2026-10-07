#!/usr/bin/env python3
"""Per-frame banner and state panel for the presentation clip.

The banner strip carries time, altitude, marker and error; the state panel, overlaid at
the top right of the simulation view, carries the mission state and what the vehicle
believes about the carrier - speed and heading estimated from the markers.

Rendered from the run CSV at the recorded frames' simulation stamps, so the numbers
on screen are the numbers the loop had. Also writes a title card and an end card.

    usage: banner.py <run.csv> <recdir>
"""
import csv, glob, json, os, sys
import numpy as np, cv2

W, H = 1764, 56
PHASE = {'connect': 'TAKE-OFF', 'transit': 'APPROACH  on the carrier\'s beacon fix (position only)',
         'check': 'ACQUIRED  frame self-check', 'track': 'TRACKING  at hover, camera only', 'descend': 'DESCENDING',
         'done': 'TOUCHDOWN'}
SW, SH = 600, 112                                      # state panel, top right of the simulation view


def text(img, s, x, y, scale=0.7, colour=(235, 235, 235), thick=1):
    cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, thick, cv2.LINE_AA)


def main(csv_path, recdir):
    rows = list(csv.DictReader(open(csv_path)))
    ts = np.array([float(r['t_sim']) for r in rows])
    out = os.path.join(recdir, 'banner'); os.makedirs(out, exist_ok=True)
    out_s = os.path.join(recdir, 'state'); os.makedirs(out_s, exist_ok=True)
    stamps = sorted(float(os.path.basename(p)[:-4]) for p in glob.glob(os.path.join(recdir, 'cam', '*.png')))
    for st in stamps:
        r = rows[min(int(np.searchsorted(ts, st)), len(rows) - 1)]
        img = np.full((H, W, 3), 20, np.uint8)
        text(img, PHASE.get(r['phase'], r['phase']), 16, 36, 0.8, (120, 200, 255), 2)
        e = np.hypot(float(r['e_n']), float(r['e_e'])) if r['e_n'] not in ('', 'nan') else None
        mk = {'7': '50 mm (aim)', '5': '150 mm', '3': '300 mm', '-1': 'none'}.get(r['marker'], r['marker'])
        text(img, f"t = {st:5.1f} s", 640, 36)
        text(img, f"altitude {float(r['alt']):4.2f} m", 800, 36)
        text(img, f"marker: {mk}", 1030, 36)
        text(img, f"vision error {e*1000:4.0f} mm" if e is not None else "vision error  --", 1300, 36)
        text(img, "loop closed" if r['loop_closed'] == '1' else "feedforward only", 1560, 36,
             0.7, (120, 255, 150) if r['loop_closed'] == '1' else (120, 160, 255))
        cv2.imwrite(os.path.join(out, f'{st:09.3f}.png'), img)
        # state panel: phase, and the carrier as the vehicle estimates it
        sp = np.full((SH, SW, 3), 22, np.uint8); cv2.rectangle(sp, (0, 0), (SW - 1, SH - 1), (90, 90, 90), 1)
        text(sp, PHASE.get(r['phase'], r['phase']), 14, 34, 0.75, (120, 200, 255), 2)
        if r['est_yaw'] not in ('', 'nan') and r['phase'] not in ('connect', 'transit'):
            spd = np.hypot(float(r['vc_n']), float(r['vc_e']))
            hdg = (np.degrees(float(r['est_yaw'])) + 360) % 360
            text(sp, f"carrier: {spd:4.2f} m/s, heading {hdg:5.1f} deg  (estimated from the markers)", 14, 68, 0.52)
        else:
            text(sp, "carrier: velocity and heading unknown - nothing received", 14, 68, 0.55, (160, 160, 160))
        text(sp, f"marker {mk}   |   " + ("loop closed" if r['loop_closed'] == '1' else "feedforward only"), 14, 98, 0.55,
             (120, 255, 150) if r['loop_closed'] == '1' else (120, 160, 255))
        cv2.imwrite(os.path.join(out_s, f'{st:09.3f}.png'), sp)
    print(f"[banner] {len(stamps)} frames -> {out} and {out_s}")


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
