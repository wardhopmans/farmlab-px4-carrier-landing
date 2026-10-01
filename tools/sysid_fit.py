#!/usr/bin/env python3
"""Fit a second-order-plus-dead-time plant to a velocity-step run on THIS stack.

    usage: sysid_fit.py <velstep.csv>

The commanded east velocity u_e is a +-0.6 m/s square wave; the response is the
ground-truth east velocity (differentiated position). The fit is a grid search over
(wn, zeta, dead time) minimising the RMS error of the simulated response, plus the
phase margin and crossover the current k gives on the fitted plant - so the gains can
be judged against the plant that actually flew, not the previous repo's.
"""
import csv, math, sys
import numpy as np

rows = [r for r in csv.DictReader(open(sys.argv[1])) if r['phase'] == 'transit']
f = lambda k: np.array([float(r[k]) if r[k] not in ('', 'nan') else np.nan for r in rows])
t, u = f('t_sim'), f('u_e')
v_gt = np.gradient(f('gt_de'), t); v_gt = np.convolve(v_gt, np.ones(5)/5, 'same')
v_ekf = f('ekf_ve')
dt = float(np.median(np.diff(t)))


def simulate(wn, z, dead):
    delay = int(round(dead / dt)); hist = [0.0] * (delay + 1); vel = acc = 0.0; out = np.zeros(len(t))
    for i in range(len(t)):
        hist.append(u[i] if np.isfinite(u[i]) else 0.0); ud = hist.pop(0)
        acc += (wn*wn*(ud - vel) - 2*z*wn*acc) * dt; vel += acc * dt; out[i] = vel
    return out


best = None
for wn in np.arange(1.5, 6.01, 0.25):
    for z in np.arange(0.4, 1.21, 0.05):
        for dead in np.arange(0.0, 0.5, 0.025):
            r = np.sqrt(np.nanmean((simulate(wn, z, dead) - v_gt) ** 2))
            if best is None or r < best[0]:
                best = (r, wn, z, dead)
r, wn, z, dead = best
print(f"fit on ground-truth velocity ({len(t)} samples, {t[-1]-t[0]:.0f} s):")
print(f"  wn {wn:.2f} rad/s   zeta {z:.2f}   dead time {dead*1000:.0f} ms   rms {r*1000:.0f} mm/s")
print(f"  previous repo: wn 3.00  zeta 0.85  dead 211 ms")
# phase margin of k on this plant: loop L(s) = k * G(s) / s with G second order + delay
k = 0.9351
def L_mag_phase(w):
    G = (wn*wn) / (complex(wn*wn - w*w, 2*z*wn*w))
    L = k * G / complex(0, w) * np.exp(-1j * w * dead)
    return abs(L), math.degrees(math.atan2(L.imag, L.real))
ws = np.logspace(-1, 1, 4000); mags = np.array([L_mag_phase(w)[0] for w in ws])
wc = ws[np.argmin(abs(mags - 1))]; pm = 180 + L_mag_phase(wc)[1]
print(f"  with k = {k}: crossover {wc:.3f} rad/s, phase margin {pm:.1f} deg  (designed for 50 deg at 0.897 on the old plant)")
# the k that would give 50 deg here
for kk in np.arange(0.3, 2.0, 0.01):
    k = kk; mags = np.array([L_mag_phase(w)[0] for w in ws]); wc2 = ws[np.argmin(abs(mags - 1))]
    if 180 + L_mag_phase(wc2)[1] < 50:
        print(f"  k for 50 deg on THIS plant: {kk-0.01:.2f}  (crossover {wc2:.3f} rad/s)"); break
