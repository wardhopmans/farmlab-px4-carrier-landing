#!/usr/bin/env python3
"""Everything that can be checked without a simulator. Run before the first flight."""
import math, os, sys
import numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config, control, estimate, geometry, vision

C = config.load(); g = lambda d: config.get(C, d)
fx, cx, cy = g('camera.fx'), g('camera.cx'), g('camera.cy')
ok = True
def check(name, cond, detail=''):
    global ok; ok &= bool(cond); print(f'  [{"ok" if cond else "FAIL"}] {name} {detail}')

# geometry: level vehicle, marker straight below at 2 m -> offset (0,0,+2)
q0 = (1.0, 0.0, 0.0, 0.0)
p = geometry.marker_offset_ned(0, 0, fx * 0.15 / 2.0, q0, fx, 0.15, [0, 0, 0])
check('range from apparent size', abs(p[2] - 2.0) < 1e-9, f'down={p[2]:.3f}')
# +u is body RIGHT = +east at yaw 0;  +v is body BACKWARD = -north
p = geometry.marker_offset_ned(100, 0, fx * 0.15 / 2.0, q0, fx, 0.15, [0, 0, 0])
check('+u maps to +east (right)', p[1] > 0.1 and abs(p[0]) < 1e-6, f'n={p[0]:+.3f} e={p[1]:+.3f}')
p = geometry.marker_offset_ned(0, 100, fx * 0.15 / 2.0, q0, fx, 0.15, [0, 0, 0])
check('+v maps to -north (backward)', p[0] < -0.1 and abs(p[1]) < 1e-6, f'n={p[0]:+.3f} e={p[1]:+.3f}')
# yaw 90 deg (facing east): body right is now SOUTH
qy = (np.cos(np.pi/4), 0.0, 0.0, np.sin(np.pi/4))
p = geometry.marker_offset_ned(100, 0, fx * 0.15 / 2.0, qy, fx, 0.15, [0, 0, 0])
check('yaw rotates the mapping', p[0] < -0.1 and abs(p[1]) < 1e-6, f'n={p[0]:+.3f} e={p[1]:+.3f}')
# camera lever arm: 10 deg roll moves the camera sideways by cam_z*sin(10)
qr = (np.cos(np.radians(5)), np.sin(np.radians(5)), 0.0, 0.0)
p0 = geometry.marker_offset_ned(0, 0, fx*0.15/2.0, qr, fx, 0.15, [0, 0, 0])
p1 = geometry.marker_offset_ned(0, 0, fx*0.15/2.0, qr, fx, 0.15, [0, 0, -0.1])
# a positive roll tips the top of the vehicle to the RIGHT, so a camera above the
# body moves +east: the lever arm is +cam_z*sin(roll)
check('camera lever arm applied', abs((p1 - p0)[1] - (+0.1*np.sin(np.radians(10)))) < 1e-9,
      f'east shift={(p1 - p0)[1]:+.4f}')

# carrier frame -> NED: heading east, 1 m to the LEFT is 1 m NORTH
v = geometry.carrier_to_ned(0.0, 1.0, np.pi/2)
check('carrier-frame left is north when heading east', abs(v[0]-1) < 1e-9 and abs(v[1]) < 1e-9, f'ned={v.round(3)}')
a, l = geometry.to_carrier_frame(np.r_[geometry.carrier_to_ned(0.3, -0.2, 0.7), 0.0], np.zeros(3), 0.7)
check('carrier frame round trip', abs(a-0.3) < 1e-9 and abs(l+0.2) < 1e-9, f'({a:.3f}, {l:.3f})')

# vision on the shipped marker, scaled to 30 px (hover) and 18 px (floor)
sheet = cv2.imread(os.path.join(os.path.dirname(__file__), '..', 'sim', 'carrier', 'marker_7.png'), 0)
for px in (30, 18):
    canvas = np.full((960, 1280), 255, np.uint8)
    s = cv2.resize(sheet, (int(px * 8 / 6),) * 2, interpolation=cv2.INTER_AREA)
    s = cv2.GaussianBlur(s, (0, 0), 0.8)
    h, w = s.shape; canvas[480-h//2:480-h//2+h, 640-w//2:640-w//2+w] = s
    det = vision.detect_all(canvas, cx, cy).get(7)
    check(f'marker decodes at {px} px', det is not None and abs(det[2] - px) < 3,
          f'size={det[2]:.1f}' if det else 'none')

# control: closed loop on the identified plant, unit step, 50 deg PM -> modest overshoot
t, y = control.sopdt_step(g('control.k'), g('plant.wn'), g('plant.zeta'), g('plant.t_dead'))
over = (y.max() - 1.0) * 100
check('k on the identified plant: settles', abs(y[-1] - 1.0) < 0.02, f'final={y[-1]:.3f}')
check('k on the identified plant: overshoot < 30 %', over < 30, f'{over:.1f} %')
u = control.law([1.0, 0.0], [0.75, 0.0], 0.9351)
check('law: u = v_c + k e', abs(u[0] - 1.6851) < 1e-6 and u[1] == 0.0, f'u={u}')
check('law: clamp', np.linalg.norm(control.law([10, 0], [0, 0], 1.0, max_v=2.0)) <= 2.0 + 1e-9)


# marker orientation -> deck heading: upright marker points image-up = forward = north at yaw 0;
# rotated 90 deg clockwise its top edge points image-right = east. A 10 deg roll must not move it.
qr10 = (math.cos(0.0873), math.sin(0.0873), 0.0, 0.0)
for name, img, qq, want in (('upright', sheet, q0, 0.0), ('rotated 90 cw', cv2.rotate(sheet, cv2.ROTATE_90_CLOCKWISE), q0, 90.0),
                            ('upright, 10 deg roll', sheet, qr10, 0.0)):
    canvas = np.full((720, 1280), 255, np.uint8)
    sm = cv2.resize(img, (80, 80), interpolation=cv2.INTER_AREA); canvas[320:400, 600:680] = sm
    d = vision.detect_all(canvas, cx, cy).get(7)
    psi = math.degrees(geometry.marker_heading_ned(d[0], d[1], d[3], d[4], qq, fx)) if d else float('nan')
    check(f'marker heading, {name}', d is not None and abs(psi - want) < 1.5, f'{psi:+.1f} deg')

# estimator: carrier at 0.75 m/s north, drone at 0.50 -> the error grows at 0.25 m/s -> v_c = 0.75
est = estimate.Carrier(0.3, 0.5)
for kk in range(60):
    st = est.update(kk * 0.05, (0.25 * kk * 0.05, 0.0), (0.5, 0.0, 0.0), 0.3, 7)
check('estimator: v_c = v_drone + de/dt', abs(st[0] - 0.75) < 0.01 and abs(st[1]) < 1e-9, f'v_n={st[0]:.3f}')
check('estimator: heading passes through', abs(st[2] - 0.3) < 1e-9, f'{st[2]:.3f}')

print('\nALL OK' if ok else '\nFAILURES above'); sys.exit(0 if ok else 1)
