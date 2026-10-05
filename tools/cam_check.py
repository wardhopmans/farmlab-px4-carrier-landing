#!/usr/bin/env python3
"""Camera bring-up on the vehicle computer: capture rate, marker detections, fx estimate.

    usage: cam_check.py [source] [seconds]       source: V4L2 index (default 0) or a video file
    env:   CAM_W, CAM_H (default 1280x720, MJPG); MARKER_SIZE and RANGE in m -> fx = px * range / size

Lock focus and exposure with v4l2-ctl before trusting the numbers; this only reads.
Writes results/cam_check.jpg, the last frame with detections drawn, for a look over scp.
"""
import os, sys, time
import numpy as np, cv2

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)
from landing import vision

src = sys.argv[1] if len(sys.argv) > 1 else '0'
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
if src.isdigit():
    cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(os.environ.get('CAM_W', 1280)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(os.environ.get('CAM_H', 720)))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)                  # the newest frame, not a queue of stale ones
else:
    cap = cv2.VideoCapture(src)
if not cap.isOpened():
    sys.exit(f'cannot open {src}')

n = 0; t_det = 0.0; seen = {}; last = None; t0 = time.time()
while time.time() - t0 < secs:
    ok, frame = cap.read()
    if not ok:
        break
    n += 1; h, w = frame.shape[:2]
    t1 = time.time()
    det = vision.detect_all(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), w / 2, h / 2)
    t_det += time.time() - t1
    for i, row in det.items():
        seen.setdefault(i, []).append(row)
    last = (frame, det)
el = time.time() - t0
if n == 0:
    sys.exit('no frames')
print(f'{w}x{h}: {n} frames in {el:.1f} s = {n / el:.1f} fps; detection {1e3 * t_det / n:.1f} ms/frame')
size, rng = float(os.environ.get('MARKER_SIZE', 0)), float(os.environ.get('RANGE', 0))
for i, rows in sorted(seen.items()):
    a = np.array(rows); px = np.median(a[:, 2])
    line = f'id {i}: in {len(rows)}/{n} frames, apparent {px:.1f} px, last u={a[-1, 0]:+.1f} v={a[-1, 1]:+.1f}'
    if size > 0 and rng > 0:
        line += f'  ->  fx = {px * rng / size:.0f} px'
    print(line)
if not seen:
    print('no markers detected')
frame, det = last
for i, (u, v, s) in det.items():
    c = (int(w / 2 + u), int(h / 2 + v))
    cv2.circle(frame, c, int(s / 2), (0, 255, 0), 2)
    cv2.putText(frame, str(i), c, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
os.makedirs(os.path.join(ROOT, 'results'), exist_ok=True)
cv2.imwrite(os.path.join(ROOT, 'results', 'cam_check.jpg'), frame)
print('saved results/cam_check.jpg')
