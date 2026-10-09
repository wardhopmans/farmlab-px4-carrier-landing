#!/usr/bin/env python3
"""Camera bring-up on the vehicle computer: capture rate, marker detections, fx estimate, motion limit.

    usage: cam_check.py [source] [seconds]       source: V4L2 index (default 0) or a video file
    env:   CAM_W, CAM_H (default 1280x720, MJPG); MARKER_SIZE and RANGE in m -> fx = px * range / size
           LOG=file.csv writes one row per frame: t, id, u, v, apparent_px (id -1 when nothing is seen)
           REC=file.avi records every frame with the detections drawn (MJPG), to watch afterwards

With camera.fx in config.yaml the run also bins detections by the marker's apparent angular
rate between consecutive detections (deg/s), so moving the marker or panning the camera at various
speeds measures where motion blur ends detection. A V4L2 camera gets the same structural
settings as in flight (io_real: auto exposure without the frame-rate drop, autofocus off, 50 Hz).
Writes results/cam_check.jpg, the last frame with detections drawn, for a look over scp.
"""
import bisect, math, os, subprocess, sys, time
import numpy as np, cv2

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)
from landing import config, vision

src = sys.argv[1] if len(sys.argv) > 1 else '0'
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
if src.isdigit():
    from landing.io_real import _FLAGS
    for f in _FLAGS:                                           # a flag the unit lacks is skipped, not fatal
        subprocess.run(['v4l2-ctl', '-d', f'/dev/video{src}', '-c', f], capture_output=True)
    cap = cv2.VideoCapture(int(src), cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(os.environ.get('CAM_W', 1280)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(os.environ.get('CAM_H', 720)))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)                  # the newest frame, not a queue of stale ones
else:
    cap = cv2.VideoCapture(src)
if not cap.isOpened():
    sys.exit(f'cannot open {src}')
try:
    fx_cfg = config.get(config.load(), 'camera.fx')
except KeyError:
    fx_cfg = None
log = open(os.environ['LOG'], 'w') if os.environ.get('LOG') else None
rec = None                                                      # opened on the first frame, at its size

n = 0; t_det = 0.0; seen = {}; frames = []; last = None; t0 = time.time()
while time.time() - t0 < secs:
    ok, frame = cap.read()
    if not ok:
        break
    n += 1; h, w = frame.shape[:2]; t = time.time()
    det = vision.detect_all(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), w / 2, h / 2)
    t_det += time.time() - t
    for i, row in det.items():
        seen.setdefault(i, []).append(row)
    frames.append((t, det))
    if det or last is None or not last[1]:                # keep the last frame that saw a marker
        last = (frame.copy(), det)                              # OpenCV reuses the frame buffer
    if os.environ.get('REC'):
        if rec is None:
            rec = cv2.VideoWriter(os.environ['REC'], cv2.VideoWriter_fourcc(*'MJPG'), 15, (w, h))
        shown = frame.copy()
        for i, (u, v, s_, *_) in det.items():
            c = (int(w / 2 + u), int(h / 2 + v))
            cv2.circle(shown, c, int(s_ / 2), (0, 255, 0), 2); cv2.putText(shown, str(i), c, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        rec.write(shown)
    if log:
        for i, (u, v, s, *_) in (det.items() or {-1: (0.0, 0.0, 0.0, 0.0, 0.0)}.items()):
            log.write(f'{t - t0:.3f},{i},{u:.1f},{v:.1f},{s:.1f}\n')
el = time.time() - t0
if log:
    log.close()
if rec is not None:
    rec.release(); print(f'recorded {os.environ["REC"]}')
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
if seen and fx_cfg:
    # detections binned by apparent angular rate since the previous detection; the frames
    # missed in between count against that rate (camera.fx from config.yaml)
    mid = max(seen, key=lambda i: len(seen[i])); edges = [0, 2, 5, 10, 20, 40, 80]
    hits, tot = [0] * len(edges), [0] * len(edges); prev, missed = None, 0
    for t, det in frames:
        if mid in det:
            u, v = det[mid][:2]
            if prev is not None and t > prev[0]:
                rate = math.degrees(math.hypot(u - prev[1], v - prev[2]) / fx_cfg / (t - prev[0]))
                b = bisect.bisect_right(edges, rate) - 1; tot[b] += 1 + missed; hits[b] += 1
            prev, missed = (t, u, v), 0
        else:
            missed += 1
    print(f'id {mid} by apparent angular rate (fx {fx_cfg:.0f}):  '
          + '  '.join(f'{lo}-{hi} deg/s {h}/{t}' for lo, hi, h, t in zip(edges, edges[1:] + ['+'], hits, tot) if t))
frame, det = last
for i, (u, v, s, *_) in det.items():
    c = (int(w / 2 + u), int(h / 2 + v))
    cv2.circle(frame, c, int(s / 2), (0, 255, 0), 2)
    cv2.putText(frame, str(i), c, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
os.makedirs(os.path.join(ROOT, 'results'), exist_ok=True)
cv2.imwrite(os.path.join(ROOT, 'results', 'cam_check.jpg'), frame)
print('saved results/cam_check.jpg')
