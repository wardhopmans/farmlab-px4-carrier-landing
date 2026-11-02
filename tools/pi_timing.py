#!/usr/bin/env python3
"""Where the time goes per camera frame on the vehicle, stage by stage, on the bench.

Opens the camera exactly as the flight code does and times, per frame: the capture with
its MJPG decode, the grey conversion, ArUco detection on the full frame, detection on a
half-size frame, detection in a window round the last detection, and the MJPG encode the
recorder costs. Prints the median of each and the frame rate each configuration implies.
Point the camera at the carrier's markers from about a metre. Props off.

    python3 tools/pi_timing.py                 # the C920, 30 s
    python3 tools/pi_timing.py --synthetic     # self-test anywhere, no camera
    python3 tools/pi_timing.py --diag          # per frame: the smallest marker's size at full res, half res raw, and refined
"""
import argparse, os, sys, time
import numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config, vision
import importlib
C = config.load(); g = lambda d: config.get(C, d)
W, H, CX, CY = g('camera.width'), g('camera.height'), g('camera.cx'), g('camera.cy')


def synthetic():
    """A 50 mm and a 150 mm marker on a grey floor, MJPG-encoded so the decode is timed too."""
    img = np.full((H, W, 3), 140, np.uint8)
    for mid, px, x, y in ((7, 60, 640, 420), (5, 180, 300, 200)):
        m = cv2.cvtColor(vision._draw(vision._DICT, mid, px), cv2.COLOR_GRAY2BGR)
        q = max(15, px // 5); cv2.rectangle(img, (x - q, y - q), (x + px + q, y + px + q), (250, 250, 250), -1)
        img[y:y + px, x:x + px] = m
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1]


def survey(seconds=4.0):
    """What the camera delivers per format and size with nothing done to the frames."""
    print(f"{'format':6s} {'size':>9s} {'asked':>6s} {'delivered':>10s} {'kB/frame':>9s}")
    for fourcc, w, h in (('MJPG', 1280, 720), ('MJPG', 960, 540), ('MJPG', 800, 448), ('MJPG', 640, 480), ('YUYV', 640, 480), ('YUYV', 800, 448)):
        c = cv2.VideoCapture(0, cv2.CAP_V4L2); c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        c.set(cv2.CAP_PROP_FRAME_WIDTH, w); c.set(cv2.CAP_PROP_FRAME_HEIGHT, h); c.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        c.set(cv2.CAP_PROP_FPS, 30); c.set(cv2.CAP_PROP_CONVERT_RGB, 0)
        got = (int(c.get(cv2.CAP_PROP_FRAME_WIDTH)), int(c.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        c.read(); t = time.time(); n = 0; kb = []
        while time.time() - t < seconds:
            ok, b = c.read(); n += ok
            if ok: kb.append(getattr(b, 'size', 0) / 1024)
        print(f'{fourcc:6s} {w}x{h:<4d} {c.get(cv2.CAP_PROP_FPS):6.0f} {n / seconds:10.1f} {np.median(kb) if kb else 0:9.0f}'
              + ('' if got == (w, h) else f'   (driver gave {got[0]}x{got[1]})'))
        c.release()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--seconds', type=float, default=30)
    ap.add_argument('--camera', action='store_true', help='survey what each format delivers, no processing')
    ap.add_argument('--synthetic', action='store_true'); ap.add_argument('--diag', action='store_true'); a = ap.parse_args()
    if a.camera:
        survey(); return
    if a.synthetic:
        jpg = synthetic(); grab = lambda: (True, cv2.imdecode(jpg, cv2.IMREAD_COLOR))
    else:
        cap = cv2.VideoCapture(0, cv2.CAP_V4L2)         # straight to V4L2: no GStreamer probe, no warning
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, W); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)           # the JPEG bytes as sent; we decode, so wait and decode are timed apart
        def grab():
            ok, b = cap.read()
            if not ok or getattr(b, 'size', 0) < 1000: return False, None
            grab.buf = b; return True, b
        grab.buf = None
    T = {k: [] for k in ('capture wait', 'decode full colour', 'to grey', 'decode half-scale grey', 'decode full grey', 'detect full', 'detect half', 'detect half+refine', 'detect window', 'encode (REC)')}
    kb = []
    half = vision._detect_half                                      # the DETECT_HALF=1 flight path, timed as it will fly
    sizes, last, t0, n, shown = [], None, time.time(), 0, 0
    while time.time() - t0 < a.seconds:
        if time.time() - t0 >= shown:                        # a line every 5 s, so a silent run is not mistaken for a hang
            print(f'  {shown:3.0f} s  {n} frames  marker on {len(sizes)}', flush=True); shown += 5
        t = time.perf_counter(); ok, buf = grab(); T['capture wait'].append(time.perf_counter() - t)
        if not ok: continue
        if a.synthetic: buf = jpg
        kb.append(buf.size / 1024)
        t = time.perf_counter(); frame = cv2.imdecode(buf, cv2.IMREAD_COLOR); T['decode full colour'].append(time.perf_counter() - t)
        t = time.perf_counter(); gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY); T['to grey'].append(time.perf_counter() - t)
        t = time.perf_counter(); cv2.imdecode(buf, cv2.IMREAD_REDUCED_GRAYSCALE_2); T['decode half-scale grey'].append(time.perf_counter() - t)
        t = time.perf_counter(); cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE); T['decode full grey'].append(time.perf_counter() - t)
        t = time.perf_counter(); det = vision.detect_all(gray, CX, CY); T['detect full'].append(time.perf_counter() - t)
        t = time.perf_counter(); vision.detect_all(cv2.pyrDown(gray), CX / 2, CY / 2); T['detect half'].append(time.perf_counter() - t)
        t = time.perf_counter(); half(gray); T['detect half+refine'].append(time.perf_counter() - t)
        if a.diag and det:                                   # where does a small marker's size come from?
            j = min(det, key=lambda k: det[k][2]); full_s = det[j][2]
            ch, idh, _ = vision._detect(cv2.pyrDown(gray)); line = f'id {j}: full {full_s:5.1f}'
            if idh is not None and j in idh.flatten():
                c2 = (ch[list(idh.flatten()).index(j)] * 2.0).astype(np.float32)
                sd = lambda c: np.linalg.norm(np.roll(c.reshape(4, 2), -1, 0) - c.reshape(4, 2), axis=1).mean()
                r = cv2.cornerSubPix(gray, c2.copy().reshape(-1, 1, 2), (5, 5), (-1, -1), vision._SUBPIX).reshape(1, 4, 2)
                mv = np.abs(r.reshape(4, 2) - c2.reshape(4, 2)).max()
                hc, hi = vision._detect_half(gray); flown = sd(hc[list(hi.flatten()).index(j)]) if hi is not None and j in hi.flatten() else float('nan')
                line += f'   half raw {sd(c2):5.1f}   refined {sd(r):5.1f}   as flown now {flown:5.1f}   corner move {mv:4.1f} px'
            else:
                line += '   not found at half size'
            if n % 10 == 0: print('  ' + line, flush=True)
        if det:
            i = max(det, key=lambda k: det[k][2]); u, v, s = det[i][:3]; sizes.append(s)
            r = int(max(1.5 * s, 120)); x0, y0 = int(CX + u), int(CY + v)
            win = gray[max(0, y0 - r):y0 + r, max(0, x0 - r):x0 + r]
            t = time.perf_counter(); vision.detect_all(win, win.shape[1] / 2, win.shape[0] / 2); T['detect window'].append(time.perf_counter() - t)
        t = time.perf_counter(); cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90]); T['encode (REC)'].append(time.perf_counter() - t)
        n += 1
    ms = {k: 1000 * float(np.median(v)) if v else float('nan') for k, v in T.items()}
    print(f'JPEG {np.median(kb):.0f} kB per frame, {np.median(kb) * n / (time.time() - t0) * 8 / 1024:.1f} Mbit/s over the USB')
    print(f'{n} frames in {time.time() - t0:.0f} s; marker seen on {len(sizes)} of them'
          + (f', largest marker median {np.median(sizes):.0f} px' if sizes else ''))
    for k, v in ms.items():
        print(f'  {k:16s} {v:6.1f} ms')
    base = ms['capture wait'] + ms['decode full colour'] + ms['to grey']
    print('implied detections per second:')
    for name, cost in (('as flown, recording', base + ms['detect full'] + ms['encode (REC)']),
                       ('recorder off its thread', base + ms['detect full']),
                       ('DETECT_HALF=1 (half + refine)', base + ms['detect half+refine']),
                       ('as flown now: raw grab, grey decode, half detect', ms['capture wait'] + ms['decode full grey'] + ms['detect half+refine']),
                       ('half-scale decode + half detect', ms['decode half-scale grey'] + ms['detect half']),
                       ('window round last detection', base + ms['detect window'])):
        print(f'  {name:28s} {1000 / cost if cost == cost else float("nan"):5.1f}/s')


if __name__ == '__main__':
    main()
