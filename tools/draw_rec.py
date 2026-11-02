#!/usr/bin/env python3
"""Draw the detections onto a flight recording, after the flight.

    usage: draw_rec.py <rec.mjpeg> <run.csv> [out.avi]

REC=<file>.mjpeg on the vehicle stores the camera's JPEG frames untouched, so the detector
keeps its rate; this redoes the detection on every stored frame with the same detector
(DETECT_HALF as in flight) and draws it as the live REC_DRAW=1 recorder would, with the
run's phase, height and offset from the CSV row that saw the frame. Output: MJPG .avi at
the camera's 30 frames a second, next to the recording unless named. Run it on the PC after
copying the results; on the Pi it takes minutes.
"""
import csv, os, sys
import cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import vision


def main(rec, run_csv, out=None):
    out = out or os.path.splitext(rec)[0] + '_drawn.avi'
    rows = [r for r in csv.DictReader(open(run_csv)) if r['n_frames']]
    cap = cv2.VideoCapture(rec)
    if not cap.isOpened():
        sys.exit(f'cannot open {rec}')
    wr, k, j = None, 0, 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        k += 1
        if wr is None:
            h, w = frame.shape[:2]
            wr = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'MJPG'), 30, (w, h))
        det = vision.detect_all(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), frame.shape[1] / 2, frame.shape[0] / 2)
        for i, (u, v, s, *_) in det.items():
            c = (int(frame.shape[1] / 2 + u), int(frame.shape[0] / 2 + v))
            cv2.circle(frame, c, int(s / 2), (0, 255, 0), 2)
            cv2.putText(frame, str(i), c, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        while j + 1 < len(rows) and int(rows[j + 1]['n_frames']) <= k:   # the last loop tick that had seen this frame
            j += 1
        r = rows[j]
        txt = f"{r['phase']}  alt {float(r['alt']):.2f} m" + (f"  e ({float(r['e_n']):+.2f}, {float(r['e_e']):+.2f}, {float(r['e_d']):+.2f}) m" if r['e_n'] else '')
        cv2.putText(frame, txt, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        wr.write(frame)
        if k % 300 == 0:
            print(f'{k} frames', flush=True)
    if wr is not None:
        wr.release()
    print(f'{k} frames -> {out}')


if __name__ == '__main__':
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    main(*sys.argv[1:4])
