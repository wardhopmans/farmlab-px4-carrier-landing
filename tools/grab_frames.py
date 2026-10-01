#!/usr/bin/env python3
"""Save a few raw camera frames from a live run, with the detector's verdict drawn on.

    usage: grab_frames.py <outdir> [n] [spacing_s]
"""
import os, sys, time
import numpy as np, cv2
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config, vision
C = config.load(); g = lambda d: config.get(C, d)
out = sys.argv[1]; n = int(sys.argv[2]) if len(sys.argv) > 2 else 8
gap = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
os.makedirs(out, exist_ok=True)
topic = f"/world/{g('sim.world')}/model/{g('sim.drone_model')}/link/camera_link/sensor/imager/image"
saved = [0]; last = [0.0]; tried = [0]; hits = [0]
def cb(m):
    tried[0] += 1
    rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    d = vision.detect(gray, g('marker.id'), g('camera.cx'), g('camera.cy'))
    hits[0] += d is not None
    if saved[0] < n and time.time() - last[0] >= gap:
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.putText(bgr, f"detect: {'OK %.0f px' % d[2] if d else 'NONE'}", (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.imwrite(os.path.join(out, f'frame{saved[0]:02d}.png'), bgr)
        saved[0] += 1; last[0] = time.time()
node = Node()
node.subscribe(Image, topic, cb)
deadline = time.time() + n * gap + 20
while saved[0] < n and time.time() < deadline:
    time.sleep(0.2)
print(f'[grab] {saved[0]} frames saved; detector hit {hits[0]}/{tried[0]} frames seen')
