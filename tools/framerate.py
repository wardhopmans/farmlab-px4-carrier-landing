#!/usr/bin/env python3
"""Count camera frames with no processing at all, to separate render rate from callback cost.

    usage: framerate.py [seconds]
"""
import sys, time
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
sys.path.insert(0, __import__('os').path.join(__import__('os').path.dirname(__file__), '..'))
from landing import config
C = config.load(); g = lambda d: config.get(C, d)
topic = f"/world/{g('sim.world')}/model/{g('sim.drone_model')}/link/camera_link/sensor/imager/image"
n = [0]; stamps = []
def cb(m):
    n[0] += 1; stamps.append(m.header.stamp.sec + m.header.stamp.nsec * 1e-9)
node = Node()
node.subscribe(Image, topic, cb)
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
t0 = time.time(); time.sleep(secs)
sim = (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0
print(f"[framerate] {n[0]} frames in {secs:.0f} s wall = {n[0]/secs:.1f} Hz wall; "
      f"{(n[0]-1)/sim if sim else 0:.1f} Hz sim (RTF {sim/secs:.2f})")
