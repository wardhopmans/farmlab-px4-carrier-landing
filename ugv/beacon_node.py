#!/usr/bin/env python3
"""The carrier's beacon as a ROS 2 topic: /carrier/fix, geometry_msgs/PointStamped, NED metres
in the local frame shared with the UAV. Runs on the carrier's Pi; external applications
subscribe to the same topic. Position only - the carrier's velocity and heading are not sent.

    python3 -m ugv.beacon_node --sim      the carrier model's true pose over gz transport,
                                              sampled, delayed and noised like a beacon
                                              (BEACON_SIGMA_M / BEACON_RATE_HZ / BEACON_LATENCY_S,
                                              defaults from config.yaml) - the same model the
                                              in-process io_gz.beacon_fix_ned applies
    python3 -m ugv.beacon_node            Marvelmind over USB: to be written against the lab's unit
"""
import os, sys, threading
from collections import deque
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from landing import config


class SimBeacon:
    """Carrier truth from Gazebo, with a history so a fix can be served latency_s old."""
    def __init__(self, world, model):
        from gz.transport13 import Node as GzNode
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.model, self.hist, self.lock = model, deque(maxlen=400), threading.Lock()
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._on_pose)

    def _on_pose(self, m):
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        for p in m.pose:
            if p.name == self.model:
                with self.lock:
                    self.hist.append((t, p.position.y, p.position.x, -p.position.z))   # ENU -> NED
                return

    def at(self, latency):
        with self.lock:
            if not self.hist:
                return None
            t_now = self.hist[-1][0]
            old = [h for h in self.hist if h[0] <= t_now - latency]
            return old[-1] if old else self.hist[0]            # (simulation time, n, e, d)


def main():
    C = config.load(); g = lambda d: config.get(C, d)
    sigma = float(os.environ.get('BEACON_SIGMA_M', g('beacon.sigma_m')))
    rate = float(os.environ.get('BEACON_RATE_HZ', g('beacon.rate_hz')))
    latency = float(os.environ.get('BEACON_LATENCY_S', g('beacon.latency_s')))
    if '--sim' not in sys.argv:
        sys.exit('only --sim exists yet; the Marvelmind source is written against the lab unit')
    src = SimBeacon(g('sim.world'), g('sim.carrier_model'))
    rng = np.random.default_rng(0)
    rclpy.init(args=None)
    node = Node('carrier_beacon')
    pub = node.create_publisher(PointStamped, '/carrier/fix', 10)

    last = [None]
    def tick():
        s = src.at(latency)
        if s is None or (last[0] is not None and s[0] - last[0] < 1.0 / rate - 1e-3):
            return          # the stream runs on the simulation's clock, stamped with it: a slow simulation keeps the rate
        last[0] = s[0]; p = s[1:]
        msg = PointStamped(); msg.header.stamp = Time(seconds=s[0]).to_msg(); msg.header.frame_id = 'local_ned'
        noise = rng.normal(0.0, sigma, 2) if sigma > 0 else (0.0, 0.0)
        msg.point.x, msg.point.y, msg.point.z = float(p[0] + noise[0]), float(p[1] + noise[1]), float(p[2])
        pub.publish(msg)

    node.create_timer(0.5 / rate, tick)
    print(f'[beacon] /carrier/fix from the simulated carrier: sigma {sigma} m, {rate} Hz, latency {latency} s', flush=True)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
