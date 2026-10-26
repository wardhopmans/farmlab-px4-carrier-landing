#!/usr/bin/env python3
"""Carrier acceptance test, no PX4: does the rover do what it is told, and does it say so?

Starts a headless world, commands a body twist on /r1/cmd_vel for a few seconds, and
compares three things that each failed once already:
  achieved speed and yaw rate from ground truth (the kinematic plugin fought the
  wheels: 0.526 m/s for 0.75), the model's reported z (ground truth was once reported
  at the deck link, 0.30 m off), and the odometry on /r1/odom against ground truth
  (the cooperative channel the feedforward uses; its twist is in the BODY frame).

    usage: carrier_check.py [speed] [yaw_rate] [seconds]
"""
import math, os, subprocess, sys, time
import numpy as np
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_v_pb2 import Pose_V

HERE = os.path.dirname(os.path.abspath(__file__))
v_cmd = float(sys.argv[1]) if len(sys.argv) > 1 else 0.75
w_cmd = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
secs = float(sys.argv[3]) if len(sys.argv) > 3 else 8.0

env = dict(os.environ, GZ_IP='127.0.0.1',
           GZ_SIM_RESOURCE_PATH=f"{HERE}/../sim:{os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/models')}")
gz = subprocess.Popen(['gz', 'sim', '-r', '-s', '--headless-rendering', '--verbose=0', f'{HERE}/../sim/world.sdf'],
                      env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(6)
try:
    node = Node(); gt, od = [], []
    def yaw(q): return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    def on_pose(m):
        ts = m.header.stamp.sec + m.header.stamp.nsec*1e-9
        for p in m.pose:
            if p.name == 'carrier':
                gt.append((ts, p.position.x, p.position.y, p.position.z, yaw(p.orientation)))
    def on_odom(m):
        ts = m.header.stamp.sec + m.header.stamp.nsec*1e-9
        od.append((ts, m.twist.linear.x, m.twist.angular.z, yaw(m.pose.orientation)))
    node.subscribe(Pose_V, '/world/landing/dynamic_pose/info', on_pose)
    node.subscribe(Odometry, '/r1/odom', on_odom)
    pub = node.advertise('/r1/cmd_vel', Twist)
    t = Twist(); t.linear.x = v_cmd; t.angular.z = w_cmd
    t0 = time.time()
    while time.time() - t0 < secs:
        pub.publish(t); time.sleep(0.05)
    t.linear.x = 0.0; t.angular.z = 0.0; pub.publish(t); time.sleep(0.3)
    G = np.array(gt); O = np.array(od)
    # steady part: drop the first 2 s (the diff-drive ramps at 2 m/s^2)
    g = G[G[:, 0] > G[0, 0] + 2.0]; o = O[O[:, 0] > O[0, 0] + 2.0] if len(O) else O
    dt = g[-1, 0] - g[0, 0]
    dist = np.sum(np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])))
    dyaw = np.unwrap(g[:, 4])[-1] - np.unwrap(g[:, 4])[0]
    print(f"  commanded   {v_cmd:.3f} m/s   {w_cmd:+.3f} rad/s")
    print(f"  achieved    {dist/dt:.3f} m/s   {dyaw/dt:+.3f} rad/s   (ground truth, {dt:.1f} s sim)")
    print(f"  model z     {np.median(G[:, 3]):.4f} m   (rover base_link expected ~0.047; the deck would read ~0.40)")
    if len(o):
        print(f"  odometry    {np.median(o[:, 1]):.3f} m/s   {np.median(o[:, 2]):+.3f} rad/s   "
              f"yaw vs truth {math.degrees(np.median(((o[:, 3] - np.interp(o[:, 0], g[:, 0], np.unwrap(g[:, 4]))) + np.pi) % (2*np.pi) - np.pi)):+.1f} deg")
    else:
        print("  odometry    NONE on /r1/odom")
    ok = abs(dist/dt - v_cmd) < 0.05 and abs(dyaw/dt - w_cmd) < 0.03 and np.median(G[:, 3]) < 0.2
    print("  " + ("PASS" if ok else "FAIL"))
finally:
    gz.kill(); subprocess.run(['pkill', '-9', '-f', 'gz si[m]'], stderr=subprocess.DEVNULL)
