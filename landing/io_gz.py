"""Gazebo transport, directly: cameras, ground truth, the carrier's odometry and command.

No ROS bridge. Ground truth is for SCORING and the pre-flight frame check only; the
law sees the camera and the carrier's odometry, nothing else.

Recording (off by default): REC_DIR=<dir> saves every camera at REC_FPS frames per
SIMULATION second, encoded on a worker thread behind a bounded queue, so a slow
disk drops frames instead of stalling the detector.
"""
import math, os, queue, threading
from collections import deque
import numpy as np
import cv2
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist

_REC = os.environ.get('REC_DIR')
# Cooperative-channel degradation, for testing how much of the landing accuracy
# rests on the carrier's report. Nominal is exact odometry; a GNSS+compass on a
# car is roughly: speed within 5-10 %, heading within 5 deg, 0.1-0.2 m/s of
# velocity noise, a few hundred ms of latency.
_SPEED_SCALE = float(os.environ.get('COOP_SPEED_SCALE', '1.0'))
_HEADING_BIAS = math.radians(float(os.environ.get('COOP_HEADING_BIAS_DEG', '0.0')))
_VEL_NOISE = float(os.environ.get('COOP_VEL_NOISE', '0.0'))        # m/s, 1 sigma per axis
_LATENCY = float(os.environ.get('COOP_LATENCY_S', '0.0'))
_REC_FPS = float(os.environ.get('REC_FPS', '10'))


def _yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


class Gz:
    def __init__(self, world, drone_model, carrier_model, on_frame=None):
        self.node = Node()
        self.lock = threading.Lock()
        self.on_frame = on_frame                        # (gray, stamp) -> detections or None
        self.det, self.det_t, self.n_frames = None, -1.0, 0
        self.gt, self.hist, self.t_sim = {}, {}, 0.0    # ENU poses, with history for truth_at
        self.od = None                                  # (t, v_fwd, w, yaw_enu) from /r1/odom
        self.od_hist = deque(maxlen=200)                # for the latency knob
        self.rng = np.random.default_rng(0)
        self.drone, self.carrier = drone_model, carrier_model
        cams = {'cam': f'/world/{world}/model/{drone_model}/link/camera_link/sensor/imager/image',
                'chase': '/chase/image'}
        self.rec, self.rec_last = None, {}
        if _REC:
            for k in cams:
                os.makedirs(os.path.join(_REC, k), exist_ok=True)
            self.rec = queue.Queue(maxsize=48)
            threading.Thread(target=self._encode, daemon=True).start()
        self.node.subscribe(Image, cams['cam'], lambda m: self._on_image(m, 'cam', True))
        self.node.subscribe(Image, cams['chase'], lambda m: self._on_image(m, 'chase', False))
        self.node.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._on_pose)
        self.node.subscribe(Odometry, '/r1/odom', self._on_odom)
        self.cmd = self.node.advertise('/r1/cmd_vel', Twist)

    # ---------------------------------------------------------------- cameras
    def _on_image(self, m, key, detect):
        a = np.frombuffer(m.data, np.uint8)
        try:
            rgb = a.reshape(m.height, m.width, 3)
        except ValueError:
            return
        stamp = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        det = None
        if detect:
            det = self.on_frame(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), stamp) if self.on_frame else None
            with self.lock:
                self.n_frames += 1
                if det:
                    self.det, self.det_t = det, stamp
        if self.rec is not None and stamp - self.rec_last.get(key, -1.0) >= 1.0 / _REC_FPS:
            self.rec_last[key] = stamp
            try:
                self.rec.put_nowait((key, stamp, rgb.copy(), det))
            except queue.Full:
                pass

    def _encode(self):
        while True:
            key, stamp, rgb, det = self.rec.get()
            img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            if key == 'cam' and det:
                for i, (u, v, s) in det.items():
                    cv2.circle(img, (int(640 + u), int(480 + v)), int(s / 2), (0, 0, 255), 2)
            cv2.imwrite(os.path.join(_REC, key, f'{stamp:09.3f}.png'), img)

    def latest_detection(self):
        with self.lock:
            return self.det, self.det_t

    # ---------------------------------------------------------------- truth
    def _on_pose(self, m):
        ts = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        with self.lock:
            self.t_sim = ts
            for p in m.pose:
                if p.name in (self.drone, self.carrier):
                    o = p.orientation
                    pose = (p.position.x, p.position.y, p.position.z, o.w, o.x, o.y, o.z)
                    self.gt[p.name] = pose
                    self.hist.setdefault(p.name, deque(maxlen=600)).append((ts, pose))

    def truth(self, name):
        with self.lock:
            return self.gt.get(name)

    def truth_at(self, name, t):
        """Pose nearest simulation time t: a detection is from a frame taken in the past,
        and at 0.25 m/s a 0.4 s old frame is 40 % of the range near touchdown."""
        with self.lock:
            h = self.hist.get(name)
            return min(h, key=lambda e: abs(e[0] - t))[1] if h else None

    def sim_time(self):
        with self.lock:
            return self.t_sim

    # ---------------------------------------------------------------- carrier
    def _on_odom(self, m):
        """/r1/odom twist is in the rover's BODY frame (REP 105 child frame); yaw is in
        the odom frame, which coincides with world ENU because the rover spawns at
        yaw 0. The odometry integrates the commanded rate while the wheels slip:
        +3.7 deg in 8 s at 0.15 rad/s, measured by tools/carrier_check.py."""
        ts = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        with self.lock:
            self.od = (ts, m.twist.linear.x, m.twist.angular.z, _yaw(m.pose.orientation),
                       m.pose.position.x, m.pose.position.y)
            self.od_hist.append(self.od)

    def odom_ned(self):
        """Carrier velocity (north, east) and heading, NED, from its own odometry."""
        with self.lock:
            o = self.od
            if o is not None and _LATENCY > 0:          # serve the report that is _LATENCY old
                old = [h for h in self.od_hist if h[0] <= o[0] - _LATENCY]
                o = old[-1] if old else None
        if o is None:
            return None
        yaw_ned = math.pi / 2 - o[3] + _HEADING_BIAS
        v = o[1] * _SPEED_SCALE
        n = self.rng.normal(0.0, _VEL_NOISE, 2) if _VEL_NOISE > 0 else (0.0, 0.0)
        return (v * math.cos(yaw_ned) + n[0], v * math.sin(yaw_ned) + n[1], yaw_ned, -o[2])

    def carrier_reported_ned(self, start_enu, start_error_ned=(0.0, 0.0)):
        """Where the carrier SAYS it is: known start fix + odometry, NED. The odom
        frame is the rover's spawn frame, which is world ENU translated to the start
        pose, so world ENU = start + odom. Drifts with wheel slip; no ground truth."""
        with self.lock:
            o = self.od
        if o is None:
            return None
        e, n = start_enu[0] + o[4], start_enu[1] + o[5]
        return (n + start_error_ned[0], e + start_error_ned[1])

    def drive(self, v_forward, yaw_rate):
        t = Twist()
        t.linear.x = float(v_forward); t.angular.z = float(yaw_rate)
        self.cmd.publish(t)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def yaw_enu_to_ned(yaw_enu):
    return float(math.pi / 2 - yaw_enu)
