"""Gazebo transport, directly: cameras, ground truth, the carrier's beacon fix and drive command.

No ROS bridge. Ground truth is for SCORING and the pre-flight frame check only; the
law sees the camera and a beacon fix of the carrier's POSITION, nothing else.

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
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist

_REC = os.environ.get('REC_DIR')
_REC_FPS = float(os.environ.get('REC_FPS', '10'))
_DET_HZ = float(os.environ.get('DETECT_HZ', '0'))    # >0: look at only this many frames a second, to fly another stack's camera rate


def _yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


class Gz:
    def __init__(self, world, drone_model, carrier_model, on_frame=None):
        self.node = Node()
        self.lock = threading.Lock()
        self.on_frame = on_frame                        # (gray, stamp) -> detections or None
        self.det, self.det_t, self.n_frames, self._det_next = None, -1.0, 0, -1e9
        self.gt, self.hist, self.t_sim = {}, {}, 0.0    # ENU poses, with history for truth_at
        self.fix = None                                 # (t, n, e): the carrier's last beacon fix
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
        if detect and (not _DET_HZ or stamp >= self._det_next):
            # accumulate the deadline; resetting it to the frame time aliases the rate
            # to an integer division of the camera's (30 -> 15 -> 10 ...)
            step = 1.0 / _DET_HZ if _DET_HZ else 0.0
            self._det_next = (stamp + step) if self._det_next < stamp - step else (self._det_next + step)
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
                for i, (u, v, s, *_) in det.items():
                    cv2.circle(img, (int(img.shape[1] / 2 + u), int(img.shape[0] / 2 + v)), int(s / 2), (0, 0, 255), 2)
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
    def beacon_fix_ned(self, sigma, rate_hz, latency):
        """The carrier's position as its beacon reports it, NED: a GNSS / Marvelmind model on
        the carrier's TRUE pose - sampled at rate_hz, latency old, sigma of noise per axis
        (seeded). This is the only thing the carrier sends. Velocity and heading are not in
        it; the vehicle estimates both from the markers."""
        t = self.sim_time()
        if self.fix is None or t - self.fix[0] >= 1.0 / rate_hz:
            p = self.truth_at(self.carrier, t - latency)
            if p is not None:
                n, e, _ = enu_to_ned(p[0], p[1], p[2])
                noise = self.rng.normal(0.0, sigma, 2) if sigma > 0 else (0.0, 0.0)
                self.fix = (t, n + noise[0], e + noise[1])
        return None if self.fix is None else self.fix[1:]

    def drive(self, v_forward, yaw_rate):
        t = Twist()
        t.linear.x = float(v_forward); t.angular.z = float(yaw_rate)
        self.cmd.publish(t)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def yaw_enu_to_ned(yaw_enu):
    return float(math.pi / 2 - yaw_enu)
