"""Gazebo transport, directly: camera frames, ground truth, carrier command.

No ROS bridge. gz.transport13 is the same Python binding the old stack already used
for ground truth; the camera image is on gz transport too, so the detector reads it
from there. Ground truth is for SCORING and the pre-flight frame check only - it
never enters the control law.
"""
import os, threading
from collections import deque
import numpy as np
import cv2
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist


_GRAB = os.environ.get('GRAB_DIR')
if _GRAB:
    os.makedirs(_GRAB, exist_ok=True)


class Gz:
    def __init__(self, world, drone_model, carrier_model, on_frame=None):
        self.node = Node()
        self.lock = threading.Lock()
        self.frame = None; self.frame_t = -1.0
        self.on_frame = on_frame                        # called with (gray, stamp) per frame
        self.det = None; self.det_t = -1.0; self.n_frames = 0
        self.gt = {}                                    # name -> (x,y,z,qw,qx,qy,qz) ENU, latest
        self.hist = {}                                  # name -> deque of (t_sim, pose) for truth_at
        self.t_sim = 0.0
        self.drone, self.carrier = drone_model, carrier_model
        cam = (f'/world/{world}/model/{drone_model}/link/camera_link/sensor/imager/image')
        self.node.subscribe(Image, cam, self._on_image)
        self.node.subscribe(Pose_V, f'/world/{world}/dynamic_pose/info', self._on_pose)
        self.cmd = self.node.advertise('/carrier/cmd_vel', Twist)

    def _on_image(self, m):
        a = np.frombuffer(m.data, np.uint8)
        try:
            rgb = a.reshape(m.height, m.width, 3)
        except ValueError:
            return
        g = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        stamp = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        det = self.on_frame(g, stamp) if self.on_frame else None
        # Diagnostic, off by default: GRAB_DIR=<dir> saves every 45th frame with the
        # detector's verdict, from THIS subscriber - the one that is known to receive.
        if _GRAB and self.n_frames % 45 == 0:
            img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)          # a copy: the buffer is read-only
            cv2.putText(img, f"{stamp:.2f}s  {'OK %.0fpx' % det[2] if det else 'NONE'}",
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
            cv2.imwrite(os.path.join(_GRAB, f'f{self.n_frames:05d}.png'), img)
        with self.lock:
            self.frame, self.frame_t = g, stamp
            self.n_frames += 1
            if det is not None:
                self.det, self.det_t = det, stamp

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

    def latest_frame(self):
        with self.lock:
            return self.frame, self.frame_t

    def latest_detection(self):
        with self.lock:
            return self.det, self.det_t

    def truth(self, name):
        with self.lock:
            return self.gt.get(name)

    def truth_at(self, name, t):
        """Pose nearest to simulation time t. A detection is from a frame taken in
        the past; comparing it against the CURRENT truth charges the vehicle's
        motion since then to the detector. At 0.25 m/s a 0.4 s old frame is 0.1 m,
        which is 40 % of the range near touchdown."""
        with self.lock:
            h = self.hist.get(name)
            if not h:
                return None
            return min(h, key=lambda e: abs(e[0] - t))[1]

    def sim_time(self):
        with self.lock:
            return self.t_sim

    def drive(self, v_forward, yaw_rate):
        t = Twist()
        t.linear.x = float(v_forward); t.angular.z = float(yaw_rate)
        self.cmd.publish(t)


def enu_to_ned(x, y, z):
    return (y, x, -z)


def yaw_enu_to_ned(yaw_enu):
    """ENU yaw (CCW from east) -> NED yaw (CW from north)."""
    return float(np.pi / 2 - yaw_enu)
