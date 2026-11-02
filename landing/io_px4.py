"""PX4 over MAVLink with pymavlink. No ROS, no DDS agent, no px4_msgs build.

PX4 SITL serves the offboard API on UDP 14540. Offboard mode needs setpoints
streaming BEFORE the mode switch and continuously after it, or PX4 falls back.
"""
import os, time
from pymavlink import mavutil

_M = mavutil.mavlink
# position-target typemask: ignore everything except what we set
_IGN_POS = (_M.POSITION_TARGET_TYPEMASK_X_IGNORE | _M.POSITION_TARGET_TYPEMASK_Y_IGNORE
            | _M.POSITION_TARGET_TYPEMASK_Z_IGNORE)
_IGN_VEL = (_M.POSITION_TARGET_TYPEMASK_VX_IGNORE | _M.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | _M.POSITION_TARGET_TYPEMASK_VZ_IGNORE)
_IGN_ACC = (_M.POSITION_TARGET_TYPEMASK_AX_IGNORE | _M.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | _M.POSITION_TARGET_TYPEMASK_AZ_IGNORE)
_IGN_YAWRATE = _M.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE


class Px4:
    def __init__(self, url=None):
        url = url or os.environ.get('PX4_URL', 'udpin:0.0.0.0:14540')   # a serial device on the vehicle, e.g. /dev/ttyACM0
        self.m = mavutil.mavlink_connection(url)
        # address the autopilot itself: the link also carries the ground station's heartbeats,
        # forwarded by the autopilot, and a command addressed to those is dropped without a word
        t0 = time.time(); hb = None
        while hb is None or hb.type == _M.MAV_TYPE_GCS:
            hb = self.m.recv_match(type='HEARTBEAT', blocking=True, timeout=max(1.0, 60 - (time.time() - t0)))
            if hb is None:
                raise TimeoutError(f'no MAVLink heartbeat on {url} in 60 s - on a USB link the autopilot needs SYS_USB_AUTO = 2')
        self.sys, self.comp = hb.get_srcSystem(), hb.get_srcComponent()
        for msg_id, hz in ((_M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50),
                           (_M.MAVLINK_MSG_ID_ATTITUDE_QUATERNION, 50),
                           (_M.MAVLINK_MSG_ID_ESTIMATOR_STATUS, 2),
                           (_M.MAVLINK_MSG_ID_HEARTBEAT, 5)):
            self.m.mav.command_long_send(self.sys, self.comp,
                                         _M.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)
        self.pos = None      # (n, e, d)
        self.vel = None
        self.q = None        # (w, x, y, z)
        self.armed, self.offboard_active = False, False      # from the heartbeat: who has authority
        self.xy_valid = None   # the estimator fuses a horizontal position source (True) or dead-reckons (False)
        self.asked = None      # when a mode request went out and has not been answered
        self.t0 = time.time()

    def poll(self):
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                if self.asked and time.time() - self.asked > 1.5:
                    print('[px4] no answer to the mode request: is it addressed to the autopilot?', flush=True); self.asked = None
                return
            t = msg.get_type()
            if t == 'LOCAL_POSITION_NED':
                self.pos = (msg.x, msg.y, msg.z); self.vel = (msg.vx, msg.vy, msg.vz)
            elif t == 'ATTITUDE_QUATERNION':
                self.q = (msg.q1, msg.q2, msg.q3, msg.q4)
            elif t == 'ESTIMATOR_STATUS':
                self.xy_valid = bool(msg.flags & _M.ESTIMATOR_POS_HORIZ_REL)
            elif t == 'COMMAND_ACK' and msg.command == _M.MAV_CMD_DO_SET_MODE:
                print(f'[px4] mode request {"accepted" if msg.result == 0 else f"refused ({msg.result})"}', flush=True); self.asked = None
            elif t == 'STATUSTEXT' and msg.severity <= _M.MAV_SEVERITY_WARNING:
                print(f'[px4] {msg.text}', flush=True)
            elif t == 'HEARTBEAT' and msg.type != _M.MAV_TYPE_GCS:
                self.armed = bool(msg.base_mode & _M.MAV_MODE_FLAG_SAFETY_ARMED)
                self.offboard_active = ((msg.custom_mode >> 16) & 0xFF) == 6      # PX4 main mode 6 = OFFBOARD

    def _ms(self):
        return int((time.time() - self.t0) * 1000) & 0xFFFFFFFF

    def send_velocity(self, vn, ve, vd, yaw=0.0):
        self.m.mav.set_position_target_local_ned_send(
            self._ms(), self.sys, self.comp, _M.MAV_FRAME_LOCAL_NED,
            _IGN_POS | _IGN_ACC | _IGN_YAWRATE,
            0, 0, 0, float(vn), float(ve), float(vd), 0, 0, 0, float(yaw), 0)

    def send_velocity_alt(self, vn, ve, down_m, yaw=0.0):
        """Horizontal velocity with an altitude hold: z as position, xy as velocity."""
        self.m.mav.set_position_target_local_ned_send(
            self._ms(), self.sys, self.comp, _M.MAV_FRAME_LOCAL_NED,
            _M.POSITION_TARGET_TYPEMASK_X_IGNORE | _M.POSITION_TARGET_TYPEMASK_Y_IGNORE
            | _M.POSITION_TARGET_TYPEMASK_VZ_IGNORE | _IGN_ACC | _IGN_YAWRATE,
            0, 0, float(down_m), float(vn), float(ve), 0, 0, 0, 0, float(yaw), 0)

    def send_position_velocity(self, n, e, d, vn, ve, yaw=0.0):
        """Position with a horizontal velocity feedforward: tracks a moving point without the lag."""
        self.m.mav.set_position_target_local_ned_send(
            self._ms(), self.sys, self.comp, _M.MAV_FRAME_LOCAL_NED,
            _M.POSITION_TARGET_TYPEMASK_VZ_IGNORE | _IGN_ACC | _IGN_YAWRATE,
            float(n), float(e), float(d), float(vn), float(ve), 0, 0, 0, 0, float(yaw), 0)

    def send_position(self, n, e, d, yaw=0.0):
        self.m.mav.set_position_target_local_ned_send(
            self._ms(), self.sys, self.comp, _M.MAV_FRAME_LOCAL_NED,
            _IGN_VEL | _IGN_ACC | _IGN_YAWRATE,
            float(n), float(e), float(d), 0, 0, 0, 0, 0, 0, float(yaw), 0)

    def send_vision(self, x, y, z, roll, pitch, yaw, t_s):
        """The vehicle's pose in the marker frame, for the autopilot's estimator (external vision)."""
        self.m.mav.vision_position_estimate_send(int(t_s * 1e6), float(x), float(y), float(z),
                                                 float(roll), float(pitch), float(yaw))   # covariance: the autopilot's own (EKF2_EV_NOISE_MD 0)

    def _mode(self, main):
        # PX4 custom main modes: 6 OFFBOARD, 2 ALTCTL; the answer (or its absence) is printed by poll()
        self.m.mav.command_long_send(self.sys, self.comp, _M.MAV_CMD_DO_SET_MODE, 0,
                                     _M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, 0, 0, 0, 0, 0)
        self.asked = time.time()

    def offboard(self):
        self._mode(6)

    def hand_back(self):
        self._mode(2)      # Altitude mode: the pilot's sticks

    def disarm(self):
        # on the deck: the land detector cannot see 'no movement' once the markers are gone indoors
        self.m.mav.command_long_send(self.sys, self.comp, _M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0)

    def land(self):
        self.m.mav.command_long_send(self.sys, self.comp, _M.MAV_CMD_NAV_LAND, 0,
                                     0, 0, 0, 0, 0, 0, 0)


class Bench:
    """No autopilot: a level vehicle at BENCH_ALT metres, nothing armed, nothing sent.

    PX4_URL=none selects it, for camera checks on the bench with props off and no
    battery: the loop's own measurements are exercised, every command is a no-op.
    """
    def __init__(self):
        alt = float(os.environ.get('BENCH_ALT', '1.0'))
        self.pos, self.vel, self.q = (0.0, 0.0, -alt), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
        self.armed = self.offboard_active = self.xy_valid = False
    def poll(self): pass
    def __getattr__(self, name):                          # send_*, offboard, hand_back, disarm, land: do nothing
        return lambda *a, **k: None
