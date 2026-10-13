"""PX4 over ROS 2: the Micro XRCE-DDS agent and px4_msgs - the lab's communication channel.

The same calls as io_px4.Px4 (MAVLink), so the mission does not know which link it flies.
PX4's own DDS client talks to an agent (`MicroXRCEAgent udp4 -p 8888` for SITL, serial on
the vehicle) and px4_msgs MUST be built from the same PX4 version, or fields deserialise
silently wrong. Offboard needs OffboardControlMode and a setpoint streaming before the mode
switch and continuously after it, so every send_* publishes both. Topics and QoS are PX4's:
best-effort, transient-local, depth 1. Callbacks run on an executor thread of their own, so
io_ros's nodes can share the process; poll() is kept for the interface and does nothing.
"""
import threading, time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition,
                          VehicleAttitude, VehicleStatus, VehicleOdometry)

_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                  history=HistoryPolicy.KEEP_LAST, depth=1)
NAN = float('nan')


class Px4:
    def __init__(self, timeout=60.0):
        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = Node('landing_px4')
        self.pos = None      # (n, e, d)
        self.vel = None
        self.q = None        # (w, x, y, z)
        self.armed, self.offboard_active = False, False      # from vehicle_status: who has authority
        self.xy_valid = None   # the estimator's horizontal position and velocity are valid
        # PX4 >= 1.16 suffixes versioned messages with _v<N>: in v1.17 VehicleLocalPosition is v1,
        # VehicleAttitude v0 (no suffix); the /fmu/in topics used here carry none
        self.node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self._on_status, _QOS)
        self.pub_vis = self.node.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', _QOS)
        self.node.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self._on_pos, _QOS)
        self.node.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self._on_att, _QOS)
        self.pub_mode = self.node.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', _QOS)
        self.pub_sp = self.node.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', _QOS)
        self.pub_cmd = self.node.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', _QOS)
        ex = SingleThreadedExecutor(); ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()
        t0 = time.time()
        while (self.pos is None or self.q is None) and time.time() - t0 < timeout:
            time.sleep(0.05)
        if self.pos is None or self.q is None:
            raise TimeoutError(f'no PX4 state over DDS within {timeout:.0f} s - is the agent running and px4_msgs the right version?')

    def _on_pos(self, m):
        self.pos = (m.x, m.y, m.z); self.vel = (m.vx, m.vy, m.vz)
        self.xy_valid = bool(m.xy_valid and m.v_xy_valid)

    def _on_status(self, m):
        self.armed = m.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.offboard_active = m.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def _on_att(self, m):
        self.q = (float(m.q[0]), float(m.q[1]), float(m.q[2]), float(m.q[3]))

    def poll(self):
        pass

    def _us(self):
        return int(self.node.get_clock().now().nanoseconds // 1000)

    def _send(self, pos, vel, yaw, use_pos, use_vel):
        m = OffboardControlMode(); m.timestamp = self._us(); m.position = use_pos; m.velocity = use_vel
        self.pub_mode.publish(m)
        s = TrajectorySetpoint(); s.timestamp = self._us()
        s.position = [float(x) for x in pos]; s.velocity = [float(x) for x in vel]
        s.acceleration = [NAN] * 3; s.jerk = [NAN] * 3; s.yaw = float(yaw); s.yawspeed = NAN
        self.pub_sp.publish(s)

    def send_velocity(self, vn, ve, vd, yaw=0.0):
        self._send([NAN] * 3, [vn, ve, vd], yaw, False, True)

    def send_velocity_alt(self, vn, ve, down_m, yaw=0.0):
        """Horizontal velocity with an altitude hold: z as position, xy as velocity."""
        self._send([NAN, NAN, down_m], [vn, ve, NAN], yaw, True, True)

    def send_position_velocity(self, n, e, d, vn, ve, yaw=0.0):
        """Position with a horizontal velocity feedforward: tracks a moving point without the lag."""
        self._send([n, e, d], [vn, ve, NAN], yaw, True, True)

    def send_position(self, n, e, d, yaw=0.0):
        self._send([n, e, d], [NAN] * 3, yaw, True, False)

    def send_vision(self, x, y, z, roll, pitch, yaw, t_s):
        """The vehicle's pose in the marker frame, for the autopilot's estimator (external vision)."""
        from .geometry import quat_of
        o = VehicleOdometry(); o.timestamp = self._us(); o.timestamp_sample = int(t_s * 1e6)
        o.pose_frame = VehicleOdometry.POSE_FRAME_NED
        o.position = [float(x), float(y), float(z)]; o.q = [float(v) for v in quat_of(roll, pitch, yaw)]
        o.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        o.velocity = [NAN] * 3; o.angular_velocity = [NAN] * 3
        o.position_variance = [NAN] * 3; o.orientation_variance = [NAN] * 3; o.velocity_variance = [NAN] * 3
        self.pub_vis.publish(o)

    def _command(self, command, p1=0.0, p2=0.0):
        c = VehicleCommand(); c.timestamp = self._us(); c.command = command
        c.param1, c.param2 = float(p1), float(p2)
        c.target_system = c.target_component = c.source_system = c.source_component = 1
        c.from_external = True
        self.pub_cmd.publish(c)

    def offboard(self):
        self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)     # PX4 custom main mode 6 = OFFBOARD

    def hand_back(self):
        self._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 2.0)     # 2 = ALTCTL, the pilot's sticks

    def disarm(self):
        self._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0)   # forced: on the deck

    def land(self):
        self._command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
