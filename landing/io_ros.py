"""ROS 2 on the UAV, apart from PX4: the carrier's fix in, the landing's state out.

External applications see both sides of this module. The PX4 link is io_px4_ros; this is the
rest of the lab's channel. Nodes spin on their own executor thread so several can share the
process with the PX4 link.
"""
import threading, time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped, TwistStamped, Vector3Stamped


def _node(name):
    if not rclpy.ok():
        rclpy.init(args=None)
    n = Node(name); ex = SingleThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=_spin, args=(ex,), daemon=True).start()
    return n


def _spin(ex):
    try:
        ex.spin()
    except ExternalShutdownException:      # Ctrl-C shuts rclpy down under the executor: not an error
        pass


class CarrierFix:
    """/carrier/fix (PointStamped, NED metres): the only thing the carrier sends."""
    def __init__(self):
        self.node = _node('landing_fix'); self.fix, self.t = None, None
        self.node.create_subscription(PointStamped, '/carrier/fix', self._on_fix, 10)

    def _on_fix(self, m):
        self.fix, self.t = (m.point.x, m.point.y), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def fix_ned(self):
        return self.fix

    def fix_time(self):
        """The fix's own stamp, for differencing the stream on board."""
        return self.t

    def age(self):
        return float('inf') if self.t is None else time.time() - self.t   # stamps are the carrier's clock; age is indicative


class StatePub:
    """What the landing believes, for anyone listening: phase, the estimated carrier motion, the error."""
    def __init__(self):
        self.node = _node('landing_state')
        from rclpy.qos import QoSProfile, DurabilityPolicy
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_phase = self.node.create_publisher(String, '/landing/phase', 10)
        # the events the carrier acts on, apart from the 20 Hz phase stream that would overwrite them within a tick:
        # the last event stays for a late listener (takeoff until touchdown, touchdown until the next takeoff)
        self.p_event = self.node.create_publisher(String, '/landing/event', latched)
        self.p_est = self.node.create_publisher(TwistStamped, '/landing/carrier_estimate', 10)
        self.p_err = self.node.create_publisher(Vector3Stamped, '/landing/error', 10)

    def publish(self, phase, est, e):
        """est: (v_north, v_east, heading, yaw_rate) or None; e: NED error or None."""
        now = self.node.get_clock().now().to_msg()
        self.p_phase.publish(String(data=phase))
        if phase in ('takeoff', 'touchdown'):
            self.p_event.publish(String(data=phase))
        if est is not None:
            m = TwistStamped(); m.header.stamp = now; m.header.frame_id = 'local_ned'
            m.twist.linear.x, m.twist.linear.y = float(est[0]), float(est[1])
            m.twist.angular.z = float(est[2])                       # the carrier's heading, rad, NED
            self.p_est.publish(m)
        if e is not None:
            v = Vector3Stamped(); v.header.stamp = now; v.header.frame_id = 'local_ned'
            v.vector.x, v.vector.y, v.vector.z = float(e[0]), float(e[1]), float(e[2])
            self.p_err.publish(v)
