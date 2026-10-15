#!/usr/bin/env python3
"""The carrier's lock bars on ROS 2: a serial bridge to the ESP32 that runs the steppers.

    python3 -m ugv.lock_node [--port /dev/ttyUSB0] [--auto]

Services (std_srvs/Trigger): /carrier/lock/home, /carrier/lock/close, /carrier/lock/open.
Topic /carrier/lock/state (String): the firmware's answer to `?`, twice a second.
--auto: close once when the landing's phase (/landing/phase) reports touchdown, the drone's own
declaration of contact, and open once when it reports takeoff, the drone armed and spinning while
still held; a deck contact switch is to become the second condition for closing. Only the
transition counts: repeats of a phase do nothing. With several vehicles the topics carry
namespaces and the first claimant owns the lock until it opens.
"""
import argparse, sys, threading, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
import serial


class Lock(Node):
    def __init__(self, port, auto):
        super().__init__('carrier_lock')
        self.ser = serial.Serial(port, 115200, timeout=0.2); self.lock = threading.Lock()
        time.sleep(2.0)                                       # the ESP32 resets when the port opens
        self.ser.reset_input_buffer()
        self.state = self.create_publisher(String, '/carrier/lock/state', 10)
        for name in ('home', 'close', 'open'):
            self.create_service(Trigger, f'/carrier/lock/{name}', lambda rq, rs, n=name: self.serve(n, rs))
        self.auto, self.closed = auto, False
        self.create_subscription(String, '/landing/phase', self.on_phase, 10)
        self.create_timer(0.5, self.poll)
        self.get_logger().info(f'lock bars on {port}, auto close {"on" if auto else "off"}')

    def send(self, cmd):
        with self.lock:
            self.ser.reset_input_buffer(); self.ser.write((cmd + '\n').encode())
            return self.ser.readline().decode(errors='replace').strip()

    def serve(self, name, rs):
        rs.message = self.send(name); rs.success = rs.message != 'unknown command'
        self.closed = name == 'close' if rs.success else self.closed
        return rs

    def on_phase(self, m):
        if not self.auto:
            return
        if m.data in ('touchdown', 'done') and not self.closed:
            self.get_logger().info('touchdown reported: closing the bars')
            self.closed = self.send('close') != 'unknown command'
        elif m.data == 'takeoff' and self.closed:
            self.get_logger().info('takeoff reported: opening the bars')
            self.closed = self.send('open') == 'unknown command'

    def poll(self):
        self.state.publish(String(data=self.send('?')))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--port', default='/dev/ttyUSB0'); ap.add_argument('--auto', action='store_true')
    a = ap.parse_args(sys.argv[1:])
    rclpy.init(); node = Lock(a.port, a.auto)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.send('stop'); node.destroy_node()


if __name__ == '__main__':
    main()
