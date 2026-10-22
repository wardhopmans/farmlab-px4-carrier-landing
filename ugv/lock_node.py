#!/usr/bin/env python3
"""The carrier's lock bars on ROS 2: a bridge to the ESP32 that runs the steppers, over USB serial
or over WiFi (UDP, the address the firmware prints at boot).

    python3 -m ugv.lock_node [--port /dev/ttyUSB0 | --udp 172.20.10.5:4210] [--auto]

Services (std_srvs/Trigger): /carrier/lock/home, /carrier/lock/close, /carrier/lock/open.
Topic /carrier/lock/state (String): the firmware's answer to `?`, twice a second.
--auto: close once when the landing's phase (/landing/phase) reports touchdown, the drone's own
declaration of contact, and open once when it reports takeoff, the drone armed and spinning while
still held; a deck contact switch is to become the second condition for closing. Only the
transition counts: repeats of a phase do nothing. With several vehicles the topics carry
namespaces and the first claimant owns the lock until it opens.
"""
import argparse, socket, sys, threading, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
import serial


class Serial:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.3)
        time.sleep(2.0); self.ser.reset_input_buffer()        # the ESP32 resets when the port opens

    def ask(self, cmd):
        self.ser.reset_input_buffer(); self.ser.write((cmd + '\n').encode())
        return self.ser.readline().decode(errors='replace').strip()


class Udp:
    def __init__(self, target):
        host, port = target.split(':'); self.addr = (host, int(port))
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.settimeout(0.5)

    def ask(self, cmd):
        self.s.sendto((cmd + '\n').encode(), self.addr)
        try:
            return self.s.recv(256).decode(errors='replace').strip()
        except socket.timeout:
            return 'no answer'


class Lock(Node):
    def __init__(self, link, auto):
        super().__init__('carrier_lock')
        self.link, self.lock = link, threading.Lock()
        self.state = self.create_publisher(String, '/carrier/lock/state', 10)
        for name in ('home', 'close', 'open'):
            self.create_service(Trigger, f'/carrier/lock/{name}', lambda rq, rs, n=name: self.serve(n, rs))
        self.auto, self.closed = auto, False
        self.create_subscription(String, '/landing/phase', self.on_phase, 10)
        self.create_timer(0.5, self.poll)
        self.poll(); self.get_logger().info(f'lock bars: {self.send("?")}, {"closed" if self.closed else "open"}, auto {"on" if auto else "off"}')

    def send(self, cmd):
        with self.lock:
            return self.link.ask(cmd)

    def serve(self, name, rs):
        rs.message = self.send(name); rs.success = rs.message not in ('unknown command', 'no answer')
        self.closed = name == 'close' if rs.success else self.closed
        return rs

    def on_phase(self, m):
        if not self.auto:
            return
        if m.data in ('touchdown', 'done') and not self.closed:
            self.get_logger().info('touchdown reported: closing the bars')
            self.closed = self.send('close') not in ('unknown command', 'no answer')
        elif m.data == 'takeoff' and self.closed:
            self.get_logger().info('takeoff reported: opening the bars')
            self.closed = self.send('open') in ('unknown command', 'no answer')

    def poll(self):
        st = self.send('?')                                    # "A 150.0 mm  B 150.0 mm  idle"
        self.state.publish(String(data=st))
        try:
            self.closed = max(float(st.split()[1]), float(st.split()[4])) > 1.0   # the bars' own position, not memory
        except (IndexError, ValueError):
            pass


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--port', default='/dev/ttyUSB0'); ap.add_argument('--udp'); ap.add_argument('--auto', action='store_true')
    a = ap.parse_args(sys.argv[1:])
    rclpy.init(); node = Lock(Udp(a.udp) if a.udp else Serial(a.port), a.auto)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.send('stop'); node.destroy_node()


if __name__ == '__main__':
    main()
