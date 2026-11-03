#!/usr/bin/env python3
"""The carrier's lock bars on ROS 2: a bridge to the ESP32 that runs the steppers, over USB serial
or over WiFi (UDP, the address the firmware prints at boot).

    python3 -m ugv.lock_node [--port /dev/ttyUSB0 | --udp 172.20.10.5:4210] [--auto] [--close-within 0.12]

Services (std_srvs/Trigger): /carrier/lock/home, /carrier/lock/close, /carrier/lock/open.
Topic /carrier/lock/state (String): the firmware's answer to `?`, twice a second.
--auto: close on the landing's touchdown event (/landing/event, latched), the drone's own
declaration of contact, and open on its takeoff event, the drone armed while still held; a deck
contact switch is to become the second condition for closing. The bars close only if the landing's last
offset to the aim point (/landing/error) was within --close-within metres: a landing beside the bars
does not get them (4 Nov 2026). The word is always sent on the change:
a move to where the bars already are is a no-op, so a stale position count can never suppress it. With several vehicles the topics carry
namespaces and the first claimant owns the lock until it opens.
"""
import argparse, socket, sys, threading, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Vector3Stamped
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
        self.s.setblocking(False)
        try:
            while self.s.recv(256): pass                           # a late reply to an earlier command is not this answer
        except BlockingIOError:
            pass
        self.s.settimeout(0.5); self.s.sendto((cmd + '\n').encode(), self.addr)
        try:
            return self.s.recv(256).decode(errors='replace').strip()
        except socket.timeout:
            return 'no answer'


class Lock(Node):
    def __init__(self, link, auto, close_within=0.12):
        super().__init__('carrier_lock')
        self.link, self.lock, self.close_within, self.err = link, threading.Lock(), close_within, None
        self.create_subscription(Vector3Stamped, '/landing/error', lambda m: setattr(self, 'err', (m.vector.x ** 2 + m.vector.y ** 2) ** 0.5), 10)
        self.state = self.create_publisher(String, '/carrier/lock/state', 10)
        for name in ('home', 'close', 'open'):
            self.create_service(Trigger, f'/carrier/lock/{name}', lambda rq, rs, n=name: self.serve(n, rs))
        self.auto, self.closed, self.phase = auto, False, None
        from rclpy.qos import QoSProfile, DurabilityPolicy
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)   # the script's latched events
        self.create_subscription(String, '/landing/event', self.on_phase, latched)   # takeoff / touchdown, the last one kept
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
        if m.data == self.phase:                                   # only a change of phase counts
            return
        self.phase = m.data
        self.get_logger().info(f'landing event: {m.data}')
        if not self.auto:
            return
        word = {'touchdown': 'close', 'done': 'close', 'takeoff': 'open'}.get(m.data)
        if word == 'close' and (self.err is None or self.err > self.close_within):
            self.get_logger().warning(f'{m.data} with the last offset {"unknown" if self.err is None else f"{self.err:.2f} m"}, beyond {self.close_within:.2f} m: bars stay open')
            return
        if word:                                                   # always sent: the move is a no-op when the bars are there already
            self.get_logger().info(f'{m.data} reported: {word} -> {self.send(word)}')

    def poll(self):
        st = self.send('?')                                    # "A 150.0 mm  B 150.0 mm  idle"
        self.state.publish(String(data=st))
        try:
            self.closed = max(float(st.split()[1]), float(st.split()[4])) > 1.0   # the bars' own position, not memory
        except (IndexError, ValueError):
            pass


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--port', default='/dev/ttyUSB0'); ap.add_argument('--udp'); ap.add_argument('--auto', action='store_true')
    ap.add_argument('--close-within', type=float, default=0.12, help='m: close on touchdown only if the last offset was within this')
    a = ap.parse_args(sys.argv[1:])
    rclpy.init(); node = Lock(Udp(a.udp) if a.udp else Serial(a.port), a.auto, a.close_within)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.send('stop'); node.destroy_node()


if __name__ == '__main__':
    main()
