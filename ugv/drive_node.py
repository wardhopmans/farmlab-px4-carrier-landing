"""Drive the carrier round a square with filleted corners, open loop, as a velocity schedule.

Four straights joined by quarter-circle arcs of radius r: forward speed v throughout,
yaw rate 0 on the straights and v/r in the arcs. The schedule is time-based, so it needs
no odometry; the robot's own drift closes the square imperfectly, which does not matter
for a landing that tracks the markers. Speed ramps up at the start and the node publishes
a zero command on any exit, so Ctrl-C always stops the robot.

    python3 -m ugv.drive_node --dry-run                      # print the schedule, no ROS
    python3 -m ugv.drive_node --side 4 --radius 1 --speed 0.3 --laps 2
    python3 -m ugv.drive_node --line 4 --speed 0.2                # one straight of 4 m, then stop

Indoors with the markers as the autopilot's frame, a turning deck is a turning frame: the
autopilot's heading falls behind in a fillet and snaps (docs/log.md, 3 November), so the
landing has to fit in one straight; --line is that straight on a small floor.

Written for Avular's Origin One (docs/lab.md), from inside the robot's `user` container:
the robot takes geometry_msgs/Twist on /robot/cmd_vel_user once its control mode is USER,
requested through /robot/cmd_vel_controller/set_control_mode and handed back through
.../reset_control_mode on exit; the controller's X button must have released it first.
--odom <csv> records the robot's own odometry (/robot/odom) during the drive, the carrier's
path next to the landing's log. Without origin_msgs (another robot, a laptop) the node
prints the `ros2 service call` to run first; --topic and --no-mode adapt it.

A landing needs a straight long enough for the hover and the descent: at 0.3 m/s and
TRACK_S=5 that is about 3 m, so side >= 2*radius + 3. Yaw rate in the fillets is v/r; keep
it at or below the 0.3 rad/s the simulation campaigns covered.
"""
import argparse, csv, math, signal, time


def schedule(side, radius, speed, line=0.0):
    if line > 0:                                                    # one straight of `line` metres, then stop
        return [('straight', line / speed, speed, 0.0)]
    straight = side - 2 * radius
    if straight <= 0:
        raise SystemExit(f'side {side} m leaves no straight at radius {radius} m')
    w = speed / radius
    return [('straight', straight / speed, speed, 0.0), ('fillet', (math.pi / 2) / w, speed, w)] * 4


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/robot/cmd_vel_user'); ap.add_argument('--side', type=float, default=4.0)
    ap.add_argument('--no-mode', action='store_true', help='do not request the Origin One USER control mode')
    ap.add_argument('--odom', help='record /robot/odom to this CSV while driving')
    ap.add_argument('--radius', type=float, default=1.0); ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--laps', type=int, default=0, help='0 = until stopped')
    ap.add_argument('--line', type=float, default=0.0, help='drive this many metres straight and stop, instead of the square')
    ap.add_argument('--ramp', type=float, default=1.5, help='s to reach speed from rest')
    ap.add_argument('--clockwise', action='store_true'); ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    segs = schedule(a.side, a.radius, a.speed, a.line)
    lap = sum(s[1] for s in segs)
    if a.line > 0:
        a.laps = 1; print(f'straight line {a.line} m at {a.speed} m/s: {lap:.1f} s, then stop')
    else:
        print(f'square {a.side} m, fillet radius {a.radius} m, {a.speed} m/s: lap {lap:.1f} s, '
              f'straights {segs[0][1]:.1f} s ({a.side - 2*a.radius:.1f} m), fillets {segs[1][1]:.1f} s at {a.speed/a.radius:.2f} rad/s')
    if a.dry_run:
        return
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl-C stays a KeyboardInterrupt: the stop below must still publish
    node = rclpy.create_node('carrier_drive'); pub = node.create_publisher(Twist, a.topic, 10)
    sign = -1.0 if a.clockwise else 1.0
    release = None
    if not a.no_mode:
        try:
            from origin_msgs.msg import ControlMode
            from origin_msgs.srv import SetControlMode, ReturnControlMode
        except ImportError:
            print('origin_msgs not importable here: set the mode by hand first, then rerun with --no-mode:\n'
                  '  ros2 service call /robot/cmd_vel_controller/set_control_mode origin_msgs/srv/SetControlMode "{mode: {mode: 30}}"')
            raise SystemExit(2)

        def call(srv, name, req):
            cli = node.create_client(srv, name)
            if not cli.wait_for_service(timeout_sec=5.0):
                raise SystemExit(f'no {name} service: is this the robot\'s ROS 2 network?')
            fut = cli.call_async(req); rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            return fut.result()
        req = SetControlMode.Request(); req.mode.mode = ControlMode.USER
        res = call(SetControlMode, '/robot/cmd_vel_controller/set_control_mode', req)
        if res is None or not res.success:
            raise SystemExit(f'USER control mode refused ({res.message if res else "no answer"}): press X on the controller first')
        node.get_logger().info('control mode USER')
        rel = ReturnControlMode.Request(); rel.mode_from.mode = ControlMode.USER
        release = lambda: call(ReturnControlMode, '/robot/cmd_vel_controller/reset_control_mode', rel)
    odom_f = None
    if a.odom:
        from nav_msgs.msg import Odometry
        odom_f = open(a.odom, 'w', newline=''); ow = csv.writer(odom_f)
        ow.writerow(['t', 'x', 'y', 'qz', 'qw', 'vx', 'wz'])

        def on_odom(m):
            p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            ow.writerow([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, q.z, q.w, tw.linear.x, tw.angular.z])
        node.create_subscription(Odometry, '/robot/odom', on_odom, 10)
    for sig in (signal.SIGTERM, signal.SIGHUP):                # a dropped SSH session or a kill must also stop the robot
        signal.signal(sig, lambda *_: (_ for _ in ()).throw(SystemExit(0)))

    def send(v, w):
        m = Twist(); m.linear.x = float(v); m.angular.z = float(sign * w); pub.publish(m)
    try:
        t0 = time.time(); laps = 0
        while a.laps == 0 or laps < a.laps:
            for name, dur, v, w in segs:
                node.get_logger().info(f'{name} {dur:.1f} s')
                ts = time.time()
                while time.time() - ts < dur:
                    ramp = min(1.0, (time.time() - t0) / a.ramp)      # soft start
                    send(v * ramp, w * ramp)
                    tick = time.time() + 0.05                                      # 20 Hz; the odometry arrives in the spin
                    while time.time() < tick:
                        rclpy.spin_once(node, timeout_sec=max(0.0, tick - time.time()))
            laps += 1
    finally:
        for _ in range(5):                                             # dead man: stop on any exit
            send(0.0, 0.0); time.sleep(0.05)
        if release is not None:
            release()
        if odom_f is not None:
            odom_f.close()
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
