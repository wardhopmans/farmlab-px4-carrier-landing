"""One landing: take over an airborne vehicle, track the carrier, descend, score.

Phases
  connect   MAVLink heartbeat, first position and attitude, first camera frame
  transit   position setpoint above the marker, until vision has it and we are close
  check     frame self-check against ground truth; ABORTS on a sign disagreement
  track     carrier starts; loop closed at hover altitude for track_s
  descend   fixed rate; loop closed above cutoff, feedforward only below
  done      geometric touchdown from ground truth, then land

Takeoff is done by run.sh with px4-commander before this starts: NAV_TAKEOFF sent
over the API did not lift this vehicle in the previous stack, and the commander
path is proven, so the proven order is kept.
"""
import csv, json, math, os, sys, time
import numpy as np

from . import config, control, geometry, vision
from .io_gz import Gz, enu_to_ned, yaw_enu_to_ned
from .io_px4 import Px4


def main(out, yaw_rate=None):
    C = config.load(); g = lambda d: config.get(C, d)
    fx, cx, cy = g('camera.fx'), g('camera.cx'), g('camera.cy')
    # markers on v1's principle: the one AT the aim point is terminal and preferred;
    # any other carries a lever arm to the aim point, rotated by the carrier's heading
    markers = {int(m['id']): m for m in g('markers')}
    aim_id = next(i for i, m in markers.items() if m.get('aim'))
    aim = (g('aim.x'), g('aim.y'))
    order = [aim_id] + [i for i in markers if i != aim_id]
    cam_xyz, skid_drop, deck_top = g('vehicle.cam_xyz'), g('vehicle.skid_drop'), g('vehicle.deck_top')
    k, max_v, max_age = g('control.k'), g('control.max_v'), g('control.vision_max_age')
    v_fwd = g('carrier.speed'); w = g('carrier.yaw_rate') if yaw_rate is None else yaw_rate
    dt = 1.0 / g('sim.rate_hz')
    drone_name, carrier_name = g('sim.drone_model'), g('sim.carrier_model')

    gz = Gz(g('sim.world'), drone_name, carrier_name,
            on_frame=lambda gray, _t: vision.detect_all(gray, cx, cy) or None)
    px4 = Px4()
    desc = control.Descent(g('descent.hover_alt'), g('descent.track_s'),
                           g('descent.rate'), g('descent.cutoff_alt'))

    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    fh = open(out, 'w', newline=''); wr = csv.writer(fh)
    wr.writerow(['t', 't_sim', 'n_frames', 'phase', 'marker', 'u_px', 'v_px', 'size_px', 'vis_age', 'det_t',
                 'e_n', 'e_e', 'e_d', 'vc_n', 'vc_e', 'u_n', 'u_e', 'u_d',
                 'alt', 'yaw', 'gt_dn', 'gt_de', 'gt_dd', 'gt_dyaw',
                 'gt_cn', 'gt_ce', 'gt_cd', 'gt_cyaw', 'loop_closed'])

    # Cooperative channel: the carrier reports its heading (a carrier has a compass;
    # the previous stack read it from the rover's odometry) and its commanded speed,
    # which a kinematic carrier achieves exactly. Nothing else about the carrier
    # reaches the law. Dead-reckoning the heading from the commanded yaw rate was
    # tried first and ran 25 % fast: it integrated per wall-clock tick against a
    # simulation at RTF 0.73.
    phase, t0, t_phase = 'connect', time.time(), time.time()
    last_vis, last_vis_t, used = None, -1.0, -1
    contact = None; last_frame_t = -1.0
    check_buf = []

    def truth(name, at=None):
        p = gz.truth(name) if at is None else gz.truth_at(name, at)
        if p is None:
            return None
        n, e, d = enu_to_ned(p[0], p[1], p[2])
        yaw = yaw_enu_to_ned(geometry.yaw_of((p[3], p[4], p[5], p[6])))
        return np.array([n, e, d]), yaw

    while True:
        time.sleep(dt); px4.poll()
        t = time.time() - t0
        if px4.pos is None or px4.q is None:
            continue
        pos = np.array(px4.pos); q = px4.q; alt = -pos[2]
        od = gz.odom_ned()                              # the cooperative channel
        # heading: hold the current one while engaging offboard, then the carrier's,
        # so the skids lie along the panel instead of across it
        yaw_cmd = geometry.yaw_of(q) if (phase == 'connect' or od is None) else od[2]

        # ---------------- vision: detected in the frame thread; age is in SIM time
        det, det_t = gz.latest_detection()
        if det is not None and det_t != last_vis_t:
            last_vis, last_vis_t = det, det_t
        t_sim = gz.sim_time()
        vis_age = (t_sim - last_vis_t) if last_vis is not None else 99.0
        fresh = last_vis is not None and vis_age <= max_age
        gd = truth(drone_name); gc = truth(carrier_name)
        e, used = None, -1
        if fresh and od is not None:
            used = next((i for i in order if i in last_vis), -1)
            if used >= 0:
                mk = markers[used]
                e = geometry.marker_offset_ned(*last_vis[used], q, fx, mk['size'], cam_xyz)
                # lever arm from this marker to the aim point, carrier frame -> NED
                along, left = mk['x'] - aim[0], mk['y'] - aim[1]
                c_, s_ = math.cos(od[2]), math.sin(od[2])
                e = e - np.array([along*c_ - left*s_, along*s_ + left*c_, 0.0])
            else:
                e = None
        vc = np.array([od[0], od[1]]) if (od is not None and phase in ('track', 'descend', 'done')) \
            else np.zeros(2)

        u = np.zeros(2); u_d = 0.0; closed = False

        # ---------------- phases
        if phase == 'connect':
            px4.send_position(pos[0], pos[1], pos[2], yaw_cmd)
            if time.time() - t_phase > 60:
                print(f'[run] ABORT: not airborne after 60 s (alt {alt:.2f} m) - takeoff failed')
                fh.close(); return 4
            if alt > 1.0 and gc is not None and time.time() - t_phase > 1.5:
                px4.offboard(); phase, t_phase = 'transit', time.time()
                print(f'[run] airborne at {alt:.2f} m, offboard engaged')

        elif phase == 'transit':
            c_, s_ = math.cos(gc[1]), math.sin(gc[1])
            tgt = gc[0] + np.array([aim[0]*c_ - aim[1]*s_, aim[0]*s_ + aim[1]*c_, 0.0])
            d = -g('descent.hover_alt')
            px4.send_position(tgt[0], tgt[1], d, yaw_cmd)
            if e is not None and np.linalg.norm(pos[:2] - tgt[:2]) < 0.4 and abs(-pos[2] - g('descent.hover_alt')) < 0.3:
                phase, t_phase = 'check', time.time(); check_buf = []
                print('[run] above the marker with vision, running the frame check')

        elif phase == 'check':
            # square of +-0.3 m around the marker, 2 s a corner, so both axes sweep
            corner = [(0.3, 0), (0, 0.3), (-0.3, 0), (0, -0.3)][int((time.time() - t_phase) / 2.0) % 4]
            px4.send_position(tgt[0] + corner[0], tgt[1] + corner[1], -g('descent.hover_alt'), yaw_cmd)
            if e is not None and det_t != getattr(main, '_last_ck', None):
                main._last_ck = det_t
                gd_at, gc_at = truth(drone_name, det_t), truth(carrier_name, det_t)
                if gd_at and gc_at:
                    ca, sa = math.cos(gc_at[1]), math.sin(gc_at[1])
                    aim_w = gc_at[0] + np.array([aim[0]*ca - aim[1]*sa, aim[0]*sa + aim[1]*ca, 0.0])
                    check_buf.append((e[:2], (aim_w - gd_at[0])[:2]))
            if time.time() - t_phase > 8.0:
                V = np.array([a for a, _ in check_buf]); T = np.array([b for _, b in check_buf])
                ok = len(V) > 20
                report = []
                for ax, name in ((0, 'north'), (1, 'east')):
                    sl = float(np.polyfit(T[:, ax], V[:, ax], 1)[0]) if ok and np.ptp(T[:, ax]) > 0.1 else float('nan')
                    report.append(f'{name}: vision/truth slope {sl:+.2f} over {np.ptp(T[:, ax]) if ok else 0:.2f} m')
                    if not (ok and np.isfinite(sl) and 0.5 < sl < 1.5):
                        ok = False
                print('[run] FRAME CHECK ' + ('OK   ' if ok else 'FAIL ') + '; '.join(report))
                if not ok:
                    print('[run] ABORT: a vision axis disagrees in sign with ground truth. '
                          'See geometry.py - the camera frame derivation is wrong for this mount.')
                    px4.land(); fh.close(); sys.exit(3)
                phase, t_phase = 'track', time.time()
                print(f'[run] tracking; carrier {v_fwd} m/s, yaw rate {w} rad/s')

        elif phase in ('track', 'descend'):
            gz.drive(v_fwd, w)
            alt_cmd, want_closed = desc.step(t, alt)
            closed = want_closed and e is not None
            u = control.law(e[:2], vc, k, max_v=max_v) if closed else vc.copy()
            if alt_cmd is not None:                   # hold altitude (track, or vision lost above cutoff)
                px4.send_velocity_alt(u[0], u[1], -alt_cmd, yaw_cmd); u_d = 0.0
            else:
                u_d = desc.rate; px4.send_velocity(u[0], u[1], u_d, yaw_cmd)
            if phase == 'track' and alt_cmd is None:
                phase = 'descend'; print(f'[run] descending at {desc.rate} m/s')
            # geometric touchdown: skid underside reaches the deck surface
            if gd is not None and gc is not None:
                clear = (-gd[0][2] - skid_drop) - (-gc[0][2] + deck_top)
                if clear <= 0.005 and contact is None:
                    contact = _contact(t, gd, gc, q, C)
                    # v1 panel: 1.090 x 0.670 centred 0.230 m forward; 5 cm of skid may overhang
                    contact['miss'] = any(abs(x - 0.230) > 0.545 + 0.05 or abs(y) > 0.335 + 0.05
                                          for side in contact['skids'].values() for x, y in side)
                    with open(out[:-4] + '_contact.json', 'w') as cf:
                        json.dump(contact, cf, indent=1)
                    print(f'[run] {"MISS" if contact["miss"] else "TOUCHDOWN"}  centre->marker '
                          f'{contact["centre_to_marker_mm"]:.0f} mm, clearance {clear*1000:+.0f} mm')
                    t_phase = time.time(); phase = 'done'

        elif phase == 'done':
            gz.drive(v_fwd, w)
            px4.send_velocity(vc[0], vc[1], 0.3, yaw_cmd)
            if time.time() - t_phase > 2.0:
                gz.drive(0.0, 0.0); px4.land(); fh.close()
                print('[run] complete'); return 0

        # ---------------- log
        lv = last_vis[used] if (last_vis and used in last_vis) else (float('nan'),) * 3
        en = e if e is not None else (float('nan'),) * 3
        row = [f'{t:.3f}', f'{t_sim:.3f}', gz.n_frames, phase, used, f'{lv[0]:.1f}', f'{lv[1]:.1f}',
               f'{lv[2]:.1f}', f'{vis_age:.3f}', f'{last_vis_t:.3f}',
               *(f'{x:.4f}' for x in en), *(f'{x:.4f}' for x in vc), f'{u[0]:.4f}', f'{u[1]:.4f}',
               f'{u_d:.3f}', f'{alt:.3f}', f'{geometry.yaw_of(q):.4f}']
        for gt in (gd, gc):
            row += ([*(f'{x:.4f}' for x in gt[0]), f'{gt[1]:.4f}'] if gt else ['nan'] * 4)
        row.append(int(closed))
        wr.writerow(row)
        if time.time() - t0 > 400:
            print('[run] wall-clock guard'); px4.land(); fh.close(); return 2


def _contact(t, gd, gc, q, C):
    """Scoring geometry at first skid contact, in the carrier frame."""
    g = lambda d: config.get(C, d)
    dpos, dyaw = gd; cpos, cyaw = gc
    R = geometry.quat_to_R(q)
    skids = {}
    for side, sy in (('left', -1), ('right', +1)):        # FRD: +y is right
        ends = []
        for ex in (-g('vehicle.skid_len') / 2, +g('vehicle.skid_len') / 2):
            off = R @ np.array([ex, sy * g('vehicle.skid_sep') / 2, g('vehicle.skid_drop')])
            ends.append(geometry.to_carrier_frame(dpos + off, cpos, cyaw))
        skids[side] = ends
    centre = geometry.to_carrier_frame(dpos, cpos, cyaw)
    aim = (g('aim.x'), g('aim.y'))
    return {'t': t, 'centre_xy': centre, 'aim_xy': list(aim), 'skids': skids,
            'centre_to_marker_mm': math.hypot(centre[0] - aim[0], centre[1] - aim[1]) * 1000,
            'heading_rel_carrier_deg': math.degrees(geometry.yaw_of(q) - cyaw),
            'drone_rpy_deg': [math.degrees(v) for v in _rpy(q)]}


def _rpy(q):
    w, x, y, z = q
    return (math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
            math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))),
            math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'results/run.csv'
    yr = float(sys.argv[2]) if len(sys.argv) > 2 else None
    rc = main(out, yr)
    sys.stdout.flush(); os._exit(rc or 0)
