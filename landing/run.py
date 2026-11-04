"""One landing: take over an airborne vehicle, track the carrier, descend, score.

Phases
  connect   MAVLink heartbeat, first position and attitude, first camera frame
  transit   position setpoint on the carrier's beacon fix, until a marker decodes within switch_dist
  check     frame self-check against ground truth; ABORTS on a sign disagreement
  track     carrier starts; loop closed at hover altitude for track_s
  descend   fixed rate; loop closed on the camera down to the cutoff (none on the vehicle)
  done      geometric touchdown from ground truth, then land
  observe   (MISSION=observe) the whole pipeline, no commands: for flights by hand over markers

HW=1 flies the real vehicle: the V4L2 camera (io_real), no Gazebo, no ground truth, no
carrier drive; the fix from /carrier/fix (FIX=ros) or none. The pilot owns the mode switch:
  manual    (HW, MISSION=hover|land) the pilot flies; the loop streams what it WOULD command
            so the Offboard switch is accepted and continuous; EV=1 feeds the autopilot the
            vehicle's pose in the marker frame, which is the position it has indoors.
            YAW_HOLD=1 keeps the hand-over heading in Offboard; without markers for 3 s while holding,
            the mission hands the vehicle back to the pilot (Altitude mode).
            AUTO_OFFBOARD=1: after auto_s seconds of continuous markers near the nadir in a steady hover
            with a valid EKF position (without one PX4 ignores velocity setpoints and descends), the
            mission requests Offboard itself; the pilot's switches override, and the request is
            not repeated until the markers are lost and found again
  track     the pilot switched to Offboard: hold over the aim point (hover: for ever)
  descend   as in simulation; the autopilot's land detector disarms on the deck -> done
  Leaving Offboard on the switch returns to manual at any time.

Takeoff is done by run.sh with px4-commander before this starts: NAV_TAKEOFF sent
over the API did not lift this vehicle in the previous stack, and the commander
path is proven, so the proven order is kept.
"""
import csv, json, math, os, sys, time
import numpy as np

from . import config, control, estimate, geometry, vision
LINK = os.environ.get('LINK', 'ros')                        # ROS 2 is the lab's channel; MAVLink stays for the bench
FIX = os.environ.get('FIX', 'gz')                           # 'ros': the carrier's /carrier/fix topic; 'gz': the in-process beacon model
HW = os.environ.get('HW', '0') == '1'                       # the real vehicle: no Gazebo in the process
if LINK == 'ros':
    from .io_px4_ros import Px4
else:
    from .io_px4 import Px4
if LINK == 'ros' or FIX == 'ros' or os.environ.get('STATE') == 'ros':
    from . import io_ros                                    # the ROS 2 side beside a MAVLink link: the fix in, the state out
if HW:
    from .io_real import Camera
else:
    from .io_gz import Gz, enu_to_ned, yaw_enu_to_ned


def main(out, yaw_rate=None, beacon_sigma=None, law=None):
    C = config.load(); g = lambda d: config.get(C, d)
    fx, cx, cy = g('camera.fx'), g('camera.cx'), g('camera.cy')
    # every marker in view estimates the aim point through its lever arm, rotated by the
    # carrier's heading; the estimates are fused by pixel size squared (no preferred marker)
    markers = {int(m['id']): m for m in g(os.environ.get('MARKERS', 'markers'))}   # MARKERS=markers_avular: another deck's list
    aim_id = next(i for i, m in markers.items() if m.get('aim'))
    order = [aim_id] + [i for i in markers if i != aim_id]
    cam_xyz, skid_drop, deck_top = g('vehicle.cam_xyz'), g('vehicle.skid_drop'), g('vehicle.deck_top')
    aim = config.aim(C, markers)                           # the lens lands on the terminal marker
    k, max_age = g('control.k'), g('control.vision_max_age')
    max_v = float(os.environ.get('MAX_V', g('control.max_v')))   # MAX_V=0.5 for the first flights indoors
    yaw_slew = math.radians(g('control.yaw_rate_dps'))         # the turn onto the carrier's heading, rad/s
    law = law or g('control.law'); tau_ff = g('control.tau_ff')
    i_on_aim = os.environ.get('I_ON_AIM', '1' if g('control.i_on_aim_only') else '0') == '1'
    fb = control.MPC() if law == 'mpc' else control.Feedback(k, law, g('control.ti'), g('control.td'), g('control.tau_d'), g('control.i_max'), g('control.i_band'))
    mission = os.environ.get('MISSION', 'land')         # 'velstep' re-identifies the plant; HW: 'observe' | 'hover' | 'land'
    ev = os.environ.get('EV', '0') == '1'               # feed the autopilot the vehicle's pose from the markers
    ev_frame = os.environ.get('EV_FRAME', 'ned')         # 'ned': position relative to the aim point along the autopilot's own
    # north and east, heading not sent (EKF2_EV_CTRL 11): the frame translates with the deck but never rotates with it.
    # 'deck': the pose in the deck's frame, heading included (EKF2_EV_CTRL 15), as flown to 3 Nov 2026: in a corner the
    # autopilot's gyro contradicts the turning frame, it rejects the heading, then snaps 50-60 deg (docs/log.md)
    auto_s = float(os.environ.get('AUTO_OFFBOARD', '0')) and 2.0   # AUTO_OFFBOARD=1: request Offboard after 2 s of markers
    gate = float(os.environ.get('GATE', '0.35'))           # the hand-over accepts a hover within this fraction of the height off centre
    track_s = float(os.environ.get('TRACK_S', g('descent.track_s')))   # hold before the descent, s
    desc_rate = float(os.environ.get('DESCENT', g('descent.rate')))   # m/s: the descent rate; 0.25 in every campaign, a faster last metre spends less of it in a corner
    settle = float(os.environ.get('SETTLE', '0'))          # m: after TRACK_S, descend only once the offset has stayed under this
    settle_s = float(os.environ.get('SETTLE_S', '2'))      # for this long (0 = the timer alone, as every simulation campaign)
    track_max = float(os.environ.get('TRACK_MAX', '40'))   # s: unsettled this long after hand-over, hand back rather than descend
    settled_since = None
    turn_hold = math.radians(float(os.environ.get('TURN_HOLD', '0')))   # deg/s: the deck turning faster than this pauses the
    turn_hold_alt = float(os.environ.get('TURN_HOLD_ALT', '0.6'))        # descent above this height, until straight and settled
    turn_hold_max = float(os.environ.get('TURN_HOLD_MAX', '20'))          # s: a deck that never stops turning (a circle) is committed to after this
    turn_hold_top = float(os.environ.get('TURN_HOLD_TOP', '1.2'))          # m: above this the frame is wide enough to descend through a corner
    turn_hold_s = float(os.environ.get('TURN_HOLD_S', '0.5'))              # s: straight this long releases a corner hold (alignment is the gate's job)
    psi_hist, holding, hold_since, hold_spent, hold_gate = [], False, None, False, False   # hold_spent: committed after the cap, no second hold
    commit = float(os.environ.get('COMMIT', '0'))          # m: at the bottom of the hold band the last part of the descent is
    # committed to only once the offset to the aim marker is within this (the ArUco alignment); held there otherwise, like a corner
    cutoff = float(os.environ.get('CUTOFF', 0.0 if HW else g('descent.cutoff_alt')))  # below it the loop is open; none on the vehicle (docs/decisions.md 2026-10-13)
    yaw_hold = os.environ.get('YAW_HOLD', '0') == '1'                   # HW: keep the heading of the hand-over instead of turning onto the deck's
    fuse_edge = os.environ.get('FUSE_EDGE', '0') == '1'   # a marker near the frame edge earns less weight (see the fusion)
    half_w, half_h = g('camera.width') / 2.0, g('camera.height') / 2.0
    ff = os.environ.get('FF', '0' if HW else '1')   # feedforward: 1 the marker estimate, 0 none (the vehicle's default indoors, where the
    # autopilot's frame rides on the markers and the estimate can only add its lag), fix the beacon fix's velocity, gated
    seen_since, auto_armed, last_req, yaw_fix = None, True, -1e9, None    # the rule arms itself once the markers have been away
    armed_prev = None                                      # HW: arming on the deck tells the carrier to open its bars
    valid_since = None                                     # HW: the autopilot refuses Offboard on a position it has only just declared valid
    last_ed = float('inf')                                 # HW: the camera's height above the deck at the last detection
    u_last, t_loss, u_hold, alt_loss, ed_hist = np.zeros(2), None, None, None, []   # ed_hist: the camera height over the last 2 s
    blank = float(os.environ.get('BLANK_BELOW', '0'))      # test only: drop every detection while the vehicle is below this altitude
    do_check = os.environ.get('CHECK', '1') != '0'      # CHECK=0: no ground truth touches the mission
    print(f'[run] law {law}  k {k}  ti {g("control.ti")}  td {g("control.td")}  tau_ff {tau_ff}  mission {mission}')
    v_fwd = float(os.environ.get('SPEED', g('carrier.speed'))); w = g('carrier.yaw_rate') if yaw_rate is None else yaw_rate
    turns = os.environ.get('RANDOM_TURNS')               # "<seed>": the carrier redraws its yaw rate every 5 s, uniform within +-w, so
    fillet = [float(v) for v in os.environ['FILLET'].split(',')] if os.environ.get('FILLET') else None   # "a,b": one turn at the
    t_acq = None                                          # yaw rate from a to b seconds after acquisition, straight otherwise: a corner
    def w_at(t):                                          # of the lab's square, to watch the loop at the corner's exit (3 Nov 2026)
        if fillet:
            return w if (t_acq is not None and fillet[0] <= t - t_acq <= fillet[1]) else 0.0
        return float(np.random.default_rng(int(turns) * 1000 + int(t // 5)).uniform(-w, w)) if turns else w   # each run winds differently
    beacon = (beacon_sigma if beacon_sigma is not None else float(os.environ.get('BEACON_SIGMA_M', g('beacon.sigma_m'))),
              float(os.environ.get('BEACON_RATE_HZ', g('beacon.rate_hz'))),
              float(os.environ.get('BEACON_LATENCY_S', g('beacon.latency_s'))))
    switch_dist, switch_px, acq_timeout = g('beacon.switch_dist_m'), g('beacon.switch_px'), g('beacon.acquire_timeout_s')
    cluster = (float(np.mean([m['x'] for m in markers.values()])), float(np.mean([m['y'] for m in markers.values()])))  # where the markers sit, carrier frame
    est = estimate.Carrier(g('estimate.tau_v'), g('estimate.hold_s'), ff == 'gated', g('estimate.v_max')); fixv = estimate.Fix(1.0)
    vf = np.zeros(2)                                       # the fix's own motion, differenced on board
    print(f'[run] beacon: sigma {beacon[0]} m, {beacon[1]} Hz, latency {beacon[2]} s; camera takes over within {switch_dist} m of the fix')
    dt = 1.0 / g('sim.rate_hz')
    drone_name, carrier_name = g('sim.drone_model'), g('sim.carrier_model')

    rot = g('camera.rotation_deg')
    on_frame = lambda gray, _t: vision.rotate(vision.detect_all(gray, cx, cy), rot) or None
    gz = Camera(g('camera.width'), g('camera.height'), on_frame) if HW else Gz(g('sim.world'), drone_name, carrier_name, on_frame=on_frame)
    px4 = __import__('landing.io_px4', fromlist=['Bench']).Bench() if os.environ.get('PX4_URL') == 'none' else Px4()   # PX4_URL=none: no autopilot on the bench
    fixsrc = io_ros.CarrierFix() if FIX == 'ros' else None       # the carrier's fix over ROS 2, or the sim's in-process model
    state = io_ros.StatePub() if (LINK == 'ros' or os.environ.get('STATE') == 'ros') else None   # the landing's state, for anyone listening
    desc = control.Descent(g('descent.hover_alt'), track_s, desc_rate, cutoff)

    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    fh = open(out, 'w', newline=''); wr = csv.writer(fh)
    wr.writerow(['t', 't_sim', 'n_frames', 'phase', 'marker', 'u_px', 'v_px', 'size_px', 'vis_age', 'det_t',
                 'e_n', 'e_e', 'e_d', 'vc_n', 'vc_e', 'u_n', 'u_e', 'u_d',
                 'alt', 'yaw', 'gt_dn', 'gt_de', 'gt_dd', 'gt_dyaw',
                 'gt_cn', 'gt_ce', 'gt_cd', 'gt_cyaw', 'loop_closed', 'ekf_vn', 'ekf_ve',
                 'est_yaw', 'est_age', 'fix_n', 'fix_e'])

    # What the vehicle knows about the carrier: its beacon fix - position only, sampled,
    # late and noisy - which guides the approach, and what the camera sees. Velocity
    # and heading are ESTIMATED from the markers (estimate.py, marker_heading_ned).
    # Nothing else is received; the carrier's odometry is not even subscribed.
    phase, t0, t_phase = 'connect', time.time(), time.time()
    last_vis, last_vis_t, used = None, -1.0, -1
    contact = None; last_frame_t = -1.0
    check_buf = []; acquired = None; closed_in = False; t_sim_prev = None; yaw_cmd = None; lay = {}

    def truth(name, at=None):
        if HW:
            return None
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
        pos = np.array(px4.pos); q = px4.q; alt = -pos[2]; fb.alt = alt   # the MPC's field-of-view bound follows the height
        t_sim = gz.sim_time()
        fix = fixsrc.fix_ned() if fixsrc else (None if HW else gz.beacon_fix_ned(*beacon))   # the carrier's position: all it sends
        od = est.state(t_sim)                           # velocity and heading, estimated from the markers
        if fix is not None:
            vf = fixv.update(fixsrc.fix_time() if fixsrc else gz.fix[0], fix[0], fix[1])

        # ---------------- vision: detected in the frame thread; age is in SIM time
        det, det_t = gz.latest_detection()
        new_det = det is not None and det_t != last_vis_t
        if new_det:
            last_vis, last_vis_t = det, det_t
        dts = (t_sim - t_sim_prev) if (t_sim_prev is not None and 0 < t_sim - t_sim_prev < 1) else dt
        t_sim_prev = t_sim
        # heading: the current one until the loop closes, then turned onto the carrier's (so the
        # skids lie along the panel) at no more than yaw_slew - the camera must decode through the turn
        target = yaw_fix if yaw_fix is not None else od[2] if od is not None else geometry.yaw_of(q)
        if phase in ('connect', 'manual') or yaw_cmd is None:
            yaw_cmd = geometry.yaw_of(q)
        else:
            step = (target - yaw_cmd + math.pi) % (2 * math.pi) - math.pi
            yaw_cmd = (yaw_cmd + max(-yaw_slew * dts, min(yaw_slew * dts, step)) + math.pi) % (2 * math.pi) - math.pi
        vis_age = (t_sim - last_vis_t) if last_vis is not None else 99.0
        fresh = last_vis is not None and vis_age <= max_age
        gd = truth(drone_name); gc = truth(carrier_name)
        e, used, psi = None, -1, float('nan')
        seen = {i: d for i, d in (last_vis or {}).items() if i in markers}   # a decode of an id not on the deck is noise
        if blank and phase == 'descend' and alt < blank:
            seen = {}
        if fresh and seen:
            # every marker in view estimates the aim point through its own lever arm; the estimates
            # are fused by pixel size squared, so a big marker outweighs a small one near its decode
            # floor, and a marker entering or leaving the frame moves the estimate gradually, never in a step
            used = max(seen, key=lambda i: seen[i][2])                      # the best-decoded one, for the log
            ws, es, pss, cs, ss = [], [], [], 0.0, 0.0
            for i, (u_px, v_px, s_px, up_u, up_v) in seen.items():
                mk = markers[i]
                ps = geometry.marker_heading_ned(u_px, v_px, up_u, up_v, q, fx) - math.radians(mk.get('rot', 0))   # the deck's heading, from this marker
                pss.append(ps)
                lv = geometry.carrier_to_ned(mk['x'] - aim[0], mk['y'] - aim[1], ps)
                es.append(geometry.marker_offset_ned(u_px, v_px, s_px, q, fx, mk['size'], cam_xyz) - np.array([lv[0], lv[1], -mk.get('dz', 0.0)]))   # dz: this marker's face above the aim marker's
                w_ = s_px ** 2
                if fuse_edge:
                    # FUSE_EDGE=1: a marker entering or leaving the frame is decoded worst in its first and last frames,
                    # yet a big one takes most of the weight at once; weight it down to nothing within half a side of the
                    # border and fully from one and a half sides in. Lab, 3 Nov: the 150 -> 50 mm hand-over stepped 16 cm (p90)
                    edge = min(half_w - abs(u_px), half_h - abs(v_px))
                    w_ *= min(1.0, max(0.0, (edge - 0.5 * s_px) / s_px))
                ws.append(w_); cs += ws[-1] * math.cos(ps); ss += ws[-1] * math.sin(ps)
            if sum(ws) <= 0:                                       # everything at the frame edge: plain weights rather than nothing
                ws = [seen[i][2] ** 2 for i in seen]; cs = sum(w * math.cos(p) for w, p in zip(ws, pss)); ss = sum(w * math.sin(p) for w, p in zip(ws, pss))
            e = np.average(es, axis=0, weights=ws); psi = math.atan2(ss, cs)
            psi_hist = [h for h in psi_hist + [(t_sim, psi)] if t_sim - h[0] <= 0.6]   # the deck's heading over the last 0.6 s
            last_ed = e[2]
            if new_det and px4.vel is not None and px4.xy_valid is not False:   # a dead-reckoned velocity is not data
                od = est.update(last_vis_t, e[:2], px4.vel, psi, 0)              # one fused source: no restart on a switch
            if new_det and ev:
                # the markers as the positioning system: the vehicle's pose in the marker frame
                if ev_frame == 'ned':
                    xm, ym, zm, yawm = -e[0], -e[1], -e[2], geometry.yaw_of(q)   # e is vehicle -> aim point in NED already
                else:
                    xm, ym, zm, yawm = geometry.pose_in_marker_frame(e, psi, geometry.yaw_of(q))
                roll, pitch, _ = geometry.rpy_of(q)
                px4.send_vision(xm, ym, zm, roll, pitch, yawm, last_vis_t)
        vc = np.zeros(2)
        if phase in ('track', 'descend', 'done') and ff != '0':
            vc = vf.copy() if ff == 'fix' else (np.array([od[0], od[1]]) if od is not None else np.zeros(2))
        ac = control.centripetal_ned(od[0], od[1], od[3]) if od is not None else None
        # while the markers are away in a descent: the carrier estimate carries the vehicle when the
        # feedforward is on; with it off, the last closed-loop command plus the exit rate measured over
        # the last detections, the marker's velocity relative to the vehicle, carries it for 2.5 s.
        # Lost with time in hand (camera higher than 0.5 m) the vehicle climbs for a bigger marker.
        if e is not None:
            t_loss = None
        elif t_loss is None:
            t_loss, alt_loss = t_sim, alt; u_hold = u_last + (est.de if ff == '0' else 0.0)
        blind = None if t_loss is None else t_sim - t_loss
        look = blind is not None and last_ed > 0.5 and 1.0 < blind <= 4.0 and alt < alt_loss + 1.0   # then the descent resumes

        u = np.zeros(2); u_d = 0.0; closed = False

        # ---------------- phases
        if HW and mission in ('hover', 'land'):
            if px4.armed and armed_prev is False:
                state and state.publish('takeoff', od, e)      # the carrier's lock opens on this; the bars take ~13 s
                print('[run] armed: takeoff reported to the carrier - wait for its bars to open', flush=True)
            armed_prev = bool(px4.armed)
            if phase in ('connect', 'manual'):
                # the pilot flies; stream the command the loop would give, so the switch to
                # Offboard is accepted and seamless. Without a marker: hold here.
                phase = 'manual'
                u = control.law(e[:2], np.zeros(2), k, max_v=max_v) if e is not None else np.zeros(2)
                px4.send_velocity_alt(u[0], u[1], pos[2], yaw_cmd)
                valid_since = None if not px4.xy_valid else (valid_since if valid_since is not None else t)
                steady = (px4.armed and alt > 0.8 and e is not None and e[2] > 0.8 and px4.vel is not None
                          and abs(px4.vel[2]) < 0.3 and px4.xy_valid and t - valid_since > 3.0 and np.hypot(e[0], e[1]) < gate * e[2])
                if e is None:
                    seen_since, auto_armed = None, True            # markers gone: the rule may fire again later
                elif seen_since is None or not steady:
                    seen_since = t                                 # the clock runs only while hovering with markers
                elif (auto_s and auto_armed and t - seen_since >= auto_s and not px4.offboard_active
                      and t - last_req > 10.0):
                    px4.offboard(); auto_armed = False; last_req = t
                    print(f'[run] markers for {auto_s:.0f} s while hovering at {alt:.2f} m: requesting OFFBOARD', flush=True)
                if px4.offboard_active and px4.armed:          # Offboard left over from the last landing, disarmed on the deck, is not a hand-over
                    desc = control.Descent(alt, float('inf') if mission == 'hover' else track_s, desc_rate, cutoff)
                    fb.reset(); phase, t_phase = 'track', time.time(); yaw_fix = geometry.yaw_of(q) if yaw_hold else None
                    holding, settled_since, hold_spent = False, None, False
                    print(f'[run] OFFBOARD at {alt:.2f} m: {"holding over the aim point" if mission == "hover" else "tracking, then descending"}', flush=True)
            elif phase in ('track', 'descend'):
                if not px4.offboard_active:
                    phase = 'manual'; fb.reset(); auto_armed = False; yaw_fix = None; print('[run] pilot took over', flush=True)
                else:
                    # the deck's turn rate as the camera sees it: a corner is 10-15 deg/s, a straight a degree or two of noise
                    turn_rate = ((psi_hist[-1][1] - psi_hist[0][1] + math.pi) % (2 * math.pi) - math.pi) / (psi_hist[-1][0] - psi_hist[0][0]) \
                        if len(psi_hist) > 1 and psi_hist[-1][0] - psi_hist[0][0] > 0.3 else 0.0
                    turning = turn_hold > 0 and abs(turn_rate) > turn_hold
                    if settle > 0 and (phase == 'track' or holding):
                        # the vehicle's commitment: a timer alone descended onto an offset of a metre (c29, 3 Nov). A corner hold
                        # is released by the straight alone (c65: the alignment wait at 1.1 m ate the whole straight); the
                        # gate at 0.6 m asks for the alignment, within `commit`, for `settle_s`
                        if holding and not hold_gate:
                            quiet, need = not turning, turn_hold_s
                        else:
                            quiet, need = e is not None and float(np.hypot(e[0], e[1])) < (commit if hold_gate else settle) and not turning, settle_s
                        settled_since = (settled_since or t_sim) if quiet else None
                        is_settled = settled_since is not None and t_sim - settled_since >= need
                        if phase == 'track' and not is_settled and desc.t0 is not None and t_sim - desc.t0 > track_max and t - last_req > 2.0:
                            px4.hand_back(); last_req = t
                            print(f'[run] not settled within {settle:.2f} m for {settle_s:.0f} s in {track_max:.0f} s: handing back to the pilot', flush=True)
                    else:
                        is_settled = not turning
                    # a corner during the descent: hold the height while the deck turns, resume once straight and settled
                    misaligned = commit > 0 and e is not None and float(np.hypot(e[0], e[1])) > commit and turn_hold_alt <= alt < turn_hold_alt + 0.12
                    if phase == 'descend' and not holding and not hold_spent and ((turning and turn_hold_alt < alt < turn_hold_top) or misaligned):
                        holding, hold_since, hold_gate = True, t_sim, not turning
                        print(f'[run] {"corner: deck turning %.0f deg/s" % math.degrees(turn_rate) if turning else "offset %.2f m at the commit height" % float(np.hypot(e[0], e[1]))}, holding at {alt:.2f} m', flush=True)
                    elif holding and (is_settled or t_sim - hold_since > turn_hold_max):
                        print('[run] straight again: resuming the descent' if is_settled else f'[run] still turning after {turn_hold_max:.0f} s: descending anyway', flush=True)
                        holding, hold_spent = False, not is_settled; settled_since = None
                    alt_cmd, want_closed = desc.step(t_sim, alt, is_settled, holding)
                    closed = want_closed and e is not None
                    if phase == 'track' and e is None and est.age(t_sim) > 3.0 and t - last_req > 2.0:
                        px4.hand_back(); last_req = t      # Offboard without markers is nobody's: back to the pilot
                        print('[run] no markers for 3 s: handing back to the pilot (Altitude mode)', flush=True)
                    if closed:
                        u = control.law(e[:2], vc, k, ac, tau_ff, max_v, fb, last_vis_t, dts, allow_i=(aim_id in last_vis or not i_on_aim)); u_last = u.copy()
                    else:   # the last carrier velocity carries the open-loop end of the descent; in a hover a lost marker means stop
                        fb.reset(); u = vc.copy() if (phase == 'descend' or est.age(t_sim) <= est.hold_s) else np.zeros(2)
                        if phase == 'descend' and blind is not None and (blind <= 2.5 or look):
                            u = u_hold.copy()                     # and through the climb, so the deck is not left behind
                        if phase == 'descend' and blind is not None and blind > 4.0 and t - last_req > 2.0:
                            px4.hand_back(); last_req = t
                            print('[run] no markers for 4 s in the descent: handing back to the pilot (Altitude mode)', flush=True)
                    if (n := float(np.hypot(u[0], u[1]))) > max_v:
                        u *= max_v / n                                    # whatever the estimate says
                    if alt_cmd is not None:
                        px4.send_velocity_alt(u[0], u[1], -alt_cmd, yaw_cmd); u_d = 0.0
                    else:
                        u_d = -0.3 if (phase == 'descend' and look) else desc.rate; px4.send_velocity(u[0], u[1], u_d, yaw_cmd)
                    if phase == 'track' and alt_cmd is None:
                        phase = 'descend'; print(f'[run] descending at {desc.rate} m/s', flush=True)
                    # on the deck, two ways: the markers left the frame at leg height, or - a centred landing keeps the
                    # 50 mm marker in view - the camera's height above it has stopped falling while a descent is commanded
                    ed_hist = [h for h in ed_hist + ([(t_sim, e[2])] if phase == 'descend' and e is not None else []) if t_sim - h[0] <= 2.0]
                    stalled = (phase == 'descend' and alt_cmd is None and e is not None and e[2] < 0.35 and len(ed_hist) > 1
                               and ed_hist[0][0] <= t_sim - 1.8 and max(h[1] for h in ed_hist) - min(h[1] for h in ed_hist) < 0.03)
                    gone = phase == 'descend' and e is None and est.age(t_sim) > 1.5 and last_ed < 0.35
                    if (gone or stalled) and alt < 0.5 and px4.armed and t - last_req > 2.0:
                        px4.disarm(); last_req = t
                        print(f'[run] on the deck ({"markers gone at" if gone else "camera height stalled at"} {last_ed:.2f} m, height {alt:.2f} m): disarming', flush=True)
                    if phase == 'descend' and not px4.armed:
                        print(f'[run] TOUCHDOWN: the autopilot disarmed on the deck at alt {alt:.2f} m', flush=True)
                        state and state.publish('touchdown', od, e)      # the carrier's lock listens for this
                        with open(out[:-4] + '_contact.json', 'w') as cf:
                            json.dump({'hw': True, 'miss': False, 'alt_at_disarm': alt, 'acquired': acquired}, cf, indent=1)
                        fh.close(); return 0
            if int(t) != int(t - dt):
                seen = ', '.join(f'{i}:{last_vis[i][2]:.0f}px' for i in sorted(last_vis)) if fresh else 'none'
                es = f'e=({e[0]:+.2f},{e[1]:+.2f},{e[2]:+.2f})' if e is not None else 'e=--'
                print(f'[{phase:7s}] alt {alt:5.2f} m  {"OFFBOARD" if px4.offboard_active else "pilot   "}  markers {seen:<22s} {es}  u=({u[0]:+.2f},{u[1]:+.2f})  ekf xy {"valid" if px4.xy_valid else "INVALID"}', flush=True)
                fh.flush()

        elif mission == 'observe':
            # nothing is commanded; the pilot flies. Once a second: what the vehicle sees and believes.
            phase = 'observe'
            if int(t) != int(t - dt):
                # each marker: its pixel size and the lens height above its face it implies. Two markers whose
                # faces the ruler puts at different heights must differ here by that much, before any dz
                seen = ', '.join(f'{i}:{last_vis[i][2]:.0f}px/{fx * markers[i]["size"] / last_vis[i][2]:.2f}m' for i in sorted(last_vis)) if fresh else 'none'
                es = f'e=({e[0]:+.2f},{e[1]:+.2f},{e[2]:+.2f}) m' if e is not None else 'e=--'
                # every visible marker's own estimate of the aim point: they must agree, or the
                # layout on the deck (or a lever arm) is wrong - the check that needs no truth
                agree = ''
                if fresh and len(last_vis) > 1:
                    pts = []
                    for i, (u_, v_, s_, uu, vv) in last_vis.items():
                        ps = geometry.marker_heading_ned(u_, v_, uu, vv, q, fx) - math.radians(markers[i].get('rot', 0))
                        lv = geometry.carrier_to_ned(markers[i]['x'] - aim[0], markers[i]['y'] - aim[1], ps)
                        pts.append(geometry.marker_offset_ned(u_, v_, s_, q, fx, markers[i]['size'], cam_xyz)[:2] - lv)
                    agree = f'  markers agree on the aim within {max(np.linalg.norm(a - b) for a in pts for b in pts) * 100:.0f} cm'
                    if aim_id in last_vis:
                        # the layout as the camera measures it: each marker's centre relative to the aim marker's,
                        # along the deck's heading and to its left, and its face height; averaged over the run,
                        # these are the x, y, dz the config wants. Redo after any rebuild of the deck.
                        pa = geometry.marker_offset_ned(*last_vis[aim_id][:3], q, fx, markers[aim_id]['size'], cam_xyz)
                        ua, va, _, upa_u, upa_v = last_vis[aim_id]
                        ha = geometry.marker_heading_ned(ua, va, upa_u, upa_v, q, fx)
                        c_, s__ = math.cos(psi), math.sin(psi)
                        for i, (u_, v_, s_, uu, vv) in last_vis.items():
                            if i == aim_id:
                                continue
                            d = geometry.marker_offset_ned(u_, v_, s_, q, fx, markers[i]['size'], cam_xyz) - pa
                            # rot: how far this marker's top edge is turned from the aim marker's, as printed and glued;
                            # a step in the fused heading at a marker hand-over is this number left at 0
                            rot = math.degrees((geometry.marker_heading_ned(u_, v_, uu, vv, q, fx) - ha + math.pi) % (2 * math.pi) - math.pi)
                            lay.setdefault(i, []).append((d[0] * c_ + d[1] * s__, d[0] * s__ - d[1] * c_, -d[2], rot))
                        agree += '  layout ' + '; '.join(f'{i}: x {np.mean([v[0] for v in L]):+.3f} y {np.mean([v[1] for v in L]):+.3f} dz {np.mean([v[2] for v in L]):+.3f} rot {np.mean([v[3] for v in L]):+.1f} (n={len(L)})'
                                                         for i, L in sorted(lay.items()))
                if e is not None:
                    # the same offset in the vehicle's own frame, which the hands can check:
                    # move toward the nose -> fwd falls; move right -> right falls; tilt -> nothing
                    eb = geometry.quat_to_R(q).T @ e
                    rel = math.degrees((psi - geometry.yaw_of(q) + math.pi) % (2 * math.pi) - math.pi)
                    es += f'  body fwd {eb[0]:+.2f} right {eb[1]:+.2f} down {eb[2]:+.2f}  heading {math.degrees(psi):6.1f} deg (rel. nose {rel:+6.1f})'
                print(f'[obs] markers {seen:<24s} {es}{agree}  ekf xy {"valid" if px4.xy_valid else "INVALID"}', flush=True)
                fh.flush()
        elif phase == 'connect':
            px4.send_position(pos[0], pos[1], pos[2], yaw_cmd)
            if time.time() - t_phase > 60:
                print(f'[run] ABORT: not airborne after 60 s (alt {alt:.2f} m) - takeoff failed')
                fh.close(); return 4
            if alt > 1.0 and gc is not None and time.time() - t_phase > 1.5:
                px4.offboard(); phase, t_phase = 'transit', time.time()
                print(f'[run] airborne at {alt:.2f} m, offboard engaged')

        elif phase == 'transit' and mission == 'velstep':
            # Plant identification: +-0.6 m/s square wave on the east velocity, 5 s a
            # half period, 4 periods, altitude held. The log's u_e against the EKF
            # velocity and the ground-truth velocity is what tools/sysid_fit.py fits.
            tt = time.time() - t_phase
            u = np.array([0.0, 0.6 if int(tt / 5.0) % 2 == 0 else -0.6])
            px4.send_velocity_alt(u[0], u[1], -g('descent.hover_alt'), yaw_cmd)
            if tt > 40.0:
                px4.land(); fh.close(); print('[run] velstep complete'); return 0

        elif phase == 'transit':
            # The carrier is already moving. Fly to its beacon fix; once a marker decodes
            # within switch_dist of the fix, the camera takes over and the fix is not used again.
            HW or gz.drive(v_fwd, w_at(t_sim))
            if fix is not None:
                lead = np.zeros(2)
                if np.hypot(vf[0], vf[1]) > 0.2:                     # moving: its course gives the heading, so aim
                    yaw_cmd = math.atan2(vf[1], vf[0])                # at the marker cluster, not the beacon, aligned
                    lead = geometry.carrier_to_ned(cluster[0], cluster[1], yaw_cmd)
                px4.send_position_velocity(fix[0] + lead[0], fix[1] + lead[1], -g('descent.hover_alt'), vf[0], vf[1], yaw_cmd)
            d_fix = float(np.hypot(pos[0] - fix[0], pos[1] - fix[1])) if fix is not None else float('inf')
            if e is not None and last_vis[used][2] >= switch_px and (switch_dist <= 0 or d_fix < switch_dist):
                dist = float(np.linalg.norm((gc[0] - gd[0])[:2])) if (gc and gd) else float('nan')
                fix_err = float(np.linalg.norm(np.array(fix) - gc[0][:2])) if (fix is not None and gc) else float('nan')
                acquired = {'t_acquire_s': time.time() - t_phase, 'range_at_acquire_m': dist,
                            'fix_error_m': fix_err, 'marker': used}
                t_acq = t_sim
                print(f'[run] ACQUIRED marker {used} after {acquired["t_acquire_s"]:.1f} s, '
                      f'{dist:.2f} m from the carrier, {d_fix:.2f} m from its fix (fix {fix_err:.2f} m off)')
                phase, t_phase = ('check' if do_check else 'track'), time.time(); check_buf = []
                if not do_check:
                    print(f'[run] tracking (frame check skipped); carrier {v_fwd} m/s, yaw rate {w} rad/s')
            elif time.time() - t_phase > acq_timeout:
                print(f'[run] MISS: no marker seen within {acq_timeout:.0f} s of the approach')
                with open(out[:-4] + '_contact.json', 'w') as cf:
                    json.dump({'miss': True, 'acquired': False, 'reason': 'not acquired'}, cf, indent=1)
                HW or gz.drive(0.0, 0.0); px4.land(); fh.close(); return 5

        elif phase == 'check':
            HW or gz.drive(v_fwd, w_at(t_sim))
            # Close on the aim point with the VISION law first: acquisition happens up
            # to 3.5 m out, and a frame check regressed during that transit reads the
            # far-field, fast-moving case it was never designed for (e25 aborted on
            # 0.49). The square starts once within 0.5 m.
            if not closed_in and e is not None and np.linalg.norm(e[:2]) > 0.5:
                u = control.law(e[:2], vc, k, max_v=max_v)
                px4.send_velocity_alt(u[0], u[1], -g('descent.hover_alt'), yaw_cmd)
                t_phase = time.time(); check_buf = []
            else:
                closed_in = True                   # the square itself may exceed 0.5 m; do not reset
                # square of +-0.3 m around the (moving) aim point, 2 s a corner, so both axes
                # sweep. Ground truth here is a DIAGNOSTIC of the camera frame, not guidance.
                tgt = gc[0] + np.r_[geometry.carrier_to_ned(aim[0], aim[1], gc[1]), 0.0]
                corner = [(0.3, 0), (0, 0.3), (-0.3, 0), (0, -0.3)][int((time.time() - t_phase) / 2.0) % 4]
                px4.send_position(tgt[0] + corner[0], tgt[1] + corner[1], -g('descent.hover_alt'), yaw_cmd)
                if e is not None and det_t != getattr(main, '_last_ck', None):
                    main._last_ck = det_t
                    gd_at, gc_at = truth(drone_name, det_t), truth(carrier_name, det_t)
                    if gd_at and gc_at:
                        aim_w = gc_at[0] + np.r_[geometry.carrier_to_ned(aim[0], aim[1], gc_at[1]), 0.0]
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
            HW or gz.drive(v_fwd, w_at(t_sim))
            # the corner hold, as on the vehicle (TURN_HOLD), so the simulation can show it with FILLET
            turn_rate = ((psi_hist[-1][1] - psi_hist[0][1] + math.pi) % (2 * math.pi) - math.pi) / (psi_hist[-1][0] - psi_hist[0][0]) \
                if len(psi_hist) > 1 and psi_hist[-1][0] - psi_hist[0][0] > 0.3 else 0.0
            turning = turn_hold > 0 and abs(turn_rate) > turn_hold
            if holding:
                quiet = e is not None and float(np.hypot(e[0], e[1])) < (settle or 0.15) and not turning
                settled_since = (settled_since or t_sim) if quiet else None
                if settled_since is not None and t_sim - settled_since >= settle_s:
                    holding = False; settled_since = None; print('[run] straight again: resuming the descent', flush=True)
                elif t_sim - hold_since > turn_hold_max:
                    holding, hold_spent = False, True; print(f'[run] still turning after {turn_hold_max:.0f} s: descending anyway', flush=True)
            elif phase == 'descend' and not hold_spent and ((turning and turn_hold_alt < alt < turn_hold_top) or
                                                           (commit > 0 and e is not None and float(np.hypot(e[0], e[1])) > commit and turn_hold_alt <= alt < turn_hold_alt + 0.12)):
                holding, hold_since = True, t_sim; print(f'[run] {"corner" if turning else "offset at the commit height"}: holding at {alt:.2f} m', flush=True)
            alt_cmd, want_closed = desc.step(t_sim, alt, True, holding)      # simulation time: 15 s of track is 15 s
            closed = want_closed and e is not None
            if closed:
                u = control.law(e[:2], vc, k, ac, tau_ff, max_v, fb, last_vis_t, dts, allow_i=(aim_id in last_vis or not i_on_aim)); u_last = u.copy()
            else:
                fb.reset(); u = u_hold.copy() if (phase == 'descend' and blind is not None and (blind <= 2.5 or look)) else vc.copy()
            if alt_cmd is not None:                   # hold altitude (track, or vision lost above cutoff)
                px4.send_velocity_alt(u[0], u[1], -alt_cmd, yaw_cmd); u_d = 0.0
            else:
                u_d = -0.3 if (phase == 'descend' and look) else desc.rate; px4.send_velocity(u[0], u[1], u_d, yaw_cmd)
            if phase == 'track' and alt_cmd is None:
                phase = 'descend'; print(f'[run] descending at {desc.rate} m/s')
            # geometric touchdown: skid underside reaches the deck surface
            if gd is not None and gc is not None:
                clear = (-gd[0][2] - skid_drop) - (-gc[0][2] + deck_top)
                if clear <= 0.005 and contact is None:
                    contact = _contact(t, gd, gc, q, C, aim); contact['acquired'] = acquired
                    # v1 panel: 1.090 x 0.670 centred 0.230 m forward; 5 cm of skid may overhang
                    contact['miss'] = any(abs(x - 0.230) > 0.545 + 0.05 or abs(y) > 0.335 + 0.05
                                          for side in contact['skids'].values() for x, y in side)
                    with open(out[:-4] + '_contact.json', 'w') as cf:
                        json.dump(contact, cf, indent=1)
                    print(f'[run] {"MISS" if contact["miss"] else "TOUCHDOWN"}  centre->aim '
                          f'{contact["centre_to_marker_mm"]:.0f} mm, clearance {clear*1000:+.0f} mm')
                    t_phase = time.time(); phase = 'done'

        elif phase == 'done':
            HW or gz.drive(v_fwd, w_at(t_sim))
            px4.send_velocity(vc[0], vc[1], 0.3, yaw_cmd)
            if time.time() - t_phase > 2.0:
                HW or gz.drive(0.0, 0.0); px4.land(); fh.close()
                print('[run] complete'); return 0

        if state is not None:
            state.publish(phase, od, e)
        # ---------------- log
        lv = last_vis[used][:3] if (last_vis and used in last_vis) else (float('nan'),) * 3
        en = e if e is not None else (float('nan'),) * 3
        row = [f'{t:.3f}', f'{t_sim:.3f}', gz.n_frames, phase, used, f'{lv[0]:.1f}', f'{lv[1]:.1f}',
               f'{lv[2]:.1f}', f'{vis_age:.3f}', f'{last_vis_t:.3f}',
               *(f'{x:.4f}' for x in en), *(f'{x:.4f}' for x in vc), f'{u[0]:.4f}', f'{u[1]:.4f}',
               f'{u_d:.3f}', f'{alt:.3f}', f'{geometry.yaw_of(q):.4f}']
        for gt in (gd, gc):
            row += ([*(f'{x:.4f}' for x in gt[0]), f'{gt[1]:.4f}'] if gt else ['nan'] * 4)
        row.append(int(closed))
        row += [f'{px4.vel[0]:.3f}', f'{px4.vel[1]:.3f}'] if px4.vel else ['nan', 'nan']
        row += [f'{psi:.4f}', f'{est.age(t_sim):.2f}', *([f'{fix[0]:.3f}', f'{fix[1]:.3f}'] if fix else ['nan', 'nan'])]
        wr.writerow(row)
        if time.time() - t0 > float(os.environ.get('MAX_S', '400')):
            print('[run] time guard'); fh.close()
            if mission != 'observe':
                px4.land()
            return 2


def _contact(t, gd, gc, q, C, aim):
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
    return {'t': t, 'centre_xy': centre, 'aim_xy': list(aim), 'skids': skids,
            'centre_to_marker_mm': math.hypot(centre[0] - aim[0], centre[1] - aim[1]) * 1000,
            'heading_rel_carrier_deg': (math.degrees(geometry.yaw_of(q) - cyaw) + 180) % 360 - 180,
            'drone_rpy_deg': [math.degrees(v) for v in _rpy(q)]}


def _rpy(q):
    w, x, y, z = q
    return (math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
            math.asin(max(-1.0, min(1.0, 2*(w*y - z*x)))),
            math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'results/run.csv'
    yr = float(sys.argv[2]) if len(sys.argv) > 2 and sys.argv[2] != '-' else None   # carrier yaw rate, sim only
    sg = float(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3] != '-' else None   # beacon sigma, m
    lw = sys.argv[4] if len(sys.argv) > 4 else None                                 # p | pi | pid | mpc
    try:
        rc = main(out, yr, sg, lw)
    except KeyboardInterrupt:
        print('\n[run] stopped'); rc = 0
    sys.stdout.flush()
    if HW:
        sys.exit(rc or 0)          # a normal exit, so the camera's recording is closed
    os._exit(rc or 0)              # the Gazebo bindings abort the interpreter at exit; skip it
