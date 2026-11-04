# Log

What was flown and what it found, oldest first: the simulation campaigns and the lab days. The
numbers quoted in the README come from here; the runs themselves stay out of git (`results/` is
ignored) and the lab flights' logs live on the vehicle's Pi and the laptop, by date. Why things
are the way they are is `decisions.md`; how to fly is `lab.md`.

## What changed from the previous stack, and why

| was | now | why |
|---|---|---|
| AprilTag 36h11 via `apriltag_ros` + `image_proc` rectify, 3 nodes | `cv2.aruco` in-process, 25 lines | the camera has zero distortion (measured), so rectification was an identity warp; ArUco 4×4 decodes to ~18 px against AprilTag's ~26 |
| three tags, handover logic, lever arm to the aim point | one 150 mm marker **at** the aim point | with the lower decode floor one marker covers 2.5 m to contact; the lever arm was the source of two recorded bugs |
| range from `alt − 0.357` | range from apparent marker size | the EKF altitude datum moves ~50 mm between runs and ~90 mm within a descent; apparent size has no datum |
| fitted 2×2 pixel mapping with an unexplained −5.7° rotation | pinhole ray rotated by the full attitude quaternion | the derivation is in `geometry.py`; `run.py` verifies its signs against ground truth before every flight and aborts on disagreement |
| yaw-only rotation, ENU labels on NED vectors | NED throughout | the mislabelling was a documented latent bug |
| uXRCE-DDS + `px4_msgs` + `ros_gz_bridge` + a private launch package | first pymavlink on UDP 14540; then, by the supervisors' decision, back to uXRCE-DDS + `px4_msgs` as the lab's channel - but as one 90-line I/O module behind the same six calls, `px4_msgs` pinned to the firmware tag, no bridge, no launch package | the loop does not depend on the transport; the lab's other projects do |
| contact rule on a z-stillness test | geometric: skid underside reaches the deck, from ground truth | the old rule fired 122 mm above touchdown |

Carried over unchanged: the PX4 preflight parameter set, the commander-takeoff-then-offboard
order, the physics step, the identified plant, the gain, the X500 skid geometry.

**The delivered toolbox, measured** (2026-10-07, at the last commit of each of its three ROS 2
packages in `~/MDP/raptor_ws/src`, before any later edits): 11,498 lines of its own code in
336 files - 6,191 Python, 2,858 C++, 1,892 SDF, 646 launch, 147 CMake, 9 YAML/XML configuration
files - plus about 220,000 lines of third-party packages the workspace had to build (apriltag,
image_pipeline, px4_msgs, apriltag_ros), uXRCE-DDS and a bridge in the loop. Its MPC campaign on
the v0 deck (10 flights per case, `results/mpc_ema_v0/campaign_rows.csv` in the archived
repository): 55 mm median straight with 4 of 10 never reaching the deck, 279 mm turning with
6 of 10. This stack: 787 lines of flight code in 6 files, one 98-line configuration, no
middleware in the loop; 15 / 15 mm with the carrier's velocity reported, 15 / 26 mm with it
estimated from the markers, 60 of 60 captured either way.

## Status

Flown. Eight flights on 2026-10-01; the first seven found harness faults, none in the law:

| flight | touchdown | what it found |
|---|---|---|
| 1 | — | ground-truth deck height 0.30 m off (pose reported at the deck link); stock rover's wheels fought the kinematic drive, 0.53 m/s for 0.75 commanded; PX4 console spinning on a closed stdin, 237 MB/min |
| 2–5 | 46, 24, 9, 43 mm | detector succeeding on only ~10 % of frames at every altitude |
| 6–7 | — / 62 mm | frames dumped: the marker's white quiet zone rendered mid-grey, so the candidate square became the 0.2 m sheet |
| **8** | **15 mm** | marker as a rough dielectric (`metalness 0`): detection 83 % of frames, vision fresh 100 %, loop closed through the whole descent, range ratio 1.02 flat from 2.4 m to 0.3 m, frame-check scale 0.92/1.00 |
| turn 1 | miss, 7.5 m | feedforward heading dead-reckoned per wall-clock tick ran 25 % fast against a sim at RTF 0.73; the vertical-only touchdown test fired in mid-air |
| **turn 2** | **73 mm** | carrier reports its heading; touchdown must be over the deck. Detection 84 %, loop closed 197/197, feedforward heading error 0.00°. The 73 mm is **outside** the turn, 4 mm along-track - the velocity-lag effect a feedforward without the centripetal term predicts (~60 mm), not the inside bias the previous stack measured |

| s01 | 85 mm | **carrier v2**: stock `r1_rover` driving itself on `/r1/cmd_vel`, odometry on `/r1/odom` as the cooperative channel, the twizy_rear_v1 panel, two markers. The 400 mm acquisition sheet overlapped the aim marker's quiet zone: aim marker usable on half the frames |
| **s02** | **13 mm** | acquisition marker 300 mm with 7 cm clearance: aim marker used 100 % of ticks in every phase, detection 90 %, loop closed 272/272. Both cameras recorded; `results/video/s02.mp4` is the first presentation clip |

**The deck follows v1's principle, not its exact layout.** The terminal marker sits AT the
aim point (150 mm, decodes from 4.5 m to contact, so there is no mid-descent handover);
a 300 mm marker where v1 had its 400 mm tag gives acquisition margin and is a fallback
the loop did not need in s02. The sizes are set by ArUco's ~18 px floor and the panel's
clearance, not copied from v1, so these numbers are a new baseline rather than a
reproduction of the old D9 set. Carrier acceptance (`tools/carrier_check.py`): 0.736 m/s
for 0.75 commanded, 0.144 rad/s for 0.15, odometry heading drifting +3.7 deg in 8 s of
turning - the cooperative channel's known cost.

| s04 | 16 mm | heading commanded to the carrier's: skids along the panel, 0.0° relative at touchdown; frame check 0.99/0.99 under the 90° yaw, which validates the full-quaternion geometry in flight. Camera moved to the lab vehicle's lower plate (`vehicle.cam_xyz`, **placeholder until measured**), vehicle composed from the stock x500 and mono_cam by `tools/gen_vehicle.py` |

**Vehicle.** The stock x500 airframe - the lab vehicle - with the stock mono_cam at
the position in `config.yaml` `vehicle.cam_xyz` (body FRD: forward, right, down, from
the top plate's centre). `tools/gen_vehicle.py` composes `sim/x500_mono_cam_down/` from
the two stock models before every flight and `run.sh` points PX4 at it with
`PX4_GZ_MODELS`; the PX4 tree is untouched. The three numbers are a placeholder: measure
them on the vehicle and the geometry's lever arm follows.

| s05 | 14 mm | **acquisition**: carrier starts 10 m away and already moving; the approach uses only its reported position (odometry from a known start fix). Acquired at 2.4 m after 4.2 s |
| e25 / e35 | 2.5 m start-fix error: acquired at 3.5 m. 3.5 m error: **recorded miss**, never seen in 60 s - the 100° camera's footprint at 2.5 m is ±3 m |
| s06 | 39 mm | **three markers** on v1's structure: 50 mm at the aim (fits among the bars), 150 mm bridge where v1 had tag 11, 300 mm for acquisition. Handover measured: the 50 mm takes over at ~2.0 m. Camera as an explicit link on the lower plate, verified in a zero-gravity test from its own frame |

## Feedback comparison (reported-velocity model, 2026-10-02)

Plant re-identified on this stack with a velocity step (`MISSION=velstep`): ωₙ 4.0 rad/s,
ζ 1.15, 200 ms dead time (the previous repo's DDS path gave 3.0 / 0.85 / 211 ms). The
inherited `k = 0.9351` gives a 52.4° phase margin here against the 50° it was designed
for; `k = 1.00` would be exactly 50°.

**Campaign, 2026-10-02**: three laws, both motions, ten runs each, with the carrier
starting 10 m away and moving, the approach on its reported position only, no ground
truth in any mission (`CHECK=0`), 15 s of simulated tracking, `ti = 5/ω_c`, `td = 0.2 s`,
integrator confined to a 0.5 m band. Centre to aim point at first skid contact:

| law | straight | turning 0.15 rad/s | worst of 20 | skids in rectangle |
|---|---|---|---|---|
| P + feedforward | **9.9 mm** (MAD 5.0) | 33.4 mm (MAD 7.2) | 52 mm | 20/20 |
| PI + feedforward | 15.1 mm (MAD 5.0) | **14.8 mm** (MAD 6.6) | 36 mm | 20/20 |
| PID + feedforward | 13.3 mm (MAD 4.3) | 23.4 mm (MAD 7.3) | 39 mm | 20/20 |

60 landings, no misses, detection 94–96 % of frames. **PI is the default**: in the turn
it is 2.3× better than P and its straight-carrier cost is inside the spread; a real
carrier turns. P's turning residual is a consistent 29 mm *ahead* of the aim point -
the feedforward's lag in a turn - which the integrator removes. D buys nothing beyond
PI, as expected on an error sampled at the detector's rate.

For scale: the previous repo's best turning result on this deck layout was 149 mm (n=5).
Most of the gain is the measurement chain (P alone is 4.5× better); PI is the rest.

**A finding on the way** (`results/campaign_windup`, 30 runs): with the integrator
unconditioned it wound up during the 3 m acquisition transient and was still unwinding
at touchdown, landing the vehicle ~40 mm ahead every time with a tight spread. A
diagnostic-only pre-flight check had masked it by handing over at 1 m. Conditional
integration inside a capture band removed it; the descent timer was also found to run
on wall-clock time (7.5 s of a configured 15 s at RTF 0.5) and now runs on simulation
time.

**Camera position trap.** The x500 model's origin is at ground level, 0.24 m below
`base_link`. An include pose is model-relative, so a camera written as "8 cm below
the body" landed 32 cm below it - under the skids - and PX4's stock `0 0 .10`
camera is in fact 14 cm *under* the plate. `tools/gen_vehicle.py` now defines the
camera as an explicit link posed `relative_to="base_link"`; `tools/` has no checker
for this, the test is `gz model -l camera_link -p` (model-relative, so expect
`config z + 0.24`) or the marker's apparent size from a vehicle floated at a known
height in a zero-gravity copy of the world.

**Presentation clip**: `REC_DIR=<dir> REC_FPS=10 ./run.sh <out.csv>` records the drone
camera (with the detector's verdicts drawn) and the carrier-mounted broadcast camera at
10 frames per simulated second; `tools/trajectory_panel.py` renders the trajectory view
from the log afterwards; `tools/make_video.sh` assembles the three on one simulation
clock - carrier view right, trajectory top-left, drone camera bottom-left.

Still open: plant re-identification on the MAVLink command path (one velocity step),
and the ~4° EKF heading bias, which belongs to the simulated EKF with magnetometer
checks disabled, not to this code.

`REC_DIR=<dir> ./run.sh ...` records every camera frame (the drone's with the detector's
verdicts drawn on) at `REC_FPS` per simulated second - the diagnostic that found the
material fault, and the input to the presentation clip. Off by default.

## Position fix only: velocity and heading estimated from the markers (2026-10-07)

The campaign above assumed the carrier reports its velocity and heading. It will not. What
the real carrier provides is a **position fix** - Marvelmind in the lab, GNSS outdoors - and
the decision taken with the supervisors is that everything else is estimated on board from
the markers. The stack now implements exactly that, and the simulation flies the lab camera
(Logitech C920, fx 933 at 1280×720, 69° × 42°, measured 2026-10-06):

| received from the carrier | used for | where |
|---|---|---|
| a position fix: sampled at `beacon.rate_hz`, `latency_s` old, `sigma_m` of noise | the approach, until a marker ≥ `switch_px` decodes within `switch_dist_m` of the fix; never again after that | `io_gz.beacon_fix_ned`, `run.py` |
| nothing else | velocity `v_c = v_drone + de/dt` from the pixel error; heading from the marker's own orientation in the image, through the attitude | `estimate.py`, `geometry.marker_heading_ned` |

The approach differences the fix stream on board and flies position-plus-velocity at the
marker cluster along the fix's course - a position setpoint alone trails a moving carrier by
a metre, which the lab lens's 42° axis does not forgive. A marker near its decode floor never
takes over or is preferred (`switch_px`, 1.5× the floor).

**Campaign, 2026-10-07**: same six cells, ten flights each, `CHECK=0`, Marvelmind-grade fix
(σ 0.02 m, 8 Hz, 0.1 s), gains unchanged. Centre to aim point at first skid contact;
in brackets the reported-velocity campaign for the same cell:

| law | straight | turning 0.15 rad/s | worst of 20 | skids in rectangle |
|---|---|---|---|---|
| P + estimated feedforward | 10.1 mm, MAD 4.3 (9.9) | 58.0 mm, MAD 3.8 (33.4) | 67 mm | 20/20 |
| PI + estimated feedforward | 15.2 mm, MAD 7.5 (15.1) | 26.2 mm, MAD 5.9 (14.8) | 50 mm | 20/20 |
| PID + estimated feedforward | **6.7 mm, MAD 1.2** (13.3) | 30.4 mm, MAD 5.8 (23.4) | 41 mm | 20/20 |

60 landings, no misses. Estimated heading within ~1° of truth on the straight carrier and
~4° in the turn (filter lag); estimated speed within 0.07 / 0.13 m/s median.

Two things the numbers say. On a straight carrier the estimate costs nothing. In a turn the
residual is a **lag**: the estimate trails the rotating velocity by ~4.6° in direction and the
heading by ~5°, PX4's yaw tracking adds ~6° more, and P turns the velocity lag into a
consistent 48 mm outside the turn (MAD 3.8 - a bias, not noise). The integrator removes most
of it (PI 26 mm) but at a price visible on the straight carrier: writing `v_drone` into the
feedforward feeds the vehicle's own velocity back into its command, which already gives the
loop integral-like action at low frequency, so PI is one integrator too many and shows a
slow mode (max 48-50 mm in both PI cells), while D is the damping this structure lacks -
hence PID's 6.7 mm. The 52° phase margin was computed for an exogenous feedforward and does
not describe this loop. The remedies are at the source of the lag - a shorter estimate
filter or a rate lead, a yaw-rate feedforward to PX4 - or an exogenous feedforward from the
differenced fix stream with PI, which the information model also allows; which to fly is a
control decision, not a harness one.

## Sensitivity to a degraded report (reported-velocity model, superseded 2026-10-07)

Below ~2 m the landing runs on the camera and the carrier's reported velocity alone;
nothing from ground truth (`CHECK=0`). The report carries speed and heading (for the
feedforward and the outer markers' lever arms) and position (for the approach only).
In the campaign it was exact odometry. Degraded to what a GNSS and compass on a car
deliver, PI, turning carrier, three runs each (`COOP_*` environment knobs):

| carrier report wrong by | median | worst | residual |
|---|---|---|---|
| nothing (campaign, n = 10) | 14.8 mm | 36 | — |
| speed 10 % low | 31.3 mm | 61 | 29 mm outside |
| heading +5° | 41.4 mm | 55 | 38 mm ahead |
| 0.15 m/s noise + 300 ms latency | 22.9 mm | 27 | — |
| all three at once | 59.4 mm | 89 | 59 mm outside |

Every one of the 12 landed with both skids inside the capture area: a car-grade
beacon costs precision, not capture. Heading is the sensitive input, speed next;
noise and latency barely register.

Most of the heading cost has a seam behind it: a heading error rotates the outer
markers' lever arms, the integrator learns that setpoint during the hover, and the
handover to the aim marker at ~2 m leaves too little descent to unwind it. Integrating
only while on the aim marker (`control.i_on_aim_only`, `I_ON_AIM=1`) closes it on the
straight and helps in the turn:

| all three errors at once | integrator on any marker | integrator on the aim marker only |
|---|---|---|
| straight | 39.8 mm (+40 ahead) | **20.3 mm** (+18) |
| turning | 59.4 mm (59 outside) | **47.1 mm** (47 outside) |

What remains in the turn is the heading bias itself, rotating at the carrier's yaw
rate where an integrator cannot follow: 5° costs ~45 mm outside. That sets the
beacon's specification rather than the controller's - heading to 1-2° (dual-antenna
GNSS or a calibrated compass) for landings under ~20 mm in turns. The switch is off by
default pending a nominal-channel check; it is the recommended setting on hardware.

## Hardware status (2026-10-09)

The lab vehicle is the X500 with a Pixhawk 6C (PX4 1.15.4), a Raspberry Pi 4 on Ubuntu 24.04
and the Logitech C920 looking down; the Pi talks to the autopilot over USB (MAVLink, the bench
link) until the ROS 2 link is installed on it. Everything below ran `MISSION=observe`: the whole
pipeline live, nothing commanded, the pilot flying. Logs in `results/obs/` on the Pi.

| test | result |
|---|---|
| camera check on the floor, three printed markers | all three decode, the tiled 300 mm included; 25 fps with the flight settings, 10 fps while recording |
| bench geometry, drone carried on the cord, props off | every marker's lever-arm estimate of the aim point agrees **within 1-2 cm** through a full walk around at 1.2-2.2 m; camera mount rotation confirmed 0 |
| the same with two markers turned on the floor | 36 and 63 cm disagreement - the check caught the layout error on the ground (`docs/print/layout.png` is the layout instruction) |
| flights 1-2, pilot hovering | paper markers lift and spin in the downwash: the 50 mm marker's heading walked 37 deg while the vehicle's yaw did not; sheets must be fixed to a rigid board |
| flights 3-4, markers pinned, 1.1-2.3 m | 300 + 150 mm agree on the aim **within 0-2 cm for 20 s in the air**, heading steady to +-2 deg; the 50 mm marker drops out above ~1.5 m (21-34 px, the blur floor) and carries the last metre (88-111 px at 0.5 m) - the handover as designed |

What the in-flight numbers mean for the loop: at the hover altitude the 150 mm marker flies the
vehicle, the aim marker takes over around 1.5 m, and the agreement between markers in the air is
inside the campaign's landing error. Not yet done on hardware: the position feed to the
autopilot (`EV=1`, the markers as the indoor position source; needs `EKF2_GPS_CTRL 0`,
`EKF2_HGT_REF 3` on the vehicle), the hover on the pilot's Offboard switch (`MISSION=hover`),
and the landing (`MISSION=land`). Found on the way: `SYS_USB_AUTO` must be 2 for MAVLink on
the Pixhawk's USB, and Ubuntu's ModemManager must be removed from the Pi or it holds the port.

## Then and now

`docs/figures/touchdown/` holds the skid footprints of Gupta's MPC (v0 deck with the
funnel), the previous repo's P + feedforward (v1 deck, old measurement chain), this stack's
PI with the carrier's velocity reported (`pi_reported_*`, the ideal-channel bound) and with
it estimated from the markers (`pi_*`) as separate panels on identical axes, each scored
against its own aim point. The MPC's prediction ran on a vision-based velocity estimate, so
`mpc_*` against `pi_*` is the comparison on equal information: 55 / 279 mm against 15 / 26 mm. MPC:
straight 55 mm with 4 of 10 runs never reaching the deck, turning 279 mm with 6 of 10;
P + feedforward: 14 / 149 mm; PI here: 15 / 15 mm, both skids inside the capture area in
20 of 20. Rendered by `tools/compare_then_now.py` in the archived repository.

## Hardware, 2026-10-12: the first Offboard on the vehicle

Indoors under the net, the pilot flying, the Pi requesting Offboard itself (`MISSION=hover`,
`EV=1 AUTO_OFFBOARD=1 MAX_V=0.5`, PID):

| run | what it found |
|---|---|
| h1 | eight mode requests vanished without an answer: pymavlink had taken the ground station's heartbeat, forwarded over USB, as the target. Commands go to the autopilot's own heartbeat since, and every acknowledgement is printed |
| h2 | first autonomous hold: error within 5 cm for 45 s. The barometer height reference drifted 1.3 m while the autopilot held it perfectly and the vehicle sank onto the marker; `EKF2_HGT_REF 3` (the camera) since |
| m1, m2 | board turned 180°: the turn onto its heading at full rate blurred the markers out, a stale estimate flew the vehicle away, and a dead-reckoned velocity became a 46 m/s command on the floor. Since then: hand-over only near the nadir with a valid position, no dead-reckoned velocity into the estimate, a lost marker in a hover means stop, `MAX_V` clamps everything, hand-back to the pilot after 3 s without markers, the heading slews at 90°/s from the hand-over heading, `YAW_HOLD=1` for hover tests |
| m4 | hover following a board dragged on a cord |

## Hardware, 2026-10-13: landings

`MISSION=land`, `FF=0` (indoors the autopilot's frame rides on the markers, so the marker
estimate cancels to zero), `TRACK_S=20`, PID:

| run | result |
|---|---|
| l1, l2 | static board: hold within 9 cm, descent within 5 cm, the 50 mm marker decoded down to 0.27 m and the touchdown frame shows it cut by the image border, not blurred. The autopilot never disarmed: without markers its velocity dead-reckons and the land detector sees no stillness. The Pi disarms on the deck since (descending, last camera height under 0.35 m, markers gone 1.5 s, height stalled) |
| l6 | moving board, dragged: hand-over at 1.9 m, 20 s of following within 18 cm, descent within 11 cm, last decode at 0.26 m, the Pi's disarm |
| l9 | turning board: landed |

Both lab days are in `decisions.md` as the rules they produced. The same evening in simulation:
marker fusion replaced marker selection, the geometry's slant-range bias was found and fixed
(regression 6/6), and the descent loss rule was tested on a 0.25 m/s carrier with the markers
blanked below half a metre (4 and 9 mm; the climb-and-look re-acquires at 2 cm).

## 2026-10-15: the carrier's lock bars

An ESP32 with two TMC2209 drivers (UART: SpreadCycle, 900 mA, 1/16 steps) runs the two NEMA 17
/ TR8x2 axes at 12 mm/s, above the leadscrews' 4.5-8 mm/s resonance band, and takes
`home | close | open` over USB serial and over WiFi (UDP 4210). `ugv/lock_node.py` bridges it
on ROS 2 and closes on the drone's `touchdown`, opens on `takeoff`. Demonstrated end to end
without the drone, the phase published by hand from the Pi over the hotspot.

## 2026-10-30: the lens is not at the body origin

Flight a13 (29 October, Avular carrier, static) swung 0.3 m east and back right after the
hand-over. The log separates the causes: the roll/pitch term in the measured offset stayed under
5 cm, so attitude timing is out; the swing tracks the 113° turn onto the deck heading, and a
body-fixed camera offset fitted over the turn takes the residual from 103 to 17 mm. The lab
camera sits 13 cm ahead of and 13 cm below the Pixhawk (measured after the campaigns below, which ran with 10 cm); the config held the simulation placeholder. Because the
marker on the carrier is placed for the lens, the aim point is now the terminal marker minus the
lens offset (`config.aim`): the lens lands over the marker, the body origin behind it, and a turn
moves nothing. Two campaigns on the same code, 8 runs per cell, median centre-to-aim and captures:

| cell | PID, lens at origin | PID, lens 10 cm ahead | MPC, lens at origin | MPC, lens 10 cm ahead |
|---|---|---|---|---|
| straight | 6 mm, 8/8 | 13 mm, 8/8 | 65 mm, 8/8 | 76 mm, 8/8 |
| turning | 27 mm, 8/8 | 25 mm, 8/8 | 71 mm, 8/8 | 45 mm, 8/8 |
| crossing | 23 mm, 8/8 | 27 mm, 7/8 | 172 mm, 3/8 | 169 mm, 2/8 |
| head-on | 5.9 m, 4/8 | 36 mm, 7/8 | 147 mm, 5/8 | 149 mm, 5/8 |
| winding | 53 mm, 8/8 | 46 mm, 8/8 | 68 mm, 7/8 | 102 mm, 7/8 |

`results/campaign_centre` and `results/campaign_lens`. Within the spread of eight runs the lens
position changes nothing on a moving carrier; the head-on cell is volatile in both (every miss is
a lost carrier, 3 to 39 m away). The ground-truth check phase (`CHECK=1`, the default of a single
`run.sh`) parks the vehicle 0.8 m behind the carrier, outside the lab lens's 42° axis, and misses;
campaigns run `CHECK=0`.

## 2026-11-02: the detection rate on the vehicle

The simulation puts reliable capture on a moving carrier at 20 detections a second or
more (`docs/log.md` above, the rate sweep); flight a13 ran at 10.9. `tools/pi_timing.py`
timed each stage of a frame on the Pi 4: capture and MJPEG decode 18 ms, grey 1 ms,
full-frame detection 22 ms, video encode 16 ms, 61 ms a frame in all. Three changes,
each measured on the bench with `MISSION=observe` and `PX4_URL=none`, no battery:

| step | per frame on the detection thread | delivered, bench |
|---|---|---|
| as flown on 29 October | decode 18 + grey 1 + detect 22 + encode 16 | 10.9 (in flight) |
| recorder on its own thread | 18 + 1 + 22 | 14.6 |
| `DETECT_HALF=1`, small markers re-detected at full size in a window | 18 + 1 + 10 | 14.6 |
| raw JPEG decoded straight to grey | 9 + 10 | **28.7** |

The two middle rows delivered the same 14.6 because the camera sends 30 frames a second
and a one-frame buffer drops to every other frame as soon as processing exceeds the 33 ms
frame period; the colour decode and conversion were the fixed cost that kept it there. The
half-size search misplaces a quad by a cell or two below about 60 px, measured with
`pi_timing.py --diag`, so such markers are re-detected at full resolution in a window round
them: the flown size then equals the full-frame value on every frame. The camera's own
delivery was checked with `pi_timing.py --camera`: 30.2 frames a second at 1280x720 MJPEG.

Flight c1 the same day, static carrier, `DETECT_HALF=1`, recording on: hand-over at 1.31 m
after two seconds of markers, 20 s of tracking within 3 cm, descent closed on the camera all
the way to a stalled height of 0.25 m, last offset (-0.01, -0.04) m. The CSV counts the
camera at 29.3 frames a second and the detections at 16.3 a second with a 67 ms median gap:
every other frame, the one-frame buffer's signature again, so the recorder's colour decode
and encode on the second core still cost the detection thread more than the 33 ms it has.
Without recording the bench gives 28.7. The flight also measured the marker faces with a
level vehicle: the 150 mm face 5 to 8 cm below the 50 mm one (three paired detections), the
270 mm face 1.5 cm below the 150 mm one, where the ruler says 9 and 0, and a static hold on
a support said 2 and unknown. The flight sets `dz`; a hold on a support is not level enough
for a centimetre comparison across 30 cm of deck (a 13 degree tilt makes the 7 cm).

The recorder now writes the camera's JPEG frames as they arrive (`REC=<file>.mjpeg`), nothing
decoded or drawn on the vehicle; `tools/draw_rec.py` redoes the detection on the stored
frames afterwards and draws it with the CSV's phase and offset. `REC_DRAW=1` keeps the live
drawn `.avi` for a showcase. Bench check of the same day, to be read from the CSVs:
`rate_norec.csv` against `rate_rec.csv` with the old recorder.

## 2026-11-02: the carrier drives itself

The Avular Origin One drove its first open-loop lap from `ugv/drive_node.py` inside its
`user` container: USER control mode granted over the service after `X` on the PS4
controller, Twist on `/robot/cmd_vel_user` at 20 Hz, a 3 m square with 1 m fillets at
0.2 m/s, odometry recorded. The robot joined the lab hotspot as a WiFi client beside its
own access point, so the Pi, the lock, the laptop and the carrier share one network.
The procedure is in `docs/lab.md`, "Driving the carrier".

## 2026-11-02: the first landing on the moving carrier

Flight c3, the Avular driving a 3 m square with 1 m fillets at 0.2 m/s, `TRACK_S=5`, PID,
no feedforward, `DETECT_HALF=1`, the untouched-JPEG recorder: the pilot followed the deck by
hand, the script took Offboard at 1.91 m after two seconds of markers, tracked 5 s, and
descended on the camera to the deck rule's disarm at 0.26 m, the offset under 10 cm from
0.9 m down. The attempts that took Offboard at 1.1 to 1.3 m (c3's first, three of c4's)
lost the markers within seconds and handed back after the blind carry: at that height the
camera sees 0.75 m ahead, and without feedforward the loop lags a 0.2 m/s deck by about
0.2 m until the integrator has wound up. Hand over from 1.8 to 2 m. Lesson for the log
itself: count N up on every start of the script; c4's attempts overwrote each other and
only the last survives.

## 2026-11-03: the lock drive on its own pack

The lock bars ran their stroke from the carrier's 4S pack (Tattu 3700 mAh through a slow
1.6 A fuse) in place of the bench's 24 V adapter, at the set 12 mm/s, both bars complete;
the controller on its power bank, both on the hotspot. The platform is now free of mains.
Wiring as built is `hardware/electronics/breadboard_wiring.svg`. Deck layout re-measured
by the camera after the final print (`config.yaml`, observe mode's layout line); seated on
the deck the chain reads the aim point 2 cm forward, 0 sideways.

## 2026-11-03: twenty-two starts on the moving carrier, and what the logs say

The logs now reach the lab data repository by themselves (`tools/sync_data.sh`). Of the day's
starts on the 3 m square at 0.2 m/s, two landed (c14, c15, both with the descent on a
straight, last decode within 12 cm) and the rest handed back. Two causes, both in the CSVs:

- The autopilot's own heading jumps 50 to 60 degrees in one frame about 8 s after each
  hand-over and then every 12 to 14 s: once per fillet. Indoors its frame is the deck, through
  the pose the Pi feeds it with the heading; in a fillet the deck turns 90 degrees in 8 s, the
  autopilot's heading falls behind, rejects the feed and snaps to it. The yaw setpoint then
  means a 56 degree turn and the offset rotates with it: the vehicle whips round at
  80 degrees a second and lurches. c1 on the static deck has no jump; c7 has four, c20 five.
  The visible "turn when moving from one tag to another" is this, not the markers. Until the
  autopilot follows a turning frame, the landing must fit in a straight: `--line` in the drive
  node, 4 m at 0.2 m/s on the 5 x 5 m floor, `TRACK_S=5`.
- Six descents (c7, c8, c10, c11, c18, c20) lost the 50 mm marker between 0.36 and 0.54 m,
  7 to 14 cm off centre, descended blind, sat at seated height (0.27 to 0.38 m) and were
  handed back after 4 s with the motors running: the deck rule accepts "markers gone" only
  below a last decode of 0.35 m. The rule stays: the decoding should last to the deck, as it
  does when the vehicle is centred (c1, c3, c14), and the offset is the thing to fix.

## 2026-11-03: edge-weighted fusion, simulated, no gain

Against the 16 cm (p90) step at the 150 -> 50 mm hand-over in the lab, `FUSE_EDGE=1` weights a
marker down to nothing within half a side of the frame edge. Twelve simulated PID landings on
the straight carrier at 20 detections/s with random starts, with and without: 11/12 landed
without it, 9/12 with it; the offset step at a change of the marker in use was 4.3 cm median
without and 6.1 cm with (p90 20 cm both). No gain, so it stays off and does not fly. The step
in the lab is to be reduced by geometry first: the deck's markers clustered closer to the
aim point so the hand-over happens with the small marker large (deck rebuilt 3 November).

## 2026-11-03: the corner exit, simulated

The lab's weak moment is the carrier leaving a fillet for a straight. `FILLET=8,15.85` turns the
simulated carrier at 0.2 rad/s for one quarter turn, 8 s after acquisition, at the lab's
0.2 m/s, PID, 20 detections/s, feedforward off as on the vehicle. The loop lags the turn by
21 cm at the corner's end, then settles under 5 cm within 4 s of the exit, with no overshoot
(`images/fig_corner_exit.png` in the writing repo). In the world frame of the simulation the
corner is a lag, not a whip. The vehicle's overcompensation at the same moment is the
autopilot's frame: indoors it rides on the deck's markers and its heading snaps 50 to 60
degrees once per fillet (log, 3 November), which the simulation cannot reproduce because its
frame is the world. The remedy on the vehicle is therefore the autopilot's heading source,
not the loop; until then the landing fits in a straight. Aside: the same run with the
feedforward on lost the carrier at acquisition, the estimate seeded against the carrier's
motion at 0.2 m/s; the campaigns that chose the feedforward ran at 0.75 m/s.

## 2026-11-04: the circling deck, simulated, and the demo's settings

A deck turning at 0.15 rad/s without end, 0.2 m/s, the vehicle's configuration (PID, 20
detections/s, no feedforward): eight of eight landed, 120 mm off, median; the lag of a
position loop under the deck's constant acceleration, a * ti / k = 0.04 * 5.6 / 0.94 = 0.24 m,
is the offset. With the corner hold the same eight landed at 116 mm after the 20 s cap; its
first version held forever on a circle (re-held after every cap) and was fixed before it flew.
Settings for the demo: `EV_FRAME=ned` with `EKF2_EV_CTRL` 11, the turn onto the deck at
60 deg/s, `SETTLE=0.15`, `TURN_HOLD=5` between 0.6 and 1.2 m, `COMMIT=0.08` at 0.6 m; the last
0.6 m must fall on a straight, since the loop lags a turning deck by 20-30 cm there and the
frame has 12 cm. Simulated corner in the descent with hold and commit gate: 11 mm.

## 2026-11-04: the demonstration

Twenty-three starts on the deck (c62 to c84), c62 parked and the rest on the 2.5 m square
with 0.8 m fillets at 0.2 m/s: 22 hand-overs, 16 landings declared by the deck rule, 6 handed
back. Settings, now the launcher's defaults: `DESCENT=0.33`, `SETTLE=0.15`, `SETTLE_S=1`,
`TURN_HOLD=10`, `TURN_HOLD_S=0.3`, `TURN_HOLD_TOP=0.9`, `COMMIT=0.08`, `TRACK_S=4`, the heading
from the autopilot's gyro (`EV_FRAME=ned`, `EKF2_EV_CTRL` 11), the turn onto the deck at
60 deg/s. c62 on the parked deck: 2 cm or less from 1.6 m to the deck. c67 on the square: a
corner hold at 1.13 m for the corner's 6 s, released a second after its end, the gate at
0.71 m for 1 s, down in 1.8 s, 3 cm off. The edge-weighted fusion (`FUSE_EDGE`, no gain in
simulation) is removed. The bars opened on every arming and closed on every declared landing
within 12 cm. The Pi's SD card lost `landing/run.py` and two git objects after a power cut
during the day; a fresh clone restored it (lab notes, 7b).

