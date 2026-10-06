# landing

Vision-guided landing of a quadrotor on a moving carrier, reduced to what the problem needs:
one marker, one measurement, one control law, one script.

    u = v_c + k·e

`e` is the vector from the vehicle to the marker, measured by a downward camera; `v_c` is the
carrier's velocity over the cooperative channel; `k` is set for a 50° phase margin against the
identified airframe. The law lives in `landing/control.py` and is 20 lines. Everything else is
plumbing, and there is deliberately little of it.

## Stack

Three processes, no ROS:

| process | role |
|---|---|
| Gazebo Harmonic | `sim/world.sdf`: ground, a stock `r1_rover` driven kinematically, one ArUco marker on a flat deck |
| PX4 SITL | stock `gz_x500_mono_cam_down`; attaches to the running world by itself |
| `landing/run.py` | reads the camera and ground truth over gz transport, drives the carrier over gz transport, flies the vehicle over MAVLink with pymavlink |

Ground truth is read for scoring and a pre-flight frame check only. It never enters the law.

## Run

    tools/selftest.py                      # geometry, detector, law - no simulator needed
    ./run.sh results/straight/r01.csv      # one landing, straight carrier
    ./run.sh results/turning/r01.csv 0.15  # turning at 0.15 rad/s
    tools/score.py results/straight

Requirements: Gazebo Harmonic, a built PX4 v1.17 SITL at `~/PX4-Autopilot`, Python with
`opencv-python` (4.6+), `pymavlink`, `gz.transport13`/`gz.msgs10` bindings, `pyyaml`.

## Parameters

All in `config.yaml`, each tagged MEASURED / IDENTIFIED / DERIVED / CHOSEN / DESIGN. Only the
CHOSEN ones are tuning knobs.

## What changed from the previous stack, and why

| was | now | why |
|---|---|---|
| AprilTag 36h11 via `apriltag_ros` + `image_proc` rectify, 3 nodes | `cv2.aruco` in-process, 25 lines | the camera has zero distortion (measured), so rectification was an identity warp; ArUco 4×4 decodes to ~18 px against AprilTag's ~26 |
| three tags, handover logic, lever arm to the aim point | one 150 mm marker **at** the aim point | with the lower decode floor one marker covers 2.5 m to contact; the lever arm was the source of two recorded bugs |
| range from `alt − 0.357` | range from apparent marker size | the EKF altitude datum moves ~50 mm between runs and ~90 mm within a descent; apparent size has no datum |
| fitted 2×2 pixel mapping with an unexplained −5.7° rotation | pinhole ray rotated by the full attitude quaternion | the derivation is in `geometry.py`; `run.py` verifies its signs against ground truth before every flight and aborts on disagreement |
| yaw-only rotation, ENU labels on NED vectors | NED throughout | the mislabelling was a documented latent bug |
| uXRCE-DDS + `px4_msgs` + `ros_gz_bridge` + a private launch package | pymavlink on UDP 14540 | nothing to build, nothing to source; **the plant must be re-identified through this path before `k` is trusted** |
| contact rule on a z-stillness test | geometric: skid underside reaches the deck, from ground truth | the old rule fired 122 mm above touchdown |

Carried over unchanged: the PX4 preflight parameter set, the commander-takeoff-then-offboard
order, the physics step, the identified plant, the gain, the X500 skid geometry.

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

## Feedback comparison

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

## What the vehicle knows about the carrier, and what it costs when that is wrong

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

## Then and now

`docs/figures/touchdown/` holds the skid footprints of Gupta's MPC (v0 deck with the
funnel), the previous repo's P + feedforward (v1 deck, old measurement chain) and this
stack's PI as separate panels on identical axes, each scored against its own aim point. MPC:
straight 55 mm with 4 of 10 runs never reaching the deck, turning 279 mm with 6 of 10;
P + feedforward: 14 / 149 mm; PI here: 15 / 15 mm, both skids inside the capture area in
20 of 20. Rendered by `tools/compare_then_now.py` in the archived repository.

## Credits

The marker handover - a terminal marker at the aim point, larger ones for range - and
the r1_rover-as-carrier concept come from Gupta's earlier work on this project.
