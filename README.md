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

## Not yet done

* First flight. `io_gz.py`, `io_px4.py`, `run.py` and `run.sh` are written against APIs that
  are proven on this machine but have not been flown together.
* Plant re-identification on the MAVLink command path (one velocity step).
* The EKF heading error of ~4° seen in the previous stack will still be present; it is a
  property of the simulated EKF with magnetometer checks disabled, not of this code.
