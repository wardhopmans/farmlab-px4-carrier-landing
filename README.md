# landing

Vision-guided landing of a quadrotor on a moving carrier: a downward camera, ArUco markers on
the deck, one control loop, one script. Flown in simulation (Gazebo and PX4 SITL, some 300
landings) and in the lab on the Holybro X500, on a static, a dragged and a turning board, with the
carrier's lock bars closing on the drone's own touchdown report.

    u = v_c + fb(e)

`e` is the vector from the vehicle to the aim point, measured by the camera from every marker in
view and fused; `fb` is P, PI or PID on it; `v_c` is the carrier's velocity, which the carrier never
sends. In simulation it is estimated on board from how the markers move (`estimate.py`); indoors
it is left out, because the autopilot's frame rides on the markers there and the estimate cancels
to zero. The carrier provides a position fix and nothing else, and the fix guides the approach
only until the first marker decodes. Ground truth scores a simulated landing afterwards and never
enters the loop.

New to the project: `docs/handover.md` says where it stands, which machine runs what, and how to
set up a flight on a deck of your own.

## Layout

| path | what |
|---|---|
| `landing/run.py` | the mission: phases, hand-over to Offboard, descent, the loss rule, the log. The only script that flies |
| `landing/control.py` | the law: `law()`, `Feedback` (p, pi, pid), `Descent` |
| `landing/estimate.py` | the carrier's velocity and heading from the pixel error; the fix stream differenced |
| `landing/geometry.py` | pixel to NED offset through the attitude, the marker's heading, the vehicle's pose in the marker frame |
| `landing/vision.py` | ArUco detection, OpenCV 4.6 and 4.7+ |
| `landing/io_gz.py`, `landing/io_real.py` | the camera: Gazebo transport, or a V4L2 webcam on the vehicle |
| `landing/io_px4.py`, `landing/io_px4_ros.py` | the autopilot over MAVLink (pymavlink) or ROS 2 (Micro XRCE-DDS, `px4_msgs`); the same six calls |
| `landing/io_ros.py` | the carrier's fix in, the landing's state out, over ROS 2 |
| `ugv/beacon_node.py` | the carrier's position fix as `/carrier/fix`; only the simulated source exists |
| `ugv/lock_node.py`, `ugv/lock_firmware/` | the carrier's lock bars: the ROS 2 bridge and the ESP32 firmware |
| `tools/fly.sh` | one landing on the vehicle with the lab's standing settings, numbered by itself (`results/land/c<N>`); knobs in front override |
| `ugv/drive_node.py` | drives the Avular Origin One round a square with filleted corners for a moving-carrier landing: `/robot/cmd_vel_user` in USER control mode, run inside the robot's `user` container, `--odom` records the carrier's own path (`docs/lab.md`) |
| `config.yaml` | every parameter in one place, tagged MEASURED, IDENTIFIED, DERIVED, CHOSEN or DESIGN; only CHOSEN ones are knobs |
| `run.sh`, `tools/campaign.sh` | one simulated landing; a batch of them |
| `tools/sync_data.sh`, `tools/drop_last.sh` | the vehicle's logs to the private lab data repository after every run; a false start deleted from both |
| `hardware/` | the carrier deck and the vehicle's feet as built: CAD (`cad/`), the lock drive's parts, wiring and power (`electronics/`), photos |
| `sim/` | the world; the carrier and the vehicle models, generated from `config.yaml` before every run |
| `tools/` | checks, figures, print sheets (table below) |
| `docs/` | `handover.md` (start here), `decisions.md` (why), `lab.md` (how to fly), `log.md` (what was flown), `print/` (marker sheets, layout), `figures/` |
| `results/` | ignored by git. Every run writes `<name>.csv`, `<name>_contact.json` and its logs there |

## Install

Built and flown with Ubuntu 24.04, Python 3.12, Gazebo Harmonic (gz-sim 8.15), PX4 v1.17.0 in
the simulator and PX4 1.15.4 on the vehicle (Pixhawk 6C), ROS 2 Jazzy, OpenCV 4.6 on the PC and
4.7+ on the Pi, pymavlink 2.4.49. Three machines, three sections; each is independent.

### The simulation PC

    sudo apt install python3-opencv python3-numpy python3-yaml python3-matplotlib python3-pandas python3-scipy python3-serial ffmpeg
    pip install --user --break-system-packages pymavlink cvxpy   # cvxpy only for the MPC comparison (law `mpc`)

    # Gazebo Harmonic with its Python bindings, from the OSRF repository (gazebosim.org/docs/harmonic/install_ubuntu)
    sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10

    # PX4 SITL at the pinned tag, built once; run.sh expects it at ~/PX4-Autopilot
    git clone --branch v1.17.0 --recursive https://github.com/PX4/PX4-Autopilot ~/PX4-Autopilot
    cd ~/PX4-Autopilot && bash Tools/setup/ubuntu.sh && make px4_sitl

    # ROS 2 Jazzy (docs.ros.org/en/jazzy/Installation) and px4_msgs at the SAME tag, in $ROS_WS (default ~/MDP/ros_ws)
    sudo apt install ros-jazzy-ros-base ros-dev-tools
    mkdir -p ~/MDP/ros_ws/src && git clone --branch v1.17.0 https://github.com/PX4/px4_msgs ~/MDP/ros_ws/src/px4_msgs
    cd ~/MDP/ros_ws && source /opt/ros/jazzy/setup.bash && colcon build

    # the Micro XRCE-DDS agent, PX4's side of the ROS 2 link, installed under ~/.local (run.sh adds ~/.local/lib to LD_LIBRARY_PATH)
    git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent ~/Micro-XRCE-DDS-Agent
    cd ~/Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake -DCMAKE_INSTALL_PREFIX=$HOME/.local .. && make -j4 && make install

    tools/selftest.py        # geometry, detector, estimator, law: 18 checks, no simulator

A `px4_msgs` built from another PX4 version deserialises silently wrong, which is why both are
pinned (`docs/decisions.md`). ROS 2 and the agent are needed for the default `LINK=ros`; with
`LINK=mavlink` the simulation runs without them. The flight code needs OpenCV, NumPy, YAML and
pymavlink only; pandas, SciPy and cvxpy serve the figure scripts and the MPC law, pyserial the
lock bridge over USB. A workspace elsewhere: `ROS_WS=~/ros2_ws ./run.sh ...`.

### The vehicle's Raspberry Pi (Ubuntu Server 24.04)

    sudo apt install -y --no-install-recommends git python3-opencv python3-numpy python3-yaml python3-pip python3-serial v4l-utils
    pip3 install --user --break-system-packages pymavlink
    sudo usermod -aG dialout $USER                # the autopilot's USB port; log in again
    sudo systemctl disable --now ModemManager     # or it holds /dev/ttyACM0
    git clone https://github.com/wardhopmans/farmlab-px4-carrier-landing ~/farmlab-px4-carrier-landing

    # ROS 2, for the landing's state topics, the lock chain and LINK=ros
    sudo apt install -y ros-jazzy-ros-base
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc

If `ros-jazzy-ros-base` reports unmet dependencies on a fresh image, add `noble-updates` to the
`Suites:` line of `/etc/apt/sources.list.d/ubuntu.sources` and run `apt update` again. The domain
id only has to be the same on every machine that should see each other. The camera needs no
driver; `landing/io_real.py` sets its structural flags at start. Run everything from the repo
folder (`python3 -m landing.run`, `python3 -m ugv.lock_node`).

### The autopilot

The vehicle flies the `4019_x500_v2` airframe with the parameters below, read back with
`param show <name>` on the MAVLink console before changing anything. Everything else is PX4's
default or the airframe's calibration. Export the full set from QGroundControl (Parameters, Tools,
Save to file) after the last flight and keep it with the thesis.

| parameter | value | why |
|---|---|---|
| `SYS_USB_AUTO` | 2 | MAVLink on the USB port to the Pi, always, without a ground station on it |
| `EKF2_GPS_CTRL` | 0 | no GPS fusion indoors |
| `EKF2_HGT_REF` | 3 | height from the camera's position feed; the barometer drifted 1.3 m in 45 s |
| `EKF2_EV_CTRL` | 11 | fuse the external vision feed's position and height, not its heading: the Pi sends the position relative to the aim point along the autopilot's own north and east (`EV=1`, `EV_FRAME=ned`, since 4 Nov 2026), so a turning deck does not turn the autopilot's frame; heading from gyro and magnetometer. 15 with `EV_FRAME=deck` is the deck-frame feed flown to 3 Nov |
| `RC_MAP_OFFB_SW` | 5 | the pilot's Offboard switch; the mission also requests Offboard itself (`AUTO_OFFBOARD=1`) |
| `COM_FLTMODE1/3/4/6` | 0 / 1 / 1 / 2 | Manual, Altitude, Altitude, Position on the mode switch (channel 7); the hand-back lands in Altitude |
| `RC_MAP_KILL_SW`, `RC_MAP_ARM_SW` | 9, 10 | kill and arm switches (kill on the transmitter's switch F since 3 Nov) |
| `COM_ARM_WO_GPS` | 1 | arming without a GPS fix |
| `MAV_0_CONFIG` | 101 | the telemetry radio for QGroundControl, 57600 |
| `UXRCE_DDS_CFG` | 0 | PX4's DDS client is off: the vehicle flies the MAVLink link. `LINK=ros` on the vehicle needs it on a serial port, `px4_msgs` at 1.15.4 and the topic names of that version in `io_px4_ros.py` |

### The carrier

The lock bars are two NEMA 17 / TR8x2 axes on an ESP32 with two TMC2209 drivers
(`ugv/lock_firmware/lock_firmware.ino`: pins, current, speed and stroke at the top). Arduino IDE
with the Espressif `esp32` board package, board "ESP32 Dev Module", libraries FastAccelStepper and
TMCStepper. Copy `wifi_secrets.example.h` to `wifi_secrets.h` beside the sketch with the hotspot's
name and password (ignored by git), upload, and the serial monitor at 115200 prints the driver
scan, the driver settings and `wifi <ip>, udp port 4210`. The board answers the same words on the
serial monitor and on UDP: `home | close | open | stop | a <mm> | b <mm> | v <mm/s> | acc <mm/s2> | i <mA> | scan | diag | ?`. The lab procedure (`docs/lab.md`) carries the `lk` shell helper for sending these from the Pi.

Any machine with ROS 2 on the same network bridges it:

    python3 -m ugv.lock_node --udp <ip>:4210 --auto      # or --port /dev/ttyUSB0 over USB

Services `/carrier/lock/home`, `/carrier/lock/close`, `/carrier/lock/open` (std_srvs/Trigger),
topic `/carrier/lock/state`; `--auto` closes once on the drone's `touchdown` and opens once on
`takeoff`. The carrier's own computer (a Pi Zero 2W is at hand) and its Marvelmind fix are not
set up: `ugv/beacon_node.py` has the simulated source only.

## Run: simulation

    tools/selftest.py
    ./run.sh results/straight/r01.csv              # one landing; args: <out.csv> [carrier_yaw_rate] [beacon_sigma_m | -] [p|pi|pid]
    ./run.sh results/turning/r01.csv 0.15          # carrier turning at 0.15 rad/s
    CARRIER_YAW=3.14159 ./run.sh results/headon/r01.csv   # carrier starting toward the vehicle (1.5708: across its path)
    LINK=ros FIX=ros ./run.sh results/ros/r01.csv  # the full ROS 2 chain: fix over /carrier/fix from ugv/beacon_node.py
    LINK=mavlink ./run.sh results/bench/r01.csv    # MAVLink: no agent, no px4_msgs
    tools/campaign.sh 10 "pid 0.0" "pid 0.15" "pid 0.0 3.14159"   # cells "<law> <yaw rate> [<carrier heading>]", resumable
    tools/score.py results/campaign                # median offset, skids in the capture area, heading
    tools/campaign_figures.py results/campaign docs/figures/approaches

`run.sh` starts Gazebo headless, PX4 SITL, the agent, generates the carrier and vehicle models
from `config.yaml`, arms and takes off with PX4's commander, then runs `landing.run`. The
simulator runs at about half real time on a laptop-class machine; everything in the loop is on
simulation time. A run ends with `TOUCHDOWN centre->aim N mm` or `MISS`, and writes the
contact record the scorer reads. For a presentation clip: `REC_DIR=<dir> REC_FPS=10 ./run.sh ...`,
then `tools/banner.py`, `tools/trajectory_panel.py` and `tools/make_video.sh`.

## Run: the lab

`docs/lab.md` is the procedure, step by step: the bench check, the pilot's switches, the hand-over
rule, what every line of the status output means, the bars, and how to get the data off the Pi.
The landing itself is one command on the Pi, numbered by itself as `results/land/c<N>`:

    tools/fly.sh                       # the demonstration's settings; any knob in front overrides (TRACK_S=20 tools/fly.sh)
    MARKERS=markers_avular_new tools/fly.sh   # another deck's marker list (docs/handover.md)

It expands to `python3 -m landing.run` with `HW=1 LINK=mavlink PX4_URL=/dev/ttyACM0 EV=1
AUTO_OFFBOARD=1 STATE=ros DETECT_HALF=1` and the recorder on; the top of the script lists the
defaults. A layout check or a pilot's flight with nothing commanded is the same with
`MISSION=observe` (`docs/lab.md`, "Bench check").

## Knobs

`config.yaml` holds the numbers. The environment selects what runs; defaults in brackets.

| variable | meaning |
|---|---|
| `LINK` [ros] | `ros`: Micro XRCE-DDS and `px4_msgs`; `mavlink`: pymavlink at `PX4_URL` [udpin:0.0.0.0:14540; `/dev/ttyACM0` on the vehicle] |
| `FIX` [gz] | the carrier's fix: `gz` the in-process model of the simulated carrier; `ros` the `/carrier/fix` topic |
| `HW` [0] | 1: the real vehicle. V4L2 camera at `CAM_DEV` [0, or a video file], no Gazebo, no ground truth, `FF` and `CUTOFF` default to 0 |
| `MISSION` [land] | `land`; `hover` (vehicle: hold over the aim point for ever); `observe` (vehicle: the whole pipeline, nothing commanded); `velstep` (simulation: plant identification) |
| `EV` [0] | 1: feed the autopilot the vehicle's pose in the marker frame, its position source indoors |
| `AUTO_OFFBOARD` [0] | 1: request Offboard after 2 s of markers near the nadir in a steady hover with a valid EKF position; the pilot's switch overrides |
| `GATE` [0.35] | how far off centre the hover may be for the request, as a fraction of the height |
| `YAW_HOLD` [0] | 1: keep the hand-over heading instead of turning onto the deck's |
| `FF` [1; 0 on the vehicle] | feedforward: `1` the marker estimate, `0` none, `fix` the fix stream's velocity, `gated` the estimate behind the `estimate.v_max` gate |
| `TRACK_S` [`descent.track_s`] | seconds of hover before the descent |
| `DESCENT` [`descent.rate`, 0.25] | m/s: the descent rate; PX4's own landing speed is 0.7, a faster last metre spends less of it in a corner |
| `TURN_HOLD` [0], `TURN_HOLD_ALT` [0.6], `TURN_HOLD_TOP` [1.2], `TURN_HOLD_S` [0.5], `TURN_HOLD_MAX` [20] | the deck turning faster than `TURN_HOLD` deg/s (a corner is 10-15) pauses the descent between `TURN_HOLD_ALT` and `TURN_HOLD_TOP` m (higher, the frame is wide enough to descend through a corner), resumed once straight for `TURN_HOLD_S` s (the alignment is `COMMIT`'s job at 0.6 m), or after `TURN_HOLD_MAX` s regardless (a circle). Simulated corner in the descent: 81 mm without, 14 mm with |
| `COMMIT` [0] | m: at the bottom of the hold band (`TURN_HOLD_ALT`) the last part of the descent is committed to only once the offset to the aim marker is within this for `SETTLE_S` s; held there otherwise, capped by `TURN_HOLD_MAX` |
| `SETTLE` [0], `SETTLE_S` [2], `TRACK_MAX` [40] | vehicle: after `TRACK_S`, descend only once the offset has stayed under `SETTLE` m for `SETTLE_S` s; unsettled `TRACK_MAX` s after hand-over, hand back. 0: the timer alone, as every simulation campaign |
| `CUTOFF` [`descent.cutoff_alt`; 0 on the vehicle] | height below which the horizontal loop opens; 0 keeps it closed to the last decode |
| `MAX_V` [`control.max_v`] | horizontal command clamp, m/s; 0.5 in the lab |
| `MAX_S` [400] | time guard, s |
| `STATE` | `ros`: publish `/landing/phase`, `/landing/carrier_estimate`, `/landing/error` also with `LINK=mavlink`; the lock chain listens |
| `REC` | vehicle: record the camera's own JPEG frames to this `.mjpeg`, untouched: no cost to the detector; `tools/draw_rec.py <rec> <csv>` draws the detections afterwards |
| `REC_DRAW` [0] | 1: draw the detections live and encode an `.avi` instead, for a showcase; costs the detector every other frame on the Pi 4 |
| `REC_DIR`, `REC_FPS` [10] | simulation: record every camera at `REC_FPS` frames per simulated second |
| `CHECK` [1] | 0: no ground truth touches the mission (every campaign) |
| `SPEED` [`carrier.speed`], `CARRIER_YAW`, `WORLD` | simulation: the carrier's speed, its start heading in radians, another world file |
| `BEACON_SIGMA_M`, `BEACON_RATE_HZ`, `BEACON_LATENCY_S` | the simulated fix's noise, rate and latency [`beacon.*`] |
| `I_ON_AIM` [`control.i_on_aim_only`] | 1: integrate only while the aim marker is in view |
| `PX4_URL=none`, `BENCH_ALT` [1.0] | no autopilot: a level vehicle at that height, nothing armed, nothing sent. Camera checks on the bench with props off and no battery |
| `DETECT_HALF` [0] | 1: search a half-size frame and refine the corners at full size; about three times cheaper, a marker needs ~36 px instead of ~18 to be found. The Pi 4's way to reach 20 detections/s; off where the computer can search the full frame |
| `FILLET` | simulation: `a,b` seconds after acquisition during which the carrier turns at the run's yaw rate, straight otherwise: one corner of the lab's square |
| `EV_FRAME` [ned] | vehicle: `ned` sends the markers' position along the autopilot's own axes (`EKF2_EV_CTRL` 11); `deck` the pose in the deck's frame with heading (`EKF2_EV_CTRL` 15), as to 3 Nov |
| `DETECT_HZ` [0] | simulation: look at only this many camera frames a second, to fly another stack's detection rate (0 = every frame) |
| `START_Y` [0] | simulation: the vehicle's initial cross-track offset, m; `RANDOM_START=1` in a campaign draws it from ±0.40 m |
| `BLANK_BELOW` [0] | test only: drop every detection below this altitude in the descent (the loss rule's test) |
| `MARKERS` [markers] | which marker list in `config.yaml` describes the deck: `markers` the simulated one, `markers_avular_new` the carrier as built; a new deck is a new list (`docs/handover.md`) |
| `RANDOM_TURNS` [off] | simulation, `campaign.sh`: the cell's yaw rate is the carrier's maximum and it redraws its yaw rate every 5 s, seeded by the run number (the "winding" approach) |
| `LAB_DATA` [~/lab-data] | the vehicle: the private data repository `sync_data.sh` pushes every run's logs to, if cloned there |
| `CAMPAIGN_DIR` [results/campaign], `ROS_SETUP`, `ROS_WS` | `campaign.sh` and `run.sh` paths |

## Tools

| tool | what |
|---|---|
| `selftest.py` | everything checkable without a simulator; run before the first flight |
| `score.py <dir>` | a directory of simulated runs: centre to marker at first contact, skids in the capture area |
| `campaign_figures.py <dir> <out>` | touchdown panels per law and per approach on common axes, plus `summary.md` |
| `footprint.py <dir> <out>` | deck-scale footprints and distributions for a straight/turning campaign |
| `cam_check.py [source] [s]` | camera bring-up on the vehicle: frame rate, detections, fx from a marker at a known range (`MARKER_SIZE`, `RANGE` in m), motion limit; `CAM_W`, `CAM_H` [1280x720], `LOG=<file>` |
| `pi_timing.py` | where the time goes per camera frame on the Pi, stage by stage, on the bench |
| `draw_rec.py <rec> <csv>` | draws the detections onto a flight's untouched recording afterwards, on the PC |
| `camera_figures.py` | the lab camera's decode floor and motion-blur limit, from the 2026-10-06 measurements |
| `carrier_check.py` | the simulated carrier does what it is told and reports it: speed, yaw rate, odometry |
| `sysid_fit.py <velstep.csv>` | fits the plant to a `MISSION=velstep` run and gives the phase margin of the current gain |
| `gen_vehicle.py`, `gen_carrier.py` | the vehicle and carrier models from `config.yaml`; `run.sh` runs both before every flight |
| `print_markers.py`, `layout_figure.py` | the marker sheets at true size and the layout instruction in `docs/print/` |
| `banner.py`, `trajectory_panel.py`, `make_video.sh` | the presentation clip from a recorded run |
| `campaign.sh` | the batch runner |
| `fly.sh [prefix]`, `drop_last.sh [prefix]`, `sync_data.sh` | the vehicle: one numbered landing; delete the last one as a false start; push the logs to the data repository |
| `flights_table.py <dir> [--tex] [--from cN]`, `flights_deck.txt` | the vehicle's hand-overs as a table from the data repository, one row per hand-over; the deck's state per run, which the logs cannot record |
| `hw_convergence.py` | the vehicle's landings drawn over the simulated PID band, offset against time to touchdown |
| `convergence.py`, `rate_figure.py` | error against time to contact for every run of a cell; landing success against the detection rate achieved |
| `footprints.py`, `compare_stacks.py`, `baseline_reanalysis.py`, `gupta_schema.py` | this stack against the inherited one: skid footprints on one deck, scored by the skids; the inherited campaign re-read on the columns its report left unused; one of our logs rewritten in its schema so its analysis runs unchanged |

## Results

| campaign | n | result |
|---|---|---|
| simulation, carrier velocity reported, P / PI / PID, straight and turning (2026-10-02) | 60 | 10 / 15 / 13 mm straight, 33 / 15 / 23 mm turning, 60 of 60 captured |
| simulation, velocity estimated from the markers (2026-10-07) | 60 | PID 7 mm straight, PI 26 mm turning, 60 of 60 |
| simulation, ROS 2 chain, three laws, four approaches (2026-10-13) | 96 | away, turning, crossing 72 of 72; head-on 1 of 24 with the marker estimate, 6 of 6 with the fix's velocity |
| lab, static board (2026-10-13) | 2 | hold within 9 cm, descent within 5 cm, closed loop to 0.27 m |
| lab, board dragged on a cord (2026-10-13) | 1 | following within 18 cm for 20 s, descent within 11 cm |
| lab, turning board (2026-10-13) | 1 | landed |
| simulation, detection-rate sweep, PID and MPC on equal information (2026-11-01) | 120 | PID 17 mm at 20 detections/s, 61 mm at 11, nothing on deck below 8; MPC 105 mm at 20 |
| lab, Avular carrier, static (2026-11-02, 11-04) | 2 | c1 4 cm at touchdown; c62 2 cm or less from 1.6 m down |
| lab, Avular carrier on a 3 m square at 0.2 m/s (2026-11-03) | 16 hand-overs | 2 landed; the autopilot's heading snapping once per fillet, fixed the same night |
| lab, Avular carrier on a 2.5 m square with 0.8 m fillets at 0.2 m/s, the demonstration (2026-11-04) | 22 hand-overs | 15 landed, 7 handed back; the bars opened and closed on the landing's own events |

Figures: `docs/figures/approaches` (the 96-landing campaign), `rendezvous` (PI, PID and MPC on the
winding carrier), `touchdown` (this stack against the previous ones on identical axes),
`footprint` (the 2 October campaign), `camera` (the lab lens). Every intermediate finding, with its date, is in `docs/log.md`; the rules they produced
are in `docs/decisions.md`, which also lists what is open.

## Credits

The marker handover, a terminal marker at the aim point with larger ones for range, and the
rover-as-carrier concept come from Gupta's earlier work on this project.
