![the vehicle landing on the carrier driving its square, demonstration day 4 November 2026](docs/figures/demo/demo_landing.gif)

*The demonstration, 4 November 2026: the X500 takes the deck from the pilot, follows the Avular
round its square and lands on the moving carrier. The full clip with several landings is
[`docs/figures/demo/demo_landing.mp4`](docs/figures/demo/demo_landing.mp4) (2.5 min).*

![what the vehicle's camera sees: run c83, from the hand-over to touchdown on the moving carrier](docs/figures/demo/c83_onboard.gif)

*The same day from the vehicle's own camera, run c83: hand-over at 1.75 m, the descent held at the
commit gate at 0.70 m until the aim marker is within 8 cm, then down to 3 cm off the aim point.
The detections are drawn afterwards by `tools/draw_rec.py`; the full clip is
[`docs/figures/demo/c83_onboard.mp4`](docs/figures/demo/c83_onboard.mp4) (29 s, the last 5 s a still of the touchdown).*

# landing

Vision-guided landing of a quadrotor on a moving carrier: a downward camera, ArUco markers on
the deck, one control loop, one script. Flown in simulation (Gazebo and PX4 SITL, some 400
landings) and in the lab on a Holybro X500 landing on an Avular Origin One driving a square,
with the carrier's lock bars closing on the drone's own touchdown report (15 landings in 22
hand-overs on the demonstration day, 4 November 2026).

    u = v_c + fb(e)

`e` is the vector from the vehicle to the aim point, measured by the camera from every marker in
view and fused; `fb` is P, PI or PID on it; `v_c` is the carrier's velocity, which the carrier never
sends. In simulation it is estimated on board from how the markers move (`estimate.py`); indoors
it is left out, because the autopilot's frame rides on the markers there and the estimate cancels
to zero. The carrier provides a position fix and nothing else, and the fix guides the approach
only until the first marker decodes. Ground truth scores a simulated landing afterwards and never
enters the loop.

This file takes you from a blank machine to a first simulated landing (an hour), then through
the things that have to be set up once before the vehicle flies, each with its check. The flight
day itself is `docs/lab.md`, command by command. `docs/handover.md` says where the project
stands and who has access to what; `docs/log.md` what was flown, by date; `docs/decisions.md`
why things are as they are, and what is open.

## The system

Three computers and an autopilot. Each has its own install section below and they are
independent: the simulation never needs the vehicle, the vehicle never needs the simulator.

    simulation PC ............ Gazebo + PX4 SITL + this code       (no hardware; every campaign)

    vehicle: Holybro X500      Raspberry Pi 4 ---USB/MAVLink--- Pixhawk 6C (PX4 1.15.4)
                               |  this code, the C920 camera        the pilot's radio
                               |
                        phone hotspot (WiFi)
                      /        |            \
         laptop (ssh,   lock bars: ESP32     carrier: Avular Origin One
         QGroundControl)  + 2 steppers         drives itself, ugv/drive_node.py
                          (UDP, port 4210)     inside its own container

The Pi runs the loop and talks to the autopilot over USB. The laptop is only a screen onto the
Pi and the ground station for the autopilot. Everything on the hotspot sees each other by
address; the Pi reaches the lock over UDP and the landing's events reach the lock bridge over
ROS 2. Addresses and passwords are in `docs/lab.md` and out of band.

## Before you start

What has to exist physically before any of the lab sections apply. Nothing here is needed for
the simulation.

- The vehicle: X500 with a Pixhawk 6C, a Raspberry Pi 4 on the vehicle, a Logitech C920 pointing
  straight down, the printed feet (`hardware/cad/drone/`). A pilot with the
  RadioLink AT9S Pro, its switches set as `docs/lab.md` ("Before the day") lists them. A net; the first flights
  are hovers under it.
- The deck: markers from `docs/print/` on a rigid board, laid out as `docs/print/layout.png`,
  or the carrier as built (`hardware/`, photos). The lock drive of `hardware/electronics/`
  with its pack, fuse and a USB power bank for the ESP32.
- The carrier: the Avular Origin One with its PS4 controller, or anything that can be dragged
  under the vehicle for the first moving-deck flights (a board on a cord was the first).
- A phone hotspot every machine joins, and a laptop with QGroundControl and ssh.

## Quick start: one landing in simulation

The simulation flies the same code as the vehicle with the lab lens's numbers, so it is where to
learn the system and where every control-law result comes from. Ubuntu 24.04 and Python 3.12;
built with Gazebo Harmonic (gz-sim 8.10 to 8.15), PX4 v1.17.0, ROS 2 Jazzy, OpenCV 4.6,
pymavlink 2.4.49. Every step ends with a check; do not go on until it passes.

**1. This repository and its Python packages.**

    git clone https://github.com/wardhopmans/farmlab-px4-carrier-landing && cd farmlab-px4-carrier-landing
    sudo apt install python3-opencv python3-numpy python3-yaml python3-matplotlib python3-pandas python3-scipy python3-serial ffmpeg
    pip install --user --break-system-packages pymavlink cvxpy   # cvxpy only for the MPC comparison (law `mpc`)
    tools/selftest.py

Check: `ALL OK` after 18 `[ok]` lines. This tests the geometry, the detector, the estimator and
the law without a simulator, and it is also the first thing to run on the Pi. The flight code
needs only OpenCV, NumPy, YAML and pymavlink; pandas, SciPy and cvxpy serve the figure scripts
and the MPC law, pyserial the lock bridge over USB.

**2. Gazebo Harmonic**, from the OSRF repository (gazebosim.org/docs/harmonic/install_ubuntu),
with its Python bindings:

    sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10
    gz sim --version && python3 -c "import gz.transport13, gz.msgs10; print('bindings ok')"

Check: `Gazebo Sim, version 8.x` and `bindings ok`. The bindings are how the loop reads the
simulated camera (`landing/io_gz.py`); without them a run starts and never sees a frame.

**3. PX4 SITL at the pinned tag**, built once. `run.sh` expects it at `~/PX4-Autopilot`.

    git clone --branch v1.17.0 --recursive https://github.com/PX4/PX4-Autopilot ~/PX4-Autopilot
    cd ~/PX4-Autopilot && bash Tools/setup/ubuntu.sh && make px4_sitl
    ls ~/PX4-Autopilot/build/px4_sitl_default/bin/px4 && git -C ~/PX4-Autopilot describe --tags

Check: the binary exists and the tag is `v1.17.0`. The setup script installs the toolchain and
takes a while; log out and in again after it if `make` cannot find the compiler.

**4. The first landing**, over MAVLink, which needs nothing from ROS 2:

    LINK=mavlink ./run.sh results/first/r01.csv

What happens: the script generates the carrier and vehicle models from `config.yaml`, starts
Gazebo headless, starts PX4 and waits for `Ready for takeoff`, arms and takes off with PX4's
commander, then runs `landing.run`. The terminal prints the milestones:

    [run] law pi  k 0.9351  ti 5.576  td 0.2  tau_ff 0.0  mission land
    [run] beacon: sigma 0.02 m, 8.0 Hz, latency 0.1 s; camera takes over within 1.5 m of the fix
    [run] airborne at 1.02 m, offboard engaged
    [px4] mode request accepted
    [run] ACQUIRED marker 5 after 12.2 s, 1.20 m from the carrier, 0.66 m from its fix (fix 0.02 m off)
    [run] FRAME CHECK OK   north: vision/truth slope +0.65 over 0.11 m; east: vision/truth slope +1.06 over 0.88 m
    [run] tracking; carrier 0.75 m/s, yaw rate 0.0 rad/s
    [run] descending at 0.25 m/s
    [run] TOUCHDOWN  centre->aim 12 mm, clearance +2 mm
    [run] complete
    [run] exit 0  ->  .../results/first/r01.csv

Check: a `TOUCHDOWN` line and exit 0. The run leaves `r01.csv` (one row per loop tick),
`r01_contact.json` (the touchdown the scorer reads) and the logs of each process
(`r01_px4.log`, `r01_gz.log`) beside it. Everything in the loop is on simulation time; a landing
is about a minute of simulation time and a few minutes of wall clock.

**Then check the machine's speed.** The simulator runs slower than real time while the detector's
cost is wall clock, so a slow machine can lower the detection rate the loop sees, and the
results table shows landings fail below about 8 detections a second. The run's CSV holds both clocks:

    python3 -c "import pandas as pd; d=pd.read_csv('results/first/r01.csv'); print('real-time factor %.2f' % ((d.t_sim.max()-d.t_sim.min())/(d.t.max()-d.t.min())))"

Check: about 0.5. Every campaign in the results table ran at 0.48 to 0.59 on a desktop PC,
headless. A laptop measured 0.25, and a WSL2 laptop 0.15, where the first run above ended in
`MISS  centre->aim 6352 mm`: the harness worked end to end, the landing did not, and no number
from such a machine is comparable with the table. Use a real Linux machine with a GPU, or read
the results from the data rather than re-running them.

If it stalls: `takeoff attempt N not detected` three times means PX4 did not arm; look in
`r01_px4.log`. A Gazebo that does not start shows in `r01_gz.log`. A run killed halfway can
leave PX4 or Gazebo behind; `run.sh` kills them and their shared memory before every start, so
just run it again. The first run also finishes building PX4's Gazebo target, which adds a few
minutes once.

**5. Score it**, and run a batch:

    tools/score.py results/first                    # median centre-to-aim offset, skids in the capture area, heading
    LINK=mavlink tools/campaign.sh 3 "pid 0.0" "pid 0.15"   # 3 runs per cell: PID straight, PID turning; resumable
    tools/score.py results/campaign

Check: `score.py` prints, per directory, `centre -> marker at first contact   median N mm`, the
count of runs with both skids inside the 630 x 540 mm capture area, and the heading relative
to the carrier; one block per cell for a campaign. The campaign runner skips any run that already has a
contact record, so a batch can be stopped and resumed. One campaign at a time on a machine:
two interleave their logs.

**6. ROS 2 Jazzy and the full chain**, needed for the default `LINK=ros` and for the carrier's
fix over a topic (`FIX=ros`). Skip this until you need it; the control results do not depend on
the link.

    sudo apt install ros-jazzy-ros-base ros-dev-tools
    mkdir -p ~/MDP/ros_ws/src && git clone --branch v1.17.0 https://github.com/PX4/px4_msgs ~/MDP/ros_ws/src/px4_msgs
    cd ~/MDP/ros_ws && source /opt/ros/jazzy/setup.bash && colcon build
    git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent ~/Micro-XRCE-DDS-Agent
    cd ~/Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake -DCMAKE_INSTALL_PREFIX=$HOME/.local .. && make -j4 && make install
    cd <repo> && ./run.sh results/ros/r01.csv && LINK=ros FIX=ros ./run.sh results/ros/r02.csv

Check: both runs end in `TOUCHDOWN`. `px4_msgs` must be at the same tag as PX4: a mismatch
deserialises silently wrong, which is why both are pinned. The agent installs under `~/.local`
and `run.sh` adds its library path. A workspace elsewhere: `ROS_WS=~/ros2_ws ./run.sh ...`.

**What to read next.** `run.sh` is 90 lines and is the whole simulation harness. The run
variants (turning carrier, head-on approach, a recorded clip) are under "Simulation" in the
reference below; the campaigns behind the results table are in `docs/log.md` with their
commands.

## Flying: set up once

Six things have to be true before the flight day in `docs/lab.md` can start, in this order.
Each has a check that can be done on the bench with the props off.

### 1. The vehicle's Raspberry Pi (Ubuntu Server 24.04)

    sudo apt install -y --no-install-recommends git python3-opencv python3-numpy python3-yaml python3-pip python3-serial v4l-utils
    pip3 install --user --break-system-packages pymavlink
    sudo usermod -aG dialout $USER                # the autopilot's USB port; log in again
    sudo systemctl disable --now ModemManager     # or it holds /dev/ttyACM0
    git clone https://github.com/wardhopmans/farmlab-px4-carrier-landing ~/farmlab-px4-carrier-landing
    cd ~/farmlab-px4-carrier-landing && tools/selftest.py

    # ROS 2, for the landing's state topics and the lock chain
    sudo apt install -y ros-jazzy-ros-base
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc

Check: `ALL OK`, and with the autopilot on its USB cable,

    HW=1 LINK=mavlink PX4_URL=/dev/ttyACM0 MISSION=observe MAX_S=30 python3 -m landing.run results/obs/link.csv

prints a status line a second instead of `no MAVLink heartbeat on /dev/ttyACM0 in 60 s`. If it
does not: `SYS_USB_AUTO` must be 2 (next section), the user in `dialout`, ModemManager off.
If `ros-jazzy-ros-base` reports unmet dependencies on a fresh image, add `noble-updates` to the
`Suites:` line of `/etc/apt/sources.list.d/ubuntu.sources` and run `apt update` again. The
domain id only has to be the same on every machine that should see each other. The camera
needs no driver; `landing/io_real.py` sets its structural flags at start. Run everything from
the repo folder (`python3 -m landing.run`, `python3 -m ugv.lock_node`). Shut the Pi down with
`sudo poweroff` before pulling its power: a power cut has corrupted its git tree once
(`docs/lab.md`, 7b).

### 2. The autopilot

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

Check: every row above reads back as listed. Then the pilot's switches, props off: arm, flip
the kill switch, the motors must stop; the Offboard switch and the mode switch as
`docs/lab.md` ("Before the day") lists them.

### 3. The camera

`config.yaml` holds the lens (`camera.fx`, `cx`, `cy`, `width`, `height`, `rotation_deg`) and
where it sits on the vehicle (`vehicle.cam_xyz`: ahead of, right of and below the Pixhawk,
metres). The numbers there are the lab's C920 on the lab's X500. For another camera or mount:

    python3 tools/cam_check.py 0 20                                   # frame rate and detections
    MARKER_SIZE=0.05 RANGE=1.00 python3 tools/cam_check.py 0 20       # fx, a marker at a measured range

Check: about 30 frames a second at 1280x720, and `fx` within a few percent at two ranges (the
lab lens: 932 at 1.00 m, 934 at 0.50 m). Put them in `config.yaml`; measure `cam_xyz` with a
ruler from the Pixhawk's centre to the lens. `rotation_deg` and `cam_xyz` are then confirmed by
the hand-carried observe run of the next section: moving the vehicle toward its nose must make
`fwd` fall, moving it right must make `right` fall, and tilting must change nothing. A wrong
lens offset made the aim point swing 0.3 m during the turn onto the deck heading
(`docs/log.md`, 2026-10-30).

### 4. The deck: the marker layout

The loop flies the camera's geometry, so the marker list in `config.yaml` has to say where the
markers really are, to a centimetre and a degree. Full detail: `docs/lab.md`, "Before the day"
and "Bench check".

1. Print the sheets in `docs/print/` at 100 % (the 100 mm bar on each sheet is the check) and
   fix them to something rigid, every top edge pointing along the carrier's forward direction.
   The 50 mm marker is the aim marker: the lens lands over it, so it goes where the lens must
   end up, between the bars. Other sizes: `tools/print_markers.py`.
2. Write a list for the deck in `config.yaml`: copy `markers_avular_new`, name it, and give each
   marker its `id`, `size`, `x` (forward of the aim marker, m), `y` (left, m), `dz` (face height
   above the aim marker's, negative = lower) and `rot` (its top edge turned from the aim
   marker's, degrees, counter-clockwise positive). A ruler is enough to start.
3. Select it with `MARKERS=<name>` in front of every command. The default list `markers` is the
   simulated deck.
4. Let the camera measure it: the vehicle level on a support about 1 m over the deck, all
   markers in view, props off, no battery needed (`PX4_URL=none` stands in for the autopilot):

       MARKERS=<name> HW=1 LINK=mavlink PX4_URL=none BENCH_ALT=1.0 MISSION=observe MAX_S=20 DETECT_HALF=1 python3 -m landing.run results/layout.csv

   The status line prints `layout <id>: x .. y .. dz .. rot .. (n=..)` per marker: the camera's
   own measurement of the four numbers the list holds. Where they differ from yours by more
   than 2 cm or 2 degrees, put the camera's numbers in. The ruler is the cross-check, not the
   other way round.
5. Check: rerun and read `markers agree on the aim within N cm`. A few centimetres is right;
   tens of centimetres means a marker is turned or an `x`, `y` has the wrong sign.
6. Carry the vehicle by hand at 1 to 2 m over the deck with the autopilot on
   (`PX4_URL=/dev/ttyACM0 MISSION=observe`) and watch `fwd` and `right` as in the camera
   section. Redo 4 and 5 after any rebuild of the deck.

### 5. The lock bars

Two NEMA 17 / TR8x2 axes on an ESP32 with two TMC2209 drivers; parts, wiring and the power-on
order in `hardware/electronics/README.md`, the firmware in `ugv/lock_firmware/` (pins, current,
speed and stroke at the top). Arduino IDE with the Espressif `esp32` board package, board
"ESP32 Dev Module", libraries FastAccelStepper and TMCStepper. Copy `wifi_secrets.example.h`
to `wifi_secrets.h` beside the sketch with the hotspot's name and password (ignored by git) and
upload.

Check: the serial monitor at 115200 prints the driver scan, the driver settings and
`wifi <ip>, udp port 4210`. The board answers the same words on the serial monitor and on UDP:
`home | close | open | stop | a <mm> | b <mm> | v <mm/s> | acc <mm/s2> | i <mA> | scan | diag | ?`.
From the Pi, with the `lk` helper of `docs/lab.md`, `lk ?` answers `A <mm> B <mm> idle` and
`lk close` then `lk open` move both bars. Then the bridge, on any machine with ROS 2 on the
same network:

    python3 -m ugv.lock_node --udp <ip>:4210 --auto      # or --port /dev/ttyUSB0 over USB

Services `/carrier/lock/home`, `/carrier/lock/close`, `/carrier/lock/open` (std_srvs/Trigger),
topic `/carrier/lock/state`; `--auto` opens the bars when the vehicle arms and closes them on
`touchdown` if the landing's last offset was within 12 cm. Check without the drone:
`docs/lab.md`, "The bars without the drone". Power off in the order the electronics notes
give: a stepper unplugged under power destroys its driver.

### 6. The carrier

`ugv/drive_node.py` drives the Avular Origin One round a square with filleted corners, open
loop, from inside the robot's own `user` container. Once: put the robot on the hotspot and copy
the node in (`docs/lab.md`, "Driving the carrier", the exact commands).

Check: `python3 ~/ws/drive_node.py --dry-run` in the container prints the schedule, then one
slow lap with the deck empty, `--odom` recording its path. The square's side must leave 3 m of
straight for the hover and the descent, and `speed/radius` at or below 0.3 rad/s.

The carrier's own computer and its indoor position fix are not built: `ugv/beacon_node.py` has
the simulated source only, and on the vehicle the pilot flies the approach until the markers
are in view. The network: with two ROS 2 machines that do not see each other's topics on the
hotspot, the CycloneDDS peer list in `docs/lab.md` ("The bars without the drone").

### Then: the flight day

`docs/lab.md` from the top: power-on order, three terminals, the pilot's hand-over, the
carrier's start, the stop order, what to write down. The landing itself is one command on the
Pi, numbered by itself as `results/land/c<N>`:

    tools/fly.sh                              # the demonstration's settings; any knob in front overrides (TRACK_S=20 tools/fly.sh)
    MARKERS=<name> tools/fly.sh               # your deck's marker list

It expands to `python3 -m landing.run` with `HW=1 LINK=mavlink PX4_URL=/dev/ttyACM0 EV=1
AUTO_OFFBOARD=1 STATE=ros DETECT_HALF=1`, the demonstration's descent settings and the recorder
on; the top of the script lists the defaults. The first flights on a new vehicle or deck are
`MISSION=observe tools/fly.sh` (the whole pipeline, nothing commanded, on a pilot's flight),
then a landing on a parked deck, then the moving one. With a private data repository cloned at
`~/lab-data` on the Pi every run's logs push themselves (`docs/lab.md`, step 8); without one,
`scp` them at the end of the day (step 9).

## Reference

### Layout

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


### Simulation: run variants

    ./run.sh results/straight/r01.csv              # args: <out.csv> [carrier_yaw_rate] [beacon_sigma_m | -] [p|pi|pid|mpc]
    ./run.sh results/turning/r01.csv 0.15          # carrier turning at 0.15 rad/s
    CARRIER_YAW=3.14159 ./run.sh results/headon/r01.csv   # carrier starting toward the vehicle (1.5708: across its path)
    LINK=ros FIX=ros ./run.sh results/ros/r01.csv  # the full ROS 2 chain: fix over /carrier/fix from ugv/beacon_node.py
    LINK=mavlink ./run.sh results/bench/r01.csv    # MAVLink: no agent, no px4_msgs
    MISSION=velstep ./run.sh results/sysid/v01.csv # plant identification; then tools/sysid_fit.py
    tools/campaign.sh 10 "pid 0.0" "pid 0.15" "pid 0.0 3.14159"   # cells "<law> <yaw rate> [<carrier heading>]", resumable
    tools/score.py results/campaign                # median offset, skids in the capture area, heading
    tools/campaign_figures.py results/campaign docs/figures/approaches

For a presentation clip: `REC_DIR=<dir> REC_FPS=10 ./run.sh ...`, then `tools/banner.py`,
`tools/trajectory_panel.py` and `tools/make_video.sh`. `CHECK=0` keeps ground truth out of the
mission, as every campaign does.

### Knobs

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

### Tools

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

### Results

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


### Troubleshooting

| printed | meaning |
|---|---|
| `no MAVLink heartbeat on /dev/ttyACM0 in 60 s` | the USB link is off: `SYS_USB_AUTO` must be 2, the Pi user in `dialout`, ModemManager disabled |
| `ekf xy INVALID` | the autopilot has no horizontal position: no markers seen yet with `EV=1`, or `EKF2_EV_CTRL` / `EKF2_GPS_CTRL` / `EKF2_HGT_REF` not as above. Offboard will not take velocity setpoints in this state |
| `no answer to the mode request` | the autopilot ignored the command; the ground station's messages pane says why |
| `handing back to the pilot (Altitude mode)` | markers gone for 3 s (hover) or 4 s (descent); take the sticks |
| `camera 0 did not open` | `v4l2-ctl --list-devices` shows the index; `CAM_DEV=<n>` |
| `markers agree on the aim within 36 cm` | a marker is turned or misplaced on the deck: the layout section above |
| `lk` times out | the ESP32 booted before the hotspot was up: power-cycle it with the hotspot screen open; or `--port` over USB |
| `transition not allowed` from the drive node | `X` on the PS4 controller was not pressed |
| `takeoff attempt N not detected` (simulation) | PX4 did not arm; `<run>_px4.log` says why. Leftover processes are killed by `run.sh` itself |
| `python3 -m landing.run` exits at once, nothing printed (Pi) | a damaged git tree after a power cut: `docs/lab.md`, 7b |

The rest of the vehicle's status lines are explained in `docs/lab.md`, "What a line means".

## Credits

The marker handover, a terminal marker at the aim point with larger ones for range, and the
rover-as-carrier concept come from Gupta's earlier work on this project.
