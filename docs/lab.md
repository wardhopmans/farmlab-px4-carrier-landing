# Flying in the lab

The vehicle is the Holybro X500 with a Pixhawk 6C (PX4 1.15.4), a Raspberry Pi 4 (Ubuntu 24.04,
the repo at `~/farmlab-px4-carrier-landing`) and a Logitech C920 looking down; the Pi talks to the
autopilot over USB. The laptop, the Pi and the carrier's ESP32 share one phone hotspot, and the
laptop reaches the Pi over ssh. The autopilot's parameters and the installs are in the README;
what the flights so far found is in `log.md`.

## The moving-carrier landing, start to finish

Every command, in order, with the terminal it goes in and what it should print. Addresses on
the phone's hotspot: Pi `172.20.10.10`, lock controller `172.20.10.11`, Avular `172.20.10.4`.
Done once before (not repeated here): the Avular joined the hotspot and `drive_node.py` was
copied into its container ("Driving the carrier" below).

### 0. Power on, in this order

1. Phone: Personal Hotspot on, and leave its screen open until every device has joined.
2. Avular: power button 1 s; wait for solid green corner lights (1 to 2 min); twist out both
   red stop buttons; PS4 controller on, wait for its solid blue light.
3. Lock: motor cables plugged in; pack connected through the fuse; ESP32 onto its power bank.
4. Vehicle: battery in, placed on the deck with the markers out of the camera's view. Do not arm.

### 0b. Once, 4 November: the autopilot's frame no longer turns with the deck

In QGroundControl, Vehicle Setup, Parameters: `EKF2_EV_CTRL` from 15 to **11**, then reboot the
autopilot. The Pi then feeds the position along the autopilot's own north and east
(`EV_FRAME=ned`, the default since this commit) and the heading comes from gyro and
magnetometer. Before the first landing: the seated and layout checks as always, then a hover
and a landing on the parked deck (c1's flight) to see the hold is as quiet as before. To go
back: `EKF2_EV_CTRL` 15 and `EV_FRAME=deck tools/fly.sh`.

### 1. Terminal A, the robot

    ssh -A avular@172.20.10.4                     # password: the robot's
    docker exec -it user /bin/bash
    python3 ~/ws/drive_node.py --dry-run          # prints: square 3.0 m, fillet radius 1.0 m, ...

Park the carrier by hand at the start of a straight with 20 s of straight ahead of it (4 m at
0.2 m/s). Press `X` on the controller. Leave this terminal at the prompt; the drive command
comes in step 5.

### 2. Terminal B, the Pi, the lock

    ssh x500-pi@172.20.10.10
    cd ~/farmlab-px4-carrier-landing && git pull
    lk() { python3 -c "import socket,sys; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.settimeout(2); s.sendto(' '.join(sys.argv[1:]).encode(),('172.20.10.11',4210)); print(s.recv(256).decode())" "$@"; }
    lk ?                                          # prints: A <mm>  B <mm>  idle   (a timeout: see "Talking to the bars")
    lk open                                       # only if the bars are not at 0.0 mm
    python3 -m ugv.lock_node --udp 172.20.10.11:4210 --auto        # or --port /dev/ttyUSB0 with the ESP32 on the Pi's USB

The node stays running: it opens the bars when the vehicle arms and closes them on touchdown,
but only if the landing's last offset was within 12 cm (`--close-within`); a landing beside the
bars leaves them open and prints why, and `lk close` is then yours. With a weak hotspot the
ESP32 on the Pi's USB cable (`--port`) is the steadier link.

### 3. Terminal C, the Pi, the flight

    ssh x500-pi@172.20.10.10
    cd ~/farmlab-px4-carrier-landing
    tools/fly.sh                                  # the demo's settings are its defaults; prints: [fly] run c<N>, then one line a second

Only after a change to the deck, run the layout and seated checks first ("Bench check" below).

### 4. The pilot

Arm (the script prints `armed: takeoff reported to the carrier`, the bars open), take off in
Altitude mode, hover over the parked deck at about 2 m with the markers in view. After two
seconds of markers the script prints

    [run] markers for 2 s while hovering at 2.0x m: requesting OFFBOARD
    [px4] mode request accepted
    [run] OFFBOARD at 2.0x m: tracking, then descending

Hands off the sticks from here; the Offboard switch takes the vehicle back at any moment.

### 5. Terminal A, start the carrier, on that line

    python3 ~/ws/drive_node.py --side 2.5 --radius 0.8 --speed 0.2 --laps 0    # the demo's square
    python3 ~/ws/drive_node.py --line 4.2 --speed 0.2                           # or one straight of 4.2 m, 21 s

The descent begins only once the hover has settled: 4 s after the hand-over at the earliest,
and then only when the offset has stayed under 15 cm for 1 s (`SETTLE`, `SETTLE_S`); unsettled
for 40 s it hands back instead of descending. A corner during the descent (`TURN_HOLD=10`: the
deck's heading turning faster than 10 deg/s; a corner of the square is 13, a straight 0 to 1)
holds the height between 0.9 and 0.6 m with the loop closed and resumes 0.3 s after the deck
is straight again; higher up the frame is wide enough to descend through a corner; a deck that
keeps turning is committed to after 20 s. At 0.6 m the last part is committed to only once the
offset to the aim marker is within 8 cm (`COMMIT`), held there otherwise, same cap. The
descent runs at 0.33 m/s (`DESCENT`), so the last 0.6 m takes 1.8 s. On the demo's square
(straights 4 s, corners 6 s at 0.2 m/s) 15 of 22 hand-overs landed on 4 November. A
turning deck turns the autopilot's frame and its heading snaps in every fillet (log,
3 November), which is where the deck was lost on 3 November. On the 5 x 5 m floor that is a
line, not the square; with `TRACK_S=5` the descent starts 5 s after the hand-over and the
vehicle is down with the deck still moving. It prints `control mode USER`, then the segment.
Terminal C prints `descending at 0.25 m/s`, then `on the deck ... disarming` and `TOUCHDOWN`,
and the bars close. Park the carrier with 4 m of floor ahead of it before step 4.

### 6. Stop, in this order

    Ctrl-C in terminal A                          # robot halts and hands its mode back
    Ctrl-C in terminal C                          # closes the recording
    lk open   (terminal B, after Ctrl-C of the lock node, or from any shell with lk defined)

### 7. Write down, every time

Per start: the hand-over height and the outcome (landed / handed back / pilot took over).
The skid position is the camera's last offset in the CSV: seated, the chain reads the aim
point within 2 cm (bench check), so no ruler is needed and the bars may close at once.
The run's files are `results/land/c<N>.csv`, `.mjpeg`, `.log`. A false start that should not
count: `tools/drop_last.sh` deletes the last run of the series, on the Pi and in the data
repository, and the next `fly.sh` reuses its number.

### 7b. The Pi's SD card

The Pi lost files once after its power was pulled (4 November: an empty `landing/run.py`, a
damaged git store). Shut it down with `sudo poweroff` before the power goes. If a tree is
damaged (`git status` complains of empty objects, `python3 -m landing.run` exits at once with
nothing printed): clone afresh beside it and move the results across:

    cd ~ && git clone git@github-labdata:wardhopmans/farmlab-px4-carrier-landing.git fresh
    mv ~/farmlab-px4-carrier-landing/results ~/fresh/ && mv ~/farmlab-px4-carrier-landing ~/farmlab-broken && mv ~/fresh ~/farmlab-px4-carrier-landing
    cd ~/farmlab-px4-carrier-landing && python3 tools/selftest.py

The Pi pulls and pushes GitHub as the account WardsData through `~/.ssh/labdata` (a
collaborator on both repositories); `origin` of the code repository points at the
`github-labdata` host alias for that reason.

### 8. The logs leave the Pi by themselves

With a private data repository cloned at `~/lab-data` on the Pi, `fly.sh` copies every run's
`.csv` and `.log` into `<repo>/<date>/` and pushes after each run; a failed push is kept for
the next one and never affects a flight. Set up once:

    ssh-keygen -t ed25519 -f ~/.ssh/labdata -N ""          # on the Pi; add ~/.ssh/labdata.pub as a deploy key
    printf 'Host github-labdata\n  HostName github.com\n  IdentityFile ~/.ssh/labdata\n' >> ~/.ssh/config
    git clone git@github-labdata:<account>/farmlab-lab-data.git ~/lab-data
    git -C ~/lab-data config user.email pi@farmlab && git -C ~/lab-data config user.name "x500 Pi"

(with write access on the deploy key). Anyone with the repository then has every flight's log.

### 9. End of the day, on the laptop, without the data repository

The logs are small, the recordings are hundreds of megabytes a flight; copy the logs for every
run and a recording only by name, for the runs worth keeping:

    scp "x500-pi@172.20.10.10:farmlab-px4-carrier-landing/results/land/*.csv" "x500-pi@172.20.10.10:farmlab-px4-carrier-landing/results/land/*.log" ./lab_2026-11-03/
    scp x500-pi@172.20.10.10:farmlab-px4-carrier-landing/results/land/c3.mjpeg ./lab_2026-11-03/

If a step refuses: `transition not allowed` from the drive node means `X` was not pressed;
`no MAVLink heartbeat` means the vehicle's USB is not up; `lk` timing out means the ESP32 booted
before the hotspot was ready (power-cycle it with the hotspot screen open). A static-carrier
landing is the same without terminal A.

## Before the day

- Markers from `docs/print`, printed at 100 % (the 100 mm bar on every sheet is the check), fixed
  to a rigid board: paper lifts and spins in the downwash. Laid out as `docs/print/layout.png`,
  every marker's top edge pointing along the carrier's forward direction. Marker positions and
  sizes are `markers:` in `config.yaml`; a real deck with other positions changes those lines only.
  Another deck is another list: `MARKERS=markers_avular_new` in front of the command selects the carrier's
  three-marker layout with the 270 mm sheet (`markers_avular` is the earlier two-marker one); `dz` on a marker is its face height relative to the aim marker's (metres, negative = lower); `rot` on a marker
  says how far its top edge is turned from forward.
- `tools/selftest.py` on the Pi after a `git pull`.
- The pilot's switches (RadioLink AT9S Pro): Offboard on switch 5, the mode switch on channel 7
  (Manual, Altitude, Position), kill on 9, arm on 10. The switch behind a channel is set in the
  transmitter's BASIC MENU, AUX-CH; the kill moved to switch F on 3 November after the
  original broke. After any change: props off, arm, flip, the motors must stop. Taking the vehicle back from Offboard: switch 5 up and down
  again (the switch is edge-triggered and already "off" after an automatic hand-over), or the
  mode switch to Altitude or Position.

## Bench check, props off

With no battery on the vehicle, `PX4_URL=none` stands in for the autopilot: a level
attitude at `BENCH_ALT` metres (default 1.0), so the camera's measurements can be checked
without powering the flight controller. Set `BENCH_ALT` to the height the vehicle is held at.

The drone carried by hand over the board at 1 to 2 m, nose along the layout's forward:

    HW=1 LINK=mavlink PX4_URL=/dev/ttyACM0 MISSION=observe MAX_S=600 python3 -m landing.run results/obs/bench1.csv

One line a second: the markers in view with their pixel sizes, the offset to the aim point in NED
and in the body frame (move toward the nose and `fwd` falls; move right and `right` falls; tilting
changes nothing), the deck's heading relative to the nose, and `markers agree on the aim within N cm`.
A few centimetres is right; 36 or 63 cm means a marker is turned on the board. `MISSION=observe`
commands nothing, in the air too: it is the way to watch the pipeline on a pilot's flight.

After any rebuild of the deck, measure the layout before flying: the same observe run, the
vehicle level on a support about 1 m over the deck with all markers in view, 20 s. With the
aim marker in view the line also prints `layout 5: x .. y .. dz .. rot .. (n=..)` per marker,
the camera's own measurement of each marker's centre relative to the aim marker's along the
deck and to its left, its face height, and how far its top edge is turned from the aim
marker's in degrees, averaged over the run. Those are the `x`, `y`, `dz`, `rot` of the marker
list in `config.yaml`; update them when they differ from the config by more than 2 cm or
2 degrees, then rerun and check the agreement line. A `rot` left at 0 for a marker glued a few
degrees turned is a step in the deck heading, and a yaw jerk of the vehicle, every time the
weight moves between markers. The ruler is the cross-check, not the other
way round: the loop flies the camera's geometry.

    MARKERS=markers_avular_new HW=1 LINK=mavlink PX4_URL=none BENCH_ALT=1.0 MISSION=observe MAX_S=20 DETECT_HALF=1 python3 -m landing.run results/layout.csv

## A landing

Terminal 1 on the Pi, only when the carrier's bars take part (the ESP32's address is on its serial
monitor at boot):

    python3 -m ugv.lock_node --udp <ip>:4210 --auto

Terminal 2 on the Pi, before arming. `tools/fly.sh` runs the line below with the lab's
standing settings and numbers the run itself (the next free `results/land/c<N>`), so every
start, failed ones included, keeps its own files; a knob in front overrides its default
(`TRACK_S=20 tools/fly.sh`, `FF=1 tools/fly.sh`), and `tools/fly.sh m` starts another series.
The full line, for when something else is wanted:

    N=1; STATE=ros TRACK_S=20 REC=results/land/l$N.mjpeg HW=1 LINK=mavlink PX4_URL=/dev/ttyACM0 MISSION=land EV=1 AUTO_OFFBOARD=1 MAX_V=0.5 MAX_S=900 python3 -m landing.run results/land/l$N.csv 0 - pid

`0 - pid` are the carrier yaw rate (unused on the vehicle), the beacon noise (default) and the
law. On the vehicle `FF` and `CUTOFF` default to 0: no feedforward, the loop closed to the last
decode. `MISSION=hover` with the same line holds over the aim point for ever instead of
descending; a board dragged on a cord then tests the following. `YAW_HOLD=1` keeps the hand-over
heading instead of turning onto the board's.

1. The script waits for the autopilot's heartbeat, the first position and the first frame, then
   prints a status line a second: phase, height, `OFFBOARD` or `pilot`, the markers with their
   pixel sizes, the offset `e`, the command `u`, and `ekf xy valid` or `INVALID`.
2. The pilot arms with the markers out of view, takes off in Altitude mode and hovers over the
   board between 1.5 and 2.5 m; over a moving deck, follow it at 1.8 to 2 m (lower, the
   loop's lag walks the markers out of the frame before the integrator has caught up).
   `tools/fly.sh` numbers every start by itself; with the full line, count `N` up on every
   start, failed attempts included, or the files are overwritten. With `EV=1` the markers become the autopilot's position source,
   and `ekf xy valid` appears once they are seen.
3. Hand-over: after two seconds of markers near the nadir (offset under 0.35 times the height),
   above 0.8 m, vertical speed under 0.3 m/s and a valid position, the script prints `requesting
   OFFBOARD` and the autopilot's answer. The pilot's switch does the same by hand. The request is
   not repeated until the markers have been lost and found again.
4. In Offboard the phase is `track`: the vehicle holds over the aim point for `TRACK_S` seconds
   and turns onto the board's heading at no more than 60°/s (`control.yaw_rate_dps`). Then `descend` at `DESCENT` m/s (0.33 with `fly.sh`, 0.25 in every simulation campaign), closed on
   the camera all the way down; the 50 mm marker decodes to about 0.27 m.
5. Markers lost: in `track`, three seconds without them hands the vehicle back to the pilot in
   Altitude mode. In the descent the last command plus the measured exit rate carries the vehicle
   for 2.5 s; lost higher than 0.5 m it climbs to look for a bigger marker; after four seconds it
   hands back.
6. On the deck the markers leave the frame at leg height and the height stalls: the script
   disarms (`on the deck ... disarming`), prints `TOUCHDOWN`, publishes `touchdown`, and the bars
   close. The autopilot's own land detector does not fire indoors (its velocity dead-reckons
   without markers), so the Pi's rule is the only disarm.
7. Stop the script with Ctrl-C; that closes the recording. Open the bars by hand:

       ros2 service call /carrier/lock/open std_srvs/srv/Trigger

The pilot's switch overrides everything at any moment: leaving Offboard returns the script to
`manual`, where it streams what it would command and waits for the next hand-over.

## What a line means

| printed | meaning |
|---|---|
| `no MAVLink heartbeat on /dev/ttyACM0 in 60 s` | the USB link is off: `SYS_USB_AUTO` must be 2, the Pi user in `dialout`, ModemManager disabled |
| `ekf xy INVALID` | the autopilot has no horizontal position: no markers seen yet with `EV=1`, or `EKF2_EV_CTRL` / `EKF2_GPS_CTRL` / `EKF2_HGT_REF` not as in the README. Offboard will not take velocity setpoints in this state |
| `no answer to the mode request` | the autopilot ignored the command; the ground station's messages pane says why |
| `pilot took over` | the Offboard switch went off, by hand or by a failsafe |
| `handing back to the pilot (Altitude mode)` | markers gone for 3 s (hover) or 4 s (descent); take the sticks |
| `camera 0 did not open` | `v4l2-ctl --list-devices` shows the index; `CAM_DEV=<n>` |
| QGroundControl `Preflight Fail: Kill switch engaged` | switch 9 |

## Talking to the bars directly

The ROS 2 services go through the node. When the node is not running, or the bars disagree with
what the board believes, send the firmware's own words over UDP. Define this once per shell on
the Pi (`lk ?` prints the two positions and `idle`/`moving`):

    lk() { python3 -c "import socket,sys; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.settimeout(2); s.sendto(' '.join(sys.argv[1:]).encode(),('172.20.10.11',4210)); print(s.recv(256).decode())" "$@"; }

    lk ?        # positions, and idle or moving
    lk diag     # per driver: current, microsteps, open or shorted coils, over-temperature
    lk open     # both bars to 0 mm;  lk close  drives them to the stroke
    lk a -10    # one bar to a target in mm, negative is toward open: the way out of a wrong count
    lk stop     # halt both and drop the drive current, so the bars can be moved by hand
    lk home     # declare the CURRENT position to be open (0 mm)

ALWAYS `lk ?` first. The board knows only a count, so `open` and `close` are safe only when that
count matches reality. If the bars are closed and `?` reports `0.0 mm`, do not `home`: walk them
out with `lk a -10`, `lk b -10` and larger negative targets until both sit at their open stop,
then `home`. On the laptop the same words go over the serial monitor at 115200, which needs no
network, and the BOOT button on the board opens the bars with no computer at all.

## The bars without the drone

The chain end to end from the Pi, the drone's part played by hand. Terminal 1 as above; it logs
`lock bars: A 0.0 mm  B 0.0 mm ..., auto on`, or `no answer` when the board is not reachable
(`ping <ip>`; an iPhone hotspot needs "Maximize Compatibility" for the ESP32's 2.4 GHz). Then,
with the bars pushed to their open position, since `home` declares the current position as open:

    ros2 service call /carrier/lock/home std_srvs/srv/Trigger
    ros2 service call /carrier/lock/close std_srvs/srv/Trigger
    ros2 service call /carrier/lock/open std_srvs/srv/Trigger
    ros2 topic pub --once /landing/phase std_msgs/msg/String "{data: touchdown}"   # closes; a repeat does nothing
    ros2 topic pub --once /landing/phase std_msgs/msg/String "{data: takeoff}"     # opens
    ros2 topic echo /carrier/lock/state                                            # positions twice a second

If two ROS 2 machines do not see each other's topics (a phone hotspot may block multicast
discovery), give each the other's address, on both machines with the addresses swapped, after
`sudo apt install ros-jazzy-rmw-cyclonedds-cpp`:

    cat > ~/cyclonedds.xml <<'XML'
    <CycloneDDS><Domain><Discovery><Peers><Peer address="<other machine>"/></Peers></Discovery></Domain></CycloneDDS>
    XML
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds.xml" >> ~/.bashrc

## The detection rate

Flight a13 ran the loop at 17 Hz but the detector at 10.9 frames a second, and the
simulation needs about 20 on a moving carrier. `tools/pi_timing.py` prints where each
frame's time goes on the Pi. Three things raise the rate: the camera's JPEG bytes are decoded
straight to grey, the recorder stores those bytes untouched (`REC=<file>.mjpeg`), and
`DETECT_HALF=1` in front of the flight command searches a half-size frame and refines the
corners at full size. Flight c1 (2 November) with the old drawing recorder ran at 16.3
detections a second against 28.7 on the bench without it: decoding and re-encoding every
frame on a second core still took the detector past the 33 ms frame period. The stored
recording is drawn afterwards:

    python3 tools/draw_rec.py lab_<date>/land/l1.mjpeg lab_<date>/land/l1.csv     # on the PC -> l1_drawn.avi

`REC_DRAW=1` draws live and writes an `.avi` for a showcase, at the old cost. After a flight
the rate is in the CSV: distinct `det_t` values a second over the tracking phase. The second halves every marker's detection range (the
50 mm marker from about 2.6 m to 1.3 m), which costs nothing in the descent and a few
centimetres at the hover, where the larger markers carry the aim point. It is a compromise
for this companion computer, not a design choice: leave it off wherever the computer can
search the full frame at 20 Hz. Before flying with it, an observe run at 1.0 m and 1.6 m
with it off and then on must report the same marker sizes and offsets.

## Driving the carrier

For a landing on a moving carrier the Avular Origin One drives itself, open loop, round a
square with filleted corners: four straights at a set speed joined by quarter-circle arcs.
The robot's interface (Avular's Origin One documentation, avular-robotics.github.io/origin_one,
confirmed on the lab's robot 2026-11-02): it takes `geometry_msgs/Twist` on
`/robot/cmd_vel_user` once its control mode is USER, granted through
`/robot/cmd_vel_controller/set_control_mode` and handed back through `.../reset_control_mode`;
the topic is not listed until the mode is granted. The PS4 controller decides whether it is:
`O` is manual drive on the sticks, `X` releases the robot to velocity scripts. Press `X`
before starting the node, or it answers "transition not allowed".

The node runs on the robot's own computer, inside its `user` container (ROS 2 Humble,
`origin_msgs` present, you are `user` in `~/ws`; `/data/user` on the robot is NOT visible
inside it). The robot's own WiFi is `Origin <serial>`, address `192.168.192.1`; once, from
there, put it on the lab's hotspot beside the Pi, the lock and the laptop (it keeps both
networks and remembers the hotspot):

    ssh -A avular@192.168.192.1                                        # password avular unless changed
    sudo avular connectivity enable_client_mode -s <SSID, spaces escaped with \\> -p <password>
    ip -4 addr show wlan0 | grep inet                                  # its address on the hotspot from now on
    mkdir -p /data/user/farmlab

Getting the node there goes through the Pi (the robot cannot open a session to the Pi; the
Pi can to the robot). On the Pi, after `git pull`, then on the robot:

    scp ugv/drive_node.py avular@<robot>:/data/user/farmlab/                        # on the Pi
    docker cp /data/user/farmlab/drive_node.py user:/home/user/ws/drive_node.py     # on the robot
    docker exec -it user /bin/bash                                                  # into the container

Inside the container:

    python3 ~/ws/drive_node.py --dry-run                                               # prints the schedule, drives nothing
    python3 ~/ws/drive_node.py --side 3 --radius 1 --speed 0.2 --laps 1 --odom ~/ws/lap_test.csv   # first lap: slow, deck empty
    python3 ~/ws/drive_node.py --side 5 --radius 1 --speed 0.3 --laps 2 --odom ~/ws/carrier_1.csv  # the landing

`--odom` records the robot's own odometry (`/robot/odom`) while it drives, the carrier's path
to lay next to the landing's log; `docker cp user:/home/user/ws/carrier_1.csv /data/user/farmlab/`
on the robot brings it out, and the Pi's `scp` takes it home.

Three numbers set the geometry. The straight must be long enough for the hover and the
descent, about 3 m at 0.3 m/s with `TRACK_S=5`, so `side >= 2*radius + 3`. The yaw rate in
the fillets is `speed/radius`; keep it at or below 0.3 rad/s, the fastest turn the
simulation campaigns covered. And hand over to Offboard on a straight, not in a corner.

The node sends a zero command and hands the mode back on Ctrl-C, on a kill, and on a
dropped SSH session, so the robot stops when the node does. The controller's stop and the
two red buttons on the robot cut it at any time, and the robot does not drive without its
remote transmitter in contact. From a laptop instead of the robot, Avular's Zenoh bridge
(`zenoh-bridge-ros2dds -m client -e tcp/<robot>:7447`, CycloneDDS, a ROS_DOMAIN_ID different
from the robot's) joins the laptop to the same topics, but `origin_msgs` must then be built
on the laptop for the mode request.

## After the flight

    scp -r x500-pi@<pi>:farmlab-px4-carrier-landing/results ./lab_<date>

Per run: `lN.csv`, one row per loop tick (20 Hz) with the phase, the marker used and its pixel
position and size, the offset `e_n e_e e_d`, the feedforward `vc_*`, the command `u_*`, height,
yaw, the EKF velocity, the estimated deck heading; the ground-truth columns are `nan` on the
vehicle. `lN_contact.json` records the height at disarm. `lN.mjpeg` is the camera's own frames
(`tools/draw_rec.py` draws the detections on them), `lN.log` the terminal output. The autopilot's own log (the
ulog with the EKF's story) comes from QGroundControl, Analyze, Log Download. `tools/score.py`
needs ground truth and is for simulated runs; a lab run is read from its CSV.
