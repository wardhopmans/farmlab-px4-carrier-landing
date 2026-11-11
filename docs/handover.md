# Taking this over

Where the project stands on 11 November 2026, what runs on which machine, and the order to do
things in before the first flight on a deck you built yourself. Everything here points into the
four documents that carry the detail: the README (install, knobs, results), `lab.md` (the flight
procedure as flown), `log.md` (what was flown, by date) and `decisions.md` (why, and what is open).

## Where it stands

- The vehicle (Holybro X500, Pixhawk 6C, Raspberry Pi 4, Logitech C920 looking down) lands on the
  Avular Origin One driving a 2.5 m square at 0.2 m/s: 15 landings in 22 hand-overs on the
  demonstration day, 4 November (`log.md`, "the demonstration"; README results table). The lock
  bars close on the landing's own touchdown event and open on arming.
- The launcher `tools/fly.sh` carries the demonstration's settings as its defaults. A flight on
  the vehicle is that one command on the Pi; nothing in `landing/` has to be edited for a flight.
- Simulation (Gazebo Harmonic, PX4 SITL) flies the same code with the lab lens's numbers; some
  400 simulated landings back the control-law choices (`log.md`, `docs/figures/`).
- Not built: the carrier's own computer and its indoor position fix. `ugv/beacon_node.py` has the
  simulated source only; on the vehicle the approach is flown by the pilot until the markers are
  in view, then the script takes over (`lab.md`, "A landing"). The feedforward is off indoors for
  the reason in `decisions.md`, 2026-10-13.
- Open questions, with the evidence for each, are the list at the end of `decisions.md`.

## The machines and the repositories

| what | where | notes |
|---|---|---|
| this repository | `github.com/wardhopmans/farmlab-px4-carrier-landing` | code, docs, CAD, electronics. Cloned on the Pi, the simulation PC and the laptop |
| the lab data repository | private, `farmlab-lab-data`, cloned at `~/lab-data` on the Pi | every flight's `.csv` and `.log`, one folder per day, pushed by `tools/sync_data.sh` after each run (`lab.md`, step 8). `tools/flights_table.py` builds the flights table from it. Ask the previous owner for access |
| the Pi on the vehicle | `x500-pi@172.20.10.10` on the phone hotspot | runs `landing/`; the repo at `~/farmlab-px4-carrier-landing`. Its SD card lost files once after a power cut: `git status` after every power loss, re-clone if it complains (`lab.md`, 7b) |
| the lock controller | ESP32 at `172.20.10.11`, UDP 4210 | firmware `ugv/lock_firmware/`, wiring `hardware/electronics/`. Needs `wifi_secrets.h` with the hotspot's name and password, which is not in git |
| the Avular Origin One | `avular@192.168.192.1` on its own WiFi, `172.20.10.4` on the hotspot | `ugv/drive_node.py` runs inside its `user` container (`lab.md`, "Driving the carrier") |
| the simulation PC | any Ubuntu 24.04 machine | README, "The simulation PC"; `tools/selftest.py` then `./run.sh` |

The autopilot's parameter set is the table in the README ("The autopilot"); export the full set
from QGroundControl before changing anything and keep the file.

## Before your first flight

1. `tools/selftest.py` on the Pi after `git pull`. It checks the geometry, the law and the detector
   without a simulator or a vehicle.
2. Read `lab.md` top to bottom once. The first section is the whole moving-carrier day, command by
   command, with the terminal each goes in and what it must print; the sections after it are the
   reference for each piece.
3. Bench check with props off and no battery: `PX4_URL=none MISSION=observe` (`lab.md`, "Bench
   check"). This is also the layout measurement below.
4. First flights are the pilot's: hovers under the net with `MISSION=observe`, which commands
   nothing and prints what the script would see. Then a static deck, then the moving one.

## Setting up a new deck: the marker layout

The loop flies the camera's geometry, so the marker list in `config.yaml` has to say where the
markers really are, to a centimetre and a degree. The procedure, in full in `lab.md` ("Before the
day" and "Bench check"), is:

1. **Print** the sheets in `docs/print/` at 100 %; the 100 mm bar on every sheet is the check.
   Fix them to something rigid, every marker's top edge pointing along the carrier's forward
   direction. The aim marker is the 50 mm one; the lens lands over it, so place it where the
   vehicle's lens must end up, between the bars.
2. **Write a list** for the deck in `config.yaml`: copy `markers_avular_new`, give it a name, and
   put in each marker's `id`, `size`, `x` (forward of the aim marker, m), `y` (left of it, m),
   `dz` (its face above the aim marker's face, negative = lower) and `rot` (how far its top edge
   is turned from the aim marker's, degrees, counter-clockwise positive). A first guess from a
   photo or a ruler is enough to start.
3. **Select it** with `MARKERS=<name>` in front of every command, `tools/fly.sh` included. The
   default list `markers` is the simulated deck.
4. **Let the camera measure it**: the vehicle level on a support about 1 m over the deck, all
   markers in view, 20 s of

       MARKERS=<name> HW=1 LINK=mavlink PX4_URL=none BENCH_ALT=1.0 MISSION=observe MAX_S=20 DETECT_HALF=1 python3 -m landing.run results/layout.csv

   The status line prints `layout <id>: x .. y .. dz .. rot .. (n=..)` per marker: the camera's
   own measurement of exactly the four numbers the list holds. Where they differ from your list
   by more than 2 cm or 2 degrees, put the camera's numbers in. The ruler is the cross-check,
   not the other way round.
5. **Check the agreement**: rerun, and read `markers agree on the aim within N cm`. A few
   centimetres is right. Tens of centimetres means a marker is turned or its `x`, `y` are
   swapped in sign. A `rot` left at 0 on a marker glued a few degrees turned gives a yaw jerk
   every time the fusion's weight moves between markers.
6. **Carry it by hand** at 1 to 2 m over the deck with `PX4_URL=/dev/ttyACM0` (the autopilot on,
   props off) and watch the offset: move toward the nose and `fwd` falls, move right and `right`
   falls, tilting changes nothing. If tilting moves the offset, `camera.rotation_deg` or
   `vehicle.cam_xyz` is wrong for this vehicle.
7. Redo 4 and 5 after any rebuild of the deck, and the seated check in `lab.md` before every day.

Marker sizes are a trade: the 50 mm aim marker decodes down to 0.27 m with this lens, the 150 mm
one stays in view to about 0.6 m, the big one is for acquisition from 2 to 4 m. `tools/cam_check.py`
measures a new camera's `fx` and decode floor; `tools/print_markers.py` makes sheets of other sizes.

## Changing the vehicle

- Another camera or mount: `camera.*` and `vehicle.cam_xyz` in `config.yaml`, measured as the
  comments there say (`log.md`, 2026-10-30 is what a wrong lens offset does). `rotation_deg` from
  the bench check.
- Other feet: `vehicle.skid_*`, and `hardware/cad/drone/` for the printed ones.
- Another autopilot firmware: keep `px4_msgs` at the same tag if `LINK=ros`; the vehicle flies
  `LINK=mavlink` and does not care.

## Changing the carrier

- The drive pattern: `ugv/drive_node.py` (`--side`, `--radius`, `--speed`, `--laps`, or `--line` for a straight run).
- The bars: stroke, speed and current at the top of `lock_firmware.ino`; `ugv/lock_node.py --auto`
  ties them to the landing's events over ROS 2.
- A carrier that reports its own position: `ugv/beacon_node.py` is the place for the real source;
  the message is a position fix only, by decision of 2026-10-07. With a fix on the vehicle the
  feedforward question in `decisions.md` ("Open") becomes live again.

## Writing it up

Every number in the README's results table and in `log.md` comes from a file in the data
repository or from a simulated campaign that `tools/campaign.sh` reproduces. The figure scripts in
`tools/` are listed in the README; `tools/flights_table.py --tex` is the vehicle's flights table
as the thesis prints it.
