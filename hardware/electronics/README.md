# Platform electronics

The carrier's lock drive as built (November 2026). The firmware is `ugv/lock_firmware/`,
the procedure to talk to it is `docs/lab.md` ("Talking to the bars directly"), and the
thesis section is written from this file.

## Parts

| part | spec | count | role |
|---|---|---|---|
| ESP32 development board | WiFi, USB | 1 | controller; fed from a USB power bank |
| TMC2209 driver module | BigTreeTech V1.3, 0.11 Ω sense | 2 | one per axis; current set over UART |
| Stepper motor | NEMA 17, 0.41 N m, 1.7 A | 2 | one per lock bar, on a TR8x2 lead screw (2 mm lead) |
| Battery | Tattu 4S LiPo, 3700 mAh, 14.8 V, XT60 | 1 | motor supply |
| Fuse holder, in-line, 5x20 mm | with a slow 1.6 A glass fuse | 1 | on the pack lead; also the manual disconnect |
| Electrolytic capacitor, 100 µF | across the supply rails at rows 12 and 21, one beside each driver | 2 | buffers the drivers' chopping against the pack lead |
| Breadboard, 17 cm | | 1 | carries the controller, the modules and the decoupling |
| USB power bank | 5 V | 1 | controller supply, separate from the motors |

The bench prototype ran the motors from a 24 V 5 A mains adapter (DC jack 5.5/2.1 mm); the
moving platform runs them from the pack, whose leads take the adapter's holes at the top of the
right-hand power strips (red rows 2-3, blue rows 4-5). Endstop modules were bought and are not used: the
firmware keeps the bar position in flash and homes against the mechanical stop.

## Wiring

`breadboard_wiring.svg` is the board as built, hole by hole, with the wire list (drawn by the author, 4 November 2026), `breadboard_wiring.png` the same for viewing here; the table is the signal view of the same thing.

![the breadboard as built](breadboard_wiring.png)

| signal | ESP32 pin | note |
|---|---|---|
| STEP A, DIR A | 16, 17 | |
| STEP B, DIR B | 18, 19 | axis B inverted in software |
| EN (both drivers) | 21 | active low |
| UART RX | 23 | to the drivers' one-wire bus directly |
| UART TX | 22 | through 1 kΩ to the same bus |
| driver A address 3 | MS1 and MS2 to 3.3 V | |
| driver B address 1 | MS1 to 3.3 V, MS2 to GND | |
| override | 0 (BOOT button) | press: open; press while open: close |

Both drivers' logic (VIO) is the ESP32's 3.3 V. The motor supply (VM) is the pack through the
fuse; its negative joins the controller's ground, so the step, direction and UART signals
share one reference. Motor phases go from the module's 2B 2A 1A 1B pins to the motor cable.

## Settings in the firmware

900 mA RMS (about half the motors' rating), 16 microsteps, SpreadCycle; 1600 microsteps per
mm; 12 mm/s, 200 mm/s²; 95 mm stroke open to closed, measured on the carrier 2026-10-27.
`v <mm/s>`, `acc <mm/s2>` and `i <mA>` change them at run time; `diag` prints the drivers'
state; `?` the positions.

## Power on, power off

Motors connected before the pack; the pack through the fuse; the controller last (its WiFi
needs the hotspot up first). Pack disconnected before a motor is unplugged: a stepper
unplugged under power destroys a TMC2209. The controller on its own supply keeps the position
count through a motor-rail brown-out.

![the board on the carrier, pack and fuse](photo_pack.jpg)

![the board](photo_breadboard.jpg)
