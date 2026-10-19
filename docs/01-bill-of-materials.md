# 01 — Bill of materials

Printable parts are on Thingiverse ([thing:7423616](https://www.thingiverse.com/thing:7423616)) —
check that listing for exact fastener sizes/counts and print quantities per part. This page
covers everything **else**: the electronics and the motors used in this build.

## Compute & motion control

| Part | Notes |
|---|---|
| Raspberry Pi 4 Model B (2GB+) | Runs Klipper, Moonraker, Mainsail, and this repo's web app, all at once. A Pi 3 will likely be slow; a Pi 5 works fine too, just adjust the OS image you flash. |
| microSD card, 16GB+ | For the Pi's OS. |
| BigTreeTech Octopus Pro (STM32F446 variant) | This is the "brain" that talks to Klipper and drives the motor drivers. **Important:** BTT sells more than one crystal variant of this board — this build and `firmware/printer.cfg` are tuned for the **12MHz crystal** F446 variant. Check yours before flashing (docs/05 shows how). |
| 6× TMC2209 stepper driver modules | One per joint. The Octopus Pro takes these as plug-in modules (not soldered on), in the "MOTOR0"–"MOTOR5" header slots. |
| 24V power supply | Sized for 6 NEMA17 motors running simultaneously — a 24V/10A (240W) supply is a safe starting point; go bigger if you plan to run several joints at max current at once. The TMC2209 drivers used here tolerate up to 29V. |

## Motors & gearboxes (this build)

Six NEMA17 stepper motors, one per joint, each behind a printed reduction gearbox (Wolfrom-style
for the wrist joints, helical for the base/shoulder/elbow in this revision — see the Thingiverse
listing for exactly which housings go with which joint).

| Joint | Motor | Typical run current used here | Why |
|---|---|---|---|
| J1 base | NEMA17, 40mm body | ~1.0–1.15A | Turns the whole arm; moderate load |
| J2 shoulder | NEMA17, 60mm body | ~1.2–1.3A | Carries the most weight/leverage — biggest motor |
| J3 elbow | NEMA17, 40mm body | ~1.1–1.3A | Second-most load-bearing joint |
| J4 wrist 1 | NEMA17, 34mm body | ~0.85A | Wrist, lighter load |
| J5 wrist 2 | NEMA17, 23mm body | ~0.7A | Wrist, lighter load |
| J6 gripper roll | NEMA17, 23mm body | ~0.7A | Optional — the arm works with only 5 motors connected, J6 just won't turn |

**Your exact motors may differ** (resistance, rated current) from what's listed above — docs/07
shows how to safely find the right `run_current` for whatever motors you actually have (don't
just copy these numbers blindly), and docs/06-klipper-config-style notes in `firmware/printer.cfg`
explain how to measure your *actual* gearbox reduction ratio, which is almost never the exact
number tooth-counting math predicts (backlash, printed-gear tolerances).

## End effector & extras

| Part | Notes |
|---|---|
| MG996R servo (or similar hobby servo) | Opens/closes the gripper. Driven directly by a Raspberry Pi GPIO pin (BCM18 / physical pin 12 by default), **not** through the Octopus Pro. |
| 5–6V DC-DC converter (buck converter) | Powers the gripper servo from your main supply — don't power it from the Pi's own 5V rail, a stalled/loaded servo can brown out the Pi. |
| USB webcam (UVC-compatible, MJPEG) | Optional. Gives the web app a live camera view. Any generic USB webcam that outputs MJPEG natively works without extra drivers. |
| USB or Bluetooth gamepad | Optional but recommended — a PlayStation-style controller (DualShock/DualSense) is what the current button mapping assumes (see `software/backend/gamepad_reader.py`); other controllers will mostly work too, buttons will just be labeled differently. |

## Cabling

- Stepper motor cables (4-wire) long enough to reach from each joint to the Octopus Pro, routed
  through/along the arm.
- JST/Dupont connectors matching your Octopus Pro's endstop/servo headers, if you want
  connectors instead of soldering direct.
- A sturdy base/mount to bolt the arm down to — it will try to walk itself off a table if it
  isn't anchored.
