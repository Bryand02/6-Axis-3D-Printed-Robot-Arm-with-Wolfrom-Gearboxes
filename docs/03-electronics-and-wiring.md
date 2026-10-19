# 03 — Electronics & wiring

## The big picture

```
 24V PSU ──┬─→ Octopus Pro "MOTOR-POWER" input
           └─→ Octopus Pro "POWER" input   (see the warning below — BOTH are required)

 Raspberry Pi ──USB cable──→ Octopus Pro

 Octopus Pro "MOTOR0".."MOTOR5" headers ──→ one stepper motor each (J1..J6, in order)

 Raspberry Pi GPIO18 (physical pin 12) ──→ gripper servo signal wire
 5-6V buck converter (from the 24V rail) ──→ gripper servo power (NOT the Pi's 5V)

 Raspberry Pi USB port ──→ USB webcam (optional)
 Raspberry Pi USB port, or Bluetooth ──→ gamepad (optional)
```

## ⚠️ Power: you need BOTH terminal blocks fed

The Octopus Pro has two separate power inputs: `MOTOR-POWER` (feeds the stepper motor coils)
and `POWER` (feeds the board's own logic, including the TMC2209 drivers' control circuitry). If
you only connect `MOTOR-POWER`, the driver logic ends up powered through USB instead — it
browns out every time a motor switches on/off under load, silently resets the TMC2209 drivers
(losing their current/microstepping configuration mid-move), and gives you bizarre intermittent
behavior that's hard to diagnose. **Wire 24V to both terminal blocks.**

The TMC2209 drivers used here tolerate up to 29V, so 24V is a safe, standard choice.

## Motor connector mapping

Connect your 6 stepper motors to the Octopus Pro's `MOTOR0` through `MOTOR5` headers **in
order**, matching the joint numbering used everywhere else in this repo (the kinematics code,
`printer.cfg`, the web app):

| Octopus connector | Joint |
|---|---|
| MOTOR0 | J1 — base |
| MOTOR1 | J2 — shoulder |
| MOTOR2 | J3 — elbow |
| MOTOR3 | J4 — wrist 1 |
| MOTOR4 | J5 — wrist 2 |
| MOTOR5 | J6 — gripper roll (optional — you can skip this motor and run a 5-DOF arm) |

If you wire a motor to the "wrong" connector, nothing breaks — `firmware/printer.cfg` just
needs the `run_current`/`gear_ratio` values on that connector's section to match whichever
physical motor you actually plugged in there (see the comment at the top of that file).

**Motor spins the wrong way?** Don't rewire it — flip the matching `dir_pin` in `printer.cfg`
by adding/removing the `!` prefix (e.g. `dir_pin: PC1` ↔ `dir_pin: !PC1`), then restart Klipper.
Much faster than re-opening the gearbox.

## TMC2209 driver modules

Insert all 6 TMC2209 modules into their `MOTOR0`–`MOTOR5` driver slots, **oriented the way the
board's silkscreen shows** — inserting one backwards is the single most common way to let out
the magic smoke on one of these boards. Double check orientation before the first power-on.

## Raspberry Pi ↔ Octopus Pro

Just a USB cable (the same port Klipper's firmware gets flashed through, see docs/05). Klipper
running on the Octopus Pro shows up on the Pi as a serial device under
`/dev/serial/by-id/usb-Klipper_stm32f446xx_...`.

## Gripper servo

The gripper is **not** wired through the Octopus Pro at all — it's a plain hobby servo (MG996R
or similar) driven directly from the Raspberry Pi:

- **Signal**: servo signal wire → Pi GPIO18 (physical pin 12). Configurable via
  `COBOT_GRIPPER_PIN` in `.env` if you wire it to a different pin.
- **Power**: from a separate 5–6V buck converter stepped down from your main 24V rail — **not**
  from the Pi's own 5V rail/USB power. A servo under load can draw enough current to brown out
  the Pi if it shares the Pi's power supply.
- **Ground**: common ground between the Pi, the buck converter, and the servo.

## Webcam & gamepad (optional)

Both just plug into any USB port on the Raspberry Pi — no special wiring. A generic UVC webcam
that outputs MJPEG natively needs no extra drivers (`software/backend/webcam.py` reads it
directly). A gamepad can be wired USB or paired over Bluetooth from the web app's Control tab
once the backend is running (docs/06); it's read **on the Pi itself**, not by your phone's
browser, so it stays working even if you're controlling the arm from a different device.
