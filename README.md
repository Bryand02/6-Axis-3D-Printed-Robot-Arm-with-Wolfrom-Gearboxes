# 6-Axis 3D-Printed Robot Arm (Wolfrom Gearboxes)

A 6 degree-of-freedom robotic arm you can 3D print and build at home, controlled from a phone
or laptop through a web app — no extra software to install on the controlling device, it's a
regular website (a PWA) that runs on a Raspberry Pi sitting next to the arm.

| | |
|---|---|
| **Mechanical design (STL files to print)** | [Thingiverse: thing:7423616](https://www.thingiverse.com/thing:7423616) |
| **Brain** | Raspberry Pi 4 running [Klipper](https://www.klipper3d.org/) + a small Python/FastAPI backend |
| **Motor control board** | BigTreeTech Octopus Pro (STM32F446), 6× TMC2209 stepper drivers |
| **Control** | A phone/laptop browser (jog, draw, paint, timelapse camera moves), or a USB/Bluetooth gamepad plugged into the Pi |

<p align="center">
  <img src="docs/images/control-tab.webp" width="49%" alt="Control tab — manual jog, speed/step controls, 3D model of the arm" />
  <img src="docs/images/drawing-tab.webp" width="49%" alt="Drawing tab — the arm draws on a whiteboard surface" />
  <br/>
  <img src="docs/images/painting-tab.webp" width="49%" alt="Painting tab — area fill with a roller/brush tool profile" />
  <img src="docs/images/gcode-tab.webp" width="49%" alt="G-code tab — traces an uploaded G-code path with a pen" />
</p>

> **This repository has everything *except* the printable mechanical parts** (frame, gears,
> gearbox housings — those are STL files, they live on Thingiverse, linked above). What's here
> is: the Klipper configuration that drives the motors, and the full web app (backend + PWA
> frontend) that turns joint angles into something you can jog with a joystick, draw a picture
> with, or use to film a product on a turntable-style camera move.

## What this arm can do

- **Manual control**: jog every joint directly, or move the gripper in straight lines relative
  to the world or to the gripper itself, from a browser or a gamepad.
- **"TCP-locked" orbit mode**: lock the tool tip to a fixed point in space and only change the
  approach angle — useful for inspecting or filming one spot from many angles without ever
  moving the point itself.
- **Drawing**: give it a marker, it draws on a flat surface (text, imported SVG/DXF vectors, or
  freehand strokes), with anti-collision checks before every move.
- **Painting**: swap the marker for a brush, roller, or airbrush tool profile and fill an area.
- **Tripod mode**: mount a phone to the gripper and record smooth camera moves — orbits, dolly
  in/out, pans — around a fixed subject, with adjustable shot duration for slow/timelapse shots.
- **Saved trajectories & "Libre" (freeform) recording**: jog the arm by hand and save the path
  as a replayable sequence.
- Runs fully through [Klipper](https://www.klipper3d.org/) + [Moonraker](https://moonraker.readthedocs.io/)
  + [Mainsail](https://docs.mainsail.xyz/), the same stack most 3D printers use — if you've ever
  set up Klipper before, a lot of this will already look familiar.

## Repository layout

```
firmware/
  printer.cfg             Klipper config: all 6 joints as [manual_stepper]s on an Octopus Pro
software/
  backend/                FastAPI backend + the PWA frontend it serves (static/)
  systemd/                cobot-api.service — runs the backend on boot
docs/                     Step-by-step build & setup guide (start at docs/00-overview.md)
```

## Quick start

Building this from scratch? Follow the guide in order:

1. [docs/00-overview.md](docs/00-overview.md) — how all the pieces fit together, read this first
2. [docs/01-bill-of-materials.md](docs/01-bill-of-materials.md) — everything you need to buy
3. [docs/02-3d-printing.md](docs/02-3d-printing.md) — printing the Wolfrom gearboxes and frame
4. [docs/03-electronics-and-wiring.md](docs/03-electronics-and-wiring.md) — wiring it all up
5. [docs/04-raspberry-pi-os-setup.md](docs/04-raspberry-pi-os-setup.md) — flashing and prepping the Pi
6. [docs/05-klipper-moonraker-mainsail.md](docs/05-klipper-moonraker-mainsail.md) — installing the motion control stack
7. [docs/06-cobot-backend-setup.md](docs/06-cobot-backend-setup.md) — installing this web app
8. [docs/07-first-run-and-calibration.md](docs/07-first-run-and-calibration.md) — safe first moves, measuring your gear ratios
9. [docs/08-remote-access-optional.md](docs/08-remote-access-optional.md) — controlling it from outside your home network (optional)
10. [docs/09-troubleshooting.md](docs/09-troubleshooting.md) — fixes for the problems people actually hit

## ⚠️ Safety first

This is a real machine with real torque, built by hobbyists, not a certified product:

- **Keep hands, hair, and loose clothing clear of the arm while it's powered.** It moves
  without warning as soon as a command reaches it.
- **This design has no physical limit switches.** Joint range is only as safe as the software
  limits you configure (see docs/07) — a bad command or a wrong gear ratio *can* drive a joint
  into itself or into the table. Always test new moves slowly, from a safe distance, with a
  hand near the emergency stop in the web app.
- **Double-check your wiring against docs/03 before powering anything on** — especially motor
  current (`run_current` in `printer.cfg`) against your actual motor's rating, and that the
  Octopus Pro's `POWER` terminal block is fed in addition to `MOTOR-POWER` (TMC2209 driver logic
  browns out and silently resets without it).
- Start with low current / low speed, confirm every joint moves the direction and amount you
  expect (docs/07), *then* increase speed.

## License

[MIT](LICENSE) — build it, modify it, sell what you build with it. No warranty, see LICENSE.
If you build one, a link back here or a Thingiverse "I Made One" is always appreciated.
