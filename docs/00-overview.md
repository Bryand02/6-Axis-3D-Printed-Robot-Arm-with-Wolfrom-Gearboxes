# 00 — Overview: how this all fits together

Before you start buying parts or printing anything, it helps to understand the three layers
this project is made of. They're independent pieces of software talking to each other over the
network, all running **on the Raspberry Pi** that sits next to the arm:

```
 Your phone/laptop browser
          │  (plain HTTP — it's just a website)
          ▼
 ┌────────────────────────────────────────────┐
 │  Raspberry Pi                               │
 │                                              │
 │  Cobot web app (this repo, software/backend)│
 │   - serves the PWA (the website you control  │
 │     the arm from)                            │
 │   - does inverse kinematics (turns "move the │
 │     tool tip here" into 6 joint angles)      │
 │   - talks to Moonraker to move the motors    │
 │   - reads a gamepad plugged into the Pi      │
 │   - drives the gripper servo directly        │
 │        │ HTTP API                            │
 │        ▼                                     │
 │  Moonraker  (API server for Klipper)         │
 │        │                                     │
 │        ▼                                     │
 │  Klipper  (the actual firmware/motion        │
 │   planner — same software 3D printers use)   │
 │        │ USB serial                          │
 └────────┼─────────────────────────────────────┘
          ▼
   BigTreeTech Octopus Pro board
   (6× TMC2209 stepper drivers, one per joint)
          │
          ▼
   6 stepper motors + Wolfrom/helical gearboxes
   (the arm itself)
```

**Why Klipper, if this isn't a 3D printer?** Klipper is really a very good general-purpose
stepper motor motion planner (acceleration ramps, microstepping, smooth multi-axis sync moves)
that happens to be built for 3D printers. It has a `kinematics: none` mode exactly for projects
like this one: you define each joint as its own independent `[manual_stepper]` and drive them
directly, instead of using Klipper's built-in Cartesian/CoreXY math. All the *arm-specific* math
— "given these 6 joint angles, where is the gripper in 3D space", and the reverse, "I want the
gripper at this point, solve for 6 joint angles" — is **not** in Klipper at all. It lives in
this repo's frontend, in `software/backend/static/kinematics.js`, and that's the file that
actually knows the arm's geometry (where each joint pivots, which way each axis points). If your
printed arm has different link lengths than this design, that's the file you'd need to adjust.

**Why a web app instead of a phone app?** No app store, no install, works on literally anything
with a browser (old phone, laptop, tablet), and updating it is just editing a file on the Pi —
no rebuild/resubmit cycle. The gamepad is read **on the Raspberry Pi itself** (not by the
browser), specifically so you can control the arm from a phone's browser over WiFi while a USB
or Bluetooth gamepad stays plugged into the Pi — see the note at the top of
`software/backend/gamepad_reader.py` if you're curious why.

## The build, in order

1. **Print** the mechanical parts (frame, gearbox housings, gears) — docs/02.
2. **Wire** motors, drivers, power supply, gripper servo, and optionally a webcam/gamepad to a
   Raspberry Pi + Octopus Pro — docs/03.
3. **Set up the Pi**: flash an OS image, enable SSH — docs/04.
4. **Install Klipper, Moonraker, and Mainsail** on the Pi, flash the Octopus Pro, drop in this
   repo's `printer.cfg` — docs/05.
5. **Install this repo's web app** (the actual arm controller) on the Pi — docs/06.
6. **First moves and calibration**: there are no physical limit switches on this design, so the
   very first time you power it on matters — read docs/07 before touching a joystick.
7. *(Optional)* set up remote access so you can control the arm from outside your home network
   — docs/08.

Every doc after this one assumes you're working **on the Raspberry Pi**, either with a keyboard
and monitor plugged directly into it, or over SSH from another computer.
