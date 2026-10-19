# 07 — First run and calibration

**Read this whole page before you jog a single joint with real power connected.**

## There are no physical limit switches on this design

Every `endstop_pin` in `firmware/printer.cfg` is commented out on purpose. Klipper has no idea
where "home" is on its own — the web app tracks each joint's angle in software instead, and it
only knows that angle because **you tell it**, once, after power-up.

This matters for two reasons:

1. **Nothing physically stops a joint from being commanded past where it should go.** The only
   thing keeping a joint in a safe range is the software (and your own common sense while
   jogging slowly, the first few times). There is no physical "it can't go further than this."
2. **If the software's notion of the current pose is ever wrong**, every move calculated from
   it will also be wrong — potentially driving a joint into itself, into the table, or into
   another joint.

## Why the gearboxes make this manageable

The Wolfrom gearboxes on this design are **self-locking** (also called non-backdrivable): you
can't turn an output shaft by hand, even with the motor completely unpowered. This is actually
what makes the "no limit switches" approach practical — the arm physically cannot drift out of
position on its own just because a motor lost holding current. Position is only ever lost one
way: **the software's tracked angle no longer matches reality** (after a restart, an emergency
stop, or if a motor actually skipped steps mid-move).

## The "Sync" concept

Open the web app's Control tab. You'll notice a **🔄 Sync** button, and a 3D model of the arm
that you can jog **on screen** independently of the real motors (toggle "Motores reales"
off/on). Here's the mental model:

- The backend keeps a single variable: *"I believe the real arm is at these 6 angles."*
- It refuses to move the real motors until that's set (fresh backend restart, or after an
  emergency stop → it's always wiped, on purpose — see `/api/unsync` in `software/backend/main.py`).
- **Sync** tells it: *"the real arm is physically at whatever pose the on-screen 3D model is
  currently showing, right now."* It doesn't move anything — it's purely a declaration.

So the very first thing you do after assembling the arm and powering everything on:

1. **Build/assemble the arm in the "home" pose**: all joints at what the kinematics code calls
   0° — arm reaching straight up (see the comment in `software/backend/static/kinematics.js`,
   `HOME_REF_ANGLES`). If you can, do this *before* wiring the last gearbox cover on, so you can
   visually confirm each joint is centered.
2. In the web app, with **"Motores reales" switched off**, use **"🏠 Ir a Home"** — this snaps
   the *on-screen model only* to the all-zero pose, without sending anything to the real motors.
3. Visually confirm the real arm actually looks like the on-screen model.
4. Click **Sync**.
5. *Now*, and only now, you can safely switch "Motores reales" on and start jogging for real.

If the real arm and the on-screen model ever disagree (you moved a joint by hand somehow, an
emergency stop happened mid-move, you restarted the backend) — **don't just start jogging**.
Repeat steps 2-4: bring the on-screen model to match the real arm's pose (by eye, using the jog
controls with real motors off), then Sync again.

## First power-on checklist

1. **Low current first.** Before trusting any of the `run_current` values in
   `firmware/printer.cfg` (they're tuned for *this* build's specific motors — see docs/01), it's
   safer to start lower and work up, watching the TMC2209 drivers' temperature by hand (warm is
   fine, hot-to-touch is not — see docs/09 for the real thermal shutdown this project has hit).
2. **One joint at a time, tiny moves, from Mainsail's console** (not the web app yet):
   ```
   MANUAL_STEPPER STEPPER=joint1 MOVE=5 SPEED=5
   ```
   Confirm: did J1 move, and only J1? Did it turn the direction you expected? If a joint spins
   the opposite way from what makes sense, flip the `!` on that joint's `dir_pin` in
   `printer.cfg` and restart Klipper — much easier than re-opening a gearbox. Repeat for
   `joint2` through `joint6`.
3. **Measure your actual gear ratio before trusting the commanded angle.** Printed gears rarely
   hit their theoretical tooth-count ratio exactly (backlash, print tolerances). This build's
   `firmware/printer.cfg` documents the method used to get real numbers:
   - Command a full **output** revolution (not motor revolution) — e.g. for a joint configured
     at a trial ratio of `R:1`, `MOVE=360` moves the *joint* 360° using that ratio.
   - Mark a starting point on the output shaft/joint by eye, run the move, and measure with a
     ruler how far off it landed from the mark (distance in mm, at a known radius from the
     joint's axis).
   - Convert that offset to degrees: `angle_off = (offset_mm / radius_mm) * (180 / π)`.
   - Corrected ratio: `real_ratio = trial_ratio * 360 / (360 - angle_off)`.
   - Repeat over **multiple accumulated revolutions** (e.g. command 10 revolutions instead of
     1) — the position error scales up proportionally while measurement error from your ruler
     stays the same, so you get roughly an order of magnitude more precision.
   - Update `gear_ratio` in `printer.cfg` for that joint, then recompute `velocity`/`accel` to
     match (`velocity = motor_rpm * 6 / gear_ratio`, `accel = velocity / 0.8`) — see the
     comments at the top of `printer.cfg` for worked examples.
4. **Calibrate the gripper's open/close angle.** The `COBOT_GRIPPER_OPEN_DEG` value in `.env`
   depends entirely on how your servo horn is physically mounted — there's no "correct" default.
   Start conservative (a smaller open angle) and increase it from the web app's gripper control
   while watching the real mechanism, rather than guessing a number up front.
5. **Only after all 6 joints move the right direction, and you've sanity-checked at least J1-J3's
   ratios**, move on to controlling it from the web app's Control tab for the first time — and
   even then, jog slowly, from a safe distance, for the first several minutes.

## The web app's built-in safety features

Once you're driving it from the web app rather than raw console commands, a few things are
already handled for you:

- **Collision checking**: moves are checked against a simplified 3D model of the arm before
  they're sent to the motors, in both "simulation" and "real motors" modes.
- **Emergency stop**: the red stop button (and the Circle/B button on a gamepad) sends an
  immediate stop. After one, Klipper needs a firmware restart and the arm needs to be Synced
  again before it'll move — this is intentional (see "Sync" above).
- **Smooth accel/decel ramps** on every move, so a stop or direction change doesn't slam the
  gearboxes.

None of that replaces common sense while you're still calibrating a brand new build, though —
treat the first real session the same way you'd treat the first test print on a new 3D printer.

---

Next (optional): [08 — Remote access](08-remote-access-optional.md), or skip to
[09 — Troubleshooting](09-troubleshooting.md) if something's already not behaving.
