# Arm kinematics

This arm is **not** a standard off-the-shelf kinematic layout (not a pure 6R spherical-wrist
design), so the frontend solves its own inverse kinematics numerically instead of using a
textbook closed-form solution. This page documents the actual geometry those solvers work from,
and shows where to find/regenerate it.

## Source of truth

The real geometry lives in two places, which are kept in sync by design:

- **`../software/backend/static/kinematics.js`** — the `REAL_JOINTS` table: each joint's pivot
  point and rotation axis, used by forward/inverse kinematics (jogging, drawing, painting, the
  TCP-locked orbit mode, etc).
- **`../software/backend/static/models/robot_model.json`** — the same pivot/axis data, plus
  which STL mesh (`models/meshes/*.stl`) belongs to which link and how links parent each other,
  used to animate the 3D model in the web app.

If you modify the physical arm's geometry (different link lengths, a different joint order),
**both** files need to agree, or the on-screen model and the arm's actual kinematics will
disagree with each other.

## Joint table

Coordinates are in millimeters, in the "home" pose (all joint angles = 0°, arm reaching
straight up), origin at the base of J1, Z pointing up. `axis` is the direction a positive angle
rotates around (right-hand rule).

| Joint | Name | Pivot (x, y, z) mm | Rotation axis | Software range |
|---|---|---|---|---|
| J1 | base | (0, 0, 0) | (0, 0, −1) | continuous |
| J2 | shoulder | (39.9, 0, 160.7) | (1, 0, 0) | ±125° |
| J3 | elbow | (39.9, 0, 430.7) | (1, 0, 0) | ±160° |
| J4 | wrist 1 | (39.9, 0, 630.4) | (−1, 0, 0) | ±140° |
| J5 | wrist 2 | (39.9, 0, 692.6) | (0, 0, 1) | continuous |
| J6 | gripper roll | (−17.4, 0, 781.2) | (−1, 0, 0) | continuous |

A positive joint angle is a counter-clockwise rotation looking **against** the axis vector
above (standard right-hand rule). "Continuous" joints have no mechanical stop in this design;
the "software range" limits for J2-J4 are enforced in the web app, not by Klipper itself — see
`docs/07-first-run-and-calibration.md` in the repo root for why there are no physical limit
switches on this build.

The tool (gripper, marker, brush, camera mount, …) attaches at the J6 pivot, offset by however
far that specific tool sticks out — see `toolSpec()` in `software/backend/static/app.js` for how
each tool's offset/axis is defined.

## The diagram

![Arm kinematic chain](arm-kinematics.png)

Colored arrows mark each joint's pivot point and rotation axis (J1 red → J6 purple, matching
the table above), rendered directly from the real 3D model in its home pose — not a hand-drawn
schematic, so it can't drift out of sync with the actual STL/JSON geometry.

**To regenerate this image** (e.g. after changing the arm's geometry): run the backend
(docs/06), then open `render.html` (also in this folder — it's a copy of
`software/backend/static/kinematics-render.html`, which must be reachable alongside
`robotModel.js`/`kinematics.js`/`models/` for it to load) in a browser and take a screenshot of
the canvas, or drive it headlessly with any browser automation tool.
