# 02 — 3D printing the arm

All printable parts (frame links, gearbox housings, gears, gripper) are published on
Thingiverse, **not** in this repository:

### 👉 [thing:7423616 — 6-Axis 3D-Printed Robot Arm with Wolfrom Gearboxes](https://www.thingiverse.com/thing:7423616)

Check that listing for the current, authoritative print settings, part list, and quantities —
it's the source of truth for the mechanical design. This page just covers general guidance.

## What's a Wolfrom gearbox, and why print one?

A Wolfrom gearbox is a type of planetary gear reduction that gets a *very* high gear ratio
(this build measures out around 35:1 to 82:1 depending on the joint — see
`firmware/printer.cfg`) out of a compact, single-stage, 3D-printable package. That matters here
because:

- A NEMA17 stepper motor on its own has nowhere near enough torque to hold up an arm segment
  against gravity, let alone move a payload — the gearbox is what makes this project possible
  with cheap, off-the-shelf motors instead of expensive high-torque ones.
- Unlike a simple spur gear reduction, a Wolfrom stage keeps the output shaft coaxial with the
  motor, which is what lets each joint fold into a compact housing instead of needing an offset
  gear train.

The tradeoff: **the exact reduction ratio you get depends on your specific print** (layer
adhesion, your printer's dimensional accuracy, which gears actually ended up in your gearbox).
Tooth-count math gives a theoretical ratio, but docs/06 and the comments in `firmware/printer.cfg`
show how this build measured the *real* ratio on the finished gearbox — plan to do the same
for yours rather than trusting the theoretical number blindly.

## General printing notes

- **Material**: a tough filament (PETG, or a PLA+/"tough PLA" blend) is a safer choice than
  plain PLA for the gears and gearbox housings specifically — they see repeated mesh contact
  stress and PLA can shatter teeth over time. The frame/structural links are less critical and
  plain PLA is usually fine there.
- **Orientation & supports**: gears generally print best flat (teeth pointing up), no supports
  needed on the teeth themselves. Follow whatever orientation the Thingiverse files/images show.
- **Infill**: structural arm segments (base, upper arm, forearm) benefit from higher infill
  (40%+) since they carry bending loads; small gears are mostly fine printed solid or near-solid
  given their size.
- **Tolerances**: if gears mesh too tightly (binding/grinding) or too loosely (excess backlash,
  the output shaft "wiggles" before the motor can move it), that's almost always a printer
  calibration issue (extrusion width / horizontal expansion), not a design issue — dial in a
  calibration cube before committing to printing all six gearboxes.
- Print a **single gearbox first**, assemble and test-turn it by hand, *before* printing all six
  — it's much cheaper to fix a tolerance problem after one failed print than after six.

## Hardware you'll need beyond the printed parts

Check the Thingiverse listing for the exact bill of materials (bearing sizes, screw lengths,
counts) — it will generally include bearings for the gearbox stages and output shaft, and
machine screws to hold housings together and mount motors.
