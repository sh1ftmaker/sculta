# sculta-mech

Moving assemblies for Sculta: spur, bevel and worm gears, pulleys and belts, racks, lead screws,
cams, Geneva drives, ratchets, levers and linkages (planar and spatial), print-in-place hinges,
dovetail slides, compliant flexures and printed springs. A script builds the parts as usual, declares how
they move, and `sculta-mech` solves the motion, checks it and exports it.

This is an opt-in crate, outside the workspace's default members. Core binaries (`sculta`,
`sculta-mcp`, `sculta-wasm`) are unchanged: the functions below only exist in `sculta-mech`.

```bash
cargo build --release -p sculta-mech
./target/release/sculta-mech check crates/sculta-mech/examples/planetary.sculta
./target/release/sculta-mech export crates/sculta-mech/examples/planetary.sculta -o planetary.glb
./target/release/sculta-mech export crates/sculta-mech/examples/planetary.sculta -o poses.png
./target/release/sculta-mech spec        # the function reference
```

## A first mechanism

```python
units("mm")
m = 1.5
pinion = spur(12, m, 6, bore=1.5)
wheel  = spur(36, m, 6, bore=2.5, at=(gear_cd(12, 36, m), 0, 0), rot=(0, 0, mesh_phase(12, 36, 0)))
revolute(pinion, at=(0, 0, 0))
revolute(wheel, at=(gear_cd(12, 36, m), 0, 0))
gear_pair(pinion, wheel)
drive(pinion, range=(0, 720))
```

```text
MECH OK: 2 parts (2 moving), 2 joints, 1 DOF, 1 drive(s), 49 poses
  joint pinion revolute ground->pinion [tree] travel 0..720°
  joint wheel revolute ground->wheel [tree] travel -240..0° (-0.333x drive)
  motion: full drive path solved
  gear pinion~wheel: 0.333 : 1 (opposite direction)
    teeth 12:36
    contact ratio 1.556
    ...
```

## How it works

- **Bodies are scene parts.** Each named part is one rigid body. Parts without a joint are the
  ground. Lightweight instances (`inst(...)`) and `_helpers` are not bodies.
- **The modelled pose is q = 0.** Every joint value is an offset from the pose the script built,
  so ranges like `range=(0, 90)` read as "from here, up to 90° more".
- **Joints** form a spanning tree from the ground: `revolute`, `slider`, `fixed`, `flexure`,
  `blade_slide`, and the spatial `ball_joint` (3 rotations), `universal` (2) and `cylindrical`
  (turn + slide). A joint that closes a loop (the fourth pin of a four-bar) becomes a constraint.
- **Couplings** add one scalar constraint each: rolling contact for gears and belts (it measures
  angles relative to the line of centres, so planet gears on a carrier work), and linear
  relations for rack and pinion, lead screws and `couple(...)`. Bevel and worm pairs use a crossed
  rolling constraint, each spin measured about its own axis, so they work on moving carriers
  (a differential). Gear ratios come from tooth counts, read from tags that the gear functions
  attach to their faces (or counted from the geometry for other gears, such as core `gear(...)`).
- **Function couplings** move one joint as a function of another: `cam_follower` measures the
  follower's lift from the cam's actual mesh, `geneva` indexes one slot per driver turn, and
  `one_way` (a ratchet or freewheel) follows only forward moves, keeping its state along the path.
- **The solver** is damped least squares (Levenberg-Marquardt) over the undriven joint variables,
  warm-started from the previous pose and subdivided when a step jumps, so linkages stay on their
  assembly branch. Mobility is the number of joint variables minus the rank of the constraint
  Jacobian.
- **Statics.** Flexures, blade slides and printed springs are energy terms (N·mm). After each
  pose is solved, undriven motion settles where they balance, against hard stops at joint ranges.
  The effort to drive the mechanism is the change in stored energy per unit of drive.

## What `check` reports

- degrees of freedom vs drives (under- and over-constrained mechanisms)
- travel of every joint, its rate relative to the drive (and how far the rate swings, as in a
  Cardan joint or a linkage), and range violations
- binding: where a loop can no longer close (a non-Grashof crank, a toggle past dead centre)
- swept interference: every pair of parts that move relative to each other, over the whole drive
  path, plus overlaps in the modelled pose and gaps under the print clearance (default 0.3 mm)
- gears: module and pressure-angle match, centre-distance error, contact ratio, undercut,
  internal tip interference; bevel shaft angle and cone apexes; worm centre distance, mid-plane
  and lead angle (self-locking or back-drivable); planetary assembly (planets on whole-tooth
  angles) and planet tip clearance
- cams: lift, pressure angle, undercut, and that the follower touches the cam and has a spring;
  Geneva index and dwell
- belts: length, wrap angle, teeth in mesh, and the nearest standard GT2 loop with the centre
  distance that closes it
- flexures (pseudo-rigid-body model): outer-fibre strain against a material limit, stress, holding
  torque, the largest safe bend, and how to lengthen or thin the web if it is overstrained.
  Materials: `pla`, `petg`, `abs`, `pp`, `pa12`, `tpu` (typical datasheet values; a screen, not a
  qualification)
- blade slides and springs: stiffness, travel, peak load, strain and the safe range; coils that
  would print fused or close up
- effort: the peak force or torque to drive the mechanism, and the energy stored

`check` exits 0 when there are no issues, 1 when there are, and 2 on errors. `--json` prints the
report as JSON.

## Exports

| Output | What you get |
|---|---|
| `-o out.glb` | The scene with a keyframed glTF animation of the drive path. Full-turn drives loop; others play forward and back. Flexure webs bend as slices; open belts are drawn. |
| `-o out.png` | A grid of poses (`--poses 6 --view iso --size 360`) from one fixed camera. |
| `-o out.3mf` (`.stl`, `.obj`, `.step`, `--static .glb`) | The modelled pose for printing, with each flexure web, blade and spring unioned into the parts it joins. |

## Print-in-place notes

- `pip_hinge(...)` makes the two leaves of a knuckle hinge with 45° cone pins that print without
  support; both leaves print flat with `gap=` everywhere.
- Gears default to a backlash of 0.1 mm + 0.04·m: good for gears printed apart. For gears printed
  in place, raise `backlash=` until `check` stops listing them as tight.
- Flexures and springs should bend in the XY plane (axis `"z"`), never across layers.
- `check` lists meshing gaps separately: those are backlash, which is fine for gears printed
  apart. Raise `backlash=` above the print clearance to print a gear train in place.
- `screw_nut(..., along=)` keeps its thread in phase with the rod at that height, so a nut can be
  modelled (and printed) on the rod.

## Limits

- Crossed helical, cycloidal and non-circular gears are not built in yet; `couple(a, b, ratio=)`
  covers any fixed ratio.
- Cam followers translate along a line through the cam axis; swinging followers, slots and other
  general contacts are not modelled. The follower is held on the cam (no lift-off).
- Statics are quasi-static: no inertia, friction or gravity. Ratchets switch on the drive's
  direction, without pawl geometry.
- `bore=` is a radius, like Sculta's own `gear()` and `cyl()`.

See [ROADMAP.md](ROADMAP.md) for the mechanisms and solver capabilities planned next.

## Design

The crate plugs into `Sculta-Pipe` through `sculta_lang::ext`, a small registry that the
interpreter consults only after every built-in and every `def` macro. A function in this crate can
therefore never change the meaning of a script that already runs, and if a future Sculta release
adds a built-in of the same name, the built-in wins. `swing_clear` and `slide_clear` use the call
shape proposed in `contribute/craftsmanship.md`; `helix=` follows the helical-gear proposal in
wrong-nebula/sculta#466.
