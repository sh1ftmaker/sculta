# sculta-mech

Moving assemblies for Sculta, made for people with FDM 3D printers: spur, helical, bevel, worm,
crossed-helical and cycloidal gearing, pulleys, belts and chains, racks and lead screws, cams,
Geneva drives, ratchets and detents, linkages (planar and spatial), print-in-place hinges, ball
joints and universal joints, snap fits, flexures, printed springs, bistable switches, bearing seats,
motor mounts, couplers and a marble-run kit. A script builds the parts as usual, declares how they
move, and `sculta-mech` solves the motion, checks it (including whether it will print and
assemble) and exports it: an animation, pose sheets and a print-ready 3MF.

This is an opt-in crate, outside the workspace's default members. Core binaries (`sculta`,
`sculta-mcp`, `sculta-wasm`) are unchanged: the functions below only exist in `sculta-mech`.

```bash
cargo build --release -p sculta-mech
./target/release/sculta-mech check crates/sculta-mech/examples/planetary.sculta
./target/release/sculta-mech export crates/sculta-mech/examples/planetary.sculta -o planetary.glb
./target/release/sculta-mech export crates/sculta-mech/examples/planetary.sculta -o poses.png
./target/release/sculta-mech spec        # the function reference
```

## Examples

Every script in [`examples/`](examples) is a printable object: its header gives material, layer
height, orientation (no supports), which parts print in place and which print apart, the hardware
to buy (M3 screws, 608 bearings, 5/8 mm shafts, NEMA 17 or 28BYJ-48 motors, 16 mm marbles), and
how to assemble it. Each one passes `check` and exports a 3MF.

| Area | Examples |
|---|---|
| Gears | `planetary`, `drivetrain`, `right_angle`, `differential`, `screw_lift`, `shifted_pinion`, `crossed_helical`, `cycloidal` |
| Linkages | `fourbar`, `coupler_curve`, `jansen_leg`, `hoeken_straight`, `pantograph`, `scotch_yoke`, `crank_slider`, `whitworth`, `quick_return`, `toggle_clamp`, `cardan` |
| Intermittent and one-way | `cam_lifter`, `geneva`, `ratchet`, `pip_ratchet_wrench`, `pip_click_dial`, `dog_winch` |
| Compliant and snap | `flexure_lever`, `blade_stage`, `pip_flex_stage`, `dovetail_slide`, `spiral_knob`, `pip_bistable_toggle`, `snap_buckle` |
| Print-in-place joints | `pip_hinge`, `pip_ball_arm`, `pip_universal_joint` |
| Hardware and kits | `oldham_drive`, `belt_idler`, `chain_drive`, `marble_lift` |
| Friction | `screw_jack`, `drawer_slide`, `drivetrain` |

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

## More function groups

- **Gear drives.** `spur(..., shift=)` and `ring_gear(..., shift=)` cut profile-shifted teeth;
  place the mate at `gear_cd(z1, z2, m, shift=(x1, x2))`. Every gear pair reports a Lewis strength
  screen for its printed material (allowable torque per gear against `gear_pair(..., torque=)` or
  the drive effort) and whether the tooth tips are wide enough to print. `crossed_helical` drives
  skew shafts; `cycloid_disc`, `cycloid_ring`, `cycloid_output` and `cycloid_pair` build a
  cycloidal reducer and check for loops, cusps, hole fit and balance.
- **Linkages.** `fourbar(...)` and `linkage(kind, scale=)` (Chebyshev, Hoeken, Watt,
  Peaucellier–Lipkin, Jansen, Klann, pantograph) build stacked, M3-pinned printable links with their
  joints, a drive and a trace. For every loop of four parallel revolutes `check` reports the
  Grashof class, transmission-angle range (`linkage_config(warn=, error=)`), dead centres, toggles
  and time ratio; sliders get stroke and quick-return ratio. `trace(part, point=)` records any
  point's path.
- **Loads and contact.** `gravity()` weighs moving parts from volume, material density and printed
  fill (`mass()` overrides); `force()` and `torque()` add loads. `rubber_band()` pulls two points
  together and hangs slack when shorter than its rest length: give the strip's size (a natural-rubber
  law) or a measured N/mm, and `check` reports its length, stretch and pull and where it goes slack
  (see `rubber_switch`). Undriven joints settle where springs
  and loads balance, and `check` reports what the drive must push, hold back and hold at the end.
  `slot()` lets a pin ride a straight, polyline or arc slot (`slot_cut()` makes it); running off the
  end is an error. `engage()` is a dog clutch; `advantage()` reports mechanical advantage (a toggle
  clamp's clamping force). An event timeline (ratchet engage/hold, stops, slot ends, Geneva and cam
  phases, engagement, dead centres) is located by bisection and included in `--json`.
- **Print-in-place parts.** `ratchet_wheel` + `pawl` and `detent` + `detent_arm` build wheels with
  flexure-sprung pawls or arms, and `click()` makes them follow the teeth. `snap_hook` sizes flat
  cantilever snaps (Bayer's formulas). `bistable` is a double-cosine snap-through switch (h/t ≥
  2.31). `flex_parallel` builds single or folded parallelogram stages. `ball_socket` and
  `ujoint_cross`/`ujoint_yoke` print ball joints and Cardan joints in place without supports.
- **Friction.** `friction()` turns on quasi-static Coulomb friction: PLA on PLA unless the parts'
  materials say otherwise, or `pair=`, `mu=`, `static=`, `lubricated=true`, `drag=`; `mu=`/`pin=`
  per joint or coupling; `drive(at=)` for an off-centre push. `check` then gives each drive's
  effort with and without friction, the effort to start from rest and at the top of the μ band,
  efficiency, whether the load back-drives it when released, worm and screw efficiency both ways
  with self-locking by the friction-angle test, what rubs most, and an error where it jams (a
  slide pushed more than L/(2μ) off its centre line). Coefficients come from a sourced table with
  ranges; no one has measured printed-on-printed sliding friction, so those values are estimates.
  See `screw_jack`, `drawer_slide` and `drivetrain`.
- **Standard hardware.** `bearing_seat`, `bushing`, `motor_mount`, `shaft`, `coupler` (clamp or a
  working Oldham), `crank_handle`, `sprocket`/`chain`, belt profiles `gt3`, `htd3m`, `htd5m`, `mxl`,
  `t2.5`, `t5`, and a marble kit (`marble_track`, `archimedes_screw`, `funnel`), with every
  dimension from a cited table; anything unpublished is asked for. Motors, steel shafts, bearings
  and marbles are drawn and collision-checked but left out of print exports, and `check` lists them
  as hardware to buy.

Run `sculta-mech spec` for every function and its defaults.

## Exports

| Output | What you get |
|---|---|
| `-o out.glb` | The scene with a keyframed glTF animation of the drive path. Full-turn drives loop; others play forward and back. Flexure webs bend as slices; open belts are drawn. |
| `-o out.png` | A grid of poses (`--poses 6 --view iso --size 360`) from one fixed camera. Moving parts without a material get filament colours, fixed parts grey, bought hardware steel. |
| `-o out.png --frames N` | A looping animated PNG (APNG) of the drive path (`--seconds 3 --view iso --size 360`). Full-turn drives loop; others play forward and back. Browsers and GitHub READMEs play it. |
| `-o out.3mf` (`.stl`, `.obj`, `.step`, `--static .glb`) | The modelled pose for printing, with each flexure web, blade and spring unioned into the parts it joins; bought hardware left out. |
| `-o path.svg` / `-o path.csv` | The paths of `trace()` points over the drive, 1:1, with fixed pivots marked (`--samples N`, default 360). |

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

- Statics are quasi-static: no inertia; friction is Coulomb with a constant μ (no speed, heat,
  wear or stick-slip), and dovetail wedging is not modelled. Forces are constant world forces;
  only moving parts get mass.
- Rubber bands run straight between their two points (no wrapping round parts, no friction on the
  hooks) and give back all the energy put in: real rubber loses some, creeps, ages, and stiffens
  past about 3x its rest length. The default stiffness is a typical figure for natural rubber; hang a
  weight on your band and use `k=` when the force matters.
- Cam followers translate along a line through the cam axis and stay on the cam (no lift-off);
  slots carry the pin's centre point, without pin radius or side play.
- `engage()` locks at whatever relative angle it meets: dog count and alignment are not modelled.
- Linkage builders lay links flat in the XY plane; time ratios and dead centres need full-turn
  drives. Traced paths export to SVG/CSV, not into the glTF.
- Gear strength is a Lewis screen (no speed factor, wear or heat); material limits are typical
  datasheet values, a screen and not a qualification.
- Gear trains print apart at the default backlash; raise `backlash=` above the print clearance to
  print them in place.
- `bore=` is a radius, like Sculta's own `gear()` and `cyl()`.

See [ROADMAP.md](ROADMAP.md) for the mechanisms and solver capabilities planned next.

## Design

The crate plugs into `Sculta-Pipe` through `sculta_lang::ext`, a small registry that the
interpreter consults only after every built-in and every `def` macro. A function in this crate can
therefore never change the meaning of a script that already runs, and if a future Sculta release
adds a built-in of the same name, the built-in wins. `swing_clear` and `slide_clear` use the call
shape proposed in `contribute/craftsmanship.md`; `helix=` follows the helical-gear proposal in
wrong-nebula/sculta#466.
