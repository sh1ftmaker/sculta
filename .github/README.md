<h1 align="center">Sculta Mechanisms</h1>

<p align="center">
  <b>Script it, watch it move, print it.</b><br>
  A fork of <a href="https://github.com/wrong-nebula/sculta">Sculta</a> that adds moving parts for FDM 3D printing:
  gears, belts, cams, linkages and flexures, solved and checked before you print.
</p>

<p align="center">
  <img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/differential.png" width="440" alt="Animated render of a 3D-printable bevel differential: the orange cage turns and the yellow pointer turns twice as far">
  <br>
  <sub>A printable bevel differential (<a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/differential.sculta">script</a>). Turn the cage and the pointer turns twice as far.</sub>
</p>

Sculta turns short text scripts into watertight parts quickly enough for AI agents to iterate on.
Upstream Sculta stops at static shapes. This fork adds **`sculta-mech`**, an opt-in crate in which
the script also says how the parts move:

```python
units("mm")
m = 1.5
cd = gear_cd(12, 36, m)
pinion = spur(12, m, 6, bore=1.5)
wheel = spur(36, m, 6, bore=2.5, at=(cd, 0, 0), rot=(0, 0, mesh_phase(12, 36, 0)))
revolute(pinion, at=(0, 0, 0))
revolute(wheel, at=(cd, 0, 0))
gear_pair(pinion, wheel)
drive(pinion, range=(0, 720))
```

`sculta-mech check` solves the motion and reviews it for printing (excerpt):

```text
MECH OK: 2 parts (2 moving), 2 joints, 1 DOF, 1 drive(s), 49 poses
  gear pinion~wheel: 0.333 : 1 (opposite direction)
    contact ratio 1.556
    12 teeth < 17 at 20°: undercut (...); shift=0.3 or more avoids it
    strength (Lewis, petg ...): up to 300 N·mm on 'pinion', 890 N·mm on 'wheel'
  meshing gaps (backlash; print these parts apart ...): pinion x wheel 0.07
```

## What the fork adds

- **Motion in the script.** Joints (`revolute`, `slider`, `ball_joint`, `universal`, `cylindrical`,
  `flexure`) and couplings: spur, helical, bevel, worm and cycloidal gears; belts, chains, racks
  and lead screws; cams, Geneva drives and ratchets. A single solver handles closed-loop linkages,
  planetary carriers and differentials.
- **Checks over the whole motion.** Degrees of freedom, binding, swept collisions between moving
  parts, print clearance, gear contact ratio and undercut, flexure strain in PLA, PETG or TPU, and
  the torque the drive needs against gravity and springs. Any issue gives exit code 1, so an agent
  can loop until `MECH OK`.
- **Friction, PLA on PLA by default.** `friction()` adds Coulomb friction to the checks: the
  drive effort while running and from rest, efficiency, whether a lead screw or worm holds its
  load, and where a slide jams. Coefficients come from a sourced table; printed-on-printed
  sliding values are marked as estimates.
- **Made for FDM.** Print-in-place hinges, ball joints and U-joints that need no supports, snap
  fits, bistable switches and flexure stages. Seats and mounts fit real hardware: 608 bearings,
  M3 screws, NEMA 17 and 28BYJ-48 motors. Every example lists its print settings and assembly
  steps.
- **Useful outputs.** A 3MF of the printed parts that leaves out bought hardware, an animated glTF,
  looping PNG animations like the ones on this page, and SVG paths of traced points.
- **Easy to merge upstream.** Everything lives in one crate. The core `sculta` binaries are
  unchanged apart from a small extension hook in `sculta-lang`.

## Gallery

<table>
  <tr>
    <td align="center" width="33%"><a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/planetary.sculta"><img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/planetary.png" width="260" alt="Planetary gearbox seen from above: sun, three planets and ring gear turning"></a><br><b>Planetary gearbox</b><br><sub>5:1, three planets, fixed ring</sub></td>
    <td align="center" width="33%"><a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/right_angle.sculta"><img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/right_angle.png" width="260" alt="Bevel pinion and wheel meshing at right angles"></a><br><b>Bevel gears</b><br><sub>2:3 at a right angle</sub></td>
    <td align="center" width="33%"><a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/chain_drive.sculta"><img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/chain_drive.png" width="260" alt="Two printed sprockets turning with a roller chain"></a><br><b>Roller chain</b><br><sub>28BYJ-48 stepper, 608 bearing</sub></td>
  </tr>
  <tr>
    <td align="center"><a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/jansen_leg.sculta"><img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/jansen_leg.png" width="260" alt="Theo Jansen walking-leg linkage seen from above, cycling through its stride"></a><br><b>Jansen leg</b><br><sub>closed-loop linkage, traced foot path</sub></td>
    <td align="center"><a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/geneva.sculta"><img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/geneva.png" width="260" alt="Four-slot Geneva drive indexing a quarter turn per driver turn"></a><br><b>Geneva drive</b><br><sub>a quarter turn per driver turn</sub></td>
    <td align="center"><a href="https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/examples/pip_flex_stage.sculta"><img src="https://raw.githubusercontent.com/sh1ftmaker/sculta/main/.github/readme/pip_flex_stage.png" width="260" alt="Print-in-place flexure stage sliding on bending blades"></a><br><b>Flexure stage</b><br><sub>prints in place, no sliding parts</sub></td>
  </tr>
</table>

These six are among the [41 printable examples](https://github.com/sh1ftmaker/sculta/tree/main/crates/sculta-mech/examples),
which cover gears, linkages, cams and ratchets, compliant parts, print-in-place joints and
hardware kits.

## Try it

```bash
git clone https://github.com/sh1ftmaker/sculta && cd sculta
cargo build --release -p sculta-mech
./target/release/sculta-mech check  crates/sculta-mech/examples/planetary.sculta
./target/release/sculta-mech export crates/sculta-mech/examples/planetary.sculta -o planetary.3mf
./target/release/sculta-mech export crates/sculta-mech/examples/planetary.sculta -o planetary.png --frames 36
./target/release/sculta-mech spec    # every function and its defaults
```

## More

- [`sculta-mech` README](https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/README.md):
  how the solver works, everything `check` reports, and its limits
- [Roadmap](https://github.com/sh1ftmaker/sculta/blob/main/crates/sculta-mech/ROADMAP.md)
- [Upstream README](https://github.com/sh1ftmaker/sculta/blob/main/README.md): the Sculta-Pipe
  language, the CLI and the MCP server

## About this fork

This fork tracks [`wrong-nebula/sculta`](https://github.com/wrong-nebula/sculta). The `main`
branch is upstream plus the mechanism work plus this page. `feat/mech-joints` carries the same
work without the fork-only files, ready to offer upstream (which currently accepts issues, not
pull requests). The license is GPL-3.0, the same as upstream.
