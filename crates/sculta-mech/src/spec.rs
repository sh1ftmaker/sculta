//! The compact function reference printed by `sculta-mech spec`.

pub const SPEC: &str = r#"sculta-mech: Sculta-Pipe functions for moving assemblies (lengths in model units; angles in degrees)

PARTS (return solids; take at=, rot=, z0= like built-ins; bore= is a radius, as in gear() and cyl())
  spur(z, m=1, h=5m, bore=0, pa=20, backlash=, dflat=, helix=0, herringbone=false)  involute spur/helical gear on Z, centred
  ring_gear(z, m=1, h=5m, rim=2.5m, pa=20, backlash=)    internal gear (teeth inward)
  rack(n, m=1, h=5m, back=2m)                             teeth along +X from x=0, pitch line y=0, tips toward +Y
  bevel_gear(z, mate, m=1, face=, bore=, shaft=90, pa=20, backlash=, dflat=, back=1.5m, phase=0)
                                                          cone apex at the origin, body below on -Z, axis +Z;
                                                          turn the mate onto its shaft: rot=(0, shaft, 0)
  worm(m=1, starts=1, d=10m, length=4πm, bore=, hand="right", pa=20, phase=0)   thread along Z, centred
  worm_wheel(z, m=1, starts=1, worm_d=10m, h=5m, bore=, hand="right")   helical wheel for that worm
  screw_rod(d, pitch=max(0.2d,1.5mm), length, starts=1, flank=30, hand="right", bore=0)   Z from 0 to length
  screw_nut(d, pitch, length, od=d+8mm, gap=0.25mm, along=0, ...)   nut that fits the rod; `along` = where on
                                                          the rod it sits, so threads line up
  dovetail_rail(length, w=10mm, neck=0.6w, h=0.6w)        rail along +X from 0, base on z=0
  dovetail_carriage(length, w, neck, h, gap=0.3mm, wall=2mm)   carriage that rides that rail
  cam(base_r, lift, rise=(0,120), fall=(180,300), law="cycloidal"|"harmonic"|"345"|"linear",
      roller=0, h=6mm, bore=0, dflat=)                    disc cam about Z cut for a follower on +Y
  geneva_wheel(n, c, pin_r=2.5mm, h=5mm, bore=, gap=0.3mm)   n-slot wheel on Z; place its driver at (c,0,0)
  geneva_driver(n, c, pin_r=2.5mm, h=5mm, plate=3mm, bore=, gap=0.3mm)   pin crank and locking disc
  pulley(z=20, belt="gt2", h=7mm, bore=, dflat=, flange=1mm) | pulley(belt="round", d=, cord=3mm)
  link(l, w=8mm, t=4mm, hole=3.2mm, holes=[0,l])         bar along +X with rounded ends, centred on z=0
  pin(d=3mm, l=10mm, head=2d, head_h=d/2)                 headed pin along +Z
  pip_hinge(l=40mm, d=6mm, knuckles=5, gap=0.3mm, w=2.5d, t=2mm, side=0|1)
                                                          print-in-place hinge leaf; axis = X through the origin;
                                                          side 1 folds up about +X
HELPERS (return numbers)
  gear_cd(z1, z2, m, internal=false)      centre distance
  mesh_phase(za, zb, angle=0, rot_a=0, internal=false)
                                          rotation (deg) for gear b placed at `angle` from gear a so teeth interleave
  tooth_phase(z, angle)                   rotation putting a tooth on `angle`
  belt_len(r1, r2, c, crossed=false)
  bevel_phase(za, zb, rot_a=0)            rotation for gear b of a bevel pair so teeth interleave
  bevel_angle(z, mate, shaft=90)          pitch cone half-angle
  worm_cd(z, m, worm_d=10m)               worm to wheel centre distance
  worm_phase(starts, hand)                rotation for the worm turned onto X on the +Y side of the wheel
  gear_train(ratio, stages=2, min=12, max=60)   best tooth counts for a reduction; notes "12:48 then 12:57"
  gear_train_z(ratio, k, ...)             k-th tooth count of that train (driver, driven, driver, driven)
  geneva_cd(n, a)                         centre distance for crank radius a
JOINTS (q = 0 is the pose you modelled; parent omitted or "ground" = fixed world)
  revolute(child, parent, at=(x,y,z), axis="z"|(dx,dy,dz), range=(lo,hi), name=)
  slider(child, parent, axis="x"|(..), at=, range=(lo,hi), name=)
  fixed(child, parent, at=)
  flexure(child, parent, at=, axis=, l=, t=, w=, dir=(..), material="petg", range=, slices=8)
      compliant hinge: a web of length l (along dir, parent to child), thickness t, width w (along axis)
      is generated between the parts; checked for strain with the pseudo-rigid-body model
  blade_slide(child, parent, axis="x", l=, t=, w=, n=2, spacing=, dir=, material="petg", range=)
      compliant slide: n parallel blades of length l bend so the child translates along axis
  ball_joint(child, parent, at=)          3 rotations about `at`
  universal(child, parent, at=, axis=, axis2=)   Cardan cross: parent pin `axis`, child pin `axis2` (square)
  cylindrical(child, parent, at=, axis=)  turns about and slides along axis
SPRINGS (printed; stiffness, strain and load are checked; the solver settles free motion where they balance)
  zigzag_spring(a, b, at_a=, at_b=, coils=6, width=8mm, t=0.8mm, h=4mm, normal=, material="petg", name=)
  spiral_spring(hub, rim, at=, axis="z", r_in=, r_out=, turns=3, start=0, t=0.8mm, h=4mm, material=)
COUPLINGS (one scalar constraint each; members are parts or joint names)
  gear_pair(a, b, z=(za,zb))              parallel-axis gears, external or internal (ring); teeth read from tags
  belt(a, b, r=(ra,rb), crossed=false)    pulleys from pulley() need no r=
  rack_pair(pinion, rack, r=)             rack on a slider; r = pinion pitch radius (read from tags)
  gear_pair(a, b) also takes bevel pairs (any shaft angle) and worm + wheel; their placement is checked
  lead_screw(screw, nut, lead=)           nut advances `lead` per turn (signed by hand; read from screw_rod)
  cam_follower(cam, follower, roller=0, flat=false, dir=)   follower slider rides the cam's actual shape
  geneva(driver, wheel)                   intermittent indexing, one slot per driver turn
  one_way(a, b, ratio=1)                  ratchet / freewheel: b follows a's forward moves only
  couple(a, b, ratio=, offset=0)          joint b = ratio * joint a + offset (user units)
MOTION
  drive(joint, range=(lo,hi), cycles=)    input motion; cycles=n swings lo->hi->lo n times; default: the first
                                          joint over its range or one turn. Undriven joints settle where springs
                                          balance and stop at their range ends
  mech_config(clearance=0.3mm, samples=48, frames=72, seconds=4)
QUERIES (print a line and return the minimum clearance)
  swing_clear(a, b, origin=(x,y,z), axis=, deg=, tol=0)   a swings about the axis; b fixed
  slide_clear(a, b, dir=, dist=, tol=0)
CLI
  sculta-mech check model.sculta [--samples N] [--json]     DOF, binding, collisions, gear/belt/flexure/spring
                                                             checks, rate ranges, input effort
  sculta-mech export model.sculta -o out.glb                 animated glTF (loops; ping-pongs non-periodic drives)
  sculta-mech export model.sculta -o poses.png [--poses 6 --view iso --size 360]
  sculta-mech export model.sculta -o print.3mf               modelled pose; flexures, blades and springs unioned
                                                             (also .stl/.obj/.glb static)
"#;
