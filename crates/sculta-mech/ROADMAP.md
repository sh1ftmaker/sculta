# sculta-mech roadmap

## Ships in this change

- **Extension hook** in `sculta-lang` (`sculta_lang::ext`): opt-in crates register `Sculta-Pipe`
  functions that run after every built-in and macro. Core binaries register nothing.
- **Parts:** involute `spur` (helical and herringbone), `ring_gear`, `rack`, GT2 and round-belt
  `pulley`, `link`, `pin`, print-in-place `pip_hinge` leaves; helpers `gear_cd`, `mesh_phase`,
  `tooth_phase`, `belt_len`.
- **More parts:** `bevel_gear` (Tredgold back cone, any shaft angle), `worm` and `worm_wheel`,
  `screw_rod` and `screw_nut` (threads in phase at any height), `dovetail_rail` and
  `dovetail_carriage`, `cam` (cycloidal, harmonic, 3-4-5, linear laws; roller offset),
  `geneva_wheel` and `geneva_driver`; helpers `bevel_phase`, `bevel_angle`, `worm_cd`,
  `worm_phase`, `geneva_cd`, and the gear-train finder `gear_train` / `gear_train_z`.
- **Joints:** `revolute`, `slider`, `fixed`, `flexure` (pseudo-rigid-body), `blade_slide`
  (parallel-blade compliant slide), and spatial `ball_joint`, `universal`, `cylindrical`, in trees
  and closed loops.
- **Springs:** printed `zigzag_spring` and `spiral_spring`, with stiffness, strain and print checks.
- **Couplings:** parallel-axis gears (external, internal, planetary), bevel and worm pairs (crossed
  rolling, on moving carriers too), open and crossed belts, rack and pinion, lead screw (signed by
  hand), linear `couple(...)`, `cam_follower`, `geneva`, and `one_way` (ratchet / freewheel).
- **Solver:** damped least squares with warm starts and step subdivision; mobility from the
  constraint Jacobian's rank; binding detection; multi-variable joints; function couplings (C1);
  one-way state and hard stops (C4, simplified); quasi-static energy with settling of undriven
  motion and input effort (C5).
- **Drives:** one-way ranges or oscillating `cycles=`.
- **Second round (merged from per-area branches):**
  - *Gear drives:* profile shift with working centre distance, Lewis strength screen and tip-land
    check, crossed helical gears, cycloidal reducer parts and coupling.
  - *Linkages:* `fourbar` and `linkage` presets (Chebyshev, Hoeken, Watt, Peaucellier–Lipkin,
    Jansen, Klann, pantograph), Grashof class, transmission angle, dead centres, time ratios,
    `trace` with SVG/CSV export; Scotch yoke, crank-slider and Whitworth examples.
  - *Loads and contact:* gravity with printed-fill masses, forces, torques and tension-only rubber
    bands (natural-rubber strip law or a measured rate) in the statics,
    drive effort along the path, pin-in-slot contact, `engage` windows (dog clutch),
    `advantage`, an event timeline located by bisection.
  - *Print-in-place parts:* ratchet wheel and pawl with `click`, snap hooks, detents, bistable
    switch, parallelogram flexure stages, ball sockets, Cardan cross and yokes.
  - *Hardware:* bearing seats and bushings, motor mounts, shafts, clamp and Oldham couplers,
    crank handles, sprockets and chains, six more belt profiles, marble track, Archimedes screw,
    funnel.
  - *Examples:* every example is a printable object with print settings, hardware and assembly
    notes in its header.
- **Checks:** DOF vs drives, joint travel and range limits, swept interference between every pair
  of relatively moving parts, print clearance, gear geometry (module, pressure angle, centre
  distance, contact ratio, undercut, internal interference), belt length and standard GT2 loops,
  flexure strain/stress/torque for six printable materials, bevel/worm placement, worm lead angle,
  planetary assembly and planet clearance, cam pressure angle, undercut and contact, Geneva dwell,
  spring and blade strain, input effort, rate ranges.
- **Queries:** `swing_clear` and `slide_clear` (the craftsmanship blueprint's signatures).
- **Outputs:** animated glTF (springs and blades bend), pose filmstrip PNG, print-ready
  3MF/STL/OBJ/STEP with flexure webs, blades and springs unioned.
- **Examples:** four-bar crank-rocker, planetary gearbox, gear → belt → rack drivetrain, compliant
  lever, print-in-place hinge, right-angle bevel drive, bevel differential, worm and lead-screw
  lift, dovetail slide with a return spring, blade-flexure stage, spiral-sprung knob, Cardan
  joint, cam and roller follower, Geneva drive, ratchet, rubber-band flip switch.

## Roadmap: more mechanisms

Effort: S ≈ ≤3 days, M ≈ 1–2 weeks, L ≈ multi-week/research. Value = how often agent-built contraptions need it.
Call syntax is illustrative; names follow the crate's `revolute`/`slider`/`couple`/`drive` calls. Refs [Rn] at the end.
Solver capabilities C1–C5 are defined under "Solver capabilities" below.

**Printable defaults (to read from the active `sculta-print` profile once it exposes them):** FDM print-in-place gap 0.30 mm
(≈0.25 floor, ≥0.4 free-running), resin 0.2–0.3, SLS ≥0.5 [R1–R3]; gears m ≥ 1 (1.5–2 best on a 0.4 nozzle), α 20–25°,
0.1–0.2 mm flank offset per gear [R4]; springs, snaps and flexures bend in the XY plane, never across layers [R5]; prefer
PETG/PA/PP to PLA for anything that flexes (creep); horizontal pins use 45° cones or teardrops; on a vertical axis a thread or
worm flank overhangs 90° − flank angle, so use ≥25–30° or the 45° print profile.

Items marked **(done)** ship in this change, in the simpler form noted.

### Next (the solver already supports these)

Existing joints + gear/belt/rack/lead-screw/linear couplings. Fixed non-parallel shafts = two revolutes + a linear coupling.

- **Gear-train synthesiser** **(done: `gear_train`, one or two stages, not yet coaxial)** — `train_for(ratio=60, stages<=3, z=8..60, coaxial=true, m=1.5)` → tooth sets by integer
  factorisation, coaxial m(z1+z2)=m(z3+z4), clock motion work 12:1. Checks: ratio error, undercut, envelope. S · high.
- **Planetary checks, compound/Wolfrom, gear bearing** **(done: assembly and planet-clearance checks)** — `planetary(sun=12, planet=18, ring=48, n=3, stages=2)`,
  `gear_bearing(od=50, h=15)` (herringbone print-in-place [R6]). Checks: (zs+zr)/n ∈ ℤ, zp+2 < (zs+zp)·sin(π/n),
  zr = zs+2zp or matched by shift [R7]. S · high.
- **Profile shift + printed-gear strength** **(done)** — `spur(..., shift=0.3)`; checks: undercut-free z_min vs shift, Lewis
  σ = Ft/(b·m·Y) vs a derated material allowable ("unchecked" without a table entry), tip land ≥ 2 extrusion widths. S · high.
- **Bevel/mitre gears** **(done)** — `bevel_gear(z=16, mate=32, m=1.5, face=8, shaft=90, bore=5)`: virtual spur profile (zv = z/cos δ)
  swept to the apex (Tredgold back cone). Checks: tan δ1 = sinΣ/(z2/z1+cosΣ), face ≤ min(R/3, 10m), undercut on zv, apexes
  coincide [R8]. Print back face down. Coupling: linear (ratio), parallel-axis rolling not needed. M · high.
- **Worm + wheel** **(done: non-throated wheel)** — `worm(m=1.5, starts=1, d=16, length=30, pa=25)`, `worm_wheel(z=30, m=1.5, starts=1, worm_d=16)`.
  Ratio z/starts, tan γ = starts·m/d, η = (cos αn − μ tanγ)/(cos αn + μ cotγ), self-locking γ < atan(μ_min) (μ=0.15 →
  γ < 8.5°) [R9]. A non-throated wheel (helical spur, helix γ) prints support-free; keep throated wheels for SLS/resin. M · high.
- **Crossed helical** **(done)** — `crossed_helical(z1=12, z2=24, mn=1.25, helix1=45, shaft=90)`: β1+β2 = Σ,
  a = mn/2·(z1/cosβ1 + z2/cosβ2), ratio z2/z1 (not the diameter ratio). Reuses `helix=`. S · med.
- **Cycloidal drive** **(done as parts + `cycloid_pair`; no single-call builder or eccentric helper)** — `cycloid_drive(pins=12, R=25, pin_d=5, e=1.2, out_pins=6, out_d=5, discs=2)` → disc (pins−1 lobes),
  pin ring, eccentric, output plate. Kinematics: internal rolling + linear coupling disc↔output; ratio −(pins−1) [R10].
  Checks: e·pins/R < 1, pin radius < min profile curvature (no cusp), output hole = out_d + 2e + gap, two discs at 180°. M · high.
- **Differentials** **(done: bevel, as an example)** — `differential(kind="spur"|"bevel", m=1.5, side=16, spider=10)`; q_L + q_R = 2·q_carrier. S · med-high.
- **Linkage toolkit** **(done; traces export to SVG/CSV, not glTF)** — `fourbar(ground=40, crank=10, coupler=35, rocker=30, point=(20,8))`,
  `linkage("chebyshev"|"hoeken"|"watt"|"peaucellier"|"jansen"|"klann"|"pantograph", scale=)` (Jansen's ratios [R11]).
  Checks: Grashof class (s+l ≤ p+q), transmission angle ≥ 40–45° over the cycle, dead-centre/branch flips, coupler-curve
  trace to SVG/glTF [R12]. S–M · high.
- **Slider-crank family** **(done: Scotch yoke, Whitworth, crank-slider, toggle clamp)** — Scotch yoke, Whitworth quick-return, toggle clamp; a straight slot = a hidden sliding block
  (revolute + slider). Toggle: 2–5° past dead centre against a hard stop, mechanical-advantage curve. S · med.
- **Shaft and actuator interfaces** **(done; beam coupler not built)** — `shaft(d=5, flats=1|2|"hex")`, `coupler(d1=5, d2=8, kind="clamp"|"oldham"|"beam")`,
  `motor_mount("nema17"|"28byj48"|"n20"|"sg90")`, `crank_handle()`. Table-driven with provenance (the sculta-print no-guess
  rule); Oldham = two crossed sliders. S · high.
- **Bearings and bushings** **(done; no PV check)** — `bearing_seat("608"|"623"|"625"|"688"|"6800"|"lm8uu", fit="press"|"slip", ribs=3)`,
  `bushing(d=8, gap=0.2)`. Checks: wall ≥ 2 mm, shoulder on the race that turns with the part, plain-bushing PV. Reuse
  `sculta-cad` fits. S · high.
- **Threads and screw pairs** **(done: `screw_rod`, `screw_nut`, trapezoid flank)** — `screw(profile="tr"|"acme"|"buttress"|"print45", d=10, pitch=2, starts=1, length=40)`,
  `nut(screw, gap=0.25)`. Checks: λ = atan(L/(π·dm)), self-locking λ < atan(μ_min/cos(α/2)) (Tr10×2 λ≈4° locks; Tr8×8
  λ≈20° backdrives), efficiency, pitch ≥ 1.5 mm FDM. Share the profile with sculta-print `thread_printable()`. S–M · high.
- **Chain and sprocket** **(done; no print-in-place chain)** — `sprocket(z=15, chain="04C"|"25"|"pip10")`, `chain(sp1, sp2)`: D = p/sin(180°/z), chordal ripple
  1 − cos(180°/z) (warn > ~2%), length in even pitches [R13]; a printed print-in-place chain needs pitch ≥ ~10 mm. Coupling =
  the existing belt. M · med.
- **More belt profiles** **(done)** — `pulley(belt="gt3"|"htd3m"|"htd5m"|"t2.5"|"t5"|"mxl", z=20)`, table-driven (ISO 13050 curvilinear,
  ISO 17396 trapezoidal) [R14]; check ≥ 6 teeth in mesh. S · med.
- **Flexure presets** **(parallel and folded stages done; LET, CAFP, buckling not)** — `flex_parallel(l=30, t=0.8, double=true)`, `let_joint()`, `cafp()` built from the existing
  pseudo-rigid-body flexure (γ = 0.85, Kθ = 2.65 [R15]); checks: parasitic shift, strain, buckling of compressed blades. S–M · med.
- **Marble-machine kit** **(done: track, Archimedes screw, funnel; no stair lift)** — `marble_track(path=[...], ball=16, wall=1.6)` (upward-open U-channel, support-free),
  `archimedes_screw(d=40, pitch=24, length=120, ball=16)` (lead-screw coupling: lift = pitch/rev), `stair_lift(steps=6)`,
  funnels. Checks: 1–2 mm ball clearance, slope ≥ 3° (rule of thumb), swept ball-vs-mover clearance. M · high.

### Needs new solver capability

**C1 function coupling / C2 contact (cams, intermittent motion)**

- **Cams and followers** **(done: disc cam, translating roller/knife/flat follower)** — `cam(base_r=15, follower="roller"|"flat"|"knife", roller_r=4, offset=0,
  law=[rise(90,8,"cycloidal"), dwell(60), fall(120,8,"poly345"), dwell(90)])`, `barrel_cam`, `face_cam`, `snail_cam`,
  `camshaft([...], phase=[0,120])` + timing diagram. Designing from a law = C1; analysing an arbitrary profile = C2 (+C5 for
  the spring). Checks: pressure angle ≤30° translating / ≤45° oscillating, ρ_min ≥ 2·r_roller (1.5 marginal), finite jerk,
  return spring sized [R16]. M · very high.
- **Geneva** **(done)** — `geneva(slots=4, c=40, pin_d=5, gap=0.3)` → driver + locking disc + wheel. a = c·sin(π/n), b = c·cos(π/n),
  drive arc 180° − 360°/n, tan φ = λ sinθ/(1 − λ cosθ), λ = sin(π/n); n = 4–12; checks: tangential entry, locking-arc gap,
  peak wheel acceleration [R17]. C1 (+C4). M · high.
- **Intermittent and counter gears** **(not yet: a dwell-then-move table alone lets the first tooth cut into the still wheel; needs shortened end teeth and locking arcs)** — `mutilated_gear(z=20, teeth=0..4, lock=true)`, `counter_wheel(digits=10)`
  (odometer carry): piecewise C1 + C4. M · med.
- **Curved slot / heart-cam push-push latch** **(slots done: straight, polyline, arc; latch track switching not)** — `slot_follow(path=...)`, `push_latch(travel=3)`: C2 point-on-curve (+C4 track
  switching). M · med.
- **Non-circular gears** — `noncircular_pair(law=..., a=40, z=24)`: pitch curves r1+r2 = a, φ' = r1/r2; teeth by simulated
  hobbing (boolean envelope of a rack sweep). C1. L · med.

**C3 spatial joints**

- **Ball-and-socket (print-in-place)** **(done)** — `ball_joint(d=10, neck=5, cone=35, gap=0.35, retain=0.15)`; checks: cone limit
  (neck vs rim), lip past the equator, swept clearance over the cone, socket overhang ≤ 45° with the ball axis vertical. M · high.
- **Universal / double-Cardan** **(done: cross and yokes print flat; no double-Cardan)** — `ujoint(shaft=6, angle_max=30, pins="cone45")`, `double_cardan(...)`. Fixed axes can use C1:
  tan θ2 = tan θ1/cos β, ripple ω2/ω1 = cos β/(1 − sin²β cos²θ1) [R18]; checks: equal angles + yoke phasing for constant
  velocity, β ≲ 30°. M · med-high.
- **Non-parallel rolling constraint** **(done)** — infer bevel/worm/crossed-helical ratios from face tags; bevel epicyclics
  (south-pointing chariot). M · med.
- **Spatial linkages** — swashplate/wobble plate, Sarrus straight-line; Bennett (research). M–L · low-med.

**C4 intermittent / one-way (hybrid state)**

- **Ratchet and pawl** **(done)** — `ratchet(teeth=24, r=20, h=6)`, `pawl(ratchet, pivot="auto", spring="flex", n=2)` with a built-in
  print-in-place flexure spring. Checks: tooth-face normal passes between wheel centre and pawl pivot for a pushing pawl [R19],
  resolution = pitch/n_pawls, spring strain, tip shear. M · high.
- **Freewheel (roller/sprag)** — `freewheel(od=30, rollers=6, roller_d=4, wedge=6)`: wedge 4–8°, tan(α/2) < μ_min [R20];
  steel-dowel rollers. M · med.
- **Dog clutch / shift fork** **(done as `engage` windows; dog count not modelled)** — `dog_clutch(teeth=6, travel=4)`: coupling active only inside a slider window; engagement
  chamfers. M · med.
- **Escapement** — `escape_wheel(z=30)`, `anchor(span=7.5, kind="graham"|"recoil")`, pendulum T = 2π√(L/g); lock/drop/impulse
  angles. C4+C2. L · med.

**C5 compliance / energy (quasi-static)**

- **Springs** **(done: spiral and zigzag)** — `spring_spiral(r_in=4, r_out=20, turns=4, t=0.8, w=6)` (M = E·w·t³·θ/(12L), σ = 6M/(w·t²)),
  `spring_zigzag(...)`, `spring_helix(d=20, wire=2, pitch=6, n=5)`; strain vs the repeated-load limit, PLA creep warning.
  Formulas need no solver; preload curves need C5. M · high.
- **Snap fits** **(done)** — `snap_hook(l=12, t=1.6, w=6, undercut=0.8, lead=30, ret=90)`: y = 0.67·ε·l²/t, P = w·t²·E·ε/(6l),
  W = P(μ+tanα)/(1−μ tanα) [R21]; avoid Z-built hooks [R5]. Geometry shared with sculta-print `snap_fit()`. S · high.
- **Detents and indexers** **(done: holding and slip torque at the peak)** — `detent(n=12, r=15, depth=0.6, arm=flex(l=12, t=1))`: holding/slip torque curve. M · med.
- **Bistable switch** **(done; snap-force constant unverified)** — `bistable(l=40, h=3, t=0.8, w=6)` double cosine beam clamped at its centre: bistable only if
  h/t ≥ 2.31 [R22]; snap force from Qiu's closed form; strain at snap-through. L · med-high.
- **Torque / mechanical-advantage reports** **(done, with gravity, forces and `advantage`)** for every
  mechanism (virtual work, drive multiplier). M · high.

### Later / research

- Strain-wave drive: flexspline z, circular spline z+2, ratio z/2 [R23]; flexspline strain ≈ 1.5·w0·t/r² at w0 ≈ m; needs
  deforming-part frames; resin/SLS at m ≈ 0.5.
- Dynamics: pendulum/balance wheel, marble trajectories, cam lift-off with inertia, centrifugal governor/clutch, slip clutches.
- Linkage synthesis (Burmester 3/4-position, path optimisation), Rzeppa/tripod constant-velocity joints, constant-force and
  negative-stiffness compliant mechanisms.
- Tolerance Monte Carlo (does a 0.3 mm gap fuse at ±0.1 mm?), PLA gear thermal and wear limits.

### Solver capabilities

What shipped: C1 as sampled tables `q_b = f(q_a)` periodic with a step per turn (cams read from the cam mesh, so the
profile and the motion cannot drift apart; Geneva in closed form); C3 as ball (rotation vector), universal and
cylindrical joints with their loop residuals, plus crossed rolling; C4 as a one-way coupling whose state rides in the
per-coupling refs, and hard stops applied while settling; C5 as soft residuals `√k·δ` minimised in the constraint
tangent space (a KKT step with line search, then re-projection), effort by differentiating the stored energy along the
drive. Second round: gravity and applied loads in the potential (C5), pin-in-slot contact on straight, polyline and
arc slots (C2, limited), `engage` windows and an event timeline located by bisection (C4). Still open: general
curve–curve contact and lift-off (C2), mode switching beyond one-way and engage (C4), and snap-through continuation (C5).
Third round: Lagrange multipliers as drive torque and quasi-static Coulomb friction from the joint reactions (C5), with
coefficients from a sourced table, self-locking by the friction-angle test across the μ band, and jam detection.

- **C1 – Function coupling `q_j = f(q_i)`** (S–M). Residual `r = q_j − f(unwrap(q_i)) − k·Δ` with Jacobian row `[−f′(q_i), 1]`;
  `k` counts cycles for outputs that keep advancing (Geneva gains 2π/n per driver turn). `f` is one shared `Law` object used by
  both the generator (to build the profile) and the solver (to move it), so geometry and motion cannot drift apart: a closed
  form (Geneva, Hooke joint), motion-law segments (cycloidal, 3-4-5 polynomial, harmonic, dwell) or a periodic C² spline table
  (non-circular gears). Where `f′ = 0` (a dwell) flag the pair as not drivable from the output side. `f′`, `f″`, `f‴` per frame
  give the velocity ratio, acceleration and jerk for the pressure-angle and Geneva checks.
- **C4 – Hybrid one-way / engagement state** (M). A mode layer around the per-frame solve: each stateful element has discrete
  modes (engaged, free, locked, tooth index `k`) and guard functions evaluated on the solved state; modes add or remove
  constraint rows (a ratchet in ENGAGED adds `q_wheel = q_driver + k·pitch`; in FREE it holds `q_wheel`). When a guard changes
  sign between frames, bisect the drive parameter to locate the event, switch mode and re-solve. Hard stops and gaps
  (`q ≥ q_min`, `g ≥ 0`) use an active set. Output an event timeline (engage, index, carry, slip) alongside the glTF.
- **C5 – Quasi-static energy and statics** (M–L). A potential `V(q)` (springs `½k(g(q)−g0)²`, pseudo-rigid-body flexures as
  torsion springs `K = Kθ·EI/l`, gravity `m·g·z`, applied loads `−Fᵀx`) minimised subject to `Φ(q) = 0` in the constraint null
  space, then projected back with damped least squares. The drive constraint's Lagrange multiplier is the input torque/force
  per frame (mechanical-advantage curves, motor sizing, follower contact). Trace snap-through with arc-length continuation;
  report stable minima where the reduced Hessian is positive definite; run the material strain checks at every equilibrium.
- **C2 – Higher-pair contact** (M–L). Generators emit C¹ arc-length profile curves in body frames; contact parameters `s`, `t`
  become extra unknowns. Pin in slot: `p − c_A(s) = 0`. Curve–curve tangency (cam–roller): `c_A(s) − c_B(t) = 0` plus
  `n_A(s)·T_B(t) = 0`. Seed from the previous frame, re-seed with a closest-point BVH query when the step jumps; running off
  the end of a curve raises a C4 event. Contacts only push (gap ≥ 0); real lift-off detection needs the contact force from C5.
- **C3 – Spatial joints, loops and non-parallel rolling** (M–L). Orientations as quaternions with tangent-space steps
  (`R ← exp(ω̂)R`); spherical = 3 residuals, universal = 4, cylindrical = 4; spatial loop closure `[p_err; log(R_err)]`.
  Non-parallel rolling: `z1·θ1 + z2·θ2 = const` with each θ measured about its own axis relative to the shared carrier (worm:
  `z1 = starts`). Mobility from the rank of the 6-row Jacobian; flag singular poses (universal joint near 90°).

The function coupling (C1) is the cheapest large gain: cams designed from a motion law, Geneva drives, intermittent gears,
non-circular gears and a universal joint on fixed shafts all reduce to it, without a contact solver.

**Caveats on the figures.** Qiu's snap-force constant is not verified here (only the h/t ≥ 2.31 bistability condition is), and
no published allowable strain for printed PLA/PETG was found: the snap-fit and spring checks should read strain limits from a
shared material table rather than hard-code them. The cycloidal e·pins/R < 1 condition comes from secondary sources. Polymer friction
coefficients now come from a sourced table with a basis mark per value (printed-on-printed μk values are estimates);
self-locking is judged across the whole μ band, and efforts are given at μk, from rest and at the top of the band. The 3°
marble-track slope, ~30° universal-joint angle and 2% chain ripple are rules of thumb to calibrate.

**Overlap with sculta-print.** Its planned `snap_fit()`, `thread_printable()`, `pip_hinge()` and `living_hinge()` are not
implemented yet. If they land upstream, `sculta-mech` should share that geometry and keep only the motion and force checks.

**References.**
R1 https://forum.prusa3d.com/forum/prusa-core-one-hardware-firmware-and-software-help/what-are-the-minimum-reliable-printing-distances ·
R2 https://wiki.cci.arts.ac.uk/books/digital-fabrication-lab/page/design-the-clearance-and-tolerance ·
R3 contribute/sculta-print.md §1.2 ·
R4 https://www.sovol3d.com/blogs/news/3d-printing-gears-that-actually-work-backlash-orientation-and-material-tips ·
R5 https://www.hubs.com/knowledge-base/how-design-snap-fit-joints-3d-printing/ ·
R6 https://www.thingiverse.com/thing:53451 ·
R7 KHK gear technical reference, planetary assembly conditions ·
R8 https://www.khkgears.us/media/1253/standards-in-terminology-for-bevel-gearing.pdf ·
R9 Shigley's Mechanical Engineering Design, worm-gear chapter ·
R10 https://en.wikipedia.org/wiki/Cycloidal_drive ·
R11 https://en.wikipedia.org/wiki/Jansen%27s_linkage ·
R12 https://uark.pressbooks.pub/mechanicaldesign/chapter/mechanism-analysis/ ·
R13 https://archive.nptel.ac.in/content/storage2/courses/116102012/chain%20drives/polygonal%20effect%20in%20chain%20drives.htm ·
R14 ISO 13050 / ISO 17396 belt profiles (e.g. https://vn.misumi-ec.com/vona2/detail/110310527489/ for HTD 5M) ·
R15 https://arxiv.org/pdf/2206.06237 , https://compliantmechanisms.byu.edu ·
R16 https://ocw.uc3m.es/pluginfile.php/2605/mod_page/content/13/unit8_cams_design2.pdf ·
R17 https://www.engineersedge.com/mechanics_machines/geneva_mechanism_design_equations__14919.htm ·
R18 https://en.wikipedia.org/wiki/Universal_joint ·
R19 https://www.globalspec.com/reference/63926/203279/chapter-8-ratchets-and-cam-geometry ·
R20 https://patents.google.com/patent/US6311814 ·
R21 https://fab.cba.mit.edu/classes/S62.12/people/vernelle.noel/Plastic_Snap_fit_design.pdf (Bayer snap-fit guide) ·
R22 https://pergatory.mit.edu/research/jqiu/thesisscreen.pdf ·
R23 https://en.wikipedia.org/wiki/Strain_wave_gearing
