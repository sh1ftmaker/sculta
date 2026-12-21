//! Standard hardware and drive interfaces: shafts, couplers, motor mounts, bearing seats, bushings, sprockets and chains, belt profiles, marble-run parts.
//!
//! Everything is sized for FDM printing with a 0.4 mm nozzle: 0.3 mm print clearance on moving
//! fits, walls of at least two extrusions, and no supports (parts are modelled in the
//! orientation they print in, horizontal holes are 45° teardrops). Bought parts (motors, steel
//! shafts, marbles) are tagged so the check lists them and print exports leave them out.

mod chain;
mod marble;
mod motors;
mod seats;
mod shafts;
mod tables;
mod util;

use crate::decl::{self, CouplingDecl, CouplingKind};
use crate::ext::{allow, count, flag, num, opt_num, ref_name, string, vec3, Area};
use crate::mechanism::Mechanism;
use sculta_core::math::Vec3;
use sculta_core::{PolyMesh, Scene};
use sculta_lang::ext::{ExtArgs, ExtVal};
use std::sync::Arc;
use util::{note, teardrop_dir};

pub use util::vitamin_of;

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &[
    "bearing_seat",
    "bearing",
    "bushing",
    "motor_mount",
    "motor",
    "shaft",
    "coupler",
    "crank_handle",
    "sprocket",
    "chain",
    "marble",
    "marble_track",
    "archimedes_screw",
    "funnel",
];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"
standard hardware (FDM, 0.4 mm nozzle: 0.3 mm print clearance, walls >= 0.8 mm, no supports;
bought parts are drawn and checked but left out of print exports and listed by check):
  bearing_seat(kind="608", fit="press", ribs=3, depth=B, through=10mm, shoulder=,
      on="housing", allowance=, crush=0.2mm, teardrop="auto")
      cutter for a ball bearing pocket on +Z: mouth at z=0 with a 0.5 mm lead-in, pocket down to
      -depth, shoulder hole below it (shoulder= its diameter; it bears on the outer ring only).
      kind 608 623 625 688 688zz 6800 lm8uu. fit "press": crush ribs (ribs=N, 0.2 mm into the
      OD, pocket 0.3 mm over) or ribs=0 for a plain pocket 0.1 mm over; "slip": 0.3 mm over.
      on="shaft": a spigot to union onto a part that turns inside the inner ring (collar from
      -2mm to 0 bears on the inner ring only). check measures the wall (>= 2 mm) and names the
      joint each seat carries
  bearing(kind="608")                       stand-in bearing (bought), centred, axis Z
  bushing(d, gap=0.2mm, length=10mm, chamfer=0.4mm, teardrop="auto")
      plain-bearing bore cutter for a shaft of diameter d (gap radial; gap=0 for a press-fit
      hole), centred, along Z; check gives its wall, L/d and the joint it carries
  motor_mount(kind, t=5mm, margin=3mm, screws="tap", cut=false, holes=, allowance=0.3mm)
      plate z=0..t for kind "nema17" "28byj48" "n20" "sg90"; the motor bolts on from below
      with its shaft up through the pilot hole. screws "tap" (M3 2.9 / M2 1.6 mm), "insert"
      (heat-set, blind: M3 4.0 x 6.7, M2 3.2 x 4) or "clearance" (M3 3.2 / M2 2.4) for motors
      screwed through their tabs; motors with tapped holes always get clearance holes. holes=[(x, y), ...] mm overrides the pattern (sg90 has no published one).
      cut=true returns only the cutter
  motor(kind, shaft=true)                   stand-in motor body (bought), mounting face on z=0
  shaft(d, length, flats=0, dflat=, chamfer=0.5mm, bought=false)
      shaft along +Z from 0: flats 0 round, 1 D, 2 double-D, "hex" (d across flats); dflat is the
      axis-to-flat distance (default d/2 - max(0.5mm, 0.1 d)). bought=true: a steel shaft
  coupler(d1, d2, kind="clamp", part=, od=, length=, dflat1=, dflat2=, allowance=0.3mm,
      gap=0.3mm)                            shaft coupler on Z: d1 bore below, d2 above
      kind "clamp": one-piece split clamp with two M3 screws, prints on its end.
      kind "oldham": part "a" (hub on d1, tongue up), "disc", "b" (hub on d2, prints flipped),
      modelled assembled; tolerates a parallel offset between the shafts. Joint the hubs on
      revolutes and the disc with two crossed sliders (see examples/oldham_drive.sculta)
  crank_handle(r, bore, dflat=, part="arm", t=5mm, hub_d=, hub_h=8mm, knob_d=12mm,
      knob_h=20mm, allowance=0.3mm)          flat crank arm (hub on +Z at the origin, M3 knob
      screw at (r, 0)) or part="knob": sleeve spinning on that screw, below the arm
  sprocket(z, chain="04c", h=0.93 b1, bore=, dflat=, hub_d=, hub_h=0, clearance=0.15mm)
      ISO 606 roller-chain sprocket on z=0..h; chain "04c" (= 25) "06c" (= 35) "05b"
  chain(a, b, show=true, name=)             roller chain between two sprockets (a belt
      coupling): check gives the even link count, centre distance and chordal ripple
  marble(d=16)                              glass marble (bought), centred
  marble_track(path=[(x, y, z), ...], ball=16mm, wall=1.6mm, clearance=1.5mm, depth=0.6 ball,
      bend=ball, base=0)                    open U channel along the ball-centre path; stands on
      a fin down to z=base (base=false: a 45° V bottom to rest on something else). check:
      slope >= 3° per segment, clearance 1-2 mm, wall >= 0.8 mm
  archimedes_screw(d=40mm, pitch=, length=100mm, ball=16mm, part="screw", turn=0, core=,
      flight=1.6mm, starts=1, hand="right", bore=, dflat=, gap=0.5mm, tube_gap=1mm,
      slot_gap=0.75mm, wall=2mm, below=1.5mm, above=1.5mm)
      marble lift on +Z from 0. part "screw" (flat-topped flight, 45° underside, tagged as a
      lead screw), "tube" (guide tube from -below to length+above, slot on +X, inlet window
      through the slot end at flight 0, outlet opening sideways at the top), "marble" (a marble
      resting on flight turn= in the slot). lead_screw(screw, marble) lifts the marble: turn a
      right-hand screw clockwise (negative). check gives the window heights for the tracks
  funnel(d_top, d_out, h, wall=1.6mm, spout=5mm, ball=16mm)   support-free funnel, spout down
  pulley(z, belt=...) also takes "gt3" "htd3m" "htd5m" "mxl" "t2.5" "t5" (pitch and pitch line
      offset from the Gates manual, ISO 5294 and ISO 17396); belt checks then give the nearest
      closed loop, teeth in mesh (>= 6) and the profile's smallest pulley
"#;

pub const AREA: Area = Area {
    names: NAMES,
    spec: SPEC,
    call,
};

/// Report lines for `check`: seat walls and the bearings each joint runs in, then the bought
/// hardware. Lines starting with "ERROR " count as issues.
pub fn report(m: &Mechanism) -> Vec<String> {
    let seats = seats::find_seats(m);
    let mut out = seats::report(m, &seats);
    let mut bought: Vec<String> = Vec::new();
    for st in &seats {
        if let Some(b) = st.bearing() {
            bought.push(format!("{} bearing", b.label));
        }
    }
    // A stand-in bearing drawn in a seat is the same bearing: count it once.
    let mut claimed = vec![false; bought.len()];
    for b in &m.bodies {
        if let Some(what) = vitamin_of(&b.mesh) {
            match (0..claimed.len()).find(|&i| !claimed[i] && bought[i] == what) {
                Some(i) => claimed[i] = true,
                None => bought.push(what),
            }
        }
    }
    if !bought.is_empty() {
        let mut counted: Vec<(String, usize)> = Vec::new();
        for b in bought {
            match counted.iter_mut().find(|(n, _)| *n == b) {
                Some(e) => e.1 += 1,
                None => counted.push((b, 1)),
            }
        }
        let list: Vec<String> = counted
            .into_iter()
            .map(|(n, k)| if k > 1 { format!("{k} x {n}") } else { n })
            .collect();
        out.push(format!(
            "bought hardware (not printed): {}",
            list.join(", ")
        ));
    }
    out
}

/// What a joint runs in, for friction.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Runs {
    /// A bought bearing: its label, whether it is a linear bearing, and its bore in mm.
    Bearing {
        label: &'static str,
        linear: bool,
        bore_mm: f64,
    },
    /// A printed plain bushing with this bore (mm).
    Bushing { bore_mm: f64 },
}

/// The bearing or bushing every joint runs in (`None`: neither).
pub(crate) fn joint_runs(m: &Mechanism) -> Vec<Option<Runs>> {
    let found = seats::find_seats(m);
    (0..m.joints.len())
        .map(|ji| {
            seats::joint_seat(m, &found, ji).map(|(b, bore)| match b {
                Some(b) => Runs::Bearing {
                    label: b.label,
                    linear: b.linear,
                    bore_mm: b.d,
                },
                None => Runs::Bushing { bore_mm: bore },
            })
        })
        .collect()
}

/// Notes for a belt-coupled pair whose sprockets carry a chain tag (None when not a chain).
pub fn chain_notes(kind: &str, r1: f64, r2: f64, c: f64, mm: f64) -> Option<Vec<String>> {
    let ch = chain::chain_of_kind(kind)?;
    Some(chain::notes(ch, r1, r2, c, mm))
}

/// Run one of this module's functions; `None` when `name` is not one of them.
fn call(scene: &mut Scene, name: &str, args: &ExtArgs) -> Option<Result<ExtVal, String>> {
    if !NAMES.contains(&name) {
        return None;
    }
    let mm = scene.unit.meters_per_unit() * 1000.0;
    Some(dispatch(scene, name, args, mm))
}

fn mesh(m: PolyMesh) -> Result<ExtVal, String> {
    Ok(ExtVal::Mesh(Arc::new(m)))
}

fn notes(lines: Vec<String>) {
    for l in lines {
        note(l);
    }
}

/// Prefix notes with the script line, keeping "ERROR " first so the note still counts.
fn with_line(lines: Vec<String>, line: usize) -> Vec<String> {
    lines
        .into_iter()
        .map(|l| match l.strip_prefix("ERROR ") {
            Some(rest) => format!("ERROR line {line}: {rest}"),
            None => format!("line {line}: {l}"),
        })
        .collect()
}

/// A keyword that may be a number or a string (flats=1, flats="hex").
fn num_or_str(args: &ExtArgs, idx: usize, keys: &[&str]) -> Option<ExtVal> {
    args.get(idx, keys).cloned()
}

fn dispatch(scene: &mut Scene, name: &str, args: &ExtArgs, mm: f64) -> Result<ExtVal, String> {
    let s = 1.0 / mm;
    let mmu = |x: f64| x / mm;
    let fmt = |x: f64| util::mm_text(x, mm);
    match name {
        "bearing_seat" => {
            allow(
                args,
                &[
                    "kind",
                    "fit",
                    "ribs",
                    "depth",
                    "through",
                    "shoulder",
                    "on",
                    "allowance",
                    "crush",
                    "teardrop",
                ],
                true,
            )?;
            let kind = string(args, 0, &["kind"])?.unwrap_or_else(|| "608".into());
            let b = tables::bearing(&kind).ok_or_else(|| {
                format!(
                    "unknown bearing '{kind}' (known: {})",
                    tables::bearing_ids()
                )
            })?;
            let fit = string(args, 1, &["fit"])?.unwrap_or_else(|| "press".into());
            let press = match fit.as_str() {
                "press" => true,
                "slip" => false,
                other => {
                    return Err(format!(
                        "fit must be \"press\" or \"slip\" (got \"{other}\")"
                    ))
                }
            };
            let on = string(args, 99, &["on"])?.unwrap_or_else(|| "housing".into());
            let on_shaft = match on.as_str() {
                "housing" | "hole" => false,
                "shaft" => true,
                other => {
                    return Err(format!(
                        "on must be \"housing\" or \"shaft\" (got \"{other}\")"
                    ))
                }
            };
            if on_shaft && b.linear {
                return Err(format!(
                    "{} is a linear bearing: it slides on a rod, so there is no shaft seat",
                    b.label
                ));
            }
            let ribs = count(
                args,
                2,
                &["ribs"],
                Some(if press && !on_shaft { 3 } else { 0 }),
            )?;
            if ribs > 0 && !press {
                return Err("crush ribs make a press fit: use fit=\"press\" or ribs=0".into());
            }
            if ribs == 1 || ribs == 2 || ribs > 12 {
                return Err(format!(
                    "ribs must be 0 or 3..=12 so they centre the bearing (got {ribs})"
                ));
            }
            let default_allowance = if on_shaft {
                if press {
                    0.0
                } else {
                    seats::SLIP_ALLOWANCE - 0.1
                }
            } else if !press || ribs > 0 {
                seats::SLIP_ALLOWANCE
            } else {
                seats::PRESS_ALLOWANCE
            };
            let allowance = num(args, 99, &["allowance"], Some(mmu(default_allowance)))?;
            let crush = num(args, 99, &["crush"], Some(mmu(seats::RIB_CRUSH)))?;
            let (lo, hi) = seats::shoulder_range(b, on_shaft);
            let shoulder_def = 0.5 * (lo + hi);
            let shoulder = num(args, 99, &["shoulder"], Some(mmu(shoulder_def)))?;
            let sh_mm = shoulder * mm;
            if on_shaft && sh_mm > hi + 1e-6 {
                note(format!(
                    "ERROR line {}: shaft collar Ø{} mm reaches the outer ring of the {} (inner ring land Ø{} mm, {}): it will rub; use shoulder <= {} mm",
                    args.line,
                    fmt(shoulder),
                    b.label,
                    b.d1,
                    b.source,
                    util::mm_text(hi, 1.0)
                ));
            } else if on_shaft && sh_mm < lo - 1e-6 {
                note(format!(
                    "line {}: shaft collar Ø{} mm is under the {} abutment minimum Ø{} mm: the inner ring may slip over it",
                    args.line,
                    fmt(shoulder),
                    b.label,
                    b.da_min
                ));
            } else if !on_shaft && sh_mm < lo - 1e-6 {
                note(format!(
                    "ERROR line {}: shoulder hole Ø{} mm is inside the {}'s inner ring land (Ø{} mm, {}): the housing would rub the turning inner ring; use shoulder >= {} mm",
                    args.line,
                    fmt(shoulder),
                    b.label,
                    b.d1,
                    b.source,
                    util::mm_text(lo, 1.0)
                ));
            } else if !on_shaft && sh_mm > hi + 1e-6 {
                note(format!(
                    "ERROR line {}: shoulder hole Ø{} mm is wider than the {} housing abutment maximum Ø{} mm ({}): the outer ring has nothing to sit on; use shoulder <= {} mm",
                    args.line,
                    fmt(shoulder),
                    b.label,
                    b.da_max_housing,
                    b.source,
                    b.da_max_housing
                ));
            }
            let depth = num(args, 99, &["depth"], Some(mmu(b.b)))?;
            if depth < mmu(b.b) - 1e-9 {
                note(format!(
                    "line {}: pocket depth {} mm is under the {} width {} mm: the bearing stands proud",
                    args.line,
                    fmt(depth),
                    b.label,
                    b.b
                ));
            }
            let through = num(args, 99, &["through"], Some(mmu(10.0)))?;
            let teardrop = teardrop_dir(args, Vec3::Z, Vec3::X, Vec3::Y)?;
            let spec = seats::SeatSpec {
                bearing: b,
                press,
                ribs,
                allowance,
                crush,
                depth,
                through: through.max(0.0),
                shoulder,
                on_shaft,
                teardrop,
                s,
            };
            mesh(seats::bearing_seat(&spec, args.op_id)?)
        }
        "bearing" => {
            allow(args, &["kind"], true)?;
            let kind = string(args, 0, &["kind"])?.unwrap_or_else(|| "608".into());
            let b = tables::bearing(&kind).ok_or_else(|| {
                format!(
                    "unknown bearing '{kind}' (known: {})",
                    tables::bearing_ids()
                )
            })?;
            mesh(seats::bearing_dummy(b, s, args.op_id)?)
        }
        "bushing" => {
            allow(args, &["d", "gap", "length", "chamfer", "teardrop"], true)?;
            let d = num(args, 0, &["d"], None)?;
            let gap = num(args, 1, &["gap"], Some(mmu(0.2)))?;
            let length = num(args, 2, &["length"], Some(mmu(10.0)))?;
            let chamfer = num(args, 99, &["chamfer"], Some(mmu(0.4)))?;
            let teardrop = teardrop_dir(args, Vec3::Z, Vec3::X, Vec3::Y)?;
            if gap > 0.0 && gap * mm < 0.1 {
                note(format!(
                    "line {}: bushing gap {} mm (radial) is tight for a printed bore; 0.15-0.25 mm turns freely",
                    args.line,
                    fmt(gap)
                ));
            }
            mesh(seats::bushing(
                d, gap, length, chamfer, teardrop, mm, args.op_id,
            )?)
        }
        "motor_mount" => {
            allow(
                args,
                &[
                    "kind",
                    "t",
                    "margin",
                    "screws",
                    "cut",
                    "holes",
                    "allowance",
                    "teardrop",
                ],
                true,
            )?;
            let kind = string(args, 0, &["kind"])?.ok_or("missing argument 'kind'")?;
            let m = tables::motor(&kind).ok_or_else(|| {
                format!("unknown motor '{kind}' (known: {})", tables::motor_ids())
            })?;
            let holes = match args.get(99, &["holes"]) {
                None => None,
                Some(ExtVal::List(items)) => Some(
                    items
                        .iter()
                        .map(crate::ext::pair)
                        .collect::<Result<Vec<_>, _>>()
                        .map_err(|_| "holes must be a list of (x, y) pairs in mm".to_string())?,
                ),
                Some(_) => return Err("holes must be a list of (x, y) pairs in mm".into()),
            };
            let spec = motors::MountSpec {
                motor: m,
                t: num(args, 1, &["t"], Some(mmu(5.0)))?,
                margin: num(args, 99, &["margin"], Some(mmu(3.0)))?,
                screws: string(args, 99, &["screws"])?.unwrap_or_else(|| "tap".into()),
                allowance: num(args, 99, &["allowance"], Some(mmu(0.3)))?,
                holes,
                cut: flag(args, &["cut"], false)?,
                teardrop: teardrop_dir(args, Vec3::Z, Vec3::X, Vec3::Y)?,
                s,
            };
            let (m, n) = motors::motor_mount(&spec, args.op_id)?;
            notes(n);
            mesh(m)
        }
        "motor" => {
            allow(args, &["kind", "shaft"], true)?;
            let kind = string(args, 0, &["kind"])?.ok_or("missing argument 'kind'")?;
            let m = tables::motor(&kind).ok_or_else(|| {
                format!("unknown motor '{kind}' (known: {})", tables::motor_ids())
            })?;
            let with_shaft = flag(args, &["shaft"], true)?;
            mesh(motors::motor_body(m, with_shaft, s, args.op_id)?)
        }
        "shaft" => {
            allow(
                args,
                &["d", "length", "flats", "dflat", "chamfer", "bought"],
                true,
            )?;
            let d = num(args, 0, &["d"], None)?;
            let length = num(args, 1, &["length"], None)?;
            let flats = flats_of(num_or_str(args, 2, &["flats"]))?;
            let flat = across_flat(d, opt_num(args, &["dflat"])?, flats, mm)?;
            let chamfer = num(args, 99, &["chamfer"], Some(mmu(0.5)))?.min(0.2 * d);
            let mut m = shafts::shaft(d, length, flats, flat, chamfer, args.op_id)?;
            if flag(args, &["bought"], false)? {
                shafts::mark_bought(&mut m, d * mm, length * mm, flats);
            }
            mesh(m)
        }
        "coupler" => {
            allow(
                args,
                &[
                    "d1",
                    "d2",
                    "kind",
                    "part",
                    "od",
                    "length",
                    "dflat1",
                    "dflat2",
                    "allowance",
                    "gap",
                ],
                true,
            )?;
            let d1 = num(args, 0, &["d1"], None)?;
            let d2 = num(args, 1, &["d2"], Some(d1))?;
            let kind = string(args, 2, &["kind"])?.unwrap_or_else(|| "clamp".into());
            let flat1 = across_flat(d1, opt_num(args, &["dflat1"])?, shafts::Flats::One, mm)?;
            let flat2 = across_flat(d2, opt_num(args, &["dflat2"])?, shafts::Flats::One, mm)?;
            let flat1 = if args.get(99, &["dflat1"]).is_some() {
                flat1
            } else {
                d1
            };
            let flat2 = if args.get(99, &["dflat2"]).is_some() {
                flat2
            } else {
                d2
            };
            let allowance = num(args, 99, &["allowance"], Some(mmu(0.3)))?;
            let dm = d1.max(d2) + allowance;
            let (od_def, len_def) = match kind.as_str() {
                "oldham" => ((dm + mmu(12.0)).max(mmu(20.0)), 0.0),
                _ => (dm + mmu(13.0), (3.0 * d1.max(d2)).max(mmu(20.0))),
            };
            let spec = shafts::CouplerSpec {
                d1,
                d2,
                flat1,
                flat2,
                od: num(args, 99, &["od"], Some(od_def))?,
                length: num(args, 99, &["length"], Some(len_def))?,
                allowance,
                gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
                s,
            };
            let (m, n) = match kind.as_str() {
                "clamp" => shafts::clamp_coupler(&spec, args.op_id)?,
                "oldham" => {
                    let part = string(args, 3, &["part"])?.ok_or(
                        "an Oldham coupler has three parts: give part=\"a\", \"disc\" or \"b\"",
                    )?;
                    shafts::oldham(&spec, &part, args.op_id)?
                }
                "beam" => {
                    return Err(
                        "kind=\"beam\" is not available: a helical-cut beam coupler needs support or a resin printer; use \"oldham\" for offset shafts or \"clamp\" for aligned ones"
                            .into(),
                    )
                }
                other => {
                    return Err(format!(
                        "kind must be \"clamp\" or \"oldham\" (got \"{other}\")"
                    ))
                }
            };
            notes(n);
            mesh(m)
        }
        "crank_handle" => {
            allow(
                args,
                &[
                    "r",
                    "bore",
                    "dflat",
                    "part",
                    "t",
                    "hub_d",
                    "hub_h",
                    "knob_d",
                    "knob_h",
                    "allowance",
                    "gap",
                ],
                true,
            )?;
            let r = num(args, 0, &["r"], None)?;
            let bore = num(args, 1, &["bore"], None)?;
            let flat = match opt_num(args, &["dflat"])? {
                Some(df) => bore + df,
                None => 2.0 * bore,
            };
            let spec = shafts::CrankSpec {
                r,
                bore: 2.0 * bore,
                flat,
                allowance: num(args, 99, &["allowance"], Some(mmu(0.3)))?,
                t: num(args, 99, &["t"], Some(mmu(5.0)))?,
                hub_d: num(args, 99, &["hub_d"], Some(2.0 * bore + mmu(8.0)))?,
                hub_h: num(args, 99, &["hub_h"], Some(mmu(8.0)))?,
                knob_d: num(args, 99, &["knob_d"], Some(mmu(12.0)))?,
                knob_h: num(args, 99, &["knob_h"], Some(mmu(20.0)))?,
                gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
                s,
            };
            let part = string(args, 2, &["part"])?.unwrap_or_else(|| "arm".into());
            let (m, n) = shafts::crank(&spec, &part, args.op_id)?;
            notes(n);
            mesh(m)
        }
        "sprocket" => {
            allow(
                args,
                &[
                    "z",
                    "teeth",
                    "chain",
                    "h",
                    "bore",
                    "dflat",
                    "hub_d",
                    "hub_h",
                    "clearance",
                ],
                true,
            )?;
            let z = count(args, 0, &["z", "teeth"], None)?;
            let id = string(args, 1, &["chain"])?.unwrap_or_else(|| "04c".into());
            let ch = tables::chain(&id)
                .ok_or_else(|| format!("unknown chain '{id}' (known: {})", tables::chain_ids()))?;
            let spec = chain::SprocketSpec {
                chain: ch,
                z,
                h: num(args, 2, &["h"], Some(mmu(0.93 * ch.b1)))?,
                clearance: num(args, 99, &["clearance"], Some(mmu(0.15)))?,
                bore: num(args, 3, &["bore"], Some(0.0))?,
                dflat: opt_num(args, &["dflat"])?,
                hub_d: num(args, 99, &["hub_d"], Some(0.0))?,
                hub_h: num(args, 99, &["hub_h"], Some(0.0))?,
                s,
            };
            let (m, _) = chain::sprocket(&spec, args.op_id)?;
            let ripple = 1.0 - (std::f64::consts::PI / z as f64).cos();
            if ripple > 0.02 {
                note(format!(
                    "line {}: a {z}-tooth sprocket gives {}% chordal speed ripple (over 2%); use at least {} teeth for smooth running",
                    args.line,
                    util::mm_text(100.0 * ripple, 1.0),
                    chain::min_teeth_for_ripple(0.02)
                ));
            }
            mesh(m)
        }
        "chain" => {
            allow(args, &["a", "b", "show", "name"], false)?;
            let a = ref_name(scene, args, 0, &["a"], false)?
                .ok_or("first sprocket cannot be the ground")?;
            let b = ref_name(scene, args, 1, &["b"], false)?
                .ok_or("second sprocket cannot be the ground")?;
            let mut d1 = None;
            for n in [&a, &b] {
                let part = scene
                    .get_part(n)
                    .map_err(|_| format!("'{n}' is not a part in the scene"))?;
                let found = crate::pulley::pulley_tags(part)
                    .into_iter()
                    .find_map(|(k, _)| chain::chain_of_kind(&k));
                match found {
                    Some(c) => {
                        if let Some(prev) = d1 {
                            if prev != c.d1 {
                                return Err("the two sprockets are for different chains".into());
                            }
                        }
                        d1 = Some(c.d1);
                    }
                    None => {
                        return Err(format!(
                            "'{n}' is not a sprocket: chain() joins two sprocket() parts (use belt() for pulleys)"
                        ))
                    }
                }
            }
            let name = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{a}~{b}"));
            let kind = CouplingKind::Belt {
                r: None,
                crossed: false,
                thickness: d1.map(mmu),
                show: flag(args, &["show"], true)?,
            };
            decl::with(|d| {
                d.couplings.push(CouplingDecl {
                    name: name.clone(),
                    kind,
                    a,
                    b,
                    line: args.line,
                })
            });
            Ok(ExtVal::Str(name))
        }
        "marble" => {
            allow(args, &["d"], true)?;
            let d = num(args, 0, &["d"], Some(mmu(16.0)))?;
            mesh(marble::marble(d, args.op_id, mm))
        }
        "marble_track" => {
            allow(
                args,
                &["path", "ball", "wall", "clearance", "depth", "bend", "base"],
                true,
            )?;
            let path = match args.get(0, &["path"]) {
                Some(ExtVal::List(items)) => items
                    .iter()
                    .map(vec3)
                    .collect::<Result<Vec<_>, _>>()
                    .map_err(|_| "path must be a list of (x, y, z) points".to_string())?,
                Some(_) => return Err("path must be a list of (x, y, z) points".into()),
                None => return Err("missing argument 'path'".into()),
            };
            let ball = num(args, 1, &["ball"], Some(mmu(16.0)))?;
            let base = match args.get(99, &["base"]) {
                None => Some(0.0),
                Some(ExtVal::Bool(false)) => None,
                Some(ExtVal::Num(z)) => Some(*z),
                Some(_) => return Err("base must be a height or false".into()),
            };
            let t = marble::TrackSpec {
                path,
                ball,
                wall: num(args, 2, &["wall"], Some(mmu(1.6)))?,
                clearance: num(args, 99, &["clearance"], Some(mmu(1.5)))?,
                depth: num(args, 99, &["depth"], Some(0.6 * ball))?,
                bend: num(args, 99, &["bend"], Some(ball))?,
                base,
                mm,
            };
            let (m, n) = marble::marble_track(&t, args.op_id)?;
            notes(with_line(n, args.line));
            mesh(m)
        }
        "archimedes_screw" => {
            allow(
                args,
                &[
                    "d", "pitch", "length", "ball", "part", "turn", "core", "flight", "starts",
                    "hand", "bore", "dflat", "gap", "tube_gap", "slot_gap", "wall", "below",
                    "above",
                ],
                true,
            )?;
            let hand = match string(args, 99, &["hand"])?.as_deref() {
                None | Some("right") => 1.0,
                Some("left") => -1.0,
                Some(other) => {
                    return Err(format!(
                        "hand must be \"right\" or \"left\" (got \"{other}\")"
                    ))
                }
            };
            let mut p = marble::ScrewSpec {
                d: num(args, 0, &["d"], Some(mmu(40.0)))?,
                pitch: 0.0,
                length: num(args, 2, &["length"], Some(mmu(100.0)))?,
                ball: num(args, 3, &["ball"], Some(mmu(16.0)))?,
                core: opt_num(args, &["core"])?,
                flight: num(args, 99, &["flight"], Some(mmu(1.6)))?,
                starts: count(args, 99, &["starts"], Some(1))?,
                hand,
                bore: num(args, 99, &["bore"], Some(0.0))?,
                dflat: opt_num(args, &["dflat"])?,
                gap: num(args, 99, &["gap"], Some(mmu(0.5)))?,
                tube_gap: num(args, 99, &["tube_gap"], Some(mmu(1.0)))?,
                slot_gap: num(args, 99, &["slot_gap"], Some(mmu(0.75)))?,
                wall: num(args, 99, &["wall"], Some(mmu(2.0)))?,
                below: num(args, 99, &["below"], Some(mmu(1.5)))?,
                above: num(args, 99, &["above"], Some(mmu(1.5)))?,
                mm,
            };
            p.pitch = match args.get(1, &["pitch"]) {
                Some(x) => x
                    .as_num()
                    .filter(|x| x.is_finite() && *x > 0.0)
                    .ok_or("'pitch' must be a number > 0")?,
                None => marble::default_pitch(&p),
            };
            let part = string(args, 99, &["part"])?.unwrap_or_else(|| "screw".into());
            match part.as_str() {
                "screw" => {
                    let (m, n) = marble::archimedes_screw(&p, args.op_id)?;
                    notes(n);
                    mesh(m)
                }
                "tube" => mesh(marble::screw_tube(&p, args.op_id)?),
                "marble" => {
                    let turn = num(args, 99, &["turn"], Some(0.0))?;
                    mesh(marble::screw_marble(&p, turn, args.op_id)?)
                }
                other => Err(format!(
                    "part must be \"screw\", \"tube\" or \"marble\" (got \"{other}\")"
                )),
            }
        }
        "funnel" => {
            allow(
                args,
                &["d_top", "d_out", "h", "wall", "spout", "ball"],
                true,
            )?;
            let ball = num(args, 99, &["ball"], Some(mmu(16.0)))?;
            let d_top = num(args, 0, &["d_top"], None)?;
            let d_out = num(args, 1, &["d_out"], Some(ball + mmu(2.0)))?;
            let h = num(args, 2, &["h"], None)?;
            let (m, n) = marble::funnel(
                d_top,
                d_out,
                h,
                num(args, 99, &["wall"], Some(mmu(1.6)))?,
                num(args, 99, &["spout"], Some(mmu(5.0)))?,
                ball,
                mm,
                args.op_id,
            )?;
            notes(with_line(n, args.line));
            mesh(m)
        }
        _ => Err(format!("unknown hardware function '{name}'")),
    }
}

fn flats_of(val: Option<ExtVal>) -> Result<shafts::Flats, String> {
    Ok(match val {
        None => shafts::Flats::Round,
        Some(ExtVal::Num(0.0)) => shafts::Flats::Round,
        Some(ExtVal::Num(1.0)) => shafts::Flats::One,
        Some(ExtVal::Num(2.0)) => shafts::Flats::Two,
        Some(ExtVal::Str(s)) if s == "hex" => shafts::Flats::Hex,
        Some(ExtVal::Str(s)) if s == "d" || s == "D" => shafts::Flats::One,
        _ => return Err("flats must be 0, 1, 2 or \"hex\"".into()),
    })
}

/// Across-flat distance from an axis-to-flat `dflat` (or the default depth).
fn across_flat(d: f64, dflat: Option<f64>, flats: shafts::Flats, mm: f64) -> Result<f64, String> {
    let r = 0.5 * d;
    let df = dflat.unwrap_or(r - (0.5 / mm).max(0.1 * d));
    if !(df > 0.0 && df < r) {
        return Err(format!(
            "dflat must be between 0 and the radius {} (got {df})",
            r
        ));
    }
    Ok(match flats {
        shafts::Flats::Two => 2.0 * df,
        _ => r + df,
    })
}
