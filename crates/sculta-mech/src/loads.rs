//! Loads, contacts and events: gravity and applied loads, pin-in-slot contact, engagement windows, event timelines.
//!
//! - `gravity`, `mass`, `force`, `torque` and `rubber_band` add a potential (N·mm) that the solver
//!   minimises with the springs and flexures, so undriven motion settles under the loads; the drive effort is
//!   the derivative of the total along the path.
//! - `slot` puts a pin on one part in a straight, polyline or arc slot of another, with the pin's
//!   place along the slot as an extra solver unknown; `slot_cut` builds the matching cutter.
//! - `engage` couples two joints only while a third (a shift fork) is inside a window.
//! - `advantage` reports a mechanical-advantage curve and dead centres.
//! - Events (one-way couplings engaging and holding, hard stops, slot ends, Geneva and cam
//!   phases, engagement, dead centres) are found along the run and located by bisection.

pub mod band;
pub mod contact;
pub mod events;
pub mod model;
pub mod report;
pub mod statics;

pub use model::{attach, Extras, LoadDecls};

use crate::decl;
use crate::ext::{allow, axis_of, num, opt_num, pair, ref_name, string, vec3, Area};
use band::{BandDecl, BandLaw, BandSet};
use model::{
    AdvantageDecl, EngageDecl, ForceDecl, GravityDecl, MassDecl, PathDecl, SlotDecl, TorqueDecl,
};
use sculta_core::math::Vec3;
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};
use std::sync::Arc;

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &[
    "gravity",
    "mass",
    "force",
    "torque",
    "rubber_band",
    "slot",
    "slot_cut",
    "engage",
    "advantage",
];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"LOADS AND CONTACT (forces in N, torques in N·mm, masses in g; potential energy in N·mm, as the springs)
  gravity(g=9.81, dir=(0,0,-1), material="pla", infill=0.2, walls=1.2mm)
                                          weight of every moving part: volume x density (pla petg abs pp pa12 tpu
                                          steel stainless brass aluminium) x printed fill (a `walls` shell plus
                                          `infill` of the inside: a 20 mm cube is ~0.49 solid, a 4 mm link ~0.9);
                                          a part's mat("petg") sets its material
  mass(part, grams=, material=, infill=, walls=, com=(x,y,z))   per-part override; hardware: grams=, or
                                          material="steel" (solid); com= moves the centre of mass
  force(part, (fx,fy,fz), at=(x,y,z), name=)   constant world force on a part (at=: its centre of mass)
  torque(joint, value, name=)             torque on a joint (N·mm; N along a slider)
  rubber_band(a, b, at_a=(x,y,z), at_b=(x,y,z), rest=|pull=, size=(w,t)|k=, strands=2, shear=0.36, name=)
                                          pulls at_a on a toward at_b on b (a part or "ground"); only pulls, slack
                                          when shorter than rest= (a loop's flat length); or pull= N in the modelled
                                          pose. size= is one strand's unstretched width x thickness (rubber, shear=
                                          MPa); k= N/mm is a measured rate for the whole band. check reports length,
                                          stretch, pull and where it goes slack; drawn in renders, never printed
      undriven joints settle under the loads; check reports the drive effort along the path (push / hold
      back, peak and where) and the holding force at the end
  slot(pin, slotted, at=(x,y,z), path=[p0, p1, ...], axis="z", name=)   the point at= on `pin` rides the
                                          centre line of a straight (2 points) or polyline slot in `slotted`;
                                          (x, y) points take the z of at=
  slot(pin, slotted, at=, centre=(x,y,z), arc=(from, to), axis="z")   ... or an arc slot about centre through
                                          at= (angles in degrees from +X); the slot ends are stops; running off
                                          them is an ERROR; check reports how much of the slot the pin uses
  slot_cut(path=[...] | centre=, arc=(from, to), r=, width=, h=)   slot-shaped solid (round ends) in the XY
                                          plane, centred on the path's height (give (x, y, z) points), h tall,
                                          to cut() from the slotted part; width = pin diameter + 2 x clearance
  engage(a, b, when=("fork", lo, hi), ratio=1, name=)   dog clutch: joint b = ratio x joint a while joint
                                          "fork" is inside lo..hi, locked where it crossed in; outside, b is free
                                          (it settles under the loads or on a stop); also by=fork, window=(lo, hi)
  advantage(input, output, arm=, out_arm=, hand=, name=)   mechanical advantage (output force / input force,
                                          input pushed at arm= from its axis), dead centres; hand= N gives the
                                          output force along the path (toggle clamps)
  check also lists events along the run (one-way engage/hold, stops, slot ends, Geneva and cam phases,
  engagement, dead centres), located by bisection, and includes them in --json
"#;

pub const AREA: Area = Area {
    names: NAMES,
    spec: SPEC,
    call,
};

/// Run one of this module's functions; `None` when `name` is not one of them.
fn call(scene: &mut Scene, name: &str, args: &ExtArgs) -> Option<Result<ExtVal, String>> {
    if !NAMES.contains(&name) {
        return None;
    }
    Some(run(scene, name, args))
}

fn run(scene: &mut Scene, name: &str, args: &ExtArgs) -> Result<ExtVal, String> {
    let mm = scene.unit.meters_per_unit() * 1000.0;
    let mmu = |x: f64| x / mm;
    match name {
        "gravity" => {
            allow(args, &["g", "dir", "material", "infill", "walls"], false)?;
            let g = num(args, 0, &["g"], Some(9.81))?;
            if g < 0.0 {
                return Err("g must be >= 0 (point dir= the other way instead)".into());
            }
            let dir = match args.get(1, &["dir"]) {
                Some(v) => axis_of(v)?,
                None => Vec3::new(0.0, 0.0, -1.0),
            };
            let material = string(args, 99, &["material"])?.unwrap_or_else(|| "pla".into());
            check_material(&material)?;
            let infill = num(args, 99, &["infill"], Some(model::INFILL))?;
            check_infill(infill)?;
            let walls = num(args, 99, &["walls"], Some(mmu(model::WALLS_MM)))?;
            if walls < 0.0 {
                return Err("walls must be >= 0".into());
            }
            decl::with(|d| {
                d.loads.gravity = Some(GravityDecl {
                    g,
                    dir,
                    material,
                    infill,
                    walls,
                    line: args.line,
                })
            });
            Ok(ExtVal::Num(g))
        }
        "mass" => {
            allow(
                args,
                &["part", "grams", "material", "infill", "walls", "com"],
                false,
            )?;
            let part = ref_name(scene, args, 0, &["part"], true)?
                .ok_or("mass needs a part (not the ground)")?;
            let grams = opt_num(args, &["grams"])?.or(match args.pos.get(1) {
                Some(v) => Some(v.as_num().ok_or("grams must be a number")?),
                None => None,
            });
            if grams.is_some_and(|g| g < 0.0) {
                return Err("grams must be >= 0".into());
            }
            let material = string(args, 99, &["material"])?;
            if let Some(m) = &material {
                check_material(m)?;
            }
            let infill = opt_num(args, &["infill"])?;
            if let Some(f) = infill {
                check_infill(f)?;
            }
            let walls = opt_num(args, &["walls"])?;
            let com = args.get(99, &["com"]).map(vec3).transpose()?;
            decl::with(|d| {
                d.loads.masses.push(MassDecl {
                    part: part.clone(),
                    grams,
                    material,
                    infill,
                    walls,
                    com,
                    line: args.line,
                })
            });
            Ok(ExtVal::Str(part))
        }
        "force" => {
            allow(args, &["part", "force", "value", "at", "name"], false)?;
            let part = ref_name(scene, args, 0, &["part"], true)?
                .ok_or("force needs a part (not the ground)")?;
            let f = vec3(
                args.get(1, &["force", "value"])
                    .ok_or("force needs (fx, fy, fz) in newtons")?,
            )?;
            let at = args.get(99, &["at"]).map(vec3).transpose()?;
            let n = string(args, 99, &["name"])?.unwrap_or_else(|| format!("force_{part}"));
            decl::with(|d| {
                if d.loads.forces.iter().any(|x| x.name == n) {
                    return Err(format!(
                        "a force named '{n}' already exists (give this one name=\"...\")"
                    ));
                }
                d.loads.forces.push(ForceDecl {
                    name: n.clone(),
                    part,
                    force: f,
                    at,
                    line: args.line,
                });
                Ok(())
            })?;
            Ok(ExtVal::Str(n))
        }
        "torque" => {
            allow(args, &["joint", "value", "name"], false)?;
            let joint = ref_name(scene, args, 0, &["joint"], false)?
                .ok_or("torque needs a joint or jointed part")?;
            let value = num(args, 1, &["value"], None)?;
            let n = string(args, 99, &["name"])?.unwrap_or_else(|| format!("torque_{joint}"));
            decl::with(|d| {
                d.loads.torques.push(TorqueDecl {
                    name: n.clone(),
                    joint,
                    value,
                    line: args.line,
                })
            });
            Ok(ExtVal::Str(n))
        }
        "rubber_band" => {
            allow(
                args,
                &[
                    "a", "b", "at_a", "at_b", "rest", "pull", "k", "size", "strands", "shear",
                    "name",
                ],
                false,
            )?;
            if args.get(0, &["a"]).is_none() || args.get(1, &["b"]).is_none() {
                return Err("rubber_band needs two parts: rubber_band(a, b, at_a=, at_b=, ...); \"ground\" is the fixed world".into());
            }
            let a = ref_name(scene, args, 0, &["a"], true)?;
            let b = ref_name(scene, args, 1, &["b"], true)?;
            if a == b {
                return Err("rubber_band: a and b must be different parts".into());
            }
            let point = |k: &str| -> Result<Vec3, String> {
                vec3(args.get(99, &[k]).ok_or_else(|| {
                    format!(
                        "rubber_band needs {k}=(x, y, z): where it hooks on, in the modelled pose"
                    )
                })?)
            };
            let (at_a, at_b) = (point("at_a")?, point("at_b")?);
            if crate::rigid::sub(at_a, at_b).len() * mm < 1e-6 {
                return Err("rubber_band: at_a and at_b are the same point".into());
            }
            let positive = |k: &str| -> Result<Option<f64>, String> {
                match opt_num(args, &[k])? {
                    Some(v) if !(v > 0.0 && v.is_finite()) => Err(format!("{k} must be > 0")),
                    v => Ok(v),
                }
            };
            let law = match (positive("k")?, args.get(99, &["size"])) {
                (Some(k), None) => {
                    if args.get(99, &["strands"]).is_some() || args.get(99, &["shear"]).is_some() {
                        return Err("strands= and shear= go with size=; k= is the whole band's rate".into());
                    }
                    BandLaw::Linear { k }
                }
                (None, Some(s)) => {
                    let (w, t) = pair(s)?;
                    if !(w > 0.0 && t > 0.0) {
                        return Err("size=(w, t) must be > 0: one strand's width and thickness, unstretched".into());
                    }
                    BandLaw::Rubber {
                        w: w * mm,
                        t: t * mm,
                        strands: positive("strands")?.unwrap_or(2.0),
                        shear: positive("shear")?.unwrap_or(band::SHEAR_MPA),
                    }
                }
                (Some(_), Some(_)) => return Err("give size= or k=, not both".into()),
                (None, None) => {
                    return Err("rubber_band needs size=(width, thickness) of one strand, or k= (N/mm) measured by hanging a weight on it".into())
                }
            };
            let set = match (positive("rest")?, opt_num(args, &["pull"])?) {
                (Some(r), None) => BandSet::Rest(r),
                (None, Some(p)) if p >= 0.0 && p.is_finite() => BandSet::Pull(p),
                (None, Some(_)) => return Err("pull must be >= 0 (a band cannot push)".into()),
                (Some(_), Some(_)) => return Err("give rest= or pull=, not both".into()),
                (None, None) => {
                    return Err("rubber_band needs rest= (its unstretched length) or pull= (N in the modelled pose)".into())
                }
            };
            let n = string(args, 99, &["name"])?.unwrap_or_else(|| {
                format!(
                    "band_{}",
                    b.clone().or_else(|| a.clone()).unwrap_or_default()
                )
            });
            decl::with(|d| {
                if d.loads.bands.iter().any(|x| x.name == n) {
                    return Err(format!(
                        "a rubber band named '{n}' already exists (give this one name=\"...\")"
                    ));
                }
                d.loads.bands.push(BandDecl {
                    name: n.clone(),
                    a,
                    b,
                    at_a,
                    at_b,
                    law,
                    set,
                    line: args.line,
                });
                Ok(())
            })?;
            Ok(ExtVal::Str(n))
        }
        "slot" => {
            allow(
                args,
                &[
                    "pin", "slotted", "at", "path", "centre", "center", "arc", "axis", "name",
                    "mu",
                ],
                false,
            )?;
            let pin =
                ref_name(scene, args, 0, &["pin"], true)?.ok_or("the pin cannot be the ground")?;
            let slotted = ref_name(scene, args, 1, &["slotted"], true)?
                .ok_or("the slotted part cannot be the ground; name a fixed part")?;
            let at = vec3(
                args.get(99, &["at"])
                    .ok_or("slot needs at=(x, y, z): the pin's centre in the modelled pose")?,
            )?;
            let axis = match args.get(99, &["axis"]) {
                Some(v) => axis_of(v)?,
                None => Vec3::new(0.0, 0.0, 1.0),
            };
            let path = path_arg(args, at.z, false)?;
            let n = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{pin}~{slotted}"));
            decl::with(|d| {
                d.loads.slots.push(SlotDecl {
                    name: n.clone(),
                    pin,
                    slotted,
                    at,
                    path,
                    axis,
                    line: args.line,
                })
            });
            crate::friction::record_override("slot", &n, opt_num(args, &["mu"])?, None)?;
            Ok(ExtVal::Str(n))
        }
        "slot_cut" => {
            allow(
                args,
                &["path", "centre", "center", "arc", "r", "width", "h"],
                true,
            )?;
            let w = num(args, 99, &["width"], None)?;
            let h = num(args, 99, &["h"], None)?;
            if !(w > 0.0 && h > 0.0) {
                return Err("slot_cut needs width > 0 and h > 0".into());
            }
            let decl = path_arg(args, 0.0, true)?;
            let at = match &decl {
                PathDecl::Polyline(p) => p[0],
                PathDecl::Arc {
                    centre, from_deg, ..
                } => {
                    let r = num(args, 99, &["r"], None)?;
                    if r <= 0.0 {
                        return Err("r must be > 0".into());
                    }
                    let a = from_deg.to_radians();
                    Vec3::new(centre.x + r * a.cos(), centre.y + r * a.sin(), centre.z)
                }
            };
            let path = contact::SlotPath::new(&decl, at, Vec3::new(0.0, 0.0, 1.0))?;
            Ok(ExtVal::Mesh(Arc::new(contact::slot_solid(
                &path, w, h, args.op_id,
            )?)))
        }
        "engage" => {
            allow(
                args,
                &["a", "b", "when", "by", "window", "ratio", "name"],
                false,
            )?;
            let a =
                ref_name(scene, args, 0, &["a"], false)?.ok_or("engage: a cannot be the ground")?;
            let b =
                ref_name(scene, args, 1, &["b"], false)?.ok_or("engage: b cannot be the ground")?;
            let (by, lo, hi) = match (args.get(99, &["when"]), args.get(99, &["by"])) {
                (Some(w), None) => {
                    let items = w.as_list().unwrap_or(&[]);
                    match items {
                        [ExtVal::Str(s), lo, hi] => (
                            s.clone(),
                            lo.as_num().ok_or("when=(fork, lo, hi): lo must be a number")?,
                            hi.as_num().ok_or("when=(fork, lo, hi): hi must be a number")?,
                        ),
                        _ => return Err("when= must be (\"fork\", lo, hi) with the shifter's joint name in quotes; or write by=fork, window=(lo, hi)".into()),
                    }
                }
                (None, Some(_)) => {
                    let by = ref_name(scene, args, 99, &["by"], false)?
                        .ok_or("by= cannot be the ground")?;
                    let (lo, hi) = pair(
                        args.get(99, &["window"])
                            .ok_or("by= needs window=(lo, hi)")?,
                    )?;
                    (by, lo, hi)
                }
                (Some(_), Some(_)) => return Err("give when= or by= with window=, not both".into()),
                (None, None) => {
                    return Err(
                        "engage needs when=(\"fork\", lo, hi) or by=fork, window=(lo, hi)".into(),
                    )
                }
            };
            let ratio = num(args, 99, &["ratio"], Some(1.0))?;
            let n = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{a}~{b}"));
            decl::with(|d| {
                d.loads.engages.push(EngageDecl {
                    name: n.clone(),
                    a,
                    b,
                    by,
                    lo,
                    hi,
                    ratio,
                    line: args.line,
                })
            });
            Ok(ExtVal::Str(n))
        }
        "advantage" => {
            allow(
                args,
                &["input", "output", "arm", "out_arm", "hand", "name"],
                false,
            )?;
            let input = ref_name(scene, args, 0, &["input"], false)?
                .ok_or("advantage: input cannot be the ground")?;
            let output = ref_name(scene, args, 1, &["output"], false)?
                .ok_or("advantage: output cannot be the ground")?;
            let hand = opt_num(args, &["hand"])?;
            if hand.is_some_and(|h| h <= 0.0) {
                return Err("hand must be a force > 0 (N)".into());
            }
            let n = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{input}->{output}"));
            decl::with(|d| {
                d.loads.advantages.push(AdvantageDecl {
                    name: n.clone(),
                    input,
                    output,
                    arm: opt_num(args, &["arm"])?,
                    out_arm: opt_num(args, &["out_arm"])?,
                    hand,
                    line: args.line,
                });
                Ok::<(), String>(())
            })?;
            Ok(ExtVal::Str(n))
        }
        _ => Err(format!("unknown loads function '{name}'")),
    }
}

fn check_material(m: &str) -> Result<(), String> {
    crate::materials::density(m).map(|_| ()).ok_or_else(|| {
        format!(
            "unknown material '{m}' (known: {})",
            crate::materials::density_ids()
        )
    })
}

fn check_infill(f: f64) -> Result<(), String> {
    if (0.0..=1.0).contains(&f) {
        Ok(())
    } else {
        Err(format!("infill is a fraction 0..1 (0.2 for 20%), got {f}"))
    }
}

/// `path=[(x,y[,z]), ...]` or `centre=, arc=(from, to)`; 2D points take height `z`.
fn path_arg(args: &ExtArgs, z: f64, cut: bool) -> Result<PathDecl, String> {
    let centre = args.get(99, &["centre", "center"]);
    match (args.get(99, &["path"]), centre) {
        (Some(p), None) => {
            if args.get(99, &["arc"]).is_some() {
                return Err("arc= goes with centre=, not path=".into());
            }
            let items = p
                .as_list()
                .ok_or("path= must be a list of points [(x, y), ...]")?;
            let mut pts = Vec::new();
            for it in items {
                match it.as_nums().as_deref() {
                    Some([x, y]) => pts.push(Vec3::new(*x, *y, z)),
                    Some([x, y, zz]) => pts.push(Vec3::new(*x, *y, *zz)),
                    _ => return Err("path= points must be (x, y) or (x, y, z)".into()),
                }
            }
            if pts.len() < 2 {
                return Err("path= needs at least two points".into());
            }
            Ok(PathDecl::Polyline(pts))
        }
        (None, Some(c)) => {
            let centre = match c.as_nums().as_deref() {
                Some([x, y]) => Vec3::new(*x, *y, z),
                Some([x, y, zz]) => Vec3::new(*x, *y, *zz),
                _ => return Err("centre= must be (x, y) or (x, y, z)".into()),
            };
            let (from_deg, to_deg) = pair(
                args.get(99, &["arc"])
                    .ok_or("an arc slot needs arc=(from, to) in degrees")?,
            )?;
            Ok(PathDecl::Arc {
                centre,
                from_deg,
                to_deg,
            })
        }
        (Some(_), Some(_)) => Err("give path= or centre= with arc=, not both".into()),
        (None, None) => Err(if cut {
            "slot_cut needs path=[...] or centre=, r=, arc=(from, to)".into()
        } else {
            "slot needs path=[...] (straight or polyline) or centre= with arc=(from, to)".into()
        }),
    }
}
