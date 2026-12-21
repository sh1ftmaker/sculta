//! Gear drives beyond plain spur pairs: profile shift, gear strength, crossed helical, cycloidal and intermittent gears.
//!
//! - [`shift`]: working centre distance of profile-shifted pairs, undercut limit, tip land.
//!   `spur(..., shift=)`, `ring_gear(..., shift=)` and `gear_cd(..., shift=(x1, x2))` use it.
//! - [`strength`]: Lewis bending screen for every gear pair, with `gear_pair(..., torque=,
//!   material=)`, and the printable tip land.
//! - [`helical`]: `crossed_helical` gears on skew shafts and their placement checks.
//! - [`cycloid`]: cycloidal reducer parts and the `cycloid_pair` coupling.

pub mod cycloid;
pub mod helical;
pub mod shift;
pub mod strength;

use crate::analysis::{CouplingReport, Effort, JointReport};
use crate::decl::{self, CouplingDecl, CouplingKind, Settings};
use crate::ext::{allow, count, num, opt_num, ref_name, string, Area};
use crate::mechanism::Mechanism;
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};
use std::sync::Arc;

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &[
    "crossed_helical",
    "crossed_cd",
    "gear_torque",
    "cycloid_disc",
    "cycloid_ring",
    "cycloid_output",
    "cycloid_pair",
];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"GEAR DRIVES (profile shift, strength, crossed helical, cycloidal)
  spur(..., shift=0) | ring_gear(..., shift=0)    profile shift x in modules (0.3-0.6 typical for small pinions;
                                          no undercut while x >= (17 - z) / 17 at 20°)
  gear_cd(z1, z2, m, internal=false, shift=(x1, x2), pa=20)   working centre distance of a shifted pair
  gear_pair(a, b, torque=, material="petg")   torque on a (N·mm) for the Lewis strength screen; every pair
                                          reports its allowable torque per gear and the printable tip land
  gear_torque(z, m, h, material="petg", shift=0, pa=20, helix=0)   allowable torque (N·mm), Lewis, one gear
  crossed_helical(z, mn=1, h=5mn, helix=45, bore=0, pa=20, backlash=, dflat=, phase=0)
                                          helical gear for skew shafts, given in the normal plane; a pair takes
                                          same-hand helices summing to the shaft angle; gear_pair couples them
  crossed_cd(z1, z2, mn=1, helix1=45, shaft=90)   their centre distance mn/2 (z1/cos b1 + z2/cos b2)
  cycloid_disc(pins, r, pin_r, e, h=6mm, bore=0, dflat=, out_pins=0, out_r=, out_at=, gap=0.2mm, phase=0)
                                          disc with pins-1 lobes, centred; place it at the eccentric (e, 0, z);
                                          holes for out_pins pins of radius out_r on an out_at circle;
                                          phase=180 for a second disc on an eccentric at -e
  cycloid_ring(pins, r, pin_r, h=6mm, rim=4mm)   housing wall with pins half-round pins on an r circle
  cycloid_output(n, pin_r, at_r, length, plate_r=at_r+pin_r+3mm, t=4mm, bore=0)
                                          output plate (z 0..t) with n pins hanging `length` below it
  cycloid_pair(disc, ring_or_output)      disc rolls in the pin ring (ratio -(pins-1)), or the output pins
                                          follow the disc; checks e·pins/r < 1, cusps, holes, eccentricity
"#;

pub const AREA: Area = Area {
    names: NAMES,
    spec: SPEC,
    call,
};

pub(crate) fn fmt(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

/// Add this area's notes to the report's couplings: gear strength and tip lands, shifted-pair
/// geometry, cycloid disc balance. Called once by `analysis::analyse`.
pub(crate) fn report_notes(
    m: &Mechanism,
    settings: &Settings,
    joints: &[JointReport],
    effort: Option<&Effort>,
    reports: &mut [CouplingReport],
) {
    strength::attach(m, settings, joints, effort, reports);
    for (i, note) in cycloid::balance_notes(m) {
        if let Some(r) = reports.get_mut(i) {
            r.notes.push(note);
        }
    }
}

/// Run one of this module's functions; `None` when `name` is not one of them.
fn call(scene: &mut Scene, name: &str, args: &ExtArgs) -> Option<Result<ExtVal, String>> {
    if !NAMES.contains(&name) {
        return None;
    }
    Some(run(scene, name, args))
}

fn run(scene: &mut Scene, name: &str, args: &ExtArgs) -> Result<ExtVal, String> {
    let mm = scene.unit.meters_per_unit() * 1000.0;
    // Lengths given in millimetres, in model units.
    let mmu = |x: f64| x / mm;
    match name {
        "crossed_helical" => {
            allow(
                args,
                &[
                    "z",
                    "teeth",
                    "mn",
                    "m",
                    "module",
                    "h",
                    "helix",
                    "bore",
                    "pa",
                    "pressure_angle",
                    "backlash",
                    "dflat",
                    "phase",
                ],
                true,
            )?;
            let z = count(args, 0, &["z", "teeth"], None)?;
            let mn = num(args, 1, &["mn", "m", "module"], Some(1.0))?;
            let spec = helical::CrossedSpec {
                z,
                mn,
                h: num(args, 2, &["h"], Some(5.0 * mn))?,
                helix_deg: num(args, 99, &["helix"], Some(45.0))?,
                pa_deg: num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                backlash: num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * mn))?,
                bore: num(args, 3, &["bore"], Some(0.0))?,
                dflat: opt_num(args, &["dflat"])?,
                phase_deg: num(args, 99, &["phase"], Some(0.0))?,
            };
            Ok(ExtVal::Mesh(Arc::new(helical::crossed_helical(
                &spec, args.op_id,
            )?)))
        }
        "crossed_cd" => {
            allow(
                args,
                &["z1", "z2", "mn", "m", "module", "helix1", "shaft"],
                false,
            )?;
            Ok(ExtVal::Num(helical::crossed_cd(
                num(args, 0, &["z1"], None)?,
                num(args, 1, &["z2"], None)?,
                num(args, 2, &["mn", "m", "module"], Some(1.0))?,
                num(args, 3, &["helix1"], Some(45.0))?,
                num(args, 4, &["shaft"], Some(90.0))?,
            )?))
        }
        "gear_torque" => {
            allow(
                args,
                &["z", "m", "module", "h", "material", "shift", "pa", "helix"],
                false,
            )?;
            let z = num(args, 0, &["z"], None)?;
            let m = num(args, 1, &["m", "module"], Some(1.0))?;
            let h = num(args, 2, &["h"], Some(5.0 * m))?;
            let material = string(args, 3, &["material"])?
                .unwrap_or_else(|| strength::DEFAULT_MATERIAL.into());
            let (_, sigma, _) = strength::allowable_mpa(&material).ok_or_else(|| {
                format!(
                    "unknown material '{material}' (known: {})",
                    crate::materials::ids()
                )
            })?;
            let shift = num(args, 99, &["shift"], Some(0.0))?;
            shift::check_shift(shift)?;
            if !(z >= 4.0 && m > 0.0 && h > 0.0) {
                return Err("gear_torque needs z >= 4, m > 0 and h > 0".into());
            }
            let cap = strength::capacity(
                z,
                m * mm,
                h * mm,
                num(args, 99, &["pa"], Some(20.0))?,
                shift,
                num(args, 99, &["helix"], Some(0.0))?,
                false,
                sigma,
            );
            Ok(ExtVal::Num(cap.torque_allow))
        }
        "cycloid_disc" => {
            allow(
                args,
                &[
                    "pins", "r", "pin_r", "e", "h", "bore", "dflat", "out_pins", "out_r", "out_at",
                    "gap", "phase",
                ],
                true,
            )?;
            let cyc = cycloid::Cycloid {
                pins: count(args, 0, &["pins"], None)?,
                r: num(args, 1, &["r"], None)?,
                pin_r: num(args, 2, &["pin_r"], None)?,
                e: num(args, 3, &["e"], None)?,
            };
            let n_out = count(args, 99, &["out_pins"], Some(0))?;
            let out = if n_out > 0 {
                cycloid::OutputPins {
                    n: n_out,
                    pin_r: num(args, 99, &["out_r"], None)
                        .map_err(|_| "out_pins needs out_r= (the output pins' radius)")?,
                    at_r: num(args, 99, &["out_at"], None).map_err(|_| {
                        "out_pins needs out_at= (the radius of the output pins' circle)"
                    })?,
                }
            } else {
                cycloid::OutputPins {
                    n: 0,
                    pin_r: 0.0,
                    at_r: 0.0,
                }
            };
            let mesh = cycloid::disc(
                &cyc,
                num(args, 99, &["h"], Some(mmu(6.0)))?,
                num(args, 99, &["bore"], Some(0.0))?,
                opt_num(args, &["dflat"])?,
                &out,
                num(args, 99, &["gap"], Some(mmu(0.2)))?,
                num(args, 99, &["phase"], Some(0.0))?,
                mmu(strength::TIP_LAND_MM),
                args.op_id,
            )?;
            Ok(ExtVal::Mesh(Arc::new(mesh)))
        }
        "cycloid_ring" => {
            allow(args, &["pins", "r", "pin_r", "h", "rim"], true)?;
            let mesh = cycloid::ring(
                count(args, 0, &["pins"], None)?,
                num(args, 1, &["r"], None)?,
                num(args, 2, &["pin_r"], None)?,
                num(args, 3, &["h"], Some(mmu(6.0)))?,
                num(args, 4, &["rim"], Some(mmu(4.0)))?,
                args.op_id,
            )?;
            Ok(ExtVal::Mesh(Arc::new(mesh)))
        }
        "cycloid_output" => {
            allow(
                args,
                &[
                    "n", "pins", "pin_r", "at_r", "length", "plate_r", "t", "bore",
                ],
                true,
            )?;
            let pin_r = num(args, 1, &["pin_r"], None)?;
            let at_r = num(args, 2, &["at_r"], None)?;
            let mesh = cycloid::output(
                count(args, 0, &["n", "pins"], None)?,
                pin_r,
                at_r,
                num(args, 3, &["length"], None)?,
                num(args, 99, &["plate_r"], Some(at_r + pin_r + mmu(3.0)))?,
                num(args, 99, &["t"], Some(mmu(4.0)))?,
                num(args, 99, &["bore"], Some(0.0))?,
                args.op_id,
            )?;
            Ok(ExtVal::Mesh(Arc::new(mesh)))
        }
        "cycloid_pair" => {
            allow(args, &["disc", "a", "other", "b", "name"], false)?;
            let a = ref_name(scene, args, 0, &["disc", "a"], false)?
                .ok_or("the disc cannot be the ground")?;
            let b = ref_name(scene, args, 1, &["other", "b"], false)?
                .ok_or("give the pin housing or the output plate as the second part")?;
            let kind = CouplingKind::Cycloid;
            let cname = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{a}~{b}"));
            decl::with(|d| {
                d.couplings.push(CouplingDecl {
                    name: cname.clone(),
                    kind,
                    a,
                    b,
                    line: args.line,
                })
            });
            Ok(ExtVal::Str(cname))
        }
        other => Err(format!("unknown gear-drive function '{other}'")),
    }
}
