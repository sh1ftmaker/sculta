//! Friction in printed mechanisms: Coulomb friction in pins, slides, ball and universal joints,
//! gear meshes, worms and lead screws, cams and slots, on top of the quasi-static loads.
//!
//! `friction(...)` turns it on. At every solved pose the constraint forces are found as Lagrange
//! multipliers (the drives' multipliers are the drive efforts), each joint's reaction wrench is
//! measured by moving the part it carries rigidly (virtual work), friction forces follow from
//! the reactions and a coefficient of friction for the pair of materials, and the multipliers
//! are solved again with the friction forces until they agree. A drive effort that keeps
//! growing is a jam (the mechanism self-locks there). Without `friction(...)` nothing changes.
//!
//! - [`table`]: coefficients of friction by material pair, rolling bearings, gear efficiencies.
//! - [`model`]: what each joint and coupling contributes (pin radius, bearing length, contact).
//! - [`statics`]: multipliers, joint reactions and the friction fixed point.
//! - [`report`]: what `check` prints.

pub mod model;
pub mod report;
pub mod statics;
pub mod table;

use crate::decl;
use crate::ext::{allow, flag, num, opt_num, string, Area};
use sculta_core::math::Vec3;
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &["friction"];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"FRICTION (Coulomb, quasi-static; off unless friction() is called; a screen, not a measurement)
  friction(pair=, mu=, static=, lubricated=false, drag=0)
                                          turn friction on: pair="pla/pla" (also petg, abs, pa (pa12, nylon),
                                          pp, tpu, pom, ptfe, steel, brass, aluminium; order free) for every
                                          contact, or by default each contact's pair from its parts' materials
                                          (mat("petg"), mass(material=), gravity(material=), bought steel
                                          parts; else pla); coefficients per pair from a sourced table, with
                                          a screening band; printed-on-printed kinetic values are estimates.
                                          mu= / static= override the kinetic / static coefficient;
                                          lubricated=true uses the greased figures (while the grease lasts);
                                          drag= N·mm adds a constant torque to every plain revolute
                                          (print-in-place stiffness)
  per element: mu= on revolute, slider, ball_joint, universal, cylindrical, gear_pair, rack_pair,
      lead_screw, cam_follower and slot; pin= (radius of the pin or ball) on revolute, ball_joint,
      universal, cylindrical (default: measured from the bore or pin, else 1.5 mm)
  drive(..., at=(x,y,z))                  where a hand or motor pushes the driven part (a slide pulled by
                                          a corner handle cocks in its guide); default: on the joint's axis
      check reports the effort with friction (kinetic μ) next to the frictionless one, the effort to
      start from rest (max of static and kinetic μ), the efficiency over the run, whether the loads
      back-drive the mechanism with the drive released, worm and screw efficiency both ways and
      self-locking by the friction-angle test, the joints and meshes that lose most, an ERROR where a
      mechanism jams from rest (a slide pushed beyond L/(2μ) off its centre line, a steep cam, a
      self-locking screw driven from the nut) and a warning where it would jam at the top of the μ band
"#;

pub const AREA: Area = Area {
    names: NAMES,
    spec: SPEC,
    call,
};

/// `friction(...)` as declared.
#[derive(Debug, Clone)]
pub struct FrictionDecl {
    pub pair: Option<String>,
    pub mu: Option<f64>,
    pub mu_static: Option<f64>,
    pub lubricated: bool,
    /// N·mm per plain revolute.
    pub drag: f64,
    pub line: usize,
}

/// `mu=` / `pin=` given on one joint, coupling or slot (by its name).
#[derive(Debug, Clone)]
pub struct ElementOverride {
    pub name: String,
    pub mu: Option<f64>,
    /// Pin (or ball) radius, model units.
    pub pin: Option<f64>,
}

/// Everything about friction a script declared.
#[derive(Debug, Clone, Default)]
pub struct FrictionDecls {
    pub global: Option<FrictionDecl>,
    pub joints: Vec<ElementOverride>,
    pub couplings: Vec<ElementOverride>,
    pub slots: Vec<ElementOverride>,
    /// `drive(joint, at=)`: where the drive pushes on the driven part (modelled pose).
    pub drive_points: Vec<(String, Vec3)>,
}

/// Run one of this module's functions; `None` when `name` is not one of them.
fn call(scene: &mut Scene, name: &str, args: &ExtArgs) -> Option<Result<ExtVal, String>> {
    if !NAMES.contains(&name) {
        return None;
    }
    let _ = scene;
    Some(run(name, args))
}

fn run(name: &str, args: &ExtArgs) -> Result<ExtVal, String> {
    match name {
        "friction" => {
            allow(args, &["pair", "mu", "static", "lubricated", "drag"], false)?;
            let pair = string(args, 0, &["pair"])?;
            if let Some(p) = &pair {
                table::pair_named(p, false)?;
            }
            let mu = opt_num(args, &["mu"])?;
            let mu_static = opt_num(args, &["static"])?;
            check_mu(mu, "mu")?;
            check_mu(mu_static, "static")?;
            let drag = num(args, 99, &["drag"], Some(0.0))?;
            if drag < 0.0 {
                return Err("drag must be >= 0 (N·mm)".into());
            }
            let lubricated = flag(args, &["lubricated"], false)?;
            decl::with(|d| {
                if d.friction.global.is_some() {
                    return Err("friction(...) is already declared; call it once".to_string());
                }
                d.friction.global = Some(FrictionDecl {
                    pair,
                    mu,
                    mu_static,
                    lubricated,
                    drag,
                    line: args.line,
                });
                Ok(())
            })?;
            Ok(ExtVal::Bool(true))
        }
        _ => Err(format!("unknown friction function '{name}'")),
    }
}

/// A coefficient of friction must be a number in 0..=2.
pub(crate) fn check_mu(mu: Option<f64>, key: &str) -> Result<(), String> {
    match mu {
        Some(m) if !(0.0..=2.0).contains(&m) => Err(format!(
            "{key} is a coefficient of friction (0 to 2; PLA on PLA is about 0.3), got {m}"
        )),
        _ => Ok(()),
    }
}

/// Record `mu=` / `pin=` from a joint, coupling or slot call (`kind`: "joint", "coupling" or
/// "slot"). Does nothing when neither is given.
pub(crate) fn record_override(
    kind: &str,
    name: &str,
    mu: Option<f64>,
    pin: Option<f64>,
) -> Result<(), String> {
    check_mu(mu, "mu")?;
    if pin.is_some_and(|p| p <= 0.0) {
        return Err("pin= is the pin radius and must be > 0".into());
    }
    if mu.is_none() && pin.is_none() {
        return Ok(());
    }
    let o = ElementOverride {
        name: name.to_string(),
        mu,
        pin,
    };
    decl::with(|d| match kind {
        "joint" => d.friction.joints.push(o),
        "coupling" => d.friction.couplings.push(o),
        _ => d.friction.slots.push(o),
    });
    Ok(())
}
