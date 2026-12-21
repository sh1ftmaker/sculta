//! Print-in-place compliant and snap parts: ratchets and pawls, snap fits, detents, bistable switches, flexure presets, ball sockets and Cardan parts.
//!
//! Every part here prints flat on the bed (z = 0 up) with its moving or flexing pieces bending in
//! the XY plane, never across layers. Parts carry their design data in face tags, so the
//! declaration that uses them (`click(...)`) and the checks can read it back wherever the part
//! was moved or turned.

pub mod click;
pub mod geom2;
pub mod ratchet;

use crate::decl::{self, CouplingDecl, CouplingKind, FlexSpec, JointDecl, JointKind};
use crate::ext::{allow, count, num, ref_name, string, Area};
use crate::mechanism::{Coupling, Mechanism, Run};
use crate::rigid::v;
use click::{fmt, ClickModel};
use geom2::{any_info, find_info, p_len, p_sub, Info};
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};
use std::sync::Arc;

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &["ratchet_wheel", "pawl", "click"];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"PRINTED PARTS (print flat on the bed, z = 0 up; everything that flexes bends in XY; gap = print-in-place clearance)
  ratchet_wheel(teeth, r, h, depth=, face=0, chamfer=0, bore=0, hex=0, gap=0.3mm, side="wheel"|"seat")
                                          wheel turning freely counter-clockwise past its pawls; r = tip radius;
                                          face = undercut (deg); chamfer = 45° capture rim; hex = across flats;
                                          side="seat": the cut that holds a chamfered wheel captive in a housing
  pawl(wheel, angle=0, arm=, rise=15, l=6mm, t=0.8mm, width=2.4mm, gap=0.3mm, stagger=0, material="petg",
       side="pawl"|"pocket")             pawl built in place in the tooth gap nearest `angle` (deg) around the
                                          placed wheel, with a flexure web at its pivot; side="pocket": the cut
                                          its carrier needs. stagger = fraction of a pitch (finer resolution)
  click(follower, carrier, driver, name=)  the follower (pawl, snap hook, detent arm) bends on its flexure
                                          (declared from the part's data) only as far as the driver pushes it;
                                          reports lift, spring strain, forces and part checks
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
    let mm = scene.unit.meters_per_unit() * 1000.0;
    let mmu = move |x: f64| x / mm;
    Some(match name {
        "ratchet_wheel" => ratchet_wheel(args, mm, mmu),
        "pawl" => pawl(args, mm, mmu),
        "click" => click_decl(scene, args),
        _ => Err(format!("unknown printed-part function '{name}'")),
    })
}

fn side_of(args: &ExtArgs, allowed: &[&str]) -> Result<String, String> {
    let s = string(args, 99, &["side"])?.unwrap_or_else(|| allowed[0].to_string());
    if !allowed.contains(&s.as_str()) {
        return Err(format!(
            "side must be one of {} (got '{s}')",
            allowed
                .iter()
                .map(|a| format!("\"{a}\""))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    Ok(s)
}

fn material(args: &ExtArgs) -> Result<String, String> {
    crate::ext::material_arg(args)
}

fn ratchet_wheel(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "teeth", "z", "r", "h", "depth", "face", "chamfer", "bore", "hex", "gap", "side",
        ],
        true,
    )?;
    let z = count(args, 0, &["teeth", "z"], None)?;
    let r = num(args, 1, &["r"], None)?;
    let h = num(args, 2, &["h"], None)?;
    let arc_pitch = 2.0 * std::f64::consts::PI * r / z.max(1) as f64;
    let depth = num(
        args,
        99,
        &["depth"],
        Some((0.45 * arc_pitch).clamp(mmu(1.2), mmu(3.0))),
    )?;
    let w = ratchet::Wheel {
        z,
        r,
        rr: r - depth,
        h,
        land: mmu(0.6).min(0.2 * arc_pitch),
        root: mmu(1.0).min(0.25 * arc_pitch),
        face: num(args, 99, &["face"], Some(0.0))?.to_radians(),
        chamfer: num(args, 99, &["chamfer"], Some(0.0))?,
    };
    w.check(mm)?;
    let gap = num(args, 99, &["gap"], Some(mmu(0.3)))?;
    let mesh = match side_of(args, &["wheel", "seat"])?.as_str() {
        "seat" => ratchet::seat(&w, gap, args.op_id)?,
        _ => ratchet::wheel(
            &w,
            num(args, 99, &["bore"], Some(0.0))?,
            num(args, 99, &["hex"], Some(0.0))?,
            args.op_id,
        )?,
    };
    Ok(ExtVal::Mesh(Arc::new(mesh)))
}

fn pawl(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "wheel", "angle", "arm", "rise", "l", "t", "width", "gap", "stagger", "material",
            "side",
        ],
        false,
    )?;
    let wm = args
        .get(0, &["wheel"])
        .and_then(ExtVal::as_mesh)
        .ok_or("pawl needs the ratchet wheel part first: pawl(wheel, angle=...)")?;
    let (w, c, th, z0) = ratchet::find_wheel(wm)?;
    let spec = ratchet::PawlSpec {
        angle: num(args, 1, &["angle"], Some(0.0))?.to_radians(),
        arm: num(args, 99, &["arm"], Some((0.8 * w.r).max(mmu(10.0))))?,
        rise: num(args, 99, &["rise"], Some(15.0))?.to_radians(),
        gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
        l: num(args, 99, &["l"], Some(mmu(6.0)))?,
        t: num(args, 99, &["t"], Some(mmu(0.8)))?,
        width: num(args, 99, &["width"], Some(mmu(2.4)))?,
        stagger: num(args, 99, &["stagger"], Some(0.0))?,
        material: material(args)?,
    };
    if spec.t * mm < 0.4 {
        return Err(format!(
            "t = {} mm is thinner than one 0.4 mm extrusion; use t >= 0.8 mm",
            fmt(spec.t * mm)
        ));
    }
    let pw = ratchet::layout(&w, c, th, z0, &spec)?;
    let pocket = side_of(args, &["pawl", "pocket"])? == "pocket";
    Ok(ExtVal::Mesh(Arc::new(ratchet::pawl_mesh(
        &pw, &spec, pocket, args.op_id,
    )?)))
}

/// Design data with a flexure: (kind, data).
fn flex_info(mesh: &sculta_core::PolyMesh) -> Option<Info> {
    let i = any_info(mesh)?;
    (i.num("px").is_some() && i.num("l").is_some()).then_some(i)
}

/// `click(follower, carrier, driver)`: declare the follower's flexure (from its part data) unless
/// it already has a joint, then the click coupling.
fn click_decl(scene: &mut Scene, args: &ExtArgs) -> Result<ExtVal, String> {
    allow(args, &["follower", "carrier", "driver", "name"], false)?;
    let fol = ref_name(scene, args, 0, &["follower"], true)?
        .ok_or("the follower cannot be the ground")?;
    let carrier = ref_name(scene, args, 1, &["carrier"], true)?;
    let driver = ref_name(scene, args, 2, &["driver"], true)?.ok_or(
        "the driver must be a part (the wheel, catch or notched part that pushes the follower)",
    )?;
    if driver == fol || carrier.as_deref() == Some(fol.as_str()) {
        return Err("follower, carrier and driver must be three different parts".into());
    }
    let has_joint = decl::with(|d| d.joints.iter().any(|j| j.child == fol));
    if !has_joint {
        let mesh = scene.get_part(&fol).map_err(|e| e.to_string())?;
        let i = flex_info(mesh).ok_or_else(|| {
            format!(
                "'{fol}' has no joint and no built-in flexure: declare flexure({fol}, ...) or revolute({fol}, ...) first"
            )
        })?;
        let spec = FlexSpec {
            l: i.get("l")?,
            t: i.get("t")?,
            w: i.get("w")?,
            dir: Some(v(i.get("dx")?, i.get("dy")?, 0.0)),
            material: i.str("mat").unwrap_or("petg").to_string(),
            slices: 8,
        };
        let jd = JointDecl {
            name: fol.clone(),
            kind: JointKind::Flexure(spec),
            child: fol.clone(),
            parent: carrier,
            at: v(i.get("px")?, i.get("py")?, i.get("pz")?),
            axis: v(0.0, 0.0, 1.0),
            range: None,
            line: args.line,
        };
        decl::with(|d| {
            if d.joints.iter().any(|j| j.name == jd.name) {
                return Err(format!(
                    "a joint named '{}' already exists; name the follower part differently",
                    jd.name
                ));
            }
            d.joints.push(jd);
            Ok(())
        })?;
    }
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{driver}~{fol}"));
    decl::with(|d| {
        d.couplings.push(CouplingDecl {
            name: name.clone(),
            kind: CouplingKind::Click,
            a: driver,
            b: fol,
            line: args.line,
        })
    });
    Ok(ExtVal::Str(name))
}

/// Part-specific checks for a click coupling, read from the parts' design data.
pub fn notes(m: &Mechanism, k: &ClickModel) -> Vec<String> {
    let fol = &m.bodies[m.joints[k.joint].child].mesh;
    let drv = &m.bodies[k.driver].mesh;
    let mut out = spring_notes(m, k);
    let unit = if k.turn { "N·mm" } else { "N" };
    if let (Some(p), Some(_)) = (find_info(fol, "pawl"), find_info(drv, "ratchet")) {
        match ratchet::find_wheel(drv) {
            Ok((w, ..)) => out.extend(ratchet_notes(m, k, &p, &w)),
            Err(e) => out.push(format!("ERROR {e}")),
        }
    } else if let Some((fwd, back)) = pushes(m, k) {
        out.push(format!(
            "pushing it over takes up to {} {unit} forward and {} {unit} back (spring only, no friction)",
            fmt(fwd),
            fmt(back)
        ));
    }
    out
}

/// The follower's spring: strain at full lift and the work to push it over.
fn spring_notes(m: &Mechanism, k: &ClickModel) -> Vec<String> {
    let mut out = Vec::new();
    let j = &m.joints[k.joint];
    let JointKind::Flexure(f) = &j.kind else {
        return out;
    };
    let Some(mat) = crate::materials::find(&f.material) else {
        return out;
    };
    let mm = m.unit_mm;
    let psi = k.lift.max();
    let strain = f.t * psi / (2.0 * f.l);
    let safe = (2.0 * mat.strain_limit * f.l / f.t).to_degrees();
    out.push(if strain > mat.strain_limit {
        format!(
            "ERROR its spring bends {:.1}° per click: {:.2}% strain over the {:.1}% {} limit (safe ±{}°); lengthen the web (l) or thin it (t)",
            psi.to_degrees(),
            strain * 100.0,
            mat.strain_limit * 100.0,
            mat.id,
            fmt(safe)
        )
    } else {
        format!(
            "spring web {}x{} mm bends {:.1}° per click: {:.2}% strain (limit {:.1}% for {})",
            fmt(f.l * mm),
            fmt(f.t * mm),
            psi.to_degrees(),
            strain * 100.0,
            mat.strain_limit * 100.0,
            mat.id
        )
    });
    if mat.id == "pla" {
        out.push(
            "PLA creeps and fatigues: the spring weakens over time; print it in PETG, PP or nylon"
                .into(),
        );
    }
    out
}

/// Largest push (torque in N·mm, or force in N) to move the driver forward and back against
/// the follower's spring, frictionless: E = ½ K ψ², push = dE/ds.
pub fn pushes(m: &Mechanism, k: &ClickModel) -> Option<(f64, f64)> {
    let kf = m.flex_stiffness(&m.joints[k.joint])?;
    let (mut fwd, mut back) = (0.0f64, 0.0f64);
    for i in 0..k.lift.ys.len() {
        let push = kf * k.lift.ys[i] * k.lift.slope(i);
        fwd = fwd.max(push);
        back = back.max(-push);
    }
    let scale = if k.turn { 1.0 } else { 1.0 / m.unit_mm };
    Some((fwd * scale, back * scale))
}

fn ratchet_notes(m: &Mechanism, k: &ClickModel, p: &Info, w: &ratchet::Wheel) -> Vec<String> {
    let mut out = Vec::new();
    let mm = m.unit_mm;
    let pitch = w.pitch().to_degrees();
    out.push(format!(
        "ratchet: {} teeth, pitch {}°, {} mm deep; turns freely counter-clockwise (seen from +Z) past the pawl, locks clockwise",
        w.z,
        fmt(pitch),
        fmt((w.r - w.rr) * mm)
    ));
    let get = |key: &str| p.num(key).unwrap_or(0.0);
    let (c, n, o, piv) = (
        (get("cx"), get("cy")),
        (get("nx"), get("ny")),
        (get("ox"), get("oy")),
        (get("px"), get("py")),
    );
    // Line of action through the contact along the face normal: centre and pivot on opposite
    // sides means the load pulls the pawl into the teeth.
    let side = |q: (f64, f64)| geom2::p_cross(n, p_sub(q, c));
    let (so, sp) = (side(o), side(piv));
    if so * sp < 0.0 {
        out.push(format!(
            "tooth-face normal passes between the wheel centre and the pawl pivot ({} mm inside the pivot): load pulls the pawl into the teeth",
            fmt(sp.abs() * mm)
        ));
    } else {
        out.push(format!(
            "ERROR the tooth-face normal passes outside the pawl pivot ({} mm): under load the face pushes the pawl out of the teeth; raise rise= or undercut the face (face=)",
            fmt(sp.abs() * mm)
        ));
    }
    let engage = get("engage");
    let depth = w.r - w.rr;
    out.push(if engage < 0.5 * depth {
        format!(
            "the tip covers only {} of the {} mm face (it prints lifted, with no preload): it holds less",
            fmt(engage * mm),
            fmt(depth * mm)
        )
    } else {
        format!(
            "the tip covers {} of the {} mm face",
            fmt(engage * mm),
            fmt(depth * mm)
        )
    });
    // Tip shear across the tip where it leaves the gap; tooth shear across its root.
    let mat = crate::materials::find(p.str("mat").unwrap_or("petg"));
    if let Some(mat) = mat {
        let tau = 0.5 * mat.yield_mpa;
        let h = w.h * mm;
        let tip = get("tipw") * mm * h * tau;
        let tooth = (w.pitch() - w.root / w.rr) * w.rr * mm * h * tau;
        let rc = p_len(p_sub(c, o)) * mm;
        let f = tip.min(tooth);
        let (weak, other, other_f) = if tip <= tooth {
            ("pawl tip", "tooth root", tooth)
        } else {
            ("tooth root", "pawl tip", tip)
        };
        out.push(format!(
            "shear limit: about {} N at the face ({} N·m on the wheel) before the {weak} shears ({other} {} N; shear at 0.5 x yield, no bending, no safety factor)",
            fmt(f),
            fmt(f * rc / 1000.0),
            fmt(other_f)
        ));
    }
    if let Some((fwd, _)) = pushes(m, k) {
        out.push(format!(
            "ratcheting forward takes up to {} N·mm to lift the pawl (spring only, no friction)",
            fmt(fwd)
        ));
    }
    out
}

/// Checks over the solved run.
pub fn run_notes(m: &Mechanism, c: &Coupling, k: &ClickModel, run: &Run) -> Vec<String> {
    let mut out = Vec::new();
    let fol = &m.bodies[c.b_body].mesh;
    let drv = &m.bodies[k.driver].mesh;
    let (Some(p), Some(wi)) = (find_info(fol, "pawl"), find_info(drv, "ratchet")) else {
        return out;
    };
    let Ok(w) = ratchet::Wheel::from_info(&wi) else {
        return out;
    };
    // Backwards drive: the relative turn must never fall back by more than the slop.
    let s = click::inputs(m, k, run);
    let rc = p_len(p_sub(
        (p.num("cx").unwrap_or(0.0), p.num("cy").unwrap_or(0.0)),
        (p.num("ox").unwrap_or(0.0), p.num("oy").unwrap_or(0.0)),
    ))
    .max(1e-9);
    let slop = 1.5 * p.num("gap").unwrap_or(0.0) / rc + 1e-6;
    let mut top = f64::NEG_INFINITY;
    for (f, x) in run.frames.iter().zip(&s) {
        top = top.max(*x);
        if *x < top - slop {
            let at = m
                .drives
                .first()
                .map(|d| {
                    let j = &m.joints[d.joint];
                    format!(
                        " at {}={}{}",
                        j.name,
                        fmt(j.to_user(d.value(f.s))),
                        j.unit_label()
                    )
                })
                .unwrap_or_default();
            out.push(format!(
                "ERROR the wheel is driven backwards against the pawl{at}: it would jam (a ratchet only turns counter-clockwise past its pawl; use one_way(...) for the driving side)"
            ));
            break;
        }
    }
    // Resolution: pawls on the same wheel and carrier, by phase (reported once per group).
    let mut phases: Vec<f64> = Vec::new();
    let mut pawls = 0;
    let mut first: Option<&str> = None;
    for oc in &m.couplings {
        let crate::mechanism::CouplingModel::Click(ok) = &oc.model else {
            continue;
        };
        if ok.driver != k.driver || ok.carrier != k.carrier {
            continue;
        }
        if let Some(pi) = find_info(&m.bodies[oc.b_body].mesh, "pawl") {
            first.get_or_insert(oc.name.as_str());
            pawls += 1;
            let ph = pi.num("phase").unwrap_or(0.0);
            if !phases.iter().any(|q| (q - ph).abs() < 1e-3) {
                phases.push(ph);
            }
        }
    }
    if first == Some(c.name.as_str()) {
        let n = phases.len().max(1);
        out.push(format!(
            "resolution {}° = pitch / {} ({} pawl(s){})",
            fmt(w.pitch().to_degrees() / n as f64),
            n,
            pawls,
            if n < pawls {
                ", in step: they share the load"
            } else if n > 1 {
                ", staggered"
            } else {
                ""
            }
        ));
    }
    out
}
