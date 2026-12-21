//! Small helpers shared by the hardware builders: teardrop holes, prisms along any axis, notes,
//! and the "bought hardware" (vitamin) tag that keeps a part out of print exports.

use crate::decl;
use crate::rigid::{transformed, Rigid};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_extrude_2d, make_loft_ext};
use sculta_core::PolyMesh;
use sculta_lang::ext::{ExtArgs, ExtVal};
use std::f64::consts::{FRAC_PI_4, PI, SQRT_2};

/// Face tag marking bought hardware (a steel shaft, a motor, a marble): the part is drawn and
/// checked, but left out of print exports. The rest of the tag describes it.
pub const TAG_VITAMIN: &str = "mech:vitamin:";

pub fn vitamin(mesh: &mut PolyMesh, what: &str) {
    mesh.tag_all_faces(&format!("{TAG_VITAMIN}{}", what.replace(':', " ")));
}

/// The description of a part tagged as bought hardware (most of its faces carry the tag).
pub fn vitamin_of(mesh: &PolyMesh) -> Option<String> {
    let mut found = None;
    let mut n = 0usize;
    for f in &mesh.faces {
        if let Some(t) = f
            .tags
            .iter()
            .find_map(|t| t.as_str().strip_prefix(TAG_VITAMIN))
        {
            n += 1;
            if found.is_none() {
                found = Some(t.to_string());
            }
        }
    }
    (2 * n > mesh.faces.len()).then_some(found).flatten()
}

/// A design note shown with `sculta-mech check`; notes starting with "ERROR " count as issues.
pub fn note(text: String) {
    decl::with(|d| d.notes.push(text));
}

/// World +Z expressed in the local frame of a part placed with `rot=` (None without `rot=`).
pub fn local_up(args: &ExtArgs) -> Result<Option<Vec3>, String> {
    let Some(rot) = args.kw.get("rot").or_else(|| args.kw.get("rotate")) else {
        return Ok(None);
    };
    let r = crate::ext::vec3(rot)?;
    let m = Vec3::euler_xyz_deg_matrix(r.x, r.y, r.z);
    Ok(Some(Vec3::new(m[2][0], m[2][1], m[2][2])))
}

/// Where a hole along local `axis` points its 45° teardrop tip, as a unit 2D direction in the
/// plane given by `(e1, e2)`: `teardrop=false` never, `true` always (local +e2 without `rot=`),
/// `"auto"` (the default) when `rot=` lays the axis within 45° of horizontal.
pub fn teardrop_dir(
    args: &ExtArgs,
    axis: Vec3,
    e1: Vec3,
    e2: Vec3,
) -> Result<Option<(f64, f64)>, String> {
    let mode = match args.kw.get("teardrop") {
        None => "auto".to_string(),
        Some(ExtVal::Bool(b)) => if *b { "true" } else { "false" }.to_string(),
        Some(ExtVal::Num(n)) => if *n != 0.0 { "true" } else { "false" }.to_string(),
        Some(ExtVal::Str(s)) => s.to_ascii_lowercase(),
        Some(_) => return Err("teardrop must be true, false or \"auto\"".into()),
    };
    let up = local_up(args)?;
    let project = |u: Vec3| -> Option<(f64, f64)> {
        let (a, b) = (u.dot(e1), u.dot(e2));
        let l = (a * a + b * b).sqrt();
        (l > 1e-9).then(|| (a / l, b / l))
    };
    match mode.as_str() {
        "false" | "no" | "off" => Ok(None),
        "true" | "yes" | "on" => Ok(Some(up.and_then(project).unwrap_or((0.0, 1.0)))),
        "auto" => Ok(match up {
            Some(u) if u.dot(axis).abs() < FRAC_PI_4.cos() => project(u),
            _ => None,
        }),
        other => Err(format!(
            "teardrop must be true, false or \"auto\" (got \"{other}\")"
        )),
    }
}

/// A circle of radius `r` (n points, CCW), or with a 45° teardrop tip toward `up`, so a
/// horizontal hole prints without support.
pub fn hole_outline(r: f64, up: Option<(f64, f64)>, n: usize) -> Vec<(f64, f64)> {
    match up {
        None => (0..n)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / n as f64;
                (r * a.cos(), r * a.sin())
            })
            .collect(),
        Some((ux, uy)) => {
            let au = uy.atan2(ux);
            let m = n.max(8);
            // From 45° past the tip round the far side to 45° before it, then the tip.
            let mut pts: Vec<(f64, f64)> = (0..=m)
                .map(|i| {
                    let a = au + FRAC_PI_4 + (2.0 * PI - 2.0 * FRAC_PI_4) * i as f64 / m as f64;
                    (r * a.cos(), r * a.sin())
                })
                .collect();
            pts.push((r * SQRT_2 * au.cos(), r * SQRT_2 * au.sin()));
            pts
        }
    }
}

/// `pts` scaled about the origin.
pub fn scaled(pts: &[(f64, f64)], k: f64) -> Vec<(f64, f64)> {
    pts.iter().map(|&(x, y)| (x * k, y * k)).collect()
}

/// Extrude `profile` (u, v) along w from `w0` to `w1`, then place it with u, v, w along the
/// given unit axes (which must be right-handed: u x v = w) and the origin at `at`.
pub fn prism(
    profile: &[(f64, f64)],
    w0: f64,
    w1: f64,
    u: Vec3,
    v: Vec3,
    at: Vec3,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let w = u.cross(v);
    let m = make_extrude_2d(profile, w0, w1, op_id)?;
    let r = Rigid {
        r: [[u.x, v.x, w.x], [u.y, v.y, w.y], [u.z, v.z, w.z]],
        t: at,
    };
    Ok(transformed(&m, &r))
}

/// A hole cutter along Z from `z0` to `z1` with optional 45° chamfers (`c0` at z0, `c1` at z1)
/// that flare beyond the ends by `lip`, so a cut through a face of the same height gets a clean
/// countersink. The outline is scaled radially for the chamfers.
#[expect(
    clippy::too_many_arguments,
    reason = "a hole's outline, span and chamfers are independent"
)]
pub fn chamfered_hole(
    outline: &[(f64, f64)],
    r: f64,
    z0: f64,
    z1: f64,
    c0: f64,
    c1: f64,
    lip: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let mut secs: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
    let k = |rr: f64| scaled(outline, rr / r);
    if c0 > 0.0 {
        secs.push((z0 - lip, k(r + c0 + lip)));
        secs.push((z0 + c0, k(r)));
    } else {
        secs.push((z0 - lip, k(r)));
    }
    if c1 > 0.0 {
        secs.push((z1 - c1, k(r)));
        secs.push((z1 + lip, k(r + c1 + lip)));
    } else {
        secs.push((z1 + lip, k(r)));
    }
    make_loft_ext(&secs, 0, 0.0, false, op_id)
}

/// Add `role` tags to faces by orientation: faces whose normal is square to `axis` get
/// `side`, the rest get `cap`.
pub fn tag_by_normal(mesh: &mut PolyMesh, axis: Vec3, side: &str, cap: &str) {
    for fi in 0..mesh.faces.len() {
        let n = mesh.face_normal(fi);
        let t = if n.dot(axis).abs() < 0.05 { side } else { cap };
        mesh.faces[fi].add_tag(t);
    }
}

/// Regular hexagon with flats parallel to the first axis (vertices on ±u), across flats `af`.
pub fn hexagon(af: f64) -> Vec<(f64, f64)> {
    let r = af / 3f64.sqrt();
    (0..6)
        .map(|i| {
            let a = PI / 3.0 * i as f64;
            (r * a.cos(), r * a.sin())
        })
        .collect()
}

/// Format a length in model units as millimetres for reports.
pub fn mm_text(x: f64, mm: f64) -> String {
    let s = format!("{:.2}", x * mm);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}
