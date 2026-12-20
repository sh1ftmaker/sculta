//! Timing (GT2) and round-belt pulleys, and the belt loop between two of them.
//!
//! Pulleys stand on z = 0 with their axis along +Z. GT2 grooves are approximated by a 0.555 mm
//! radius circle cut 0.75 mm into the outside diameter `z * 2 / pi - 0.508`, the usual printable
//! profile. A round-belt pulley has a semicircular groove for an O-ring cord.

use crate::gears::bore_outline;
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_extrude_2d, make_revolve, make_tube};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

pub const TAG_PULLEY: &str = "mech:pulley";
pub const GT2_PITCH: f64 = 2.0;
const GT2_PLD: f64 = 0.254;
const GT2_GROOVE_R: f64 = 0.555;
const GT2_DEPTH: f64 = 0.75;

#[derive(Debug, Clone)]
pub struct PulleySpec {
    /// `"gt2"` (mm, teeth = `z`) or `"round"` (diameter `d`, cord `cord`).
    pub belt: String,
    pub z: usize,
    pub d: f64,
    pub cord: f64,
    pub h: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
    /// Flange rim height above the teeth; 0 for none (GT2 only).
    pub flange: f64,
    pub flange_t: f64,
    pub unit_mm: f64,
}

pub fn pulley_tag(pitch_r: f64, kind: &str) -> String {
    format!("{TAG_PULLEY}:{kind}:{pitch_r}")
}

/// `(kind, pitch radius)` from a pulley face tag.
pub fn parse_pulley_tag(tag: &str) -> Option<(String, f64)> {
    let rest = tag.strip_prefix(TAG_PULLEY)?.strip_prefix(':')?;
    let (kind, r) = rest.split_once(':')?;
    Some((kind.to_string(), r.parse().ok()?))
}

pub fn pulley_tags(mesh: &PolyMesh) -> Vec<(String, f64)> {
    let mut out: Vec<(String, f64)> = Vec::new();
    for f in &mesh.faces {
        for t in &f.tags {
            if let Some(p) = parse_pulley_tag(t.as_str()) {
                if !out.contains(&p) {
                    out.push(p);
                }
            }
        }
    }
    out
}

fn gt2_outline(z: usize, s: f64) -> Vec<(f64, f64)> {
    // All GT2 sizes are in millimetres; `s` converts them to model units.
    let pd = z as f64 * GT2_PITCH / PI;
    let ro = (0.5 * pd - GT2_PLD) * s;
    let rg = GT2_GROOVE_R * s;
    let rc = ro - (GT2_DEPTH * s - rg);
    let per = 18;
    let n = z * per;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let th = 2.0 * PI * (i as f64) / (n as f64);
        // Nearest groove centre angle.
        let k = (th * z as f64 / (2.0 * PI)).round();
        let d = th - 2.0 * PI * k / z as f64;
        // Ray from the axis at offset angle d against the groove circle centred at radius rc.
        let b = rc * d.cos();
        let disc = rg * rg - rc * rc * d.sin() * d.sin();
        let r = if disc > 0.0 {
            (b - disc.sqrt()).min(ro)
        } else {
            ro
        };
        pts.push((r * th.cos(), r * th.sin()));
    }
    pts
}

pub fn pulley(p: &PulleySpec, op_id: u32) -> Result<(PolyMesh, f64), String> {
    if !(p.h.is_finite() && p.h > 0.0) {
        return Err(format!("h must be > 0 (got {})", p.h));
    }
    match p.belt.as_str() {
        "gt2" => {
            if !(8..=200).contains(&p.z) {
                return Err(format!("GT2 pulley teeth must be in 8..=200 (got {})", p.z));
            }
            let s = 1.0 / p.unit_mm;
            let pitch_r = p.z as f64 * GT2_PITCH / (2.0 * PI) * s;
            let ro = pitch_r - GT2_PLD * s;
            let root = ro - GT2_DEPTH * s;
            if p.bore > 0.0 && p.bore >= root - 0.8 * s {
                return Err(format!(
                    "bore radius {:.3} leaves under 0.8 mm of wall (groove root radius {:.3})",
                    p.bore, root
                ));
            }
            let teeth = gt2_outline(p.z, s);
            let ft = if p.flange > 0.0 {
                p.flange_t.max(0.4 * s)
            } else {
                0.0
            };
            // The toothed core ends inside each flange so no two caps are coplanar.
            let z0 = if ft > 0.0 { 0.5 * ft } else { 0.0 };
            let z1 = if ft > 0.0 { p.h + 1.5 * ft } else { p.h };
            let mut mesh = make_extrude_2d(&teeth, z0, z1, op_id)?;
            if ft > 0.0 {
                let rf = ro + p.flange;
                let ring = |a: f64, b: f64| -> Result<PolyMesh, String> {
                    let c = crate::gears::bore_outline(rf, None);
                    make_extrude_2d(&c, a, b, op_id)
                };
                mesh = boolean_op(&mesh, &ring(0.0, ft)?, BoolOp::Union, None, op_id)?;
                mesh = boolean_op(
                    &mesh,
                    &ring(p.h + ft, p.h + 2.0 * ft)?,
                    BoolOp::Union,
                    None,
                    op_id,
                )?;
            }
            if p.bore > 0.0 {
                let total = mesh.aabb().max.z;
                let cutter =
                    make_extrude_2d(&bore_outline(p.bore, p.dflat), -1.0, total + 1.0, op_id)?;
                mesh = boolean_op(&mesh, &cutter, BoolOp::Difference, None, op_id)?;
            }
            mesh.tag_all_faces(&pulley_tag(pitch_r, "gt2"));
            Ok((mesh, pitch_r))
        }
        "round" | "o-ring" | "oring" => {
            let r = 0.5 * p.d;
            let rg = 0.5 * p.cord + 0.1 * p.cord.max(1e-9);
            if !(r.is_finite() && r > 0.0 && p.cord > 0.0) {
                return Err("round pulley needs d > 0 and cord > 0".into());
            }
            if p.h < 2.0 * rg + 0.2 * p.cord {
                return Err(format!(
                    "h {:.3} is too thin for a {:.3} cord groove (need at least {:.3})",
                    p.h,
                    p.cord,
                    2.0 * rg + 0.2 * p.cord
                ));
            }
            let rb_req = p.bore.max(0.0);
            if rb_req >= r - rg - 0.2 * p.cord {
                return Err("bore leaves no wall under the groove".into());
            }
            // A D bore is cut afterwards; a round one is part of the lathe profile.
            let rb = if p.dflat.is_some() { 0.0 } else { rb_req };
            let zc = 0.5 * p.h;
            let mut prof: Vec<(f64, f64)> = vec![(rb, 0.0), (r, 0.0), (r, zc - rg)];
            let n = 12;
            for i in 1..n {
                let a = -0.5 * PI + PI * (i as f64) / (n as f64);
                // Groove arc bulging inward toward the axis.
                prof.push((r - rg * a.cos(), zc + rg * a.sin()));
            }
            prof.push((r, zc + rg));
            prof.push((r, p.h));
            prof.push((rb, p.h));
            if rb > 0.0 {
                prof.push((rb, 0.0));
            }
            let mut mesh = make_revolve(&prof, 64, op_id)?;
            if rb_req > 0.0 && p.dflat.is_some() {
                let d = make_extrude_2d(&bore_outline(rb_req, p.dflat), -1.0, p.h + 1.0, op_id)?;
                mesh = boolean_op(&mesh, &d, BoolOp::Difference, None, op_id)?;
            }
            let pitch_r = r - rg + 0.5 * p.cord;
            mesh.tag_all_faces(&pulley_tag(pitch_r, "round"));
            Ok((mesh, pitch_r))
        }
        other => Err(format!(
            "belt must be \"gt2\" or \"round\" (got \"{other}\")"
        )),
    }
}

/// Open-belt length around two pulleys of pitch radii `r1`, `r2` at centre distance `c`.
pub fn open_belt_length(r1: f64, r2: f64, c: f64) -> f64 {
    let d = r1 - r2;
    2.0 * (c * c - d * d).max(0.0).sqrt()
        + PI * (r1 + r2)
        + 2.0 * d * (d / c).clamp(-1.0, 1.0).asin()
}

/// Crossed-belt length.
pub fn crossed_belt_length(r1: f64, r2: f64, c: f64) -> f64 {
    let s = r1 + r2;
    2.0 * (c * c - s * s).max(0.0).sqrt() + (r1 + r2) * (PI + 2.0 * (s / c).clamp(-1.0, 1.0).asin())
}

/// Closed centre-line path of an open belt in the plane through `c1` normal to unit `n`.
pub fn belt_path(c1: Vec3, r1: f64, c2: Vec3, r2: f64, n: Vec3) -> Option<Vec<Vec3>> {
    use crate::rigid::{add, mul, sub};
    let dvec = sub(c2, c1);
    let dvec = sub(dvec, mul(n, dvec.dot(n)));
    let c = dvec.len();
    if c <= (r1 - r2).abs() + 1e-9 {
        return None;
    }
    let ex = mul(dvec, 1.0 / c);
    let ey = n.cross(ex);
    let c2p = add(c1, dvec);
    // Angle of the upper tangent point measured from +ex, the same on both pulleys.
    let beta = ((r1 - r2) / c).clamp(-1.0, 1.0).acos();
    let at =
        |centre: Vec3, r: f64, a: f64| add(centre, add(mul(ex, r * a.cos()), mul(ey, r * a.sin())));
    let steps = |arc: f64| ((arc.abs() / 5f64.to_radians()).ceil() as usize).max(12);
    let mut pts = Vec::new();
    // Around pulley 2 from the upper tangent (+beta) down to the lower one (-beta), the outside way.
    let n2 = steps(2.0 * beta);
    for i in 0..=n2 {
        let a = beta - 2.0 * beta * (i as f64) / (n2 as f64);
        pts.push(at(c2p, r2, a));
    }
    // Around pulley 1 from -beta the long way (through pi) back to +beta.
    let n1 = steps(2.0 * PI - 2.0 * beta);
    for i in 0..=n1 {
        let a = -beta - (2.0 * PI - 2.0 * beta) * (i as f64) / (n1 as f64);
        pts.push(at(c1, r1, a));
    }
    pts.pop();
    Some(pts)
}

/// A closed tube along the belt path, for visualisation.
pub fn belt_mesh(path: &[Vec3], thickness: f64, op_id: u32) -> Result<PolyMesh, String> {
    make_tube(path, 0.5 * thickness, 12, true, op_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn belt_length_matches_path() {
        let path = belt_path(
            Vec3::new(0.0, 0.0, 0.0),
            10.0,
            Vec3::new(60.0, 0.0, 0.0),
            5.0,
            Vec3::new(0.0, 0.0, 1.0),
        )
        .expect("path");
        let mut len = 0.0;
        for i in 0..path.len() {
            let a = path[i];
            let b = path[(i + 1) % path.len()];
            len += crate::rigid::sub(b, a).len();
        }
        let exact = open_belt_length(10.0, 5.0, 60.0);
        assert!((len - exact).abs() / exact < 0.01, "{len} vs {exact}");
    }

    #[test]
    fn gt2_and_round_pulleys_build() {
        let base = PulleySpec {
            belt: "gt2".into(),
            z: 20,
            d: 0.0,
            cord: 0.0,
            h: 7.0,
            bore: 2.5,
            dflat: Some(2.0),
            flange: 1.0,
            flange_t: 1.0,
            unit_mm: 1.0,
        };
        let (m, r) = pulley(&base, 1).expect("gt2");
        assert!((r - 20.0 * 2.0 / (2.0 * PI)).abs() < 1e-9);
        assert_eq!(pulley_tags(&m)[0].0, "gt2");
        let round = PulleySpec {
            belt: "round".into(),
            d: 30.0,
            cord: 3.0,
            h: 6.0,
            bore: 2.5,
            dflat: None,
            ..base
        };
        pulley(&round, 2).expect("round");
    }
}
