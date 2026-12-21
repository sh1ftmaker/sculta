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
        other => match belt_profile(other) {
            Some(prof) => profile_pulley(p, prof, op_id),
            None => Err(format!(
                "belt must be \"gt2\", \"gt3\", \"htd3m\", \"htd5m\", \"mxl\", \"t2.5\", \"t5\" or \"round\" (got \"{other}\")"
            )),
        },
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

/// Groove shape of a timing-belt profile.
#[derive(Debug, Clone, Copy)]
pub enum Groove {
    /// Curvilinear tooth (GT, HTD): a circular groove of radius `r` cut `depth` into the
    /// outside diameter, as for GT2 above.
    Round { r: f64, depth: f64 },
    /// Trapezoidal tooth (MXL, T): bottom width `bw`, depth `hg`, flank half-angle `phi` (deg).
    Trapezoid { bw: f64, hg: f64, phi: f64 },
}

/// A timing-belt profile, in millimetres.
#[derive(Debug, Clone, Copy)]
pub struct BeltProfile {
    pub id: &'static str,
    pub pitch: f64,
    /// Pitch line differential: pitch radius minus outside radius.
    pub pld: f64,
    pub groove: Groove,
    /// Fewest pulley teeth the maker or standard allows.
    pub min_teeth: usize,
}

/// GT and HTD groove geometry is the maker's; these grooves are GT2's printable one above
/// (r 0.555, depth 0.75) scaled by the belt tooth height over GT2's 0.76 mm, a derived
/// approximation.
const fn gt_scaled(h_t: f64) -> Groove {
    let k = h_t / 0.76;
    Groove::Round {
        r: GT2_GROOVE_R * k,
        depth: GT2_DEPTH * k,
    }
}

pub const BELT_PROFILES: &[BeltProfile] = &[
    // Gates Light Power & Precision Drive Design Manual
    // (https://www.gates.com/content/dam/documents-library/catalogs/light-power-and-precision-manual.pdf):
    // 2MR GT: pitch 2, PLD 0.254 (p. 73), tooth height 0.76, min 12 grooves (p. 14).
    BeltProfile {
        id: "gt2",
        pitch: GT2_PITCH,
        pld: GT2_PLD,
        groove: Groove::Round {
            r: GT2_GROOVE_R,
            depth: GT2_DEPTH,
        },
        min_teeth: 12,
    },
    // Gates manual p. 74: 3MR GT: pitch 3, PLD 0.381, tooth height 1.14, min 16 grooves.
    BeltProfile {
        id: "gt3",
        pitch: 3.0,
        pld: 0.381,
        groove: gt_scaled(1.14),
        min_teeth: 16,
    },
    // Gates manual pp. 38, 42, 74: HTD 3M: pitch 3, PLD 0.381, tooth height 1.22, min 10.
    BeltProfile {
        id: "htd3m",
        pitch: 3.0,
        pld: 0.381,
        groove: gt_scaled(1.22),
        min_teeth: 10,
    },
    // Gates manual pp. 38, 75: HTD 5M: pitch 5, PLD 0.5715, tooth height 2.08, min 14.
    BeltProfile {
        id: "htd5m",
        pitch: 5.0,
        pld: 0.5715,
        groove: gt_scaled(2.08),
        min_teeth: 14,
    },
    // MXL: ISO 5296 belt (pitch 2.032), ISO 5294 Table 2 pulley groove: bw 0.84, hg 0.69,
    // 2phi 40°, PLD 0.254, min 10 teeth (IS 11507 = ISO 5294,
    // https://law.resource.org/pub/in/bis/S01/is.11507.2009.pdf). Groove fillets left out.
    BeltProfile {
        id: "mxl",
        pitch: 2.032,
        pld: 0.254,
        groove: Groove::Trapezoid {
            bw: 0.84,
            hg: 0.69,
            phi: 20.0,
        },
        min_teeth: 10,
    },
    // T2.5: ISO 17396 Table 1 belt tooth: 40°, root width 1.50, height 0.70; PLD 0.25 from the
    // standard's pulley diameter table (pitch minus outside diameter, halved); min 10 teeth
    // (https://cdn.standards.iteh.ai/samples/70627/bc5dd90821bc4ea3ad68e6bab01a6d89/ISO-17396-2017.pdf).
    // Groove derived: the belt tooth with MXL's ISO 5294 clearances (bottom width + 0.07,
    // depth + 0.18).
    BeltProfile {
        id: "t2.5",
        pitch: 2.5,
        pld: 0.25,
        groove: Groove::Trapezoid {
            bw: 1.50 - 2.0 * 0.70 * 0.363_970_234_266_202 + 0.07,
            hg: 0.70 + 0.18,
            phi: 20.0,
        },
        min_teeth: 10,
    },
    // T5: ISO 17396 Table 1: 40°, root width 2.65, height 1.20; PLD 0.42 from the pulley
    // diameter table; min 10 teeth. Groove derived as for T2.5.
    BeltProfile {
        id: "t5",
        pitch: 5.0,
        pld: 0.42,
        groove: Groove::Trapezoid {
            bw: 2.65 - 2.0 * 1.20 * 0.363_970_234_266_202 + 0.07,
            hg: 1.20 + 0.18,
            phi: 20.0,
        },
        min_teeth: 10,
    },
];

/// The profile for a belt name ("gt2", "GT3", "HTD5M", "t2.5", ...).
pub fn belt_profile(name: &str) -> Option<&'static BeltProfile> {
    let key = name.to_ascii_lowercase().replace(['-', ' ', '_'], "");
    let key = match key.as_str() {
        "2gt" | "gt22mm" => "gt2",
        "3gt" => "gt3",
        "3m" | "htd3" => "htd3m",
        "5m" | "htd5" => "htd5m",
        "t25" => "t2.5",
        other => other,
    };
    BELT_PROFILES.iter().find(|b| b.id == key)
}

/// Pulley outline (CCW, model units) for `z` teeth of a profile; `s` is model units per mm.
pub fn profile_outline(prof: &BeltProfile, z: usize, s: f64) -> Vec<(f64, f64)> {
    let pd = z as f64 * prof.pitch / PI;
    let ro = (0.5 * pd - prof.pld) * s;
    match prof.groove {
        Groove::Round { r, depth } => {
            let rg = r * s;
            let rc = ro - (depth * s - rg);
            let per = 18;
            let n = z * per;
            (0..n)
                .map(|i| {
                    let th = 2.0 * PI * (i as f64) / (n as f64);
                    let k = (th * z as f64 / (2.0 * PI)).round();
                    let d = th - 2.0 * PI * k / z as f64;
                    let b = rc * d.cos();
                    let disc = rg * rg - rc * rc * d.sin() * d.sin();
                    let r = if disc > 0.0 {
                        (b - disc.sqrt()).min(ro)
                    } else {
                        ro
                    };
                    (r * th.cos(), r * th.sin())
                })
                .collect()
        }
        Groove::Trapezoid { bw, hg, phi } => {
            let (bw, hg) = (bw * s, hg * s);
            let wt = bw + 2.0 * hg * phi.to_radians().tan();
            let xt = (ro * ro - 0.25 * wt * wt).max(0.0).sqrt();
            let xb = ro - hg;
            let half_top = (0.5 * wt / ro).asin();
            let land = 2.0 * PI / z as f64 - 2.0 * half_top;
            let nland = 4;
            let mut pts = Vec::with_capacity(z * (4 + nland));
            for k in 0..z {
                let th = 2.0 * PI * k as f64 / z as f64;
                let (sn, cs) = th.sin_cos();
                let rot = |(x, y): (f64, f64)| (x * cs - y * sn, x * sn + y * cs);
                // Groove centred on angle th, walked CCW: right flank (−y side) first.
                pts.push(rot((xt, -0.5 * wt)));
                pts.push(rot((xb, -0.5 * bw)));
                pts.push(rot((xb, 0.5 * bw)));
                pts.push(rot((xt, 0.5 * wt)));
                for i in 1..nland {
                    let a = th + half_top + land * i as f64 / nland as f64;
                    pts.push((ro * a.cos(), ro * a.sin()));
                }
            }
            pts
        }
    }
}

/// A toothed pulley for any profile in [`BELT_PROFILES`] other than GT2 (built above): same
/// layout as the GT2 pulley (flanges, bore).
pub fn profile_pulley(
    p: &PulleySpec,
    prof: &BeltProfile,
    op_id: u32,
) -> Result<(PolyMesh, f64), String> {
    if !(prof.min_teeth.min(8)..=200).contains(&p.z) {
        return Err(format!(
            "{} pulley teeth must be in {}..=200 (got {})",
            prof.id.to_ascii_uppercase(),
            prof.min_teeth.min(8),
            p.z
        ));
    }
    let s = 1.0 / p.unit_mm;
    let pitch_r = p.z as f64 * prof.pitch / (2.0 * PI) * s;
    let ro = pitch_r - prof.pld * s;
    let depth = match prof.groove {
        Groove::Round { depth, .. } => depth,
        Groove::Trapezoid { hg, .. } => hg,
    };
    let root = ro - depth * s;
    if p.bore > 0.0 && p.bore >= root - 0.8 * s {
        return Err(format!(
            "bore radius {:.3} leaves under 0.8 mm of wall (groove root radius {:.3})",
            p.bore, root
        ));
    }
    let teeth = profile_outline(prof, p.z, s);
    let ft = if p.flange > 0.0 {
        p.flange_t.max(0.4 * s)
    } else {
        0.0
    };
    let z0 = if ft > 0.0 { 0.5 * ft } else { 0.0 };
    let z1 = if ft > 0.0 { p.h + 1.5 * ft } else { p.h };
    let mut mesh = make_extrude_2d(&teeth, z0, z1, op_id)?;
    if ft > 0.0 {
        let rf = ro + p.flange;
        for (a, b) in [(0.0, ft), (p.h + ft, p.h + 2.0 * ft)] {
            let ring = make_extrude_2d(&bore_outline(rf, None), a, b, op_id)?;
            mesh = boolean_op(&mesh, &ring, BoolOp::Union, None, op_id)?;
        }
    }
    if p.bore > 0.0 {
        let total = mesh.aabb().max.z;
        let cutter = make_extrude_2d(&bore_outline(p.bore, p.dflat), -1.0, total + 1.0, op_id)?;
        mesh = boolean_op(&mesh, &cutter, BoolOp::Difference, None, op_id)?;
    }
    mesh.tag_all_faces(&pulley_tag(pitch_r, prof.id));
    Ok((mesh, pitch_r))
}

/// Notes for a belt between two toothed pulleys of a profile from [`BELT_PROFILES`]: the
/// nearest closed loop (all but GT2, which `belt_notes` covers), teeth in mesh on the small
/// pulley (want >= 6) and the profile's minimum pulley size. Radii and `c` in model units.
pub fn profile_notes(
    kinds: &[String],
    r1: f64,
    r2: f64,
    c: f64,
    crossed: bool,
    wrap: f64,
    mm: f64,
) -> Vec<String> {
    let mut notes = Vec::new();
    let Some(prof) = kinds.iter().find_map(|k| belt_profile(k)) else {
        return notes;
    };
    let len_of = |cd: f64| {
        if crossed {
            crossed_belt_length(r1, r2, cd)
        } else {
            open_belt_length(r1, r2, cd)
        }
    };
    let name = prof.id.to_ascii_uppercase();
    if prof.id != "gt2" {
        let lmm = len_of(c) * mm;
        let teeth = (lmm / prof.pitch).round();
        let target = teeth * prof.pitch / mm;
        let (mut lo, mut hi) = ((r1 + r2) * 1.0001, c * 3.0 + 1.0);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if len_of(mid) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        notes.push(format!(
            "nearest {name} loop {} mm ({} teeth) at centre distance {}",
            (teeth * prof.pitch * 1000.0).round() / 1000.0,
            teeth,
            (0.5 * (lo + hi) * 1000.0).round() / 1000.0
        ));
        let z_small = 2.0 * PI * r1.min(r2) * mm / prof.pitch;
        let in_mesh = z_small * wrap / (2.0 * PI);
        if in_mesh < 6.0 {
            notes.push(format!(
                "only {:.1} teeth in mesh on the small pulley (want >= 6)",
                in_mesh
            ));
        }
    }
    let z_small = (2.0 * PI * r1.min(r2) * mm / prof.pitch).round() as usize;
    if z_small < prof.min_teeth {
        notes.push(format!(
            "{z_small}-tooth {name} pulley is under the {}-tooth minimum for this belt: it wears fast",
            prof.min_teeth
        ));
    }
    notes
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
