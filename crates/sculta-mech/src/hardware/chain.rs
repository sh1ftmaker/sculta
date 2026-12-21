//! Roller-chain sprockets and the checks on a chain run.
//!
//! Tooth form after ISO 606 (and ISO 1395 for bush chain, which uses the same rules):
//! pitch diameter d = p / sin(180°/z); roller seat radius ri = 0.505 d1 + 0.069 d1^(1/3) (the
//! ISO maximum, the roomiest seat); seating angle α = 140° - 90°/z (the ISO maximum). The flanks
//! are straight lines tangent to the seat (ISO uses large-radius arcs there) out to the tip
//! diameter p (0.6 + cot(180°/z)) (Martin sprocket engineering data), kept inside the ISO
//! range d + p (1 - 1.6 / z) - d1 ..= d + 1.25 p - d1. Tooth width 0.93 b1 (ISO 606, single
//! strand, p <= 12.7).

use super::tables::Chain;
use crate::gears::bore_outline;
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::primitives::make_extrude_2d;
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Pulley-tag kind for a sprocket of chain `id` (no ':' allowed in it).
pub fn kind(id: &str) -> String {
    format!("chain{id}")
}

/// The chain behind a pulley-tag kind.
pub fn chain_of_kind(kind: &str) -> Option<&'static Chain> {
    super::tables::chain(kind.strip_prefix("chain")?)
}

pub fn pitch_diameter(p: f64, z: usize) -> f64 {
    p / (PI / z as f64).sin()
}

/// Tip diameter (Martin) clamped to the ISO 606 range.
pub fn tip_diameter(p: f64, z: usize, d1: f64) -> f64 {
    let d = pitch_diameter(p, z);
    let martin = p * (0.6 + 1.0 / (PI / z as f64).tan());
    let lo = d + p * (1.0 - 1.6 / z as f64) - d1;
    let hi = d + 1.25 * p - d1;
    martin.clamp(lo, hi)
}

pub fn seat_radius(d1: f64) -> f64 {
    0.505 * d1 + 0.069 * d1.cbrt()
}

#[derive(Debug, Clone)]
pub struct SprocketSpec {
    pub chain: &'static Chain,
    pub z: usize,
    /// Face width; default 0.93 b1.
    pub h: f64,
    /// Radial print allowance added to the roller seat.
    pub clearance: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
    /// Hub diameter and length on +Z above the teeth (0 for none).
    pub hub_d: f64,
    pub hub_h: f64,
    pub s: f64,
}

fn unit(a: f64) -> (f64, f64) {
    (a.cos(), a.sin())
}

fn dot(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

/// Tooth outline in model units, CCW, gap 0 centred on +X.
pub fn outline(p: &SprocketSpec) -> Vec<(f64, f64)> {
    let s = p.s;
    let c = p.chain;
    let z = p.z;
    let pitch = c.pitch * s;
    let rp = 0.5 * pitch_diameter(pitch, z);
    let ri = seat_radius(c.d1) * s + p.clearance;
    let ra = 0.5 * tip_diameter(c.pitch, z, c.d1) * s;
    let alpha = (140.0 - 90.0 / z as f64).to_radians();
    type Gap = (Vec<(f64, f64)>, (f64, f64), (f64, f64));
    let mut gaps: Vec<Gap> = Vec::with_capacity(z);
    for k in 0..z {
        let th = 2.0 * PI * k as f64 / z as f64;
        let cc = (rp * th.cos(), rp * th.sin());
        let b_in = th + PI + 0.5 * alpha;
        let b_out = th + PI - 0.5 * alpha;
        let pin = (cc.0 + ri * b_in.cos(), cc.1 + ri * b_in.sin());
        let pout = (cc.0 + ri * b_out.cos(), cc.1 + ri * b_out.sin());
        let d_in = (b_in.sin(), -b_in.cos());
        let d_out = (b_out.sin(), -b_out.cos());
        let reach = |pt: (f64, f64), d: (f64, f64), sign: f64| -> (f64, f64) {
            // pt + sign t d on the tip circle.
            let pd = dot(pt, d) * sign;
            let t = -pd + (pd * pd - dot(pt, pt) + ra * ra).max(0.0).sqrt();
            (pt.0 + sign * t * d.0, pt.1 + sign * t * d.1)
        };
        let start = reach(pin, d_in, -1.0);
        let end = reach(pout, d_out, 1.0);
        let n = 12;
        let mut pts = vec![start];
        for i in 0..=n {
            let b = b_in + (b_out - b_in) * i as f64 / n as f64;
            let q = unit(b);
            pts.push((cc.0 + ri * q.0, cc.1 + ri * q.1));
        }
        pts.push(end);
        gaps.push((pts, start, end));
    }
    let mut out = Vec::new();
    for k in 0..z {
        let (pts, _, end) = &gaps[k];
        let (_, next_start, _) = &gaps[(k + 1) % z];
        let a0 = end.1.atan2(end.0);
        let mut a1 = next_start.1.atan2(next_start.0);
        while a1 < a0 {
            a1 += 2.0 * PI;
        }
        out.extend(pts.iter().copied());
        // Tip land between this gap's trailing flank and the next gap's leading flank.
        if a1 - a0 < PI {
            let n = 4;
            for i in 1..n {
                let a = a0 + (a1 - a0) * i as f64 / n as f64;
                out.push((ra * a.cos(), ra * a.sin()));
            }
        }
    }
    out
}

/// The sprocket and its pitch radius.
pub fn sprocket(p: &SprocketSpec, op_id: u32) -> Result<(PolyMesh, f64), String> {
    let s = p.s;
    let c = p.chain;
    if !(6..=150).contains(&p.z) {
        return Err(format!("sprocket teeth must be in 6..=150 (got {})", p.z));
    }
    let pitch = c.pitch * s;
    let rp = 0.5 * pitch_diameter(pitch, p.z);
    let ri = seat_radius(c.d1) * s + p.clearance;
    let root = rp - ri;
    if p.bore > 0.0 && p.bore > root - 2.0 * s {
        return Err(format!(
            "bore radius {:.3} leaves under 2 mm of wall under the roller seats (root radius {:.3}); use more teeth or a smaller bore",
            p.bore, root
        ));
    }
    let mut mesh = make_extrude_2d(&outline(p), 0.0, p.h, op_id)?;
    // Only the toothed ring carries the pulley tag, so a drawn chain runs at its mid-plane. The
    // tagged radius is z p / (2 pi): couplings then turn at the exact tooth ratio (a chain's
    // mean speed ratio), and belt lengths from it give the link count.
    let r_eff = p.z as f64 * pitch / (2.0 * PI);
    mesh.tag_all_faces(&crate::pulley::pulley_tag(r_eff, &kind(c.id)));
    if p.hub_d > 0.0 && p.hub_h > 0.0 {
        if 0.5 * p.hub_d > root - 0.5 * s {
            return Err(format!(
                "hub_d {:.3} reaches into the roller seats; keep it under {:.3}",
                p.hub_d,
                2.0 * (root - 0.5 * s)
            ));
        }
        let hub = make_extrude_2d(
            &bore_outline(0.5 * p.hub_d, None),
            0.5 * p.h,
            p.h + p.hub_h,
            op_id,
        )?;
        mesh = boolean_op(&mesh, &hub, BoolOp::Union, None, op_id)?;
    }
    if p.bore > 0.0 {
        let top = p.h + p.hub_h.max(0.0) + 1.0 * s;
        let cut = make_extrude_2d(&bore_outline(p.bore, p.dflat), -s, top, op_id)?;
        mesh = boolean_op(&mesh, &cut, BoolOp::Difference, None, op_id)?;
    }
    Ok((mesh, rp))
}

/// Teeth on a sprocket whose tagged radius is `r` (= z p / (2 pi), model units).
pub fn teeth_of(r: f64, p: f64) -> f64 {
    2.0 * PI * r / p
}

/// Notes for a chain run between sprockets of tagged radii r1, r2 at centre distance c (model
/// units): link count (whole, even), chordal speed ripple, wrap.
pub fn notes(chain: &Chain, r1: f64, r2: f64, c: f64, mm: f64) -> Vec<String> {
    let mut out = Vec::new();
    let p = chain.pitch / mm;
    let (z1, z2) = (teeth_of(r1, p).round(), teeth_of(r2, p).round());
    // Link count from the centre distance (ISO 10823 / Martin: X = 2C/p + (z1 + z2)/2 +
    // ((z2 - z1)/(2 pi))^2 p / C).
    let links = 2.0 * c / p + 0.5 * (z1 + z2) + ((z2 - z1) / (2.0 * PI)).powi(2) * p / c;
    let mut whole = links.round();
    if (whole as i64) % 2 != 0 {
        whole = (links / 2.0).round() * 2.0;
    }
    // Centre distance for `whole` links (exact inverse of the formula above).
    let a = whole - 0.5 * (z1 + z2);
    let k = ((z2 - z1) / (2.0 * PI)).powi(2);
    let c_need = 0.25 * p * (a + (a * a - 8.0 * k).max(0.0).sqrt());
    out.push(format!(
        "{} chain ({}): {} links ({} mm) at centre distance {} mm; this centre distance needs {} links",
        chain.label,
        chain.source,
        whole,
        fmt(whole * chain.pitch),
        fmt(c_need * mm),
        fmt(links)
    ));
    if (whole - links).abs() > 0.05 {
        out.push(format!(
            "move the sprockets to {} mm apart so a whole, even number of links fits (an odd count needs an offset link)",
            fmt(c_need * mm)
        ));
    }
    let zs = z1.min(z2);
    let ripple = 1.0 - (PI / zs).cos();
    if ripple > 0.02 {
        out.push(format!(
            "chordal speed ripple {}% on the {}-tooth sprocket (over 2%): use at least {} teeth",
            fmt(100.0 * ripple),
            zs,
            min_teeth_for_ripple(0.02)
        ));
    }
    let wrap = PI - 2.0 * ((r1 - r2).abs() / c).clamp(-1.0, 1.0).asin();
    let engaged = zs * wrap / (2.0 * PI);
    if wrap.to_degrees() < 120.0 {
        out.push(format!(
            "the chain wraps only {}° of the small sprocket (want >= 120°): move them apart",
            fmt(wrap.to_degrees())
        ));
    } else {
        out.push(format!(
            "{} teeth engaged on the small sprocket",
            fmt(engaged)
        ));
    }
    out
}

/// Fewest teeth for a chordal speed ripple 1 - cos(180°/z) at or under `limit`.
pub fn min_teeth_for_ripple(limit: f64) -> usize {
    (6..400)
        .find(|&z| 1.0 - (PI / z as f64).cos() <= limit + 1e-12)
        .unwrap_or(400)
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
