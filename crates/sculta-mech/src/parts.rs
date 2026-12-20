//! Printable mechanism parts: links and levers, pins, print-in-place knuckle hinges and flexure
//! webs. All builders keep their solids transversal (no coplanar or tangent faces between the
//! pieces they union), so Sculta's strict booleans stay exact.

use crate::rigid::{add, mul, perpendicular, sub, transformed, v, Rigid};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_box, make_cone, make_cylinder, make_extrude_2d, make_revolve};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

fn circle_at(cx: f64, cy: f64, r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let a = 2.0 * PI * (i as f64) / (n as f64);
            (cx + r * a.cos(), cy + r * a.sin())
        })
        .collect()
}

/// A bar from x = 0 to x = `l` with rounded ends, `w` wide, `t` thick (centred on z = 0), with
/// round holes of diameter `hole` at the given x positions (default: both ends).
pub fn link(
    l: f64,
    w: f64,
    t: f64,
    hole: f64,
    holes: &[f64],
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(l.is_finite() && l > 0.0 && w > 0.0 && t > 0.0) {
        return Err(format!("link needs l, w, t > 0 (got {l}, {w}, {t})"));
    }
    let r = 0.5 * w;
    if hole > 0.0 && hole >= w - 0.8 * t.min(w) * 0.5 {
        return Err(format!(
            "hole {hole} leaves too little wall in a {w} wide link"
        ));
    }
    let n = 24;
    let mut out = Vec::with_capacity(2 * n + 4);
    for i in 0..=n {
        let a = -0.5 * PI + PI * (i as f64) / (n as f64);
        out.push((l + r * a.cos(), r * a.sin()));
    }
    for i in 0..=n {
        let a = 0.5 * PI + PI * (i as f64) / (n as f64);
        out.push((r * a.cos(), r * a.sin()));
    }
    let mut hs: Vec<f64> = holes.to_vec();
    hs.sort_by(f64::total_cmp);
    for pair in hs.windows(2) {
        if pair[1] - pair[0] < hole + 0.6 * t.min(w) * 0.5 {
            return Err(format!("holes at x={} and x={} overlap", pair[0], pair[1]));
        }
    }
    let loops: Vec<Vec<(f64, f64)>> = if hole > 0.0 {
        hs.iter()
            .map(|&x| {
                if x < -1e-9 || x > l + 1e-9 {
                    Err(format!("hole x={x} is outside the link (0..{l})"))
                } else {
                    Ok(circle_at(x, 0.0, 0.5 * hole, 40))
                }
            })
            .collect::<Result<_, _>>()?
    } else {
        Vec::new()
    };
    if loops.is_empty() {
        make_extrude_2d(&out, -0.5 * t, 0.5 * t, op_id)
    } else {
        make_extrude_2d_with_holes(&out, &loops, -0.5 * t, 0.5 * t, op_id)
    }
}

/// A headed pin along +Z: head below z = 0, shaft from 0 to `l`, chamfered tip.
pub fn pin(d: f64, l: f64, head: f64, head_h: f64, op_id: u32) -> Result<PolyMesh, String> {
    let r = 0.5 * d;
    if !(r > 0.0 && l > 0.0) {
        return Err(format!("pin needs d > 0 and l > 0 (got {d}, {l})"));
    }
    let c = (0.15 * d).min(0.3 * l);
    let mut prof = vec![(0.0, 0.0)];
    if head > d && head_h > 0.0 {
        prof = vec![(0.0, -head_h), (0.5 * head, -head_h), (0.5 * head, 0.0)];
    }
    prof.extend([(r, 0.0), (r, l - c), (r - c, l), (0.0, l)]);
    make_revolve(&prof, 48, op_id)
}

/// Settings for a print-in-place knuckle hinge along X, centred on the origin, printed flat.
#[derive(Debug, Clone)]
pub struct HingeSpec {
    pub l: f64,
    pub d: f64,
    pub knuckles: usize,
    pub gap: f64,
    /// Leaf width from the axis.
    pub w: f64,
    /// Leaf thickness; leaves sit on z = -d/2 with the knuckles.
    pub t: f64,
}

/// One leaf of a print-in-place hinge. Side 0 extends toward -Y and carries the 45° male cones;
/// side 1 extends toward +Y and carries the matching sockets. Rotating side 1 by +θ about +X
/// (through the origin) folds it up and over side 0.
pub fn pip_hinge_leaf(s: &HingeSpec, side: usize, op_id: u32) -> Result<PolyMesh, String> {
    let r = 0.5 * s.d;
    let n = s.knuckles;
    if !(3..=15).contains(&n) {
        return Err(format!("knuckles must be in 3..=15 (got {n})"));
    }
    if side > 1 {
        return Err(format!("side must be 0 or 1 (got {side})"));
    }
    if !(s.gap > 0.0 && s.gap < 0.25 * s.d) {
        return Err(format!("gap must be in (0, d/4) (got {})", s.gap));
    }
    if !(s.t > 0.0 && s.t <= s.d) {
        return Err(format!("leaf thickness t must be in (0, d] (got {})", s.t));
    }
    if s.w <= r + 2.0 * s.gap + s.t {
        return Err(format!("leaf width w {} must exceed d/2 + 2*gap + t", s.w));
    }
    let lk = (s.l - (n as f64 - 1.0) * s.gap) / n as f64;
    let rc = 0.32 * s.d;
    let rs = rc + (2f64.sqrt() - 1.0) * s.gap;
    if lk < 2.0 * rs + 0.6 * s.gap {
        return Err(format!(
            "knuckles are {lk:.3} long, too short for their pin cones; use fewer knuckles or a longer hinge"
        ));
    }
    let x0 = |k: usize| -0.5 * s.l + k as f64 * (lk + s.gap);
    let owns = |k: usize| k % 2 == side;
    // Plate inner edge: inside the knuckle footprint (so they overlap) but off the knuckle's
    // tangent line on the bed.
    let ye = 0.6 * (r * r - (r - s.t).powi(2)).max(0.0).sqrt();
    let deep = r + s.gap;
    let xa = -0.5 * s.l + 0.5 * s.gap;
    let xb = 0.5 * s.l - 0.5 * s.gap;
    // Notches clear the other leaf's knuckles by 1.5 gaps along the axis.
    let mut notches: Vec<(f64, f64)> = (0..n)
        .filter(|&k| !owns(k))
        .map(|k| {
            (
                (x0(k) - 1.5 * s.gap).max(xa),
                (x0(k) + lk + 1.5 * s.gap).min(xb),
            )
        })
        .collect();
    notches.sort_by(|a, b| a.0.total_cmp(&b.0));
    let y_at = |x: f64| -> f64 {
        if notches.iter().any(|&(a, b)| x > a + 1e-12 && x < b - 1e-12) {
            deep
        } else {
            ye
        }
    };
    let mut edge: Vec<(f64, f64)> = vec![(xa, y_at(xa + 1e-9))];
    for &(a, b) in &notches {
        for x in [a, b] {
            if x > xa + 1e-9 && x < xb - 1e-9 {
                edge.push((x, y_at(x - 1e-9)));
                edge.push((x, y_at(x + 1e-9)));
            }
        }
    }
    edge.push((xb, y_at(xb - 1e-9)));
    edge.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    let mut outline = edge;
    outline.push((xb, s.w));
    outline.push((xa, s.w));
    let sign = if side == 0 { -1.0 } else { 1.0 };
    let outline: Vec<(f64, f64)> = outline.into_iter().map(|(x, y)| (x, sign * y)).collect();
    let mut leaf = make_extrude_2d(&outline, -r, -r + s.t, op_id)?;

    let along_x = |m: &PolyMesh, centre_x: f64, flip: bool| -> PolyMesh {
        // Z-aligned solid turned onto +X (or -X), centred at x = centre_x.
        let ang = if flip { -0.5 * PI } else { 0.5 * PI };
        let rot = Rigid::about_axis(Vec3::ZERO, v(0.0, 1.0, 0.0), ang);
        transformed(
            m,
            &Rigid::translation(v(centre_x, 0.0, 0.0)).then_after(&rot),
        )
    };
    for k in (0..n).filter(|&k| owns(k)) {
        let kn = make_cylinder(r, lk, 64, op_id);
        leaf = boolean_op(
            &leaf,
            &along_x(&kn, x0(k) + 0.5 * lk, false),
            BoolOp::Union,
            None,
            op_id,
        )?;
    }
    let delta = 0.25 * rc;
    for k in 0..n.saturating_sub(1) {
        // Boundary between knuckle k and k + 1; side 0 owns the male cone.
        let male_k = if k % 2 == 0 { k } else { k + 1 };
        let female_k = if k % 2 == 0 { k + 1 } else { k };
        let towards_plus = male_k == k;
        let face_m = if towards_plus { x0(k) + lk } else { x0(k + 1) };
        let face_f = if towards_plus { x0(k + 1) } else { x0(k) + lk };
        let dir = if towards_plus { 1.0 } else { -1.0 };
        if side == 0 && owns(male_k) {
            // Starts `delta` inside the knuckle so it joins it transversally.
            let h = rc + delta;
            let cone = make_cone(rc + delta, 0.0, h, 48, op_id);
            let centre = face_m - dir * delta + dir * 0.5 * h;
            leaf = boolean_op(
                &leaf,
                &along_x(&cone, centre, !towards_plus),
                BoolOp::Union,
                None,
                op_id,
            )?;
        }
        if side == 1 && owns(female_k) {
            let h = rs + delta;
            let cone = make_cone(rs + delta, 0.0, h, 48, op_id);
            // Opens `delta` outside the face and points into the knuckle.
            let centre = face_f - dir * delta + dir * 0.5 * h;
            leaf = boolean_op(
                &leaf,
                &along_x(&cone, centre, !towards_plus),
                BoolOp::Difference,
                None,
                op_id,
            )?;
        }
    }
    Ok(leaf)
}

/// Frame of a flexure web: `e1` along the web (parent to child), `e2` the bending axis,
/// `e3` the thickness direction.
pub fn flexure_frame(axis: Vec3, dir: Vec3) -> (Vec3, Vec3, Vec3) {
    let e2 = axis.normalized();
    let d = sub(dir, mul(e2, dir.dot(e2)));
    let e1 = if d.len() > 1e-9 {
        d.normalized()
    } else {
        perpendicular(e2)
    };
    let e3 = e1.cross(e2);
    (e1, e2, e3)
}

/// The rigid placement of a box built with `make_box(l, w, t)` into a flexure frame at `at`.
pub fn frame_rigid(at: Vec3, e1: Vec3, e2: Vec3, e3: Vec3) -> Rigid {
    Rigid {
        r: [[e1.x, e2.x, e3.x], [e1.y, e2.y, e3.y], [e1.z, e2.z, e3.z]],
        t: at,
    }
}

/// `count` slices of a flexure web of length `l`, centred at `at`, for animation; slice i spans
/// the i-th equal part from the parent end. `extend` lengthens the outer slices into the bodies.
#[expect(
    clippy::too_many_arguments,
    reason = "the web's frame and size are all independent"
)]
pub fn flexure_slices(
    at: Vec3,
    axis: Vec3,
    dir: Vec3,
    l: f64,
    w: f64,
    t: f64,
    count: usize,
    extend: f64,
    op_id: u32,
) -> Vec<(PolyMesh, f64)> {
    let (e1, e2, e3) = flexure_frame(axis, dir);
    let seg = l / count as f64;
    (0..count)
        .map(|i| {
            let mut a = -0.5 * l + seg * i as f64;
            let mut b = a + seg;
            if i == 0 {
                a -= extend;
            }
            if i + 1 == count {
                b += extend;
            }
            let centre = add(at, mul(e1, 0.5 * (a + b)));
            let bx = make_box(b - a, w, t, op_id);
            // Fraction of the hinge angle this slice turns by (0 at the parent end, 1 at the child).
            let frac = (i as f64 + 0.5) / count as f64;
            (transformed(&bx, &frame_rigid(centre, e1, e2, e3)), frac)
        })
        .collect()
}

/// Dovetail slide profile sizes (model units).
#[derive(Debug, Clone, Copy)]
pub struct Dovetail {
    /// Head width at the top.
    pub w: f64,
    /// Neck width.
    pub neck: f64,
    /// Rail height above its base line (z = 0).
    pub h: f64,
    pub gap: f64,
    pub wall: f64,
}

impl Dovetail {
    fn check(&self) -> Result<(f64, f64), String> {
        let head = 0.5 * (self.w - self.neck);
        let neck_h = self.h - head;
        if !(self.neck > 0.0
            && self.w > self.neck
            && neck_h > 0.0
            && self.gap >= 0.0
            && self.wall > 0.0)
        {
            return Err(format!(
                "dovetail needs 0 < neck < w, a neck below the 45° head (h > (w - neck) / 2), gap >= 0 and wall > 0 (got w {}, neck {}, h {})",
                self.w, self.neck, self.h
            ));
        }
        Ok((head, neck_h))
    }

    /// Rail cross-section (y across, z up), CCW.
    pub fn rail_profile(&self) -> Result<Vec<(f64, f64)>, String> {
        let (_, hn) = self.check()?;
        let (a, b) = (0.5 * self.neck, 0.5 * self.w);
        Ok(vec![
            (-a, 0.0),
            (a, 0.0),
            (a, hn),
            (b, self.h),
            (-b, self.h),
            (-a, hn),
        ])
    }

    /// Carriage cross-section: the rail profile grown by `gap` (mitred), wrapped in `wall`.
    pub fn carriage_profile(&self) -> Result<Vec<(f64, f64)>, String> {
        let (_, hn) = self.check()?;
        let g = self.gap;
        let r2 = std::f64::consts::SQRT_2;
        let yin = 0.5 * self.neck + g;
        let z1 = hn + g - g * r2;
        let ytop = 0.5 * self.w + g * (1.0 + r2);
        let ztop = self.h + g;
        let wo = ytop + self.wall;
        let zt = ztop + self.wall;
        let zb = (0.5 * hn).max(g + 1e-3).min(z1 - 0.2 * hn);
        if zb <= g {
            return Err(
                "dovetail neck is too short for a carriage lip; raise h or narrow the head".into(),
            );
        }
        Ok(vec![
            (-wo, zb),
            (-yin, zb),
            (-yin, z1),
            (-ytop, ztop),
            (ytop, ztop),
            (yin, z1),
            (yin, zb),
            (wo, zb),
            (wo, zt),
            (-wo, zt),
        ])
    }
}

/// Extrude a (y, z) profile along X, centred on x = 0.
pub fn extrude_along_x(
    profile: &[(f64, f64)],
    length: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let m = make_extrude_2d(profile, -0.5 * length, 0.5 * length, op_id)?;
    // (u, v, w) -> (w, u, v): profile u to Y, v to Z, extrusion to X.
    let r = Rigid {
        r: [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        t: Vec3::ZERO,
    };
    Ok(transformed(&m, &r))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sculta_core::spatial::clearance;

    #[test]
    fn link_with_three_holes() {
        let m = link(60.0, 8.0, 4.0, 3.2, &[0.0, 20.0, 60.0], 1).expect("link");
        let bb = m.aabb();
        assert!((bb.min.x + 4.0).abs() < 1e-9 && (bb.max.x - 64.0).abs() < 1e-9);
    }

    #[test]
    fn hinge_leaves_print_apart_and_rotate_clear() {
        let s = HingeSpec {
            l: 40.0,
            d: 6.0,
            knuckles: 5,
            gap: 0.3,
            w: 15.0,
            t: 2.0,
        };
        let a = pip_hinge_leaf(&s, 0, 1).expect("leaf a");
        let b = pip_hinge_leaf(&s, 1, 2).expect("leaf b");
        let rest = clearance(&a, &b);
        assert!(!rest.intersecting, "leaves fuse at rest");
        assert!(rest.min_distance >= 0.2, "rest gap {}", rest.min_distance);
        for deg in [45.0f64, 90.0, 150.0] {
            let x = Rigid::about_axis(Vec3::ZERO, v(1.0, 0.0, 0.0), deg.to_radians());
            let rep = clearance(&a, &transformed(&b, &x));
            assert!(!rep.intersecting, "collide at {deg}");
        }
    }

    #[test]
    fn pin_builds() {
        pin(3.0, 10.0, 6.0, 1.5, 1).expect("pin");
    }
}
