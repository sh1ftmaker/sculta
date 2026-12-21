//! Printable involute gearing: spur (straight, helical, herringbone), internal ring gears and
//! racks, with explicit backlash, plus tooth metadata so couplings can infer ratios.
//!
//! Conventions follow Sculta's `gear()`: Z is the gear axis, tooth 0 points along +X, the face
//! width is centred on z = 0, and a pair meshes at centre distance `m * (z1 + z2) / 2`
//! (external) or `m * (z_ring - z_pinion) / 2` (internal). `helix` is the helix angle at the
//! pitch circle in degrees, positive right-handed, profile turned about the mid-plane, as proposed
//! for core `gear(..., helix=)` in wrong-nebula/sculta#466; a mating pair takes opposite signs.

use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_extrude_2d, make_loft_ext};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Face tag prefix carrying gear metadata through moves, rotations and booleans.
pub const TAG_GEAR: &str = "mech:gear";
pub const TAG_RACK: &str = "mech:rack";

fn inv(a: f64) -> f64 {
    a.tan() - a
}

/// One involute tooth system; `thin` is the reduction of circular tooth thickness at the pitch
/// circle (negative thickens), which is how backlash is cut into each gear.
///
/// `zv` is the tooth count the profile is drawn for. It equals `z` for spur gears; a bevel gear
/// draws its teeth with the profile of its virtual (Tredgold back-cone) spur gear, `z / cos δ`.
pub(crate) struct ToothForm {
    pub z: usize,
    pub zv: f64,
    pub m: f64,
    pub pa: f64,
    pub addendum: f64,
    pub dedendum: f64,
    pub thin: f64,
}

fn arc_polar(out: &mut Vec<(f64, f64)>, r: f64, a0: f64, a1: f64, n: usize) {
    for i in 1..n {
        out.push((r, a0 + (a1 - a0) * (i as f64) / (n as f64)));
    }
}

impl ToothForm {
    pub(crate) fn spur(z: usize, m: f64, pa: f64, addendum: f64, dedendum: f64, thin: f64) -> Self {
        Self {
            z,
            zv: z as f64,
            m,
            pa,
            addendum,
            dedendum,
            thin,
        }
    }

    /// Closed CCW outline as (radius, angle) in the profile's own (virtual) units, with tooth 0
    /// centred on angle 0. Angles are scaled by `zv / z` so the teeth go once round the gear.
    pub(crate) fn polar_outline(&self) -> Result<Vec<(f64, f64)>, String> {
        let zv = self.zv;
        let scale = zv / self.z as f64;
        let rp = self.m * zv * 0.5;
        let rb = rp * self.pa.cos();
        let ra = rp + self.addendum;
        let rf = (rp - self.dedendum).max(0.15 * rp);
        let half_p = PI / (2.0 * zv) - self.thin / (2.0 * rp);
        let half_pitch = PI / zv;
        if half_p <= 0.02 * half_pitch {
            return Err(format!(
                "backlash {:.3} leaves no tooth (circular pitch {:.3})",
                self.thin.abs(),
                PI * self.m
            ));
        }
        let inv_p = inv(self.pa);
        let half_at = |r: f64| -> f64 {
            let inv_r = if r <= rb {
                0.0
            } else {
                inv((rb / r).clamp(-1.0, 1.0).acos())
            };
            half_p + inv_p - inv_r
        };
        let min_tip = (half_pitch * 0.06).min(0.01);
        let max_half = half_pitch * 0.94;
        let r_start = rb.max(rf);
        let r_tip = if half_at(ra) >= min_tip {
            ra
        } else {
            let (mut lo, mut hi) = (r_start, ra);
            for _ in 0..40 {
                let mid = 0.5 * (lo + hi);
                if half_at(mid) >= min_tip {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            lo
        };
        let n_flank = if self.z <= 40 {
            7
        } else if self.z <= 90 {
            5
        } else {
            4
        };
        // Denser near the base circle, where the involute curves most.
        let flank: Vec<(f64, f64)> = (0..n_flank)
            .map(|j| {
                let t = (j as f64) / ((n_flank - 1) as f64);
                let r = r_start + (r_tip - r_start) * t * t.sqrt().max(t);
                (r, half_at(r).clamp(min_tip, max_half))
            })
            .collect();
        let root_ang = flank[0].1;
        let tip_ang = flank[n_flank - 1].1;
        let has_step = rf < rb - 1e-6 * self.m;
        let mut out = Vec::with_capacity(self.z * (2 * n_flank + 8));
        for k in 0..self.z {
            let c = 2.0 * half_pitch * (k as f64);
            // Root land from the previous tooth's upper corner to this tooth's lower corner.
            let prev_hi = c - half_pitch * 2.0 + root_ang;
            let this_lo = c - root_ang;
            let land = (this_lo - prev_hi) * scale;
            if land > 0.01 {
                let n = ((land / 0.12).ceil() as usize).clamp(2, 6);
                arc_polar(&mut out, rf, prev_hi, this_lo, n);
            }
            if has_step {
                out.push((rf, c - root_ang));
            }
            for &(r, a) in &flank {
                out.push((r, c - a));
            }
            if tip_ang > 0.008 {
                let n = ((2.0 * tip_ang * scale / 0.12).ceil() as usize).clamp(2, 4);
                arc_polar(&mut out, r_tip, c - tip_ang, c + tip_ang, n);
            }
            for &(r, a) in flank.iter().rev() {
                out.push((r, c + a));
            }
            if has_step {
                out.push((rf, c + root_ang));
            }
        }
        for p in &mut out {
            p.1 *= scale;
        }
        Ok(out)
    }

    /// Closed CCW outline with tooth 0 centred on +X.
    pub(crate) fn outline(&self) -> Result<Vec<(f64, f64)>, String> {
        Ok(self
            .polar_outline()?
            .into_iter()
            .map(|(r, a)| (r * a.cos(), r * a.sin()))
            .collect())
    }
}

pub(crate) fn circle(r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..n)
        .map(|i| {
            let a = 2.0 * PI * (i as f64) / (n as f64);
            (r * a.cos(), r * a.sin())
        })
        .collect()
}

/// Round bore, or a D bore when `dflat` (distance from the axis to the flat) is below `r`.
pub fn bore_outline(r: f64, dflat: Option<f64>) -> Vec<(f64, f64)> {
    let n = 48;
    match dflat {
        Some(d) if d > -r && d < r => {
            let a0 = (d / r).acos();
            let mut pts = Vec::with_capacity(n + 2);
            for i in 0..=n {
                let a = a0 + (2.0 * PI - 2.0 * a0) * (i as f64) / (n as f64);
                pts.push((r * a.cos(), r * a.sin()));
            }
            pts
        }
        _ => circle(r, n),
    }
}

pub(crate) fn rotate_pts(pts: &[(f64, f64)], a: f64) -> Vec<(f64, f64)> {
    let (s, c) = a.sin_cos();
    pts.iter()
        .map(|&(x, y)| (x * c - y * s, x * s + y * c))
        .collect()
}

/// Options shared by the gear builders.
#[derive(Debug, Clone)]
pub struct SpurSpec {
    pub z: usize,
    pub m: f64,
    pub h: f64,
    pub pa_deg: f64,
    /// Total backlash of a pair, split equally between both gears (circular, at the pitch circle).
    pub backlash: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
    pub helix_deg: f64,
    pub herringbone: bool,
}

pub(crate) fn check_common(
    z: usize,
    m: f64,
    h: f64,
    pa_deg: f64,
    backlash: f64,
) -> Result<(), String> {
    if !(4..=400).contains(&z) {
        return Err(format!("teeth must be in 4..=400 (got {z})"));
    }
    if !(m.is_finite() && m > 1e-6) {
        return Err(format!("module must be > 0 (got {m})"));
    }
    if !(h.is_finite() && h > 1e-6) {
        return Err(format!("face width h must be > 0 (got {h})"));
    }
    if !(5.0..=35.0).contains(&pa_deg) {
        return Err(format!(
            "pressure angle must be in 5..=35 degrees (got {pa_deg})"
        ));
    }
    if !(backlash.is_finite() && backlash >= 0.0) {
        return Err(format!("backlash must be >= 0 (got {backlash})"));
    }
    Ok(())
}

pub fn gear_tag(internal: bool, z: usize, m: f64, pa_deg: f64) -> String {
    format!(
        "{TAG_GEAR}:{}:{z}:{m}:{pa_deg}",
        if internal { "int" } else { "ext" }
    )
}

/// Gear tag with the profile shift `x` (modules), helix angle (degrees) and backlash appended as
/// `:x=..`, `:helix=..` and `:b=..` when non-zero, for the strength and tip checks
/// (`drives::shift::parse_extra`). `parse_gear_tag` ignores the extras.
pub fn gear_tag_ext(
    internal: bool,
    z: usize,
    m: f64,
    pa_deg: f64,
    x: f64,
    helix_deg: f64,
    backlash: f64,
) -> String {
    let mut t = gear_tag(internal, z, m, pa_deg);
    for (k, v) in [("x", x), ("helix", helix_deg), ("b", backlash)] {
        if v != 0.0 {
            t.push_str(&format!(":{k}={v}"));
        }
    }
    t
}

/// External involute gear.
pub fn spur(s: &SpurSpec, op_id: u32) -> Result<PolyMesh, String> {
    spur_shifted(s, 0.0, op_id)
}

/// External involute gear with profile shift `x` in modules (positive moves the cutting rack
/// out: thicker roots, no undercut on small pinions; mate it at `drives::shift::working_cd`).
pub fn spur_shifted(s: &SpurSpec, x: f64, op_id: u32) -> Result<PolyMesh, String> {
    check_common(s.z, s.m, s.h, s.pa_deg, s.backlash)?;
    crate::drives::shift::check_shift(x)?;
    if !(-45.0..=45.0).contains(&s.helix_deg) {
        return Err(format!(
            "helix must be in -45..=45 degrees (got {})",
            s.helix_deg
        ));
    }
    let rp = s.m * s.z as f64 * 0.5;
    let rf = rp - (1.25 - x) * s.m;
    if s.bore > 0.0 && s.bore >= rf - 0.3 * s.m {
        return Err(format!(
            "bore radius {:.3} leaves no rim under the root circle (root radius {:.3})",
            s.bore, rf
        ));
    }
    let form = ToothForm::spur(
        s.z,
        s.m,
        s.pa_deg.to_radians(),
        (1.0 + x) * s.m,
        (1.25 - x) * s.m,
        0.5 * s.backlash - 2.0 * x * s.m * s.pa_deg.to_radians().tan(),
    );
    let profile = form.outline()?;
    let hz = 0.5 * s.h;
    let holes: Vec<Vec<(f64, f64)>> = if s.bore > 0.0 {
        vec![bore_outline(s.bore, s.dflat)]
    } else {
        Vec::new()
    };
    let mut mesh = if s.helix_deg.abs() < 1e-9 {
        if holes.is_empty() {
            make_extrude_2d(&profile, -hz, hz, op_id)?
        } else {
            make_extrude_2d_with_holes(&profile, &holes, -hz, hz, op_id)?
        }
    } else {
        // Turn across the face: h * tan(helix) / r_pitch, centred on the mid-plane.
        let total = s.h * s.helix_deg.to_radians().tan() / rp;
        let span = if s.herringbone {
            0.5 * total.abs()
        } else {
            total.abs()
        };
        let layers = ((span.to_degrees() / 2.0).ceil() as usize).clamp(2, 64)
            * if s.herringbone { 2 } else { 1 };
        let mut sections = Vec::with_capacity(layers + 1);
        for i in 0..=layers {
            let t = (i as f64) / (layers as f64);
            let zz = -hz + s.h * t;
            let ang = if s.herringbone {
                0.5 * total * (1.0 - (2.0 * t - 1.0).abs()) - 0.25 * total
            } else {
                total * (t - 0.5)
            };
            sections.push((zz, rotate_pts(&profile, ang)));
        }
        let mut m = make_loft_ext(&sections, 24, 0.0, false, op_id)?;
        if s.bore > 0.0 {
            let cutter = make_extrude_2d(&holes[0], -hz - s.h, hz + s.h, op_id)?;
            m = boolean_op(&m, &cutter, BoolOp::Difference, None, op_id)?;
        }
        m
    };
    mesh.tag_all_faces(&gear_tag_ext(
        false,
        s.z,
        s.m,
        s.pa_deg,
        x,
        s.helix_deg,
        s.backlash,
    ));
    Ok(mesh)
}

/// Internal (ring) gear: teeth point inward; `rim` is the wall left outside the root circle.
pub fn ring_gear(
    z: usize,
    m: f64,
    h: f64,
    pa_deg: f64,
    backlash: f64,
    rim: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    ring_gear_shifted(z, m, h, pa_deg, backlash, rim, 0.0, op_id)
}

/// Ring gear with profile shift `x` in modules (positive widens the tooth spaces and moves the
/// tips outward, as for an internal gear cut by a shifted pinion cutter).
#[expect(
    clippy::too_many_arguments,
    reason = "mirrors ring_gear with one more number"
)]
pub fn ring_gear_shifted(
    z: usize,
    m: f64,
    h: f64,
    pa_deg: f64,
    backlash: f64,
    rim: f64,
    x: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    check_common(z, m, h, pa_deg, backlash)?;
    crate::drives::shift::check_shift(x)?;
    if z < 12 {
        return Err(format!("ring gear needs at least 12 teeth (got {z})"));
    }
    if !(rim.is_finite() && rim > 0.0) {
        return Err(format!("rim must be > 0 (got {rim})"));
    }
    // The tooth spaces of the ring are the teeth of a cutter with addendum 1.25m, dedendum m,
    // thickened by half the backlash.
    let cutter = ToothForm::spur(
        z,
        m,
        pa_deg.to_radians(),
        (1.25 + x) * m,
        (1.0 - x) * m,
        -0.5 * backlash - 2.0 * x * m * pa_deg.to_radians().tan(),
    );
    let hole = cutter.outline()?;
    let rp = m * z as f64 * 0.5;
    let r_out = rp + (1.25 + x) * m + rim;
    let segs = ((r_out / m * 4.0).ceil() as usize).clamp(96, 512);
    let mut mesh =
        make_extrude_2d_with_holes(&circle(r_out, segs), &[hole], -0.5 * h, 0.5 * h, op_id)?;
    mesh.tag_all_faces(&gear_tag_ext(true, z, m, pa_deg, x, 0.0, backlash));
    Ok(mesh)
}

/// Straight rack with `n` teeth along +X from x = 0, pitch line on y = 0, teeth pointing +Y,
/// face width `h` centred on z = 0 and `back` material below the root line. Tooth spaces are
/// centred on x = k * pi * m, so a pinion whose tooth points along -Y meshes with its centre at
/// x = k * pi * m, y = m * z / 2.
pub fn rack(
    n: usize,
    m: f64,
    h: f64,
    pa_deg: f64,
    backlash: f64,
    back: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    check_common(8, m, h, pa_deg, backlash)?;
    if !(1..=500).contains(&n) {
        return Err(format!("rack teeth must be in 1..=500 (got {n})"));
    }
    if !(back.is_finite() && back > 0.0) {
        return Err(format!("back must be > 0 (got {back})"));
    }
    let p = PI * m;
    let s = 0.5 * p - 0.5 * backlash;
    let ta = pa_deg.to_radians().tan();
    let wt = 0.5 * s - m * ta;
    let yr = -1.25 * m;
    let wr = 0.5 * s - yr * ta;
    if wt <= 0.02 * m || wr >= 0.5 * p {
        return Err("rack tooth does not fit the pitch; check pressure angle and backlash".into());
    }
    let len = n as f64 * p;
    let yb = yr - back;
    let mut pts = vec![(0.0, yb), (len, yb), (len, yr)];
    for k in (0..n).rev() {
        let c = (k as f64 + 0.5) * p;
        pts.push((c + wr, yr));
        pts.push((c + wt, m));
        pts.push((c - wt, m));
        pts.push((c - wr, yr));
    }
    pts.push((0.0, yr));
    let mut mesh = make_extrude_2d(&pts, -0.5 * h, 0.5 * h, op_id)?;
    mesh.tag_all_faces(&format!("{TAG_RACK}:{m}:{pa_deg}"));
    Ok(mesh)
}

/// Centre distance of a standard pair.
pub fn centre_distance(z1: f64, z2: f64, m: f64, internal: bool) -> f64 {
    if internal {
        0.5 * m * (z2 - z1).abs()
    } else {
        0.5 * m * (z1 + z2)
    }
}

/// Rotation (degrees about its own axis) that gear B needs to mesh with gear A.
/// A sits at the origin turned by `rot_a` degrees; B's centre lies at polar angle `angle` degrees
/// from A's. For an internal pair A is the ring and B the pinion inside it.
pub fn mesh_phase(za: f64, zb: f64, angle: f64, rot_a: f64, internal: bool) -> f64 {
    let pitch_b = 360.0 / zb;
    // Phase of A's teeth at the contact direction, in tooth pitches (0 = tooth centred there).
    let frac_a = ((angle - rot_a) * za / 360.0).rem_euclid(1.0);
    let phi = if internal {
        // Ring spaces sit where the cutter has teeth: a ring space is centred at the contact
        // direction when frac_a = 0, and the pinion's tooth must be there.
        angle - pitch_b * frac_a
    } else {
        angle + 180.0 - pitch_b * (0.5 - frac_a)
    };
    phi.rem_euclid(pitch_b)
}

/// Metadata read back from a face tag.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GearMeta {
    pub internal: bool,
    pub z: usize,
    pub m: f64,
    pub pa_deg: f64,
}

pub fn parse_gear_tag(tag: &str) -> Option<GearMeta> {
    let rest = tag.strip_prefix(TAG_GEAR)?.strip_prefix(':')?;
    let mut it = rest.split(':');
    let kind = it.next()?;
    let z = it.next()?.parse().ok()?;
    let m = it.next()?.parse().ok()?;
    let pa_deg = it.next()?.parse().ok()?;
    Some(GearMeta {
        internal: kind == "int",
        z,
        m,
        pa_deg,
    })
}

pub fn parse_rack_tag(tag: &str) -> Option<(f64, f64)> {
    let rest = tag.strip_prefix(TAG_RACK)?.strip_prefix(':')?;
    let mut it = rest.split(':');
    Some((it.next()?.parse().ok()?, it.next()?.parse().ok()?))
}

/// Gear tags on `mesh` with the axial span of the faces that carry each one.
pub fn gear_tags(mesh: &PolyMesh, axis: Vec3) -> Vec<(GearMeta, (f64, f64))> {
    let mut out: Vec<(GearMeta, (f64, f64))> = Vec::new();
    for f in &mesh.faces {
        for t in &f.tags {
            if let Some(meta) = parse_gear_tag(t.as_str()) {
                let (lo, hi) =
                    f.verts
                        .iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &vi| {
                            let s = mesh.verts[vi].dot(axis);
                            (lo.min(s), hi.max(s))
                        });
                if let Some(e) = out.iter_mut().find(|(m, _)| *m == meta) {
                    e.1 .0 = e.1 .0.min(lo);
                    e.1 .1 = e.1 .1.max(hi);
                } else {
                    out.push((meta, (lo, hi)));
                }
            }
        }
    }
    out
}

/// Count teeth geometrically for an untagged gear (such as core `gear()`): tip lands are the
/// vertices at the extreme radius (largest for external, smallest for internal), grouped into
/// evenly spaced clusters. Returns `(teeth, tip_radius)`.
pub fn count_teeth(
    mesh: &PolyMesh,
    centre: Vec3,
    axis: Vec3,
    slab: Option<(f64, f64)>,
    internal: bool,
) -> Option<(usize, f64)> {
    let e1 = crate::rigid::perpendicular(axis);
    let e2 = axis.cross(e1);
    let mut pts: Vec<(f64, f64)> = Vec::new();
    for p in &mesh.verts {
        let d = crate::rigid::sub(*p, centre);
        let s = d.dot(axis);
        if let Some((lo, hi)) = slab {
            if s < lo - 1e-9 || s > hi + 1e-9 {
                continue;
            }
        }
        let x = d.dot(e1);
        let y = d.dot(e2);
        pts.push(((x * x + y * y).sqrt(), y.atan2(x)));
    }
    if pts.len() < 8 {
        return None;
    }
    let r_ext = if internal {
        // The innermost radius that is not the axis itself.
        pts.iter()
            .map(|p| p.0)
            .filter(|r| *r > 1e-9)
            .fold(f64::INFINITY, f64::min)
    } else {
        pts.iter().map(|p| p.0).fold(0.0, f64::max)
    };
    if !r_ext.is_finite() || r_ext <= 0.0 {
        return None;
    }
    let eps = 2e-4 * r_ext;
    let mut ang: Vec<f64> = pts
        .iter()
        .filter(|p| (p.0 - r_ext).abs() <= eps)
        .map(|p| p.1)
        .collect();
    ang.sort_by(f64::total_cmp);
    ang.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    if ang.len() < 8 {
        return None;
    }
    // Split into clusters at the gaps that are clearly larger than the in-cluster spacing.
    let n = ang.len();
    let gaps: Vec<f64> = (0..n)
        .map(|i| {
            let next = if i + 1 < n {
                ang[i + 1]
            } else {
                ang[0] + 2.0 * PI
            };
            next - ang[i]
        })
        .collect();
    let max_gap = gaps.iter().copied().fold(0.0, f64::max);
    let clusters = gaps.iter().filter(|g| **g > 0.5 * max_gap).count();
    if !(4..=400).contains(&clusters) || clusters * 2 > n {
        // Every cluster needs at least two distinct angles (a tip land), or this is a circle.
        return None;
    }
    // The clusters must repeat evenly.
    let pitch = 2.0 * PI / clusters as f64;
    let big: Vec<f64> = gaps
        .iter()
        .copied()
        .filter(|g| *g > 0.5 * max_gap)
        .collect();
    let mean_big = big.iter().sum::<f64>() / big.len() as f64;
    if big.iter().any(|g| (g - mean_big).abs() > 0.15 * pitch) {
        return None;
    }
    Some((clusters, r_ext))
}

/// Rotation (degrees) that puts a tooth of a `z`-tooth gear at polar angle `angle`.
pub fn tooth_phase(z: f64, angle: f64) -> f64 {
    angle.rem_euclid(360.0 / z)
}

fn fmt_ratio(x: f64) -> String {
    let s = format!("{x:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The best simple train for a reduction `ratio` (driven turns per driver turn inverted: the
/// output turns 1 / ratio as often): `[driver, driven]` or `[d1, n1, d2, n2]` with each gear
/// in `min..=max` teeth. Prefers an exact ratio, then the smallest error, then fewer teeth.
pub fn gear_train(
    ratio: f64,
    stages: usize,
    min: usize,
    max: usize,
) -> Result<(Vec<usize>, f64), String> {
    if !(ratio.is_finite() && ratio > 0.0) {
        return Err(format!("ratio must be > 0 (got {ratio})"));
    }
    if !(4..=400).contains(&min) || max < min || max > 400 {
        return Err(format!("teeth range {min}..={max} must lie within 4..=400"));
    }
    if !matches!(stages, 1 | 2) {
        return Err(format!("stages must be 1 or 2 (got {stages})"));
    }
    let reach = (max as f64 / min as f64).powi(stages as i32);
    if ratio > reach * (1.0 + 1e-9) || ratio < 1.0 / reach * (1.0 - 1e-9) {
        return Err(format!(
            "a {stages}-stage train of {min}..{max} teeth reaches 1/{} to {}:1; {ratio}:1 needs {}",
            fmt_ratio(reach),
            fmt_ratio(reach),
            if stages == 1 {
                "stages=2 or a wider teeth range"
            } else {
                "a wider teeth range or a third stage (chain two trains)"
            }
        ));
    }
    let score = |r: f64, teeth: usize| ((r / ratio).ln().abs(), teeth);
    let better = |a: (f64, usize), b: (f64, usize)| {
        if (a.0 - b.0).abs() > 1e-12 {
            a.0 < b.0
        } else {
            a.1 < b.1
        }
    };
    let mut best: Option<(Vec<usize>, (f64, usize), f64)> = None;
    let mut offer = |teeth: Vec<usize>, r: f64| {
        let sc = score(r, teeth.iter().sum());
        if best.as_ref().is_none_or(|b| better(sc, b.1)) {
            best = Some((teeth, sc, r));
        }
    };
    match stages {
        1 => {
            for a in min..=max {
                for b in min..=max {
                    offer(vec![a, b], b as f64 / a as f64);
                }
            }
        }
        2 => {
            for a in min..=max {
                for b in min..=max {
                    let r1 = b as f64 / a as f64;
                    for c in min..=max {
                        // The second stage needs d = ratio / r1 * c: try its neighbours only.
                        let d0 = (ratio / r1 * c as f64).round() as i64;
                        for d in (d0 - 1)..=(d0 + 1) {
                            if d >= min as i64 && d <= max as i64 {
                                let d = d as usize;
                                offer(vec![a, b, c, d], r1 * d as f64 / c as f64);
                            }
                        }
                    }
                }
            }
        }
        _ => unreachable!("checked above"),
    }
    let (teeth, _, r) = best.ok_or("no gear train found")?;
    Ok((teeth, r))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid::{v, Rigid};
    use sculta_core::primitives::make_cylinder;
    use sculta_core::spatial::clearance;

    fn spec(z: usize) -> SpurSpec {
        SpurSpec {
            z,
            m: 1.5,
            h: 6.0,
            pa_deg: 20.0,
            backlash: 0.15,
            bore: 0.0,
            dflat: None,
            helix_deg: 0.0,
            herringbone: false,
        }
    }

    #[test]
    fn spur_pair_meshes_without_touching() {
        let a = spur(&spec(17), 1).expect("spur a");
        let b = spur(&spec(30), 2).expect("spur b");
        let cd = centre_distance(17.0, 30.0, 1.5, false);
        let phase = mesh_phase(17.0, 30.0, 0.0, 0.0, false);
        let rb = Rigid::translation(v(cd, 0.0, 0.0)).then_after(&Rigid::about_axis(
            Vec3::ZERO,
            v(0.0, 0.0, 1.0),
            phase.to_radians(),
        ));
        let b = crate::rigid::transformed(&b, &rb);
        let rep = clearance(&a, &b);
        assert!(!rep.intersecting, "pair intersects");
        assert!(
            rep.min_distance < 0.2,
            "pair too loose: {}",
            rep.min_distance
        );
    }

    #[test]
    fn tags_round_trip_and_teeth_count() {
        let g = spur(&spec(23), 1).expect("spur");
        let tags = gear_tags(&g, v(0.0, 0.0, 1.0));
        assert_eq!(tags.len(), 1);
        assert_eq!(tags[0].0.z, 23);
        let (z, _) = count_teeth(&g, Vec3::ZERO, v(0.0, 0.0, 1.0), None, false).expect("count");
        assert_eq!(z, 23);
        let core =
            sculta_core::primitives::make_gear(31, 2.0, 5.0, 20.0, 3.0, 1).expect("core gear");
        let (z, _) =
            count_teeth(&core, Vec3::ZERO, v(0.0, 0.0, 1.0), None, false).expect("count core");
        assert_eq!(z, 31);
        let cyl = make_cylinder(10.0, 4.0, 64, 1);
        assert!(count_teeth(&cyl, Vec3::ZERO, v(0.0, 0.0, 1.0), None, false).is_none());
    }

    #[test]
    fn ring_and_pinion_mesh() {
        let ring = ring_gear(48, 1.0, 5.0, 20.0, 0.15, 3.0, 1).expect("ring");
        let (z, _) =
            count_teeth(&ring, Vec3::ZERO, v(0.0, 0.0, 1.0), None, true).expect("count ring");
        assert_eq!(z, 48);
        let p = spur(
            &SpurSpec {
                z: 18,
                m: 1.0,
                h: 5.0,
                ..spec(18)
            },
            2,
        )
        .expect("pinion");
        let cd = centre_distance(18.0, 48.0, 1.0, true);
        let phase = mesh_phase(48.0, 18.0, 0.0, 0.0, true);
        let x = Rigid::translation(v(cd, 0.0, 0.0)).then_after(&Rigid::about_axis(
            Vec3::ZERO,
            v(0.0, 0.0, 1.0),
            phase.to_radians(),
        ));
        let p = crate::rigid::transformed(&p, &x);
        let rep = clearance(&ring, &p);
        assert!(!rep.intersecting, "ring and pinion intersect");
        assert!(
            rep.min_distance < 0.2,
            "ring pair too loose: {}",
            rep.min_distance
        );
    }

    #[test]
    fn helical_and_rack_build() {
        let mut s = spec(20);
        s.helix_deg = 20.0;
        s.bore = 2.5;
        let g = spur(&s, 1).expect("helical");
        assert!(g.faces.len() > 100);
        s.herringbone = true;
        spur(&s, 2).expect("herringbone");
        rack(10, 1.5, 6.0, 20.0, 0.15, 3.0, 3).expect("rack");
    }
}
