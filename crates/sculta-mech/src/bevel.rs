//! Gearing between crossed shafts: straight bevel gears (intersecting axes, any shaft angle),
//! worms and worm wheels (skew axes), and the trapezoidal threads that worms share with lead
//! screws and nuts.
//!
//! A bevel gear is built with its cone apex at the origin, its axis along +Z and its body below
//! the apex (toward -Z), so two gears mesh when the second is turned by the shaft angle about
//! the origin: `b = bevel_gear(20, 30, ..., rot=(0, 90, 0))`. Tooth surfaces are cones through
//! the apex with the Tredgold back-cone profile.

use crate::gears::{bore_outline, check_common, circle, rotate_pts, spur, SpurSpec, ToothForm};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::primitives::{make_extrude_2d, make_loft_ext, make_revolve};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

pub const TAG_BEVEL: &str = "mech:bevel";
pub const TAG_WORM: &str = "mech:worm";
pub const TAG_SCREW: &str = "mech:screw";

/// Pitch-cone angle (radians) of a gear with `z` teeth meshing `mate` teeth at shaft angle `shaft`.
pub fn pitch_angle(z: f64, mate: f64, shaft_deg: f64) -> f64 {
    let s = shaft_deg.to_radians();
    s.sin().atan2(mate / z + s.cos())
}

#[derive(Debug, Clone)]
pub struct BevelSpec {
    pub z: usize,
    pub mate: usize,
    pub m: f64,
    /// Face width along the cone.
    pub face: f64,
    pub pa_deg: f64,
    pub shaft_deg: f64,
    pub backlash: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
    /// Material behind the outer root, along the axis.
    pub back: f64,
    /// Rotation about the gear's own axis, degrees.
    pub phase_deg: f64,
}

pub fn bevel_tag(z: usize, m: f64, pa_deg: f64, delta_deg: f64) -> String {
    format!("{TAG_BEVEL}:{z}:{m}:{pa_deg}:{delta_deg}")
}

pub fn parse_bevel_tag(tag: &str) -> Option<BevelMeta> {
    let mut it = tag.strip_prefix(TAG_BEVEL)?.strip_prefix(':')?.split(':');
    Some(BevelMeta {
        z: it.next()?.parse().ok()?,
        m: it.next()?.parse().ok()?,
        pa_deg: it.next()?.parse().ok()?,
        delta_deg: it.next()?.parse().ok()?,
    })
}

/// First tag on `mesh` that `parse` accepts.
pub fn find_tag<T>(mesh: &PolyMesh, parse: impl Fn(&str) -> Option<T>) -> Option<T> {
    mesh.faces
        .iter()
        .flat_map(|f| f.tags.iter())
        .find_map(|t| parse(t.as_str()))
}

pub fn bevel_gear(s: &BevelSpec, op_id: u32) -> Result<PolyMesh, String> {
    check_common(s.z.max(4), s.m, s.face, s.pa_deg, s.backlash)?;
    if !(4..=400).contains(&s.mate) {
        return Err(format!("mate teeth must be in 4..=400 (got {})", s.mate));
    }
    if !(10.0..=170.0).contains(&s.shaft_deg) {
        return Err(format!(
            "shaft angle must be in 10..=170 degrees (got {})",
            s.shaft_deg
        ));
    }
    let delta = pitch_angle(s.z as f64, s.mate as f64, s.shaft_deg);
    let r = 0.5 * s.m * s.z as f64;
    let cone = r / delta.sin();
    if s.face > 0.5 * cone {
        return Err(format!(
            "face width {:.3} is more than half the cone distance {:.3}; keep it under {:.3} (a third)",
            s.face,
            cone,
            cone / 3.0
        ));
    }
    let (sd, cd) = delta.sin_cos();
    let zv = s.z as f64 / cd;
    let form = ToothForm {
        z: s.z,
        zv,
        m: s.m,
        pa: s.pa_deg.to_radians(),
        addendum: s.m,
        dedendum: 1.25 * s.m,
        thin: 0.5 * s.backlash,
    };
    let polar = form.polar_outline()?;
    // Back-cone point at slant distance `sl` from the back-cone apex: (radius, depth below apex).
    let back_pt = |sl: f64| -> (f64, f64) { (sl * cd, cone / cd - sl * sd) };
    let rv = r / cd;
    let d_ref = cone * cd;
    // Project the outer back-cone outline onto the plane at the outer pitch depth, then loft
    // scaled copies: lines between them pass through the apex.
    let plane: Vec<(f64, f64)> = polar
        .iter()
        .map(|&(rr, a)| {
            let (rad, depth) = back_pt(rr);
            let k = d_ref / depth;
            let a = a + s.phase_deg.to_radians();
            (rad * k * a.cos(), rad * k * a.sin())
        })
        .collect();
    let (rt_o, zt_o) = back_pt(rv + s.m);
    let (rr_o, zr_o) = back_pt(rv - 1.25 * s.m);
    let k_in = (cone - s.face) / cone;
    let z_back = zr_o + s.back.max(0.0);
    let near = 0.05 * d_ref;
    let far = z_back * 1.05 + s.m;
    let scaled = |d: f64| -> Vec<(f64, f64)> {
        let k = d / d_ref;
        plane.iter().map(|&(x, y)| (x * k, y * k)).collect()
    };
    let pyramid = make_loft_ext(
        &[(-far, scaled(far)), (-near, scaled(near))],
        1,
        0.0,
        false,
        op_id,
    )?;
    // Blank in (r, z) with z = -depth.
    let mut prof = vec![(0.0, -z_back), (rr_o, -z_back)];
    if z_back > zr_o + 1e-9 {
        prof.push((rr_o, -zr_o));
    }
    prof.extend([
        (rt_o, -zt_o),
        (rt_o * k_in, -zt_o * k_in),
        (rr_o * k_in, -zr_o * k_in),
        (0.0, -zr_o * k_in),
        (0.0, -z_back),
    ]);
    let segs = ((rt_o / s.m * 6.0).ceil() as usize).clamp(48, 128);
    let blank = make_revolve(&prof, segs, op_id)?;
    let mut gear = boolean_op(&blank, &pyramid, BoolOp::Intersect, None, op_id)?;
    if s.bore > 0.0 {
        if s.bore >= rr_o * k_in - 0.3 * s.m {
            return Err(format!(
                "bore radius {:.3} leaves no wall under the inner root (radius {:.3})",
                s.bore,
                rr_o * k_in
            ));
        }
        let cut = make_extrude_2d(
            &rotate_pts(&bore_outline(s.bore, s.dflat), s.phase_deg.to_radians()),
            -z_back - 1.0,
            1.0,
            op_id,
        )?;
        gear = boolean_op(&gear, &cut, BoolOp::Difference, None, op_id)?;
    }
    gear.tag_all_faces(&bevel_tag(s.z, s.m, s.pa_deg, delta.to_degrees()));
    Ok(gear)
}

/// Rotation (degrees about its own axis) for gear B so it meshes with gear A, when B is turned
/// onto its shaft with `rot=(0, shaft, 0)` and A is turned by `rot_a` about its axis.
pub fn bevel_phase(za: f64, zb: f64, rot_a: f64) -> f64 {
    crate::gears::mesh_phase(za, zb, 180.0, rot_a, false)
}

/// Axial thread profile: radius at axial offset `u` from a thread's centre line.
#[derive(Debug, Clone, Copy)]
pub struct ThreadForm {
    /// Axial pitch (distance between neighbouring threads).
    pub pitch: f64,
    pub starts: usize,
    /// +1 right hand, -1 left hand.
    pub hand: f64,
    /// Radius where the thread is half the pitch thick.
    pub r_pitch: f64,
    pub r_tip: f64,
    pub r_root: f64,
    /// Flank angle from the radial plane.
    pub flank: f64,
    /// Thread thickness at `r_pitch`.
    pub thick: f64,
}

impl ThreadForm {
    pub fn lead(&self) -> f64 {
        self.pitch * self.starts as f64
    }

    fn radius_at(&self, u: f64) -> f64 {
        let u = u.abs();
        let r = self.r_pitch + (0.5 * self.thick - u) / self.flank.tan();
        r.clamp(self.r_root, self.r_tip)
    }

    /// Cross-section at z = 0 (CCW), sampled so every flank corner is hit.
    fn section(&self) -> Vec<(f64, f64)> {
        let lobes = self.starts;
        let per = 96;
        let n = lobes * per;
        (0..n)
            .map(|i| {
                let phi = 2.0 * PI * i as f64 / n as f64;
                // Thread centres at azimuth phi sit at z = hand * lead * phi / 2pi + k * pitch.
                let zc = self.hand * self.lead() * phi / (2.0 * PI);
                let u = (-zc).rem_euclid(self.pitch);
                let u = if u > 0.5 * self.pitch {
                    u - self.pitch
                } else {
                    u
                };
                let rr = self.radius_at(u);
                (rr * phi.cos(), rr * phi.sin())
            })
            .collect()
    }

    /// A threaded solid along Z from `z0` to `z1`, turned by `phase` about its axis. The thread
    /// phase depends only on z, so solids built over different spans line up.
    pub fn solid(&self, z0: f64, z1: f64, phase: f64, op_id: u32) -> Result<PolyMesh, String> {
        let sec = rotate_pts(&self.section(), phase);
        let turns = (z1 - z0) / self.lead();
        let layers = ((turns * 40.0).ceil() as usize).clamp(4, 480);
        let sections: Vec<(f64, Vec<(f64, f64)>)> = (0..=layers)
            .map(|i| {
                let zz = z0 + (z1 - z0) * i as f64 / layers as f64;
                (
                    zz,
                    rotate_pts(&sec, self.hand * 2.0 * PI * zz / self.lead()),
                )
            })
            .collect();
        make_loft_ext(&sections, 1, 0.0, false, op_id)
    }
}

fn hand_sign(hand: &str) -> Result<f64, String> {
    match hand.to_ascii_lowercase().as_str() {
        "right" | "r" | "rh" => Ok(1.0),
        "left" | "l" | "lh" => Ok(-1.0),
        other => Err(format!(
            "hand must be \"right\" or \"left\" (got '{other}')"
        )),
    }
}

#[derive(Debug, Clone)]
pub struct WormSpec {
    pub m: f64,
    pub starts: usize,
    /// Pitch diameter.
    pub d: f64,
    pub length: f64,
    pub pa_deg: f64,
    pub backlash: f64,
    pub bore: f64,
    pub hand: String,
    pub phase_deg: f64,
}

pub fn worm_tag(starts: usize, m: f64, pa_deg: f64, hand: f64, d: f64) -> String {
    format!("{TAG_WORM}:{starts}:{m}:{pa_deg}:{hand}:{d}")
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WormMeta {
    pub starts: usize,
    pub m: f64,
    pub pa_deg: f64,
    /// +1 right hand, -1 left hand.
    pub hand: f64,
    /// Pitch diameter.
    pub d: f64,
}

pub fn parse_worm_tag(tag: &str) -> Option<WormMeta> {
    let mut it = tag.strip_prefix(TAG_WORM)?.strip_prefix(':')?.split(':');
    Some(WormMeta {
        starts: it.next()?.parse().ok()?,
        m: it.next()?.parse().ok()?,
        pa_deg: it.next()?.parse().ok()?,
        hand: it.next()?.parse().ok()?,
        d: it.next()?.parse().ok()?,
    })
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BevelMeta {
    pub z: usize,
    pub m: f64,
    pub pa_deg: f64,
    pub delta_deg: f64,
}

impl BevelMeta {
    /// Depth below the apex (along the axis) of the outer tip circle, and its radius.
    pub fn outer_tip(&self) -> (f64, f64) {
        let d = self.delta_deg.to_radians();
        let (sd, cd) = d.sin_cos();
        let r = 0.5 * self.m * self.z as f64;
        let cone = r / sd;
        let sl = r / cd + self.m;
        (cone / cd - sl * sd, sl * cd)
    }
}

/// Lead angle of a worm (radians).
pub fn lead_angle(m: f64, starts: usize, d: f64) -> f64 {
    (starts as f64 * m / d).atan()
}

/// A cylindrical worm along Z, centred on z = 0.
pub fn worm(s: &WormSpec, op_id: u32) -> Result<PolyMesh, String> {
    check_common(8, s.m, s.length, s.pa_deg, s.backlash)?;
    if !(1..=6).contains(&s.starts) {
        return Err(format!("starts must be in 1..=6 (got {})", s.starts));
    }
    let r = 0.5 * s.d;
    if r - 1.25 * s.m <= 0.5 * s.m || s.bore >= r - 1.25 * s.m - 0.3 * s.m {
        return Err(format!(
            "worm diameter {:.3} is too small for module {:.3} (and bore {:.3})",
            s.d, s.m, s.bore
        ));
    }
    let hand = hand_sign(&s.hand)?;
    let form = ThreadForm {
        pitch: PI * s.m,
        starts: s.starts,
        hand,
        r_pitch: r,
        r_tip: r + s.m,
        r_root: r - 1.25 * s.m,
        flank: s.pa_deg.to_radians(),
        thick: 0.5 * PI * s.m - 0.5 * s.backlash,
    };
    let mut mesh = form.solid(
        -0.5 * s.length,
        0.5 * s.length,
        s.phase_deg.to_radians(),
        op_id,
    )?;
    if s.bore > 0.0 {
        let cut = make_extrude_2d(&circle(s.bore, 48), -s.length, s.length, op_id)?;
        mesh = boolean_op(&mesh, &cut, BoolOp::Difference, None, op_id)?;
    }
    mesh.tag_all_faces(&worm_tag(s.starts, s.m, s.pa_deg, hand, s.d));
    Ok(mesh)
}

/// Worm wheel: a helical gear whose helix angle is the worm's lead angle (same hand), so it
/// prints support-free and meshes a cylindrical worm at 90°.
#[expect(clippy::too_many_arguments, reason = "mirrors the DSL call")]
pub fn worm_wheel(
    z: usize,
    m: f64,
    starts: usize,
    worm_d: f64,
    h: f64,
    pa_deg: f64,
    backlash: f64,
    bore: f64,
    hand: &str,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let gamma = lead_angle(m, starts, worm_d).to_degrees();
    spur(
        &SpurSpec {
            z,
            m,
            h,
            pa_deg,
            backlash,
            bore,
            dflat: None,
            helix_deg: hand_sign(hand)? * gamma,
            herringbone: false,
        },
        op_id,
    )
}

pub fn worm_cd(z: f64, m: f64, worm_d: f64) -> f64 {
    0.5 * (m * z + worm_d)
}

/// Rotation (degrees) for a worm modelled along Z and turned onto X with `rot=(0, 90, 0)`, lying
/// on the +Y side of a wheel whose tooth points at +Y (`rot=(0, 0, tooth_phase(z, 90))`).
pub fn worm_phase(starts: usize, hand: f64) -> f64 {
    let f = if hand > 0.0 {
        0.75 - 0.5 / starts as f64
    } else {
        0.75 + 0.5 / starts as f64
    };
    (360.0 * f).rem_euclid(360.0 / starts as f64)
}

/// A lead screw along Z from z = 0 to `length`: `pitch` per thread, `flank` degrees per side
/// (15 = ISO trapezoidal, 45 = prints upright without overhangs).
#[derive(Debug, Clone)]
pub struct ScrewSpec {
    pub d: f64,
    pub pitch: f64,
    pub starts: usize,
    pub length: f64,
    pub flank_deg: f64,
    pub hand: String,
    pub bore: f64,
}

fn screw_form(s: &ScrewSpec, grow: f64) -> Result<ThreadForm, String> {
    if !(s.pitch > 0.0 && s.d > 2.0 * s.pitch && s.length > 0.0) {
        return Err(format!(
            "screw needs pitch > 0, d > 2 * pitch and length > 0 (got d {}, pitch {}, length {})",
            s.d, s.pitch, s.length
        ));
    }
    if !(5.0..=50.0).contains(&s.flank_deg) {
        return Err(format!(
            "flank must be in 5..=50 degrees (got {})",
            s.flank_deg
        ));
    }
    if !(1..=8).contains(&s.starts) {
        return Err(format!("starts must be in 1..=8 (got {})", s.starts));
    }
    let depth = 0.5 * s.pitch;
    let r_tip = 0.5 * s.d;
    Ok(ThreadForm {
        pitch: s.pitch,
        starts: s.starts,
        hand: hand_sign(&s.hand)?,
        // Growing by `grow` moves tips and roots out radially and each flank out along its
        // normal, which widens the thread by grow / cos(flank) per side at a fixed radius.
        r_pitch: r_tip - 0.5 * depth,
        r_tip: r_tip + grow,
        r_root: r_tip - depth + grow,
        flank: s.flank_deg.to_radians(),
        thick: 0.5 * s.pitch + 2.0 * grow / s.flank_deg.to_radians().cos(),
    })
}

pub fn screw_tag(lead: f64) -> String {
    format!("{TAG_SCREW}:{lead}")
}

pub fn parse_screw_tag(tag: &str) -> Option<f64> {
    tag.strip_prefix(TAG_SCREW)?.strip_prefix(':')?.parse().ok()
}

/// Thread form of a `screw_rod` for friction: mean (pitch) radius and flank angle (degrees,
/// measured in the axial section from the radial plane).
pub const TAG_SCREW_FORM: &str = "mech:screwform";

pub fn parse_screw_form(tag: &str) -> Option<(f64, f64)> {
    let mut it = tag.strip_prefix(TAG_SCREW_FORM)?.strip_prefix(':')?.split(':');
    Some((it.next()?.parse().ok()?, it.next()?.parse().ok()?))
}

pub fn screw(s: &ScrewSpec, op_id: u32) -> Result<PolyMesh, String> {
    let form = screw_form(s, 0.0)?;
    let mut mesh = form.solid(0.0, s.length, 0.0, op_id)?;
    if s.bore > 0.0 {
        if s.bore >= form.r_root - 0.4 * s.pitch {
            return Err("bore leaves no core under the thread".into());
        }
        let cut = make_extrude_2d(&circle(s.bore, 48), -1.0, s.length + 1.0, op_id)?;
        mesh = boolean_op(&mesh, &cut, BoolOp::Difference, None, op_id)?;
    }
    mesh.tag_all_faces(&screw_tag(form.hand * form.lead()));
    mesh.tag_all_faces(&format!(
        "{TAG_SCREW_FORM}:{}:{}",
        form.r_pitch, s.flank_deg
    ));
    Ok(mesh)
}

/// A round nut for `s` along Z from z = 0 to `length`, with `gap` clearance on every flank.
/// `along` is how far from the screw's start the nut will sit, so its thread lines up there.
pub fn nut(
    s: &ScrewSpec,
    od: f64,
    length: f64,
    gap: f64,
    along: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let form = screw_form(s, gap)?;
    if od <= 2.0 * form.r_tip + 1.6 {
        return Err(format!(
            "nut diameter {od} leaves under 0.8 of wall over the thread"
        ));
    }
    let body = make_extrude_2d(&circle(0.5 * od, 64), 0.0, length, op_id)?;
    let mut core = form.solid(along - 1.0, along + length + 1.0, 0.0, op_id)?;
    core.translate(sculta_core::math::Vec3::new(0.0, 0.0, -along));
    let mut mesh = boolean_op(&body, &core, BoolOp::Difference, None, op_id)?;
    mesh.tag_all_faces(&format!("{TAG_SCREW}nut"));
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid::{transformed, v, Rigid};
    use sculta_core::invariants::MeshInvariants;
    use sculta_core::math::Vec3;
    use sculta_core::spatial::clearance;

    fn spec(z: usize, mate: usize, phase: f64) -> BevelSpec {
        BevelSpec {
            z,
            mate,
            m: 1.5,
            face: 6.0,
            pa_deg: 20.0,
            shaft_deg: 90.0,
            backlash: 0.15,
            bore: 0.0,
            dflat: None,
            back: 2.0,
            phase_deg: phase,
        }
    }

    #[test]
    fn bevel_pair_meshes_at_right_angles() {
        let a = bevel_gear(&spec(16, 24, 0.0), 1).expect("a");
        let inv = MeshInvariants::compute(&a);
        assert!(inv.watertight && inv.non_manifold_edges == 0, "{inv:?}");
        let b = bevel_gear(&spec(24, 16, bevel_phase(16.0, 24.0, 0.0)), 2).expect("b");
        let b = transformed(
            &b,
            &Rigid::about_axis(Vec3::ZERO, v(0.0, 1.0, 0.0), 90f64.to_radians()),
        );
        let rep = clearance(&a, &b);
        assert!(!rep.intersecting, "bevel pair intersects");
        assert!(
            rep.min_distance < 0.3,
            "bevel pair too loose: {}",
            rep.min_distance
        );
    }

    #[test]
    fn worm_and_screw_build() {
        let w = worm(
            &WormSpec {
                m: 1.5,
                starts: 1,
                d: 14.0,
                length: 20.0,
                pa_deg: 20.0,
                backlash: 0.15,
                bore: 2.5,
                hand: "right".into(),
                phase_deg: 0.0,
            },
            1,
        )
        .expect("worm");
        let inv = MeshInvariants::compute(&w);
        assert!(inv.watertight, "{inv:?}");
        let s = ScrewSpec {
            d: 10.0,
            pitch: 2.0,
            starts: 1,
            length: 20.0,
            flank_deg: 15.0,
            hand: "right".into(),
            bore: 0.0,
        };
        let sc = screw(&s, 1).expect("screw");
        let n = nut(&s, 18.0, 8.0, 0.25, 0.0, 2).expect("nut");
        assert!(!clearance(&sc, &n).intersecting, "nut fouls the screw");
    }
}
