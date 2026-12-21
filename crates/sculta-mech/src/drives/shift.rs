//! Profile shift: working pressure angle and centre distance of shifted pairs, the undercut
//! limit, tip thickness and tip clearance.
//!
//! Shift `x` is in modules; positive moves the generating rack away from the gear centre (thicker
//! roots, thinner tips). Formulas follow the KHK gear technical reference (involute function
//! `inv a = tan a - a`):
//!
//! - external pair: `inv aw = 2 tan a (x1 + x2) / (z1 + z2) + inv a`, `a = m (z1 + z2) / 2 * cos a / cos aw`
//! - internal pair (ring z2): `inv aw = 2 tan a (x2 - x1) / (z2 - z1) + inv a`, `a = m (z2 - z1) / 2 * cos a / cos aw`
//! - no undercut while `x >= (zmin - z) / zmin`, `zmin = floor(2 / sin^2 a)` (17 at 20 degrees)

use crate::gears::{parse_gear_tag, GearMeta, TAG_GEAR};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Involute function.
pub fn inv(a: f64) -> f64 {
    a.tan() - a
}

/// The angle (radians, 0..~1.5) whose involute is `v` (Newton's method on `inv' = tan^2`).
pub fn inv_inverse(v: f64) -> f64 {
    if v <= 0.0 {
        return 0.0;
    }
    let mut a = (3.0 * v).cbrt().min(1.4);
    for _ in 0..60 {
        let d = a.tan().powi(2).max(1e-12);
        let step = (inv(a) - v) / d;
        a = (a - step).clamp(1e-9, 1.55);
        if step.abs() < 1e-15 {
            break;
        }
    }
    a
}

/// Shift the gear builders accept.
pub fn check_shift(x: f64) -> Result<(), String> {
    if !(x.is_finite() && (-0.8..=1.0).contains(&x)) {
        return Err(format!(
            "shift must be in -0.8..=1.0 modules (got {x}); 0.3-0.6 is typical for small pinions"
        ));
    }
    Ok(())
}

/// Working pressure angle (radians) of a pair with shifts `x1`, `x2`. For an internal pair the
/// gear with more teeth is the ring, whichever order they come in.
pub fn working_angle(z1: f64, z2: f64, pa_deg: f64, x1: f64, x2: f64, internal: bool) -> f64 {
    let a = pa_deg.to_radians();
    let v = if internal {
        let ((zp, xp), (zr, xr)) = if z1 <= z2 {
            ((z1, x1), (z2, x2))
        } else {
            ((z2, x2), (z1, x1))
        };
        if (zr - zp).abs() < 1e-12 {
            return a;
        }
        2.0 * a.tan() * (xr - xp) / (zr - zp) + inv(a)
    } else {
        2.0 * a.tan() * (x1 + x2) / (z1 + z2) + inv(a)
    };
    inv_inverse(v)
}

/// Working centre distance of a shifted pair (the standard one when both shifts are 0).
pub fn working_cd(z1: f64, z2: f64, m: f64, pa_deg: f64, x1: f64, x2: f64, internal: bool) -> f64 {
    let a = pa_deg.to_radians();
    let aw = working_angle(z1, z2, pa_deg, x1, x2, internal);
    let base = if internal {
        0.5 * m * (z2 - z1).abs()
    } else {
        0.5 * m * (z1 + z2)
    };
    base * a.cos() / aw.cos()
}

/// Smallest shift that avoids undercut on an external gear of `z` teeth (negative: room to
/// spare). Uses `zmin = floor(2 / sin^2 a)`, so `(17 - z) / 17` at 20 degrees.
pub fn min_shift(z: f64, pa_deg: f64) -> f64 {
    let zmin = (2.0 / pa_deg.to_radians().sin().powi(2)).floor();
    (zmin - z) / zmin
}

/// Tooth thickness on the tip circle (arc length), for an external gear or the teeth of a ring.
/// `backlash` is the pair's total circular backlash; each gear is thinned by half of it.
pub fn tip_land(z: f64, m: f64, pa_deg: f64, x: f64, backlash: f64, internal: bool) -> f64 {
    let a = pa_deg.to_radians();
    let r = 0.5 * m * z;
    let rb = r * a.cos();
    if internal {
        // The ring's tooth space is an external tooth (addendum 1.25m + xm) thickened by half
        // the backlash; the ring tooth is what is left of the pitch.
        let space = 0.5 * PI * m + 2.0 * x * m * a.tan() + 0.5 * backlash;
        let ra = r - (1.0 - x) * m;
        if ra <= rb {
            // Tip inside the base circle: the flank is radial there; use the base half angle.
            return 2.0 * ra * (PI / z - (space / (2.0 * r) + inv(a)));
        }
        let aa = (rb / ra).clamp(-1.0, 1.0).acos();
        2.0 * ra * (PI / z - (space / (2.0 * r) + inv(a) - inv(aa)))
    } else {
        let s = 0.5 * PI * m + 2.0 * x * m * a.tan() - 0.5 * backlash;
        let ra = r + (1.0 + x) * m;
        let aa = (rb / ra).clamp(-1.0, 1.0).acos();
        2.0 * ra * (s / (2.0 * r) + inv(a) - inv(aa))
    }
}

/// Radial clearance between each gear's tip and the other's root at centre distance `d`
/// (standard gears at the standard distance: 0.25 m).
pub fn tip_clearances(
    g1: (f64, f64),
    g2: (f64, f64),
    m: f64,
    d: f64,
    internal: bool,
) -> (f64, f64) {
    let ((z1, x1), (z2, x2)) = (g1, g2);
    let (r1, r2) = (0.5 * m * z1, 0.5 * m * z2);
    if internal {
        // Pinion (fewer teeth) inside the ring.
        let ((zp, xp), (zr, xr)) = if z1 <= z2 {
            ((z1, x1), (z2, x2))
        } else {
            ((z2, x2), (z1, x1))
        };
        let (rp, rr) = (0.5 * m * zp, 0.5 * m * zr);
        let pin_tip = rp + (1.0 + xp) * m;
        let ring_root = rr + (1.25 + xr) * m;
        let ring_tip = rr - (1.0 - xr) * m;
        let pin_root = rp - (1.25 - xp) * m;
        (ring_root - (d + pin_tip), (ring_tip - d) - pin_root)
    } else {
        let (ra1, rf1) = (r1 + (1.0 + x1) * m, r1 - (1.25 - x1) * m);
        let (ra2, rf2) = (r2 + (1.0 + x2) * m, r2 - (1.25 - x2) * m);
        (d - ra1 - rf2, d - ra2 - rf1)
    }
}

/// Extras a gear's tag carries beyond [`GearMeta`]: profile shift, helix angle and backlash.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GearExtra {
    pub x: f64,
    pub helix_deg: f64,
    /// Total circular backlash of the pair the gear was cut for (0 when unknown).
    pub backlash: f64,
}

/// Read the `:x=`, `:helix=` and `:b=` fields of one gear tag.
pub fn parse_extra(tag: &str) -> Option<(GearMeta, GearExtra)> {
    let meta = parse_gear_tag(tag)?;
    let mut ex = GearExtra::default();
    for field in tag.split(':').skip(6) {
        if let Some((k, v)) = field.split_once('=') {
            let Ok(v) = v.parse::<f64>() else { continue };
            match k {
                "x" => ex.x = v,
                "helix" => ex.helix_deg = v,
                "b" => ex.backlash = v,
                _ => {}
            }
        }
    }
    Some((meta, ex))
}

/// The extras of the gear on `mesh` whose tag matches `meta` (zero when it has none).
pub fn extra_of(mesh: &PolyMesh, meta: &GearMeta) -> GearExtra {
    for f in &mesh.faces {
        for t in &f.tags {
            let t = t.as_str();
            if !t.starts_with(TAG_GEAR) {
                continue;
            }
            if let Some((m, ex)) = parse_extra(t) {
                if m == *meta {
                    return ex;
                }
            }
        }
    }
    GearExtra::default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn involute_inverse_round_trips() {
        for deg in [5.0f64, 14.5, 20.0, 25.0, 31.0, 45.0] {
            let a = deg.to_radians();
            assert!((inv_inverse(inv(a)) - a).abs() < 1e-12, "{deg}");
        }
    }

    #[test]
    fn unshifted_pairs_keep_the_standard_distance() {
        assert!((working_cd(12.0, 36.0, 1.5, 20.0, 0.0, 0.0, false) - 36.0).abs() < 1e-12);
        assert!((working_cd(18.0, 48.0, 1.5, 20.0, 0.0, 0.0, true) - 22.5).abs() < 1e-12);
        assert!((min_shift(10.0, 20.0) - 7.0 / 17.0).abs() < 1e-12);
    }

    #[test]
    fn tip_land_of_a_rack_like_gear() {
        // Very large z approaches the rack tip width pi m / 2 - 2 m tan(a).
        let w = tip_land(4000.0, 1.0, 20.0, 0.0, 0.0, false);
        let rack = 0.5 * PI - 2.0 * 20f64.to_radians().tan();
        assert!((w - rack).abs() < 2e-3, "{w} vs {rack}");
    }
}
