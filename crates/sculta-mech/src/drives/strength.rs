//! Printed-gear strength: Lewis root bending `sigma = Ft / (b m Y)` against a derated allowable
//! stress for the printable materials, the tip land a nozzle can print, and the shifted-pair
//! geometry notes for `check`.
//!
//! A screen, not a qualification: no speed (Barth) factor, no load sharing, no wear or heat.
//!
//! Sources:
//! - Lewis form factor Y for 20 degree full-depth teeth: Shigley's Mechanical Engineering Design,
//!   10th ed., table 14-2 (`sigma = Wt / (F m Y)` with the transmitted load Wt).
//! - Printed tensile strength (XY, the plane a flat-printed gear's teeth bend in): the typical
//!   values in `materials.rs`; for scale, Prusament PLA TDS v1.1 lists 51 +/- 3 MPa for horizontally
//!   printed bars and Prusament PETG V0 TDS 39 +/- 2 MPa (ISO 527).
//! - Derating 0.3 = 0.5 for repeated one-way bending (printed PLA keeps roughly half its static
//!   strength at 10^6 cycles: Ezeh and Susmel, Int. J. Fatigue 2019, "Fatigue strength of
//!   additively manufactured polylactide (PLA): effect of raster angle and non-zero mean
//!   stresses") x 0.6 for layer and root-notch defects and warm running.

use super::fmt;
use super::shift::{self, GearExtra};
use crate::analysis::{CouplingReport, Effort, JointReport};
use crate::decl::Settings;
use crate::gears::{gear_tags, GearMeta};
use crate::materials;
use crate::mechanism::{Coupling, CouplingModel, Mechanism};
use crate::rigid::sub;
use std::f64::consts::PI;

/// Fraction of the printed tensile strength allowed at the tooth root.
pub const DERATE: f64 = 0.3;

/// Material used when a gear pair names none.
pub const DEFAULT_MATERIAL: &str = "petg";

/// Two extrusion widths of a 0.4 mm nozzle (mm): the smallest tip land that prints solid.
pub const TIP_LAND_MM: f64 = 0.8;

/// Shigley table 14-2: (teeth, Y) for 20 degree full-depth teeth; a rack is 0.485.
const LEWIS: &[(f64, f64)] = &[
    (12.0, 0.245),
    (13.0, 0.261),
    (14.0, 0.277),
    (15.0, 0.290),
    (16.0, 0.296),
    (17.0, 0.303),
    (18.0, 0.309),
    (19.0, 0.314),
    (20.0, 0.322),
    (21.0, 0.328),
    (22.0, 0.331),
    (24.0, 0.337),
    (26.0, 0.346),
    (28.0, 0.353),
    (30.0, 0.359),
    (34.0, 0.371),
    (38.0, 0.384),
    (43.0, 0.397),
    (50.0, 0.409),
    (60.0, 0.422),
    (75.0, 0.435),
    (100.0, 0.447),
    (150.0, 0.460),
    (300.0, 0.472),
    (400.0, 0.480),
];

/// Lewis Y of the rack, used for the teeth of ring gears (which are stronger).
pub const LEWIS_RACK: f64 = 0.485;

/// Shigley's Y for `z` teeth (linear between table rows; below 12 teeth extrapolated along the
/// 12-13 slope, which is optimistic for undercut teeth).
pub fn lewis_table(z: f64) -> f64 {
    let (z0, y0) = LEWIS[0];
    if z <= z0 {
        let slope = LEWIS[1].1 - y0;
        return (y0 - slope * (z0 - z)).max(0.1);
    }
    for w in LEWIS.windows(2) {
        let ((za, ya), (zb, yb)) = (w[0], w[1]);
        if z <= zb {
            return ya + (yb - ya) * (z - za) / (zb - za);
        }
    }
    let (zl, yl) = LEWIS[LEWIS.len() - 1];
    // Toward the rack value as z grows past the table.
    LEWIS_RACK - (LEWIS_RACK - yl) * zl / z
}

/// Lewis factor measured on the tooth outline that `spur` draws (unit module, no backlash): the
/// load sits on the tip corner along the line of action, and the inscribed parabola of uniform
/// strength gives `Y = 2k/3 * cos(a) / cos(a_load)`. Only its ratio between shifted and
/// unshifted teeth is used.
pub fn lewis_geometric(z: f64, pa_deg: f64, x: f64) -> Option<f64> {
    let a = pa_deg.to_radians();
    let rp = 0.5 * z;
    let rb = rp * a.cos();
    let ra = rp + 1.0 + x;
    let rf = (rp - (1.25 - x)).max(0.15 * rp);
    let half_p = PI / (2.0 * z) + x * a.tan() / rp;
    let half = |r: f64| {
        if r <= rb {
            half_p + shift::inv(a)
        } else {
            half_p + shift::inv(a) - shift::inv((rb / r).clamp(-1.0, 1.0).acos())
        }
    };
    let mut r_tip = ra;
    if half(ra) <= 0.0 {
        let (mut lo, mut hi) = (rf.max(rb), ra);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if half(mid) > 0.002 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        r_tip = lo;
    }
    let n = 600;
    let pts: Vec<(f64, f64)> = (0..=n)
        .map(|i| {
            let r = rf + (r_tip - rf) * i as f64 / n as f64;
            let h = half(r);
            (r * h.cos(), r * h.sin())
        })
        .collect();
    let (tx, ty) = pts[n];
    let d = tx.hypot(ty);
    if d <= rb {
        return None;
    }
    let phi = ty.atan2(tx);
    let g = (rb / d).acos();
    let mut best: Option<(f64, f64)> = None;
    for sgn in [-1.0, 1.0] {
        let b = phi + sgn * g;
        let (dx, dy) = (rb * b.cos() - tx, rb * b.sin() - ty);
        if dx < 0.0 && dy < 0.0 {
            best = Some((tx - ty * dx / dy, dy.abs() / dx.hypot(dy)));
        }
    }
    let (xl, cos_load) = best?;
    let k = pts
        .iter()
        .filter(|p| p.0 < xl - 1e-9)
        .map(|p| p.1 * p.1 / (xl - p.0))
        .fold(f64::INFINITY, f64::min);
    (k.is_finite() && cos_load > 1e-9).then(|| 2.0 * k / 3.0 * a.cos() / cos_load)
}

/// Lewis Y for an external gear with shift `x`: the table value, scaled by how much the shift
/// changes the measured factor.
pub fn lewis_y(z: f64, pa_deg: f64, x: f64) -> f64 {
    let y0 = lewis_table(z);
    if x.abs() < 1e-12 {
        return y0;
    }
    match (
        lewis_geometric(z, pa_deg, x),
        lewis_geometric(z, pa_deg, 0.0),
    ) {
        (Some(g), Some(g0)) if g0 > 1e-9 => y0 * g / g0,
        _ => y0,
    }
}

/// Allowable root bending stress (MPa) for a printable material: (id, allowable, tensile).
pub fn allowable_mpa(material: &str) -> Option<(&'static str, f64, f64)> {
    materials::find(material).map(|m| (m.id, DERATE * m.yield_mpa, m.yield_mpa))
}

/// One gear's capacity: Lewis factor, allowable tangential load (N) and torque (N·mm).
#[derive(Debug, Clone, Copy)]
pub struct ToothCapacity {
    pub y: f64,
    pub ft_allow: f64,
    pub torque_allow: f64,
}

/// Capacity of one gear: `Ft = sigma * b * mn * Y`, torque `Ft * r`. Lengths in mm, stress in
/// MPa. Helical gears use the normal module and the virtual tooth count `z / cos^3(helix)`.
#[expect(
    clippy::too_many_arguments,
    reason = "plain numbers describing one gear"
)]
pub fn capacity(
    z: f64,
    m_mm: f64,
    face_mm: f64,
    pa_deg: f64,
    x: f64,
    helix_deg: f64,
    internal: bool,
    sigma: f64,
) -> ToothCapacity {
    let b = helix_deg.to_radians();
    let mn = m_mm * b.cos();
    let zv = z / b.cos().powi(3);
    let pa_n = (pa_deg.to_radians().tan() * b.cos()).atan().to_degrees();
    let y = if internal {
        LEWIS_RACK
    } else {
        lewis_y(zv, pa_n, x)
    };
    let ft_allow = sigma * face_mm * mn * y;
    ToothCapacity {
        y,
        ft_allow,
        torque_allow: ft_allow * 0.5 * m_mm * z,
    }
}

/// Round to 2 significant figures for loads (they are estimates).
fn sig2(x: f64) -> String {
    if x <= 0.0 || !x.is_finite() {
        return fmt(x);
    }
    let p = 10f64.powf(x.log10().floor() - 1.0);
    fmt((x / p).round() * p)
}

/// Axial span of the faces of `mesh` tagged as gear `meta`, along `n`.
fn span(
    mesh: &sculta_core::PolyMesh,
    meta: &GearMeta,
    n: sculta_core::math::Vec3,
) -> Option<(f64, f64)> {
    gear_tags(mesh, n)
        .into_iter()
        .find(|(g, _)| g == meta)
        .map(|(_, s)| s)
}

/// Shift, tip-land, tip-clearance and strength notes for one parallel-axis gear pair.
pub(crate) fn pair_notes(
    m: &Mechanism,
    c: &Coupling,
    settings: &Settings,
    joints: &[JointReport],
    effort: Option<&Effort>,
) -> Vec<String> {
    let mut notes = Vec::new();
    let (
        Some((ga, gb)),
        CouplingModel::Rolling {
            a, b, ca, cb, n, ..
        },
    ) = (&c.gears, &c.model)
    else {
        return notes;
    };
    let mm = m.unit_mm;
    let (mesh_a, mesh_b) = (&m.bodies[*a].mesh, &m.bodies[*b].mesh);
    let (xa, xb) = (shift::extra_of(mesh_a, ga), shift::extra_of(mesh_b, gb));
    let module = if ga.m > 0.0 { ga.m } else { gb.m };
    if module <= 0.0 || (ga.m > 0.0 && gb.m > 0.0 && (ga.m - gb.m).abs() > 1e-6) {
        return notes;
    }
    let internal = ga.internal || gb.internal;
    let (za, zb) = (ga.z as f64, gb.z as f64);
    let d = sub(*cb, *ca).len();
    let names = (&m.bodies[*a].name, &m.bodies[*b].name);

    // Profile shift: the working geometry.
    if xa.x != 0.0 || xb.x != 0.0 {
        let aw = shift::working_angle(za, zb, ga.pa_deg, xa.x, xb.x, internal);
        let std = crate::gears::centre_distance(za, zb, module, internal);
        let want = shift::working_cd(za, zb, module, ga.pa_deg, xa.x, xb.x, internal);
        notes.push(format!(
            "profile shift {} / {}: working pressure angle {}°, centre distance {} (standard {})",
            fmt(xa.x),
            fmt(xb.x),
            fmt(aw.to_degrees()),
            fmt(want),
            fmt(std)
        ));
        let (c1, c2) = shift::tip_clearances((za, xa.x), (zb, xb.x), module, d, internal);
        let cmin = c1.min(c2);
        if cmin < 0.1 * module {
            notes.push(format!(
                "tip clearance only {} ({} m; standard 0.25 m): lower the shift sum or shorten the tips",
                fmt(cmin),
                fmt(cmin / module)
            ));
        }
    }

    // Tip lands a 0.4 mm nozzle can print (transverse section = one printed layer).
    for (g, ex, name) in [(ga, xa, names.0), (gb, xb, names.1)] {
        let land = shift::tip_land(g.z as f64, g.m, g.pa_deg, ex.x, ex.backlash, g.internal) * mm;
        // The land grows about in proportion to the module.
        let m_need = (g.m * mm * TIP_LAND_MM / land.max(0.05) * 4.0).ceil() / 4.0;
        let fix = if ex.x > 0.05 {
            format!(
                "raise the module to about {} mm or lower the shift",
                fmt(m_need)
            )
        } else {
            format!("raise the module to about {} mm", fmt(m_need))
        };
        if land < 0.5 * TIP_LAND_MM {
            notes.push(format!(
                "ERROR tip land on '{name}' is {} mm, under one extrusion width (0.4 mm): the tips will not print; {fix}",
                fmt(land.max(0.0))
            ));
        } else if land < TIP_LAND_MM {
            notes.push(format!(
                "tip land on '{name}' {} mm, under 2 extrusion widths ({TIP_LAND_MM} mm): weak single-line tips; {fix}",
                fmt(land)
            ));
        }
    }

    // Lewis strength.
    let load = settings.gear_loads.iter().rev().find(|l| l.pair == c.name);
    let mat_id = load
        .and_then(|l| l.material.clone())
        .unwrap_or_else(|| DEFAULT_MATERIAL.to_string());
    let Some((mat, sigma, tensile)) = allowable_mpa(&mat_id) else {
        notes.push(format!(
            "strength unchecked: no allowable stress for '{mat_id}'"
        ));
        return notes;
    };
    let face = match (span(mesh_a, ga, *n), span(mesh_b, gb, *n)) {
        (Some(sa), Some(sb)) => sa.1.min(sb.1) - sa.0.max(sb.0),
        _ => {
            let h = |mesh: &sculta_core::PolyMesh| {
                let (lo, hi) =
                    mesh.verts
                        .iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                            let s = p.dot(*n);
                            (lo.min(s), hi.max(s))
                        });
                (lo, hi)
            };
            let (sa, sb) = (h(mesh_a), h(mesh_b));
            sa.1.min(sb.1) - sa.0.max(sb.0)
        }
    };
    if face <= 1e-9 {
        notes.push(format!(
            "ERROR the faces of '{}' and '{}' do not overlap along the axis: move them into one plane",
            names.0, names.1
        ));
        return notes;
    }
    let face_mm = face * mm;
    let cap = |g: &GearMeta, ex: &GearExtra| {
        capacity(
            g.z as f64,
            module * mm,
            face_mm,
            g.pa_deg,
            ex.x,
            ex.helix_deg,
            g.internal,
            sigma,
        )
    };
    let (ka, kb) = (cap(ga, &xa), cap(gb, &xb));
    let ft = ka.ft_allow.min(kb.ft_allow);
    let (ra, rb) = (0.5 * module * mm * za, 0.5 * module * mm * zb);
    notes.push(format!(
        "strength (Lewis, {mat}: {} MPa allowable = {} x {} MPa; a screen, not a qualification): up to {} N·mm on '{}', {} N·mm on '{}' (face {} mm, Y {}/{})",
        fmt(sigma),
        DERATE,
        fmt(tensile),
        sig2(ft * ra),
        names.0,
        sig2(ft * rb),
        names.1,
        fmt(face_mm),
        fmt(ka.y),
        fmt(kb.y)
    ));
    // The load to compare: torque= on the pair, else the drive effort carried to this gear.
    let applied = match load.and_then(|l| l.torque) {
        Some(t) => Some((t.abs(), "torque=".to_string())),
        None => effort.and_then(|e| {
            if e.unit != "N·mm" || e.peak.abs() < 1e-12 {
                return None;
            }
            let rate = joints
                .iter()
                .find(|j| j.child == *names.0 && j.unit == "deg")
                .and_then(|j| j.per_drive)?;
            (rate.abs() > 1e-9).then(|| {
                (
                    e.peak.abs() / rate.abs(),
                    format!(
                        "the drive effort ({} N·mm on {})",
                        sig2(e.peak.abs()),
                        e.drive
                    ),
                )
            })
        }),
    };
    if let Some((t, from)) = applied {
        let f = t / ra;
        // Same load on both: stress scales with the load over each gear's allowable load.
        let stress = |k: &ToothCapacity| sigma * f / k.ft_allow.max(1e-12);
        let (sa, sb) = (stress(&ka), stress(&kb));
        let worst = sa.max(sb);
        if worst > sigma {
            let grow = (worst / sigma).sqrt();
            notes.push(format!(
                "ERROR {} N·mm on '{}' (from {from}) bends the teeth at {} MPa, over the {} MPa allowable for {mat}: widen the face to {} mm or raise the module to {} mm",
                sig2(t),
                names.0,
                fmt(worst),
                fmt(sigma),
                fmt((face_mm * worst / sigma).ceil()),
                fmt((module * mm * grow * 4.0).ceil() / 4.0)
            ));
        } else {
            notes.push(format!(
                "{} N·mm on '{}' (from {from}): root stress {} MPa on '{}', {} MPa on '{}', safety {} against the allowable",
                sig2(t),
                names.0,
                fmt(sa),
                names.0,
                fmt(sb),
                names.1,
                fmt(sigma / worst.max(1e-12))
            ));
        }
    }
    notes
}

/// Attach the gear-pair notes to the coupling reports (same order as `m.couplings`).
pub(crate) fn attach(
    m: &Mechanism,
    settings: &Settings,
    joints: &[JointReport],
    effort: Option<&Effort>,
    reports: &mut [CouplingReport],
) {
    for (c, r) in m.couplings.iter().zip(reports.iter_mut()) {
        if c.gears.is_some() {
            r.notes.extend(pair_notes(m, c, settings, joints, effort));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_interpolates() {
        assert!((lewis_table(20.0) - 0.322).abs() < 1e-12);
        assert!((lewis_table(23.0) - 0.334).abs() < 1e-12);
        assert!(lewis_table(10.0) < 0.245);
        assert!(lewis_table(4000.0) > 0.48 && lewis_table(4000.0) < LEWIS_RACK);
    }

    #[test]
    fn geometric_factor_is_near_the_table() {
        // The clipped outline has no fillet, so it only roughly follows Shigley.
        let big = lewis_geometric(2000.0, 20.0, 0.0).expect("rack");
        assert!((big - 0.46).abs() < 0.03, "{big}");
        let g20 = lewis_geometric(20.0, 20.0, 0.0).expect("z20");
        assert!(g20 < big && g20 > 0.2, "{g20}");
        // Positive shift strengthens the tooth.
        assert!(lewis_y(12.0, 20.0, 0.4) > lewis_y(12.0, 20.0, 0.0));
    }
}
