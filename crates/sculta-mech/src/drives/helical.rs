//! Crossed helical gears: helical gears on skew shafts (usually at 90°).
//!
//! Each gear is specified in the normal plane (normal module `mn`, normal pressure angle) and
//! drawn in its transverse plane (`mt = mn / cos b`, `tan at = tan an / cos b`), with addendum
//! `mn` and dedendum `1.25 mn`, twisted along Z by `h tan b / r` like `spur(..., helix=)`.
//! A pair meshes when the tooth traces are parallel at the pitch point: same-hand helices with
//! `b1 + b2 = shaft angle`, at centre distance `a = mn / 2 (z1 / cos b1 + z2 / cos b2)`. The
//! ratio is `z2 / z1`, not the ratio of the diameters.

use super::fmt;
use crate::decl::CouplingDecl;
use crate::gears::{bore_outline, check_common, gear_tag_ext, gear_tags, rotate_pts, ToothForm};
use crate::mechanism::{Coupling, CouplingModel, Joint, Mechanism};
use crate::rigid::{add, mul, sub};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::{Aabb, Vec3};
use sculta_core::primitives::{make_extrude_2d, make_loft_ext};
use sculta_core::PolyMesh;

/// One gear of a crossed helical pair.
#[derive(Debug, Clone)]
pub struct CrossedSpec {
    pub z: usize,
    /// Normal module.
    pub mn: f64,
    pub h: f64,
    /// Helix angle at the pitch circle, degrees; positive is right hand.
    pub helix_deg: f64,
    /// Normal pressure angle, degrees.
    pub pa_deg: f64,
    /// Normal circular backlash of the pair (each gear takes half).
    pub backlash: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
    /// Turn about the gear's own axis, degrees.
    pub phase_deg: f64,
}

/// Transverse module and pressure angle (degrees) of a helical gear given in the normal plane.
pub fn transverse(mn: f64, pa_n_deg: f64, helix_deg: f64) -> (f64, f64) {
    let b = helix_deg.to_radians();
    (
        mn / b.cos(),
        (pa_n_deg.to_radians().tan() / b.cos()).atan().to_degrees(),
    )
}

/// Normal module and pressure angle (degrees) from transverse values.
pub fn normal(mt: f64, pa_t_deg: f64, helix_deg: f64) -> (f64, f64) {
    let b = helix_deg.to_radians();
    (
        mt * b.cos(),
        (pa_t_deg.to_radians().tan() * b.cos()).atan().to_degrees(),
    )
}

/// Centre distance of a crossed helical pair: gear 1 has helix `helix1`, gear 2 `shaft - helix1`.
pub fn crossed_cd(
    z1: f64,
    z2: f64,
    mn: f64,
    helix1_deg: f64,
    shaft_deg: f64,
) -> Result<f64, String> {
    let b1 = helix1_deg.abs();
    let b2 = shaft_deg - b1;
    if !(b1 > 0.0 && b1 < 90.0 && b2 > 0.0 && b2 < 90.0) {
        return Err(format!(
            "helix {b1}° leaves {b2}° for the mate at a {shaft_deg}° shaft angle; both must be in 0..90"
        ));
    }
    Ok(0.5 * mn * (z1 / b1.to_radians().cos() + z2 / b2.to_radians().cos()))
}

/// Build one crossed helical gear on Z, centred, tooth 0 on +X at the mid-plane (before `phase`).
pub fn crossed_helical(s: &CrossedSpec, op_id: u32) -> Result<PolyMesh, String> {
    check_common(s.z, s.mn, s.h, s.pa_deg, s.backlash)?;
    if !(5.0..=75.0).contains(&s.helix_deg.abs()) {
        return Err(format!(
            "helix must be 5..75 degrees either hand (got {}); a 90° pair uses 45 on both",
            s.helix_deg
        ));
    }
    let b = s.helix_deg.to_radians();
    let (mt, pa_t) = transverse(s.mn, s.pa_deg, s.helix_deg);
    let rp = 0.5 * mt * s.z as f64;
    let rf = rp - 1.25 * s.mn;
    if s.bore > 0.0 && s.bore >= rf - 0.3 * s.mn {
        return Err(format!(
            "bore radius {} leaves no rim under the root circle (root radius {})",
            fmt(s.bore),
            fmt(rf)
        ));
    }
    let form = ToothForm::spur(
        s.z,
        mt,
        pa_t.to_radians(),
        s.mn,
        1.25 * s.mn,
        0.5 * s.backlash / b.cos(),
    );
    let profile = rotate_pts(&form.outline()?, s.phase_deg.to_radians());
    let hz = 0.5 * s.h;
    let total = s.h * b.tan() / rp;
    let layers = ((total.abs().to_degrees() / 2.0).ceil() as usize).clamp(2, 96);
    let sections: Vec<(f64, Vec<(f64, f64)>)> = (0..=layers)
        .map(|i| {
            let t = i as f64 / layers as f64;
            (-hz + s.h * t, rotate_pts(&profile, total * (t - 0.5)))
        })
        .collect();
    let mut mesh = make_loft_ext(&sections, 24, 0.0, false, op_id)?;
    if s.bore > 0.0 {
        let cutter = make_extrude_2d(
            &rotate_pts(&bore_outline(s.bore, s.dflat), s.phase_deg.to_radians()),
            -hz - s.h,
            hz + s.h,
            op_id,
        )?;
        mesh = boolean_op(&mesh, &cutter, BoolOp::Difference, None, op_id)?;
    }
    mesh.tag_all_faces(&gear_tag_ext(
        false,
        s.z,
        mt,
        pa_t,
        0.0,
        s.helix_deg,
        s.backlash,
    ));
    Ok(mesh)
}

/// (meta, helix degrees, box centre of its toothed faces) of the helical gear on `mesh`.
fn helical_gear(mesh: &PolyMesh, axis: Vec3) -> Option<(crate::gears::GearMeta, f64, Vec3)> {
    let (meta, _) = gear_tags(mesh, axis)
        .into_iter()
        .find(|(g, _)| !g.internal)?;
    let ex = super::shift::extra_of(mesh, &meta);
    if ex.helix_deg.abs() < 1e-9 {
        return None;
    }
    let mut bb = Aabb::empty();
    for f in &mesh.faces {
        if f.tags
            .iter()
            .any(|t| crate::gears::parse_gear_tag(t.as_str()) == Some(meta))
        {
            for &vi in &f.verts {
                bb.include(mesh.verts[vi]);
            }
        }
    }
    Some((meta, ex.helix_deg, bb.center()))
}

/// Resolve `gear_pair` on non-parallel axes when both gears are helical (`crossed_helical` or
/// `spur(..., helix=)`); `None` leaves the pair to the bevel and worm rules.
pub(crate) fn resolve(
    m: &Mechanism,
    c: &CouplingDecl,
    a_body: usize,
    b_body: usize,
    ja: &Joint,
    jb: &Joint,
) -> Result<Option<Coupling>, String> {
    let line = c.line;
    let (da, db) = (ja.axis.normalized(), jb.axis.normalized());
    let (Some((ga, ha, mid_a)), Some((gb, hb, mid_b))) = (
        helical_gear(&m.bodies[a_body].mesh, da),
        helical_gear(&m.bodies[b_body].mesh, db),
    ) else {
        return Ok(None);
    };
    // Closest points of the two axis lines.
    let w0 = sub(ja.at, jb.at);
    let cb = da.dot(db);
    let (d, e) = (da.dot(w0), db.dot(w0));
    let den = (1.0 - cb * cb).max(1e-12);
    let pa = add(ja.at, mul(da, (cb * e - d) / den));
    let pb = add(jb.at, mul(db, (e - cb * d) / den));
    let gap = sub(pb, pa).len();
    if gap < 1e-9 * m.length_scale {
        return Err(format!(
            "line {line}: gear_pair: '{}' and '{}' are helical gears on intersecting axes; crossed helical gears need the axes offset by crossed_cd(...)",
            c.a, c.b
        ));
    }
    let dh = mul(sub(pb, pa), 1.0 / gap);
    let shaft = da.dot(db).abs().clamp(-1.0, 1.0).acos().to_degrees();
    let (mna, pna) = normal(ga.m, ga.pa_deg, ha);
    let (mnb, pnb) = normal(gb.m, gb.pa_deg, hb);
    let (ra, rb) = (0.5 * ga.m * ga.z as f64, 0.5 * gb.m * gb.z as f64);
    let mut notes = Vec::new();
    let hand = |h: f64| if h > 0.0 { "right" } else { "left" };
    notes.push(format!(
        "crossed helical, shaft angle {}°, helix {}° {} / {}° {}",
        fmt(shaft),
        fmt(ha.abs()),
        hand(ha),
        fmt(hb.abs()),
        hand(hb)
    ));
    if (mna - mnb).abs() > 1e-6 * mna.max(mnb) {
        notes.push(format!(
            "ERROR normal modules differ ({} vs {}): crossed helical gears share the normal module",
            fmt(mna),
            fmt(mnb)
        ));
    }
    if (pna - pnb).abs() > 1e-3 {
        notes.push(format!(
            "ERROR normal pressure angles differ ({}° vs {}°)",
            fmt(pna),
            fmt(pnb)
        ));
    }
    // Tooth traces at the pitch point: gear a's radial direction there is +dh, gear b's -dh.
    let (ba, bb) = (ha.to_radians(), hb.to_radians());
    let ta = add(mul(da, ba.cos()), mul(da.cross(dh), ba.sin()));
    let tb = add(mul(db, bb.cos()), mul(db.cross(mul(dh, -1.0)), bb.sin()));
    let skew = ta.cross(tb).len();
    if skew > 0.5f64.to_radians().sin() {
        let same = ha * hb > 0.0;
        notes.push(format!(
            "ERROR helix angles {}° and {}° ({}) do not suit a {}° shaft angle: {}",
            fmt(ha.abs()),
            fmt(hb.abs()),
            if same { "same hand" } else { "opposite hands" },
            fmt(shaft),
            if same {
                format!(
                    "same-hand helices need {}° + {}° = shaft angle; make the second {}°",
                    fmt(ha.abs()),
                    fmt(hb.abs()),
                    fmt(shaft - ha.abs())
                )
            } else {
                format!(
                    "opposite hands need |{}° - {}°| = shaft angle; give both the same hand for {}°",
                    fmt(ha.abs()),
                    fmt(hb.abs()),
                    fmt(shaft)
                )
            }
        ));
    }
    let want = ra + rb;
    let mn = mna.max(1e-12);
    if (gap - want).abs() > 0.25 * mn {
        notes.push(format!(
            "ERROR centre distance {} vs {} for these gears: move them {} {}",
            fmt(gap),
            fmt(want),
            fmt((gap - want).abs()),
            if gap > want { "closer" } else { "apart" }
        ));
    } else if (gap - want).abs() > 0.02 * mn {
        notes.push(format!(
            "centre distance off by {} (adds or removes backlash)",
            fmt(gap - want)
        ));
    }
    // Both faces must be centred on the common perpendicular.
    for (mid, p, axis, who) in [(mid_a, pa, da, &c.a), (mid_b, pb, db, &c.b)] {
        let off = sub(mid, p).dot(axis);
        if off.abs() > 0.1 * mn {
            notes.push(format!(
                "ERROR '{who}' is {} off the point where the axes pass closest (along its axis): centre its face there",
                fmt(off.abs())
            ));
        }
    }
    notes.push(
        "point contact: light loads only (wear-limited, not Lewis-rated); grease the teeth".into(),
    );
    let (ka, kb) = (ra * da.dot(ta), rb * db.dot(ta));
    if kb.abs() < 1e-9 * rb.max(1e-12) {
        return Err(format!(
            "line {line}: gear_pair: '{}' cannot drive '{}' at this shaft angle (its teeth run along the other's axis)",
            c.a, c.b
        ));
    }
    let ua = sub(db, mul(da, db.dot(da))).normalized();
    let ub = sub(da, mul(db, da.dot(db))).normalized();
    Ok(Some(Coupling {
        name: c.name.clone(),
        kind: c.kind.clone(),
        model: CouplingModel::Crossed {
            a: a_body,
            b: b_body,
            ea: da,
            eb: db,
            ua,
            ub,
            ka,
            kb,
        },
        a_body,
        b_body,
        gears: None,
        belt_radii: None,
        notes,
        line,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossed_centre_distance() {
        let a = crossed_cd(12.0, 24.0, 1.5, 45.0, 90.0).expect("cd");
        assert!((a - 0.75 * 36.0 * 2f64.sqrt()).abs() < 1e-9);
        assert!(crossed_cd(12.0, 24.0, 1.5, 95.0, 90.0).is_err());
        let (mt, at) = transverse(1.5, 20.0, 45.0);
        let (mn, an) = normal(mt, at, 45.0);
        assert!((mn - 1.5).abs() < 1e-12 && (an - 20.0).abs() < 1e-9);
    }
}
