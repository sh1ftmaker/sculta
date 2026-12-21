//! Motor mounting plates and stand-in motor bodies.
//!
//! Frame: the output shaft runs along +Z through the origin and the motor's mounting face lies on
//! z = 0, the motor body below it. A mount plate occupies z = 0..t (the motor screws on from
//! below, its pilot boss in the plate's centre hole), so it prints flat on its underside with every
//! hole vertical. The SG90 drops through a window instead, its tabs resting on the plate's top.

use super::tables::{self, Motor};
use super::util::{hole_outline, scaled, vitamin};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::primitives::{make_extrude_2d, make_revolve};
use sculta_core::PolyMesh;

#[derive(Debug, Clone)]
pub struct MountSpec {
    pub motor: &'static Motor,
    /// Plate thickness.
    pub t: f64,
    /// Material around the motor outline.
    pub margin: f64,
    /// "clearance" | "tap" | "insert": how the plate's screw holes are made where the screws
    /// pass through the motor (ear holes) into the plate.
    pub screws: String,
    /// Diametral clearance of the pilot / boss / window opening.
    pub allowance: f64,
    /// Override hole centres (x, y) in mm, for motors whose pattern is not published (SG90).
    pub holes: Option<Vec<(f64, f64)>>,
    pub cut: bool,
    pub teardrop: Option<(f64, f64)>,
    pub s: f64,
}

fn rect(cx: f64, cy: f64, w: f64, h: f64) -> Vec<(f64, f64)> {
    vec![
        (cx - 0.5 * w, cy - 0.5 * h),
        (cx + 0.5 * w, cy - 0.5 * h),
        (cx + 0.5 * w, cy + 0.5 * h),
        (cx - 0.5 * w, cy + 0.5 * h),
    ]
}

/// Rounded rectangle, corner radius `r`.
fn rounded_rect(cx: f64, cy: f64, w: f64, h: f64, r: f64) -> Vec<(f64, f64)> {
    let r = r.min(0.5 * w.min(h) - 1e-9).max(0.0);
    let mut pts = Vec::new();
    let corners = [
        (cx + 0.5 * w - r, cy - 0.5 * h + r, -0.5),
        (cx + 0.5 * w - r, cy + 0.5 * h - r, 0.0),
        (cx - 0.5 * w + r, cy + 0.5 * h - r, 0.5),
        (cx - 0.5 * w + r, cy - 0.5 * h + r, 1.0),
    ];
    for (x, y, a0) in corners {
        for i in 0..=6 {
            let a = std::f64::consts::PI * (a0 + 0.5 * i as f64 / 6.0);
            pts.push((x + r * a.cos(), y + r * a.sin()));
        }
    }
    pts
}

/// Screw hole diameter (mm) in the plate and a description for the notes.
fn screw_hole(m: &Motor, screws: &str) -> Result<(f64, String), String> {
    if !m.ear_holes {
        // The motor's own holes are tapped: the plate needs clearance holes.
        return Ok(if m.screw == "M1.6" {
            (
                tables::M1_6_CLEARANCE,
                "M1.6 clearance (ISO 273 coarse)".into(),
            )
        } else {
            (tables::m3::CLEARANCE, "M3 clearance".into())
        });
    }
    match screws {
        "tap" | "self_tap" | "selftap" => Ok((tables::m3::SELF_TAP, "M3 self-tapping".into())),
        "insert" | "heat_set" => Ok((tables::m3::INSERT, "M3 heat-set insert".into())),
        "clearance" | "through" => Ok((tables::m3::CLEARANCE, "M3 clearance (add nuts)".into())),
        other => Err(format!(
            "screws must be \"tap\", \"insert\" or \"clearance\" (got \"{other}\")"
        )),
    }
}

/// The mount plate (or, with `cut`, only the holes to cut from your own part). Returns the mesh
/// and notes on the hardware it needs.
pub fn motor_mount(p: &MountSpec, op_id: u32) -> Result<(PolyMesh, Vec<String>), String> {
    let m = p.motor;
    let s = p.s;
    let t = p.t;
    let mut notes = Vec::new();
    if t * (1.0 / s) < 1.6 {
        return Err("plate thickness t must be at least 1.6 mm".into());
    }
    let (hole_mm, hole_kind) = screw_hole(m, &p.screws)?;
    let centres: Vec<(f64, f64)> = match &p.holes {
        Some(h) => h.clone(),
        None => m.holes.to_vec(),
    };
    if centres.is_empty() {
        notes.push(format!(
            "{}: {} does not publish the mounting hole spacing, so no screw holes are cut; measure your part and pass holes=[(x, y), ...] in mm",
            m.label, m.source
        ));
    }
    // Openings through the plate.
    let mut openings: Vec<Vec<(f64, f64)>> = Vec::new();
    if m.id == "sg90" {
        let (w, h) = m.body;
        openings.push(rect(
            m.body_c.0 * s,
            m.body_c.1 * s,
            w * s + p.allowance,
            h * s + p.allowance,
        ));
    } else {
        let r = 0.5 * (m.boss_d * s + p.allowance);
        openings.push(hole_outline(r, p.teardrop, 64));
    }
    let insert_blind = p.screws == "insert" && m.ear_holes && !p.cut;
    for &(x, y) in &centres {
        let r = 0.5 * hole_mm * s;
        let c: Vec<(f64, f64)> = hole_outline(r, p.teardrop, 24)
            .into_iter()
            .map(|(u, v)| (u + x * s, v + y * s))
            .collect();
        if !insert_blind {
            openings.push(c);
        }
    }
    if p.cut {
        let mut acc: Option<PolyMesh> = None;
        for o in &openings {
            let solid = make_extrude_2d(o, -s, t + s, op_id)?;
            acc = Some(match acc {
                None => solid,
                Some(a) => boolean_op(&a, &solid, BoolOp::Union, None, op_id)?,
            });
        }
        if insert_blind {
            notes.push("heat-set inserts are cut only on the plate".into());
        }
        return Ok((acc.ok_or("nothing to cut")?, notes));
    }
    // Plate outline: the motor's face outline (and the hole pattern) grown by the margin.
    let (bw, bh) = m.body;
    let (mut x0, mut y0, mut x1, mut y1) = (
        m.body_c.0 - 0.5 * bw,
        m.body_c.1 - 0.5 * bh,
        m.body_c.0 + 0.5 * bw,
        m.body_c.1 + 0.5 * bh,
    );
    if m.id == "sg90" {
        x0 = m.body_c.0 - 0.5 * tables::SG90_TABS;
        x1 = m.body_c.0 + 0.5 * tables::SG90_TABS;
    }
    for &(x, y) in &centres {
        let r = 0.5 * hole_mm + 2.0;
        x0 = x0.min(x - r);
        x1 = x1.max(x + r);
        y0 = y0.min(y - r);
        y1 = y1.max(y + r);
    }
    let mg = p.margin / s;
    let outline = rounded_rect(
        0.5 * (x0 + x1) * s,
        0.5 * (y0 + y1) * s,
        (x1 - x0 + 2.0 * mg) * s,
        (y1 - y0 + 2.0 * mg) * s,
        3.0 * s,
    );
    let mut plate = make_extrude_2d_with_holes(&outline, &openings, 0.0, t, op_id)?;
    if insert_blind {
        // Blind insert holes from the top, so the insert's melt stays in the plate.
        for &(x, y) in &centres {
            let r = 0.5 * hole_mm * s;
            let depth = (tables::m3::INSERT_DEPTH * s).min(t - 0.8 * s);
            let c: Vec<(f64, f64)> = hole_outline(r, None, 24)
                .into_iter()
                .map(|(u, v)| (u + x * s, v + y * s))
                .collect();
            let cutter = make_extrude_2d(&c, t - depth, t + 1.0 * s, op_id)?;
            plate = boolean_op(&plate, &cutter, BoolOp::Difference, None, op_id)?;
        }
        if t < (tables::m3::INSERT_DEPTH + 0.8) * s {
            notes.push(format!(
                "{} plate is {} mm thick; M3 heat-set inserts want {} mm: thicken it to t >= {} mm",
                m.label,
                fmt(t / s),
                fmt(tables::m3::INSERT_DEPTH),
                fmt(tables::m3::INSERT_DEPTH + 0.8)
            ));
        }
    }
    if !centres.is_empty() {
        let tm = t / s;
        let depth = m.thread_depth;
        let len = if m.ear_holes {
            "through the motor's ears into the plate".to_string()
        } else if depth > 0.0 {
            // Engage at least 2.5 mm, and no deeper than the motor's threads.
            match screw_length(tm + 2.5, tm + depth) {
                Some(l) => format!(
                    "{} x {l} (the motor's threads are {} mm deep)",
                    m.screw,
                    fmt(depth)
                ),
                None => format!(
                    "{} up to {} mm long (plate {} + {} of thread)",
                    m.screw,
                    fmt(tm + depth),
                    fmt(tm),
                    fmt(depth)
                ),
            }
        } else {
            format!(
                "{} {} mm long plus the motor's thread depth",
                m.screw,
                fmt(tm)
            )
        };
        notes.push(format!(
            "{} mount: {} screws, {} holes: {len}",
            m.label,
            centres.len(),
            hole_kind
        ));
    }
    Ok((plate, notes))
}

/// A stand-in motor body (not printed), so renders and clearance checks see the motor.
pub fn motor_body(m: &Motor, shaft: bool, s: f64, op_id: u32) -> Result<PolyMesh, String> {
    let (bw, bh) = m.body;
    let (cx, cy) = m.body_c;
    let depth = m.body_depth * s;
    let mut body = if m.round_body {
        let prof = vec![
            (0.0, -depth),
            (0.5 * bw * s, -depth),
            (0.5 * bw * s, 0.0),
            (0.0, 0.0),
        ];
        let mut b = make_revolve(&prof, 64, op_id)?;
        b.translate(sculta_core::math::Vec3::new(cx * s, cy * s, 0.0));
        b
    } else {
        let r = if m.id == "nema17" { 4.0 } else { 0.8 };
        make_extrude_2d(
            &rounded_rect(cx * s, cy * s, bw * s, bh * s, r * s),
            -depth,
            0.0,
            op_id,
        )?
    };
    if m.id == "28byj48" {
        // Ears with the screw holes.
        let ears = rounded_rect(cx * s, cy * s, 42.0 * s, 7.0 * s, 3.5 * s);
        let holes: Vec<Vec<(f64, f64)>> = m
            .holes
            .iter()
            .map(|&(x, y)| {
                hole_outline(2.1 * s, None, 20)
                    .into_iter()
                    .map(|(u, v)| (u + x * s, v + y * s))
                    .collect()
            })
            .collect();
        let e = make_extrude_2d_with_holes(&ears, &holes, -s, -0.01 * s, op_id)?;
        body = boolean_op(&body, &e, BoolOp::Union, None, op_id)?;
    }
    if m.id == "sg90" {
        // Tabs at the plate level and the case above them.
        let tabs = rect(cx * s, cy * s, tables::SG90_TABS * s, bh * s);
        let tab = make_extrude_2d(&tabs, 0.0, 2.5 * s, op_id)?;
        body = boolean_op(&body, &tab, BoolOp::Union, None, op_id)?;
        let top = make_extrude_2d(
            &rect(cx * s, cy * s, bw * s, bh * s),
            1.0 * s,
            tables::SG90_ABOVE_TABS * s,
            op_id,
        )?;
        body = boolean_op(&body, &top, BoolOp::Union, None, op_id)?;
    } else if m.boss_d > 0.0 {
        // Pilot boss as a ring, so a separate shaft part can turn inside it.
        let ro = 0.5 * m.boss_d * s;
        let ri = (0.5 * m.shaft_d + 0.5) * s;
        let ring = make_extrude_2d_with_holes(
            &hole_outline(ro, None, 64),
            &[hole_outline(ri, None, 32)],
            -0.5 * s,
            m.boss_h * s,
            op_id,
        )?;
        body = boolean_op(&body, &ring, BoolOp::Union, None, op_id)?;
        if shaft {
            let sh = shaft_section(m.shaft_d * s, m.shaft_flat * s, m.double_flat);
            let sm = make_extrude_2d(&sh, -0.5 * s, m.shaft_len * s, op_id)?;
            body = boolean_op(&body, &sm, BoolOp::Union, None, op_id)?;
        } else {
            // A clearance hole where the shaft enters, so a separate shaft part can turn in it.
            let hole = make_extrude_2d(&hole_outline(ri, None, 32), -3.0 * s, 1.0 * s, op_id)?;
            body = boolean_op(&body, &hole, BoolOp::Difference, None, op_id)?;
        }
    }
    vitamin(&mut body, m.label);
    Ok(body)
}

/// Shaft cross-section: round, one flat (D) or two flats, `flat` = distance across the flat(s).
pub fn shaft_section(d: f64, flat: f64, double: bool) -> Vec<(f64, f64)> {
    let r = 0.5 * d;
    if flat >= d - 1e-9 || flat <= 0.0 {
        return hole_outline(r, None, 64);
    }
    let n = 96;
    if double {
        // Flats at x = ±flat/2.
        let h = 0.5 * flat;
        let a = (h / r).acos();
        let mut pts = Vec::new();
        let pi = std::f64::consts::PI;
        for (a0, a1) in [(a, pi - a), (pi + a, 2.0 * pi - a)] {
            for i in 0..=n / 2 {
                let t = a0 + (a1 - a0) * i as f64 / (n / 2) as f64;
                pts.push((r * t.cos(), r * t.sin()));
            }
        }
        pts
    } else {
        // One flat at x = flat - r (on the +X side).
        crate::gears::bore_outline(r, Some(flat - r))
    }
}

/// Grown copy of a section for a bore around it.
pub fn bore_section(
    d: f64,
    flat: f64,
    double: bool,
    allowance: f64,
    teardrop: Option<(f64, f64)>,
) -> Vec<(f64, f64)> {
    if flat >= d - 1e-9 || flat <= 0.0 {
        return hole_outline(0.5 * (d + allowance), teardrop, 64);
    }
    scaled(&shaft_section(d, flat, double), (d + allowance) / d)
}

/// Preferred nominal lengths of ISO 4762 socket head cap screws (ISO 4762:2004 Table 1) up to
/// 30 mm.
const ISO4762_LENGTHS: &[f64] = &[
    2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0,
];

/// The longest standard screw length in `lo..=hi` mm.
pub(super) fn screw_length(lo: f64, hi: f64) -> Option<String> {
    ISO4762_LENGTHS
        .iter()
        .rev()
        .find(|&&l| l >= lo - 1e-9 && l <= hi + 1e-9)
        .map(|l| fmt(*l))
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
