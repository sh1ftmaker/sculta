//! Cycloidal drives: a lobed disc on an eccentric rolls inside a ring of pins, and pins on the
//! output plate ride in holes in the disc.
//!
//! With `N` ring pins on a circle of radius `R`, eccentricity `e` and `N - 1` lobes, the disc
//! centre circles the input axis once per input turn while the disc turns `-1 / (N - 1)` turn
//! (reduction `N - 1 : 1`, opposite direction, ring held). Seen from the disc, a pin centre
//! traces the curtate epitrochoid `p(s) = R e^{is} - e e^{iNs}`; the disc outline is that curve
//! offset inward by the pin radius (plus a running gap). The curve is regular while
//! `e N / R < 1`, and the offset has no cusps while the pin radius stays below the curve's
//! tightest convex radius of curvature. Output pins of radius `r` sit in holes of radius
//! `r + e + gap`: every pin stays `e` from its hole centre, so the output turns with the disc
//! (a constant-velocity parallel-crank coupling). Two discs on eccentrics 180° apart balance
//! each other. Ref: https://en.wikipedia.org/wiki/Cycloidal_drive
//!
//! Both couplings reuse the parallel-axis rolling constraint: disc and ring are an internal pair
//! with pitch radii `e (N - 1)` and `e N`; disc and output are an internal pair with equal radii,
//! which makes their absolute turns equal whatever the eccentric does.

use super::fmt;
use crate::decl::CouplingDecl;
use crate::gears::{bore_outline, circle};
use crate::mechanism::{Coupling, CouplingModel, Joint, Mechanism};
use crate::rigid::{mul, sub};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::math::{Aabb, Vec3};
use sculta_core::primitives::{make_cylinder, make_extrude_2d};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

pub const TAG_CYCLOID: &str = "mech:cycloid";

/// Pin ring geometry shared by the disc and the housing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cycloid {
    pub pins: usize,
    /// Pin circle radius.
    pub r: f64,
    pub pin_r: f64,
    /// Eccentricity.
    pub e: f64,
}

/// Output pins: count, pin radius, pin circle radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutputPins {
    pub n: usize,
    pub pin_r: f64,
    pub at_r: f64,
}

impl Cycloid {
    pub fn lobes(&self) -> usize {
        self.pins - 1
    }

    /// Pin-centre path in the disc frame and its first two derivatives.
    fn pitch(&self, s: f64) -> [(f64, f64); 3] {
        let n = self.pins as f64;
        let (r, e) = (self.r, self.e);
        [
            (
                r * s.cos() - e * (n * s).cos(),
                r * s.sin() - e * (n * s).sin(),
            ),
            (
                -r * s.sin() + e * n * (n * s).sin(),
                r * s.cos() - e * n * (n * s).cos(),
            ),
            (
                -r * s.cos() + e * n * n * (n * s).cos(),
                -r * s.sin() + e * n * n * (n * s).sin(),
            ),
        ]
    }

    /// `e N / R`: the pin path is a regular curve only below 1.
    pub fn loop_factor(&self) -> f64 {
        self.e * self.pins as f64 / self.r
    }

    /// Tightest radius of curvature where the pin path bulges outward (the lobe tips).
    pub fn min_convex_rho(&self) -> f64 {
        let n = 4000;
        (0..n)
            .map(|i| {
                let s = 2.0 * PI * i as f64 / n as f64;
                let [_, (dx, dy), (ddx, ddy)] = self.pitch(s);
                let k = (dx * ddy - dy * ddx) / (dx * dx + dy * dy).powf(1.5);
                if k > 1e-12 {
                    1.0 / k
                } else {
                    f64::INFINITY
                }
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Geometry checks shared by the parts; `gap` is the running gap the disc is cut with.
    pub fn check(&self, gap: f64) -> Result<(), String> {
        if !(4..=99).contains(&self.pins) {
            return Err(format!(
                "pins must be in 4..=99 (got {}); the reduction is pins - 1",
                self.pins
            ));
        }
        if !(self.r > 0.0 && self.pin_r > 0.0 && self.e > 0.0 && gap >= 0.0) {
            return Err("cycloid needs r, pin_r and e > 0 and gap >= 0".into());
        }
        let k = self.loop_factor();
        if k >= 1.0 {
            return Err(format!(
                "e x pins / r = {} must be below 1 (the disc outline would loop): lower e to under {}, use fewer pins or a larger pin circle",
                fmt(k),
                fmt(self.r / self.pins as f64)
            ));
        }
        let spacing = 2.0 * self.r * (PI / self.pins as f64).sin();
        if 2.0 * self.pin_r >= spacing {
            return Err(format!(
                "pins of radius {} overlap: {} pins on a {} circle are {} apart",
                fmt(self.pin_r),
                self.pins,
                fmt(self.r),
                fmt(spacing)
            ));
        }
        let rho = self.min_convex_rho();
        if self.pin_r + gap >= rho {
            return Err(format!(
                "pin radius {} (+ gap {}) reaches the lobes' tightest curvature radius {}: the disc outline would cusp; use smaller pins, a smaller e or a larger pin circle",
                fmt(self.pin_r),
                fmt(gap),
                fmt(rho)
            ));
        }
        if self.pin_r + gap <= self.e {
            return Err(format!(
                "pin radius {} must exceed e {} so the lobe tips stay inside the ring wall",
                fmt(self.pin_r),
                fmt(self.e)
            ));
        }
        Ok(())
    }

    /// Disc outline (CCW), cut for an eccentric at `phase` radians: the lobes are turned by
    /// `-phase / (N - 1)`, as the disc would be after the input turned `phase`.
    pub fn profile(&self, gap: f64, phase: f64) -> Result<Vec<(f64, f64)>, String> {
        self.check(gap)?;
        let off = self.pin_r + gap;
        let n = (self.lobes() * 96).clamp(480, 4800);
        let turn = -phase / self.lobes() as f64;
        let (st, ct) = turn.sin_cos();
        let pts: Vec<(f64, f64)> = (0..n)
            .map(|i| {
                let s = 2.0 * PI * i as f64 / n as f64;
                let [(x, y), (dx, dy), _] = self.pitch(s);
                let l = dx.hypot(dy).max(1e-12);
                // CCW curve: the inside is to the left of the tangent.
                let (px, py) = (x - off * dy / l, y + off * dx / l);
                (px * ct - py * st, px * st + py * ct)
            })
            .collect();
        let turning: f64 = (0..n)
            .map(|i| {
                let a = pts[i];
                let b = pts[(i + 1) % n];
                let c = pts[(i + 2) % n];
                let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
                (u.0 * v.1 - u.1 * v.0).atan2(u.0 * v.0 + u.1 * v.1)
            })
            .sum();
        if (turning - 2.0 * PI).abs() > 0.1 {
            return Err(
                "the disc outline folds over itself: use smaller pins or a smaller e".into(),
            );
        }
        Ok(pts)
    }

    /// Smallest distance from the disc centre to its outline (the valley floor).
    pub fn valley(&self, gap: f64) -> f64 {
        self.r - self.e - self.pin_r - gap
    }
}

fn tag_disc(c: &Cycloid, gap: f64, out: &OutputPins) -> String {
    format!(
        "{TAG_CYCLOID}:disc:{}:{}:{}:{}:{}:{}:{}:{}",
        c.pins, c.r, c.pin_r, c.e, gap, out.n, out.pin_r, out.at_r
    )
}

/// (pin ring, gap, output pins) from a disc tag.
pub fn parse_disc(tag: &str) -> Option<(Cycloid, f64, OutputPins)> {
    let rest = tag.strip_prefix(TAG_CYCLOID)?.strip_prefix(":disc:")?;
    let v: Vec<&str> = rest.split(':').collect();
    if v.len() < 8 {
        return None;
    }
    let f = |i: usize| v[i].parse::<f64>().ok();
    Some((
        Cycloid {
            pins: v[0].parse().ok()?,
            r: f(1)?,
            pin_r: f(2)?,
            e: f(3)?,
        },
        f(4)?,
        OutputPins {
            n: v[5].parse().ok()?,
            pin_r: f(6)?,
            at_r: f(7)?,
        },
    ))
}

/// (pins, pin circle radius, pin radius) from a ring tag.
pub fn parse_ring(tag: &str) -> Option<(usize, f64, f64)> {
    let rest = tag.strip_prefix(TAG_CYCLOID)?.strip_prefix(":ring:")?;
    let mut it = rest.split(':');
    Some((
        it.next()?.parse().ok()?,
        it.next()?.parse().ok()?,
        it.next()?.parse().ok()?,
    ))
}

pub fn parse_output(tag: &str) -> Option<OutputPins> {
    let rest = tag.strip_prefix(TAG_CYCLOID)?.strip_prefix(":out:")?;
    let mut it = rest.split(':');
    Some(OutputPins {
        n: it.next()?.parse().ok()?,
        pin_r: it.next()?.parse().ok()?,
        at_r: it.next()?.parse().ok()?,
    })
}

/// The disc: lobed outline, a bore for the eccentric and holes for the output pins, centred on
/// the origin with its faces at z = ±h/2. `min_wall` is the thinnest wall allowed between holes
/// and edges (2 extrusion widths).
#[expect(clippy::too_many_arguments, reason = "the disc's own dimensions")]
pub fn disc(
    c: &Cycloid,
    h: f64,
    bore: f64,
    dflat: Option<f64>,
    out: &OutputPins,
    gap: f64,
    phase_deg: f64,
    min_wall: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(h > 0.0 && bore >= 0.0) {
        return Err("cycloid_disc needs h > 0 and bore >= 0".into());
    }
    let outline = c.profile(gap, phase_deg.to_radians())?;
    let valley = c.valley(gap);
    let mut holes: Vec<Vec<(f64, f64)>> = Vec::new();
    if bore > 0.0 {
        if bore + min_wall > valley {
            return Err(format!(
                "bore radius {} leaves less than {} to the lobes' valleys at {}",
                fmt(bore),
                fmt(min_wall),
                fmt(valley)
            ));
        }
        holes.push(bore_outline(bore, dflat));
    }
    if out.n > 0 {
        let hole_r = out.pin_r + c.e + gap;
        if out.at_r + hole_r + min_wall > valley {
            return Err(format!(
                "output holes (radius {} = pin {} + e {} + gap {}) on a {} circle reach within {} of the lobes' valleys at {}: move them in or use smaller pins",
                fmt(hole_r),
                fmt(out.pin_r),
                fmt(c.e),
                fmt(gap),
                fmt(out.at_r),
                fmt(min_wall),
                fmt(valley)
            ));
        }
        if bore > 0.0 && out.at_r - hole_r - min_wall < bore {
            return Err(format!(
                "output holes on a {} circle come within {} of the bore (radius {}): move them out",
                fmt(out.at_r),
                fmt(min_wall),
                fmt(bore)
            ));
        }
        let between = 2.0 * out.at_r * (PI / out.n as f64).sin() - 2.0 * hole_r;
        if out.n > 1 && between < min_wall {
            return Err(format!(
                "{} output holes of radius {} on a {} circle leave {} between them (want {})",
                out.n,
                fmt(hole_r),
                fmt(out.at_r),
                fmt(between),
                fmt(min_wall)
            ));
        }
        for j in 0..out.n {
            let a = 2.0 * PI * j as f64 / out.n as f64;
            holes.push(
                circle(hole_r, 96)
                    .into_iter()
                    .map(|(x, y)| (x + out.at_r * a.cos(), y + out.at_r * a.sin()))
                    .collect(),
            );
        }
    }
    let mut mesh = if holes.is_empty() {
        make_extrude_2d(&outline, -0.5 * h, 0.5 * h, op_id)?
    } else {
        make_extrude_2d_with_holes(&outline, &holes, -0.5 * h, 0.5 * h, op_id)?
    };
    mesh.tag_all_faces(&tag_disc(c, gap, out));
    Ok(mesh)
}

/// The pin ring as a housing wall: `pins` half-round pins of radius `pin_r` stand proud of a
/// wall whose inside is the pin circle (radius `r`), `rim` thick behind the pin centres, faces at
/// z = ±h/2. Prints flat with the pins vertical, no supports.
pub fn ring(
    pins: usize,
    r: f64,
    pin_r: f64,
    h: f64,
    rim: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(4..=99).contains(&pins) || !(r > 0.0 && pin_r > 0.0 && h > 0.0 && rim > 0.0) {
        return Err("cycloid_ring needs 4..=99 pins and r, pin_r, h, rim > 0".into());
    }
    let pitch = 2.0 * PI / pins as f64;
    if 2.0 * pin_r >= 2.0 * r * (pitch / 2.0).sin() {
        return Err(format!(
            "pins of radius {} overlap on a {} circle",
            fmt(pin_r),
            fmt(r)
        ));
    }
    // Where each pin circle crosses the wall circle, as an angle about the ring centre.
    let delta = 2.0 * (pin_r / (2.0 * r)).asin();
    let mut inner = Vec::new();
    for k in 0..pins {
        let phi = pitch * k as f64;
        // Pin bump from the wall crossing before it (seen from the pin centre at 270° - delta/2
        // from the radial direction), round the inside (180°), to the one after (90° + delta/2).
        let nb = 32;
        for i in 0..=nb {
            let b = (1.5 * PI - 0.5 * delta) - (PI - delta) * i as f64 / nb as f64;
            let local = phi + b;
            inner.push((
                r * phi.cos() + pin_r * local.cos(),
                r * phi.sin() + pin_r * local.sin(),
            ));
        }
        // Wall arc to the next pin.
        let (a0, a1) = (phi + delta, phi + pitch - delta);
        let nw = ((a1 - a0) / 0.05).ceil().max(2.0) as usize;
        for i in 1..nw {
            let a = a0 + (a1 - a0) * i as f64 / nw as f64;
            inner.push((r * a.cos(), r * a.sin()));
        }
    }
    let segs = ((r + rim) * 8.0).ceil().clamp(96.0, 720.0) as usize;
    let mut mesh =
        make_extrude_2d_with_holes(&circle(r + rim, segs), &[inner], -0.5 * h, 0.5 * h, op_id)?;
    mesh.tag_all_faces(&format!("{TAG_CYCLOID}:ring:{pins}:{r}:{pin_r}"));
    Ok(mesh)
}

/// Output plate (z = 0..t, radius `plate_r`) with `n` pins of radius `pin_r` on an `at_r` circle
/// hanging `length` below it. Print it upside down: the pins stand up, no supports.
#[expect(clippy::too_many_arguments, reason = "the plate's own dimensions")]
pub fn output(
    n: usize,
    pin_r: f64,
    at_r: f64,
    length: f64,
    plate_r: f64,
    t: f64,
    bore: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(1..=36).contains(&n) || !(pin_r > 0.0 && at_r > 0.0 && length > 0.0 && t > 0.0) {
        return Err("cycloid_output needs 1..=36 pins and pin_r, at_r, length, t > 0".into());
    }
    if plate_r < at_r + pin_r {
        return Err(format!(
            "plate radius {} does not cover the pins (at {} + {})",
            fmt(plate_r),
            fmt(at_r),
            fmt(pin_r)
        ));
    }
    if bore > 0.0 && bore >= at_r - pin_r {
        return Err(format!(
            "bore radius {} cuts into the pins at {} - {}",
            fmt(bore),
            fmt(at_r),
            fmt(pin_r)
        ));
    }
    let segs = (plate_r * 8.0).ceil().clamp(96.0, 512.0) as usize;
    let mut mesh = if bore > 0.0 {
        make_extrude_2d_with_holes(&circle(plate_r, segs), &[circle(bore, 96)], 0.0, t, op_id)?
    } else {
        make_extrude_2d(&circle(plate_r, segs), 0.0, t, op_id)?
    };
    for j in 0..n {
        let a = 2.0 * PI * j as f64 / n as f64;
        let len = length + 0.5 * t;
        let pin = crate::rigid::transformed(
            &make_cylinder(pin_r, len, 64, op_id),
            &crate::rigid::Rigid::translation(Vec3::new(
                at_r * a.cos(),
                at_r * a.sin(),
                -length + 0.5 * len,
            )),
        );
        mesh = boolean_op(&mesh, &pin, BoolOp::Union, None, op_id)?;
    }
    mesh.tag_all_faces(&format!("{TAG_CYCLOID}:out:{n}:{pin_r}:{at_r}"));
    Ok(mesh)
}

fn find<T>(mesh: &PolyMesh, parse: impl Fn(&str) -> Option<T>) -> Option<T> {
    crate::bevel::find_tag(mesh, parse)
}

/// Box centre of the faces of `mesh` whose tag starts with `prefix`.
fn tagged_centre(mesh: &PolyMesh, prefix: &str) -> Vec3 {
    let mut bb = Aabb::empty();
    for f in &mesh.faces {
        if f.tags.iter().any(|t| t.as_str().starts_with(prefix)) {
            for &vi in &f.verts {
                bb.include(mesh.verts[vi]);
            }
        }
    }
    if bb.is_valid() {
        bb.center()
    } else {
        mesh.aabb().center()
    }
}

/// `cycloid_pair(disc, ring_or_output)`: the disc rolling in its pin ring, or the output pins
/// following the disc. `ja`/`jb` are the turning joints of the two parts, if any.
pub(crate) fn resolve(
    m: &Mechanism,
    c: &CouplingDecl,
    a_body: usize,
    b_body: usize,
    ja: Option<&Joint>,
    jb: Option<&Joint>,
) -> Result<Coupling, String> {
    let line = c.line;
    let (da, db) = (
        find(&m.bodies[a_body].mesh, parse_disc),
        find(&m.bodies[b_body].mesh, parse_disc),
    );
    let (disc_body, other, jd, jo, (cyc, gap, holes)) = match (da, db) {
        (Some(d), _) => (a_body, b_body, ja, jb, d),
        (None, Some(d)) => (b_body, a_body, jb, ja, d),
        _ => {
            return Err(format!(
                "line {line}: cycloid_pair: neither '{}' nor '{}' was built with cycloid_disc()",
                c.a, c.b
            ))
        }
    };
    let dname = &m.bodies[disc_body].name;
    let oname = &m.bodies[other].name;
    let jd = jd.ok_or_else(|| {
        format!(
            "line {line}: cycloid_pair: the disc '{dname}' needs a revolute joint on its eccentric"
        )
    })?;
    let n = jd.axis.normalized();
    if let Some(j) = jo {
        if j.axis.normalized().cross(n).len() > 1e-3 {
            return Err(format!(
                "line {line}: cycloid_pair: '{dname}' and '{oname}' must turn on parallel axes"
            ));
        }
    }
    let cd = jd.at;
    let on_plane = |p: Vec3| {
        let d = sub(p, cd);
        sub(p, mul(n, d.dot(n)))
    };
    let mm = m.unit_mm;
    let tol = (0.02 / mm).max(0.02 * cyc.e);
    let mut notes = Vec::new();
    let omesh = &m.bodies[other].mesh;
    let (co, ra, rb) = if let Some((pins, r, pin_r)) = find(omesh, parse_ring) {
        let co = on_plane(match jo {
            Some(j) => j.at,
            None => tagged_centre(omesh, &format!("{TAG_CYCLOID}:ring")),
        });
        let d = sub(co, cd).len();
        if pins != cyc.pins {
            notes.push(format!(
                "ERROR '{dname}' was cut for {} pins ({} lobes) but '{oname}' has {pins}",
                cyc.pins,
                cyc.lobes()
            ));
        }
        if (r - cyc.r).abs() > 1e-6 * r || (pin_r - cyc.pin_r).abs() > 1e-6 * pin_r {
            notes.push(format!(
                "ERROR '{dname}' was cut for pins r {} on a {} circle but '{oname}' has r {} on {}",
                fmt(cyc.pin_r),
                fmt(cyc.r),
                fmt(pin_r),
                fmt(r)
            ));
        }
        if (d - cyc.e).abs() > tol {
            notes.push(format!(
                "ERROR the disc centre sits {} from the ring centre but the disc was cut for e = {}: put its eccentric at e",
                fmt(d),
                fmt(cyc.e)
            ));
        }
        notes.push(format!(
            "{} lobes in {} pins: the disc turns -1/{} turn per turn of its eccentric (ring held)",
            cyc.lobes(),
            cyc.pins,
            cyc.lobes()
        ));
        notes.push(format!(
            "e x pins / r = {} (< 1); pin r {} + gap {} vs tightest lobe curvature {}: no cusps",
            fmt(cyc.loop_factor()),
            fmt(cyc.pin_r),
            fmt(gap),
            fmt(cyc.min_convex_rho())
        ));
        let d = d.max(1e-12);
        (co, d * cyc.lobes() as f64, d * cyc.pins as f64)
    } else if let Some(out) = find(omesh, parse_output) {
        let jo = jo.ok_or_else(|| {
            format!("line {line}: cycloid_pair: the output '{oname}' needs a revolute joint")
        })?;
        let co = on_plane(jo.at);
        let d = sub(co, cd).len();
        if out.n != holes.n {
            notes.push(format!(
                "ERROR '{dname}' has {} holes but '{oname}' has {} pins",
                holes.n, out.n
            ));
        }
        if (out.at_r - holes.at_r).abs() > 1e-6 * out.at_r.max(1e-12) {
            notes.push(format!(
                "ERROR the holes sit on a {} circle but the output pins on {}",
                fmt(holes.at_r),
                fmt(out.at_r)
            ));
        }
        let hole_r = holes.pin_r + cyc.e + gap;
        let play = hole_r - out.pin_r - cyc.e;
        if play < 0.0 {
            notes.push(format!(
                "ERROR output pins of radius {} do not fit holes of radius {} at e = {}: hole = pin + e + gap",
                fmt(out.pin_r),
                fmt(hole_r),
                fmt(cyc.e)
            ));
        }
        if (d - cyc.e).abs() > tol {
            notes.push(format!(
                "ERROR the output axis is {} from the disc centre, not e = {}: put the output on the input's axis",
                fmt(d),
                fmt(cyc.e)
            ));
        }
        notes.push(format!(
            "{} pins in holes: the output turns with the disc (hole r {} = pin {} + e {} + gap {}, play {} mm)",
            out.n,
            fmt(hole_r),
            fmt(out.pin_r),
            fmt(cyc.e),
            fmt(gap),
            fmt(play * mm)
        ));
        let k = cyc.e.max(1e-12);
        (co, k, k)
    } else {
        return Err(format!(
            "line {line}: cycloid_pair: '{oname}' must come from cycloid_ring() (the pin housing) or cycloid_output() (the output pins)"
        ));
    };
    Ok(Coupling {
        name: c.name.clone(),
        kind: c.kind.clone(),
        model: CouplingModel::Rolling {
            a: disc_body,
            b: other,
            ca: cd,
            cb: co,
            n,
            ra,
            rb,
            s: -1.0,
        },
        a_body,
        b_body,
        gears: None,
        belt_radii: None,
        notes,
        line,
    })
}

/// Ratio column of the report for a cycloid coupling.
pub fn ratio_label(model: &CouplingModel) -> String {
    match model {
        CouplingModel::Rolling { ra, rb, .. } if (ra - rb).abs() > 1e-9 * rb.abs() => {
            let lobes = (ra / (rb - ra)).round();
            format!("{lobes}:1 reduction, reversed")
        }
        _ => "1 : 1 (the output follows the disc)".into(),
    }
}

/// A disc rolling in a ring: coupling index, disc centre, ring centre, axis.
type DiscInRing = (usize, Vec3, Vec3, Vec3);

/// Disc balance: notes for each disc rolling in a ring, by coupling index.
pub(crate) fn balance_notes(m: &Mechanism) -> Vec<(usize, String)> {
    let mut rings: Vec<(usize, Vec<DiscInRing>)> = Vec::new();
    for (i, c) in m.couplings.iter().enumerate() {
        if !matches!(c.kind, crate::decl::CouplingKind::Cycloid) {
            continue;
        }
        if let CouplingModel::Rolling {
            b,
            ca,
            cb,
            n,
            ra,
            rb,
            ..
        } = &c.model
        {
            if (ra - rb).abs() > 1e-9 * rb.abs() {
                match rings.iter_mut().find(|r| r.0 == *b) {
                    Some(r) => r.1.push((i, *ca, *cb, *n)),
                    None => rings.push((*b, vec![(i, *ca, *cb, *n)])),
                }
            }
        }
    }
    let mut out = Vec::new();
    for (_, discs) in rings {
        let (i0, ca0, cb0, n) = discs[0];
        match discs.len() {
            1 => out.push((
                i0,
                "one disc: it shakes the housing once per input turn; add a second at 180° (cycloid_disc(..., phase=180) on an eccentric at -e) to balance it".to_string(),
            )),
            2 => {
                let (i1, ca1, _, _) = discs[1];
                let ang = crate::rigid::signed_angle(sub(ca0, cb0), sub(ca1, cb0), n)
                    .abs()
                    .to_degrees();
                let text = if (ang - 180.0).abs() < 1.0 {
                    "two discs at 180°: balanced".to_string()
                } else {
                    format!(
                        "two discs only {}° apart: put the eccentrics 180° apart to balance them",
                        fmt(ang)
                    )
                };
                out.push((i0, text.clone()));
                out.push((i1, text));
            }
            k => out.push((i0, format!("{k} discs in one ring"))),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c() -> Cycloid {
        Cycloid {
            pins: 12,
            r: 28.0,
            pin_r: 3.0,
            e: 1.5,
        }
    }

    #[test]
    fn tightest_convex_curvature() {
        let k = c();
        let (r, n, e) = (k.r, k.pins as f64, k.e);
        // At the lobe tip rho = (R + Ne)^2 / (R + N^2 e); the tightest convex bend sits on the
        // flank just off the tip (7.8857 by a 200 000-point scan).
        let tip = (r + n * e).powi(2) / (r + n * n * e);
        let rho = k.min_convex_rho();
        assert!(rho < tip, "{rho} vs tip {tip}");
        assert!((rho - 7.8857).abs() < 2e-3, "{rho}");
    }

    #[test]
    fn looping_and_cusping_discs_are_refused() {
        let mut k = c();
        k.e = 2.5;
        assert!(k.check(0.2).unwrap_err().contains("below 1"));
        let mut k = c();
        k.pin_r = 9.0;
        assert!(k.check(0.2).is_err());
        assert!(c().profile(0.2, 0.0).is_ok());
    }
}
