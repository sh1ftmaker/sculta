//! Shafts, shaft couplers (split clamp and Oldham) and crank handles.
//!
//! Every part is modelled along +Z from z = 0 in the orientation it prints in, except where the
//! spec says to flip it (the second Oldham hub, the crank knob). Horizontal screw holes are 45°
//! teardrops pointing up; nut pockets have a flat roof (a short bridge).

use super::motors::{bore_section, shaft_section};
use super::tables::m3;
use super::util::{chamfered_hole, hexagon, hole_outline, prism, scaled, vitamin};
use crate::rigid::v;
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_extrude_2d, make_loft_ext};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Shaft profile kinds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Flats {
    Round,
    One,
    Two,
    Hex,
}

/// A shaft along +Z from 0 to `length`, with 45° end chamfers.
pub fn shaft(
    d: f64,
    length: f64,
    flats: Flats,
    flat: f64,
    chamfer: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(d > 0.0 && length > 2.0 * chamfer) {
        return Err(format!(
            "shaft needs d > 0 and length > 2 * chamfer (got d {d}, length {length})"
        ));
    }
    let sec = match flats {
        Flats::Round => hole_outline(0.5 * d, None, 64),
        Flats::One => shaft_section(d, flat, false),
        Flats::Two => shaft_section(d, flat, true),
        Flats::Hex => hexagon(d),
    };
    let rr = 0.5 * d;
    let k = |c: f64| scaled(&sec, (rr - c) / rr);
    let secs = if chamfer > 0.0 {
        vec![
            (0.0, k(chamfer)),
            (chamfer, sec.clone()),
            (length - chamfer, sec.clone()),
            (length, k(chamfer)),
        ]
    } else {
        vec![(0.0, sec.clone()), (length, sec)]
    };
    make_loft_ext(&secs, 0, 0.0, false, op_id)
}

/// Settings shared by the coupler kinds.
#[derive(Debug, Clone)]
pub struct CouplerSpec {
    pub d1: f64,
    pub d2: f64,
    /// Across-flat sizes (equal to d for a round bore).
    pub flat1: f64,
    pub flat2: f64,
    pub od: f64,
    pub length: f64,
    /// Diametral bore allowance over the shaft.
    pub allowance: f64,
    /// Sliding clearance (Oldham tongues and faces).
    pub gap: f64,
    pub s: f64,
}

/// A slab |y| <= w/2 cut to a disc of radius r (an Oldham tongue along X).
fn slab(r: f64, w: f64) -> Vec<(f64, f64)> {
    let a = (0.5 * w / r).clamp(-1.0, 1.0).asin();
    let mut pts = Vec::new();
    let n = 10;
    for (a0, a1) in [(-a, a), (PI - a, PI + a)] {
        for i in 0..=n {
            let t = a0 + (a1 - a0) * i as f64 / n as f64;
            pts.push((r * t.cos(), r * t.sin()));
        }
    }
    pts
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<(f64, f64)> {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

/// Bore cutter along Z from `z0` up to `z1` (blind with a 45° drill point when `point`), with a
/// lead-in chamfer at z0.
#[expect(
    clippy::too_many_arguments,
    reason = "a bore's size, flat and ends are independent"
)]
fn bore(
    d: f64,
    flat: f64,
    allowance: f64,
    z0: f64,
    z1: f64,
    point: bool,
    s: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let sec = bore_section(d, flat, false, allowance, None);
    let r = 0.5 * (d + allowance);
    let c = 0.4 * s;
    let lip = 1.0 * s;
    let k = |rr: f64| scaled(&sec, rr / r);
    let mut secs = vec![(z0 - lip, k(r + c + lip)), (z0 + c, sec.clone())];
    if point {
        secs.push((z1, sec.clone()));
        secs.push((z1 + 0.9 * r, k(0.1 * r)));
    } else {
        secs.push((z1 + lip, sec.clone()));
    }
    make_loft_ext(&secs, 0, 0.0, false, op_id)
}

/// A radial set-screw hole (M3 self-tap) along `dir` (horizontal) at height `z`, from inside
/// the bore to past the outer surface, with its teardrop tip toward `up` (+1 or -1 in Z).
fn set_screw(
    dir: Vec3,
    z: f64,
    r_in: f64,
    r_out: f64,
    up: f64,
    s: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    let w = dir.normalized();
    let vz = v(0.0, 0.0, up);
    let u = vz.cross(w);
    let prof = hole_outline(0.5 * m3::SELF_TAP * s, Some((0.0, 1.0)), 24);
    prism(
        &prof,
        r_in * 0.5,
        r_out + 1.0 * s,
        u,
        vz,
        v(0.0, 0.0, z),
        op_id,
    )
}

/// The rigid split-clamp coupler: bore d1 in the lower half, d2 in the upper half, a slit along
/// +Y and one M3 clamp screw per half across the slit (clearance + head pocket on -X, self-tap
/// on +X). Prints standing on its end.
pub fn clamp_coupler(p: &CouplerSpec, op_id: u32) -> Result<(PolyMesh, Vec<String>), String> {
    let s = p.s;
    let (ro, l) = (0.5 * p.od, p.length);
    let rb = 0.5 * (p.d1.max(p.d2) + p.allowance);
    let ys = 0.5 * (rb + ro);
    let jaw = (ro * ro - ys * ys).max(0.0).sqrt();
    if ro - rb < 4.5 * s || jaw < 0.5 * s + 4.0 * s {
        return Err(format!(
            "od {:.3} leaves too little wall around a {:.3} bore for the M3 clamp screws; use od >= {:.3}",
            p.od,
            2.0 * rb,
            2.0 * rb + 12.0 * s
        ));
    }
    let mut body = make_extrude_2d(&hole_outline(ro, None, 96), 0.0, l, op_id)?;
    let half = 0.5 * l;
    let (r1, r2) = (0.5 * (p.d1 + p.allowance), 0.5 * (p.d2 + p.allowance));
    // Lower bore ends in a cone into the upper one when it is the wider of the two.
    let lower = bore(
        p.d1,
        p.flat1,
        p.allowance,
        0.0,
        half,
        r1 > r2 + 1e-9,
        s,
        op_id,
    )?;
    body = boolean_op(&body, &lower, BoolOp::Difference, None, op_id)?;
    let upper = {
        let sec = bore_section(p.d2, p.flat2, false, p.allowance, None);
        let c = 0.4 * s;
        let lip = 1.0 * s;
        let k = |rr: f64| scaled(&sec, rr / r2);
        let z0 = if r1 > r2 + 1e-9 { half } else { half - 0.3 * s };
        make_loft_ext(
            &[
                (z0, sec.clone()),
                (l - c, sec.clone()),
                (l + lip, k(r2 + c + lip)),
            ],
            0,
            0.0,
            false,
            op_id,
        )?
    };
    body = boolean_op(&body, &upper, BoolOp::Difference, None, op_id)?;
    // Slit along +Y through the wall.
    let slit = make_extrude_2d(
        &rect(-0.5 * s, 0.0, 0.5 * s, ro + 1.0 * s),
        -s,
        l + 1.0 * s,
        op_id,
    )?;
    body = boolean_op(&body, &slit, BoolOp::Difference, None, op_id)?;
    // Clamp screws along X at y = ys, one per half.
    let up = Some((0.0, 1.0));
    let xa = v(1.0, 0.0, 0.0);
    for z in [0.25 * l, 0.75 * l] {
        let at = v(0.0, ys, z);
        let clear = hole_outline(0.5 * m3::CLEARANCE * s, up, 24);
        let tap = hole_outline(0.5 * m3::SELF_TAP * s, up, 24);
        let head = hole_outline(0.5 * (m3::HEAD + 0.5) * s, up, 32);
        // Profiles are in (y, z) about `at`; extrusion runs along +X.
        let uy = v(0.0, 1.0, 0.0);
        let uz = v(0.0, 0.0, 1.0);
        let _ = xa;
        let c1 = prism(&clear, -ro - 1.0 * s, 0.0, uy, uz, at, op_id)?;
        let c2 = prism(&tap, 0.0, ro + 1.0 * s, uy, uz, at, op_id)?;
        let c3 = prism(&head, -ro - 1.0 * s, -0.5 * s - 3.0 * s, uy, uz, at, op_id)?;
        for c in [c1, c2, c3] {
            body = boolean_op(&body, &c, BoolOp::Difference, None, op_id)?;
        }
    }
    // Under the head (at x = -3.5 mm) through the slit, then at least 3 mm into the tapped jaw,
    // ending inside the part.
    let len = super::motors::screw_length(3.5 + 0.5 + 3.0, 3.5 + jaw / s - 0.5)
        .map(|l| format!("M3 x {l}"))
        .unwrap_or_else(|| {
            format!(
                "M3 up to {} mm long",
                ((3.5 + jaw / s - 0.5) * 2.0).floor() / 2.0
            )
        });
    let notes = vec![format!("clamp coupler: 2 x {len} socket head screws")];
    Ok((body, notes))
}

/// Oldham coupler sizes derived from the spec.
pub struct Oldham {
    pub la: f64,
    pub lb: f64,
    pub tk: f64,
    pub wt: f64,
    pub web: f64,
}

impl Oldham {
    pub fn new(p: &CouplerSpec) -> Self {
        let s = p.s;
        let tk = (3.0 * s).max(0.15 * p.od);
        let wt = (4.0 * s).max(0.3 * p.od);
        let la = (10.0 * s).max(1.5 * p.d1 + 4.0 * s);
        let lb = (10.0 * s).max(1.5 * p.d2 + 4.0 * s);
        Self {
            la,
            lb,
            tk,
            wt,
            web: 2.0 * s,
        }
    }

    pub fn disc_thickness(&self) -> f64 {
        2.0 * self.tk + self.web
    }

    /// z of the second hub's face (its tongue hangs below it).
    pub fn hub_b_face(&self, gap: f64) -> f64 {
        self.la + gap + self.disc_thickness() + gap
    }
}

/// One part of an Oldham coupling, modelled assembled: hub "a" (bore d1, tongue along X on its
/// top face), the "disc" (a groove along X underneath, one along Y on top) and hub "b" (bore d2
/// from the top, tongue along Y underneath). Print hub a and the disc as modelled; flip hub b.
pub fn oldham(p: &CouplerSpec, part: &str, op_id: u32) -> Result<(PolyMesh, Vec<String>), String> {
    let s = p.s;
    let o = Oldham::new(p);
    let ro = 0.5 * p.od;
    let g = p.gap;
    let rb = 0.5 * (p.d1.max(p.d2) + p.allowance);
    if ro - rb < 3.0 * s {
        return Err(format!(
            "od {:.3} leaves under 3 mm of wall around the bores; use od >= {:.3}",
            p.od,
            2.0 * rb + 6.0 * s
        ));
    }
    if o.wt + 2.0 * g > 10.0 * s {
        return Err("the disc grooves would bridge more than 10 mm; use a smaller od".into());
    }
    let mut notes = Vec::new();
    let mesh = match part {
        "a" | "hub_a" | "1" => {
            let mut hub = make_extrude_2d(&hole_outline(ro, None, 96), 0.0, o.la, op_id)?;
            let tongue = make_extrude_2d(&slab(ro, o.wt), o.la - 0.5 * s, o.la + o.tk, op_id)?;
            hub = boolean_op(&hub, &tongue, BoolOp::Union, None, op_id)?;
            let b = bore(
                p.d1,
                p.flat1,
                p.allowance,
                0.0,
                o.la - 2.0 * s,
                true,
                s,
                op_id,
            )?;
            hub = boolean_op(&hub, &b, BoolOp::Difference, None, op_id)?;
            let ss = set_screw(
                v(1.0, 0.0, 0.0),
                0.5 * (o.la - 2.0 * s),
                0.5 * (p.d1 + p.allowance),
                ro,
                1.0,
                s,
                op_id,
            )?;
            hub = boolean_op(&hub, &ss, BoolOp::Difference, None, op_id)?;
            notes.push("Oldham hub a: M3 grub screw onto the shaft flat (self-tapped hole)".into());
            hub
        }
        "disc" | "middle" | "2" => {
            let z0 = o.la + g;
            let t = o.disc_thickness();
            let mut disc = make_extrude_2d(&hole_outline(ro, None, 96), z0, z0 + t, op_id)?;
            let w = 0.5 * o.wt + g;
            let lower = make_extrude_2d(
                &rect(-ro - 1.0 * s, -w, ro + 1.0 * s, w),
                z0 - 1.0 * s,
                z0 + o.tk,
                op_id,
            )?;
            let upper = make_extrude_2d(
                &rect(-w, -ro - 1.0 * s, w, ro + 1.0 * s),
                z0 + t - o.tk,
                z0 + t + 1.0 * s,
                op_id,
            )?;
            disc = boolean_op(&disc, &lower, BoolOp::Difference, None, op_id)?;
            disc = boolean_op(&disc, &upper, BoolOp::Difference, None, op_id)?;
            disc
        }
        "b" | "hub_b" | "3" => {
            let zf = o.hub_b_face(g);
            let mut hub = make_extrude_2d(&hole_outline(ro, None, 96), zf, zf + o.lb, op_id)?;
            let tongue = make_extrude_2d(
                &slab(ro, o.wt)
                    .into_iter()
                    .map(|(x, y)| (-y, x))
                    .collect::<Vec<_>>(),
                zf - o.tk,
                zf + 0.5 * s,
                op_id,
            )?;
            hub = boolean_op(&hub, &tongue, BoolOp::Union, None, op_id)?;
            // Bore from the top: build it upward from z = 0, then flip it into place.
            let mut b = bore(
                p.d2,
                p.flat2,
                p.allowance,
                0.0,
                o.lb - 2.0 * s,
                true,
                s,
                op_id,
            )?;
            b.rotate_deg(180.0, 0.0, 0.0);
            b.translate(Vec3::new(0.0, 0.0, zf + o.lb));
            hub = boolean_op(&hub, &b, BoolOp::Difference, None, op_id)?;
            let zs = zf + o.lb - 0.5 * (o.lb - 2.0 * s);
            let ss = set_screw(
                v(1.0, 0.0, 0.0),
                zs,
                0.5 * (p.d2 + p.allowance),
                ro,
                -1.0,
                s,
                op_id,
            )?;
            hub = boolean_op(&hub, &ss, BoolOp::Difference, None, op_id)?;
            notes.push(
                "Oldham hub b: print it flipped (tongue up); M3 grub screw onto the shaft flat"
                    .into(),
            );
            hub
        }
        other => {
            return Err(format!(
                "part must be \"a\", \"disc\" or \"b\" for an Oldham coupler (got \"{other}\")"
            ))
        }
    };
    Ok((mesh, notes))
}

/// Outline of the hull of a circle of radius `r1` at the origin and one of radius `r2` at (l, 0).
fn two_circle_hull(r1: f64, r2: f64, l: f64) -> Vec<(f64, f64)> {
    // Tangent angle: the common outer tangents touch both circles at polar angle ±phi.
    let phi = ((r1 - r2) / l).clamp(-1.0, 1.0).acos();
    let n = 32;
    let mut pts = Vec::new();
    // Around the far circle from -phi to +phi (through 0), then the near one from +phi to 2pi - phi.
    for i in 0..=n {
        let a = -phi + 2.0 * phi * i as f64 / n as f64;
        pts.push((l + r2 * a.cos(), r2 * a.sin()));
    }
    for i in 0..=n {
        let a = phi + (2.0 * PI - 2.0 * phi) * i as f64 / n as f64;
        pts.push((r1 * a.cos(), r1 * a.sin()));
    }
    pts
}

#[derive(Debug, Clone)]
pub struct CrankSpec {
    pub r: f64,
    pub bore: f64,
    pub flat: f64,
    pub allowance: f64,
    pub t: f64,
    pub hub_d: f64,
    pub hub_h: f64,
    pub knob_d: f64,
    pub knob_h: f64,
    pub gap: f64,
    pub s: f64,
}

/// A crank: "arm" lies flat (z = 0..t) from the hub at the origin to the knob screw at (r, 0),
/// with the hub boss rising on +Z; "knob" is a sleeve that spins on an M3 screw, modelled on the
/// other side of the arm (print it standing on its flat end).
pub fn crank(p: &CrankSpec, part: &str, op_id: u32) -> Result<(PolyMesh, Vec<String>), String> {
    let s = p.s;
    let rk = 0.5 * (m3::CLEARANCE * s) + 3.0 * s;
    match part {
        "arm" => {
            let rh = 0.5 * p.hub_d;
            if rh - 0.5 * (p.bore + p.allowance) < 2.0 * s {
                return Err(format!(
                    "hub_d {:.3} leaves under 2 mm of wall around the bore",
                    p.hub_d
                ));
            }
            if p.r < rh + rk + 2.0 * s {
                return Err(format!("r must be at least {:.3}", rh + rk + 2.0 * s));
            }
            let outline = two_circle_hull(rh, rk, p.r);
            let mut arm = make_extrude_2d(&outline, 0.0, p.t, op_id)?;
            let boss =
                make_extrude_2d(&hole_outline(rh, None, 64), 0.5 * p.t, p.t + p.hub_h, op_id)?;
            arm = boolean_op(&arm, &boss, BoolOp::Union, None, op_id)?;
            let b = bore(
                p.bore,
                p.flat,
                p.allowance,
                0.0,
                p.t + p.hub_h,
                false,
                s,
                op_id,
            )?;
            arm = boolean_op(&arm, &b, BoolOp::Difference, None, op_id)?;
            if p.hub_h >= 5.0 * s {
                let ss = set_screw(
                    v(-1.0, 0.0, 0.0),
                    p.t + 0.5 * p.hub_h,
                    0.5 * (p.bore + p.allowance),
                    rh,
                    1.0,
                    s,
                    op_id,
                )?;
                arm = boolean_op(&arm, &ss, BoolOp::Difference, None, op_id)?;
            }
            let hole = chamfered_hole(
                &hole_outline(0.5 * m3::SELF_TAP * s, None, 24),
                0.5 * m3::SELF_TAP * s,
                0.0,
                p.t,
                0.0,
                0.0,
                1.0 * s,
                op_id,
            )?;
            let mut hole = hole;
            hole.translate(Vec3::new(p.r, 0.0, 0.0));
            arm = boolean_op(&arm, &hole, BoolOp::Difference, None, op_id)?;
            Ok((
                arm,
                vec![format!(
                    "crank: M3 x {} mm screw through the knob into the arm; M3 grub screw in the hub",
                    ((p.knob_h + p.t) / s).round()
                )],
            ))
        }
        "knob" => {
            let rk_out = 0.5 * p.knob_d;
            if rk_out < 0.5 * (m3::HEAD + 0.5) * s + 1.2 * s {
                return Err("knob_d must leave 1.2 mm of wall around the screw head".into());
            }
            let z1 = -p.gap;
            let z0 = z1 - p.knob_h;
            let c = (1.0 * s).min(0.2 * p.knob_h);
            let ring = hole_outline(rk_out, None, 64);
            let k = |rr: f64| scaled(&ring, rr / rk_out);
            let body = make_loft_ext(
                &[
                    (z0, k(rk_out - c)),
                    (z0 + c, ring.clone()),
                    (z1, ring.clone()),
                ],
                0,
                0.0,
                false,
                op_id,
            )?;
            let bore = make_extrude_2d(
                &hole_outline(0.5 * (m3::CLEARANCE + 0.2) * s, None, 24),
                z0 - 1.0 * s,
                z1 + 1.0 * s,
                op_id,
            )?;
            let mut knob = boolean_op(&body, &bore, BoolOp::Difference, None, op_id)?;
            let head = make_extrude_2d(
                &hole_outline(0.5 * (m3::HEAD + 0.5) * s, None, 32),
                z0 - 1.0 * s,
                z0 + 3.5 * s,
                op_id,
            )?;
            knob = boolean_op(&knob, &head, BoolOp::Difference, None, op_id)?;
            knob.translate(Vec3::new(p.r, 0.0, 0.0));
            Ok((knob, vec![]))
        }
        other => Err(format!(
            "part must be \"arm\" or \"knob\" (got \"{other}\")"
        )),
    }
}

/// Tag a shaft as bought hardware with a readable description.
pub fn mark_bought(mesh: &mut PolyMesh, d_mm: f64, len_mm: f64, flats: Flats) {
    let kind = match flats {
        Flats::Round => "round",
        Flats::One => "D",
        Flats::Two => "double-D",
        Flats::Hex => "hex",
    };
    vitamin(
        mesh,
        &format!("Ø{} mm {kind} shaft x {} mm", trim(d_mm), trim(len_mm)),
    );
}

fn trim(x: f64) -> String {
    let s = format!("{x:.1}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
