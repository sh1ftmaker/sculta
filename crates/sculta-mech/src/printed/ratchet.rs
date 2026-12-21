//! Ratchet wheels and print-in-place pawls.
//!
//! The wheel sits on the bed (z = 0 to h) with its axis on Z and turns freely counter-clockwise
//! (seen from above) past its pawls; turning it clockwise drives a tooth face into a pawl tip.
//! Each tooth, going counter-clockwise: a locking face from the root circle up to the tip
//! circle (radial, or leaning over the gap by `face` degrees), a tip land, a ramp down to the
//! root and a short root flat in front of the next face.
//!
//! A pawl is built in place around a placed wheel: its tip sits in a tooth gap with the print
//! gap all round, and a flexure web at its pivot (unioned into the carrier for printing) is the
//! spring that drops it back into each gap.

use super::geom2::{
    arc, ccw, circle, clip, encode, grow_convex, hull, line_hit, locate, p_add, p_cross, p_dot,
    p_len, p_mul, p_perp, p_rot, p_sub, p_unit, polar, tidy, Info, P2,
};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::primitives::{make_extrude_2d, make_revolve};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

pub const REF: &str = "mech:ratchet_ref";

/// Wheel sizes (model units, angles in radians).
#[derive(Debug, Clone)]
pub struct Wheel {
    pub z: usize,
    pub r: f64,
    pub rr: f64,
    pub h: f64,
    /// Tip land (length along the tip circle) and root flat (along the root circle).
    pub land: f64,
    pub root: f64,
    /// Lean of the locking face over the gap (0 = radial).
    pub face: f64,
    pub chamfer: f64,
}

impl Wheel {
    pub fn pitch(&self) -> f64 {
        2.0 * PI / self.z as f64
    }

    /// Face of tooth 0: root point, tip point, and the face's outward normal (into the gap).
    pub fn face0(&self) -> (P2, P2, P2) {
        let r0 = (self.rr, 0.0);
        // Along e_r turned toward the clockwise side (over the gap) by `face`.
        let d = (self.face.cos(), -self.face.sin());
        let b = p_dot(r0, d);
        let s = -b + (b * b + self.r * self.r - self.rr * self.rr).sqrt();
        let tip = p_add(r0, p_mul(d, s));
        (r0, tip, (-self.face.sin(), -self.face.cos()))
    }

    pub fn check(&self, mm: f64) -> Result<(), String> {
        if !(3..=400).contains(&self.z) {
            return Err(format!("teeth must be in 3..=400 (got {})", self.z));
        }
        if !(self.r > 0.0 && self.h > 0.0 && self.rr > 0.0 && self.rr < self.r) {
            return Err(format!(
                "need r > depth > 0 and h > 0 (got r {}, depth {}, h {})",
                self.r,
                self.r - self.rr,
                self.h
            ));
        }
        if !(0.0..=40f64.to_radians()).contains(&self.face) {
            return Err("face must be 0..40 degrees of undercut".into());
        }
        let (_, tip, _) = self.face0();
        let tip_a = tip.1.atan2(tip.0);
        let ramp = self.pitch() + tip_a - self.land / self.r - self.root / self.rr;
        if ramp < 0.25 * self.pitch() {
            return Err(format!(
                "{} teeth are too fine for a {} deep tooth on r {}: use fewer teeth, a larger r or a shallower depth",
                self.z,
                fmt(self.r - self.rr),
                fmt(self.r)
            ));
        }
        if self.chamfer < 0.0 || self.chamfer >= (self.r - self.rr) || 2.0 * self.chamfer >= self.h
        {
            return Err(format!(
                "chamfer must be under the tooth depth {} and half the height",
                fmt(self.r - self.rr)
            ));
        }
        if (self.r - self.rr) * mm < 0.8 {
            return Err(format!(
                "teeth {} mm deep are too shallow to print and to hold (use depth >= 0.8 mm)",
                fmt((self.r - self.rr) * mm)
            ));
        }
        Ok(())
    }

    /// Closed counter-clockwise outline, tooth 0's face on angle 0.
    pub fn profile(&self) -> Vec<P2> {
        let p = self.pitch();
        let (_, tip, _) = self.face0();
        let tip_a = tip.1.atan2(tip.0);
        let la = self.land / self.r;
        let ra = self.root / self.rr;
        let mut out = Vec::new();
        for k in 0..self.z {
            let a = p * k as f64;
            out.push(polar(self.rr, a));
            out.push(polar(self.r, a + tip_a));
            for q in arc((0.0, 0.0), self.r, a + tip_a, a + tip_a + la, 0.08)
                .into_iter()
                .skip(1)
            {
                out.push(q);
            }
            for q in arc((0.0, 0.0), self.rr, a + p - ra, a + p, 0.08)
                .into_iter()
                .take_while(|_| true)
            {
                out.push(q);
            }
            out.pop();
        }
        tidy(out, 1e-9 * self.r)
    }

    pub fn tag(&self) -> String {
        let (a, b, n) = self.face0();
        encode(
            "ratchet",
            &[
                ("z", self.z as f64),
                ("r", self.r),
                ("rr", self.rr),
                ("h", self.h),
                ("land", self.land),
                ("root", self.root),
                ("face", self.face),
                ("chamfer", self.chamfer),
                ("ax", a.0),
                ("ay", a.1),
                ("bx", b.0),
                ("by", b.1),
                ("nx", n.0),
                ("ny", n.1),
            ],
            &[],
        )
    }

    pub fn from_info(i: &Info) -> Result<Self, String> {
        Ok(Self {
            z: i.get("z")? as usize,
            r: i.get("r")?,
            rr: i.get("rr")?,
            h: i.get("h")?,
            land: i.get("land")?,
            root: i.get("root")?,
            face: i.get("face")?,
            chamfer: i.get("chamfer")?,
        })
    }
}

fn fmt(x: f64) -> String {
    super::click::fmt(x)
}

/// Tag the side faces that lie on the segment `a`–`b` with outward normal `n`.
fn tag_ref(mesh: &mut PolyMesh, a: P2, b: P2, n: P2, tag: &str) {
    let len = p_len(p_sub(b, a));
    let tol = 1e-7 * len.max(1.0);
    let d = p_unit(p_sub(b, a));
    for fi in 0..mesh.faces.len() {
        let nrm = mesh.face_normal(fi);
        if nrm.z.abs() > 1e-6 || p_dot((nrm.x, nrm.y), n) < 0.99 {
            continue;
        }
        let on = mesh.faces[fi].verts.iter().all(|&vi| {
            let p = mesh.verts[vi];
            let q = p_sub((p.x, p.y), a);
            p_cross(d, q).abs() < tol && p_dot(q, d) > -tol && p_dot(q, d) < len + tol
        });
        if on {
            mesh.faces[fi].add_tag(tag);
        }
    }
}

/// The 45° double-cone envelope a chamfered wheel turns in, grown by `gap` (a seat to cut from
/// a housing so the wheel is held captive: it prints in place and cannot fall out).
pub fn seat(w: &Wheel, gap: f64, op_id: u32) -> Result<PolyMesh, String> {
    let (c, g, h, r) = (w.chamfer, gap, w.h, w.r);
    if c <= 0.0 {
        let prof = [
            (0.0, -h),
            (r + g, -h),
            (r + g, 2.0 * h),
            (0.0, 2.0 * h),
        ];
        return make_revolve(&circumscribe(&prof), SEGS, op_id);
    }
    let rho0 = r - c + g * 2f64.sqrt();
    let k = (0.5 * h).min(rho0 - 1e-3 * r);
    let s = (2f64.sqrt() - 1.0) * g;
    let prof = [
        (0.0, -k),
        (rho0 - k, -k),
        (r + g, c - s),
        (r + g, h - c + s),
        (rho0 - k, h + k),
        (0.0, h + k),
    ];
    make_revolve(&circumscribe(&prof), SEGS, op_id)
}

const SEGS: usize = 128;

/// Push a revolve profile out so its flat facets clear the true surface (they never come
/// closer than the print gap).
fn circumscribe(prof: &[P2]) -> Vec<P2> {
    let k = 1.0 / (PI / SEGS as f64).cos();
    prof.iter().map(|&(r, z)| (r * k, z)).collect()
}

/// The wheel on the bed, tooth 0's locking face on +X. `bore` is a radius; `hex` an across-flats
/// socket (both 0 for none).
pub fn wheel(w: &Wheel, bore: f64, hex: f64, op_id: u32) -> Result<PolyMesh, String> {
    let prof = w.profile();
    let mut holes = Vec::new();
    if hex > 0.0 {
        let rc = 0.5 * hex / (PI / 6.0).cos();
        holes.push(
            (0..6)
                .map(|i| polar(rc, PI / 6.0 + i as f64 * PI / 3.0))
                .collect::<Vec<_>>(),
        );
    } else if bore > 0.0 {
        holes.push(circle((0.0, 0.0), bore, 64));
    }
    let hole_r = if hex > 0.0 {
        0.5 * hex / (PI / 6.0).cos()
    } else {
        bore
    };
    if hole_r > 0.0 && hole_r > w.rr - 0.5 * (w.r - w.rr) - 1e-9 {
        return Err(format!(
            "the {} hole leaves no wall under the teeth (root radius {})",
            if hex > 0.0 { "hex" } else { "bore" },
            fmt(w.rr)
        ));
    }
    let mut m = if holes.is_empty() {
        make_extrude_2d(&prof, 0.0, w.h, op_id)?
    } else {
        make_extrude_2d_with_holes(&prof, &holes, 0.0, w.h, op_id)?
    };
    if w.chamfer > 0.0 {
        let (c, h, r) = (w.chamfer, w.h, w.r);
        let k = 0.5 * h;
        let d = 0.5 * (w.r - w.rr).min(c) + 1e-3 * r;
        let prof = [
            (0.0, -k),
            (r - c - k, -k),
            (r + d, c + d),
            (r + d, h - c - d),
            (r - c - k, h + k),
            (0.0, h + k),
        ];
        if r - c - k <= hole_r {
            return Err(
                "the chamfer reaches the bore: make the wheel taller or the chamfer smaller".into(),
            );
        }
        let env = make_revolve(&prof, SEGS, op_id)?;
        m = boolean_op(&m, &env, BoolOp::Intersect, None, op_id)?;
    }
    let (a, b, n) = w.face0();
    tag_ref(&mut m, a, b, n, REF);
    m.tag_all_faces(&w.tag());
    Ok(m)
}

/// Pawl settings (model units, angles in radians).
#[derive(Debug, Clone)]
pub struct PawlSpec {
    /// Wanted position around the wheel (world angle); the pawl goes to the nearest tooth gap.
    pub angle: f64,
    /// Distance from the locking face to the pivot, along the tangent.
    pub arm: f64,
    /// How far the pivot sits outside the tangent through the contact (keeps the pawl pulled in).
    pub rise: f64,
    pub gap: f64,
    /// Flexure web length and thickness.
    pub l: f64,
    pub t: f64,
    /// Pawl body width.
    pub width: f64,
    /// Fraction of a pitch this pawl is set behind the tooth grid (0 = sits in a gap).
    pub stagger: f64,
    pub material: String,
}

/// A pawl laid out around a placed wheel (world XY), with what its checks need.
#[derive(Debug, Clone)]
pub struct Pawl {
    pub outline: Vec<P2>,
    pub pocket: Vec<P2>,
    pub pivot: P2,
    /// Along the web, from the carrier toward the pawl.
    pub dir: P2,
    pub contact: P2,
    /// Normal of the locking face at the contact, out of the tooth.
    pub normal: P2,
    pub centre: P2,
    pub z0: f64,
    pub h: f64,
    /// Depth of tooth face the tip covers, and the tip's width where it leaves the gap.
    pub engage: f64,
    pub tip_w: f64,
    pub phase: f64,
}

/// Lay out a pawl for wheel `w` placed with local origin `c`, turn `th` and bed height `z0`.
pub fn layout(w: &Wheel, c: P2, th: f64, z0: f64, s: &PawlSpec) -> Result<Pawl, String> {
    let p = w.pitch();
    let (r, rr, g) = (w.r, w.rr, s.gap);
    let (f_root, f_tip, f_n) = w.face0();
    if !(0.0..1.0).contains(&s.stagger) {
        return Err(format!(
            "stagger must be in 0..1 of a pitch (got {})",
            s.stagger
        ));
    }
    if s.l <= 0.0 || s.t <= 0.0 || s.width <= s.t || s.arm <= 0.0 || g <= 0.0 {
        return Err("pawl needs arm, l, t, gap > 0 and width > t".into());
    }
    // Work with the gap in front of tooth 0's face (local frame), then turn into place.
    let d_face = p_unit(p_sub(f_tip, f_root));
    let front = p_add(f_root, p_mul(f_n, g));
    // Tooth -1's land end and root flat start, around the gap in front of face 0.
    let tip_a = f_tip.1.atan2(f_tip.0);
    let land_end = polar(r, -p + tip_a + w.land / r);
    let root_start = polar(rr, -w.root / rr);
    // Ramp from the land end down to the root, its offset line by `g` outward.
    let ramp_d = p_unit(p_sub(root_start, land_end));
    let ramp_n = (ramp_d.1, -ramp_d.0);
    let ramp_o = p_add(land_end, p_mul(ramp_n, g));
    let bottom_x = rr + g;
    let f_bot = line_hit(front, d_face, (bottom_x, 0.0), (0.0, 1.0))
        .ok_or("the locking face is parallel to the root")?;
    let mut b_bot = line_hit(ramp_o, ramp_d, (bottom_x, 0.0), (0.0, 1.0))
        .ok_or("the ramp is parallel to the root")?;
    if b_bot.1 > f_bot.1 - 1e-6 * r {
        // The ramp offset already passes in front of the tip: a pointed tip.
        b_bot = f_bot;
    }
    // Where the ramp offset meets the circle r + g.
    let rg = r + g;
    let hit_circle = |o: P2, d: P2, rad: f64| -> Option<P2> {
        let b = p_dot(o, d);
        let cc = p_dot(o, o) - rad * rad;
        let disc = b * b - cc;
        (disc >= 0.0).then(|| p_add(o, p_mul(d, -b + disc.sqrt())))
    };
    let x_pt =
        hit_circle(b_bot, p_mul(ramp_d, -1.0), rg).ok_or("the pawl cannot follow the ramp")?;
    // Contact: middle of the engaged part of the face.
    let along = |q: P2| p_dot(p_sub(q, f_root), d_face);
    let lo = along(f_bot).max(0.0);
    let hi = along(f_tip);
    let contact = p_add(f_root, p_mul(d_face, 0.5 * (lo + hi)));
    let normal = f_n;
    // Pivot: `arm` along the face normal from the contact, then out by `rise`.
    let pivot = p_add(
        contact,
        p_add(
            p_mul(normal, s.arm),
            p_mul((normal.1, -normal.0), -s.arm * s.rise.tan()),
        ),
    );
    // `(normal.1, -normal.0)` points toward the wheel centre side; outward is the opposite.
    let tip_ref = p_add(front, p_mul(d_face, 0.5 * (lo + hi)));
    let e_w = p_unit(p_sub(tip_ref, pivot));
    let n_w = p_perp(e_w);
    let web_end = p_add(pivot, p_mul(e_w, 0.5 * s.l));
    let (near, far) = {
        let a = p_add(web_end, p_mul(n_w, 0.5 * s.width));
        let b = p_sub(web_end, p_mul(n_w, 0.5 * s.width));
        if p_len(a) < p_len(b) {
            (a, b)
        } else {
            (b, a)
        }
    };
    if p_len(near) <= rg + 0.5 * s.width {
        return Err(format!(
            "the pawl's pivot is too close to the wheel: lengthen arm= (now {}) or raise rise=",
            fmt(s.arm)
        ));
    }
    // Lower edge: around the circle r + g from x_pt to the tangent toward `near`.
    let dn = p_len(near);
    let om = near.1.atan2(near.0);
    let tan_a = om + (rg / dn).acos();
    let xa = x_pt.1.atan2(x_pt.0);
    let mut lower = vec![x_pt];
    if tan_a < xa {
        lower.extend(arc((0.0, 0.0), rg, xa, tan_a, 0.05).into_iter().skip(1));
    }
    let f_top = p_add(front, p_mul(d_face, (r + s.width - rr).max(hi + s.width)));
    let mut outline = vec![f_top, f_bot];
    if p_len(p_sub(b_bot, f_bot)) > 1e-6 * r {
        outline.push(b_bot);
    }
    outline.extend(lower);
    outline.push(near);
    outline.push(far);
    let outline = ccw(tidy(outline, 1e-6 * r));
    simple(&outline)?;
    // Shear section of the tip where it leaves the gap (at the tip circle).
    let tip_w = {
        let a = line_hit(front, d_face, (r, 0.0), (0.0, 1.0)).unwrap_or(f_tip);
        let b = line_hit(ramp_o, ramp_d, (r, 0.0), (0.0, 1.0)).unwrap_or(a);
        p_len(p_sub(b, a))
    };
    // Swept region for the pocket: from slightly in to well past the largest lift.
    let lift_max = (r - rr + 3.0 * g) / p_len(p_sub(f_bot, pivot)) + 4f64.to_radians();
    let out_sign = {
        let q = p_rot(f_bot, pivot, 0.05);
        if p_len(q) > p_len(f_bot) {
            1.0
        } else {
            -1.0
        }
    };
    let mut pts: Vec<P2> = Vec::new();
    let steps = (lift_max.to_degrees().ceil() as usize + 2).max(4);
    for i in 0..=steps {
        let ang = -2f64.to_radians() + (lift_max + 2f64.to_radians()) * i as f64 / steps as f64;
        pts.extend(outline.iter().map(|q| p_rot(*q, pivot, out_sign * ang)));
    }
    let wt = 0.5 * s.t;
    for (a, b) in [(-0.5, wt), (-0.5, -wt), (0.5, wt), (0.5, -wt)] {
        pts.push(p_add(pivot, p_add(p_mul(e_w, a * s.l), p_mul(n_w, b))));
    }
    let mut pocket = grow_convex(&hull(&pts), g);
    let anchor = p_sub(pivot, p_mul(e_w, 0.5 * s.l));
    pocket = clip(&pocket, anchor, e_w);
    // Into place: stagger behind the grid, lift clear, turn and move.
    let mut outline = outline;
    let mut pivot_l = pivot;
    let mut contact = contact;
    let mut normal = normal;
    let mut e_w = e_w;
    let mut engage = hi - lo;
    if s.stagger > 0.0 {
        let a = s.stagger * p;
        let turn = |q: P2| p_rot(q, (0.0, 0.0), a);
        outline = outline.into_iter().map(turn).collect();
        pocket = pocket.into_iter().map(turn).collect();
        pivot_l = turn(pivot_l);
        contact = turn(contact);
        normal = p_rot(normal, (0.0, 0.0), a);
        e_w = p_rot(e_w, (0.0, 0.0), a);
        // Lift it about its pivot until it clears the teeth by the gap.
        let prof = super::geom2::outline_segs(&w.profile());
        let lifted = |ang: f64| -> Vec<P2> {
            outline
                .iter()
                .map(|q| p_rot(*q, pivot_l, out_sign * ang))
                .collect()
        };
        let gap_at = |ang: f64| {
            super::geom2::soup_gap(&super::geom2::outline_segs(&lifted(ang)), &prof, 4.0 * g)
        };
        let (mut lo_a, mut hi_a) = (0.0, lift_max);
        if gap_at(hi_a) < g {
            return Err("a staggered pawl cannot lift clear of the teeth; lengthen arm=".into());
        }
        for _ in 0..50 {
            let mid = 0.5 * (lo_a + hi_a);
            if gap_at(mid) >= g {
                hi_a = mid;
            } else {
                lo_a = mid;
            }
        }
        outline = lifted(hi_a);
        // How much of the face the lifted tip still covers.
        let fb = p_rot(p_rot(f_bot, (0.0, 0.0), a), pivot_l, out_sign * hi_a);
        engage = (r - p_len(fb)).max(0.0);
    }
    let place = |q: P2| p_add(c, p_rot(q, (0.0, 0.0), th));
    let dir_w = |q: P2| p_rot(q, (0.0, 0.0), th);
    // Turn the whole layout to the tooth nearest the wanted angle.
    let face_a = th; // local angle 0 in world
    let k = ((s.angle - face_a - s.stagger * p) / p).round();
    let spin = k * p;
    let at_k = |q: P2| place(p_rot(q, (0.0, 0.0), spin));
    let dir_k = |q: P2| dir_w(p_rot(q, (0.0, 0.0), spin));
    Ok(Pawl {
        outline: outline.iter().map(|q| at_k(*q)).collect(),
        pocket: pocket.iter().map(|q| at_k(*q)).collect(),
        pivot: at_k(pivot_l),
        dir: dir_k(e_w),
        contact: at_k(contact),
        normal: dir_k(normal),
        centre: c,
        z0,
        h: w.h,
        engage,
        tip_w,
        phase: s.stagger,
    })
}

/// Reject outlines whose edges cross.
fn simple(poly: &[P2]) -> Result<(), String> {
    let n = poly.len();
    for i in 0..n {
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (a0, a1) = (poly[i], poly[(i + 1) % n]);
            let (b0, b1) = (poly[j], poly[(j + 1) % n]);
            if super::geom2::seg_seg(a0, a1, b0, b1) <= 0.0 {
                return Err(
                    "the pawl outline folds over itself: lengthen arm= or reduce width=".into(),
                );
            }
        }
    }
    Ok(())
}

/// Where a ratchet wheel part sits: its sizes, local origin, turn and bed height.
pub fn find_wheel(mesh: &PolyMesh) -> Result<(Wheel, P2, f64, f64), String> {
    let info =
        super::geom2::find_info(mesh, "ratchet").ok_or("this is not a ratchet_wheel(...) part")?;
    let w = Wheel::from_info(&info)?;
    let (a, b, n) = (info.p2("a")?, info.p2("b")?, info.p2("n")?);
    let (c, th, z0) = locate(mesh, REF, a, b, n).map_err(|e| format!("ratchet wheel: {e}"))?;
    Ok((w, c, th, z0))
}

/// The pawl solid (or its pocket, to cut from the carrier).
pub fn pawl_mesh(pw: &Pawl, spec: &PawlSpec, pocket: bool, op_id: u32) -> Result<PolyMesh, String> {
    if pocket {
        let m = make_extrude_2d(&pw.pocket, pw.z0 - 1.0 * pw.h, pw.z0 + 2.0 * pw.h, op_id)?;
        return Ok(m);
    }
    let mut m = make_extrude_2d(&pw.outline, pw.z0, pw.z0 + pw.h, op_id)?;
    let pz = pw.z0 + 0.5 * pw.h;
    m.tag_all_faces(&encode(
        "pawl",
        &[
            ("px", pw.pivot.0),
            ("py", pw.pivot.1),
            ("pz", pz),
            ("dx", pw.dir.0),
            ("dy", pw.dir.1),
            ("l", spec.l),
            ("t", spec.t),
            ("w", pw.h),
            ("cx", pw.contact.0),
            ("cy", pw.contact.1),
            ("nx", pw.normal.0),
            ("ny", pw.normal.1),
            ("ox", pw.centre.0),
            ("oy", pw.centre.1),
            ("engage", pw.engage),
            ("tipw", pw.tip_w),
            ("phase", pw.phase),
            ("gap", spec.gap),
        ],
        &[("mat", &spec.material)],
    ));
    Ok(m)
}
