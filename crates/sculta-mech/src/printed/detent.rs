//! Detents: a notched wheel and a print-in-place arm whose V nose drops into each notch.
//!
//! The wheel sits on the bed (z = 0 to h) with its axis on Z: `n` V notches `depth` deep,
//! flanks `flank` degrees off radial, a flat at the bottom, plain rim between. The arm is laid
//! out around a placed wheel like a pawl: its nose sits in the notch nearest the wanted angle
//! with the print gap all round, and a flexure web at the far end of the arm (unioned into
//! the carrier for printing) is the spring. The notches are symmetric, so it holds both ways.

use super::geom2::{
    ccw, encode, line_hit, locate, p_add, p_dot, p_len, p_mul, p_rot, p_sub, swing_pocket, tidy,
    Info, Web, P2,
};
use sculta_core::primitives::make_extrude_2d;
use sculta_core::PolyMesh;
use std::f64::consts::PI;

pub const REF: &str = "mech:detent_ref";

#[derive(Debug, Clone)]
pub struct Notches {
    pub n: usize,
    pub r: f64,
    pub depth: f64,
    /// Flank angle from radial (radians) and the flat across the notch bottom.
    pub flank: f64,
    pub flat: f64,
    pub h: f64,
    pub chamfer: f64,
}

impl Notches {
    pub fn pitch(&self) -> f64 {
        2.0 * PI / self.n as f64
    }

    /// Notch 0 (centred on +X): its bottom corners and where its flanks meet the rim.
    fn notch0(&self) -> [P2; 4] {
        let rb = self.r - self.depth;
        let b = 0.5 * self.flat;
        let rim = |o: P2, d: P2| {
            let q = p_dot(o, d);
            let c = p_dot(o, o) - self.r * self.r;
            p_add(o, p_mul(d, -q + (q * q - c).max(0.0).sqrt()))
        };
        let (s, c) = self.flank.sin_cos();
        let bm = (rb, -b);
        let bp = (rb, b);
        [rim(bm, (c, -s)), bm, bp, rim(bp, (c, s))]
    }

    /// The + side flank of notch 0 and its outward normal.
    pub fn face0(&self) -> (P2, P2, P2) {
        let [_, _, bp, rp] = self.notch0();
        let (s, c) = self.flank.sin_cos();
        (bp, rp, (s, -c))
    }

    pub fn check(&self, mm: f64) -> Result<(), String> {
        if !(2..=120).contains(&self.n) {
            return Err(format!("n must be 2..=120 positions (got {})", self.n));
        }
        if !(self.r > 0.0 && self.h > 0.0 && self.depth > 0.0 && self.depth < 0.5 * self.r) {
            return Err("need r > 2 x depth > 0 and h > 0".into());
        }
        if self.depth * mm < 0.6 {
            return Err(format!(
                "notches {} mm deep are too shallow to feel or print (use depth >= 0.6 mm)",
                super::click::fmt(self.depth * mm)
            ));
        }
        if !(20.0..=70.0).contains(&self.flank.to_degrees()) {
            return Err(
                "flank must be 20..70 degrees from radial (45 is usual; steeper holds harder)"
                    .into(),
            );
        }
        let [rm, ..] = self.notch0();
        let half = rm.1.atan2(rm.0).abs();
        let land = (self.pitch() - 2.0 * half) * self.r;
        if land * mm < 0.8 {
            return Err(format!(
                "{} notches this wide leave {} mm of rim between them: use fewer positions, a larger r, a shallower depth or a steeper flank",
                self.n,
                super::click::fmt(land * mm)
            ));
        }
        if self.chamfer < 0.0 || self.chamfer >= self.depth || 2.0 * self.chamfer >= self.h {
            return Err(format!(
                "chamfer must be under the notch depth {} and half the height",
                super::click::fmt(self.depth)
            ));
        }
        Ok(())
    }

    /// Closed counter-clockwise outline, notch 0 centred on angle 0.
    pub fn profile(&self) -> Vec<P2> {
        let [rm, bm, bp, rp] = self.notch0();
        let half = rp.1.atan2(rp.0);
        let mut out = Vec::new();
        for k in 0..self.n {
            let a = self.pitch() * k as f64;
            let turn = |q: P2| p_rot(q, (0.0, 0.0), a);
            out.extend([turn(rm), turn(bm), turn(bp), turn(rp)]);
            let arc =
                super::geom2::arc((0.0, 0.0), self.r, a + half, a + self.pitch() - half, 0.06);
            out.extend(arc.iter().skip(1).take(arc.len().saturating_sub(2)));
        }
        tidy(out, 1e-9 * self.r)
    }

    pub fn tag(&self) -> String {
        let (a, b, n) = self.face0();
        encode(
            "detent",
            &[
                ("n", self.n as f64),
                ("r", self.r),
                ("depth", self.depth),
                ("flank", self.flank),
                ("flat", self.flat),
                ("h", self.h),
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
            n: i.get("n")? as usize,
            r: i.get("r")?,
            depth: i.get("depth")?,
            flank: i.get("flank")?,
            flat: i.get("flat")?,
            h: i.get("h")?,
            chamfer: i.get("chamfer")?,
        })
    }

    pub fn mesh(&self, bore: f64, hex: f64, op_id: u32) -> Result<PolyMesh, String> {
        let mut m = super::ratchet::hub(
            &self.profile(),
            self.r,
            self.depth,
            self.h,
            self.chamfer,
            (bore, hex),
            op_id,
        )?;
        let (a, b, n) = self.face0();
        super::geom2::tag_ref(&mut m, a, b, n, REF);
        m.tag_all_faces(&self.tag());
        Ok(m)
    }
}

/// Where a detent wheel part sits: its sizes, local origin, turn and bed height.
pub fn find_wheel(mesh: &PolyMesh) -> Result<(Notches, P2, f64, f64), String> {
    let info =
        super::geom2::find_info(mesh, "detent").ok_or("this is not a detent(...) wheel part")?;
    let w = Notches::from_info(&info)?;
    let (a, b, n) = (info.p2("a")?, info.p2("b")?, info.p2("n")?);
    let (c, th, z0) = locate(mesh, REF, a, b, n).map_err(|e| format!("detent wheel: {e}"))?;
    Ok((w, c, th, z0))
}

#[derive(Debug, Clone)]
pub struct ArmSpec {
    pub angle: f64,
    pub arm: f64,
    pub gap: f64,
    pub l: f64,
    pub t: f64,
    pub width: f64,
    pub material: String,
}

/// The arm laid out around the placed wheel (world XY).
pub struct Arm {
    pub outline: Vec<P2>,
    pub pocket: Vec<P2>,
    pub pivot: P2,
    pub dir: P2,
    pub nose: P2,
    pub z0: f64,
    pub h: f64,
}

pub fn layout(w: &Notches, c: P2, th: f64, z0: f64, s: &ArmSpec) -> Result<Arm, String> {
    let g = s.gap;
    if s.l <= 0.0 || s.t <= 0.0 || s.width <= s.t || s.arm <= 0.0 || g <= 0.0 {
        return Err("detent_arm needs arm, l, t, gap > 0 and width > t".into());
    }
    let [_, bm, bp, _] = w.notch0();
    let (sn, cs) = w.flank.sin_cos();
    // Flanks and bottom moved into the notch by the gap.
    let fp = (p_add(bp, p_mul((sn, -cs), g)), (cs, sn));
    let fm = (p_add(bm, p_mul((sn, cs), g)), (cs, -sn));
    let bottom = (w.r - w.depth + g, 0.0);
    let hit = |f: (P2, P2), x: f64| line_hit(f.0, f.1, (x, 0.0), (0.0, 1.0));
    let tp = hit(fp, bottom.0).ok_or("flank parallel to the bottom")?;
    let tm = hit(fm, bottom.0).ok_or("flank parallel to the bottom")?;
    if (tp.1 - tm.1) < 0.5 * w.flat.min(1.0) {
        return Err(
            "the notch bottom is too narrow for a nose with the print gap: raise flat=".into(),
        );
    }
    let lo = w.r + g;
    let hi = lo + s.width;
    let up = hit(fp, lo).ok_or("bad flank")?;
    let top = hit(fm, hi).ok_or("bad flank")?;
    let pivot = (0.5 * (lo + hi), s.arm);
    let y_end = s.arm - 0.5 * s.l;
    if y_end < up.1 + crate::compliant::extend_len(s.t, s.l) + s.t {
        return Err(format!(
            "the arm is too short for its web: make arm= longer than {}",
            super::click::fmt(0.5 * s.l + up.1 + 2.0 * s.t + 0.5)
        ));
    }
    let outline = ccw(tidy(
        vec![tm, tp, up, (lo, y_end), (hi, y_end), top],
        1e-9 * w.r,
    ));
    let e_w = (0.0, -1.0);
    let nose = (0.5 * (tm.0 + tp.0), 0.5 * (tm.1 + tp.1));
    let out_sign = if p_rot(nose, pivot, 0.05).0 > nose.0 {
        1.0
    } else {
        -1.0
    };
    let lift = (w.depth + 3.0 * g) / p_len(p_sub(nose, pivot)) + 4f64.to_radians();
    let pocket = swing_pocket(
        &outline,
        Web {
            pivot,
            e_w,
            l: s.l,
            t: s.t,
        },
        g,
        out_sign * lift,
    );
    // Into the notch nearest the wanted angle.
    let k = ((s.angle - th) / w.pitch()).round();
    let a = th + k * w.pitch();
    let pt = |q: P2| p_add(c, p_rot(q, (0.0, 0.0), a));
    let dr = |q: P2| p_rot(q, (0.0, 0.0), a);
    Ok(Arm {
        outline: outline.iter().map(|q| pt(*q)).collect(),
        pocket: pocket.iter().map(|q| pt(*q)).collect(),
        pivot: pt(pivot),
        dir: dr(e_w),
        nose: pt(nose),
        z0,
        h: w.h,
    })
}

pub fn arm_mesh(a: &Arm, s: &ArmSpec, pocket: bool, op_id: u32) -> Result<PolyMesh, String> {
    if pocket {
        return make_extrude_2d(&a.pocket, a.z0 - a.h, a.z0 + 2.0 * a.h, op_id);
    }
    let mut m = make_extrude_2d(&a.outline, a.z0, a.z0 + a.h, op_id)?;
    m.tag_all_faces(&encode(
        "detent_arm",
        &[
            ("px", a.pivot.0),
            ("py", a.pivot.1),
            ("pz", a.z0 + 0.5 * a.h),
            ("dx", a.dir.0),
            ("dy", a.dir.1),
            ("l", s.l),
            ("t", s.t),
            ("w", a.h),
            ("nx", a.nose.0),
            ("ny", a.nose.1),
            ("gap", s.gap),
        ],
        &[("mat", &s.material)],
    ));
    Ok(m)
}
