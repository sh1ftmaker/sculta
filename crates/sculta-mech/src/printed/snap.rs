//! Cantilever snap hooks, built flat so they bend in XY (never across layers).
//!
//! Local frame: the beam's root is at the origin and it runs along +X for `l`, thickness `t`
//! across Y (centred on y = 0), width `w` up Z from the bed. The part is the hook's head beyond
//! the beam: the retention face at x = l, a land, then the lead ramp down to the tip. The catch
//! stands `undercut` proud on +Y (on -Y with `flip`). The beam itself is the flexure web that
//! `click(...)` declares from the part's data, so it prints joined to the carrier and the head.
//!
//! Sizing follows the Bayer snap-fit guide for a constant-section cantilever:
//! deflection y = 0.67 ε l² / t, deflection force P = w t² E ε / (6 l), mating force
//! W = P (μ + tan α) / (1 - μ tan α) with α the lead (or, pulling apart, the retention) angle.

use super::geom2::{ccw, encode, grow_convex, hull, p_rot, tag_place, tidy, Info, P2};
use sculta_core::primitives::make_extrude_2d;
use sculta_core::PolyMesh;

#[derive(Debug, Clone)]
pub struct Hook {
    pub l: f64,
    pub t: f64,
    pub w: f64,
    pub u: f64,
    /// Lead and retention angles from the beam axis (radians).
    pub lead: f64,
    pub ret: f64,
    pub land: f64,
    pub mu: f64,
    pub flip: bool,
    pub material: String,
}

impl Hook {
    pub fn check(&self, mm: f64) -> Result<(), String> {
        if !(self.l > 0.0 && self.t > 0.0 && self.w > 0.0 && self.u > 0.0) {
            return Err("snap_hook needs l, t, w and undercut > 0".into());
        }
        if self.t * mm < 0.8 {
            return Err(format!(
                "t = {} mm is under two 0.4 mm extrusions; use t >= 0.8 mm",
                super::click::fmt(self.t * mm)
            ));
        }
        if self.l < 3.0 * self.t {
            return Err(format!(
                "a hook {} long and {} thick is too stubby to bend: make l at least 3 x t",
                super::click::fmt(self.l),
                super::click::fmt(self.t)
            ));
        }
        let deg = |a: f64| a.to_degrees();
        if !(10.0..=60.0).contains(&deg(self.lead)) {
            return Err("lead must be 10..60 degrees (30 is usual)".into());
        }
        if !(20.0..=90.0).contains(&deg(self.ret)) {
            return Err("ret must be 20..90 degrees (90 locks, 30..45 pulls apart)".into());
        }
        if !(0.0..1.0).contains(&self.mu) {
            return Err("mu must be 0..1".into());
        }
        Ok(())
    }

    /// Where the web reaches into the head (see `compliant::extend_len`).
    fn ext(&self) -> f64 {
        crate::compliant::extend_len(self.t, self.l)
    }

    /// X of the retention face (base, top), the land's end, the ramp's foot and the tip.
    fn xs(&self) -> [f64; 5] {
        let r0 = self.l;
        let r1 = r0 + self.u / self.ret.tan().max(1e-9);
        let l1 = r1 + self.land;
        let f = l1 + self.u / self.lead.tan();
        let end = f.max(self.l + self.ext() + 0.5 * self.t);
        [r0, r1, l1, f, end]
    }

    /// Distance from the root to the middle of the land, where the mating part bears.
    pub fn reach(&self) -> f64 {
        let x = self.xs();
        0.5 * (x[1] + x[2])
    }

    fn side(&self) -> f64 {
        if self.flip {
            -1.0
        } else {
            1.0
        }
    }

    /// Head outline (counter-clockwise).
    pub fn head(&self) -> Vec<P2> {
        let [r0, r1, l1, f, end] = self.xs();
        let (h, u) = (0.5 * self.t, self.u);
        let pts = vec![
            (r0, -h),
            (end, -h),
            (end, h),
            (f, h),
            (l1, h + u),
            (r1, h + u),
            (r0, h),
        ];
        let s = self.side();
        let pts: Vec<P2> = pts.into_iter().map(|(x, y)| (x, s * y)).collect();
        ccw(tidy(pts, 1e-9 * self.l))
    }

    /// The beam's outline (for the slot).
    fn beam(&self) -> Vec<P2> {
        let h = 0.5 * self.t;
        vec![(0.0, -h), (self.l, -h), (self.l, h), (0.0, h)]
    }

    /// The bend that pushes the catch flush with the back of the beam, plus the gap (radians,
    /// about the beam's middle, the way `click` models it).
    fn full_bend(&self, gap: f64) -> f64 {
        (self.u + 2.0 * gap) / (self.reach() - 0.5 * self.l)
    }

    pub fn tag(&self) -> String {
        let [_, _, _, _, end] = self.xs();
        let (h, s) = (0.5 * self.t, self.side());
        encode(
            "snap",
            &[
                ("local", 1.0),
                ("px", 0.5 * self.l),
                ("py", 0.0),
                ("pz", 0.5 * self.w),
                ("dx", 1.0),
                ("dy", 0.0),
                ("l", self.l),
                ("t", self.t),
                ("w", self.w),
                ("u", self.u),
                ("lead", self.lead),
                ("ret", self.ret),
                ("land", self.land),
                ("mu", self.mu),
                ("reach", self.reach()),
                ("ax", end),
                ("ay", -h),
                ("bx", end),
                ("by", h),
                ("nx", 1.0),
                ("ny", 0.0),
                ("mx", 0.0),
                ("my", -s),
            ],
            &[("mat", &self.material)],
        )
    }

    pub fn mesh(&self, op_id: u32) -> Result<PolyMesh, String> {
        let mut m = make_extrude_2d(&self.head(), 0.0, self.w, op_id)?;
        let [r0, _, _, _, end] = self.xs();
        let h = 0.5 * self.t;
        let back = if self.flip {
            ((end, h), (r0, h), (0.0, 1.0))
        } else {
            ((r0, -h), (end, -h), (0.0, -1.0))
        };
        tag_place(&mut m, (end, -h), (end, h), (1.0, 0.0), back);
        m.tag_all_faces(&self.tag());
        Ok(m)
    }

    /// The room the hook needs to flex inside a plate: everything the beam and head sweep while
    /// the catch is pushed flush, grown by `gap`, from the root line on. Cut it from the carrier.
    pub fn slot(&self, gap: f64, op_id: u32) -> Result<PolyMesh, String> {
        let bend = self.full_bend(gap);
        let piv = (0.5 * self.l, 0.0);
        let mut pts: Vec<P2> = self.beam();
        let head = self.head();
        for i in 0..=8 {
            let a = -self.side() * bend * i as f64 / 8.0;
            pts.extend(head.iter().map(|q| p_rot(*q, piv, a)));
            // The beam bends rather than turns; its free end follows the head.
            pts.push(p_rot((self.l, 0.5 * self.t), piv, a));
            pts.push(p_rot((self.l, -0.5 * self.t), piv, a));
        }
        let poly = super::geom2::clip(&grow_convex(&hull(&pts), gap), (0.0, 0.0), (1.0, 0.0));
        make_extrude_2d(&poly, -self.w, 2.0 * self.w, op_id)
    }
}

/// Bayer's closed forms for a hook deflected `y` mm at the load (N out).
#[derive(Debug, Clone, Copy)]
pub struct Bayer {
    pub strain: f64,
    pub p: f64,
    pub mate: f64,
    /// None when the retention face locks (1 - μ tan α <= 0).
    pub part: Option<f64>,
}

/// A cantilever's length (root to the load), thickness and width, in mm.
#[derive(Debug, Clone, Copy)]
pub struct Beam {
    pub l: f64,
    pub t: f64,
    pub w: f64,
}

pub fn bayer(beam: Beam, y: f64, e_mpa: f64, mu: f64, lead: f64, ret: f64) -> Bayer {
    let Beam { l, t, w } = beam;
    let strain = y * t / (0.67 * l * l);
    let p = w * t * t * e_mpa * strain / (6.0 * l);
    let push = |a: f64| {
        let d = 1.0 - mu * a.tan();
        (d > 1e-9 && a < 89.9f64.to_radians()).then(|| p * (mu + a.tan()) / d)
    };
    Bayer {
        strain,
        p,
        mate: push(lead).unwrap_or(f64::INFINITY),
        part: push(ret),
    }
}

pub fn from_info(i: &Info) -> Result<Hook, String> {
    Ok(Hook {
        l: i.get("l")?,
        t: i.get("t")?,
        w: i.get("w")?,
        u: i.get("u")?,
        lead: i.get("lead")?,
        ret: i.get("ret")?,
        land: i.get("land")?,
        mu: i.get("mu")?,
        flip: false,
        material: i.str("mat").unwrap_or("petg").to_string(),
    })
}
