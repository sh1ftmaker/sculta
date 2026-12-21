//! Print-in-place universal (Cardan) joint, built lying flat with the shafts along X.
//!
//! The two pin axes are turned 45° about X, a1 = (0, 0.707, 0.707) for yoke "a" (the -X side)
//! and a2 = (0, -0.707, 0.707) for yoke "b" (+X), so every pin, hole and face slopes at most 45°
//! from vertical: nothing needs support. (A 45° cone pin only prints overhang-free on a
//! horizontal axis, which would need the shafts upright and leave the cross floating over the
//! lower yoke; tilted round pins let all three parts stand on the bed.) The cross is a cube with
//! four blind holes; each yoke has two arms whose pins point inward into it. Yoke "b" is yoke "a"
//! turned 180° about the vertical through the centre.
//!
//! Frame F (before the 45° turn): centre O at the origin, a1 = +Y, a2 = +Z, shafts along X.

use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_box, make_cylinder};
use sculta_core::PolyMesh;
use std::f64::consts::{FRAC_1_SQRT_2, PI};

const SEGS: usize = 64;
pub const REF: &str = "mech:ujoint_ref";

#[derive(Debug, Clone)]
pub struct UJoint {
    /// Cube side, pin radius, arm thickness, print gap, wall round the holes, base thickness.
    pub s: f64,
    pub rp: f64,
    pub ta: f64,
    pub g: f64,
    pub m: f64,
    pub tb: f64,
    pub material: String,
}

impl UJoint {
    /// Arm half-width (round the pin) and the arms' outer face, both from O.
    pub fn re(&self) -> f64 {
        self.rp + self.g + self.m
    }

    pub fn l(&self) -> f64 {
        0.5 * self.s + self.g + self.ta
    }

    /// Pin engagement in the cross (holes stop a wall short of meeting in the middle).
    pub fn dp(&self, mm: f64) -> f64 {
        0.5 * self.s - self.rp - self.g - 0.8 / mm
    }

    /// The bases' inner faces: the other yoke's arms swing within this radius of each pin axis.
    pub fn xb(&self) -> f64 {
        let r = self.re().hypot(self.l()).max(FRAC_1_SQRT_2 * self.s);
        r + self.g
    }

    /// The cross's flat on the bed (depth cut off its lower edge) and the centre's height.
    pub fn flat(&self) -> f64 {
        (0.15 * self.s).min(FRAC_1_SQRT_2 * (0.5 * self.s - self.rp - self.g) - self.g)
    }

    pub fn zc(&self) -> f64 {
        FRAC_1_SQRT_2 * self.s - self.flat()
    }

    pub fn check(&self, mm: f64) -> Result<(), String> {
        let f = |x: f64| super::click::fmt(x * mm);
        if self.rp * mm < 1.0 {
            return Err(format!(
                "pins Ø{} mm are too thin to print: use pin >= 1 mm",
                f(2.0 * self.rp)
            ));
        }
        if self.ta * mm < 1.6 || self.m * mm < 0.8 || self.tb * mm < 1.6 {
            return Err(
                "arm walls must be at least 2 extrusions (0.8 mm) round the pins and 1.6 mm thick"
                    .into(),
            );
        }
        if self.dp(mm) * mm < 1.0 {
            return Err(format!(
                "a {} mm cross leaves the Ø{} mm pins under 1 mm of engagement: make the cross larger or the pins thinner",
                f(self.s),
                f(2.0 * self.rp)
            ));
        }
        if self.flat() * mm < 0.5 {
            return Err("the cross's footing on the bed is under 1 mm wide: make the cross larger or the pins thinner".into());
        }
        Ok(())
    }

    /// Yoke "a" (arms on ±a1, base and shaft toward -X) in frame F.
    fn yoke_f(&self, shaft: f64, mm: f64, op: u32) -> Result<PolyMesh, String> {
        let (s, g, re, l, xb, tb) = (self.s, self.g, self.re(), self.l(), self.xb(), self.tb);
        let mut parts = vec![boxed((-xb - tb, -xb), (-l, l), (-re, re), op)];
        let dp = self.dp(mm);
        for sy in [-1.0, 1.0] {
            let (y0, y1) = (0.5 * s + g, l);
            let (lo, hi) = if sy > 0.0 { (y0, y1) } else { (-y1, -y0) };
            parts.push(boxed((-xb - tb, 0.0), (lo, hi), (-re, re), op));
            parts.push(cyl_y(re, lo, hi, op, false));
            // The pin, from inside the arm across the gap into the cross.
            let (p0, p1) = (0.5 * s - dp, 0.5 * s + g + 0.5 * self.ta);
            let (plo, phi) = if sy > 0.0 { (p0, p1) } else { (-p1, -p0) };
            parts.push(cyl_y(self.rp, plo, phi, op, false));
        }
        if shaft > 0.0 {
            parts.push(boxed(
                (-xb - tb - shaft, -xb - tb + 0.5 * tb),
                (-re, re),
                (-re, re),
                op,
            ));
        }
        union_all(parts, op)
    }

    fn finish(&self, mut m: PolyMesh, op: u32) -> Result<PolyMesh, String> {
        m.rotate_deg(45.0, 0.0, 0.0);
        m.translate(Vec3::new(0.0, 0.0, self.zc()));
        let big = 4.0 * (self.xb() + self.tb + self.s) + 1000.0 * self.s;
        let mut bed = make_box(big, big, big, op);
        bed.translate(Vec3::new(0.0, 0.0, 0.5 * big));
        boolean_op(&m, &bed, BoolOp::Intersect, None, op)
    }

    /// A yoke: side "a" (shaft toward -X) or "b" (+X), with `shaft` of square shaft.
    pub fn yoke(&self, side: &str, shaft: f64, mm: f64, op: u32) -> Result<PolyMesh, String> {
        let mut m = self.finish(self.yoke_f(shaft, mm, op)?, op)?;
        if side == "b" {
            m.rotate_deg(0.0, 0.0, 180.0);
        }
        Ok(m)
    }

    /// The cross: a cube with four blind holes, standing on its lower edge's flat.
    pub fn cross(&self, mm: f64, op: u32) -> Result<PolyMesh, String> {
        let (s, g) = (self.s, self.g);
        let dp = self.dp(mm);
        let hole = (self.rp + g) / (PI / SEGS as f64).cos();
        let mut m = make_box(s, s, s, op);
        let (h0, h1) = (0.5 * s - dp - g, 0.5 * s + 1.0);
        let cut = vec![
            cyl_y(hole, h0, h1, op, false),
            cyl_y(hole, -h1, -h0, op, false),
            cyl_y(hole, h0, h1, op, true),
            cyl_y(hole, -h1, -h0, op, true),
        ];
        for c in cut {
            m = boolean_op(&m, &c, BoolOp::Difference, None, op)?;
        }
        let mut m = self.finish(m, op)?;
        for fi in 0..m.faces.len() {
            let n = m.face_normal(fi);
            let c = m.face_centroid(fi);
            if n.x > 1.0 - 1e-9 && (c.x - 0.5 * s).abs() < 1e-6 * s.max(1.0) {
                m.faces[fi].add_tag(REF);
            }
        }
        Ok(m)
    }

    pub fn tag(&self, mm: f64) -> String {
        super::geom2::encode(
            "ujoint",
            &[
                ("s", self.s),
                ("rp", self.rp),
                ("ta", self.ta),
                ("g", self.g),
                ("m", self.m),
                ("tb", self.tb),
                ("dp", self.dp(mm)),
                ("zc", self.zc()),
            ],
            &[("mat", &self.material)],
        )
    }

    /// Torque the pins carry before their roots yield in bending (pin as a cantilever loaded at
    /// the middle of its engagement), with the material's yield stress in MPa.
    pub fn torque_limit(&self, yield_mpa: f64, mm: f64) -> f64 {
        let rp = self.rp * mm;
        let lever = (self.g + 0.5 * self.dp(mm)) * mm;
        let f = yield_mpa * PI * rp.powi(3) / 4.0 / lever;
        2.0 * f * (0.5 * self.s + 0.5 * self.g) * mm
    }

    pub fn notes(&self, name: &str, mm: f64, yield_mpa: f64) -> Vec<String> {
        let f = |x: f64| super::click::fmt(x * mm);
        vec![
            format!(
                "ujoint {name}: Ø{} mm pins reach {} mm into the {} mm cross with a {} mm gap; the pin axes lean 45° so the cross, the yokes and their pins print lying flat without supports",
                f(2.0 * self.rp),
                f(self.dp(mm)),
                f(self.s),
                f(self.g)
            ),
            format!(
                "ujoint {name}: the cross stands on a {} mm wide flat with its centre {} mm above the bed",
                f(2.0 * self.flat()),
                f(self.zc())
            ),
            format!(
                "ujoint {name}: the pins take about {} N·mm of shaft torque before their roots yield ({}; layers cross the pins at 45°, so test it)",
                super::click::fmt(self.torque_limit(yield_mpa, mm)),
                self.material
            ),
        ]
    }
}

fn boxed(x: (f64, f64), y: (f64, f64), z: (f64, f64), op: u32) -> PolyMesh {
    let mut b = make_box(x.1 - x.0, y.1 - y.0, z.1 - z.0, op);
    b.translate(Vec3::new(
        0.5 * (x.0 + x.1),
        0.5 * (y.0 + y.1),
        0.5 * (z.0 + z.1),
    ));
    b
}

/// A cylinder of radius `r` on the Y axis from y0 to y1 (or on the Z axis with `on_z`).
fn cyl_y(r: f64, y0: f64, y1: f64, op: u32, on_z: bool) -> PolyMesh {
    let mut c = make_cylinder(r, y1 - y0, SEGS, op);
    if !on_z {
        c.rotate_deg(-90.0, 0.0, 0.0);
        c.translate(Vec3::new(0.0, 0.5 * (y0 + y1), 0.0));
    } else {
        c.translate(Vec3::new(0.0, 0.0, 0.5 * (y0 + y1)));
    }
    c
}

fn union_all(parts: Vec<PolyMesh>, op: u32) -> Result<PolyMesh, String> {
    let mut acc: Option<PolyMesh> = None;
    for p in parts {
        acc = Some(match acc {
            None => p,
            Some(a) => boolean_op(&a, &p, BoolOp::Union, None, op)?,
        });
    }
    acc.ok_or_else(|| "nothing to build".to_string())
}

/// The pin axes, unit vectors in the part's frame after `th` about Z.
pub fn axes(th: f64) -> (Vec3, Vec3) {
    let (s, c) = th.sin_cos();
    let h = FRAC_1_SQRT_2;
    (Vec3::new(-h * s, h * c, h), Vec3::new(h * s, -h * c, h))
}
