//! Bistable snap-through switch (Qiu, Lang and Slocum's double curved beam).
//!
//! `n` (two or more) beams of as-printed shape y = (h/2)(1 - cos 2πx/l) are clamped at both ends
//! to a frame and joined at their middles by a shuttle, which stops the beams twisting through
//! their antisymmetric mode. Pushing the shuttle flattens the beams, they snap through an S
//! shape, and the shuttle settles near 2h on the far side.
//!
//! The energy is the shallow-arch model of a clamped-clamped beam: bending about the as-printed
//! shape plus the axial strain of the chord, U = ½ Σ EI·l·k⁴/2·a² + EA/(2l)·s², over the
//! symmetric clamped modes φm = 1 - cos(2πm x/l), minimised at each shuttle position with the
//! middle held there. It reproduces Qiu's bistability threshold h/t ≥ 2.31 and, for large h/t,
//! the ~740·EIh/l³ snap force per beam; neither has been checked against a printed part.

use super::geom2::{point_seg, section, Plane};
use crate::analysis::SpringReport;
use crate::decl::SpringShape;
use crate::materials::FlexMaterial;
use crate::mechanism::{Mechanism, Spring, SpringModel};
use crate::rigid::{add, mul, sub, Rigid};
use sculta_core::math::Vec3;
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Symmetric clamped modes in the basis (enough for the S-shaped snap-through).
pub const MODES: usize = 6;

/// One beam's response, in mm and N.
#[derive(Debug, Clone)]
pub struct Curve {
    pub h: f64,
    /// Shuttle travel (mm, increasing), energy per beam (N·mm), force per beam (N), mode
    /// amplitudes about the as-printed shape (mm) and the largest strain along the beam.
    pub d: Vec<f64>,
    pub u: Vec<f64>,
    pub f: Vec<f64>,
    pub amps: Vec<[f64; MODES]>,
    pub strain: Vec<f64>,
}

struct Beam {
    l: f64,
    t: f64,
    ea_l: f64,
    k: [f64; MODES],
    kb: [f64; MODES],
    km: [f64; MODES],
    c0: [f64; MODES],
}

impl Beam {
    fn new(l: f64, h: f64, t: f64, w: f64, e: f64) -> Self {
        let i = w * t.powi(3) / 12.0;
        let mut k = [0.0; MODES];
        let mut kb = [0.0; MODES];
        let mut km = [0.0; MODES];
        for m in 0..MODES {
            k[m] = 2.0 * PI * (m + 1) as f64 / l;
            kb[m] = e * i * l * k[m].powi(4) / 2.0;
            km[m] = l / 4.0 * k[m] * k[m];
        }
        let mut c0 = [0.0; MODES];
        c0[0] = 0.5 * h;
        Self {
            l,
            t,
            ea_l: e * w * t / l,
            k,
            kb,
            km,
            c0,
        }
    }

    /// Chord stretch (mm) for amplitudes `a`.
    fn stretch(&self, a: &[f64; MODES]) -> f64 {
        (0..MODES)
            .map(|m| self.km[m] * ((self.c0[m] + a[m]).powi(2) - self.c0[m].powi(2)))
            .sum()
    }

    fn energy(&self, a: &[f64; MODES]) -> f64 {
        let s = self.stretch(a);
        0.5 * (0..MODES).map(|m| self.kb[m] * a[m] * a[m]).sum::<f64>() + 0.5 * self.ea_l * s * s
    }

    /// Amplitudes from the free ones `x` (modes 2..) with the middle moved by `d`: odd modes
    /// move the middle by 2 a each, even modes not at all.
    fn full(x: &[f64; MODES - 1], d: f64) -> [f64; MODES] {
        let mut a = [0.0; MODES];
        a[1..].copy_from_slice(x);
        a[0] = -0.5 * d - (2..MODES).step_by(2).map(|j| a[j]).sum::<f64>();
        a
    }

    fn dfull(i: usize) -> f64 {
        // ∂a0/∂x_i: x_i is mode i + 2 (1-based); odd modes feed a0.
        if (i + 1) % 2 == 0 {
            -1.0
        } else {
            0.0
        }
    }

    /// Gradient and Hessian in the free amplitudes.
    fn grad_hess(
        &self,
        x: &[f64; MODES - 1],
        d: f64,
    ) -> ([f64; MODES - 1], [[f64; MODES - 1]; MODES - 1]) {
        let a = Self::full(x, d);
        let s = self.stretch(&a);
        let ds: Vec<f64> = (0..MODES)
            .map(|m| 2.0 * self.km[m] * (self.c0[m] + a[m]))
            .collect();
        let g: Vec<f64> = (0..MODES)
            .map(|m| self.kb[m] * a[m] + self.ea_l * s * ds[m])
            .collect();
        let hf = |m: usize, n: usize| {
            self.ea_l * ds[m] * ds[n]
                + if m == n {
                    self.kb[m] + self.ea_l * s * 2.0 * self.km[m]
                } else {
                    0.0
                }
        };
        let mut gx = [0.0; MODES - 1];
        let mut hx = [[0.0; MODES - 1]; MODES - 1];
        for i in 0..MODES - 1 {
            let ji = Self::dfull(i);
            gx[i] = g[i + 1] + ji * g[0];
            for (j, cell) in hx[i].iter_mut().enumerate() {
                let jj = Self::dfull(j);
                *cell =
                    hf(i + 1, j + 1) + ji * hf(0, j + 1) + jj * hf(i + 1, 0) + ji * jj * hf(0, 0);
            }
        }
        (gx, hx)
    }

    /// The nearest stable shape to `x` with the middle at `d` (saddle-free Newton; a kick along
    /// any direction of negative stiffness so the beam can take its S shape).
    fn settle(&self, mut x: [f64; MODES - 1], d: f64, h: f64) -> [f64; MODES - 1] {
        let n = MODES - 1;
        for _ in 0..400 {
            let (g, hm) = self.grad_hess(&x, d);
            let (lam, v) = jacobi(hm);
            let big = lam.iter().fold(0.0f64, |a, b| a.max(b.abs())).max(1e-300);
            let mut step = [0.0; MODES - 1];
            for e in 0..n {
                let gv: f64 = (0..n).map(|r| v[r][e] * g[r]).sum();
                let c = -gv / lam[e].abs().max(1e-12 * big);
                for r in 0..n {
                    step[r] += c * v[r][e];
                }
            }
            let f0 = self.energy(&Self::full(&x, d));
            let mut alpha = 1.0;
            let mut next = x;
            while alpha > 1e-10 {
                for r in 0..n {
                    next[r] = x[r] + alpha * step[r];
                }
                if self.energy(&Self::full(&next, d)) <= f0 {
                    break;
                }
                alpha *= 0.5;
            }
            let moved = (0..n).fold(0.0f64, |a, r| a.max((next[r] - x[r]).abs()));
            x = next;
            if moved < 1e-12 * h {
                let e = (0..n)
                    .min_by(|&i, &j| lam[i].total_cmp(&lam[j]))
                    .unwrap_or(0);
                if lam[e] < -1e-9 * big {
                    for r in 0..n {
                        x[r] += 1e-3 * h * v[r][e];
                    }
                    continue;
                }
                break;
            }
        }
        x
    }

    /// Largest strain along the beam (bending about the as-printed shape plus the chord's).
    fn strain(&self, a: &[f64; MODES]) -> f64 {
        let s = self.stretch(a).abs() / self.l;
        let mut best = 0.0f64;
        for i in 0..=48 {
            let x = 0.5 * self.l * i as f64 / 48.0;
            let kappa: f64 = (0..MODES)
                .map(|m| a[m] * self.k[m] * self.k[m] * (self.k[m] * x).cos())
                .sum();
            best = best.max(0.5 * self.t * kappa.abs());
        }
        best + s
    }
}

/// Eigenvalues and eigenvectors (columns) of a small symmetric matrix (cyclic Jacobi).
fn jacobi<const N: usize>(mut a: [[f64; N]; N]) -> ([f64; N], [[f64; N]; N]) {
    let mut v = [[0.0; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _ in 0..60 {
        let off: f64 = (0..N)
            .flat_map(|i| (0..N).filter(move |&j| j != i).map(move |j| (i, j)))
            .map(|(i, j)| a[i][j] * a[i][j])
            .sum();
        let diag: f64 = (0..N).map(|i| a[i][i] * a[i][i]).sum();
        if off <= 1e-30 * (1.0 + diag) {
            break;
        }
        for p in 0..N {
            for q in p + 1..N {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let th = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = th.signum() / (th.abs() + (th * th + 1.0).sqrt());
                let t = if th == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
                for k in 0..N {
                    let (pk, qk) = (a[p][k], a[q][k]);
                    a[p][k] = c * pk - s * qk;
                    a[q][k] = s * pk + c * qk;
                }
                for row in v.iter_mut() {
                    let (kp, kq) = (row[p], row[q]);
                    row[p] = c * kp - s * kq;
                    row[q] = s * kp + c * kq;
                }
            }
        }
    }
    let mut lam = [0.0; N];
    for (i, l) in lam.iter_mut().enumerate() {
        *l = a[i][i];
    }
    (lam, v)
}

/// One beam's size (mm) and modulus (MPa): length, rise, thickness, width.
#[derive(Debug, Clone, Copy)]
pub struct Arch {
    pub l: f64,
    pub h: f64,
    pub t: f64,
    pub w: f64,
    pub e: f64,
}

/// One beam followed from `lo`·h to `hi`·h of shuttle travel.
pub fn curve(arch: Arch, lo: f64, hi: f64, steps: usize) -> Curve {
    let Arch { l, h, t, w, e } = arch;
    let beam = Beam::new(l, h, t, w, e);
    let run = |to: f64| {
        let mut x = [0.0; MODES - 1];
        let mut out = Vec::new();
        for i in 0..=steps {
            let d = to * h * i as f64 / steps as f64;
            x = beam.settle(x, d, h);
            out.push((d, Beam::full(&x, d)));
        }
        out
    };
    // Pulled back past the modelled pose (the arch rises): followed out from 0, laid in order.
    let back = (steps as f64 * lo.abs() / hi).ceil() as usize;
    let mut pts: Vec<(f64, [f64; MODES])> = Vec::new();
    if lo < 0.0 && back > 0 {
        let mut x = [0.0; MODES - 1];
        for i in 1..=back {
            let d = lo * h * i as f64 / back as f64;
            x = beam.settle(x, d, h);
            pts.push((d, Beam::full(&x, d)));
        }
        pts.reverse();
    }
    pts.extend(run(hi));
    let mut c = Curve {
        h,
        d: Vec::new(),
        u: Vec::new(),
        f: Vec::new(),
        amps: Vec::new(),
        strain: Vec::new(),
    };
    for (d, a) in pts {
        let s = beam.stretch(&a);
        // Force from the constraint: ∂U/∂a0 · ∂a0/∂d.
        let g0 = beam.kb[0] * a[0] + beam.ea_l * s * 2.0 * beam.km[0] * (beam.c0[0] + a[0]);
        c.d.push(d);
        c.u.push(beam.energy(&a));
        c.f.push(-0.5 * g0);
        c.amps.push(a);
        c.strain.push(beam.strain(&a));
    }
    c
}

impl Curve {
    fn seg(&self, d: f64) -> (usize, f64) {
        let n = self.d.len();
        if d <= self.d[0] {
            return (0, 0.0);
        }
        if d >= self.d[n - 1] {
            return (n - 2, 1.0);
        }
        let i = self
            .d
            .partition_point(|&x| x <= d)
            .saturating_sub(1)
            .min(n - 2);
        (i, (d - self.d[i]) / (self.d[i + 1] - self.d[i]))
    }

    /// Energy per beam at travel `d` (mm), cubic between samples; beyond the table it grows
    /// with the end slope and a stiff quadratic so the solver stays inside.
    pub fn energy(&self, d: f64) -> f64 {
        let n = self.d.len();
        let (lo, hi) = (self.d[0], self.d[n - 1]);
        if d < lo || d > hi {
            let (e, x, f) = if d < lo {
                (self.u[0], lo, self.f[0])
            } else {
                (self.u[n - 1], hi, self.f[n - 1])
            };
            let k = (self.f[n - 1] - self.f[n - 2]).abs() / (self.d[n - 1] - self.d[n - 2]);
            return e + f * (d - x) + 0.5 * k * (d - x) * (d - x);
        }
        let (i, s) = self.seg(d);
        let dx = self.d[i + 1] - self.d[i];
        let (u0, u1) = (self.u[i], self.u[i + 1]);
        let (m0, m1) = (self.f[i] * dx, self.f[i + 1] * dx);
        let (s2, s3) = (s * s, s * s * s);
        (2.0 * s3 - 3.0 * s2 + 1.0) * u0
            + (s3 - 2.0 * s2 + s) * m0
            + (-2.0 * s3 + 3.0 * s2) * u1
            + (s3 - s2) * m1
    }

    pub fn amps(&self, d: f64) -> [f64; MODES] {
        let (i, s) = self.seg(d);
        let mut a = [0.0; MODES];
        for (m, v) in a.iter_mut().enumerate() {
            *v = self.amps[i][m] + s * (self.amps[i + 1][m] - self.amps[i][m]);
        }
        a
    }

    /// Where the force first falls through zero past the hump, and back up (the second
    /// stable position); None when it never goes negative (not bistable).
    pub fn stable2(&self) -> Option<f64> {
        let start = self.d.iter().position(|&d| d >= 0.0)?;
        let neg = (start..self.d.len()).find(|&i| self.f[i] < 0.0)?;
        (neg..self.d.len() - 1)
            .find(|&i| self.f[i] < 0.0 && self.f[i + 1] >= 0.0)
            .map(|i| {
                let s = -self.f[i] / (self.f[i + 1] - self.f[i]);
                self.d[i] + s * (self.d[i + 1] - self.d[i])
            })
    }
}

/// The threshold Qiu gives for a double curved beam (mode 2 held): bistable when h/t ≥ 2.31.
pub const QIU_RATIO: f64 = 2.31;

/// The spring model (model units for geometry, mm and N inside the curve).
#[derive(Debug, Clone)]
pub struct Model {
    pub at: Vec3,
    pub dir: Vec3,
    pub along: Vec3,
    pub l: f64,
    pub rise: f64,
    pub n: usize,
    pub spacing: f64,
    pub mm: f64,
    pub curve: Curve,
}

impl Model {
    pub fn new(sd: &crate::decl::SpringDecl, mat: &FlexMaterial, mm: f64) -> Result<Self, String> {
        let SpringShape::Bistable {
            at,
            dir,
            l,
            rise,
            n,
            spacing,
        } = &sd.shape
        else {
            return Err("not a bistable spring".into());
        };
        let dir = dir.normalized();
        let up = Vec3::new(0.0, 0.0, 1.0);
        if dir.dot(up).abs() > 1e-6 {
            return Err("a bistable switch snaps in XY: give dir= with no Z part".into());
        }
        let curve = curve(
            Arch {
                l: l * mm,
                h: rise * mm,
                t: sd.t * mm,
                w: sd.h * mm,
                e: mat.e_mpa,
            },
            -0.3,
            2.4,
            480,
        );
        Ok(Self {
            at: *at,
            dir,
            along: dir.cross(up).normalized(),
            l: *l,
            rise: *rise,
            n: *n,
            spacing: *spacing,
            mm,
            curve,
        })
    }

    /// The shuttle's travel along `dir` from the modelled pose (model units).
    pub fn value(&self, ta: &Rigid, tb: &Rigid) -> f64 {
        sub(tb.apply(self.at), ta.apply(self.at)).dot(ta.rotate(self.dir))
    }

    /// Stored energy (N·mm) at travel `d` (model units), all beams.
    pub fn energy(&self, d: f64) -> f64 {
        self.n as f64 * self.curve.energy(d * self.mm).max(0.0)
    }

    pub fn residual(&self, d: f64) -> f64 {
        d.signum() * (2.0 * self.energy(d)).sqrt()
    }

    /// Beam middle `k`'s point in the modelled pose.
    fn apex(&self, k: usize) -> Vec3 {
        let off = (k as f64 - 0.5 * (self.n - 1) as f64) * self.spacing;
        add(self.at, mul(self.dir, off))
    }

    /// Centrelines of the beams at travel `d` (model units), in part a's modelled frame,
    /// each reaching `ext` past its ends into the frame.
    pub fn lines(&self, d: f64, ext: f64, pts: usize) -> Vec<Vec<Vec3>> {
        let a = self.curve.amps(d * self.mm);
        let c0 = [0.5 * self.rise * self.mm, 0.0, 0.0, 0.0, 0.0, 0.0];
        let lmm = self.l * self.mm;
        let y = |x: f64| -> f64 {
            (0..MODES)
                .map(|m| {
                    let k = 2.0 * PI * (m + 1) as f64 / lmm;
                    (c0[m] + a[m]) * (1.0 - (k * x * self.mm).cos())
                })
                .sum::<f64>()
                / self.mm
        };
        (0..self.n)
            .map(|k| {
                let p = self.apex(k);
                let at = |x: f64, yy: f64| {
                    add(
                        p,
                        add(
                            mul(self.along, x - 0.5 * self.l),
                            mul(self.dir, self.rise - yy),
                        ),
                    )
                };
                let mut line = vec![at(-ext, 0.0)];
                for i in 0..=pts {
                    let x = self.l * i as f64 / pts as f64;
                    line.push(at(x, y(x)));
                }
                line.push(at(self.l + ext, 0.0));
                line
            })
            .collect()
    }
}

fn model(s: &Spring) -> Option<&Model> {
    match &s.model {
        SpringModel::Bistable(b) => Some(b),
        _ => None,
    }
}

/// The height direction of the beams.
pub fn normal(s: &Spring) -> Vec3 {
    model(s)
        .map(|b| b.along.cross(b.dir).normalized())
        .unwrap_or(Vec3::new(0.0, 0.0, 1.0))
}

/// Piece centrelines for drawing at travel `d`.
pub fn lines(s: &Spring, d: f64) -> Vec<Vec<Vec3>> {
    let Some(b) = model(s) else {
        return Vec::new();
    };
    b.lines(d, crate::compliant::extend_len(s.decl.t, 0.5 * b.l), 24)
}

/// The beams as printed, reaching into the frame at their ends.
pub fn solids(s: &Spring) -> Result<Vec<PolyMesh>, String> {
    let Some(b) = model(s) else {
        return Ok(Vec::new());
    };
    let ext = crate::compliant::extend_len(s.decl.t, 0.5 * b.l);
    let n = b.along.cross(b.dir).normalized();
    b.lines(0.0, ext, 96)
        .iter()
        .map(|line| {
            let o = line[0];
            let flat: Vec<(f64, f64)> = line
                .iter()
                .map(|p| (sub(*p, o).dot(b.along), sub(*p, o).dot(b.dir)))
                .collect();
            let outline = crate::compliant::strip_outline(&flat, s.decl.t);
            let m = sculta_core::primitives::make_extrude_2d(
                &outline,
                -0.5 * s.decl.h,
                0.5 * s.decl.h,
                1,
            )?;
            Ok(crate::rigid::transformed(
                &m,
                &crate::parts::frame_rigid(o, b.along, b.dir, n),
            ))
        })
        .collect()
}

fn fmt(x: f64) -> String {
    super::click::fmt(x)
}

/// The check report for a bistable switch over the travel `span` (model units) it ran.
pub fn report(
    m: &Mechanism,
    s: &Spring,
    b: &Model,
    mat: &FlexMaterial,
    span: (f64, f64),
    print_gap: f64,
) -> SpringReport {
    let mm = m.unit_mm;
    let c = &b.curve;
    let (t, w) = (s.decl.t * mm, s.decl.h * mm);
    let (l, h) = (b.l * mm, b.rise * mm);
    let q = h / t;
    let nb = b.n as f64;
    let mut notes = vec![format!(
        "{} cosine beams {}x{}x{} mm rising {} mm (h/t = {:.2}), {} mm apart",
        b.n,
        fmt(l),
        fmt(t),
        fmt(w),
        fmt(h),
        q,
        fmt(b.spacing * mm)
    )];
    let mut ok = true;
    let top = (0..c.d.len())
        .filter(|&i| c.d[i] >= 0.0 && c.d[i] <= h)
        .max_by(|&i, &j| c.f[i].total_cmp(&c.f[j]));
    let d2 = c.stable2();
    match d2 {
        Some(d2) if q >= QIU_RATIO => {
            let bot = (0..c.d.len())
                .filter(|&i| c.d[i] > 0.0 && c.d[i] < d2)
                .min_by(|&i, &j| c.f[i].total_cmp(&c.f[j]));
            notes.push(format!(
                "bistable: stays put at 0 and at {} mm of travel (h/t {:.2} >= {QIU_RATIO})",
                fmt(d2),
                q
            ));
            if let (Some(it), Some(ib)) = (top, bot) {
                let ei = mat.e_mpa * w * t.powi(3) / 12.0;
                notes.push(format!(
                    "snap force about {} N at {} mm ({:.0} x EIh/l³ per beam); it pulls itself through past halfway and takes about {} N to push back from the far side",
                    fmt(nb * c.f[it]),
                    fmt(c.d[it]),
                    c.f[it] / (ei * h / l.powi(3)),
                    fmt(-nb * c.f[ib])
                ));
            }
            notes.push(
                "forces from a shallow-arch energy model with the middles held together; it reproduces Qiu's h/t >= 2.31 and ~740 x EIh/l³ per beam, but neither is verified on a printed part".into(),
            );
        }
        _ => {
            ok = false;
            notes.push(format!(
                "ERROR h/t = {:.2} is under {QIU_RATIO}: the beams spring back instead of staying on the far side; raise the rise h to at least {} mm or thin the beams",
                q,
                fmt(QIU_RATIO * t)
            ));
        }
    }
    // Strain over the travel that was run (and over a full snap, for the record).
    let (lo, hi) = (span.0 * mm, span.1 * mm);
    let mut strain = 0.0f64;
    let mut full = 0.0f64;
    for i in 0..c.d.len() {
        if c.d[i] >= lo - 1e-9 && c.d[i] <= hi + 1e-9 {
            strain = strain.max(c.strain[i]);
        }
        if c.d[i] >= 0.0 && c.d[i] <= d2.unwrap_or(2.0 * h) {
            full = full.max(c.strain[i]);
        }
    }
    let safe = (0..c.d.len())
        .filter(|&i| c.d[i] >= 0.0)
        .take_while(|&i| c.strain[i] <= mat.strain_limit)
        .last()
        .map(|i| c.d[i])
        .unwrap_or(0.0);
    notes.push(format!(
        "strain through a full snap {:.2}% (limit {:.1}% for {}; 2π²·t·h/l² = {:.2}%)",
        full * 100.0,
        mat.strain_limit * 100.0,
        mat.id,
        2.0 * PI * PI * t * h / (l * l) * 100.0
    ));
    if full > mat.strain_limit && strain <= mat.strain_limit {
        notes.push(format!(
            "ERROR a full snap overstrains the beams ({:.2}% > {:.1}%): lengthen them or lower h",
            full * 100.0,
            mat.strain_limit * 100.0
        ));
        ok = false;
    }
    if mat.id == "pla" {
        notes.push(
            "PLA creeps: held on the far side the beams relax and the switch weakens; use PETG, PP or nylon"
                .into(),
        );
    }
    notes.extend(clearance(m, s, b, (lo / mm, hi / mm), print_gap));
    if notes.iter().any(|n| n.starts_with("ERROR")) {
        ok = false;
    }
    let peak = (0..c.d.len())
        .filter(|&i| c.d[i] >= lo - 1e-9 && c.d[i] <= hi + 1e-9)
        .fold(0.0f64, |a, i| a.max(c.f[i].abs()))
        * nb;
    let k0 =
        c.d.iter()
            .position(|&d| d > 0.0)
            .map(|i| nb * c.f[i] / c.d[i])
            .unwrap_or(0.0);
    SpringReport {
        name: s.name.clone(),
        kind: "bistable switch".into(),
        material: mat.id.into(),
        stiffness: k0,
        unit: "mm".into(),
        travel: [lo, hi],
        peak_load: peak,
        strain,
        strain_limit: mat.strain_limit,
        safe,
        ok,
        notes,
    }
}

/// The beams must clear the frame (and the shuttle away from where they join it) all along
/// the travel, by the print gap.
fn clearance(m: &Mechanism, s: &Spring, b: &Model, span: (f64, f64), gap: f64) -> Vec<String> {
    let mut out = Vec::new();
    let n = b.along.cross(b.dir).normalized();
    let plane = Plane::new(b.at, n);
    let id = Rigid::IDENTITY;
    let frame = s.a.map(|i| section(&m.bodies[i].mesh, &id, &plane));
    let shuttle = s.b.map(|i| section(&m.bodies[i].mesh, &id, &plane));
    let t = s.decl.t;
    // How far the shuttle reaches along the beams (the beams join it inside that).
    let hold = shuttle.as_deref().map(|sh| {
        sh.iter()
            .flat_map(|s| [s.0, s.1])
            .filter(|p| {
                let q = plane.to3(*p);
                (sub(q, b.at).dot(b.dir)).abs() <= 0.5 * (b.n as f64 - 1.0) * b.spacing + t
            })
            .map(|p| (plane.to3(p).dot(b.along) - b.at.dot(b.along)).abs())
            .fold(0.0f64, f64::max)
    });
    let mut worst: Option<(f64, f64, &str)> = None;
    for i in 0..=16 {
        let d = span.0 + (span.1 - span.0) * i as f64 / 16.0;
        let lines = b.lines(d, 0.0, 48);
        for line in &lines {
            for p in line {
                let x = sub(*p, b.at).dot(b.along);
                let from_end = 0.5 * b.l - x.abs();
                let q = plane.to2(*p);
                if from_end > t + gap {
                    if let Some(f) = &frame {
                        let dist = f
                            .iter()
                            .map(|s| point_seg(q, s.0, s.1))
                            .fold(f64::INFINITY, f64::min);
                        let clear = dist - 0.5 * t;
                        if worst.is_none_or(|w| clear < w.0) {
                            worst = Some((clear, d, "frame"));
                        }
                    }
                }
                if let (Some(sh), Some(hold)) = (&shuttle, hold) {
                    if x.abs() > hold + t + gap {
                        let shift = mul(b.dir, d);
                        let qq = plane.to2(sub(*p, shift));
                        let dist = sh
                            .iter()
                            .map(|s| point_seg(qq, s.0, s.1))
                            .fold(f64::INFINITY, f64::min);
                        let clear = dist - 0.5 * t;
                        if worst.is_none_or(|w| clear < w.0) {
                            worst = Some((clear, d, "shuttle"));
                        }
                    }
                }
            }
        }
    }
    if let Some((clear, d, what)) = worst {
        if clear < 0.9 * gap {
            out.push(format!(
                "ERROR the beams come within {} mm of the {what} at {} mm of travel (need the {} mm print gap): widen the window around them",
                fmt(clear.max(0.0) * m.unit_mm),
                fmt(d * m.unit_mm),
                fmt(gap * m.unit_mm)
            ));
        } else {
            out.push(format!(
                "beams clear the frame and shuttle by {} mm or more along the travel",
                fmt(clear * m.unit_mm)
            ));
        }
    }
    out
}
