//! Compliant elements: flexure hinges, blade slides and printed springs.
//!
//! Each element is drawn two ways: as rigid pieces that follow the mechanism (animation and
//! filmstrips), and as solids in the modelled pose that are unioned with the parts they join
//! (printing). Stiffness formulas use millimetres, newtons and MPa.

use crate::decl::{BladeSpec, JointKind, SpringShape};
use crate::mechanism::{Mechanism, Spring};
use crate::parts::{flexure_frame, flexure_slices, frame_rigid};
use crate::rigid::{add, mul, perpendicular, sub, transformed, Rigid};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_box, make_extrude_2d};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// How far a web or strip reaches into the parts it joins, so the print union is solid.
pub fn extend_len(t: f64, l: f64) -> f64 {
    (2.0 * t).min(0.5 * l).max(1e-6)
}

/// Planar zigzag spring between two points. Vertices alternate either side of the line from A
/// to B; every bend keeps its length as the spring stretches, so pieces stay rigid.
#[derive(Debug, Clone)]
pub struct Zigzag {
    pub a: Vec3,
    pub u: Vec3,
    pub v: Vec3,
    pub n: Vec3,
    pub len: f64,
    pub coils: usize,
    pub width: f64,
    /// Length of one full bend (vertex to vertex).
    pub seg: f64,
}

impl Zigzag {
    pub fn new(
        at_a: Vec3,
        at_b: Vec3,
        coils: usize,
        width: f64,
        normal: Option<Vec3>,
    ) -> Result<Self, String> {
        let d = sub(at_b, at_a);
        let len = d.len();
        if len < 1e-9 {
            return Err("the spring's ends coincide".into());
        }
        if !(1..=200).contains(&coils) {
            return Err(format!("coils must be in 1..=200 (got {coils})"));
        }
        if width.is_nan() || width <= 0.0 {
            return Err(format!("width must be > 0 (got {width})"));
        }
        let u = mul(d, 1.0 / len);
        let n0 = normal.unwrap_or(if u.z.abs() < 0.9 { Vec3::Z } else { Vec3::X });
        let n = sub(n0, mul(u, n0.dot(u)));
        if n.len() < 1e-6 {
            return Err("the spring's normal runs along the spring".into());
        }
        let n = n.normalized();
        let p = len / coils as f64;
        Ok(Self {
            a: at_a,
            u,
            v: n.cross(u),
            n,
            len,
            coils,
            width,
            seg: (p * p + width * width).sqrt(),
        })
    }

    /// In-plane vertices (along A→B, sideways) when the ends are `len` apart.
    pub fn vertices(&self, len: f64) -> Vec<(f64, f64)> {
        let p = len / self.coils as f64;
        let w = (self.seg * self.seg - p * p).max(0.0).sqrt();
        let mut out = vec![(0.0, 0.0)];
        for k in 1..=self.coils {
            let y = if k % 2 == 1 { 0.5 * w } else { -0.5 * w };
            out.push(((k as f64 - 0.5) * p, y));
        }
        out.push((len, 0.0));
        out
    }

    /// Axial stiffness in N/mm. Each bend is a guided beam: compliance w²ℓ / (E h t³); the two
    /// half bends at the ends add a quarter of one.
    pub fn stiffness(&self, mm: f64, e_mpa: f64, t: f64, h: f64) -> f64 {
        let (w, l, t, h) = (self.width * mm, self.seg * mm, t * mm, h * mm);
        let c = w * w * l / (e_mpa * h * t.powi(3));
        1.0 / ((self.coils as f64 - 0.75) * c)
    }

    /// Bending stress (MPa) per newton of spring force.
    pub fn stress_per_n(&self, mm: f64, t: f64, h: f64) -> f64 {
        3.0 * self.width * mm / (h * mm * (t * mm).powi(2))
    }

    /// End-to-end length at which the strip pulls straight.
    pub fn straight_len(&self) -> f64 {
        self.coils as f64 * self.seg
    }
}

/// Flat Archimedean spiral (clock spring) from `r_in` to `r_out`.
#[derive(Debug, Clone)]
pub struct Spiral {
    pub c: Vec3,
    pub e: Vec3,
    pub u0: Vec3,
    pub v0: Vec3,
    pub r_in: f64,
    pub r_out: f64,
    pub turns: f64,
}

impl Spiral {
    pub fn new(
        at: Vec3,
        axis: Vec3,
        r_in: f64,
        r_out: f64,
        turns: f64,
        start_deg: f64,
    ) -> Result<Self, String> {
        if !(r_in > 0.0 && r_out > r_in) {
            return Err(format!(
                "spiral needs 0 < r_in < r_out (got {r_in}, {r_out})"
            ));
        }
        if !(0.25..=50.0).contains(&turns) {
            return Err(format!("turns must be in 0.25..=50 (got {turns})"));
        }
        let e = axis.normalized();
        let p = perpendicular(e);
        let a = start_deg.to_radians();
        let u0 = add(mul(p, a.cos()), mul(e.cross(p), a.sin()));
        Ok(Self {
            c: at,
            e,
            u0,
            v0: e.cross(u0),
            r_in,
            r_out,
            turns,
        })
    }

    /// Distance between neighbouring coils, centre to centre.
    pub fn pitch(&self) -> f64 {
        (self.r_out - self.r_in) / self.turns
    }

    /// In-plane points (x, y) and the arc fraction from the hub at each.
    pub fn polyline(&self) -> Vec<(f64, f64, f64)> {
        let n = ((self.turns * 64.0).ceil() as usize).max(8);
        let span = 2.0 * PI * self.turns;
        let pts: Vec<(f64, f64)> = (0..=n)
            .map(|i| {
                let phi = span * i as f64 / n as f64;
                let r = self.r_in + (self.r_out - self.r_in) * i as f64 / n as f64;
                (r * phi.cos(), r * phi.sin())
            })
            .collect();
        let mut acc = vec![0.0];
        for w in pts.windows(2) {
            let d = (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1);
            acc.push(acc.last().copied().unwrap_or(0.0) + d);
        }
        let total = acc.last().copied().unwrap_or(1.0).max(1e-12);
        pts.into_iter()
            .zip(acc)
            .map(|((x, y), s)| (x, y, s / total))
            .collect()
    }

    pub fn arc_len(&self) -> f64 {
        let p = self.polyline();
        p.windows(2)
            .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
            .sum()
    }

    /// Torsional stiffness in N·mm per radian: E I / L.
    pub fn stiffness(&self, mm: f64, e_mpa: f64, t: f64, h: f64) -> f64 {
        e_mpa * h * mm * (t * mm).powi(3) / (12.0 * self.arc_len() * mm)
    }

    fn to3(&self, x: f64, y: f64) -> Vec3 {
        add(self.c, add(mul(self.u0, x), mul(self.v0, y)))
    }
}

/// Outline of a strip of width `t` along a polyline, mitred at the bends (CCW).
pub fn strip_outline(pts: &[(f64, f64)], t: f64) -> Vec<(f64, f64)> {
    let n = pts.len();
    let dir = |i: usize, j: usize| {
        let (dx, dy) = (pts[j].0 - pts[i].0, pts[j].1 - pts[i].1);
        let l = dx.hypot(dy).max(1e-12);
        (dx / l, dy / l)
    };
    let mut left = Vec::with_capacity(n);
    let mut right = Vec::with_capacity(n);
    for (i, p) in pts.iter().enumerate() {
        let d0 = if i == 0 { dir(0, 1) } else { dir(i - 1, i) };
        let d1 = if i + 1 == n {
            dir(n - 2, n - 1)
        } else {
            dir(i, i + 1)
        };
        let (n0, n1) = ((-d0.1, d0.0), (-d1.1, d1.0));
        let (mx, my) = (n0.0 + n1.0, n0.1 + n1.1);
        let ml = mx.hypot(my);
        let (mx, my) = if ml < 1e-9 { n0 } else { (mx / ml, my / ml) };
        let k = 0.5 * t / (mx * n0.0 + my * n0.1).max(0.25);
        left.push((p.0 + mx * k, p.1 + my * k));
        right.push((p.0 - mx * k, p.1 - my * k));
    }
    let mut out = left;
    out.extend(right.into_iter().rev());
    let area: f64 = out
        .iter()
        .zip(out.iter().cycle().skip(1))
        .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
        .sum();
    if area < 0.0 {
        out.reverse();
    }
    out
}

/// A strip along `pts` in the frame (origin, ex, ey), `h` tall along ex × ey.
fn strip_solid(
    pts: &[(f64, f64)],
    t: f64,
    h: f64,
    origin: Vec3,
    ex: Vec3,
    ey: Vec3,
) -> Result<PolyMesh, String> {
    let outline = strip_outline(pts, t);
    let m = make_extrude_2d(&outline, -0.5 * h, 0.5 * h, 1)?;
    Ok(transformed(&m, &frame_rigid(origin, ex, ey, ex.cross(ey))))
}

/// A straight piece from `p0` to `p1`, `t` thick in-plane and `h` tall along `n`.
fn bar(p0: Vec3, p1: Vec3, n: Vec3, t: f64, h: f64) -> (PolyMesh, Rigid) {
    let d = sub(p1, p0);
    let l = d.len().max(1e-9);
    let e1 = mul(d, 1.0 / l);
    let e2 = sub(n, mul(e1, n.dot(e1))).normalized();
    let fr = frame_rigid(mul(add(p0, p1), 0.5), e1, e2, e1.cross(e2));
    (make_box(l + t, h, t, 1), fr)
}

fn frame_of(p0: Vec3, p1: Vec3, n: Vec3) -> Rigid {
    let d = sub(p1, p0);
    let e1 = d.normalized();
    let e2 = sub(n, mul(e1, n.dot(e1))).normalized();
    frame_rigid(mul(add(p0, p1), 0.5), e1, e2, e1.cross(e2))
}

#[derive(Debug, Clone)]
enum Kind {
    /// Flexure hinge: piece i turns by `fracs[i]` of the joint angle.
    Hinge { joint: usize, fracs: Vec<f64> },
    /// Blade slide: each piece is at fraction `f` along its blade, with its centre.
    Blade {
        joint: usize,
        e3: Vec3,
        len: f64,
        pieces: Vec<(f64, Vec3)>,
    },
    Zigzag {
        spring: usize,
        z: Zigzag,
        ext: f64,
        rest: Vec<Rigid>,
    },
    /// Spiral: arc fraction from the hub of each piece.
    Spiral {
        spring: usize,
        c: Vec3,
        e: Vec3,
        fracs: Vec<f64>,
    },
    /// Bistable beams: pieces follow `printed::bistable` shapes; `n` is the height direction.
    Bistable {
        spring: usize,
        n: Vec3,
        rest: Vec<Rigid>,
    },
}

/// One compliant element, ready to draw and print.
#[derive(Debug, Clone)]
pub struct Element {
    pub name: String,
    pub parent: Option<usize>,
    pub child: Option<usize>,
    /// Pieces in the modelled pose, for animation.
    pub pieces: Vec<PolyMesh>,
    /// Solids in the modelled pose, unioned with `parent` and `child` for printing.
    pub solids: Vec<PolyMesh>,
    kind: Kind,
}

/// Blade frame: (e1 along the blades, e2 travel axis, e3 across the blades), blade offsets.
pub fn blade_layout(m: &Mechanism, ji: usize, spec: &BladeSpec) -> (Vec3, Vec3, Vec3, Vec<f64>) {
    let j = &m.joints[ji];
    let dir = spec
        .dir
        .unwrap_or_else(|| sub(m.bodies[j.child].aabb.center(), j.at));
    let (e1, e2, e3) = flexure_frame(j.axis, dir);
    let spacing = spec.spacing.unwrap_or_else(|| {
        let bb = &m.bodies[j.child].aabb;
        let ext = (0..8)
            .map(|i| {
                Vec3::new(
                    if i & 1 == 0 { bb.min.x } else { bb.max.x },
                    if i & 2 == 0 { bb.min.y } else { bb.max.y },
                    if i & 4 == 0 { bb.min.z } else { bb.max.z },
                )
                .dot(e2)
            })
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                (lo.min(x), hi.max(x))
            });
        0.8 * (ext.1 - ext.0)
    });
    let offs = if spec.n <= 1 {
        vec![0.0]
    } else {
        (0..spec.n)
            .map(|k| (k as f64 / (spec.n - 1) as f64 - 0.5) * spacing)
            .collect()
    };
    (e1, e2, e3, offs)
}

pub fn elements(m: &Mechanism) -> Result<Vec<Element>, String> {
    let mut out = Vec::new();
    for (ji, j) in m.joints.iter().enumerate() {
        match &j.kind {
            JointKind::Flexure(spec) => {
                let dir = spec
                    .dir
                    .unwrap_or_else(|| sub(m.bodies[j.child].aabb.center(), j.at));
                let (e1, e2, e3) = flexure_frame(j.axis, dir);
                let ext = extend_len(spec.t, spec.l);
                let sl = flexure_slices(
                    j.at,
                    j.axis,
                    e1,
                    spec.l,
                    spec.w,
                    spec.t,
                    spec.slices,
                    ext,
                    1,
                );
                let web = make_box(spec.l + 2.0 * ext, spec.w, spec.t, 1);
                out.push(Element {
                    name: j.name.clone(),
                    parent: j.parent,
                    child: Some(j.child),
                    pieces: sl.iter().map(|(p, _)| p.clone()).collect(),
                    solids: vec![transformed(&web, &frame_rigid(j.at, e1, e2, e3))],
                    kind: Kind::Hinge {
                        joint: ji,
                        fracs: sl.iter().map(|(_, f)| *f).collect(),
                    },
                });
            }
            JointKind::BladeSlide(spec) => {
                let (e1, e2, e3, offs) = blade_layout(m, ji, spec);
                let ext = extend_len(spec.t, spec.l);
                let seg = spec.l / spec.slices as f64;
                let mut pieces = Vec::new();
                let mut info = Vec::new();
                let mut solids = Vec::new();
                for off in &offs {
                    let base = add(j.at, add(mul(e2, *off), mul(e1, -0.5 * spec.l)));
                    for i in 0..spec.slices {
                        let mut a = seg * i as f64;
                        let mut b = a + seg;
                        if i == 0 {
                            a -= ext;
                        }
                        if i + 1 == spec.slices {
                            b += ext;
                        }
                        let c = add(base, mul(e1, 0.5 * (a + b)));
                        let bx = make_box(b - a, spec.t, spec.w, 1);
                        pieces.push(transformed(&bx, &frame_rigid(c, e1, e2, e3)));
                        info.push(((i as f64 + 0.5) / spec.slices as f64, c));
                    }
                    let whole = make_box(spec.l + 2.0 * ext, spec.t, spec.w, 1);
                    let c = add(base, mul(e1, 0.5 * spec.l));
                    solids.push(transformed(&whole, &frame_rigid(c, e1, e2, e3)));
                }
                out.push(Element {
                    name: j.name.clone(),
                    parent: j.parent,
                    child: Some(j.child),
                    pieces,
                    solids,
                    kind: Kind::Blade {
                        joint: ji,
                        e3,
                        len: spec.l,
                        pieces: info,
                    },
                });
            }
            _ => {}
        }
    }
    for (si, s) in m.springs.iter().enumerate() {
        out.push(spring_element(si, s)?);
    }
    Ok(out)
}

fn spring_element(si: usize, s: &Spring) -> Result<Element, String> {
    let (t, h) = (s.decl.t, s.decl.h);
    match &s.decl.shape {
        SpringShape::Zigzag {
            at_a,
            at_b,
            coils,
            width,
            normal,
        } => {
            let z = Zigzag::new(*at_a, *at_b, *coils, *width, *normal)?;
            let ext = extend_len(t, z.len);
            let mut pts2 = vec![(-ext, 0.0)];
            pts2.extend(z.vertices(z.len));
            pts2.push((z.len + ext, 0.0));
            let p3: Vec<Vec3> = pts2
                .iter()
                .map(|&(x, y)| add(z.a, add(mul(z.u, x), mul(z.v, y))))
                .collect();
            let mut pieces = Vec::new();
            let mut rest = Vec::new();
            for w in p3.windows(2) {
                let (mesh, fr) = bar(w[0], w[1], z.n, t, h);
                pieces.push(transformed(&mesh, &fr));
                rest.push(fr);
            }
            let solid = strip_solid(&pts2, t, h, z.a, z.u, z.v)?;
            Ok(Element {
                name: s.name.clone(),
                parent: s.a,
                child: s.b,
                pieces,
                solids: vec![solid],
                kind: Kind::Zigzag {
                    spring: si,
                    z,
                    ext,
                    rest,
                },
            })
        }
        SpringShape::Spiral {
            at,
            axis,
            r_in,
            r_out,
            turns,
            start_deg,
        } => {
            let sp = Spiral::new(*at, *axis, *r_in, *r_out, *turns, *start_deg)?;
            if sp.pitch() <= t {
                return Err(format!(
                    "spring '{}': coils {:.3} apart are no wider than the strip ({t}); use fewer turns or a thinner strip",
                    s.name,
                    sp.pitch()
                ));
            }
            let ext = extend_len(t, sp.r_in);
            let line = sp.polyline();
            let (x0, y0) = (line[0].0, line[0].1);
            let r0 = x0.hypot(y0);
            let last = line[line.len() - 1];
            let r1 = last.0.hypot(last.1);
            let mut pts: Vec<(f64, f64, f64)> =
                vec![(x0 * (r0 - ext) / r0, y0 * (r0 - ext) / r0, 0.0)];
            pts.extend(line.iter().copied());
            pts.push((last.0 * (r1 + ext) / r1, last.1 * (r1 + ext) / r1, 1.0));
            let mut pieces = Vec::new();
            let mut fracs = Vec::new();
            for w in pts.windows(2) {
                let (mesh, fr) = bar(sp.to3(w[0].0, w[0].1), sp.to3(w[1].0, w[1].1), sp.e, t, h);
                pieces.push(transformed(&mesh, &fr));
                fracs.push(0.5 * (w[0].2 + w[1].2));
            }
            let flat: Vec<(f64, f64)> = pts.iter().map(|p| (p.0, p.1)).collect();
            let solid = strip_solid(&flat, t, h, sp.c, sp.u0, sp.v0)?;
            Ok(Element {
                name: s.name.clone(),
                parent: s.a,
                child: s.b,
                pieces,
                solids: vec![solid],
                kind: Kind::Spiral {
                    spring: si,
                    c: sp.c,
                    e: sp.e,
                    fracs,
                },
            })
        }
        SpringShape::Bistable { .. } => {
            let n = crate::printed::bistable::normal(s);
            let mut pieces = Vec::new();
            let mut rest = Vec::new();
            for line in crate::printed::bistable::lines(s, 0.0) {
                for w in line.windows(2) {
                    let (mesh, fr) = bar(w[0], w[1], n, t, h);
                    pieces.push(transformed(&mesh, &fr));
                    rest.push(fr);
                }
            }
            Ok(Element {
                name: s.name.clone(),
                parent: s.a,
                child: s.b,
                pieces,
                solids: crate::printed::bistable::solids(s)?,
                kind: Kind::Bistable {
                    spring: si,
                    n,
                    rest,
                },
            })
        }
    }
}

impl Element {
    /// World transform of each piece for body transforms `t`, joint values `vals` and spring
    /// values `springs` (unwrapped torsion angles).
    pub fn poses(&self, m: &Mechanism, t: &[Rigid], vals: &[f64], springs: &[f64]) -> Vec<Rigid> {
        let body = |b: Option<usize>| b.map(|b| t[b]).unwrap_or(Rigid::IDENTITY);
        match &self.kind {
            Kind::Hinge { joint, fracs } => {
                let j = &m.joints[*joint];
                let tp = body(j.parent);
                fracs
                    .iter()
                    .map(|f| tp.then_after(&Rigid::about_axis(j.at, j.axis, f * vals[*joint])))
                    .collect()
            }
            Kind::Blade {
                joint,
                e3,
                len,
                pieces,
            } => {
                let j = &m.joints[*joint];
                let tp = body(j.parent);
                let d = vals[*joint];
                let ax = j.axis.normalized();
                pieces
                    .iter()
                    .map(|&(f, c)| {
                        let y = d * (3.0 * f * f - 2.0 * f * f * f);
                        let slope = 6.0 * d * (f - f * f) / len;
                        let bend = Rigid::about_axis(c, *e3, -slope.atan());
                        tp.then_after(&Rigid::translation(mul(ax, y)).then_after(&bend))
                    })
                    .collect()
            }
            Kind::Zigzag {
                spring,
                z,
                ext,
                rest,
            } => {
                let s = &m.springs[*spring];
                let (ta, tb) = (body(s.a), body(s.b));
                let SpringShape::Zigzag { at_a, at_b, .. } = &s.decl.shape else {
                    return Vec::new();
                };
                let (a, b) = (ta.apply(*at_a), tb.apply(*at_b));
                let d = sub(b, a);
                let len = d.len().max(1e-9);
                let u = mul(d, 1.0 / len);
                let n0 = ta.rotate(z.n);
                let mut n = sub(n0, mul(u, n0.dot(u)));
                if n.len() < 1e-6 {
                    n = perpendicular(u);
                }
                let n = n.normalized();
                let v = n.cross(u);
                let mut pts = vec![(-ext, 0.0)];
                pts.extend(z.vertices(len));
                pts.push((len + ext, 0.0));
                let p3: Vec<Vec3> = pts
                    .iter()
                    .map(|&(x, y)| add(a, add(mul(u, x), mul(v, y))))
                    .collect();
                p3.windows(2)
                    .zip(rest)
                    .map(|(w, r0)| frame_of(w[0], w[1], n).then_after(&r0.inverse()))
                    .collect()
            }
            Kind::Spiral {
                spring,
                c,
                e,
                fracs,
            } => {
                let s = &m.springs[*spring];
                let tb = body(s.b);
                let th = springs.get(*spring).copied().unwrap_or(0.0);
                fracs
                    .iter()
                    .map(|f| tb.then_after(&Rigid::about_axis(*c, *e, th * (1.0 - f))))
                    .collect()
            }
            Kind::Bistable { spring, n, rest } => {
                let s = &m.springs[*spring];
                let ta = body(s.a);
                let d = springs.get(*spring).copied().unwrap_or(0.0);
                let n = ta.rotate(*n);
                crate::printed::bistable::lines(s, d)
                    .iter()
                    .flat_map(|l| l.windows(2).map(|w| (ta.apply(w[0]), ta.apply(w[1]))))
                    .zip(rest)
                    .map(|((p0, p1), r0)| frame_of(p0, p1, n).then_after(&r0.inverse()))
                    .collect()
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid::v;

    #[test]
    fn zigzag_keeps_its_bends() {
        let z = Zigzag::new(v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), 6, 8.0, None).expect("zigzag");
        let a = z.vertices(30.0);
        let b = z.vertices(36.0);
        let seg = |p: &[(f64, f64)], i: usize| (p[i + 1].0 - p[i].0).hypot(p[i + 1].1 - p[i].1);
        for i in 0..a.len() - 1 {
            assert!((seg(&a, i) - seg(&b, i)).abs() < 1e-9);
        }
        // PETG, 0.8 x 4 strip, bends 9.43 long: 1 / (5.25 * 64 * 9.43 / (2100 * 4 * 0.512)).
        let k = z.stiffness(1.0, 2100.0, 0.8, 4.0);
        assert!((k - 1.3568).abs() < 1e-3, "k = {k}");
    }

    #[test]
    fn strip_outline_is_ccw_and_closed() {
        let pts = [(0.0, 0.0), (5.0, 3.0), (10.0, 0.0)];
        let o = strip_outline(&pts, 1.0);
        assert_eq!(o.len(), 6);
        let area: f64 = o
            .iter()
            .zip(o.iter().cycle().skip(1))
            .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
            .sum();
        assert!(area > 0.0);
    }
}
