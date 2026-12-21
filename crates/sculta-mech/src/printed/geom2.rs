//! Plane geometry for printed parts: outlines, sections of meshes, segment clearances, part
//! placement recovered from a tagged reference face, and the face tags that carry a part's
//! design data through moves and booleans.

use crate::rigid::{add, mul, perpendicular, sub, Rigid};
use sculta_core::math::Vec3;
use sculta_core::PolyMesh;
use std::collections::HashMap;
use std::f64::consts::PI;

pub type P2 = (f64, f64);

pub fn p_add(a: P2, b: P2) -> P2 {
    (a.0 + b.0, a.1 + b.1)
}

pub fn p_sub(a: P2, b: P2) -> P2 {
    (a.0 - b.0, a.1 - b.1)
}

pub fn p_mul(a: P2, s: f64) -> P2 {
    (a.0 * s, a.1 * s)
}

pub fn p_dot(a: P2, b: P2) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

pub fn p_cross(a: P2, b: P2) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

pub fn p_len(a: P2) -> f64 {
    a.0.hypot(a.1)
}

pub fn p_unit(a: P2) -> P2 {
    let l = p_len(a).max(1e-300);
    (a.0 / l, a.1 / l)
}

/// `a` turned a quarter turn counter-clockwise.
pub fn p_perp(a: P2) -> P2 {
    (-a.1, a.0)
}

pub fn polar(r: f64, a: f64) -> P2 {
    (r * a.cos(), r * a.sin())
}

/// `p` turned by `ang` radians (counter-clockwise) about `c`.
pub fn p_rot(p: P2, c: P2, ang: f64) -> P2 {
    let (s, co) = ang.sin_cos();
    let d = p_sub(p, c);
    (c.0 + co * d.0 - s * d.1, c.1 + s * d.0 + co * d.1)
}

/// Twice the signed area (positive when counter-clockwise).
pub fn area2(pts: &[P2]) -> f64 {
    pts.iter()
        .zip(pts.iter().cycle().skip(1))
        .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
        .sum()
}

pub fn ccw(mut pts: Vec<P2>) -> Vec<P2> {
    if area2(&pts) < 0.0 {
        pts.reverse();
    }
    pts
}

/// Points sampled along a circular arc of radius `r` about `c` from angle `a0` to `a1`,
/// both ends included, at most `step` radians apart.
pub fn arc(c: P2, r: f64, a0: f64, a1: f64, step: f64) -> Vec<P2> {
    let n = (((a1 - a0).abs() / step.max(1e-3)).ceil() as usize).max(1);
    (0..=n)
        .map(|i| p_add(c, polar(r, a0 + (a1 - a0) * i as f64 / n as f64)))
        .collect()
}

/// Circle outline with `n` points.
pub fn circle(c: P2, r: f64, n: usize) -> Vec<P2> {
    (0..n)
        .map(|i| p_add(c, polar(r, 2.0 * PI * i as f64 / n as f64)))
        .collect()
}

/// Intersection of the lines `p + s d` and `q + t e` (None when parallel).
pub fn line_hit(p: P2, d: P2, q: P2, e: P2) -> Option<P2> {
    let den = p_cross(d, e);
    if den.abs() < 1e-14 {
        return None;
    }
    let s = p_cross(p_sub(q, p), e) / den;
    Some(p_add(p, p_mul(d, s)))
}

/// Distance from `p` to the segment `a`–`b`.
pub fn point_seg(p: P2, a: P2, b: P2) -> f64 {
    let ab = p_sub(b, a);
    let l2 = p_dot(ab, ab);
    let t = if l2 > 0.0 {
        (p_dot(p_sub(p, a), ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    p_len(p_sub(p, p_add(a, p_mul(ab, t))))
}

/// Distance between two segments (0 when they cross).
pub fn seg_seg(a0: P2, a1: P2, b0: P2, b1: P2) -> f64 {
    let d1 = p_cross(p_sub(a1, a0), p_sub(b0, a0));
    let d2 = p_cross(p_sub(a1, a0), p_sub(b1, a0));
    let d3 = p_cross(p_sub(b1, b0), p_sub(a0, b0));
    let d4 = p_cross(p_sub(b1, b0), p_sub(a1, b0));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return 0.0;
    }
    point_seg(a0, b0, b1)
        .min(point_seg(a1, b0, b1))
        .min(point_seg(b0, a0, a1))
        .min(point_seg(b1, a0, a1))
}

/// Whether `p` lies inside the closed polygon `poly` (even-odd rule).
pub fn inside(p: P2, poly: &[P2]) -> bool {
    let mut c = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.1 > p.1) != (b.1 > p.1) {
            let x = a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1);
            if p.0 < x {
                c = !c;
            }
        }
    }
    c
}

/// Convex hull (counter-clockwise, no repeated end point).
pub fn hull(pts: &[P2]) -> Vec<P2> {
    let mut p: Vec<P2> = pts.to_vec();
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    p.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12);
    if p.len() < 3 {
        return p;
    }
    let mut lower: Vec<P2> = Vec::new();
    for &q in &p {
        while lower.len() >= 2
            && p_cross(
                p_sub(lower[lower.len() - 1], lower[lower.len() - 2]),
                p_sub(q, lower[lower.len() - 2]),
            ) <= 0.0
        {
            lower.pop();
        }
        lower.push(q);
    }
    let mut upper: Vec<P2> = Vec::new();
    for &q in p.iter().rev() {
        while upper.len() >= 2
            && p_cross(
                p_sub(upper[upper.len() - 1], upper[upper.len() - 2]),
                p_sub(q, upper[upper.len() - 2]),
            ) <= 0.0
        {
            upper.pop();
        }
        upper.push(q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// A convex counter-clockwise polygon grown outward by `d` (sharp corners rounded with arcs).
pub fn grow_convex(poly: &[P2], d: f64) -> Vec<P2> {
    let n = poly.len();
    let mut out = Vec::new();
    for i in 0..n {
        let (a, b, c) = (poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]);
        let n0 = p_unit((b.1 - a.1, a.0 - b.0));
        let n1 = p_unit((c.1 - b.1, b.0 - c.0));
        let a0 = n0.1.atan2(n0.0);
        let mut a1 = n1.1.atan2(n1.0);
        while a1 < a0 {
            a1 += 2.0 * PI;
        }
        out.extend(arc(b, d, a0, a1, 0.3));
    }
    out
}

/// The part of convex polygon `poly` on the side of the line through `p` that `n` points to.
pub fn clip(poly: &[P2], p: P2, n: P2) -> Vec<P2> {
    let side = |q: P2| p_dot(p_sub(q, p), n);
    let mut out = Vec::new();
    let k = poly.len();
    for i in 0..k {
        let (a, b) = (poly[i], poly[(i + 1) % k]);
        let (sa, sb) = (side(a), side(b));
        if sa >= 0.0 {
            out.push(a);
        }
        if (sa >= 0.0) != (sb >= 0.0) {
            let t = sa / (sa - sb);
            out.push(p_add(a, p_mul(p_sub(b, a), t)));
        }
    }
    out
}

/// Drop points closer than `eps` to the previous one (and the closing duplicate).
pub fn tidy(pts: Vec<P2>, eps: f64) -> Vec<P2> {
    let mut out: Vec<P2> = Vec::with_capacity(pts.len());
    for p in pts {
        if out.last().is_none_or(|q| p_len(p_sub(p, *q)) > eps) {
            out.push(p);
        }
    }
    while out.len() > 2 && p_len(p_sub(out[0], out[out.len() - 1])) <= eps {
        out.pop();
    }
    out
}

/// A plane with in-plane axes, for sections.
#[derive(Debug, Clone, Copy)]
pub struct Plane {
    pub o: Vec3,
    pub e1: Vec3,
    pub e2: Vec3,
    pub n: Vec3,
}

impl Plane {
    /// The plane through `o` normal to `n`.
    pub fn new(o: Vec3, n: Vec3) -> Self {
        let n = n.normalized();
        let e1 = perpendicular(n);
        Self {
            o,
            e1,
            e2: n.cross(e1),
            n,
        }
    }

    pub fn to2(&self, p: Vec3) -> P2 {
        let d = sub(p, self.o);
        (d.dot(self.e1), d.dot(self.e2))
    }

    pub fn dir2(&self, d: Vec3) -> P2 {
        (d.dot(self.e1), d.dot(self.e2))
    }

    pub fn to3(&self, p: P2) -> Vec3 {
        add(self.o, add(mul(self.e1, p.0), mul(self.e2, p.1)))
    }
}

pub type Seg = (P2, P2);

/// The section of `mesh` (moved by `x`) by `plane`, as loose segments in plane coordinates.
pub fn section(mesh: &PolyMesh, x: &Rigid, plane: &Plane) -> Vec<Seg> {
    let verts: Vec<Vec3> = mesh.verts.iter().map(|p| x.apply(*p)).collect();
    let h: Vec<f64> = verts
        .iter()
        .map(|p| sub(*p, plane.o).dot(plane.n))
        .collect();
    let mut out = Vec::new();
    for fi in 0..mesh.faces.len() {
        for [a, b, c] in mesh.triangulate_face(fi) {
            let ids = [a, b, c];
            let mut pts: Vec<Vec3> = Vec::with_capacity(2);
            for i in 0..3 {
                let (p, q) = (ids[i], ids[(i + 1) % 3]);
                let (hp, hq) = (h[p], h[q]);
                if (hp >= 0.0) != (hq >= 0.0) {
                    let t = hp / (hp - hq);
                    pts.push(add(verts[p], mul(sub(verts[q], verts[p]), t)));
                }
            }
            if pts.len() == 2 {
                out.push((plane.to2(pts[0]), plane.to2(pts[1])));
            }
        }
    }
    out
}

fn seg_box(s: &Seg) -> [f64; 4] {
    [
        s.0 .0.min(s.1 .0),
        s.0 .1.min(s.1 .1),
        s.0 .0.max(s.1 .0),
        s.0 .1.max(s.1 .1),
    ]
}

fn box_gap(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    let dx = (a[0] - b[2]).max(b[0] - a[2]).max(0.0);
    let dy = (a[1] - b[3]).max(b[1] - a[3]).max(0.0);
    dx.hypot(dy)
}

/// Smallest distance between two sets of segments, or `cap` if every pair is at least that
/// far apart (0 when they cross).
pub fn soup_gap(a: &[Seg], b: &[Seg], cap: f64) -> f64 {
    let ba: Vec<[f64; 4]> = a.iter().map(seg_box).collect();
    let mut all = [
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    ];
    for q in &ba {
        all = [
            all[0].min(q[0]),
            all[1].min(q[1]),
            all[2].max(q[2]),
            all[3].max(q[3]),
        ];
    }
    let mut best = cap;
    for s in b {
        let bs = seg_box(s);
        if box_gap(&bs, &all) >= best {
            continue;
        }
        for (t, bt) in a.iter().zip(&ba) {
            if box_gap(&bs, bt) >= best {
                continue;
            }
            let d = seg_seg(s.0, s.1, t.0, t.1);
            if d < best {
                best = d;
                if best <= 0.0 {
                    return 0.0;
                }
            }
        }
    }
    best
}

pub fn move_segs(segs: &[Seg], f: impl Fn(P2) -> P2) -> Vec<Seg> {
    segs.iter().map(|s| (f(s.0), f(s.1))).collect()
}

/// Segments of a closed outline.
pub fn outline_segs(poly: &[P2]) -> Vec<Seg> {
    (0..poly.len())
        .map(|i| (poly[i], poly[(i + 1) % poly.len()]))
        .collect()
}

/// Design data carried on a part's faces: `mech:<kind>{key=value;...}`.
pub fn encode(kind: &str, nums: &[(&str, f64)], strs: &[(&str, &str)]) -> String {
    let mut parts: Vec<String> = nums.iter().map(|(k, v)| format!("{k}={v}")).collect();
    parts.extend(strs.iter().map(|(k, v)| format!("{k}={v}")));
    format!("mech:{kind}{{{}}}", parts.join(";"))
}

/// Decoded design data.
#[derive(Debug, Clone, Default)]
pub struct Info {
    pub kind: String,
    pub vals: HashMap<String, String>,
}

impl Info {
    pub fn num(&self, k: &str) -> Option<f64> {
        self.vals.get(k).and_then(|v| v.parse().ok())
    }

    /// A number that must be there (the tag is written by this crate).
    pub fn get(&self, k: &str) -> Result<f64, String> {
        self.num(k)
            .ok_or_else(|| format!("{} data is missing '{k}' (rebuild the part)", self.kind))
    }

    pub fn str(&self, k: &str) -> Option<&str> {
        self.vals.get(k).map(String::as_str)
    }

    pub fn p2(&self, k: &str) -> Result<P2, String> {
        Ok((self.get(&format!("{k}x"))?, self.get(&format!("{k}y"))?))
    }

    pub fn v3(&self, k: &str) -> Result<Vec3, String> {
        Ok(Vec3::new(
            self.get(&format!("{k}x"))?,
            self.get(&format!("{k}y"))?,
            self.get(&format!("{k}z"))?,
        ))
    }
}

pub fn decode(tag: &str) -> Option<Info> {
    let rest = tag.strip_prefix("mech:")?;
    let open = rest.find('{')?;
    let body = rest[open + 1..].strip_suffix('}')?;
    let vals = body
        .split(';')
        .filter_map(|kv| {
            let (k, v) = kv.split_once('=')?;
            Some((k.to_string(), v.to_string()))
        })
        .collect();
    Some(Info {
        kind: rest[..open].to_string(),
        vals,
    })
}

/// The first design tag of `kind` on `mesh`.
pub fn find_info(mesh: &PolyMesh, kind: &str) -> Option<Info> {
    let prefix = format!("mech:{kind}{{");
    mesh.faces.iter().find_map(|f| {
        f.tags
            .iter()
            .find(|t| t.as_str().starts_with(&prefix))
            .and_then(|t| decode(t.as_str()))
    })
}

/// Any design tag on `mesh` (kind and data).
pub fn any_info(mesh: &PolyMesh) -> Option<Info> {
    mesh.faces.iter().find_map(|f| {
        f.tags
            .iter()
            .find(|t| t.as_str().starts_with("mech:") && t.as_str().ends_with('}'))
            .and_then(|t| decode(t.as_str()))
    })
}

/// Where a part built about the origin ended up: its local origin, the turn of its local X axis
/// (radians, about +Z) and the lowest Z of the reference face. Read from the faces tagged
/// `ref_tag`, which lie on the vertical plane through `la` and `lb` (local XY) with outward normal
/// `nl` when the part is unmoved.
pub fn locate(
    mesh: &PolyMesh,
    ref_tag: &str,
    la: P2,
    lb: P2,
    nl: P2,
) -> Result<(P2, f64, f64), String> {
    let mut pts: Vec<Vec3> = Vec::new();
    let mut normal = Vec3::ZERO;
    for (fi, f) in mesh.faces.iter().enumerate() {
        if f.tags.iter().any(|t| t.as_str() == ref_tag) {
            pts.extend(f.verts.iter().map(|&i| mesh.verts[i]));
            normal = add(normal, mesh.face_normal(fi));
        }
    }
    if pts.len() < 2 || normal.len() < 1e-12 {
        return Err("its reference face is gone (was it cut away?)".into());
    }
    let normal = normal.normalized();
    if normal.z.abs() > 1e-6 {
        return Err("it is not upright: keep its axis on Z (turn it only about Z)".into());
    }
    let zmin = pts.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let flat: Vec<P2> = pts.iter().map(|p| (p.x, p.y)).collect();
    // Farthest pair.
    let mut best = (0, 0, -1.0);
    for i in 0..flat.len() {
        for j in i + 1..flat.len() {
            let d = p_len(p_sub(flat[i], flat[j]));
            if d > best.2 {
                best = (i, j, d);
            }
        }
    }
    let want = p_len(p_sub(lb, la));
    if (best.2 - want).abs() > 1e-3 * want.max(1e-9) + 1e-9 {
        return Err(
            "its reference face was cut or scaled (rebuild it, then only move or turn it)".into(),
        );
    }
    let la_ang = (lb.1 - la.1).atan2(lb.0 - la.0);
    let nw = (normal.x, normal.y);
    for (wa, wb) in [(flat[best.0], flat[best.1]), (flat[best.1], flat[best.0])] {
        let th = (wb.1 - wa.1).atan2(wb.0 - wa.0) - la_ang;
        if p_dot(p_rot(nl, (0.0, 0.0), th), nw) > 0.9 {
            let c = p_sub(wa, p_rot(la, (0.0, 0.0), th));
            return Ok((c, th, zmin));
        }
    }
    Err("could not find where it was placed (keep its axis on Z)".into())
}

/// Tag the side faces that lie on the segment `a`–`b` with outward normal `n`.
pub fn tag_ref(mesh: &mut PolyMesh, a: P2, b: P2, n: P2, tag: &str) {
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

/// Is `p` inside the region bounded by the segment soup (even-odd ray cast)?
pub fn inside_segs(p: P2, segs: &[Seg]) -> bool {
    let mut odd = false;
    for s in segs {
        let (a, b) = (s.0, s.1);
        if (a.1 > p.1) != (b.1 > p.1) {
            let x = a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1);
            if x > p.0 {
                odd = !odd;
            }
        }
    }
    odd
}

/// Faces of a flat part built about the origin that tell where it was moved: `REF` on a side
/// face (segment `a`-`b`, outward normal `n` in local XY), `REF2` on a side face whose normal
/// `m` is not parallel to `n` (to catch a mirrored part).
pub const REF: &str = "mech:ref";
pub const REF2: &str = "mech:ref2";

/// A flat part's move from its local frame: turn `th` about +Z, then shift by `c` and `dz`.
#[derive(Debug, Clone, Copy)]
pub struct Placed {
    pub c: P2,
    pub th: f64,
    pub dz: f64,
}

impl Placed {
    pub fn p(&self, q: P2) -> P2 {
        p_add(self.c, p_rot(q, (0.0, 0.0), self.th))
    }

    pub fn d(&self, q: P2) -> P2 {
        p_rot(q, (0.0, 0.0), self.th)
    }
}

/// Tag a freshly built flat part (local frame, bottom on z = 0) so `place` can find it later.
pub fn tag_place(mesh: &mut PolyMesh, a: P2, b: P2, n: P2, m: (P2, P2, P2)) {
    tag_ref(mesh, a, b, n, REF);
    tag_ref(mesh, m.0, m.1, m.2, REF2);
}

/// Where a part tagged by `tag_place` is now; the reference data are read from `info`
/// (`ax ay bx by nx ny` and the second face's normal `mx my`).
pub fn place(mesh: &PolyMesh, info: &Info) -> Result<Placed, String> {
    let (a, b, n) = (info.p2("a")?, info.p2("b")?, info.p2("n")?);
    let (c, th, dz) = locate(mesh, REF, a, b, n)?;
    let mut sum = Vec3::ZERO;
    for (fi, f) in mesh.faces.iter().enumerate() {
        if f.tags.iter().any(|t| t.as_str() == REF2) {
            sum = add(sum, mesh.face_normal(fi));
        }
    }
    if sum.len() < 1e-12 {
        return Err("its reference face is gone (was it cut away?)".into());
    }
    let m = p_rot(info.p2("m")?, (0.0, 0.0), th);
    let s = sum.normalized();
    if p_dot((s.x, s.y), m) < 0.9 {
        return Err("it was mirrored: build it with flip=true instead of mirroring it".into());
    }
    Ok(Placed { c, th, dz })
}

/// A flexure web in the plane: its middle, the direction from the carrier toward the part it
/// carries, its length and thickness.
#[derive(Debug, Clone, Copy)]
pub struct Web {
    pub pivot: P2,
    pub e_w: P2,
    pub l: f64,
    pub t: f64,
}

/// The pocket a part on a flexure web needs in its carrier: everything the outline sweeps
/// turning about the web's middle from 2° the other way to `swing` (signed, radians), plus the
/// web, grown by `gap` and cut off square at the web's root (where the carrier holds it).
pub fn swing_pocket(outline: &[P2], web: Web, gap: f64, swing: f64) -> Vec<P2> {
    let back = -2f64.to_radians() * swing.signum();
    let steps = (swing.abs().to_degrees().ceil() as usize + 2).max(4);
    let mut pts: Vec<P2> = Vec::new();
    for i in 0..=steps {
        let a = back + (swing - back) * i as f64 / steps as f64;
        pts.extend(outline.iter().map(|q| p_rot(*q, web.pivot, a)));
    }
    let n_w = p_perp(web.e_w);
    let wt = 0.5 * web.t;
    for (a, b) in [(-0.5, wt), (-0.5, -wt), (0.5, wt), (0.5, -wt)] {
        pts.push(p_add(
            web.pivot,
            p_add(p_mul(web.e_w, a * web.l), p_mul(n_w, b)),
        ));
    }
    let anchor = p_sub(web.pivot, p_mul(web.e_w, 0.5 * web.l));
    clip(&grow_convex(&hull(&pts), gap), anchor, web.e_w)
}
