//! Printable parts for a planar linkage: flat links on stacked layers with pivot holes, spacer
//! bosses where a pivot skips a layer, the joints between them, the drive and the output trace.
//!
//! Every link prints flat on its largest face with no support. Pivots are M3 screws by default:
//! the screw passes a 3.2 mm clearance hole (ISO 273 fine series for M3) in every part of the
//! pivot except the lowest, whose 2.9 mm hole it taps into (FDM holes print a little undersize, so
//! 2.9 mm grips an M3 thread without splitting a 2-wall boss). Links sit on layers `t + gap`
//! apart, so stacked parts never touch; a layer is chosen for each link so that no two links on
//! one layer meet anywhere along the motion and no link passes over a pivot's screw or spacer.

use super::planar::{Program, P2};
use crate::decl::{DriveDecl, JointDecl, JointKind, TraceDecl};
use crate::rigid::v;
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_cylinder, make_extrude_2d};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Print settings, in model units.
#[derive(Debug, Clone)]
pub struct Print {
    pub w: f64,
    pub t: f64,
    pub gap: f64,
    pub hole: f64,
    pub tap: f64,
    /// Screw head diameter (ISO 4762 M3: 5.5 mm), kept clear of the layer above a pivot.
    pub head: f64,
    /// Hole at the output point (0: none).
    pub pen: f64,
    /// Model units per millimetre.
    pub per_mm: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriveOpt {
    Auto,
    Off,
    Range(f64, f64),
}

/// Placement of the whole linkage: rotation (as `rot=`) then translation.
#[derive(Debug, Clone, Copy)]
pub struct Place {
    pub rot: [f64; 3],
    pub at: Vec3,
}

impl Place {
    fn point(&self, p: Vec3) -> Vec3 {
        let m = Vec3::euler_xyz_deg_matrix(self.rot[0], self.rot[1], self.rot[2]);
        let q = p.mul_mat3(&m);
        v(q.x + self.at.x, q.y + self.at.y, q.z + self.at.z)
    }

    fn dir(&self, d: Vec3) -> Vec3 {
        let m = Vec3::euler_xyz_deg_matrix(self.rot[0], self.rot[1], self.rot[2]);
        d.mul_mat3(&m).normalized()
    }

    fn mesh(&self, mut m: PolyMesh) -> PolyMesh {
        if self.rot.iter().any(|a| *a != 0.0) {
            m.rotate_deg(self.rot[0], self.rot[1], self.rot[2]);
        }
        if self.at.len() > 0.0 {
            m.translate(self.at);
        }
        m
    }
}

pub struct Options {
    pub prefix: String,
    pub base: bool,
    pub drive: DriveOpt,
    pub trace: bool,
    pub place: Place,
    pub line: usize,
}

#[derive(Default)]
pub struct Built {
    pub parts: Vec<(String, PolyMesh)>,
    pub joints: Vec<JointDecl>,
    pub drives: Vec<DriveDecl>,
    pub traces: Vec<TraceDecl>,
    pub notes: Vec<String>,
}

/// A pivot: a point shared by two or more links, or a link and the ground (index `n`).
struct Pivot {
    p: usize,
    members: Vec<usize>,
}

// ---------------------------------------------------------------------------------------------
// 2D geometry

fn sub2(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

fn cross2(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn dot2(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn len2(a: P2) -> f64 {
    a[0].hypot(a[1])
}

/// Convex hull (counter-clockwise) of circles of radius `r` about `pts`.
fn hull_of_circles(pts: &[P2], r: f64, segs: usize) -> Vec<P2> {
    let mut cloud: Vec<P2> = Vec::new();
    for p in pts {
        for i in 0..segs {
            let a = 2.0 * PI * (i as f64 + 0.5) / segs as f64;
            cloud.push([p[0] + r * a.cos(), p[1] + r * a.sin()]);
        }
    }
    convex_hull(cloud)
}

fn convex_hull(mut pts: Vec<P2>) -> Vec<P2> {
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-12 && (a[1] - b[1]).abs() < 1e-12);
    if pts.len() < 3 {
        return pts;
    }
    let mut lower: Vec<P2> = Vec::new();
    for p in &pts {
        while lower.len() >= 2
            && cross2(
                sub2(lower[lower.len() - 1], lower[lower.len() - 2]),
                sub2(*p, lower[lower.len() - 2]),
            ) <= 1e-15
        {
            lower.pop();
        }
        lower.push(*p);
    }
    let mut upper: Vec<P2> = Vec::new();
    for p in pts.iter().rev() {
        while upper.len() >= 2
            && cross2(
                sub2(upper[upper.len() - 1], upper[upper.len() - 2]),
                sub2(*p, upper[upper.len() - 2]),
            ) <= 1e-15
        {
            upper.pop();
        }
        upper.push(*p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn seg_point(p: P2, a: P2, b: P2) -> f64 {
    let ab = sub2(b, a);
    let l2 = dot2(ab, ab);
    let t = if l2 < 1e-300 {
        0.0
    } else {
        (dot2(sub2(p, a), ab) / l2).clamp(0.0, 1.0)
    };
    len2(sub2(p, [a[0] + t * ab[0], a[1] + t * ab[1]]))
}

fn segs_cross(a: P2, b: P2, c: P2, d: P2) -> bool {
    let d1 = cross2(sub2(b, a), sub2(c, a));
    let d2 = cross2(sub2(b, a), sub2(d, a));
    let d3 = cross2(sub2(d, c), sub2(a, c));
    let d4 = cross2(sub2(d, c), sub2(b, c));
    d1 * d2 < 0.0 && d3 * d4 < 0.0
}

fn inside(p: P2, poly: &[P2]) -> bool {
    let n = poly.len();
    (0..n).all(|i| cross2(sub2(poly[(i + 1) % n], poly[i]), sub2(p, poly[i])) >= 0.0)
}

fn bbox(poly: &[P2]) -> [f64; 4] {
    poly.iter().fold(
        [
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        ],
        |b, p| {
            [
                b[0].min(p[0]),
                b[1].min(p[1]),
                b[2].max(p[0]),
                b[3].max(p[1]),
            ]
        },
    )
}

/// Whether two convex polygons come closer than `thr` (or overlap).
fn near(a: &[P2], b: &[P2], thr: f64) -> bool {
    let (ba, bb) = (bbox(a), bbox(b));
    let gx = (bb[0] - ba[2]).max(ba[0] - bb[2]).max(0.0);
    let gy = (bb[1] - ba[3]).max(ba[1] - bb[3]).max(0.0);
    if gx.hypot(gy) >= thr {
        return false;
    }
    if a.iter().any(|p| inside(*p, b)) || b.iter().any(|p| inside(*p, a)) {
        return true;
    }
    edge_dist(a, b) < thr
}

fn edge_dist(a: &[P2], b: &[P2]) -> f64 {
    let (na, nb) = (a.len(), b.len());
    let mut best = f64::INFINITY;
    for i in 0..na {
        let (p, q) = (a[i], a[(i + 1) % na]);
        for j in 0..nb {
            let (r, s) = (b[j], b[(j + 1) % nb]);
            if segs_cross(p, q, r, s) {
                return 0.0;
            }
            best = best
                .min(seg_point(p, r, s))
                .min(seg_point(q, r, s))
                .min(seg_point(r, p, q))
                .min(seg_point(s, p, q));
        }
    }
    best
}

fn point_poly_dist(p: P2, poly: &[P2]) -> f64 {
    if inside(p, poly) {
        return 0.0;
    }
    let n = poly.len();
    (0..n)
        .map(|i| seg_point(p, poly[i], poly[(i + 1) % n]))
        .fold(f64::INFINITY, f64::min)
}

/// Moves `poly` (drawn with its link's first two points at `a0`, `b0`) to `a1`, `b1`.
fn moved(poly: &[P2], a0: P2, b0: P2, a1: P2, b1: P2) -> Vec<P2> {
    let ang = (b1[1] - a1[1]).atan2(b1[0] - a1[0]) - (b0[1] - a0[1]).atan2(b0[0] - a0[0]);
    let (s, c) = ang.sin_cos();
    poly.iter()
        .map(|p| {
            let d = sub2(*p, a0);
            [a1[0] + c * d[0] - s * d[1], a1[1] + s * d[0] + c * d[1]]
        })
        .collect()
}

// ---------------------------------------------------------------------------------------------
// Layers

struct Layering {
    /// Layer of every link, then the ground (index n) at 0.
    layer: Vec<usize>,
    clean: bool,
}

/// What constrains the stacking: links that share a pivot or meet along the motion must sit on
/// different layers, and no link may cross a pivot's spacer (between its parts) or sit on the
/// layer just above a pivot whose screw head it would hit.
struct Stacking<'a> {
    pivots: &'a [Pivot],
    link_conf: &'a [Vec<bool>],
    boss_conf: &'a [Vec<bool>],
    head_conf: &'a [Vec<bool>],
    order: &'a [usize],
    lmax: usize,
}

struct Search {
    lay: Vec<Option<usize>>,
    best: Option<(usize, usize, Vec<usize>)>,
    visits: usize,
}

impl Stacking<'_> {
    fn ok(&self, i: usize, lay: &[Option<usize>]) -> bool {
        let n = self.link_conf.len();
        let li = lay[i].unwrap_or(0);
        for (k, l) in lay.iter().enumerate().take(n) {
            if k != i && self.link_conf[i][k] && *l == Some(li) {
                return false;
            }
        }
        for (pi, pv) in self.pivots.iter().enumerate() {
            if pv.members.contains(&i) && pv.members.iter().any(|&m| m != i && lay[m] == Some(li)) {
                return false;
            }
            let ls: Option<Vec<usize>> = pv.members.iter().map(|&m| lay[m]).collect();
            let Some(ls) = ls else { continue };
            let lo = ls.iter().copied().min().unwrap_or(0);
            let hi = ls.iter().copied().max().unwrap_or(0);
            let fits = |k: usize, lk: usize| {
                !((lk > lo && lk < hi && self.boss_conf[pi][k])
                    || (lk == hi + 1 && self.head_conf[pi][k]))
            };
            if pv.members.contains(&i) {
                // The pivot is complete now: test every placed link that is not on it.
                for (k, l) in lay.iter().enumerate().take(n) {
                    if let Some(lk) = l {
                        if !pv.members.contains(&k) && !fits(k, *lk) {
                            return false;
                        }
                    }
                }
            } else if !fits(i, li) {
                return false;
            }
        }
        true
    }

    fn rec(&self, d: usize, cur_max: usize, st: &mut Search) {
        st.visits += 1;
        if st.visits > 3_000_000 {
            return;
        }
        if d == self.order.len() {
            let span: usize = self
                .pivots
                .iter()
                .map(|pv| {
                    let ls: Vec<usize> = pv.members.iter().filter_map(|&m| st.lay[m]).collect();
                    ls.iter().max().unwrap_or(&0) - ls.iter().min().unwrap_or(&0)
                })
                .sum();
            let better = match &st.best {
                None => true,
                Some((bm, bs, _)) => (cur_max, span) < (*bm, *bs),
            };
            if better {
                st.best = Some((
                    cur_max,
                    span,
                    st.lay.iter().map(|l| l.unwrap_or(0)).collect(),
                ));
            }
            return;
        }
        let i = self.order[d];
        for l in 1..=self.lmax {
            let m = cur_max.max(l);
            if st.best.as_ref().is_some_and(|b| m > b.0) {
                break;
            }
            st.lay[i] = Some(l);
            if self.ok(i, &st.lay) {
                self.rec(d + 1, m, st);
            }
            st.lay[i] = None;
        }
    }

    fn solve(&self) -> Layering {
        let n = self.link_conf.len();
        let mut st = Search {
            lay: vec![None; n + 1],
            best: None,
            visits: 0,
        };
        st.lay[n] = Some(0);
        self.rec(0, 0, &mut st);
        match st.best {
            Some((_, _, layer)) => Layering { layer, clean: true },
            None => {
                let mut layer = vec![0; n + 1];
                for (k, &i) in self.order.iter().enumerate() {
                    layer[i] = k + 1;
                }
                Layering {
                    layer,
                    clean: false,
                }
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Solids

fn cylinder_at(c: P2, r: f64, z0: f64, z1: f64, op: u32) -> PolyMesh {
    let mut m = make_cylinder(r / (PI / 32.0).cos(), z1 - z0, 32, op);
    m.translate(v(c[0], c[1], 0.5 * (z0 + z1)));
    m
}

/// ISO 4762 / DIN 912 M3 lengths found in common screw kits.
const M3_LENGTHS: &[f64] = &[
    5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 30.0, 35.0, 40.0,
];

/// The longest stock screw that ends inside the bottom part with 2 mm or more of thread in it.
fn screw_for(grip_mm: f64, bottom_mm: f64) -> String {
    let max = grip_mm + bottom_mm - 0.1;
    let min = grip_mm + 2.0;
    match M3_LENGTHS
        .iter()
        .rev()
        .find(|&&l| l <= max + 1e-9 && l >= min - 1e-9)
    {
        Some(l) => format!("{l}"),
        None => format!("{} (cut to length)", (grip_mm + bottom_mm - 0.5).floor()),
    }
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.2}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

/// Build the parts, joints, drive and trace of `prog`.
pub fn build(
    prog: &Program,
    pr: &Print,
    opt: &Options,
    mut next_op: impl FnMut() -> u32,
) -> Result<Built, String> {
    let n = prog.links.len();
    let ground = n;
    let pose = prog.solve(prog.theta0).ok_or_else(|| {
        format!(
            "the {} cannot be assembled in its modelled pose: check the lengths",
            prog.kind
        )
    })?;
    let mm = pr.per_mm;
    if pr.w < pr.hole.max(pr.tap) + 1.6 * mm {
        return Err(format!(
            "w={} leaves less than two 0.4 mm walls round a {} hole: make w at least {}",
            fmt(pr.w),
            fmt(pr.hole.max(pr.tap)),
            fmt(pr.hole.max(pr.tap) + 1.6 * mm)
        ));
    }
    if pr.t < 1.2 * mm || pr.gap <= 0.0 {
        return Err("t must be at least 1.2 mm and gap above 0".into());
    }
    for l in &prog.links {
        for (i, &a) in l.pts.iter().enumerate() {
            for &b in &l.pts[i + 1..] {
                let d = len2(sub2(pose[a], pose[b]));
                if d < pr.w {
                    return Err(format!(
                        "link '{}': {} and {} are {} apart, closer than the link width w={}; \
                         use a larger scale (or lengths) or a narrower w",
                        l.name,
                        prog.names[a],
                        prog.names[b],
                        fmt(d),
                        fmt(pr.w)
                    ));
                }
            }
        }
    }

    // Pivots.
    let fixed = prog.fixed();
    let mut pivots: Vec<Pivot> = Vec::new();
    for p in 0..prog.names.len() {
        let mut members: Vec<usize> = (0..n).filter(|&k| prog.links[k].pts.contains(&p)).collect();
        if fixed.contains(&p) {
            members.push(ground);
        }
        if members.len() >= 2 {
            pivots.push(Pivot { p, members });
        }
    }

    // Motion samples for stacking.
    let range = match opt.drive {
        DriveOpt::Range(lo, hi) => (lo, hi),
        _ => prog.drive_range()?,
    };
    let nsamp = (((range.1 - range.0).abs() / 2.5).ceil() as usize).clamp(24, 160);
    let mut samples: Vec<Vec<P2>> = Vec::new();
    for i in 0..=nsamp {
        let d = range.0 + (range.1 - range.0) * i as f64 / nsamp as f64;
        if let Some(pos) = prog.solve(prog.theta0 + d.to_radians()) {
            samples.push(pos);
        }
    }
    if samples.len() < nsamp / 2 {
        return Err(format!(
            "the {} cannot follow the drive range {}..{}°: give drive=(lo, hi) inside the range it can reach",
            prog.kind,
            fmt(range.0),
            fmt(range.1)
        ));
    }
    let shapes: Vec<Vec<P2>> = prog
        .links
        .iter()
        .map(|l| {
            let pts: Vec<P2> = l.pts.iter().map(|&p| pose[p]).collect();
            hull_of_circles(&pts, 0.5 * pr.w, 24)
        })
        .collect();
    let at_sample = |k: usize, s: &[P2]| -> Vec<P2> {
        let l = &prog.links[k];
        moved(
            &shapes[k],
            pose[l.pts[0]],
            pose[l.pts[1]],
            s[l.pts[0]],
            s[l.pts[1]],
        )
    };
    let margin = 0.25 * mm;
    let boss_r = (0.4 * pr.w)
        .max(0.5 * pr.hole.max(pr.tap) + 0.8 * mm)
        .min(0.46 * pr.w);
    let mut link_conf = vec![vec![false; n]; n];
    let mut boss_conf = vec![vec![false; n]; pivots.len()];
    let mut head_conf = vec![vec![false; n]; pivots.len()];
    for s in &samples {
        let polys: Vec<Vec<P2>> = (0..n).map(|k| at_sample(k, s)).collect();
        for a in 0..n {
            for b in a + 1..n {
                if !link_conf[a][b] && near(&polys[a], &polys[b], pr.gap + margin) {
                    link_conf[a][b] = true;
                    link_conf[b][a] = true;
                }
            }
        }
        for (pi, pv) in pivots.iter().enumerate() {
            let at = s[pv.p];
            for k in 0..n {
                if pv.members.contains(&k) {
                    continue;
                }
                let d = point_poly_dist(at, &polys[k]);
                if d < boss_r + pr.gap + margin {
                    boss_conf[pi][k] = true;
                }
                if d < 0.5 * pr.head + pr.gap + margin {
                    head_conf[pi][k] = true;
                }
            }
        }
    }
    // Links that share a pivot must differ anyway; links in a chain from the ground first.
    let mut order: Vec<usize> = Vec::new();
    let mut frontier = vec![ground];
    while let Some(x) = frontier.pop() {
        for pv in &pivots {
            if pv.members.contains(&x) {
                for &m in &pv.members {
                    if m != ground && !order.contains(&m) {
                        order.push(m);
                        frontier.insert(0, m);
                    }
                }
            }
        }
    }
    for k in 0..n {
        if !order.contains(&k) {
            order.push(k);
        }
    }
    let layering = Stacking {
        pivots: &pivots,
        link_conf: &link_conf,
        boss_conf: &boss_conf,
        head_conf: &head_conf,
        order: &order,
        lmax: n + 1,
    }
    .solve();
    let lay = &layering.layer;
    let pitch = pr.t + pr.gap;
    let zb = |k: usize| lay[k] as f64 * pitch;

    // Holes and bosses per member of each pivot.
    struct Feature {
        at: P2,
        d: f64,
        boss_top: Option<f64>,
    }
    let mut feats: Vec<Vec<Feature>> = (0..=n).map(|_| Vec::new()).collect();
    let mut screws: Vec<String> = Vec::new();
    for pv in &pivots {
        let mut ms = pv.members.clone();
        ms.sort_by_key(|&m| lay[m]);
        for (i, &m) in ms.iter().enumerate() {
            let boss_top = ms
                .get(i + 1)
                .and_then(|&up| (lay[up] > lay[m] + 1).then(|| zb(up) - pr.gap));
            feats[m].push(Feature {
                at: pose[pv.p],
                d: if i == 0 { pr.tap } else { pr.hole },
                boss_top,
            });
        }
        let grip = (lay[ms[ms.len() - 1]] - lay[ms[0]]) as f64 * pitch / mm;
        screws.push(screw_for(grip, pr.t / mm));
    }
    if let Some(o) = prog.output {
        if !o.foot && pr.pen > 0.0 && !pivots.iter().any(|pv| pv.p == o.pt) {
            feats[o.link].push(Feature {
                at: pose[o.pt],
                d: pr.pen,
                boss_top: None,
            });
        }
    }

    let make = |outline: &[P2], z0: f64, fs: &[Feature], op: u32| -> Result<PolyMesh, String> {
        let z1 = z0 + pr.t;
        let ring: Vec<(f64, f64)> = outline.iter().map(|p| (p[0], p[1])).collect();
        let mut m = make_extrude_2d(&ring, z0, z1, op)?;
        for f in fs {
            if let Some(top) = f.boss_top {
                let boss = cylinder_at(f.at, boss_r, z1 - 0.5 * pr.t, top, op);
                m = boolean_op(&m, &boss, BoolOp::Union, None, op)?;
            }
        }
        for f in fs {
            let top = f.boss_top.unwrap_or(z1);
            let hole = cylinder_at(f.at, 0.5 * f.d, z0 - pr.t, top + pr.t, op);
            m = boolean_op(&m, &hole, BoolOp::Difference, None, op)?;
        }
        Ok(m)
    };

    let mut out = Built::default();
    let part = |k: usize| -> String {
        if k == ground {
            format!("{}_base", opt.prefix)
        } else {
            format!("{}_{}", opt.prefix, prog.links[k].name)
        }
    };
    for k in 0..n {
        let m = make(&shapes[k], zb(k), &feats[k], next_op())
            .map_err(|e| format!("building link '{}': {e}", prog.links[k].name))?;
        out.parts.push((part(k), opt.place.mesh(m)));
    }
    if opt.base {
        let pts: Vec<P2> = fixed.iter().map(|&p| pose[p]).collect();
        let outline = hull_of_circles(&pts, 0.5 * pr.w + 2.0 * mm, 24);
        let m = make(&outline, 0.0, &feats[ground], next_op())
            .map_err(|e| format!("building the base: {e}"))?;
        out.parts.push((part(ground), opt.place.mesh(m)));
    }

    // Joints.
    let mut rank = vec![usize::MAX; n + 1];
    rank[ground] = 0;
    for (k, &i) in order.iter().enumerate() {
        rank[i] = k + 1;
    }
    let axis = opt.place.dir(v(0.0, 0.0, 1.0));
    let (crank_link, crank_centre, _) = prog.crank();
    let mut drive_joint = None;
    for pv in &pivots {
        let mut ms = pv.members.clone();
        ms.sort_by_key(|&m| lay[m]);
        let at3 = opt
            .place
            .point(v(pose[pv.p][0], pose[pv.p][1], zb(ms[0]) + pr.t));
        // A star from the member nearest the ground (the base, or the first reached), so every
        // link is the child of a joint and none is taken for a fixed part.
        let root = *pv
            .members
            .iter()
            .min_by_key(|&&m| rank[m])
            .ok_or("pivot without parts")?;
        let pairs: Vec<(usize, usize)> = ms
            .iter()
            .filter(|&&m| m != root)
            .map(|&m| (m, root))
            .collect();
        for (i, (child, parent)) in pairs.into_iter().enumerate() {
            let name = if i == 0 {
                format!("{}_{}", opt.prefix, prog.names[pv.p])
            } else {
                format!("{}_{}{}", opt.prefix, prog.names[pv.p], i + 1)
            };
            if child == crank_link && parent == ground && pv.p == crank_centre {
                drive_joint = Some(name.clone());
            }
            out.joints.push(JointDecl {
                name,
                kind: JointKind::Revolute,
                child: part(child),
                parent: (parent != ground || opt.base).then(|| part(parent)),
                at: at3,
                axis,
                range: None,
                line: opt.line,
            });
        }
    }
    if opt.drive != DriveOpt::Off {
        let joint = drive_joint.ok_or("the input link has no ground pivot")?;
        out.drives.push(DriveDecl {
            joint,
            range: Some(range),
            cycles: None,
            line: opt.line,
        });
    }
    if let (true, Some(o)) = (opt.trace, prog.output) {
        let p = pose[o.pt];
        out.traces.push(TraceDecl {
            name: format!("{}_path", opt.prefix),
            part: part(o.link),
            point: opt.place.point(v(p[0], p[1], zb(o.link) + pr.t)),
            line: opt.line,
        });
    }

    // What to buy and how it stacks.
    let mut counts: Vec<(String, usize)> = Vec::new();
    for s in screws {
        match counts.iter_mut().find(|c| c.0 == s) {
            Some(c) => c.1 += 1,
            None => counts.push((s, 1)),
        }
    }
    counts.sort_by(|a, b| {
        let num = |s: &str| {
            s.split(' ')
                .next()
                .and_then(|x| x.parse::<f64>().ok())
                .unwrap_or(0.0)
        };
        num(&a.0).total_cmp(&num(&b.0))
    });
    let m3 = (2.9..=3.6).contains(&(pr.hole / mm));
    let list: Vec<String> = counts
        .iter()
        .map(|(l, c)| {
            if m3 {
                format!("{c} x M3x{l}")
            } else {
                format!("{c} x {l} mm pin")
            }
        })
        .collect();
    let layers = lay.iter().take(n).max().copied().unwrap_or(0) + usize::from(opt.base);
    out.notes.push(format!(
        "{}: {} links{} on {} layers ({} mm thick, {} mm apart); {} pivots: {} through {} mm holes, \
         tapping the {} mm hole of the lowest part",
        opt.prefix,
        n,
        if opt.base { " and a base" } else { "" },
        layers,
        fmt(pr.t / mm),
        fmt(pr.gap / mm),
        pivots.len(),
        list.join(", "),
        fmt(pr.hole / mm),
        fmt(pr.tap / mm),
    ));
    if !layering.clean {
        out.notes.push(format!(
            "{}: could not stack the links so that none passes over another's pivot; \
             check lists where they meet (try a narrower w or other lengths)",
            opt.prefix
        ));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hull_and_distances() {
        let a = hull_of_circles(&[[0.0, 0.0], [10.0, 0.0]], 1.0, 16);
        let b = hull_of_circles(&[[0.0, 5.0], [10.0, 5.0]], 1.0, 16);
        let d = edge_dist(&a, &b);
        assert!((d - 3.0).abs() < 0.05, "{d}");
        assert!(near(&a, &b, 3.1) && !near(&a, &b, 2.9));
        assert!(near(&a, &a, 0.1));
        assert!((point_poly_dist([5.0, 3.0], &a) - 2.0).abs() < 0.05);
    }

    #[test]
    fn screw_lengths() {
        assert_eq!(screw_for(4.3, 4.0), "8");
        assert_eq!(screw_for(8.6, 4.0), "12");
    }
}
