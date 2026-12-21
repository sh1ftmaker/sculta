//! Linkage checks over a solved run: every four-bar loop the joints form (Grashof class,
//! transmission angle, dead centres and toggles, the output's time ratio), the stroke and time
//! ratio of sliders driven by a full crank turn, and the paths recorded by `trace(...)`.

use crate::decl::{JointKind, Settings};
use crate::mechanism::{Mechanism, Run};
use crate::rigid::{mul, perpendicular, sub, Rigid};
use sculta_core::math::Vec3;
use serde::Serialize;
use std::f64::consts::PI;

#[derive(Debug, Clone, Serialize)]
pub struct FourBar {
    /// Frame, input, coupler and output, as part names ("ground" for the fixed world).
    pub links: [String; 4],
    /// Pivot-to-pivot lengths of frame, input, coupler and output.
    pub lengths: [f64; 4],
    /// "crank-rocker", "double-crank", "double-rocker", "triple-rocker" or "change point".
    pub class: String,
    pub grashof: bool,
    /// Transmission angle (coupler to output) over the run, degrees.
    pub transmission: Option<[f64; 2]>,
    /// Smallest angle between coupler and output lines (min of μ and 180° - μ) and where.
    pub worst: Option<f64>,
    pub worst_at: Option<f64>,
    pub input_turns: bool,
    pub output_swing: Option<f64>,
    /// Slower stroke over faster stroke of the output, for a full-turn drive.
    pub time_ratio: Option<f64>,
    /// Drive values where input and coupler line up (the output reverses).
    pub dead_centres: Vec<f64>,
    /// Drive values where coupler and output line up.
    pub toggles: Vec<f64>,
    pub lines: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Stroke {
    pub joint: String,
    pub stroke: f64,
    pub travel: [f64; 2],
    /// Drive degrees spent moving toward the far end and back.
    pub out_deg: f64,
    pub back_deg: f64,
    pub time_ratio: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct Straight {
    pub length: f64,
    pub deviation: f64,
    pub from: f64,
    pub to: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct TraceReport {
    pub name: String,
    pub part: String,
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub length: f64,
    pub closed: bool,
    pub straight: Option<Straight>,
    #[serde(skip)]
    pub points: Vec<Vec3>,
    #[serde(skip)]
    pub drive: Vec<f64>,
    /// The drive the path is reported against.
    pub drive_name: String,
    pub drive_unit: String,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct LinkageReport {
    pub four_bars: Vec<FourBar>,
    pub strokes: Vec<Stroke>,
    pub traces: Vec<TraceReport>,
    pub notes: Vec<String>,
}

pub(crate) fn fmt(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

fn fmt1(x: f64) -> String {
    let s = format!("{x:.1}");
    if s == "-0.0" {
        "0".into()
    } else {
        s.trim_end_matches(".0").to_string()
    }
}

/// One drive's value (user units) at every frame, with its name and unit.
#[derive(Debug, Clone)]
struct DriveCol {
    vals: Vec<f64>,
    name: String,
    unit: String,
    joint: Option<usize>,
}

fn drive_cols(m: &Mechanism, run: &Run) -> Vec<DriveCol> {
    let mut cols: Vec<DriveCol> = m
        .drives
        .iter()
        .map(|d| {
            let j = &m.joints[d.joint];
            DriveCol {
                vals: run.frames.iter().map(|f| j.to_user(f.q[d.var])).collect(),
                name: j.name.clone(),
                unit: j.unit_label().to_string(),
                joint: Some(d.joint),
            }
        })
        .collect();
    if cols.is_empty() {
        cols.push(DriveCol {
            vals: run.frames.iter().map(|f| f.s).collect(),
            name: "s".into(),
            unit: String::new(),
            joint: None,
        });
    }
    cols
}

/// Moving parts that move together through joints (fixed parts left out): a label per body.
fn components(m: &Mechanism) -> Vec<usize> {
    let nb = m.bodies.len();
    let moving: Vec<bool> = (0..nb)
        .map(|b| m.joints.iter().any(|j| j.child == b))
        .collect();
    let mut uf: Vec<usize> = (0..nb).collect();
    for j in &m.joints {
        if let Some(p) = j.parent {
            if moving[p] && moving[j.child] {
                let (a, b) = (root(&mut uf, j.child), root(&mut uf, p));
                uf[a] = b;
            }
        }
    }
    (0..nb).map(|b| root(&mut uf, b)).collect()
}

/// The drive that moves `body` (by the joints' moving groups), else the first.
fn drive_for<'a>(
    m: &Mechanism,
    cols: &'a [DriveCol],
    comp: &[usize],
    body: Option<usize>,
) -> &'a DriveCol {
    body.and_then(|b| {
        cols.iter()
            .find(|c| c.joint.is_some_and(|j| comp[m.joints[j].child] == comp[b]))
    })
    .unwrap_or(&cols[0])
}

/// Every drive makes one full turn (so the run is periodic and strokes can be timed).
fn one_turn(m: &Mechanism) -> bool {
    !m.drives.is_empty()
        && m.drives.iter().all(|d| {
            d.cycles.is_none()
                && m.joints[d.joint].kind.is_angular()
                && ((d.hi - d.lo).abs() - 2.0 * PI).abs() < 1e-6
        })
}

/// Union-find root.
fn root(p: &mut [usize], x: usize) -> usize {
    let mut r = x;
    while p[r] != r {
        r = p[r];
    }
    let mut y = x;
    while p[y] != r {
        let nx = p[y];
        p[y] = r;
        y = nx;
    }
    r
}

#[derive(Debug, Clone, Copy)]
struct Edge {
    a: usize,
    b: usize,
    at: Vec3,
    axis: Vec3,
    /// Node whose motion carries the pin.
    carrier: usize,
    joint: Option<usize>,
    /// The real joints this edge stands for (two for a pin shared through a third part).
    via: [Option<usize>; 2],
}

/// Where a pin is at each frame.
fn pin_path(e: &Edge, rep: &[Option<usize>], poses: &[Vec<Rigid>]) -> Vec<Vec3> {
    poses
        .iter()
        .map(|t| match rep[e.carrier] {
            Some(b) => t[b].apply(e.at),
            None => e.at,
        })
        .collect()
}

fn rot_angle(r: &Rigid) -> f64 {
    let tr = r.r[0][0] + r.r[1][1] + r.r[2][2];
    ((tr - 1.0) * 0.5).clamp(-1.0, 1.0).acos()
}

/// Signed angle from `a` to `b` in the plane basis (u, w).
fn ang2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1])
}

fn unwrap(v: &mut [f64]) {
    for k in 1..v.len() {
        v[k] = crate::rigid::unwrap_near(v[k], v[k - 1]);
    }
}

/// Parabolic refinement of an extremum at index `k` of `y` (equal steps in `x`).
/// Parabolic refinement of an extremum at index `k` of `y` (equal steps in `x`): where it is and
/// its value.
fn refine(x: &[f64], y: &[f64], k: usize, periodic: bool) -> (f64, f64) {
    let n = y.len();
    let (km, kp) = if periodic {
        // Frame n-1 repeats frame 0 on a closed run.
        (
            if k == 0 { n - 2 } else { k - 1 },
            if k + 1 >= n { 1 } else { k + 1 },
        )
    } else {
        if k == 0 || k + 1 >= n {
            return (x[k], y[k]);
        }
        (k - 1, k + 1)
    };
    let (a, b, c) = (y[km], y[k], y[kp]);
    let den = a - 2.0 * b + c;
    let h = if n > 1 { x[1] - x[0] } else { 0.0 };
    if den.abs() < 1e-300 {
        return (x[k], y[k]);
    }
    let u = (0.5 * (a - c) / den).clamp(-1.0, 1.0);
    (x[k] + h * u, b - 0.25 * (a - c) * u)
}

/// An oscillation over one drive turn: drive spent going from the minimum up to the maximum and
/// back down, and the (refined) minimum and maximum.
fn strokes_of(x: &[f64], y: &[f64]) -> Option<(f64, f64, f64, f64)> {
    let n = y.len();
    if n < 5 {
        return None;
    }
    let (mut imin, mut imax) = (0, 0);
    for k in 0..n - 1 {
        if y[k] < y[imin] {
            imin = k;
        }
        if y[k] > y[imax] {
            imax = k;
        }
    }
    // Exactly one rise and one fall.
    let mut turns = 0;
    for k in 0..n - 1 {
        let (a, b, c) = (y[(k + n - 2) % (n - 1)], y[k], y[(k + 1) % (n - 1)]);
        if (b - a) * (c - b) < 0.0 && (b - a).abs() > 1e-12 && (c - b).abs() > 1e-12 {
            turns += 1;
        }
    }
    if turns != 2 {
        return None;
    }
    let span = x[n - 1] - x[0];
    let (xmin, ymin) = refine(x, y, imin, true);
    let (xmax, ymax) = refine(x, y, imax, true);
    let out = (xmax - xmin).rem_euclid(span.abs());
    Some((out, span.abs() - out, ymin, ymax))
}

fn crossings(vals: &[f64], x: &[f64], periodic: bool) -> Vec<f64> {
    let v: Vec<f64> = vals
        .iter()
        .map(|a| if a.abs() < 1e-7 { 0.0 } else { *a })
        .collect();
    let n = v.len();
    let mut out: Vec<f64> = Vec::new();
    for k in 0..n {
        if periodic && k + 1 == n {
            // The last frame repeats the first.
            break;
        }
        if v[k] == 0.0 {
            let prev = if k > 0 {
                Some(v[k - 1])
            } else if periodic && n > 2 {
                Some(v[n - 2])
            } else {
                None
            };
            if prev != Some(0.0) {
                out.push(x[k]);
            }
        } else if k + 1 < n && v[k] * v[k + 1] < 0.0 {
            out.push(x[k] + (x[k + 1] - x[k]) * v[k] / (v[k] - v[k + 1]));
        }
    }
    if periodic && n > 2 {
        // A crossing at the very end of a closed run is the one at its start.
        let (x0, x1) = (x[0], x[n - 1]);
        let near = 1e-6 * (x1 - x0).abs().max(1e-12);
        if out.len() > 1
            && (out[0] - x0).abs() <= near
            && (out[out.len() - 1] - x1).abs() <= (x[1] - x[0]).abs() * 0.01
        {
            out.pop();
        }
    }
    out
}

fn list(xs: &[f64], unit: &str) -> String {
    let mut v: Vec<String> = xs
        .iter()
        .take(6)
        .map(|x| format!("{}{unit}", fmt1(*x)))
        .collect();
    if xs.len() > 6 {
        v.push(format!("and {} more", xs.len() - 6));
    }
    v.join(", ")
}

pub fn analyse(
    m: &Mechanism,
    run: &Run,
    poses: &[Vec<Rigid>],
    settings: &Settings,
) -> LinkageReport {
    let mut rep = LinkageReport::default();
    if run.frames.len() < 2 {
        return rep;
    }
    let (warn, err) = settings.transmission.unwrap_or((40.0, 20.0));
    let cols = drive_cols(m, run);
    let comp = components(m);
    let periodic = one_turn(m) && run.bind.is_none();
    let cx = Ctx {
        m,
        poses,
        cols: &cols,
        comp: &comp,
        periodic,
        warn,
        err,
    };
    rep.four_bars = cx.four_bars();
    if periodic {
        sliders(m, run, poses, &cols, &comp, &mut rep);
    }
    rep.traces = traces(m, poses, &cols, &comp, periodic, &mut rep.notes);
    rep
}

/// What every loop check needs.
struct Ctx<'a> {
    m: &'a Mechanism,
    poses: &'a [Vec<Rigid>],
    cols: &'a [DriveCol],
    comp: &'a [usize],
    periodic: bool,
    warn: f64,
    err: f64,
}

/// The parts of one loop, as union-find nodes of the bodies (the ground is one node).
struct Nodes {
    gnode: usize,
    rep_body: Vec<Option<usize>>,
    drive_joints: Vec<usize>,
}

impl Ctx<'_> {
    fn four_bars(&self) -> Vec<FourBar> {
        let m = self.m;
        let mut out = Vec::new();
        let nb = m.bodies.len();
        let g = nb;
        let mut uf: Vec<usize> = (0..=nb).collect();
        let is_child: Vec<bool> = (0..nb)
            .map(|b| m.joints.iter().any(|j| j.child == b))
            .collect();
        for (b, c) in is_child.iter().enumerate() {
            if !c {
                let (ra, rb) = (root(&mut uf, b), root(&mut uf, g));
                uf[ra] = rb;
            }
        }
        for j in &m.joints {
            if matches!(j.kind, JointKind::Fixed) {
                let (ra, rb) = (root(&mut uf, j.child), root(&mut uf, j.parent.unwrap_or(g)));
                if ra != rb {
                    uf[ra] = rb;
                }
            }
        }
        let node: Vec<usize> = (0..=nb).map(|b| root(&mut uf, b)).collect();
        let gnode = node[g];
        // A body standing for each node (None for the ground).
        let mut rep_body: Vec<Option<usize>> = vec![None; nb + 1];
        for b in 0..nb {
            if node[b] != gnode && rep_body[node[b]].is_none() {
                rep_body[node[b]] = Some(b);
            }
        }
        let tol = 1e-6 * m.length_scale;
        let mut edges: Vec<Edge> = Vec::new();
        for (ji, j) in m.joints.iter().enumerate() {
            if !matches!(j.kind, JointKind::Revolute) {
                continue;
            }
            let (a, b) = (node[j.child], node[j.parent.unwrap_or(g)]);
            if a == b {
                continue;
            }
            edges.push(Edge {
                a,
                b,
                at: j.at,
                axis: j.axis.normalized(),
                carrier: a,
                joint: Some(ji),
                via: [Some(ji), None],
            });
        }
        // Parts pinned to one part at one point turn on that pin relative to each other too.
        let real = edges.len();
        for i in 0..real {
            for k in i + 1..real {
                let (e1, e2) = (edges[i], edges[k]);
                if sub(e1.at, e2.at).len() > tol || e1.axis.cross(e2.axis).len() > 1e-6 {
                    continue;
                }
                let shared = [e1.a, e1.b].into_iter().find(|x| *x == e2.a || *x == e2.b);
                let Some(x) = shared else { continue };
                let y = if e1.a == x { e1.b } else { e1.a };
                let z = if e2.a == x { e2.b } else { e2.a };
                if y != z
                    && !edges.iter().any(|e| {
                        ((e.a == y && e.b == z) || (e.a == z && e.b == y))
                            && sub(e.at, e1.at).len() <= tol
                    })
                {
                    edges.push(Edge {
                        a: y,
                        b: z,
                        at: e1.at,
                        axis: e1.axis,
                        carrier: x,
                        joint: None,
                        via: [e1.joint, e2.joint],
                    });
                }
            }
        }
        let other = |e: &Edge, x: usize| -> Option<usize> {
            if e.a == x {
                Some(e.b)
            } else if e.b == x {
                Some(e.a)
            } else {
                None
            }
        };
        let nodes = Nodes {
            gnode,
            rep_body,
            drive_joints: m.drives.iter().map(|d| d.joint).collect(),
        };
        let mut seen: Vec<Vec<usize>> = Vec::new();
        let mut cands: Vec<([usize; 4], [usize; 4])> = Vec::new();
        let ne = edges.len();
        for i0 in 0..ne {
            let n0 = edges[i0].a;
            let n1 = edges[i0].b;
            for i1 in 0..ne {
                if i1 == i0 {
                    continue;
                }
                let Some(n2) = other(&edges[i1], n1) else {
                    continue;
                };
                if n2 == n0 {
                    continue;
                }
                for i2 in 0..ne {
                    if i2 == i0 || i2 == i1 {
                        continue;
                    }
                    let Some(n3) = other(&edges[i2], n2) else {
                        continue;
                    };
                    if n3 == n0 || n3 == n1 {
                        continue;
                    }
                    for i3 in 0..ne {
                        if i3 == i0 || i3 == i1 || i3 == i2 {
                            continue;
                        }
                        if other(&edges[i3], n3) != Some(n0) {
                            continue;
                        }
                        let es = [i0, i1, i2, i3];
                        let ok_axes = es
                            .iter()
                            .all(|&e| edges[e].axis.cross(edges[i0].axis).len() < 1e-6);
                        let distinct = (0..4).all(|p| {
                            (p + 1..4).all(|q| sub(edges[es[p]].at, edges[es[q]].at).len() > tol)
                        });
                        if !ok_axes || !distinct {
                            continue;
                        }
                        let mut ns = vec![n0, n1, n2, n3];
                        ns.sort_unstable();
                        // The same four parts through other pins is the same loop.
                        if seen.contains(&ns) {
                            continue;
                        }
                        seen.push(ns);
                        cands.push(([n0, n1, n2, n3], es));
                    }
                }
            }
        }
        // Report independent loops only (a loop made of two others says nothing new): those
        // through the ground first, then those with fewer shared pins.
        cands.sort_by_key(|(ns, es)| {
            (
                !ns.contains(&gnode),
                es.iter().filter(|&&e| edges[e].joint.is_none()).count(),
            )
        });
        let words = m.joints.len() / 64 + 1;
        let mut basis: Vec<(usize, Vec<u64>)> = Vec::new();
        for (ns, es) in cands {
            let mut row = vec![0u64; words];
            for &e in &es {
                for j in edges[e].via.into_iter().flatten() {
                    row[j / 64] ^= 1 << (j % 64);
                }
            }
            for (lead, b) in &basis {
                if row[lead / 64] >> (lead % 64) & 1 == 1 {
                    for (x, y) in row.iter_mut().zip(b) {
                        *x ^= y;
                    }
                }
            }
            let Some(lead) = (0..words * 64).find(|&k| row[k / 64] >> (k % 64) & 1 == 1) else {
                continue;
            };
            basis.push((lead, row));
            let fb = self.loop_report(&nodes, ns, es.map(|e| edges[e]));
            if let Some(fb) = fb {
                out.push(fb);
            }
        }
        out
    }

    fn loop_report(&self, nd: &Nodes, nodes: [usize; 4], edges: [Edge; 4]) -> Option<FourBar> {
        let (m, poses) = (self.m, self.poses);
        let (gnode, rep_body, drive_joints) = (nd.gnode, &nd.rep_body, &nd.drive_joints);
        // The drive in the loop, else the one moving its parts.
        let col = self
            .cols
            .iter()
            .find(|c| {
                c.joint
                    .is_some_and(|j| edges.iter().any(|e| e.via.contains(&Some(j))))
            })
            .unwrap_or_else(|| {
                drive_for(
                    m,
                    self.cols,
                    self.comp,
                    nodes.iter().find_map(|&x| rep_body[x]),
                )
            });
        let (dv, dname, dunit) = (&col.vals[..], col.name.as_str(), col.unit.as_str());
        let name_of = |x: usize| -> String {
            match rep_body[x] {
                Some(b) => m.bodies[b].name.clone(),
                None => "ground".into(),
            }
        };
        // edges[i] joins nodes[i] and nodes[i+1].
        let rot_of = |x: usize| -> f64 {
            match rep_body[x] {
                Some(b) => poses.iter().map(|t| rot_angle(&t[b])).fold(0.0, f64::max),
                None => 0.0,
            }
        };
        let fi = if nodes.contains(&gnode) {
            nodes.iter().position(|&x| x == gnode)?
        } else {
            (0..4).min_by(|&a, &b| rot_of(nodes[a]).total_cmp(&rot_of(nodes[b])))?
        };
        // Rotate so the frame is first: frame, x, c, y.
        let ns: Vec<usize> = (0..4).map(|k| nodes[(fi + k) % 4]).collect();
        let es: Vec<Edge> = (0..4).map(|k| edges[(fi + k) % 4]).collect();
        let n = es[0].axis;
        let u = perpendicular(n);
        let w = n.cross(u);
        let flat = |p: Vec3| [p.dot(u), p.dot(w)];
        let paths: Vec<Vec<[f64; 2]>> = es
            .iter()
            .map(|e| pin_path(e, rep_body, poses).into_iter().map(flat).collect())
            .collect();
        // Pins: es[0] frame-x, es[1] x-c, es[2] c-y, es[3] y-frame.
        let rel = |k: usize, from: usize, to: usize| -> [f64; 2] {
            [
                paths[to][k][0] - paths[from][k][0],
                paths[to][k][1] - paths[from][k][1],
            ]
        };
        let nf = poses.len();
        let swing_of = |from: usize, to: usize| -> f64 {
            // Rotation of the link from pin `from` to pin `to` relative to the frame (pins 3 -> 0).
            let mut a: Vec<f64> = (0..nf)
                .map(|k| ang2(rel(k, 0, 3), rel(k, from, to)))
                .collect();
            unwrap(&mut a);
            let lo = a.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = a.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            hi - lo
        };
        let sx = swing_of(0, 1);
        let sy = swing_of(3, 2);
        let drives_x = es[0].joint.is_some_and(|j| drive_joints.contains(&j));
        let drives_y = es[3].joint.is_some_and(|j| drive_joints.contains(&j));
        let x_input = if drives_x != drives_y {
            drives_x
        } else {
            sx >= sy
        };
        // Order as frame, input, coupler, output; pins frame-input, input-coupler, coupler-output,
        // output-frame.
        let (ni, no, pfi, pic, pco, pof) = if x_input {
            (ns[1], ns[3], 0, 1, 2, 3)
        } else {
            (ns[3], ns[1], 3, 2, 1, 0)
        };
        let nc = ns[2];
        let nfr = ns[0];
        let len = |a: usize, b: usize| {
            let d = rel(0, a, b);
            d[0].hypot(d[1])
        };
        let lengths = [len(pfi, pof), len(pfi, pic), len(pic, pco), len(pco, pof)];
        if lengths.iter().any(|l| *l < 1e-9 * m.length_scale) {
            return None;
        }
        let frame_name = if nfr == gnode {
            es.iter()
                .filter_map(|e| e.joint)
                .find_map(|j| {
                    let jt = &m.joints[j];
                    jt.parent
                        .filter(|&p| !m.joints.iter().any(|x| x.child == p))
                        .map(|p| m.bodies[p].name.clone())
                })
                .unwrap_or_else(|| name_of(nfr))
        } else {
            name_of(nfr)
        };
        let names = [frame_name, name_of(ni), name_of(nc), name_of(no)];
        let mut sorted = lengths;
        sorted.sort_by(f64::total_cmp);
        let (s, p, q, l) = (sorted[0], sorted[1], sorted[2], sorted[3]);
        let tol = 1e-3 * l;
        let shortest = (0..4)
            .filter(|&k| (lengths[k] - s).abs() <= tol)
            .collect::<Vec<_>>();
        let (class, grashof, why) = if (s + l - p - q).abs() <= tol {
            (
                "change point",
                true,
                format!("{} + {} = {} + {}", fmt(s), fmt(l), fmt(p), fmt(q)),
            )
        } else if s + l < p + q {
            let c = if shortest.contains(&0) {
                "double-crank"
            } else if shortest.contains(&1) || shortest.contains(&3) {
                "crank-rocker"
            } else {
                "double-rocker"
            };
            (
                c,
                true,
                format!("Grashof, {} + {} < {} + {}", fmt(s), fmt(l), fmt(p), fmt(q)),
            )
        } else {
            (
                "triple-rocker",
                false,
                format!(
                    "non-Grashof, {} + {} > {} + {}",
                    fmt(s),
                    fmt(l),
                    fmt(p),
                    fmt(q)
                ),
            )
        };

        if sx.max(sy) < 1e-6 {
            return Some(FourBar {
                lines: vec![format!(
                    "four-bar {} ({}): {class} ({why}); it does not move in this run",
                    names.join(", "),
                    lengths
                        .iter()
                        .map(|x| fmt(*x))
                        .collect::<Vec<_>>()
                        .join(", "),
                )],
                links: names,
                lengths,
                class: class.into(),
                grashof,
                transmission: None,
                worst: None,
                worst_at: None,
                input_turns: false,
                output_swing: None,
                time_ratio: None,
                dead_centres: Vec::new(),
                toggles: Vec::new(),
            });
        }

        // Motion.
        let mut th_in: Vec<f64> = (0..nf)
            .map(|k| ang2(rel(k, pfi, pof), rel(k, pfi, pic)))
            .collect();
        let mut th_out: Vec<f64> = (0..nf)
            .map(|k| ang2(rel(k, pfi, pof), rel(k, pof, pco)))
            .collect();
        unwrap(&mut th_in);
        unwrap(&mut th_out);
        let span = |v: &[f64]| {
            v.iter().copied().fold(f64::NEG_INFINITY, f64::max)
                - v.iter().copied().fold(f64::INFINITY, f64::min)
        };
        let input_turns = span(&th_in) >= 2.0 * PI - 1e-3;
        let output_turns = span(&th_out) >= 2.0 * PI - 1e-3;
        let mu: Vec<f64> = (0..nf)
            .map(|k| {
                let a = rel(k, pco, pic);
                let b = rel(k, pco, pof);
                ang2(a, b).abs().to_degrees()
            })
            .collect();
        // Extremes between samples, from a parabola through the neighbours.
        let arg = |v: &[f64], better: &dyn Fn(f64, f64) -> bool| {
            let mut k = 0;
            for i in 1..v.len() {
                if better(v[i], v[k]) {
                    k = i;
                }
            }
            refine(dv, v, k, self.periodic)
        };
        let tmin = arg(&mu, &|a, b| a < b).1;
        let tmax = arg(&mu, &|a, b| a > b).1;
        let off: Vec<f64> = mu.iter().map(|x| x.min(180.0 - x)).collect();
        let (worst_at, worst) = arg(&off, &|a, b| a < b);
        let worst = worst.max(0.0);
        let cross_ic: Vec<f64> = (0..nf)
            .map(|k| {
                let a = rel(k, pfi, pic);
                let b = rel(k, pic, pco);
                (a[0] * b[1] - a[1] * b[0]) / (a[0].hypot(a[1]) * b[0].hypot(b[1])).max(1e-300)
            })
            .collect();
        let cross_co: Vec<f64> = (0..nf)
            .map(|k| {
                let a = rel(k, pco, pic);
                let b = rel(k, pco, pof);
                (a[0] * b[1] - a[1] * b[0]) / (a[0].hypot(a[1]) * b[0].hypot(b[1])).max(1e-300)
            })
            .collect();
        let dead_centres = crossings(&cross_ic, dv, self.periodic);
        let toggles = crossings(&cross_co, dv, self.periodic);
        let output_swing = (!output_turns).then(|| span(&th_out).to_degrees());
        let time_ratio = if self.periodic && input_turns && !output_turns {
            strokes_of(dv, &th_out).map(|(a, b, _, _)| a.max(b) / a.min(b).max(1e-12))
        } else {
            None
        };

        let mut lines = Vec::new();
        let turning = match (input_turns, output_turns) {
            (true, true) => format!("{} and {} turn fully", names[1], names[3]),
            (true, false) => format!(
                "{} turns fully, {} swings {}°",
                names[1],
                names[3],
                fmt(output_swing.unwrap_or(0.0))
            ),
            (false, true) => format!("{} turns fully, {} rocks", names[3], names[1]),
            (false, false) => format!(
                "{} swings {}°, {} {}°",
                names[1],
                fmt(span(&th_in).to_degrees()),
                names[3],
                fmt(output_swing.unwrap_or(0.0))
            ),
        };
        lines.push(format!(
            "four-bar {} ({}): {class} ({why}); {turning}",
            names.join(", "),
            lengths
                .iter()
                .map(|x| fmt(*x))
                .collect::<Vec<_>>()
                .join(", "),
        ));
        lines.push(format!(
            "  transmission angle {}..{}° (worst {}° at {dname}={}{dunit})",
            fmt1(tmin),
            fmt1(tmax),
            fmt1(worst),
            fmt1(worst_at)
        ));
        if let Some((out, back, _, _)) = time_ratio.and_then(|_| strokes_of(dv, &th_out)) {
            lines.push(format!(
                "  {} time ratio {}: out over {}° of the drive, back over {}°",
                names[3],
                fmt(out.max(back) / out.min(back).max(1e-12)),
                fmt1(out),
                fmt1(back)
            ));
        }
        if !dead_centres.is_empty() && !output_turns {
            lines.push(format!(
            "  dead centres ({} in line with {}: {} reverses there, and could not drive {} round) at {dname}={}",
            names[1],
            names[2],
            names[3],
            names[1],
            list(&dead_centres, dunit)
        ));
        }
        if !toggles.is_empty() {
            lines.push(format!(
            "  ERROR toggle: {} and {} line up at {dname}={}, where {} cannot move {}; keep the drive short of it or change the lengths",
            names[2],
            names[3],
            list(&toggles, dunit),
            names[1],
            names[3]
        ));
        } else if worst < self.err {
            lines.push(format!(
            "  ERROR transmission angle drops to {}° (below {}°) at {dname}={}{dunit}: {} pushes almost along {} there, so the pins carry many times the load; change the lengths (or accept it with linkage_config(error=...))",
            fmt1(worst),
            fmt1(self.err),
            fmt1(worst_at),
            names[2],
            names[3]
        ));
        } else if worst < self.warn {
            lines.push(format!(
            "  note: transmission angle drops to {}° (below {}°) at {dname}={}{dunit}: expect high pin loads there",
            fmt1(worst),
            fmt1(self.warn),
            fmt1(worst_at)
        ));
        }
        if class == "change point" {
            lines.push(
            "  note: change point: where all four pins line up it can fold either way (open or crossed); keep it clear of that pose or add a stop"
                .into(),
        );
        }
        Some(FourBar {
            links: names,
            lengths,
            class: class.into(),
            grashof,
            transmission: Some([tmin, tmax]),
            worst: Some(worst),
            worst_at: Some(worst_at),
            input_turns,
            output_swing,
            time_ratio,
            dead_centres,
            toggles,
            lines,
        })
    }
}

fn sliders(
    m: &Mechanism,
    run: &Run,
    poses: &[Vec<Rigid>],
    cols: &[DriveCol],
    comp: &[usize],
    rep: &mut LinkageReport,
) {
    let vals: Vec<Vec<f64>> = run
        .frames
        .iter()
        .zip(poses)
        .map(|(f, t)| m.joint_values(&f.q, t))
        .collect();
    for (ji, j) in m.joints.iter().enumerate() {
        if !matches!(j.kind, JointKind::Slider) {
            continue;
        }
        let y: Vec<f64> = vals.iter().map(|v| v[ji]).collect();
        let lo = y.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = y.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if hi - lo < 1e-9 * m.length_scale {
            continue;
        }
        let col = drive_for(m, cols, comp, Some(j.child));
        if let Some((out, back, lo, hi)) = strokes_of(&col.vals, &y) {
            rep.strokes.push(Stroke {
                joint: j.name.clone(),
                stroke: hi - lo,
                travel: [lo, hi],
                out_deg: out,
                back_deg: back,
                time_ratio: out.max(back) / out.min(back).max(1e-12),
            });
        }
    }
}

/// Longest stretch of `pts` (wrapping when closed) that stays within `tol` of its chord.
fn straightest(pts: &[Vec3], closed: bool, tol: f64) -> Option<(usize, usize, f64, f64)> {
    let n = if closed { pts.len() - 1 } else { pts.len() };
    if n < 3 {
        return None;
    }
    let at = |k: usize| pts[k % n];
    let mut best: Option<(usize, usize, f64, f64)> = None;
    for i in 0..n {
        let jmax = if closed { i + n - 1 } else { n - 1 };
        let mut j = i + 2;
        while j <= jmax {
            let (a, b) = (at(i), at(j));
            let ab = sub(b, a);
            let l = ab.len();
            if l < 1e-12 {
                break;
            }
            let dir = mul(ab, 1.0 / l);
            let mut dev: f64 = 0.0;
            for k in i + 1..j {
                let d = sub(at(k), a);
                let along = d.dot(dir);
                dev = dev.max(sub(d, mul(dir, along)).len());
                if along < -tol || along > l + tol {
                    dev = f64::INFINITY;
                }
            }
            if dev > tol {
                break;
            }
            if best.is_none_or(|b| l > b.2) {
                best = Some((i, j, l, dev));
            }
            j += 1;
        }
    }
    best
}

/// The traced paths of a run, with the drive's name and unit.
/// The traced paths of a run.
pub(crate) fn trace_run(m: &Mechanism, run: &Run, poses: &[Vec<Rigid>]) -> Vec<TraceReport> {
    let cols = drive_cols(m, run);
    let comp = components(m);
    let periodic = one_turn(m) && run.bind.is_none();
    let mut notes = Vec::new();
    traces(m, poses, &cols, &comp, periodic, &mut notes)
}

fn traces(
    m: &Mechanism,
    poses: &[Vec<Rigid>],
    cols: &[DriveCol],
    comp: &[usize],
    periodic: bool,
    notes: &mut Vec<String>,
) -> Vec<TraceReport> {
    let mut out = Vec::new();
    for tr in &m.traces {
        let Some(b) = m.bodies.iter().position(|x| x.name == tr.part) else {
            notes.push(format!(
                "trace '{}': '{}' is not a part in the final scene",
                tr.name, tr.part
            ));
            continue;
        };
        let col = drive_for(m, cols, comp, Some(b));
        let dv = &col.vals;
        let pts: Vec<Vec3> = poses.iter().map(|t| t[b].apply(tr.point)).collect();
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for p in &pts {
            for (k, c) in [p.x, p.y, p.z].into_iter().enumerate() {
                min[k] = min[k].min(c);
                max[k] = max[k].max(c);
            }
        }
        let length: f64 = pts.windows(2).map(|w| sub(w[1], w[0]).len()).sum();
        let diag = Vec3::new(max[0] - min[0], max[1] - min[1], max[2] - min[2]).len();
        let closed = periodic
            && pts.len() > 2
            && sub(pts[pts.len() - 1], pts[0]).len() <= 1e-6 * m.length_scale.max(diag);
        let tol = (0.0025 * diag).max(0.02 / m.unit_mm);
        let straight = straightest(&pts, closed, tol).and_then(|(i, j, l, dev)| {
            let n = if closed { pts.len() - 1 } else { pts.len() };
            // Past the end of a closed path, the drive value wraps to the start.
            let x = |k: usize| if k >= n { dv[k - n] } else { dv[k] };
            (l >= 0.35 * diag && diag > 0.0).then(|| Straight {
                length: l,
                deviation: dev,
                from: x(i),
                to: x(j),
            })
        });
        out.push(TraceReport {
            name: tr.name.clone(),
            part: tr.part.clone(),
            min,
            max,
            length,
            closed,
            straight,
            points: pts,
            drive: dv.clone(),
            drive_name: col.name.clone(),
            drive_unit: col.unit.clone(),
        });
    }
    out
}

impl LinkageReport {
    /// Hard failures (lines starting with ERROR).
    pub fn errors(&self) -> usize {
        self.four_bars
            .iter()
            .flat_map(|f| &f.lines)
            .filter(|l| l.trim_start().starts_with("ERROR"))
            .count()
    }

    pub fn text(&self) -> String {
        let mut o = String::new();
        for f in &self.four_bars {
            for l in &f.lines {
                o.push_str(&format!("  {l}\n"));
            }
        }
        for s in &self.strokes {
            o.push_str(&format!(
                "  slider {}: stroke {} ({}..{}), out over {}° of the drive, back over {}°: time ratio {}{}\n",
                s.joint,
                fmt(s.stroke),
                fmt(s.travel[0]),
                fmt(s.travel[1]),
                fmt1(s.out_deg),
                fmt1(s.back_deg),
                fmt(s.time_ratio),
                if s.time_ratio > 1.05 { " (quick return)" } else { "" }
            ));
        }
        for t in &self.traces {
            let size: Vec<String> = (0..3)
                .filter(|&k| t.max[k] - t.min[k] > 1e-9)
                .map(|k| fmt(t.max[k] - t.min[k]))
                .collect();
            let axes = ["x", "y", "z"];
            let ext: Vec<String> = (0..3)
                .map(|k| {
                    if t.max[k] - t.min[k] > 1e-9 {
                        format!("{} {}..{}", axes[k], fmt(t.min[k]), fmt(t.max[k]))
                    } else {
                        format!("{} {}", axes[k], fmt(t.min[k]))
                    }
                })
                .collect();
            if size.is_empty() {
                o.push_str(&format!(
                    "  trace {} on {}: does not move ({})\n",
                    t.name,
                    t.part,
                    ext.join(", ")
                ));
                continue;
            }
            o.push_str(&format!(
                "  trace {} on {}: {} (size {}), path length {}{}\n",
                t.name,
                t.part,
                ext.join(", "),
                size.join(" x "),
                fmt(t.length),
                if t.closed { ", closed" } else { "" }
            ));
            if let Some(s) = &t.straight {
                o.push_str(&format!(
                    "    straight for {} within ±{} ({}={}..{}{})\n",
                    fmt(s.length),
                    fmt(s.deviation),
                    t.drive_name,
                    fmt1(s.from),
                    fmt1(s.to),
                    t.drive_unit
                ));
            }
        }
        for n in &self.notes {
            o.push_str(&format!("  note: {n}\n"));
        }
        o
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn time_ratio_of_a_skewed_wave() {
        // Rises over 240° and falls over 120° (the curvature jumps at the peaks, so the parabolic
        // refinement is good to a fraction of a step only).
        let x: Vec<f64> = (0..=360).map(f64::from).collect();
        let y: Vec<f64> = x
            .iter()
            .map(|&d| {
                let d = d % 360.0;
                if d < 240.0 {
                    -(PI * d / 240.0).cos()
                } else {
                    (PI * (d - 240.0) / 120.0).cos()
                }
            })
            .collect();
        let (a, b, lo, hi) = strokes_of(&x, &y).expect("strokes");
        assert!(
            (lo + 1.0).abs() < 1e-3 && (hi - 1.0).abs() < 1e-3,
            "{lo} {hi}"
        );
        assert!(
            (a - 240.0).abs() < 1.0 && (b - 120.0).abs() < 1.0,
            "{a} {b}"
        );
    }
}
