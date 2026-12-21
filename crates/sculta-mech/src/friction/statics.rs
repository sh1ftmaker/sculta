//! Quasi-static friction at each pose of a run.
//!
//! Reactions come from Lagrange multipliers: with the constraint rows Φ(q), one row per drive and
//! one per variable resting on a stop, `Jᵀλ = -∇V + Q_f` is solved in the least-squares,
//! minimum-norm sense. A drive row's multiplier is the drive's effort. The load a joint carries is
//! found by virtual work: its moved side is given a small rigid twist with q held, and the rate of
//! change of `V + λ·Φ` (less the work of the contact forces that the multipliers do not carry) is
//! the wrench the joint exerts. Coulomb friction from those loads opposes each joint's, mesh's and
//! contact's motion per unit of drive motion (the path tangent); it changes the multipliers, so
//! the two are iterated to a fixed point. When the iteration gains instead of settling, friction
//! grows faster than it is overcome: the mechanism jams there.

use super::model::{Friction, JointGeom, MeshKind};
use super::table;
use crate::decl::JointKind;
use crate::mechanism::{AngleRefs, CouplingModel, Mechanism, Run};
use crate::rigid::{add, mul, sub, v, Rigid};
use sculta_core::math::Vec3;

const MAX_IT: usize = 300;

/// Which part of the mechanism rubs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Elem {
    /// Index into `Friction::joints`.
    Joint(usize),
    /// Index into `Friction::couplings`.
    Coupling(usize),
    /// Index into `Friction::slots`.
    Slot(usize),
}

/// One element's state at a pose.
#[derive(Debug, Clone, Copy, Default)]
pub struct ElemState {
    /// Normal load, N.
    pub normal: f64,
    /// Friction: N·mm for a turning joint or mesh, N for a slide.
    pub friction: f64,
    /// Rate at which this element's friction absorbs work along the motion (N·mm per unit of
    /// path parameter); its share of the total is its share of the losses.
    pub power: f64,
    /// Slider: guide length (mm) and the push's offsets off the guide's line square to its two
    /// pairs of faces (mm).
    pub guide: Option<(f64, f64, f64)>,
}

/// A force (N) and moment (N·mm) on a body at a point (model units, current pose).
#[derive(Debug, Clone, Copy)]
struct Wrench {
    body: usize,
    at: Vec3,
    f: Vec3,
    m: Vec3,
}

/// Transforms of every body at a pose and at the pose with each variable nudged.
struct Pose {
    q: Vec<f64>,
    refs: AngleRefs,
    t: Vec<Rigid>,
    inv: Vec<Rigid>,
    tp: Vec<Vec<Rigid>>,
    tm: Vec<Vec<Rigid>>,
    h: Vec<f64>,
}

impl Pose {
    fn new(m: &Mechanism, q: &[f64], refs: &AngleRefs) -> Self {
        let t = m.transforms(q);
        let inv = t.iter().map(|x| x.inverse()).collect();
        let mut tp = Vec::with_capacity(m.nvar);
        let mut tm = Vec::with_capacity(m.nvar);
        let mut h = Vec::with_capacity(m.nvar);
        let mut qq = q.to_vec();
        for i in 0..m.nvar {
            let hi = if m.var_angular[i] {
                1e-6
            } else {
                1e-6 * m.length_scale
            };
            qq[i] = q[i] + hi;
            tp.push(m.transforms(&qq));
            qq[i] = q[i] - hi;
            tm.push(m.transforms(&qq));
            qq[i] = q[i];
            h.push(hi);
        }
        Pose {
            q: q.to_vec(),
            refs: refs.clone(),
            t,
            inv,
            tp,
            tm,
            h,
        }
    }

    /// Angular velocity of body `b` per unit of variable `i` (zero for the ground).
    fn omega(&self, b: Option<usize>, i: usize) -> Vec3 {
        let Some(b) = b else {
            return v(0.0, 0.0, 0.0);
        };
        let (rp, rm, r) = (&self.tp[i][b].r, &self.tm[i][b].r, &self.t[b].r);
        let mut w = [[0.0; 3]; 3];
        for (a, row) in w.iter_mut().enumerate() {
            for (c, x) in row.iter_mut().enumerate() {
                let mut s = 0.0;
                for k in 0..3 {
                    s += (rp[a][k] - rm[a][k]) * r[c][k];
                }
                *x = s / (2.0 * self.h[i]);
            }
        }
        v(
            0.5 * (w[2][1] - w[1][2]),
            0.5 * (w[0][2] - w[2][0]),
            0.5 * (w[1][0] - w[0][1]),
        )
    }

    /// Velocity of the material point of body `b` now at `p`, per unit of variable `i`.
    fn vel(&self, b: Option<usize>, p: Vec3, i: usize) -> Vec3 {
        let Some(b) = b else {
            return v(0.0, 0.0, 0.0);
        };
        let p0 = self.inv[b].apply(p);
        mul(
            sub(self.tp[i][b].apply(p0), self.tm[i][b].apply(p0)),
            0.5 / self.h[i],
        )
    }

    fn vels(&self, b: Option<usize>, p: Vec3) -> Vec<Vec3> {
        (0..self.h.len()).map(|i| self.vel(b, p, i)).collect()
    }

    fn moved(&self, b: usize, i: usize, scale: f64) -> bool {
        let (p, m, t) = (&self.tp[i][b], &self.tm[i][b], &self.t[b]);
        let mut d = sub(p.t, t.t).len().max(sub(m.t, t.t).len()) / scale;
        for a in 0..3 {
            for c in 0..3 {
                d = d.max((p.r[a][c] - t.r[a][c]).abs());
            }
        }
        d > 1e-12
    }
}

/// Per-pose data for one joint that rubs.
struct JointPrep {
    fi: usize,
    centre: Vec3,
    axis: Vec3,
    axis2: Vec3,
    /// Bearing (or guide) length, model units.
    len: f64,
    /// Bodies on the moved side.
    side: Vec<bool>,
    /// Loop joint: its own rows.
    rows: Option<(usize, usize)>,
    /// dΦ/dδ per constraint row (rotation then translation), and dV/dδ.
    dphi: Vec<[f64; 6]>,
    dv: [f64; 6],
    /// Relative angular velocity and velocity at the centre, child against parent, per variable.
    om: Vec<Vec3>,
    vel: Vec<Vec3>,
}

/// Per-pose data for a coupling that rubs.
struct CouplingPrep {
    fi: usize,
    row: usize,
    /// Rates of the two parts of the mesh coordinate (efficiency-loss meshes).
    da: Vec<f64>,
    db: Vec<f64>,
    /// Contact point, and the velocities there of each side's material, per variable.
    p: Vec3,
    va: Vec<Vec3>,
    vb: Vec<Vec3>,
    /// Bodies that take the contact force (a side, b side).
    ba: usize,
    bb: usize,
    /// Geometry for the contact force: own axes, axis points and pitch radii, the line from a's
    /// axis to b's (skew), cam normal and follower direction, screw axis.
    ea: Vec3,
    eb: Vec3,
    ca: Vec3,
    cb: Vec3,
    dh: Vec3,
    n_hat: Vec3,
    s_hat: Vec3,
    tan_pa: f64,
}

/// One pose, ready for friction solves.
pub(crate) struct Prep {
    pose: Pose,
    nrows: usize,
    drive_row: Vec<usize>,
    /// Least-squares multipliers: λ = msol · b.
    msol: Vec<Vec<f64>>,
    grad_v: Vec<f64>,
    joints: Vec<JointPrep>,
    couplings: Vec<CouplingPrep>,
    /// Slot index, its first row, the slot tangent (current pose).
    slots: Vec<(usize, usize, Vec3)>,
    /// Drive push points (current pose): body on the moved side, the other side, point,
    /// velocity of the point per unit of the drive's variable.
    pushes: Vec<Option<Push>>,
}

/// Body on the moved side, the other side, point, velocity per unit of the drive's variable.
type Push = (usize, Option<usize>, Vec3, Vec3);

fn rows_of(kind: &JointKind) -> usize {
    match kind {
        JointKind::Ball => 3,
        JointKind::Universal { .. } => 4,
        _ => 6,
    }
}

/// Symmetric eigen-decomposition by Jacobi rotations: (eigenvalues, eigenvectors as columns).
fn jacobi(mut a: Vec<Vec<f64>>) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    let mut vv = vec![vec![0.0; n]; n];
    for (i, row) in vv.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _ in 0..100 {
        let mut off = 0.0;
        for (i, row) in a.iter().enumerate() {
            for x in &row[i + 1..] {
                off += x * x;
            }
        }
        if off < 1e-30 {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for row in a.iter_mut() {
                    let (akp, akq) = (row[p], row[q]);
                    row[p] = c * akp - s * akq;
                    row[q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for row in vv.iter_mut() {
                    let (vp, vq) = (row[p], row[q]);
                    row[p] = c * vp - s * vq;
                    row[q] = s * vp + c * vq;
                }
            }
        }
    }
    ((0..n).map(|i| a[i][i]).collect(), vv)
}

/// `M` with `λ = M b` the minimum-norm least-squares solution of `Jᵀ λ = b` (columns scaled).
fn lsq(j: &[Vec<f64>], nvar: usize) -> Vec<Vec<f64>> {
    let nr = j.len();
    let mut d = vec![0.0; nvar];
    for (c, dc) in d.iter_mut().enumerate() {
        let n2: f64 = j.iter().map(|r| r[c] * r[c]).sum();
        if n2 > 1e-300 {
            *dc = 1.0 / n2.sqrt();
        }
    }
    let js: Vec<Vec<f64>> = j
        .iter()
        .map(|r| r.iter().zip(&d).map(|(x, s)| x * s).collect())
        .collect();
    let mut g = vec![vec![0.0; nvar]; nvar];
    for r in &js {
        for a in 0..nvar {
            if r[a] == 0.0 {
                continue;
            }
            for b in 0..nvar {
                g[a][b] += r[a] * r[b];
            }
        }
    }
    let (ev, vecs) = jacobi(g);
    let top = ev.iter().fold(0.0f64, |a, &x| a.max(x.abs()));
    // G⁺ = V diag(1/σ) Vᵀ.
    let mut gp = vec![vec![0.0; nvar]; nvar];
    for (k, &s) in ev.iter().enumerate() {
        if s <= 1e-10 * top || s <= 0.0 {
            continue;
        }
        for a in 0..nvar {
            for b in 0..nvar {
                gp[a][b] += vecs[a][k] * vecs[b][k] / s;
            }
        }
    }
    // M = Js G⁺ D.
    let mut out = vec![vec![0.0; nvar]; nr];
    for (r, row) in js.iter().enumerate() {
        for c in 0..nvar {
            let mut s = 0.0;
            for k in 0..nvar {
                s += row[k] * gp[k][c];
            }
            out[r][c] = s * d[c];
        }
    }
    out
}

fn energy(m: &Mechanism, q: &[f64], t: &[Rigid], refs: &AngleRefs) -> f64 {
    m.energy_with(q, t, refs) + crate::loads::statics::potential_with(m, q, t)
}

fn bound(m: &Mechanism, vi: usize) -> Option<(f64, f64)> {
    if m.var_joint[vi] == usize::MAX {
        return crate::loads::contact::var_bound(m, vi);
    }
    let j = &m.joints[m.var_joint[vi]];
    (j.var == Some(vi) && j.kind.dofs() == 1)
        .then_some(j.range)
        .flatten()
}

fn on_stop(m: &Mechanism, vi: usize, x: f64, (lo, hi): (f64, f64)) -> bool {
    let tol = if m.var_angular[vi] {
        1e-6
    } else {
        1e-6 * m.length_scale
    };
    x <= lo + tol || x >= hi - tol
}

/// Variables on a stop at frame `k` that are still on it at frame `to`.
fn stays_on(m: &Mechanism, run: &Run, k: usize, to: usize) -> Vec<bool> {
    let (a, b) = (&run.frames[k].q, &run.frames[to].q);
    (0..m.nvar)
        .map(|vi| match bound(m, vi) {
            Some(r) => !on_stop(m, vi, a[vi], r) || on_stop(m, vi, b[vi], r),
            None => true,
        })
        .collect()
}

/// Rigid twist about `c`: component k < 3 turns about axis k, k >= 3 translates along k - 3.
fn twist(c: Vec3, k: usize, h: f64) -> Rigid {
    let e = [v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0)][k % 3];
    if k < 3 {
        Rigid::about_axis(c, e, h)
    } else {
        Rigid::translation(mul(e, h))
    }
}

fn axis_of(p: &Pose, b: Option<usize>, a: Vec3) -> Vec3 {
    match b {
        Some(b) => p.t[b].rotate(a).normalized(),
        None => a.normalized(),
    }
}

fn point_of(p: &Pose, b: Option<usize>, x: Vec3) -> Vec3 {
    match b {
        Some(b) => p.t[b].apply(x),
        None => x,
    }
}

/// Closest points of two lines.
fn closest(pa: Vec3, da: Vec3, pb: Vec3, db: Vec3) -> (Vec3, Vec3) {
    let w0 = sub(pa, pb);
    let c = da.dot(db);
    let (d, e) = (da.dot(w0), db.dot(w0));
    let den = (1.0 - c * c).max(1e-12);
    let sa = (c * e - d) / den;
    let sb = (e - c * d) / den;
    (add(pa, mul(da, sa)), add(pb, mul(db, sb)))
}

fn unit(x: Vec3) -> Vec3 {
    let l = x.len();
    if l > 1e-300 {
        mul(x, 1.0 / l)
    } else {
        v(0.0, 0.0, 0.0)
    }
}

impl Prep {
    /// Everything that depends on the pose alone.
    /// `stays(vi)`: a variable resting on a stop stays on it for the motion in hand (a stop
    /// only holds while the motion does not lift the part off it).
    pub(crate) fn new(
        m: &Mechanism,
        fr: &Friction,
        q: &[f64],
        refs: &AngleRefs,
        stays: &dyn Fn(usize) -> bool,
    ) -> Prep {
        let pose = Pose::new(m, q, refs);
        let nvar = m.nvar;
        let mut r0 = Vec::new();
        m.residuals_with(q, &pose.t, refs, &mut r0);
        let nrows = r0.len();
        // Constraint Jacobian and energy gradient, by central differences.
        let mut jt = vec![vec![0.0; nrows]; nvar];
        let mut grad_v = vec![0.0; nvar];
        let mut rp = Vec::new();
        let mut rm = Vec::new();
        let mut qq = q.to_vec();
        for i in 0..nvar {
            let h = pose.h[i];
            qq[i] = q[i] + h;
            m.residuals_with(&qq, &pose.tp[i], refs, &mut rp);
            let vp = energy(m, &qq, &pose.tp[i], refs);
            qq[i] = q[i] - h;
            m.residuals_with(&qq, &pose.tm[i], refs, &mut rm);
            let vm = energy(m, &qq, &pose.tm[i], refs);
            qq[i] = q[i];
            for r in 0..nrows.min(rp.len()).min(rm.len()) {
                jt[i][r] = (rp[r] - rm[r]) / (2.0 * h);
            }
            grad_v[i] = (vp - vm) / (2.0 * h);
        }
        let mut j: Vec<Vec<f64>> = (0..nrows)
            .map(|r| (0..nvar).map(|i| jt[i][r]).collect())
            .collect();
        let mut drive_row = Vec::new();
        for d in &m.drives {
            let mut row = vec![0.0; nvar];
            row[d.var] = 1.0;
            drive_row.push(j.len());
            j.push(row);
        }
        // Variables resting on a stop.
        for vi in 0..nvar {
            if m.drives.iter().any(|d| d.var == vi) {
                continue;
            }
            if let Some((lo, hi)) = bound(m, vi) {
                if on_stop(m, vi, q[vi], (lo, hi)) && stays(vi) {
                    let mut row = vec![0.0; nvar];
                    row[vi] = 1.0;
                    j.push(row);
                }
            }
        }
        let msol = lsq(&j, nvar);

        // Loop rows.
        let mut loop_rows = vec![None; m.joints.len()];
        let mut at = 0;
        for &ji in &m.loops {
            let n = rows_of(&m.joints[ji].kind);
            loop_rows[ji] = Some((at, n));
            at += n;
        }
        let coupling_row0 = at;

        let mut prep = Prep {
            pose,
            nrows,
            drive_row,
            msol,
            grad_v,
            joints: Vec::new(),
            couplings: Vec::new(),
            slots: Vec::new(),
            pushes: Vec::new(),
        };
        prep.joints = fr
            .joints
            .iter()
            .enumerate()
            .filter(|(_, jf)| !matches!(jf.geom, JointGeom::None))
            .map(|(fi, jf)| prep.joint(m, fi, jf, loop_rows[jf.joint]))
            .collect();
        prep.couplings = fr
            .couplings
            .iter()
            .enumerate()
            .filter(|(_, cf)| !matches!(cf.kind, MeshKind::Ideal))
            .filter_map(|(fi, cf)| prep.coupling(m, fr, fi, cf, coupling_row0 + cf.coupling))
            .collect();
        let slot_row0 = coupling_row0 + m.couplings.len();
        prep.slots = fr
            .slots
            .iter()
            .map(|sf| {
                let s = &m.extras.slots[sf.slot];
                let x = s.s0 + q[s.var];
                let h = 1e-4 * m.length_scale;
                let tan = sub(s.path.point(x + h), s.path.point(x - h));
                let tan = unit(prep.pose.t[s.slotted].rotate(tan));
                (sf.slot, slot_row0 + 6 * sf.slot, tan)
            })
            .collect();
        prep.pushes = m
            .drives
            .iter()
            .enumerate()
            .map(|(di, d)| {
                let p = fr.drive_points.get(di).copied().flatten()?;
                let j = &m.joints[d.joint];
                let (moved, other) = if j.reversed {
                    (j.parent?, Some(j.child))
                } else {
                    (j.child, j.parent)
                };
                let at = prep.pose.t[moved].apply(p);
                let vel = prep.pose.vel(Some(moved), at, d.var);
                Some((moved, other, at, vel))
            })
            .collect();
        prep
    }

    fn joint(
        &self,
        m: &Mechanism,
        fi: usize,
        jf: &super::model::JointFriction,
        rows: Option<(usize, usize)>,
    ) -> JointPrep {
        let p = &self.pose;
        let j = &m.joints[jf.joint];
        let nb = m.bodies.len();
        let axis = axis_of(p, Some(j.child), j.axis);
        let axis2 = match (&j.kind, &jf.geom) {
            (JointKind::Universal { axis2 }, _) => axis_of(p, Some(j.child), *axis2),
            (_, JointGeom::Slide { face, .. }) => axis_of(p, j.parent, *face),
            _ => axis,
        };
        let pax = axis_of(p, j.parent, j.axis);
        let (centre, len) = match &jf.geom {
            JointGeom::Pin { centre, len, .. } => (point_of(p, Some(j.child), *centre), *len),
            JointGeom::Slide {
                parent,
                child,
                centre,
                w,
                ..
            } => {
                let x = sub(
                    point_of(p, Some(j.child), j.at),
                    point_of(p, j.parent, j.at),
                )
                .dot(pax);
                let lo = parent.0.max(child.0 + x);
                let hi = parent.1.min(child.1 + x);
                let len = (hi - lo).max(0.02 * w.max(1e-3 * m.length_scale));
                let c = add(*centre, mul(j.axis.normalized(), 0.5 * (lo + hi)));
                (point_of(p, j.parent, c), len)
            }
            JointGeom::Ball { centre, r } => (point_of(p, Some(j.child), *centre), *r),
            JointGeom::Cross { centre, r } => (point_of(p, Some(j.child), *centre), 6.0 * r),
            JointGeom::None => (j.at, 1.0),
        };
        // Moved side: bodies the joint's own variables move (tree), or the child alone (loop).
        let mut side = vec![false; nb];
        if j.tree {
            let scale = m.length_scale.max(1e-12);
            for (vi, _) in m.var_joint.iter().enumerate().filter(|v| *v.1 == jf.joint) {
                for (b, s) in side.iter_mut().enumerate() {
                    if p.moved(b, vi, scale) {
                        *s = true;
                    }
                }
            }
        } else {
            side[j.child] = true;
        }
        let hr = 1e-6;
        let ht = 1e-6 * m.length_scale;
        let mut dphi = vec![[0.0; 6]; self.nrows];
        let mut dv = [0.0; 6];
        let mut tt = p.t.clone();
        let mut rp = Vec::new();
        let mut rm = Vec::new();
        for k in 0..6 {
            let h = if k < 3 { hr } else { ht };
            let mut vals = [0.0; 2];
            for (si, sg) in [1.0, -1.0].into_iter().enumerate() {
                let d = twist(centre, k, sg * h);
                for b in 0..nb {
                    tt[b] = if side[b] {
                        d.then_after(&p.t[b])
                    } else {
                        p.t[b]
                    };
                }
                let out = if si == 0 { &mut rp } else { &mut rm };
                m.residuals_with(&p.q, &tt, &p.refs, out);
                if j.tree {
                    vals[si] = energy(m, &p.q, &tt, &p.refs);
                }
            }
            for r in 0..self.nrows.min(rp.len()).min(rm.len()) {
                dphi[r][k] = (rp[r] - rm[r]) / (2.0 * h);
            }
            dv[k] = (vals[0] - vals[1]) / (2.0 * h);
        }
        let parent_moving = j.parent;
        let om: Vec<Vec3> = (0..m.nvar)
            .map(|i| sub(p.omega(Some(j.child), i), p.omega(parent_moving, i)))
            .collect();
        let vel: Vec<Vec3> = (0..m.nvar)
            .map(|i| {
                sub(
                    p.vel(Some(j.child), centre, i),
                    p.vel(parent_moving, centre, i),
                )
            })
            .collect();
        JointPrep {
            fi,
            centre,
            axis,
            axis2,
            len,
            side,
            rows,
            dphi,
            dv,
            om,
            vel,
        }
    }

    fn coupling(
        &self,
        m: &Mechanism,
        fr: &Friction,
        fi: usize,
        cf: &super::model::CouplingFriction,
        row: usize,
    ) -> Option<CouplingPrep> {
        let p = &self.pose;
        let cp = &m.couplings[cf.coupling];
        let nvar = m.nvar;
        let zero = v(0.0, 0.0, 0.0);
        let mut out = CouplingPrep {
            fi,
            row,
            da: vec![0.0; nvar],
            db: vec![0.0; nvar],
            p: zero,
            va: vec![zero; nvar],
            vb: vec![zero; nvar],
            ba: cp.a_body,
            bb: cp.b_body,
            ea: zero,
            eb: zero,
            ca: zero,
            cb: zero,
            dh: zero,
            n_hat: zero,
            s_hat: zero,
            tan_pa: 0.0,
        };
        let prev = p.refs.get(cf.coupling).copied().unwrap_or([0.0; 3]);
        // Rates of the two halves of a pose-defined mesh coordinate.
        let halves = |out: &mut CouplingPrep| {
            for i in 0..nvar {
                let ap = m.coupling_angles(&cp.model, &p.tp[i], &prev);
                let am = m.coupling_angles(&cp.model, &p.tm[i], &prev);
                let d = |k: usize| (ap[k] - am[k]) / (2.0 * p.h[i]);
                match &cp.model {
                    CouplingModel::Rolling { ra, rb, s, .. } => {
                        out.da[i] = ra * (d(0) - d(2));
                        out.db[i] = s * rb * (d(1) - d(2));
                    }
                    CouplingModel::Crossed { ka, kb, .. } => {
                        out.da[i] = ka * d(0);
                        out.db[i] = kb * d(1);
                    }
                    _ => {}
                }
            }
        };
        match (&cf.kind, &cp.model) {
            (
                MeshKind::Spur { pa, .. },
                CouplingModel::Rolling {
                    a,
                    b,
                    ca,
                    cb,
                    n,
                    ra,
                    rb,
                    s,
                },
            ) => {
                halves(&mut out);
                // Centres moved along the axes into the teeth's mid-plane.
                let n0 = n.normalized();
                let mid = |c: Vec3| match cf.plane {
                    Some(z) => add(c, mul(n0, z - c.dot(n0))),
                    None => c,
                };
                let (pa_, pb_) = (p.t[*a].apply(mid(*ca)), p.t[*b].apply(mid(*cb)));
                let u = unit(sub(pb_, pa_));
                let pt = if *s > 0.0 || ra > rb {
                    add(pa_, mul(u, *ra))
                } else {
                    sub(pb_, mul(u, *rb))
                };
                out.p = pt;
                out.ca = pa_;
                out.cb = pb_;
                out.ea = p.t[*a].rotate(*n).normalized();
                out.tan_pa = pa.tan();
            }
            (
                MeshKind::Bevel { pa, .. },
                CouplingModel::Crossed {
                    a,
                    b,
                    ea,
                    eb,
                    ka,
                    kb,
                    ..
                },
            ) => {
                halves(&mut out);
                let (ja, jb) = (super::model::spin_of(m, *a)?, super::model::spin_of(m, *b)?);
                let (ea_, eb_) = (
                    p.t[*a].rotate(*ea).normalized(),
                    p.t[*b].rotate(*eb).normalized(),
                );
                let (ca_, cb_) = (
                    p.t[*a].apply(m.joints[ja].at),
                    p.t[*b].apply(m.joints[jb].at),
                );
                let (oa, ob) = closest(ca_, ea_, cb_, eb_);
                let o = mul(add(oa, ob), 0.5);
                let sin = ea_.cross(eb_).len().max(1e-6);
                let pt = add(
                    o,
                    mul(add(mul(ea_, kb.abs()), mul(eb_, ka.abs())), 1.0 / sin),
                );
                out.p = pt;
                out.ea = ea_;
                out.eb = eb_;
                out.ca = ca_;
                out.cb = cb_;
                out.tan_pa = pa.tan();
            }
            (MeshKind::Skew { ra, alpha_n, .. }, CouplingModel::Crossed { a, b, ea, eb, .. }) => {
                let (ja, jb) = (super::model::spin_of(m, *a)?, super::model::spin_of(m, *b)?);
                let (ea_, eb_) = (
                    p.t[*a].rotate(*ea).normalized(),
                    p.t[*b].rotate(*eb).normalized(),
                );
                let (ca_, cb_) = (
                    p.t[*a].apply(m.joints[ja].at),
                    p.t[*b].apply(m.joints[jb].at),
                );
                let (pa_, pb_) = closest(ca_, ea_, cb_, eb_);
                let dh = unit(sub(pb_, pa_));
                out.p = add(pa_, mul(dh, *ra));
                out.ea = ea_;
                out.eb = eb_;
                out.ca = pa_;
                out.cb = pb_;
                out.dh = dh;
                out.tan_pa = alpha_n.tan();
                out.va = p.vels(Some(*a), out.p);
                out.vb = p.vels(Some(*b), out.p);
            }
            (MeshKind::Rack { pa, r, .. }, CouplingModel::Linear { va, vb, ratio, .. }) => {
                out.da[*va] = -ratio;
                out.db[*vb] = 1.0;
                let jp = &m.joints[m.var_joint[*va]];
                let e = axis_of(p, Some(jp.child), jp.axis);
                let e0 = jp.axis.normalized();
                let c = p.t[cp.a_body].apply(match cf.plane {
                    Some(z) => add(jp.at, mul(e0, z - jp.at.dot(e0))),
                    None => jp.at,
                });
                let s_dir = unit(p.vel(
                    Some(cp.b_body),
                    p.t[cp.b_body].apply(m.bodies[cp.b_body].aabb.center()),
                    *vb,
                ));
                let to = sub(p.t[cp.b_body].apply(m.bodies[cp.b_body].aabb.center()), c);
                let u = unit(sub(sub(to, mul(e, to.dot(e))), mul(s_dir, to.dot(s_dir))));
                out.p = add(c, mul(u, *r));
                out.dh = u;
                out.s_hat = s_dir;
                out.tan_pa = pa.tan();
            }
            (MeshKind::Screw { r_m, .. }, CouplingModel::Linear { va, vb, .. }) => {
                let js = &m.joints[m.var_joint[*va]];
                let e = axis_of(p, Some(js.child), js.axis);
                let c0 = p.t[cp.a_body].apply(js.at);
                let nut_c = p.t[cp.b_body].apply(m.bodies[cp.b_body].aabb.center());
                let c = add(c0, mul(e, sub(nut_c, c0).dot(e)));
                let u = crate::rigid::perpendicular(e);
                out.p = add(c, mul(u, *r_m));
                out.ca = c;
                out.ea = e;
                out.s_hat = unit(p.vel(Some(cp.b_body), c, *vb));
                out.va = p.vels(Some(cp.a_body), out.p);
                out.vb = p.vels(Some(cp.b_body), out.p);
            }
            (
                MeshKind::Cam {
                    roller,
                    flat,
                    n,
                    d,
                    centre,
                    r0,
                    rolls,
                },
                CouplingModel::Table { va, vb, table, .. },
            ) => {
                let jc = &m.joints[m.var_joint[*va]];
                let jf = &m.joints[m.var_joint[*vb]];
                let nn = axis_of(p, Some(cp.a_body), *n);
                let dd = axis_of(p, jf.parent, *d);
                let c = point_of(p, Some(cp.a_body), *centre);
                let th = p.q[*va];
                let rr = r0 + table.eval(th);
                let hh = 1e-4;
                let y1 = (table.eval(th + hh) - table.eval(th - hh)) / (2.0 * hh);
                let side = nn.cross(dd);
                // The cam turns about its joint's axis; a negative axis reverses the profile.
                let sgn = jc.axis.normalized().dot(*n).signum();
                let y1 = y1 * sgn;
                let (nh, pt) = if *flat {
                    (dd, add(c, add(mul(dd, rr), mul(side, -y1))))
                } else {
                    let nh = unit(add(mul(dd, rr), mul(side, y1)));
                    let tip = add(c, mul(dd, rr));
                    (nh, sub(tip, mul(nh, *roller)))
                };
                out.p = pt;
                out.n_hat = nh;
                out.s_hat = unit(p.vel(Some(cp.b_body), pt, *vb));
                if let Some(rj) = rolls {
                    out.bb = m.joints[*rj].child;
                }
                out.va = p.vels(Some(cp.a_body), pt);
                out.vb = p.vels(Some(cp.b_body), pt);
                let _ = fr;
            }
            _ => return None,
        }
        Some(out)
    }
}

/// Smoothed sign.
fn sgn(x: f64, eps: f64) -> f64 {
    x / x.abs().max(eps)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Which coefficient a solve uses (data file section 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mu {
    /// Running: μk.
    Kinetic,
    /// From rest (breakaway, holding, jamming): max(μs, μk).
    Break,
    /// Worst case: the top of the band.
    Worst,
}

impl Mu {
    fn of(self, c: &table::Coeffs) -> f64 {
        match self {
            Mu::Kinetic => c.mu_k,
            Mu::Break => c.mu_break(),
            Mu::Worst => c.mu_worst(),
        }
    }
}

/// Normal load on a bearing of length `len_mm` from a side force `f` (N, square to the axis)
/// and a tilting moment `mo` (N·mm, square to the axis), taken at its two ends: with the
/// moment small both ends push the same way and carry |F|; past F·L/2 they push opposite ways
/// and carry 2|M|/L (data file 6.7, PBC-Schroeder).
fn two_contact(a: Vec3, f: Vec3, mo: Vec3, len_mm: f64) -> f64 {
    let m = mul(a.cross(mo), 1.0 / len_mm.max(1e-9));
    let h = mul(f, 0.5);
    add(h, m).len() + sub(h, m).len()
}

/// Result of one friction solve at a pose.
#[derive(Debug, Clone)]
pub struct Solved {
    /// Generalised effort of each drive along +q (N·mm per unit of its variable).
    pub effort: Vec<f64>,
    pub elems: Vec<ElemState>,
    /// The iteration gained: the dominant element.
    pub jam: Option<Elem>,
}

/// Element list in report order.
pub fn elements(fr: &Friction) -> Vec<Elem> {
    let mut out = Vec::new();
    for (i, j) in fr.joints.iter().enumerate() {
        if !matches!(j.geom, JointGeom::None) {
            out.push(Elem::Joint(i));
        }
    }
    for (i, c) in fr.couplings.iter().enumerate() {
        if !matches!(c.kind, MeshKind::Ideal) {
            out.push(Elem::Coupling(i));
        }
    }
    for i in 0..fr.slots.len() {
        out.push(Elem::Slot(i));
    }
    out
}

impl Prep {
    /// Path tangent (per unit of each drive's motion `xdot`) with the drives moving as given and
    /// the rest following.
    pub(crate) fn tangent(&self, xdot: &[f64]) -> Vec<f64> {
        let n = self.grad_v.len();
        let mut tau = vec![0.0; n];
        for (d, &x) in xdot.iter().enumerate() {
            if x == 0.0 {
                continue;
            }
            let row = &self.msol[self.drive_row[d]];
            for i in 0..n {
                tau[i] += x * row[i];
            }
        }
        tau
    }

    fn lambda(&self, b: &[f64]) -> Vec<f64> {
        self.msol.iter().map(|r| dot(r, b)).collect()
    }

    /// The wrench (force N, moment N·mm about its centre) joint `jp` exerts on its moved side.
    fn reaction(&self, m: &Mechanism, jp: &JointPrep, lam: &[f64], wr: &[Wrench]) -> (Vec3, Vec3) {
        let mm = m.unit_mm;
        let mut d = [0.0; 6];
        match jp.rows {
            Some((r0, n)) => {
                for r in r0..r0 + n {
                    for (k, dk) in d.iter_mut().enumerate() {
                        *dk += lam[r] * jp.dphi[r][k];
                    }
                }
            }
            None => {
                d = jp.dv;
                for (r, row) in jp.dphi.iter().enumerate() {
                    if lam[r] == 0.0 {
                        continue;
                    }
                    for k in 0..6 {
                        d[k] += lam[r] * row[k];
                    }
                }
                for w in wr {
                    if !jp.side[w.body] {
                        continue;
                    }
                    let mo = add(mul(sub(w.at, jp.centre).cross(w.f), mm), w.m);
                    d[0] -= mo.x;
                    d[1] -= mo.y;
                    d[2] -= mo.z;
                    d[3] -= w.f.x * mm;
                    d[4] -= w.f.y * mm;
                    d[5] -= w.f.z * mm;
                }
            }
        }
        (v(d[3] / mm, d[4] / mm, d[5] / mm), v(d[0], d[1], d[2]))
    }

    /// Solve for the efforts with friction, moving along `tau` (per unit of path parameter).
    /// `stat`: static coefficients (holding check).
    pub(crate) fn solve(&self, m: &Mechanism, fr: &Friction, tau: &[f64], which: Mu) -> Solved {
        let nvar = m.nvar;
        let mm = m.unit_mm;
        let elems = elements(fr);
        let b0: Vec<f64> = self.grad_v.iter().map(|g| -g).collect();
        let mut lam = self.lambda(&b0);
        let tscale = tau
            .iter()
            .enumerate()
            .map(|(i, t)| {
                if m.var_angular[i] {
                    t.abs()
                } else {
                    t.abs() / m.length_scale
                }
            })
            .fold(0.0f64, f64::max);
        let eps_a = 1e-7 * tscale.max(1e-12);
        let eps_l = eps_a * m.length_scale;
        let mu_of = |c: &table::Coeffs| which.of(c);
        let mut wr: Vec<Wrench> = Vec::new();
        let mut states = vec![ElemState::default(); elems.len()];
        let mut last_eff: Option<Vec<f64>> = None;
        let mut last_fr: Vec<f64> = Vec::new();
        let mut steps: Vec<f64> = Vec::new();
        let mut jam = None;
        let scale = (self.grad_v.iter().map(|g| g.abs()).fold(0.0, f64::max)
            + crate::loads::report::load_scale(m))
        .max(1e-9);
        let rate = |g: &[f64]| dot(g, tau);
        for it in 0..MAX_IT {
            let mut qf = vec![0.0; nvar];
            let mut nwr: Vec<Wrench> = Vec::new();
            // Drive push points, from the current efforts; the reactions see them with the
            // contact and friction wrenches of the last pass.
            let mut wr_now = wr.clone();
            for (di, push) in self.pushes.iter().enumerate() {
                if let Some((body, other, at, vel)) = push {
                    let e = -lam[self.drive_row[di]];
                    let v2 = vel.dot(*vel);
                    if v2 > 1e-300 {
                        let f = mul(*vel, e / (v2 * mm));
                        wr_now.push(Wrench {
                            body: *body,
                            at: *at,
                            f,
                            m: v(0.0, 0.0, 0.0),
                        });
                        if let Some(o) = other {
                            wr_now.push(Wrench {
                                body: *o,
                                at: *at,
                                f: mul(f, -1.0),
                                m: v(0.0, 0.0, 0.0),
                            });
                        }
                    }
                }
            }
            for (ei, el) in elems.iter().enumerate() {
                let mut st = ElemState::default();
                match *el {
                    Elem::Joint(fi) => {
                        let Some(jp) = self.joints.iter().find(|j| j.fi == fi) else {
                            continue;
                        };
                        let jf = &fr.joints[fi];
                        let j = &m.joints[jf.joint];
                        let mu = mu_of(&jf.c);
                        let (f, mo) = self.reaction(m, jp, &lam, &wr_now);
                        let a = jp.axis;
                        let f_ax = f.dot(a);
                        let f_perp = sub(f, mul(a, f_ax));
                        let m_ax = mo.dot(a);
                        let m_perp = sub(mo, mul(a, m_ax));
                        let m_t = m_perp.len();
                        let len_mm = jp.len * mm;
                        let side = two_contact(a, f_perp, m_perp, len_mm);
                        let child = Some(j.child);
                        let mut push_rot = |torque: f64, ax: Vec3, st: &mut ElemState| {
                            let g: Vec<f64> = jp.om.iter().map(|o| o.dot(ax)).collect();
                            let s = sgn(rate(&g), eps_a);
                            for i in 0..nvar {
                                qf[i] -= torque * s * g[i];
                            }
                            st.power += torque * s * rate(&g);
                            nwr.push(Wrench {
                                body: j.child,
                                at: jp.centre,
                                f: v(0.0, 0.0, 0.0),
                                m: mul(ax, -torque * s),
                            });
                            if let Some(pb) = j.parent {
                                nwr.push(Wrench {
                                    body: pb,
                                    at: jp.centre,
                                    f: v(0.0, 0.0, 0.0),
                                    m: mul(ax, torque * s),
                                });
                            }
                        };
                        match &jf.geom {
                            JointGeom::Pin { r, thrust, .. } => {
                                // A run-in printed pin rubs at (4/π) μ F r; a bearing at μ F r.
                                let k = if jf.bearing.is_some() {
                                    1.0
                                } else {
                                    table::PIN_FACTOR
                                };
                                let rmm = k * r * mm;
                                let radial = side;
                                if matches!(j.kind, JointKind::Cylindrical) {
                                    let t = mu * rmm * radial;
                                    push_rot(t, a, &mut st);
                                    let g: Vec<f64> = jp.vel.iter().map(|x| x.dot(a)).collect();
                                    let fs = mu * radial;
                                    let s = sgn(rate(&g), eps_l);
                                    for i in 0..nvar {
                                        qf[i] -= fs * mm * s * g[i];
                                    }
                                    st.power += fs * mm * s * rate(&g);
                                    st.normal = radial;
                                    st.friction = t;
                                } else {
                                    let t =
                                        mu * (rmm * radial + thrust * mm * f_ax.abs()) + jf.drag;
                                    push_rot(t, a, &mut st);
                                    st.normal = radial + f_ax.abs();
                                    st.friction = t;
                                }
                            }
                            JointGeom::Slide { w, .. } => {
                                let wmm = w * mm;
                                // Flat guide faces: each pair takes its own share.
                                let u = jp.axis2;
                                let vv = a.cross(u);
                                let flat: f64 = [u, vv]
                                    .iter()
                                    .map(|e| {
                                        two_contact(
                                            a,
                                            mul(*e, f_perp.dot(*e)),
                                            mul(a.cross(*e), m_perp.dot(a.cross(*e))),
                                            len_mm,
                                        )
                                    })
                                    .sum();
                                let load = flat + m_ax.abs() / (0.5 * wmm);
                                let fs = mu * load;
                                let g: Vec<f64> = jp.vel.iter().map(|x| x.dot(a)).collect();
                                let s = sgn(rate(&g), eps_l);
                                for i in 0..nvar {
                                    qf[i] -= fs * mm * s * g[i];
                                }
                                st.power += fs * mm * s * rate(&g);
                                nwr.push(Wrench {
                                    body: j.child,
                                    at: jp.centre,
                                    f: mul(a, -fs * s),
                                    m: v(0.0, 0.0, 0.0),
                                });
                                if let Some(pb) = j.parent {
                                    nwr.push(Wrench {
                                        body: pb,
                                        at: jp.centre,
                                        f: mul(a, fs * s),
                                        m: v(0.0, 0.0, 0.0),
                                    });
                                }
                                st.normal = load;
                                st.friction = fs;
                                // Lever arm of the push about the guide's line: the drive's
                                // push point off that line, else the reaction's own.
                                let pushed = self
                                    .pushes
                                    .iter()
                                    .flatten()
                                    .filter(|p| jp.side[p.0])
                                    .map(|p| {
                                        let d = sub(p.2, jp.centre);
                                        (d.dot(u).abs() * mm, d.dot(vv).abs() * mm)
                                    })
                                    .max_by(|x, y| (x.0 + x.1).total_cmp(&(y.0 + y.1)));
                                let (eu, ev) =
                                    pushed.unwrap_or(if f_ax.abs() > 1e-9 * (1.0 + m_t) {
                                        (m_t / f_ax.abs(), 0.0)
                                    } else {
                                        (0.0, 0.0)
                                    });
                                st.guide = Some((len_mm, eu, ev));
                            }
                            JointGeom::Ball { r, .. } => {
                                let t = mu * r * mm * f.len();
                                let w: Vec3 =
                                    jp.om.iter().zip(tau).fold(v(0.0, 0.0, 0.0), |acc, (o, t)| {
                                        add(acc, mul(*o, *t))
                                    });
                                let wl = w.len();
                                let dir = mul(w, 1.0 / wl.max(eps_a));
                                let g: Vec<f64> = jp.om.iter().map(|o| o.dot(dir)).collect();
                                for i in 0..nvar {
                                    qf[i] -= t * g[i];
                                }
                                st.power += t * rate(&g);
                                st.normal = f.len();
                                st.friction = t;
                                let _ = child;
                            }
                            JointGeom::Cross { r, .. } => {
                                let a1 = axis_of(&self.pose, j.parent, j.axis);
                                let a2 = jp.axis2;
                                let mc = {
                                    let x = sub(mo, mul(a1, mo.dot(a1)));
                                    sub(x, mul(a2, x.dot(a2))).len()
                                };
                                let load = f.len() + 2.0 * mc / (jp.len * mm);
                                let t = mu * r * mm * load;
                                push_rot(t, a1, &mut st);
                                push_rot(t, a2, &mut st);
                                st.normal = load;
                                st.friction = t;
                            }
                            JointGeom::None => {}
                        }
                    }
                    Elem::Coupling(fi) => {
                        let Some(cp) = self.couplings.iter().find(|c| c.fi == fi) else {
                            continue;
                        };
                        let cf = &fr.couplings[fi];
                        let mu = mu_of(&cf.c);
                        let lc = lam[cp.row];
                        self.coupling_friction(
                            m, cf, cp, lc, mu, tau, eps_a, eps_l, &mut qf, &mut nwr, &mut st,
                        );
                    }
                    Elem::Slot(si) => {
                        let (slot, r0, tan) = self.slots[si];
                        let s = &m.extras.slots[slot];
                        let mu = mu_of(&fr.slots[si].c);
                        let fpin = v(-lam[r0] / mm, -lam[r0 + 1] / mm, -lam[r0 + 2] / mm);
                        let fnrm = sub(fpin, mul(tan, fpin.dot(tan))).len();
                        let ff = mu * fnrm;
                        let g = tau[s.var];
                        let sg = sgn(g, eps_l);
                        qf[s.var] -= ff * mm * sg;
                        st.power += ff * mm * sg * g;
                        st.normal = fnrm;
                        st.friction = ff;
                    }
                }
                states[ei] = st;
            }
            let b: Vec<f64> = b0.iter().zip(&qf).map(|(x, y)| x + y).collect();
            let nl = self.lambda(&b);
            let eff: Vec<f64> = self.drive_row.iter().map(|&r| -nl[r]).collect();
            let change = match &last_eff {
                Some(prev) => prev
                    .iter()
                    .zip(&eff)
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0, f64::max),
                None => f64::INFINITY,
            };
            let mag = eff.iter().map(|e| e.abs()).fold(0.0, f64::max);
            // The friction forces must have settled too (they lag the efforts by a pass).
            let fr_now: Vec<f64> = states.iter().map(|s| s.friction).collect();
            let fmag = fr_now.iter().map(|x| x.abs()).fold(0.0, f64::max);
            let fchange = last_fr
                .iter()
                .zip(&fr_now)
                .map(|(a, b)| (a - b).abs())
                .fold(
                    if last_fr.is_empty() {
                        f64::INFINITY
                    } else {
                        0.0
                    },
                    f64::max,
                );
            lam = nl;
            wr = nwr;
            last_eff = Some(eff);
            last_fr = fr_now;
            if it > 1 && change <= 1e-9 * (mag + scale) && fchange <= 1e-8 * (fmag + 1e-12) {
                break;
            }
            steps.push(change);
            let k = steps.len();
            // A growing iteration: friction outruns the effort.
            if mag > 1e4 * scale
                || (k > 40
                    && steps[k - 1] >= 0.999 * steps[k - 11]
                    && steps[k - 1] > 1e-6 * (mag + scale))
            {
                let dom = states
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.power.abs().total_cmp(&b.1.power.abs()))
                    .map(|(i, _)| elems[i]);
                jam = dom;
                break;
            }
        }
        let effort = last_eff.unwrap_or_else(|| vec![0.0; m.drives.len()]);
        Solved {
            effort,
            elems: states,
            jam,
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "one mesh's share of a friction pass"
    )]
    fn coupling_friction(
        &self,
        m: &Mechanism,
        cf: &super::model::CouplingFriction,
        cp: &CouplingPrep,
        lc: f64,
        mu: f64,
        tau: &[f64],
        eps_a: f64,
        eps_l: f64,
        qf: &mut [f64],
        wr: &mut Vec<Wrench>,
        st: &mut ElemState,
    ) {
        let mm = m.unit_mm;
        let nvar = m.nvar;
        let c = &m.couplings[cf.coupling];
        let zero = v(0.0, 0.0, 0.0);
        // Efficiency loss on the output half of the mesh coordinate.
        let loss = |eta: f64, qf: &mut [f64], st: &mut ElemState| {
            let ra = dot(&cp.da, tau);
            let rb = dot(&cp.db, tau);
            // The coupling takes power from a when λ·ȧ > 0: a drives, b is the output.
            let (g, r) = if lc * ra > 0.0 {
                (&cp.db, rb)
            } else {
                (&cp.da, ra)
            };
            let f = (1.0 - eta) * lc.abs();
            let s = sgn(r, eps_l);
            for i in 0..nvar {
                qf[i] -= f * s * g[i];
            }
            st.power += f * s * r;
        };
        match &cf.kind {
            MeshKind::Spur {
                helix,
                internal,
                z,
                pa,
            } => {
                let eta = table::spur_efficiency(mu, z.0, z.1, *internal, *helix, *pa);
                loss(eta, qf, st);
                let ft = lc.abs() / mm;
                let sep = ft * cp.tan_pa;
                let ax = ft * helix.tan().abs();
                for (body, centre, sgn_ax) in [(cp.ba, cp.ca, -1.0), (cp.bb, cp.cb, 1.0)] {
                    let d = unit(sub(centre, cp.p));
                    wr.push(Wrench {
                        body,
                        at: cp.p,
                        f: add(mul(d, sep), mul(cp.ea, sgn_ax * ax)),
                        m: zero,
                    });
                }
                st.normal = ft;
                st.friction = (1.0 - eta) * ft;
            }
            MeshKind::Bevel { delta, z, pa } => {
                let eta = table::bevel_efficiency(mu, z.0, z.1, delta.0, delta.1, *pa);
                loss(eta, qf, st);
                let CouplingModel::Crossed { kb, .. } = &c.model else {
                    return;
                };
                let rb = kb.abs().max(1e-12);
                // Tangential force on b from the torque λ carries; separating force normal to
                // the pitch cone, from a toward b.
                let proj_b = add(cp.cb, mul(cp.eb, sub(cp.p, cp.cb).dot(cp.eb)));
                let rhat_b = unit(sub(cp.p, proj_b));
                let t_b = cp.eb.cross(rhat_b);
                let ft = -lc * kb / (rb * mm);
                let proj_a = add(cp.ca, mul(cp.ea, sub(cp.p, cp.ca).dot(cp.ea)));
                let rhat_a = unit(sub(cp.p, proj_a));
                let o = closest(cp.ca, cp.ea, cp.cb, cp.eb).0;
                let g = unit(sub(cp.p, o));
                let mhat = unit(sub(rhat_a, mul(g, rhat_a.dot(g))));
                let fb = add(mul(t_b, ft), mul(mhat, ft.abs() * cp.tan_pa));
                self.pose_defined_pair(cp, fb, zero, wr, mm);
                st.normal = ft.abs();
                st.friction = (1.0 - eta) * ft.abs();
            }
            MeshKind::Rack { z, pa, .. } => {
                // A cord pulls along the slide through the part, with no tooth sliding.
                let eta = if cf.cord {
                    1.0
                } else {
                    table::spur_efficiency(mu, *z, f64::INFINITY, false, 0.0, *pa)
                };
                loss(eta, qf, st);
                let ft = -lc / mm;
                let sep = if cf.cord { 0.0 } else { cp.tan_pa };
                let fr = add(mul(cp.s_hat, ft), mul(cp.dh, ft.abs() * sep));
                let at_b = if cf.cord {
                    self.pose.t[cp.bb].apply(m.bodies[cp.bb].aabb.center())
                } else {
                    cp.p
                };
                wr.push(Wrench {
                    body: cp.bb,
                    at: at_b,
                    f: fr,
                    m: zero,
                });
                wr.push(Wrench {
                    body: cp.ba,
                    at: cp.p,
                    f: mul(fr, -1.0),
                    m: zero,
                });
                st.normal = ft.abs();
                st.friction = (1.0 - eta) * ft.abs();
            }
            MeshKind::Skew { rb, worm, .. } => {
                let CouplingModel::Crossed { ka, kb, .. } = &c.model else {
                    return;
                };
                // The wheel (non-worm member) carries the tangential force N cos αn cos γ.
                let a_is_worm = worm.map(|w| w.0).unwrap_or(true);
                let (k_w, r_w, e_w, c_w) = if a_is_worm {
                    (*kb, *rb, cp.eb, cp.cb)
                } else {
                    (*ka, self.skew_ra(cf), cp.ea, cp.ca)
                };
                let ft_w = (lc * k_w).abs() / (r_w.max(1e-12) * mm);
                let vrel: Vec<Vec3> = cp.va.iter().zip(&cp.vb).map(|(a, b)| sub(*a, *b)).collect();
                let vr = vrel
                    .iter()
                    .zip(tau)
                    .fold(zero, |acc, (x, t)| add(acc, mul(*x, *t)));
                let vr = sub(vr, mul(cp.dh, vr.dot(cp.dh)));
                let vlen = vr.len();
                let s_hat = mul(vr, 1.0 / vlen.max(eps_l));
                let s_unit = unit(vr);
                // Wheel's tangential direction at the pitch point.
                let rhat_w = unit(sub(cp.p, add(c_w, mul(e_w, sub(cp.p, c_w).dot(e_w)))));
                let t_w = e_w.cross(rhat_w);
                let proj = if vlen > 1e-300 {
                    (1.0 - s_unit.dot(t_w).powi(2)).max(0.0).sqrt()
                } else {
                    worm.map(|w| w.1.cos()).unwrap_or(1.0)
                };
                let cos_an = 1.0 / (1.0 + cp.tan_pa * cp.tan_pa).sqrt();
                let n = ft_w / (cos_an * proj.max(1e-3));
                let f = mu * n;
                for i in 0..nvar {
                    qf[i] -= f * s_hat.dot(vrel[i]);
                }
                st.power += f * s_hat.dot(vr);
                // Contact force on b: normal (sign from the torque λ carries on b) plus friction.
                let w_hat = unit(cp.dh.cross(s_unit));
                let mut nb = add(mul(w_hat, n * cos_an), mul(cp.dh, n * cos_an * cp.tan_pa));
                let tq = sub(cp.p, cp.cb).cross(nb).dot(cp.eb);
                if tq * (-lc * kb) < 0.0 {
                    nb = add(mul(w_hat, -n * cos_an), mul(cp.dh, n * cos_an * cp.tan_pa));
                }
                self.pose_defined_pair(cp, nb, mul(s_hat, f), wr, mm);
                st.normal = n;
                st.friction = f;
            }
            MeshKind::Screw {
                alpha_n,
                lead_angle,
                r_m,
            } => {
                let CouplingModel::Linear { ratio, .. } = &c.model else {
                    return;
                };
                let n = lc.abs() / (mm * alpha_n.cos() * lead_angle.cos());
                let f = mu * n;
                let vrel: Vec<Vec3> = cp.va.iter().zip(&cp.vb).map(|(a, b)| sub(*a, *b)).collect();
                let vr = vrel
                    .iter()
                    .zip(tau)
                    .fold(zero, |acc, (x, t)| add(acc, mul(*x, *t)));
                let s_hat = mul(vr, 1.0 / vr.len().max(eps_l));
                for i in 0..nvar {
                    qf[i] -= f * s_hat.dot(vrel[i]);
                }
                st.power += f * s_hat.dot(vr);
                // Net thread wrench on the nut: axial force and torque about the screw axis.
                let e = cp.ea;
                let s_unit = unit(vr);
                let t_p = e.cross(unit(sub(cp.p, cp.ca)));
                let fa = add(mul(cp.s_hat, -lc / mm), mul(e, f * s_unit.dot(e)));
                let ta = -lc * ratio + f * r_m * mm * s_unit.dot(t_p);
                wr.push(Wrench {
                    body: cp.bb,
                    at: cp.ca,
                    f: fa,
                    m: mul(e, ta),
                });
                wr.push(Wrench {
                    body: cp.ba,
                    at: cp.ca,
                    f: mul(fa, -1.0),
                    m: mul(e, -ta),
                });
                st.normal = n;
                st.friction = f;
            }
            MeshKind::Cam { rolls, roller, .. } => {
                let ds = cp.s_hat;
                let along = cp.n_hat.dot(ds);
                let fd = -lc / mm;
                let fnorm = if along.abs() > 1e-6 {
                    mul(cp.n_hat, fd / along)
                } else {
                    zero
                };
                let n = fnorm.len();
                // A roller on its own pin rolls: it resists only by its pin's friction.
                let mu_eff = match rolls {
                    Some(rj) => {
                        let rpin = self.pin_radius(m, *rj).unwrap_or(0.0);
                        if *roller > 1e-12 {
                            mu * rpin / roller
                        } else {
                            mu
                        }
                    }
                    None => mu,
                };
                let f = mu_eff * n;
                let vrel: Vec<Vec3> = cp.vb.iter().zip(&cp.va).map(|(b, a)| sub(*b, *a)).collect();
                let vr = vrel
                    .iter()
                    .zip(tau)
                    .fold(zero, |acc, (x, t)| add(acc, mul(*x, *t)));
                let s_hat = mul(vr, 1.0 / vr.len().max(eps_l));
                for i in 0..nvar {
                    qf[i] -= f * s_hat.dot(vrel[i]);
                }
                st.power += f * s_hat.dot(vr);
                let fb = sub(fnorm, mul(s_hat, f));
                wr.push(Wrench {
                    body: cp.bb,
                    at: cp.p,
                    f: fb,
                    m: zero,
                });
                wr.push(Wrench {
                    body: cp.ba,
                    at: cp.p,
                    f: mul(fb, -1.0),
                    m: zero,
                });
                st.normal = n;
                st.friction = f;
                let _ = eps_a;
            }
            MeshKind::Ideal => {}
        }
    }

    fn skew_ra(&self, cf: &super::model::CouplingFriction) -> f64 {
        match &cf.kind {
            MeshKind::Skew { ra, .. } => *ra,
            _ => 1.0,
        }
    }

    fn pin_radius(&self, m: &Mechanism, ji: usize) -> Option<f64> {
        m.friction
            .as_ref()?
            .joints
            .iter()
            .find_map(|j| match j.geom {
                JointGeom::Pin { r, .. } if j.joint == ji => Some(r),
                _ => None,
            })
    }

    /// Contact force `fb` (normal) and `ff` (friction) on b at the pitch point, and their
    /// opposites on a, for a mesh whose multiplier already carries each gear's torque about its
    /// own axis from the normal force: that torque is taken back out of the wrench.
    fn pose_defined_pair(
        &self,
        cp: &CouplingPrep,
        fb: Vec3,
        ff: Vec3,
        wr: &mut Vec<Wrench>,
        mm: f64,
    ) {
        let own = |f: Vec3, c: Vec3, e: Vec3| mul(e, -mm * sub(cp.p, c).cross(f).dot(e));
        wr.push(Wrench {
            body: cp.bb,
            at: cp.p,
            f: add(fb, ff),
            m: own(fb, cp.cb, cp.eb),
        });
        let fa = mul(fb, -1.0);
        wr.push(Wrench {
            body: cp.ba,
            at: cp.p,
            f: sub(fa, ff),
            m: own(fa, cp.ca, cp.ea),
        });
    }
}

/// Friction along a run: per pose, the efforts with and without friction for every drive.
#[derive(Debug, Clone)]
pub struct PoseResult {
    pub s: f64,
    /// Drive motion along +q per unit of s (signed), per drive.
    pub xdot: Vec<f64>,
    /// Frictionless efforts per drive (user units: N·mm or N), along +q.
    pub e0: Vec<f64>,
    /// With kinetic friction, moving as the run goes.
    pub e: Vec<f64>,
    pub elems: Vec<ElemState>,
    pub jam: Option<Elem>,
    /// Starting from rest here (max(μs, μk)): efforts, and the jam if it cannot start.
    pub e_break: Vec<f64>,
    pub jam_break: Option<(Elem, ElemState)>,
    /// With the top of the μ band: efforts, and the jam if it would not move.
    pub e_worst: Vec<f64>,
    pub jam_worst: Option<(Elem, ElemState)>,
    /// Holding check per drive with the drive released.
    pub hold: Vec<Option<Hold>>,
}

/// Whether the loads back-drive the mechanism with its drive released.
#[derive(Debug, Clone, Copy)]
pub struct Hold {
    /// Direction the loads push along +q.
    pub back: f64,
    /// From rest (max(μs, μk)): effort along +q to move it that way; jammed = it cannot be
    /// driven back at all.
    pub e: f64,
    pub jammed: bool,
    /// Once moving (μk): the same.
    pub e_moving: f64,
    pub jammed_moving: bool,
}

#[derive(Debug, Clone)]
pub struct RunResult {
    pub elems: Vec<Elem>,
    pub poses: Vec<PoseResult>,
}

fn user(m: &Mechanism, drive: usize, g: f64) -> f64 {
    if m.var_angular[m.drives[drive].var] {
        g
    } else {
        g / m.unit_mm
    }
}

fn jam_state(sol: &Solved, elems: &[Elem]) -> Option<(Elem, ElemState)> {
    let e = sol.jam?;
    let i = elems.iter().position(|x| *x == e)?;
    Some((e, sol.elems[i]))
}

/// Friction over every pose of a run.
pub fn run(m: &Mechanism, run: &Run) -> Option<RunResult> {
    let fr = m.friction.as_ref()?;
    let n = run.frames.len();
    let nd = m.drives.len();
    let elems = elements(fr);
    let mut poses = Vec::new();
    for k in 0..n {
        let Some(refs) = run.refs.get(k) else {
            continue;
        };
        let f = &run.frames[k];
        let (k0, k1) = (k.saturating_sub(1), (k + 1).min(n - 1));
        let ds = run.frames[k1].s - run.frames[k0].s;
        let xdot: Vec<f64> = m
            .drives
            .iter()
            .map(|d| {
                if ds.abs() > 1e-15 {
                    (run.frames[k1].q[d.var] - run.frames[k0].q[d.var]) / ds
                } else {
                    0.0
                }
            })
            .collect();
        // Forward along the run, and back toward the last pose for the holding check: a stop
        // the motion lifts off carries nothing.
        // At either end of the run, look at the one neighbour there is.
        let fwd = stays_on(m, run, k, if k1 != k { k1 } else { k0 });
        let bwd = stays_on(m, run, k, if k0 != k { k0 } else { k1 });
        let prep = Prep::new(m, fr, &f.q, refs, &|vi| fwd[vi]);
        let back_prep = (fwd != bwd).then(|| Prep::new(m, fr, &f.q, refs, &|vi| bwd[vi]));
        let b0: Vec<f64> = prep.grad_v.iter().map(|g| -g).collect();
        let l0 = prep.lambda(&b0);
        let e0: Vec<f64> = (0..nd)
            .map(|d| user(m, d, -l0[prep.drive_row[d]]))
            .collect();
        let tau = prep.tangent(&xdot);
        let sol = prep.solve(m, fr, &tau, Mu::Kinetic);
        let brk = prep.solve(m, fr, &tau, Mu::Break);
        let worst = prep.solve(m, fr, &tau, Mu::Worst);
        let e: Vec<f64> = (0..nd).map(|d| user(m, d, sol.effort[d])).collect();
        let e_break: Vec<f64> = (0..nd).map(|d| user(m, d, brk.effort[d])).collect();
        let e_worst: Vec<f64> = (0..nd).map(|d| user(m, d, worst.effort[d])).collect();
        let big = 1.0 + prep.grad_v.iter().map(|x| x.abs()).fold(0.0, f64::max);
        let mut hold = Vec::new();
        for d in 0..nd {
            let g0 = -l0[prep.drive_row[d]];
            if g0.abs() < 1e-12 * big {
                hold.push(None);
                continue;
            }
            let back = -g0.signum();
            // Pushed into the drive's own end stop: the stop holds it.
            let dv = m.drives[d].var;
            if let Some((lo, hi)) = bound(m, dv) {
                let x = f.q[dv];
                if on_stop(m, dv, x, (lo, hi)) && ((back < 0.0) == (x - lo < hi - x)) {
                    hold.push(None);
                    continue;
                }
            }
            let hp = if xdot[d] * back > 0.0 {
                &prep
            } else {
                back_prep.as_ref().unwrap_or(&prep)
            };
            let mut xd = vec![0.0; nd];
            xd[d] = back;
            let tb = hp.tangent(&xd);
            let sb = hp.solve(m, fr, &tb, Mu::Break);
            let sk = hp.solve(m, fr, &tb, Mu::Kinetic);
            hold.push(Some(Hold {
                back,
                e: user(m, d, sb.effort[d]),
                jammed: sb.jam.is_some(),
                e_moving: user(m, d, sk.effort[d]),
                jammed_moving: sk.jam.is_some(),
            }));
        }
        poses.push(PoseResult {
            s: f.s,
            xdot,
            e0,
            e,
            elems: sol.elems.clone(),
            jam: sol.jam,
            e_break,
            jam_break: jam_state(&brk, &elems),
            e_worst,
            jam_worst: jam_state(&worst, &elems),
            hold,
        });
    }
    Some(RunResult { elems, poses })
}
