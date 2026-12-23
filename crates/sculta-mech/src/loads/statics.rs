//! Quasi-static loads: gravity, forces, torques and rubber bands as a potential, settling of the undriven
//! motion under it, and the drive effort along the path.
//!
//! Everything is energy in N·mm, consistent with the springs and flexures (½ k δ² with k in N/mm
//! and δ in mm): gravity is `m g h` with m in kg, g in m/s² and h in mm; a force F (N) whose point
//! moves by Δx (mm) has potential `-F·Δx`; a torque τ (N·mm) on a joint turned by θ (rad) has
//! `-τ θ`; a rubber band has the energy it stores, less what it stores as modelled. The potential
//! is zero in the modelled pose.

use crate::loads::contact;
use crate::mechanism::{solve_linear, AngleRefs, Mechanism, Run};
use crate::rigid::sub;

/// Potential of gravity, forces, torques and rubber bands (N·mm), zero in the modelled pose.
pub fn potential(m: &Mechanism, q: &[f64]) -> f64 {
    if !m.extras.has_potential() {
        return 0.0;
    }
    potential_with(m, q, &m.transforms(q))
}

/// [`potential`] with the body transforms given (they may differ from `transforms(q)`:
/// friction moves parts rigidly to measure joint reactions).
pub fn potential_with(m: &Mechanism, q: &[f64], t: &[crate::rigid::Rigid]) -> f64 {
    let x = &m.extras;
    if !x.has_potential() {
        return 0.0;
    }
    let mm = m.unit_mm;
    let mut w = 0.0;
    if let Some(g) = &x.gravity {
        for bm in &x.masses {
            let d = sub(t[bm.body].apply(bm.com), bm.com);
            w -= bm.kg * g.g * g.dir.dot(d) * mm;
        }
    }
    for f in &x.forces {
        let d = sub(t[f.body].apply(f.at), f.at);
        w -= f.force.dot(d) * mm;
    }
    for tq in &x.torques {
        let v = q[tq.var];
        w -= tq.value * if tq.angular { v } else { v * mm };
    }
    for b in &x.bands {
        w += b.energy(m, t) - b.energy_modelled(m);
    }
    w
}

/// Everything the solver minimises: stored energy plus the load potential (N·mm).
pub fn total_energy(m: &Mechanism, q: &[f64], refs: &AngleRefs) -> f64 {
    m.energy(q, refs) + potential(m, q)
}

/// Gradient and Hessian of the load potential over `free` (central differences).
fn derivatives(m: &Mechanism, q: &[f64], free: &[usize]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = free.len();
    let grad = |q: &[f64]| -> Vec<f64> {
        let mut qq = q.to_vec();
        free.iter()
            .map(|&v| {
                let h = 100.0 * m.step_size(v);
                qq[v] = q[v] + h;
                let a = potential(m, &qq);
                qq[v] = q[v] - h;
                let b = potential(m, &qq);
                qq[v] = q[v];
                (a - b) / (2.0 * h)
            })
            .collect()
    };
    let g = grad(q);
    let mut hm = vec![vec![0.0; n]; n];
    let mut qq = q.to_vec();
    for (j, &v) in free.iter().enumerate() {
        let h = 1e4 * m.step_size(v);
        qq[v] = q[v] + h;
        let gp = grad(&qq);
        qq[v] = q[v] - h;
        let gm = grad(&qq);
        qq[v] = q[v];
        for i in 0..n {
            hm[i][j] = (gp[i] - gm[i]) / (2.0 * h);
        }
    }
    for i in 0..n {
        for j in 0..i {
            let s = 0.5 * (hm[i][j] + hm[j][i]);
            hm[i][j] = s;
            hm[j][i] = s;
        }
    }
    (g, hm)
}

fn positive_definite(a: &[Vec<f64>]) -> bool {
    let n = a.len();
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let s: f64 = a[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i == j {
                if s <= 0.0 || !s.is_finite() {
                    return false;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    true
}

/// Largest single step for a variable: 0.3 rad, or 5% of the mechanism's size.
fn max_step(m: &Mechanism, v: usize) -> f64 {
    if m.var_angular[v] {
        0.3
    } else {
        0.05 * m.length_scale
    }
}

/// Statics with loads: minimise stored energy plus load potential over the undriven freedoms,
/// holding the constraints (a damped Newton step in the constraint tangent space, capped and
/// line-searched, then projected back), against hard stops at joint ranges and slot ends.
pub fn settle(m: &Mechanism, q: &mut [f64], free: &[usize], refs: &AngleRefs) {
    let loads = m.has_loads();
    if free.is_empty() || !(loads || m.has_energy()) {
        return;
    }
    let bound = |v: usize| -> Option<(f64, f64)> {
        if m.var_joint[v] == usize::MAX {
            return contact::var_bound(m, v);
        }
        let j = &m.joints[m.var_joint[v]];
        (j.var == Some(v) && j.kind.dofs() == 1)
            .then_some(j.range)
            .flatten()
    };
    let mut free: Vec<usize> = free.to_vec();
    // Start inside the stops: solving the drive step may have carried a bounded variable (a pin
    // pushed along its slot, a joint against its range) past one. Put it back on the stop.
    let mut trial = q.to_vec();
    let mut held = Vec::new();
    for &var in &free {
        if let Some((lo, hi)) = bound(var) {
            if trial[var] < lo || trial[var] > hi {
                trial[var] = trial[var].clamp(lo, hi);
                held.push(var);
            }
        }
    }
    if !held.is_empty() {
        let rest: Vec<usize> = free.iter().copied().filter(|v| !held.contains(v)).collect();
        if m.solve(&mut trial, &rest, refs).is_ok() {
            q.copy_from_slice(&trial);
            free = rest;
        }
    }
    let mut hard = Vec::new();
    let mut soft = Vec::new();
    m.soft_residuals(q, refs, &mut soft);
    let half_sq = |r: &[f64]| 0.5 * r.iter().map(|x| x * x).sum::<f64>();
    let mut v = half_sq(&soft) + potential(m, q);
    for _ in 0..80 {
        if free.is_empty() {
            return;
        }
        m.residuals(q, refs, &mut hard);
        let jh = m.jacobian(q, refs, &free, &hard);
        let js = m.soft_jacobian(q, refs, &free, &soft);
        let (n, mrow) = (free.len(), hard.len());
        let mut h = vec![vec![0.0; n]; n];
        let mut g = vec![0.0; n];
        for (row, si) in js.iter().zip(&soft) {
            for i in 0..n {
                g[i] += row[i] * si;
                for k in 0..n {
                    h[i][k] += row[i] * row[k];
                }
            }
        }
        if loads {
            let (gw, hw) = derivatives(m, q, &free);
            for i in 0..n {
                g[i] += gw[i];
                for k in 0..n {
                    h[i][k] += hw[i][k];
                }
            }
        }
        let gmax = g.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let dmax = (0..n).fold(0.0f64, |a, i| a.max(h[i][i].abs()));
        if gmax == 0.0 && dmax == 0.0 {
            return;
        }
        // Shift the Hessian until it is positive definite, so the step goes downhill.
        let cap_min = free
            .iter()
            .map(|&v| max_step(m, v))
            .fold(f64::INFINITY, f64::min);
        let mut mu: f64 = 0.0;
        let floor = (1e-9 * dmax).max(1e-6 * gmax / cap_min).max(1e-300);
        for _ in 0..60 {
            let mut hs = h.clone();
            for (i, row) in hs.iter_mut().enumerate() {
                row[i] += mu.max(1e-12 * dmax);
            }
            if positive_definite(&hs) {
                h = hs;
                break;
            }
            mu = if mu == 0.0 { floor } else { mu * 10.0 };
        }
        let dim = n + mrow;
        let mut a = vec![vec![0.0; dim]; dim];
        let mut rhs = vec![0.0; dim];
        let reg = 1e-12 * (0..n).map(|i| h[i][i]).sum::<f64>().abs().max(1e-300) / n as f64;
        for i in 0..n {
            rhs[i] = -g[i];
            a[i][..n].copy_from_slice(&h[i]);
        }
        for (r, row) in jh.iter().enumerate() {
            for i in 0..n {
                a[n + r][i] = row[i];
                a[i][n + r] = row[i];
            }
            a[n + r][n + r] = -reg;
            rhs[n + r] = -hard[r];
        }
        let Some(sol) = solve_linear(a, rhs) else {
            return;
        };
        let mut step = sol[..n].to_vec();
        let over = step
            .iter()
            .zip(&free)
            .map(|(d, &var)| d.abs() / max_step(m, var))
            .fold(0.0, f64::max);
        if over > 1.0 {
            for d in &mut step {
                *d /= over;
            }
        }
        let size = step
            .iter()
            .zip(&free)
            .map(|(d, &var)| d.abs() / m.step_size(var))
            .fold(0.0, f64::max);
        if size < 10.0 {
            return;
        }
        let mut alpha = 1.0;
        let mut moved = false;
        for _ in 0..10 {
            let mut trial = q.to_vec();
            for (k, &var) in free.iter().enumerate() {
                trial[var] += alpha * step[k];
            }
            let mut held = Vec::new();
            for &var in &free {
                if let Some((lo, hi)) = bound(var) {
                    if trial[var] < lo || trial[var] > hi {
                        trial[var] = trial[var].clamp(lo, hi);
                        held.push(var);
                    }
                }
            }
            let rest: Vec<usize> = free.iter().copied().filter(|v| !held.contains(v)).collect();
            if m.solve(&mut trial, &rest, refs).is_ok() {
                let mut st = Vec::new();
                m.soft_residuals(&trial, refs, &mut st);
                let vt = half_sq(&st) + potential(m, &trial);
                if vt < v - 1e-12 * v.abs().max(1e-12) {
                    q.copy_from_slice(&trial);
                    soft = st;
                    v = vt;
                    moved = true;
                    free = rest;
                    break;
                }
            }
            alpha *= 0.5;
        }
        if !moved {
            return;
        }
    }
}

/// Generalised force the drive must apply along its own direction (N·mm for a turning drive,
/// N for a sliding one) at a solved pose: dV/dx of everything the solver minimises, taken in the
/// direction `dir` (+1 or -1) the drive is moving, by a second-order one-sided difference.
pub fn drive_effort(
    m: &Mechanism,
    q: &[f64],
    refs: &AngleRefs,
    drive: usize,
    dir: f64,
) -> Option<f64> {
    let d = &m.drives[drive];
    let angular = m.var_angular[d.var];
    let step = if angular { 2e-3 } else { 1e-3 * m.length_scale };
    let from: Vec<f64> = m.drives.iter().map(|d| q[d.var]).collect();
    let v0 = total_energy(m, q, refs);
    // An engagement window opening or closing inside the step is a jump, not an effort: then
    // look the other way.
    for h in [dir * step, -dir * step] {
        let mut t1 = from.clone();
        t1[drive] += h;
        let mut t2 = from.clone();
        t2[drive] += 2.0 * h;
        let Some((q1, r1)) = m.move_drives(q, refs, &from, &t1) else {
            continue;
        };
        let Some((q2, r2)) = m.move_drives(&q1, &r1, &t1, &t2) else {
            continue;
        };
        if !same_engagement(m, refs, &r2) {
            continue;
        }
        let v1 = total_energy(m, &q1, &r1);
        let v2 = total_energy(m, &q2, &r2);
        let f = (-3.0 * v0 + 4.0 * v1 - v2) / (2.0 * h);
        return Some(if angular { f } else { f / m.unit_mm });
    }
    None
}

fn same_engagement(m: &Mechanism, a: &AngleRefs, b: &AngleRefs) -> bool {
    !contact::engagement_changed(m, a, b)
}

/// One point of a drive's effort curve.
#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct EffortPoint {
    /// Path position 0..1.
    pub s: f64,
    /// Drive value, user units.
    pub x: f64,
    /// dV/dx: positive when the drive must push the way it is going, negative when the loads
    /// push it on and it must hold back.
    pub effort: f64,
    /// Direction the drive moves here (+1 or -1).
    pub dir: f64,
}

/// Effort of drive `drive` at every frame of `run`.
pub fn effort_curve(m: &Mechanism, run: &Run, drive: usize) -> Vec<EffortPoint> {
    let d = &m.drives[drive];
    let j = &m.joints[d.joint];
    let n = run.frames.len();
    let mut out = Vec::new();
    for k in 0..n {
        let f = &run.frames[k];
        let Some(refs) = run.refs.get(k) else {
            continue;
        };
        let delta = if k + 1 < n {
            run.frames[k + 1].q[d.var] - f.q[d.var]
        } else if k > 0 {
            f.q[d.var] - run.frames[k - 1].q[d.var]
        } else {
            0.0
        };
        if delta.abs() < 1e-15 {
            continue;
        }
        let dir = delta.signum();
        if let Some(e) = drive_effort(m, &f.q, refs, drive, dir) {
            out.push(EffortPoint {
                s: f.s,
                x: j.to_user(f.q[d.var]),
                effort: e,
                dir,
            });
        }
    }
    out
}

/// An undriven joint the loads keep moving: settling again from a pose of the run carries it on
/// by more than a few degrees (or a few % of the mechanism's size). Checks every pose and returns
/// the first: frame index, joint and how far it went on, in user units.
pub fn runaway(m: &Mechanism, run: &Run) -> Option<(usize, usize, f64)> {
    if !m.has_loads() {
        return None;
    }
    let free = m.free_vars();
    for (k, (f, r)) in run.frames.iter().zip(&run.refs).enumerate() {
        let mut q = f.q.clone();
        settle(m, &mut q, &free, r);
        let mut worst: Option<(usize, f64, f64)> = None;
        for &v in &free {
            let j = m.var_joint[v];
            if j == usize::MAX {
                continue;
            }
            let d = q[v] - f.q[v];
            let rel = if m.var_angular[v] {
                d.abs() / 0.1
            } else {
                d.abs() / (0.05 * m.length_scale)
            };
            if rel > 1.0 && worst.is_none_or(|(_, w, _)| rel > w) {
                worst = Some((j, rel, m.joints[j].to_user(d)));
            }
        }
        if let Some((j, _, d)) = worst {
            return Some((k, j, d));
        }
    }
    None
}
