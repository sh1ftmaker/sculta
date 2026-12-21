//! Click coupling: a follower on a flexure (a pawl, a detent arm, a snap hook) held clear of a
//! driver's profile. The follower moves only as far as the driver pushes it, so its joint angle
//! is a function of the driver's motion relative to the follower's carrier. That function is
//! tabulated once from the actual parts: both are cut by the follower's bending plane and, at
//! each sample of the relative motion, the follower is turned about its pivot until it clears
//! the driver's section.

use super::geom2::{move_segs, p_add, p_mul, p_rot, soup_gap, Plane, Seg, P2};
use crate::decl::{CouplingDecl, JointKind};
use crate::mechanism::{Coupling, CouplingModel, Mechanism, Run};
use crate::rigid::{add, mul, perpendicular, signed_angle, sub, unwrap_near, Rigid};
use sculta_core::math::Vec3;
use std::f64::consts::PI;

/// Follower angle against the driver's relative motion, sampled evenly.
#[derive(Debug, Clone)]
pub struct Lift {
    pub lo: f64,
    pub span: f64,
    /// Repeats every `span` (a turn) instead of holding its end values (a slide).
    pub periodic: bool,
    pub ys: Vec<f64>,
}

impl Lift {
    pub fn eval(&self, x: f64) -> f64 {
        let n = self.ys.len();
        if n == 0 {
            return 0.0;
        }
        if self.periodic {
            let u = (x - self.lo).rem_euclid(self.span) / self.span * n as f64;
            let i = (u.floor() as usize).min(n - 1);
            let f = u - i as f64;
            self.ys[i] + (self.ys[(i + 1) % n] - self.ys[i]) * f
        } else {
            let u = ((x - self.lo) / self.span).clamp(0.0, 1.0) * (n - 1) as f64;
            let i = (u.floor() as usize).min(n.saturating_sub(2));
            let f = u - i as f64;
            self.ys[i] + (self.ys[(i + 1).min(n - 1)] - self.ys[i]) * f
        }
    }

    pub fn x_at(&self, i: usize) -> f64 {
        let n = self.ys.len();
        if self.periodic {
            self.lo + self.span * i as f64 / n as f64
        } else {
            self.lo + self.span * i as f64 / (n.max(2) - 1) as f64
        }
    }

    pub fn max(&self) -> f64 {
        self.ys.iter().copied().fold(0.0, f64::max)
    }

    /// Slope dy/dx at sample `i` (central difference).
    pub fn slope(&self, i: usize) -> f64 {
        let n = self.ys.len();
        let dx = self.x_at(1) - self.x_at(0);
        let (a, b) = if self.periodic {
            ((i + n - 1) % n, (i + 1) % n)
        } else {
            (i.saturating_sub(1), (i + 1).min(n - 1))
        };
        let span = if self.periodic { 2.0 } else { (b - a) as f64 };
        if span == 0.0 || dx == 0.0 {
            return 0.0;
        }
        (self.ys[b] - self.ys[a]) / (span * dx)
    }
}

/// The resolved coupling: joint variable `vf` (the follower's flexure or pin) equals
/// `sign * lift(s)`, with `s` the driver's turn about `axis` (or slide along `axis`) relative
/// to the carrier.
#[derive(Debug, Clone)]
pub struct ClickModel {
    pub vf: usize,
    pub joint: usize,
    pub driver: usize,
    pub carrier: Option<usize>,
    pub at: Vec3,
    pub axis: Vec3,
    pub u: Vec3,
    pub turn: bool,
    pub sign: f64,
    pub lift: Lift,
    /// The follower's pivot and the section plane, for reports.
    pub plane: Plane,
    pub pivot2: P2,
}

impl ClickModel {
    /// The driver's motion relative to the carrier (radians or model units).
    pub fn input(&self, t: &[Rigid], prev: f64) -> f64 {
        let body = |b: Option<usize>| b.map(|b| t[b]).unwrap_or(Rigid::IDENTITY);
        let rel = body(self.carrier).inverse().then_after(&t[self.driver]);
        if self.turn {
            unwrap_near(signed_angle(self.u, rel.rotate(self.u), self.axis), prev)
        } else {
            sub(rel.apply(self.at), self.at).dot(self.axis)
        }
    }

    pub fn residual(&self, q: &[f64], t: &[Rigid], prev: f64) -> f64 {
        q[self.vf] - self.sign * self.lift.eval(self.input(t, prev))
    }

    pub fn label(&self, _mm: f64) -> String {
        format!(
            "follower lifts up to {:.1}° as the driver passes",
            self.lift.max().to_degrees()
        )
    }
}

/// The follower's angle that first clears the driver, searched upward from `start`.
struct Search<'a> {
    fol: &'a [Seg],
    pivot: P2,
    sign: f64,
    need: f64,
    cap: f64,
}

impl Search<'_> {
    fn clear(&self, drv: &[Seg], psi: f64) -> bool {
        let f = move_segs(self.fol, |p| p_rot(p, self.pivot, self.sign * psi));
        soup_gap(&f, drv, self.cap) >= self.need
    }

    fn lift(&self, drv: &[Seg], hint: f64) -> Option<f64> {
        if self.clear(drv, 0.0) {
            return Some(0.0);
        }
        let max = 75f64.to_radians();
        let mut lo = 0.0;
        let mut hi = (hint * 1.05).max(0.2f64.to_radians());
        while !self.clear(drv, hi) {
            lo = hi;
            hi *= 1.6;
            if hi > max {
                return None;
            }
        }
        for _ in 0..40 {
            if hi - lo < 1e-4f64.to_radians() {
                break;
            }
            let mid = 0.5 * (lo + hi);
            if self.clear(drv, mid) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        Some(hi)
    }
}

/// Is `kind` a joint the follower can swing on?
fn swings(kind: &JointKind) -> bool {
    matches!(kind, JointKind::Revolute | JointKind::Flexure(_))
}

pub fn resolve(
    m: &Mechanism,
    c: &CouplingDecl,
    driver: usize,
    follower: usize,
) -> Result<Coupling, String> {
    let line = c.line;
    let err = |s: String| format!("line {line}: click: {s}");
    let ji = m
        .joints
        .iter()
        .position(|j| j.child == follower && j.var.is_some() && swings(&j.kind))
        .ok_or_else(|| {
            err(format!(
                "'{}' needs a flexure or revolute joint of its own (pawl(), snap_hook() and detent() parts get one from click(part, carrier, driver))",
                m.bodies[follower].name
            ))
        })?;
    let fj = &m.joints[ji];
    let vf = fj.var.unwrap_or(0);
    let carrier = fj.parent;
    if carrier == Some(driver) {
        return Err(err(
            "the driver is the follower's own carrier; give the part that pushes it".into(),
        ));
    }
    let n = fj.axis.normalized();
    // The relative motion: the driver's own joint, or else the carrier's.
    let moving = |b: usize| {
        m.joints.iter().find(|j| {
            j.child == b
                && j.var.is_some()
                && matches!(
                    j.kind,
                    JointKind::Revolute
                        | JointKind::Flexure(_)
                        | JointKind::Slider
                        | JointKind::BladeSlide(_)
                )
        })
    };
    let (mj, flip) = match (moving(driver), carrier.and_then(moving)) {
        (Some(j), _) => (j, 1.0),
        (None, Some(j)) => (j, -1.0),
        (None, None) => {
            return Err(err(
                "neither the driver nor the follower's carrier moves; joint one of them".into(),
            ))
        }
    };
    let turn = mj.kind.is_angular();
    let ax = mj.axis.normalized();
    if turn && ax.dot(n).abs() < 0.999 {
        return Err(err(format!(
            "the driver turns about an axis {:.1}° off the follower's; the follower must bend in the plane the driver moves in",
            ax.dot(n).abs().clamp(-1.0, 1.0).acos().to_degrees()
        )));
    }
    if !turn && ax.dot(n).abs() > 1e-3 {
        return Err(err(
            "the driver slides out of the follower's bending plane; slide it across the follower's axis".into(),
        ));
    }
    // Section plane: halfway through where the two parts overlap along the follower's axis.
    let span = |b: usize| {
        m.bodies[b]
            .mesh
            .verts
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p.dot(n)), hi.max(p.dot(n)))
            })
    };
    let (da, fa) = (span(driver), span(follower));
    let (lo, hi) = (da.0.max(fa.0), da.1.min(fa.1));
    if hi <= lo {
        return Err(err(format!(
            "'{}' and '{}' do not overlap along the follower's axis, so they never touch",
            m.bodies[driver].name, m.bodies[follower].name
        )));
    }
    let mid = 0.5 * (lo + hi);
    let o = add(fj.at, mul(n, mid - fj.at.dot(n)));
    let plane = Plane::new(o, n);
    let id = Rigid::IDENTITY;
    let drv = super::geom2::section(&m.bodies[driver].mesh, &id, &plane);
    let fol = super::geom2::section(&m.bodies[follower].mesh, &id, &plane);
    if drv.is_empty() || fol.is_empty() {
        return Err(err("could not cut the parts at their common height".into()));
    }
    let scale = m.length_scale;
    let rest = soup_gap(&fol, &drv, scale);
    let mm = m.unit_mm;
    if rest <= 1e-6 * scale {
        return Err(err(format!(
            "'{}' touches '{}' in the modelled pose; leave a print gap between them",
            m.bodies[follower].name, m.bodies[driver].name
        )));
    }
    let need = (0.1 / mm).min(0.5 * rest);
    let pivot = plane.to2(fj.at);
    // Which way swings the follower off the driver?
    let probe = |sg: f64| {
        soup_gap(
            &move_segs(&fol, |p| p_rot(p, pivot, sg * 3f64.to_radians())),
            &drv,
            scale,
        )
    };
    let sign = if probe(1.0) >= probe(-1.0) { 1.0 } else { -1.0 };
    let search = Search {
        fol: &fol,
        pivot,
        sign,
        need,
        cap: 4.0 * need + rest,
    };
    // Sample the relative motion.
    let centre = plane.to2(mj.at);
    let dir2 = plane.dir2(ax);
    let (lo_s, span_s, periodic, count) = if turn {
        (0.0, 2.0 * PI, true, 1440usize)
    } else {
        let (a, b) = mj.range.ok_or_else(|| {
            err(format!(
                "give slider '{}' range=(lo, hi) so the click can be worked out over its travel",
                mj.name
            ))
        })?;
        let (a, b) = if flip > 0.0 { (a, b) } else { (-b, -a) };
        (a, (b - a).max(1e-9), false, 600usize)
    };
    let mut ys = Vec::with_capacity(count);
    let mut hint = 0.0;
    for i in 0..count {
        let s = if periodic {
            lo_s + span_s * i as f64 / count as f64
        } else {
            lo_s + span_s * i as f64 / (count - 1) as f64
        };
        let moved = if turn {
            move_segs(&drv, |p| p_rot(p, centre, s))
        } else {
            move_segs(&drv, |p| p_add(p, p_mul(dir2, s)))
        };
        let psi = search.lift(&moved, hint).ok_or_else(|| {
            err(format!(
                "'{}' cannot swing clear of '{}' (at {}{} of travel it would have to bend past 75°): the parts jam",
                m.bodies[follower].name,
                m.bodies[driver].name,
                if turn { format!("{:.1}", s.to_degrees()) } else { format!("{:.3}", s) },
                if turn { "°" } else { "" }
            ))
        })?;
        hint = psi;
        ys.push(psi);
    }
    // Each sample takes the largest of its neighbours, so the straight line between two samples
    // never cuts under the true lift (it falls steeply where a tooth or catch passes).
    let k = ys.len();
    let ys: Vec<f64> = (0..k)
        .map(|i| {
            let (a, b) = if periodic {
                ((i + k - 1) % k, (i + 1) % k)
            } else {
                (i.saturating_sub(1), (i + 1).min(k - 1))
            };
            ys[a].max(ys[i]).max(ys[b])
        })
        .collect();
    let lift = Lift {
        lo: lo_s,
        span: span_s,
        periodic,
        ys,
    };
    let model = ClickModel {
        vf,
        joint: ji,
        driver,
        carrier,
        at: mj.at,
        axis: if turn { n } else { ax },
        u: perpendicular(n),
        turn,
        sign,
        lift,
        plane,
        pivot2: pivot,
    };
    let mut notes = vec![format!(
        "rest gap {} mm; it swings up to {:.1}° to clear",
        fmt(rest * mm),
        model.lift.max().to_degrees()
    )];
    notes.extend(super::notes(m, &model));
    Ok(Coupling {
        name: c.name.clone(),
        kind: c.kind.clone(),
        model: CouplingModel::Click(model),
        a_body: driver,
        b_body: follower,
        gears: None,
        belt_radii: None,
        notes,
        line,
    })
}

pub fn fmt(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

/// Checks that need the solved run (a ratchet driven backwards, pawls in phase).
pub fn run_notes(m: &Mechanism, c: &Coupling, run: &Run) -> Vec<String> {
    let CouplingModel::Click(k) = &c.model else {
        return Vec::new();
    };
    super::run_notes(m, c, k, run)
}

/// Relative motion of the driver at every frame of `run`.
pub fn inputs(m: &Mechanism, k: &ClickModel, run: &Run) -> Vec<f64> {
    let mut prev = 0.0;
    run.frames
        .iter()
        .map(|f| {
            let t = m.transforms(&f.q);
            prev = k.input(&t, prev);
            prev
        })
        .collect()
}
