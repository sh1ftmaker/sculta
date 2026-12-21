//! Pin-in-slot contact and engagement windows as solver residuals.
//!
//! A slot is a curve on the slotted body (its centre line in the modelled pose); the pin is a
//! point on the other body. The pin's distance along the curve is an extra unknown, so the pair
//! adds the residual `T_pin(p) - T_slot(c(s))` (three rows) and keeps the pin's axis square to
//! the slot's plane (three more rows, of rank two in a spatial mechanism and zero in a planar
//! one). Past either end the curve is extended along its end tangent, so a pin that runs off is
//! still solved and can be reported.

use crate::loads::model::PathDecl;
use crate::mechanism::{AngleRefs, Mechanism};
use crate::rigid::{add, mul, perpendicular, sub, Rigid};
use sculta_core::math::Vec3;
use sculta_core::PolyMesh;
use std::f64::consts::PI;

#[derive(Debug, Clone)]
pub enum SlotPath {
    /// Straight segments; `cum[i]` is the length up to point `i`.
    Polyline { pts: Vec<Vec3>, cum: Vec<f64> },
    /// Circle arc about `c` in the plane normal to `n`, radius `r`, starting at angle `a0` (from
    /// `u` toward `v`) and running `sweep` radians (negative: clockwise about `n`).
    Arc {
        c: Vec3,
        u: Vec3,
        v: Vec3,
        r: f64,
        a0: f64,
        sweep: f64,
    },
}

impl SlotPath {
    pub fn new(d: &PathDecl, at: Vec3, axis: Vec3) -> Result<SlotPath, String> {
        match d {
            PathDecl::Polyline(pts) => {
                if pts.len() < 2 {
                    return Err("path= needs at least two points".into());
                }
                let mut cum = vec![0.0];
                for w in pts.windows(2) {
                    let l = sub(w[1], w[0]).len();
                    if l < 1e-12 {
                        return Err("path= has two equal points in a row".into());
                    }
                    cum.push(cum.last().copied().unwrap_or(0.0) + l);
                }
                Ok(SlotPath::Polyline {
                    pts: pts.clone(),
                    cum,
                })
            }
            PathDecl::Arc {
                centre,
                from_deg,
                to_deg,
            } => {
                let n = axis.normalized();
                let u = if (n.z.abs() - 1.0).abs() < 1e-9 {
                    Vec3::new(1.0, 0.0, 0.0)
                } else {
                    perpendicular(n)
                };
                let v = n.cross(u);
                let rel = sub(at, *centre);
                let rel = sub(rel, mul(n, rel.dot(n)));
                let r = rel.len();
                if r < 1e-12 {
                    return Err("the pin sits on the arc's centre; arc slots need a radius".into());
                }
                if (to_deg - from_deg).abs() < 1e-9 {
                    return Err("arc=(from, to) must span some angle".into());
                }
                // Keep the arc's plane through the pin.
                let c = add(*centre, mul(n, sub(at, *centre).dot(n)));
                Ok(SlotPath::Arc {
                    c,
                    u,
                    v,
                    r,
                    a0: from_deg.to_radians(),
                    sweep: (to_deg - from_deg).to_radians(),
                })
            }
        }
    }

    pub fn len(&self) -> f64 {
        match self {
            SlotPath::Polyline { cum, .. } => cum.last().copied().unwrap_or(0.0),
            SlotPath::Arc { r, sweep, .. } => r * sweep.abs(),
        }
    }

    /// Point at distance `s` along the slot (extended past its ends).
    pub fn point(&self, s: f64) -> Vec3 {
        match self {
            SlotPath::Polyline { pts, cum } => {
                let n = pts.len();
                let i = match cum.iter().position(|&c| c > s) {
                    Some(0) => 0,
                    Some(i) => i - 1,
                    None => n - 2,
                }
                .min(n - 2);
                let d = sub(pts[i + 1], pts[i]);
                let l = cum[i + 1] - cum[i];
                add(pts[i], mul(d, (s - cum[i]) / l))
            }
            SlotPath::Arc {
                c,
                u,
                v,
                r,
                a0,
                sweep,
            } => {
                let len = r * sweep.abs();
                let sg = sweep.signum();
                let at = |a: f64| add(*c, add(mul(*u, r * a.cos()), mul(*v, r * a.sin())));
                let tan = |a: f64| add(mul(*u, -a.sin() * sg), mul(*v, a.cos() * sg));
                if s < 0.0 {
                    add(at(*a0), mul(tan(*a0), s))
                } else if s > len {
                    let a1 = a0 + sweep;
                    add(at(a1), mul(tan(a1), s - len))
                } else {
                    at(a0 + sg * s / r)
                }
            }
        }
    }

    /// Distance along the slot of the point nearest `p`, and how far `p` is from it.
    pub fn closest(&self, p: Vec3) -> (f64, f64) {
        match self {
            SlotPath::Polyline { pts, cum } => {
                let mut best = (0.0, f64::INFINITY);
                for i in 0..pts.len() - 1 {
                    let d = sub(pts[i + 1], pts[i]);
                    let l2 = d.dot(d);
                    let t = (sub(p, pts[i]).dot(d) / l2).clamp(0.0, 1.0);
                    let q = add(pts[i], mul(d, t));
                    let dist = sub(p, q).len();
                    if dist < best.1 {
                        best = (cum[i] + t * (cum[i + 1] - cum[i]), dist);
                    }
                }
                best
            }
            SlotPath::Arc {
                c,
                u,
                v,
                r,
                a0,
                sweep,
            } => {
                let rel = sub(p, *c);
                let a = rel.dot(*v).atan2(rel.dot(*u));
                // Angle along the sweep from a0, in 0..2π.
                let mut t = (a - a0) * sweep.signum();
                t = t.rem_euclid(2.0 * PI);
                let span = sweep.abs();
                let t = if t <= span {
                    t
                } else if t - span < 2.0 * PI - t {
                    span
                } else {
                    0.0
                };
                let s = r * t;
                (s, sub(p, self.point(s)).len())
            }
        }
    }

    /// The centre line as points (arcs sampled every 3° or finer).
    pub fn polyline(&self) -> Vec<Vec3> {
        match self {
            SlotPath::Polyline { pts, .. } => pts.clone(),
            SlotPath::Arc { r, sweep, .. } => {
                let n = ((sweep.abs().to_degrees() / 3.0).ceil() as usize).max(4);
                (0..=n)
                    .map(|i| self.point(r * sweep.abs() * i as f64 / n as f64))
                    .collect()
            }
        }
    }

    pub fn kind(&self) -> &'static str {
        match self {
            SlotPath::Polyline { pts, .. } if pts.len() == 2 => "straight",
            SlotPath::Polyline { .. } => "polyline",
            SlotPath::Arc { .. } => "arc",
        }
    }
}

/// Slot and engagement residuals, appended after the couplings' (all in length units).
pub fn residuals(m: &Mechanism, q: &[f64], t: &[Rigid], refs: &AngleRefs, out: &mut Vec<f64>) {
    let l = m.length_scale;
    for s in &m.extras.slots {
        let p = t[s.pin].apply(s.at);
        let c = t[s.slotted].apply(s.path.point(s.s0 + q[s.var]));
        let d = sub(p, c);
        let x = mul(
            t[s.pin].rotate(s.axis).cross(t[s.slotted].rotate(s.axis)),
            l,
        );
        out.extend([d.x, d.y, d.z, x.x, x.y, x.z]);
    }
    let base = m.extras.ref_base;
    for (k, e) in m.extras.engages.iter().enumerate() {
        let st = refs.get(base + k).copied().unwrap_or([0.0; 3]);
        let r = if st[0] > 0.5 {
            q[e.vb] - e.ratio * q[e.va] - st[1]
        } else {
            0.0
        };
        out.push(if e.b_angular { r * l } else { r });
    }
}

/// Engagement states after a solved step: engaged while the shifter is inside its window, with
/// the offset b - ratio a taken where the shifter crossed into it. State `[engaged, offset, w]`:
/// while disengaged, `offset` is the offset the pose would lock at and `w` the shifter's value,
/// so the crossing can be interpolated between two poses.
pub fn push_refs(m: &Mechanism, q: &[f64], prev: &AngleRefs, out: &mut AngleRefs) {
    let base = m.extras.ref_base;
    let rest = m.extras.rest_refs();
    for (k, e) in m.extras.engages.iter().enumerate() {
        let p = prev.get(base + k).copied().unwrap_or(rest[k]);
        let w = q[e.vw];
        let tol = 1e-9
            * if m.var_angular[e.vw] {
                1.0
            } else {
                m.length_scale
            };
        let inside = e.lo - tol <= w && w <= e.hi + tol;
        let here = q[e.vb] - e.ratio * q[e.va];
        out.push(if !inside {
            [0.0, here, w]
        } else if p[0] > 0.5 {
            [1.0, p[1], w]
        } else {
            let edge = if p[2] < e.lo { e.lo } else { e.hi };
            let t = if (w - p[2]).abs() > 1e-15 {
                ((edge - p[2]) / (w - p[2])).clamp(0.0, 1.0)
            } else {
                1.0
            };
            [1.0, p[1] + t * (here - p[1]), w]
        });
    }
}

/// Whether a step opened or closed an engagement window (the pose must then be solved again
/// with the new state).
pub fn engagement_changed(m: &Mechanism, a: &AngleRefs, b: &AngleRefs) -> bool {
    let base = m.extras.ref_base;
    (0..m.extras.engages.len())
        .any(|k| a.get(base + k).map(|s| s[0] > 0.5) != b.get(base + k).map(|s| s[0] > 0.5))
}

/// Hard stops of a slot variable: the pin rests against the slot's ends.
pub fn var_bound(m: &Mechanism, v: usize) -> Option<(f64, f64)> {
    m.extras
        .slots
        .iter()
        .find(|s| s.var == v)
        .map(|s| (-s.s0, s.path.len() - s.s0))
}

/// Outline (CCW, in the XY plane) of a slot of width `w` along `pts`, with round ends.
pub fn slot_outline(pts: &[(f64, f64)], w: f64) -> Vec<(f64, f64)> {
    let n = pts.len();
    let h = 0.5 * w;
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
        let k = h / (mx * n0.0 + my * n0.1).max(0.25);
        left.push((p.0 + mx * k, p.1 + my * k));
        right.push((p.0 - mx * k, p.1 - my * k));
    }
    let segs = 12;
    let cap = |c: (f64, f64), d: (f64, f64), out: &mut Vec<(f64, f64)>| {
        // Half circle from the left normal, through d, to the right normal.
        let a_left = (d.0).atan2(-d.1);
        for i in 1..segs {
            let a = a_left - PI * i as f64 / segs as f64;
            out.push((c.0 + h * a.cos(), c.1 + h * a.sin()));
        }
    };
    let mut out = Vec::new();
    // Left side forward, round end, right side back, round start.
    out.extend(left.iter().copied());
    cap(pts[n - 1], dir(n - 2, n - 1), &mut out);
    out.extend(right.iter().rev().copied());
    let d0 = dir(0, 1);
    cap(pts[0], (-d0.0, -d0.1), &mut out);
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

/// A slot-shaped solid along `path` (in the XY plane, at the path's height), `w` wide and `h`
/// tall, to cut from a part.
pub fn slot_solid(path: &SlotPath, w: f64, h: f64, op_id: u32) -> Result<PolyMesh, String> {
    let pts3 = path.polyline();
    let z = pts3.iter().map(|p| p.z).sum::<f64>() / pts3.len() as f64;
    let pts: Vec<(f64, f64)> = pts3.iter().map(|p| (p.x, p.y)).collect();
    let outline = slot_outline(&pts, w);
    sculta_core::primitives::make_extrude_2d(&outline, z - 0.5 * h, z + 0.5 * h, op_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polyline_points_and_closest() {
        let p = SlotPath::new(
            &PathDecl::Polyline(vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0, 0.0, 0.0),
                Vec3::new(10.0, 5.0, 0.0),
            ]),
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 1.0),
        )
        .expect("path");
        assert!((p.len() - 15.0).abs() < 1e-12);
        assert!(sub(p.point(12.0), Vec3::new(10.0, 2.0, 0.0)).len() < 1e-12);
        assert!(sub(p.point(-2.0), Vec3::new(-2.0, 0.0, 0.0)).len() < 1e-12);
        let (s, d) = p.closest(Vec3::new(4.0, 1.0, 0.0));
        assert!((s - 4.0).abs() < 1e-12 && (d - 1.0).abs() < 1e-12);
    }

    #[test]
    fn arc_runs_both_ways() {
        let at = Vec3::new(10.0, 0.0, 2.0);
        let p = SlotPath::new(
            &PathDecl::Arc {
                centre: Vec3::ZERO,
                from_deg: 0.0,
                to_deg: -90.0,
            },
            at,
            Vec3::new(0.0, 0.0, 1.0),
        )
        .expect("arc");
        let q = p.point(p.len());
        assert!(sub(q, Vec3::new(0.0, -10.0, 2.0)).len() < 1e-9, "{q:?}");
        let (s, d) = p.closest(Vec3::new(0.0, -11.0, 2.0));
        assert!((s - p.len()).abs() < 1e-9 && (d - 1.0).abs() < 1e-9);
    }

    #[test]
    fn slot_outline_is_a_stadium() {
        let o = slot_outline(&[(0.0, 0.0), (10.0, 0.0)], 4.0);
        let area: f64 = 0.5
            * o.iter()
                .zip(o.iter().cycle().skip(1))
                .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
                .sum::<f64>();
        // 10 x 4 plus a circle of radius 2 (12-gon halves).
        assert!(area > 40.0 + 12.0 && area < 40.0 + PI * 4.0, "{area}");
    }
}
