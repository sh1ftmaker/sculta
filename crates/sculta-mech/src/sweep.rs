//! Stateless swept clearance: `swing_clear` (revolute arc) and `slide_clear` (straight travel),
//! with the call shape proposed in `contribute/craftsmanship.md` and wrong-nebula/sculta#360.
//! Exact end poses are always sampled, plus optional overtravel `tol`.

use crate::rigid::{mul, transformed, Rigid};
use sculta_core::math::{Aabb, Vec3};
use sculta_core::spatial::clearance;
use sculta_core::PolyMesh;

#[derive(Debug, Clone, Copy)]
pub enum Motion {
    Swing { origin: Vec3, axis: Vec3 },
    Slide { dir: Vec3 },
}

impl Motion {
    /// Pose after `value` degrees (swing) or model units (slide).
    pub fn pose(&self, value: f64) -> Rigid {
        match *self {
            Motion::Swing { origin, axis } => Rigid::about_axis(origin, axis, value.to_radians()),
            Motion::Slide { dir } => Rigid::translation(mul(dir, value)),
        }
    }
}

#[derive(Debug, Clone)]
pub struct SweepReport {
    pub min_distance: f64,
    pub at_value: f64,
    pub first_hit: Option<f64>,
    pub hit_point: Option<[f64; 3]>,
    pub poses: usize,
}

impl SweepReport {
    pub fn summary(&self, query: &str, a: &str, b: &str, unit: &str) -> String {
        match self.first_hit {
            Some(v) => {
                let at = self
                    .hit_point
                    .map(|p| format!(" near [{:.3},{:.3},{:.3}]", p[0], p[1], p[2]))
                    .unwrap_or_default();
                format!(
                    "{query}({a}, {b}): COLLIDES from {v:.3}{unit}{at} ({} poses)",
                    self.poses
                )
            }
            None => format!(
                "{query}({a}, {b}): CLEAR min_dist={:.4} at {:.3}{unit} ({} poses)",
                self.min_distance, self.at_value, self.poses
            ),
        }
    }
}

/// AABB of `bb` moved by `x` (conservative: the eight moved corners).
pub fn moved_aabb(bb: &Aabb, x: &Rigid) -> Aabb {
    let mut out = Aabb::empty();
    for i in 0..8 {
        let p = Vec3::new(
            if i & 1 == 0 { bb.min.x } else { bb.max.x },
            if i & 2 == 0 { bb.min.y } else { bb.max.y },
            if i & 4 == 0 { bb.min.z } else { bb.max.z },
        );
        out.include(x.apply(p));
    }
    out
}

pub fn aabb_gap(a: &Aabb, b: &Aabb) -> f64 {
    let gx = (a.min.x - b.max.x).max(b.min.x - a.max.x).max(0.0);
    let gy = (a.min.y - b.max.y).max(b.min.y - a.max.y).max(0.0);
    let gz = (a.min.z - b.max.z).max(b.min.z - a.max.z).max(0.0);
    (gx * gx + gy * gy + gz * gz).sqrt()
}

/// Move `a` along `motion` from 0 to `span` (+ `tol` overtravel) and measure its clearance to the
/// fixed `b`. Returns 0 as the minimum when any pose intersects.
pub fn sweep_clear(
    a: &PolyMesh,
    b: &PolyMesh,
    motion: &Motion,
    span: f64,
    tol: f64,
    steps: Option<usize>,
) -> SweepReport {
    let n = steps
        .unwrap_or(match motion {
            Motion::Swing { .. } => ((span.abs() / 5.0).ceil() as usize).max(12),
            Motion::Slide { .. } => 16,
        })
        .clamp(2, 720);
    let mut values: Vec<f64> = (0..=n).map(|i| span * i as f64 / n as f64).collect();
    if tol > 0.0 {
        values.push(span + span.signum() * tol);
    }
    let bb_a = a.aabb();
    let bb_b = b.aabb();
    let mut best = SweepReport {
        min_distance: f64::INFINITY,
        at_value: 0.0,
        first_hit: None,
        hit_point: None,
        poses: values.len(),
    };
    for &val in &values {
        let x = motion.pose(val);
        let gap = aabb_gap(&moved_aabb(&bb_a, &x), &bb_b);
        if gap > best.min_distance {
            continue;
        }
        let rep = clearance(&transformed(a, &x), b);
        if rep.intersecting || rep.flush_contact {
            if best.first_hit.is_none() {
                best.first_hit = Some(val);
                best.hit_point = Some(rep.closest_a);
            }
            best.min_distance = 0.0;
            best.at_value = val;
            break;
        }
        if rep.min_distance < best.min_distance {
            best.min_distance = rep.min_distance;
            best.at_value = val;
        }
    }
    if !best.min_distance.is_finite() {
        best.min_distance = aabb_gap(&bb_a, &bb_b);
    }
    best
}
