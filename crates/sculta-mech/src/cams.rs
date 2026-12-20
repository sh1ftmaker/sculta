//! Intermittent and programmed motion: disc cams with followers, and Geneva drives.
//!
//! Both couple a turning input to an output through a function rather than a ratio. The
//! solver sees them as a table `q_out = f(q_in)`, periodic in the input with a fixed step per
//! turn (a Geneva wheel indexes one slot per turn; a cam returns to where it started).

use crate::gears::{bore_outline, circle};
use crate::rigid::{sub, Rigid};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_cylinder, make_extrude_2d};
use sculta_core::PolyMesh;
use std::f64::consts::PI;

pub const TAG_CAM: &str = "mech:cam";
pub const TAG_GENEVA: &str = "mech:geneva";

/// `q_b = f(q_a)` sampled over one period of the input, continuing with `step` per period.
#[derive(Debug, Clone)]
pub struct Table {
    pub period: f64,
    pub step: f64,
    /// Samples at `period * i / ys.len()`.
    pub ys: Vec<f64>,
}

impl Table {
    pub fn eval(&self, x: f64) -> f64 {
        let n = self.ys.len();
        let k = (x / self.period).floor();
        let u = (x - k * self.period) / self.period * n as f64;
        let i = (u.floor() as usize).min(n - 1);
        let f = u - i as f64;
        let y0 = self.ys[i];
        let y1 = if i + 1 < n {
            self.ys[i + 1]
        } else {
            self.ys[0] + self.step
        };
        y0 + (y1 - y0) * f + k * self.step
    }

    /// Largest |dy/dx| over the table.
    pub fn max_slope(&self) -> f64 {
        let n = self.ys.len();
        let dx = self.period / n as f64;
        (0..n)
            .map(|i| {
                let y1 = if i + 1 < n {
                    self.ys[i + 1]
                } else {
                    self.ys[0] + self.step
                };
                ((y1 - self.ys[i]) / dx).abs()
            })
            .fold(0.0, f64::max)
    }
}

/// Normalised follower motion over a rise (0 → 1 as `u` goes 0 → 1).
pub fn motion_law(law: &str, u: f64) -> Result<f64, String> {
    let u = u.clamp(0.0, 1.0);
    Ok(match law {
        "cycloidal" => u - (2.0 * PI * u).sin() / (2.0 * PI),
        "harmonic" | "simple_harmonic" => 0.5 * (1.0 - (PI * u).cos()),
        "345" | "polynomial" => u.powi(3) * (10.0 - 15.0 * u + 6.0 * u * u),
        "linear" | "uniform" => u,
        other => {
            return Err(format!(
                "unknown motion law '{other}' (cycloidal, harmonic, 345, linear)"
            ))
        }
    })
}

/// Follower lift (0..1) at cam angle `th` (degrees) for a rise over `rise` and a fall over
/// `fall`, dwelling elsewhere.
pub fn program(th: f64, rise: (f64, f64), fall: (f64, f64), law: &str) -> Result<f64, String> {
    let th = th.rem_euclid(360.0);
    let within = |a: f64, b: f64| -> Option<f64> {
        let span = (b - a).rem_euclid(360.0);
        let d = (th - a).rem_euclid(360.0);
        (span > 0.0 && d <= span).then(|| d / span)
    };
    if let Some(u) = within(rise.0, rise.1) {
        return motion_law(law, u);
    }
    if let Some(u) = within(fall.0, fall.1) {
        return Ok(1.0 - motion_law(law, u)?);
    }
    // Dwell: high between the rise's end and the fall's start.
    let after_rise = (th - rise.1).rem_euclid(360.0);
    let to_fall = (fall.0 - rise.1).rem_euclid(360.0);
    Ok(if after_rise <= to_fall { 1.0 } else { 0.0 })
}

#[derive(Debug, Clone)]
pub struct CamSpec {
    pub base_r: f64,
    pub lift: f64,
    pub rise: (f64, f64),
    pub fall: (f64, f64),
    pub law: String,
    /// Roller radius of the follower it is cut for (0: knife edge or flat).
    pub roller: f64,
    pub h: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
}

/// Disc cam about Z, cut for a radial follower on +Y: as the cam turns by θ (counter-clockwise)
/// the follower's roller centre sits `base_r + roller + lift * L(θ)` from the axis.
pub fn cam(s: &CamSpec, op_id: u32) -> Result<PolyMesh, String> {
    if !(s.base_r > 0.0 && s.lift >= 0.0 && s.h > 0.0 && s.roller >= 0.0) {
        return Err("cam needs base_r > 0, lift >= 0, h > 0 and roller >= 0".into());
    }
    let n = 720;
    // Pitch curve: the roller centre's path in the cam's frame.
    let pitch: Vec<(f64, f64)> = (0..n)
        .map(|i| {
            let psi = 360.0 * i as f64 / n as f64;
            let th = 90.0 - psi;
            let r = s.base_r + s.roller + s.lift * program(th, s.rise, s.fall, &s.law)?;
            let a = psi.to_radians();
            Ok((r * a.cos(), r * a.sin()))
        })
        .collect::<Result<_, String>>()?;
    let profile: Vec<(f64, f64)> = if s.roller > 0.0 {
        // Offset inward by the roller radius along the pitch curve's normal.
        (0..n)
            .map(|i| {
                let p0 = pitch[(i + n - 1) % n];
                let p2 = pitch[(i + 1) % n];
                let (tx, ty) = (p2.0 - p0.0, p2.1 - p0.1);
                let l = tx.hypot(ty).max(1e-12);
                // CCW curve: the outward normal is the tangent turned clockwise.
                let (nx, ny) = (ty / l, -tx / l);
                (pitch[i].0 - s.roller * nx, pitch[i].1 - s.roller * ny)
            })
            .collect()
    } else {
        pitch
    };
    // Undercut: the offset curve doubles back where the pitch curve bends tighter than the roller.
    if s.roller > 0.0 {
        let turn: f64 = (0..n)
            .map(|i| {
                let a = profile[i];
                let b = profile[(i + 1) % n];
                let c = profile[(i + 2) % n];
                let (u, v) = ((b.0 - a.0, b.1 - a.1), (c.0 - b.0, c.1 - b.1));
                (u.0 * v.1 - u.1 * v.0).atan2(u.0 * v.0 + u.1 * v.1)
            })
            .sum();
        if (turn - 2.0 * PI).abs() > 0.1 {
            return Err(format!(
                "the cam profile undercuts: the roller (r {}) is larger than the pitch curve's tightest bend; use a smaller roller, a larger base circle or a gentler rise",
                s.roller
            ));
        }
    }
    let holes = if s.bore > 0.0 {
        vec![bore_outline(s.bore, s.dflat)]
    } else {
        Vec::new()
    };
    let mut m = if holes.is_empty() {
        make_extrude_2d(&profile, -0.5 * s.h, 0.5 * s.h, op_id)?
    } else {
        make_extrude_2d_with_holes(&profile, &holes, -0.5 * s.h, 0.5 * s.h, op_id)?
    };
    m.tag_all_faces(TAG_CAM);
    Ok(m)
}

/// Follower position along `dir` (from the cam axis) against the cam mesh turned by `theta`.
/// `roller` 0 with `flat` false is a knife edge; `flat` is a flat face square to `dir`.
pub fn follower_reach(
    pts: &[Vec3],
    centre: Vec3,
    axis: Vec3,
    dir: Vec3,
    theta: f64,
    roller: f64,
    flat: bool,
) -> Option<f64> {
    let rot = Rigid::about_axis(centre, axis, theta);
    let side = axis.cross(dir);
    let mut best: Option<f64> = None;
    let width = if flat {
        f64::INFINITY
    } else {
        roller.max(1e-9)
    };
    for p in pts {
        let q = sub(rot.apply(*p), centre);
        let (along, across) = (q.dot(dir), q.dot(side));
        if across.abs() > width {
            continue;
        }
        let reach = if flat {
            along
        } else if roller > 0.0 {
            along + (roller * roller - across * across).max(0.0).sqrt()
        } else {
            along
        };
        best = Some(best.map_or(reach, |b: f64| b.max(reach)));
    }
    best
}

/// Geneva drive proportions for `n` slots at centre distance `c`.
#[derive(Debug, Clone, Copy)]
pub struct Geneva {
    pub n: usize,
    pub c: f64,
    pub pin_r: f64,
    pub gap: f64,
}

impl Geneva {
    /// Crank radius to the pin centre.
    pub fn a(&self) -> f64 {
        self.c * (PI / self.n as f64).sin()
    }

    /// Wheel radius to the slot mouths.
    pub fn b(&self) -> f64 {
        self.c * (PI / self.n as f64).cos()
    }

    /// Locking disc radius on the driver.
    pub fn lock_r(&self) -> f64 {
        self.a() - self.pin_r - 2.0 * self.gap
    }

    fn check(&self) -> Result<(), String> {
        if !(3..=24).contains(&self.n) {
            return Err(format!("geneva needs 3..=24 slots (got {})", self.n));
        }
        if !(self.c > 0.0 && self.pin_r > 0.0 && self.gap >= 0.0) {
            return Err("geneva needs c > 0, pin_r > 0 and gap >= 0".into());
        }
        if self.lock_r() < 2.0 * self.pin_r {
            return Err(format!(
                "geneva pin r {} is too big for {} slots at centre distance {}: the locking disc would be {:.3}",
                self.pin_r,
                self.n,
                self.c,
                self.lock_r()
            ));
        }
        Ok(())
    }

    /// Wheel rotation (radians, from the modelled pose) when the driver has turned `theta`
    /// counter-clockwise from its modelled pose (pin pointing away from the wheel, wheel on -X).
    pub fn wheel_angle(&self, theta: f64) -> f64 {
        let n = self.n as f64;
        let step = -2.0 * PI / n;
        let k = (theta / (2.0 * PI)).floor();
        let th = theta - k * 2.0 * PI;
        let t_in = 0.5 * PI + PI / n;
        let t_out = 1.5 * PI - PI / n;
        let a = self.a();
        let within = if th < t_in {
            0.0
        } else if th > t_out {
            step
        } else {
            // The engaged slot points from the wheel (origin of this frame) at the pin, which
            // circles the driver at (c, 0); that slot sat at +π/n in the modelled pose.
            let px = self.c + a * th.cos();
            let py = a * th.sin();
            py.atan2(px) - PI / n
        };
        within + k * step
    }

    pub fn table(&self) -> Table {
        let n = 1440;
        Table {
            period: 2.0 * PI,
            step: -2.0 * PI / self.n as f64,
            ys: (0..n)
                .map(|i| self.wheel_angle(2.0 * PI * i as f64 / n as f64))
                .collect(),
        }
    }

    /// Slotted wheel about Z, slots between the locking arcs, one arc facing +X.
    pub fn wheel(&self, h: f64, bore: f64, op_id: u32) -> Result<PolyMesh, String> {
        self.check()?;
        let n = self.n;
        let pitch = 2.0 * PI / n as f64;
        let r_out = (self.b().powi(2) + self.pin_r.powi(2)).sqrt();
        let mut m = make_extrude_2d(&circle(r_out, 192), -0.5 * h, 0.5 * h, op_id)?;
        let half_w = self.pin_r + 0.5 * self.gap;
        let inner = self.c - self.a() - self.pin_r - self.gap;
        for k in 0..n {
            let ang = PI / n as f64 + pitch * k as f64;
            // Slot: a stadium from `inner` out past the rim.
            let len = r_out + 1.0 - inner;
            let mut slot = vec![];
            let steps = 12;
            for i in 0..=steps {
                let t = PI * 0.5 + PI * i as f64 / steps as f64;
                slot.push((inner + half_w * t.cos(), half_w * t.sin()));
            }
            slot.push((inner + len, -half_w));
            slot.push((inner + len, half_w));
            let (s, c) = ang.sin_cos();
            let slot: Vec<(f64, f64)> = slot
                .into_iter()
                .map(|(x, y)| (x * c - y * s, x * s + y * c))
                .collect();
            let cut = make_extrude_2d(&slot, -h, h, op_id)?;
            m = boolean_op(&m, &cut, BoolOp::Difference, None, op_id)?;
            // Locking arc where the driver's disc sits, centred on the driver's position.
            let la = pitch * k as f64;
            let lock = make_cylinder(self.lock_r() + self.gap, 2.0 * h, 192, op_id);
            let lock = crate::rigid::transformed(
                &lock,
                &Rigid::translation(Vec3::new(self.c * la.cos(), self.c * la.sin(), 0.0)),
            );
            m = boolean_op(&m, &lock, BoolOp::Difference, None, op_id)?;
        }
        if bore > 0.0 {
            let cut = make_extrude_2d(&circle(bore, 48), -h, h, op_id)?;
            m = boolean_op(&m, &cut, BoolOp::Difference, None, op_id)?;
        }
        m.tag_all_faces(&format!("{TAG_GENEVA}:wheel:{n}"));
        Ok(m)
    }

    /// Driver about Z: a locking disc in the wheel's layer with a relief facing +X, the pin at
    /// +X on a crank plate below (`plate` thick, `gap` under the wheel).
    pub fn driver(&self, h: f64, plate: f64, bore: f64, op_id: u32) -> Result<PolyMesh, String> {
        self.check()?;
        let a = self.a();
        let r_wheel = (self.b().powi(2) + self.pin_r.powi(2)).sqrt();
        let disc = make_extrude_2d(&circle(self.lock_r(), 192), -0.5 * h, 0.5 * h, op_id)?;
        // Relief for the wheel's tips while it indexes: cut through the wheel's layer only,
        // after everything is joined, so the hub cannot fill it.
        let rel_h = h + 0.5 * self.gap + 1.0;
        let relief = crate::rigid::transformed(
            &make_cylinder(r_wheel + self.gap, rel_h, 192, op_id),
            &Rigid::translation(Vec3::new(
                self.c,
                0.0,
                -0.5 * h - 0.5 * self.gap + 0.5 * rel_h,
            )),
        );
        let z0 = -0.5 * h - self.gap - plate;
        let plate_r = a + 1.5 * self.pin_r;
        let crank = crate::rigid::transformed(
            &make_cylinder(plate_r, plate, 192, op_id),
            &Rigid::translation(Vec3::new(0.0, 0.0, z0 + 0.5 * plate)),
        );
        let pin_h = 0.5 * h - z0;
        let pin = crate::rigid::transformed(
            &make_cylinder(self.pin_r, pin_h, 48, op_id),
            &Rigid::translation(Vec3::new(a, 0.0, z0 + 0.5 * pin_h)),
        );
        // Hub joining the disc to the plate across the gap, small enough that the wheel never
        // swings over it.
        let hub_r = (0.5 * self.lock_r()).min(0.8 * (self.c - r_wheel - self.gap));
        let hub = crate::rigid::transformed(
            &make_cylinder(hub_r, self.gap + plate + 0.5 * h, 96, op_id),
            &Rigid::translation(Vec3::new(0.0, 0.0, z0 + 0.5 * (self.gap + plate + 0.5 * h))),
        );
        let mut m = boolean_op(&disc, &crank, BoolOp::Union, None, op_id)?;
        m = boolean_op(&m, &pin, BoolOp::Union, None, op_id)?;
        m = boolean_op(&m, &hub, BoolOp::Union, None, op_id)?;
        m = boolean_op(&m, &relief, BoolOp::Difference, None, op_id)?;
        if bore > 0.0 {
            let cut = make_extrude_2d(&circle(bore, 48), -10.0 * h - plate, 10.0 * h, op_id)?;
            m = boolean_op(&m, &cut, BoolOp::Difference, None, op_id)?;
        }
        m.tag_all_faces(&format!("{TAG_GENEVA}:driver:{}", self.n));
        Ok(m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn program_rises_dwells_and_falls() {
        let p = |t| program(t, (0.0, 120.0), (180.0, 300.0), "cycloidal").expect("law");
        assert!(p(0.0).abs() < 1e-12);
        assert!((p(60.0) - 0.5).abs() < 1e-12);
        assert!((p(150.0) - 1.0).abs() < 1e-12);
        assert!((p(240.0) - 0.5).abs() < 1e-12);
        assert!(p(330.0).abs() < 1e-12);
    }

    #[test]
    fn geneva_indexes_one_slot_per_turn() {
        let g = Geneva {
            n: 4,
            c: 40.0,
            pin_r: 2.5,
            gap: 0.3,
        };
        assert!(g.wheel_angle(0.4).abs() < 1e-12);
        assert!((g.wheel_angle(PI) - (-PI / 4.0)).abs() < 1e-9);
        assert!((g.wheel_angle(2.0 * PI - 0.1) - (-PI / 2.0)).abs() < 1e-9);
        let t = g.table();
        assert!((t.eval(4.0 * PI + 0.2) - (-PI)).abs() < 1e-9);
    }
}
