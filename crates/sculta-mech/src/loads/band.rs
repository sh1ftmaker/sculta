//! Rubber bands: a pull between a point on one part and a point on another (or on the ground).
//!
//! A band only pulls. Shorter than its rest length it hangs slack and does nothing, which is what
//! sets it apart from the printed springs. Two laws give the pull from the length `l` and the rest
//! length `l0` (stretch λ = l / l0):
//!
//! - `k=`: a measured rate, `T = k (l - l0)`.
//! - `size=(w, t)`: a rubber strip, `T = G A (λ - 1/λ²)`, the neo-Hookean (Gaussian chain) law for
//!   simple extension, with `A` the unstretched section of all strands and `G` the shear modulus.
//!   For small stretch it is a spring of rate `3 G A / l0`.
//!
//! The energy (N·mm) joins the load potential, so settling, drive effort and friction see it.

use crate::mechanism::Mechanism;
use crate::parts::frame_rigid;
use crate::rigid::{add, mul, perpendicular, sub, transformed, Rigid};
use sculta_core::math::Vec3;
use sculta_core::primitives::make_cylinder;
use sculta_core::PolyMesh;

/// Default shear modulus of vulcanised natural rubber, MPa. Fits to Treloar's 1944 data give a
/// neo-Hookean C1 of about 0.18 MPa and other gum rubbers about 0.22 MPa (G = 2 C1 = 0.36..0.45);
/// Young's moduli of 1..2 MPa for unfilled natural rubber (G = E/3) span 0.33..0.67. [S]: seen in
/// search summaries, not read in the papers. Bands vary by brand and age: a hung weight and `k=`
/// beat this figure.
pub const SHEAR_MPA: f64 = 0.36;

/// Stretch beyond which the report says the rubber law reads low, because real rubber stiffens as
/// its chains run out of length (engineering judgment; there is no sharp limit).
pub const STRETCH_NOTE: f64 = 3.0;

#[derive(Debug, Clone, Copy)]
pub enum BandLaw {
    /// N/mm for the whole band.
    Linear { k: f64 },
    /// Strip width and thickness (mm, unstretched), strands side by side, shear modulus (MPa).
    Rubber {
        w: f64,
        t: f64,
        strands: f64,
        shear: f64,
    },
}

impl BandLaw {
    /// Pull (N) at length `l` for rest length `l0`, both mm; zero when slack.
    pub fn pull(&self, l: f64, l0: f64) -> f64 {
        if l <= l0 {
            return 0.0;
        }
        match *self {
            BandLaw::Linear { k } => k * (l - l0),
            BandLaw::Rubber { .. } => {
                let x = l / l0;
                self.ga() * (x - 1.0 / (x * x))
            }
        }
    }

    /// Stored energy (N·mm) at length `l`; zero when slack.
    pub fn energy(&self, l: f64, l0: f64) -> f64 {
        if l <= l0 {
            return 0.0;
        }
        match *self {
            BandLaw::Linear { k } => 0.5 * k * (l - l0) * (l - l0),
            BandLaw::Rubber { .. } => {
                let x = l / l0;
                self.ga() * l0 * (0.5 * x * x + 1.0 / x - 1.5)
            }
        }
    }

    /// Shear modulus times section, N (0 for a measured rate).
    fn ga(&self) -> f64 {
        match *self {
            BandLaw::Linear { .. } => 0.0,
            BandLaw::Rubber {
                w,
                t,
                strands,
                shear,
            } => shear * w * t * strands,
        }
    }

    /// Rest length that gives a pull of `pull` (N) at length `l` (mm).
    pub fn rest_for(&self, l: f64, pull: f64) -> Result<f64, String> {
        match *self {
            BandLaw::Linear { k } => {
                let l0 = l - pull / k;
                if l0 <= 0.0 {
                    return Err(format!(
                        "k={k} N/mm cannot pull {pull} N over {l:.3} mm (it would need a rest length below zero): use a stiffer band"
                    ));
                }
                Ok(l0)
            }
            BandLaw::Rubber { .. } => {
                let want = pull / self.ga();
                let f = |x: f64| x - 1.0 / (x * x);
                let (mut lo, mut hi) = (1.0, want + 2.0);
                for _ in 0..200 {
                    let mid = 0.5 * (lo + hi);
                    if f(mid) < want {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                Ok(l / (0.5 * (lo + hi)))
            }
        }
    }

    /// How the report names it.
    pub fn describe(&self) -> String {
        match *self {
            BandLaw::Linear { k } => format!("{} N/mm", trim(k)),
            BandLaw::Rubber {
                w,
                t,
                strands,
                shear,
            } => format!(
                "{} strand{} {} x {} mm, G {} MPa",
                trim(strands),
                if strands == 1.0 { "" } else { "s" },
                trim(w),
                trim(t),
                trim(shear)
            ),
        }
    }
}

fn trim(x: f64) -> String {
    let s = format!("{x:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// `rest=` or `pull=` of a declaration.
#[derive(Debug, Clone, Copy)]
pub enum BandSet {
    /// Unstretched length between the two points, model units.
    Rest(f64),
    /// Pull in the modelled pose, N.
    Pull(f64),
}

#[derive(Debug, Clone)]
pub struct BandDecl {
    pub name: String,
    /// `None` is the ground.
    pub a: Option<String>,
    pub b: Option<String>,
    pub at_a: Vec3,
    pub at_b: Vec3,
    pub law: BandLaw,
    pub set: BandSet,
    pub line: usize,
}

/// A band resolved against the mechanism's bodies.
#[derive(Debug, Clone)]
pub struct Band {
    pub name: String,
    pub a: Option<usize>,
    pub b: Option<usize>,
    /// Attachment points in the modelled pose.
    pub pa: Vec3,
    pub pb: Vec3,
    pub law: BandLaw,
    /// Rest length, mm.
    pub rest: f64,
}

impl Band {
    /// The two attachment points for body transforms `t`.
    pub fn ends(&self, t: &[Rigid]) -> (Vec3, Vec3) {
        let at = |b: Option<usize>, p: Vec3| b.map_or(p, |b| t[b].apply(p));
        (at(self.a, self.pa), at(self.b, self.pb))
    }

    /// Length (mm) for body transforms `t`.
    pub fn length(&self, m: &Mechanism, t: &[Rigid]) -> f64 {
        let (a, b) = self.ends(t);
        sub(b, a).len() * m.unit_mm
    }

    pub fn energy(&self, m: &Mechanism, t: &[Rigid]) -> f64 {
        self.law.energy(self.length(m, t), self.rest)
    }

    /// Energy in the modelled pose, N·mm.
    pub fn energy_modelled(&self, m: &Mechanism) -> f64 {
        self.law
            .energy(sub(self.pb, self.pa).len() * m.unit_mm, self.rest)
    }

    /// A pull typical of this band (N) even when it is modelled slack, to scale tolerances.
    pub fn pull_scale(&self, m: &Mechanism) -> f64 {
        let l = sub(self.pb, self.pa).len() * m.unit_mm;
        self.law.pull(l.max(1.2 * self.rest), self.rest)
    }

    /// Diameter to draw it with (model units): a round cord of the same section, thinning as it
    /// stretches at constant volume.
    pub fn drawn_d(&self, m: &Mechanism, l: f64) -> f64 {
        let area = match self.law {
            BandLaw::Linear { .. } => 2.0,
            BandLaw::Rubber { w, t, strands, .. } => w * t * strands,
        };
        (4.0 * area / std::f64::consts::PI / (l / self.rest).max(1.0)).sqrt() / m.unit_mm
    }
}

/// Rigid pieces that draw one band in an animation: glTF nodes move without stretching, so the
/// band is a row of short overlapping rods that slide apart as it lengthens.
const PIECES: usize = 24;

/// Placement of a rod modelled along Z, moved to `p` and turned along `a` to `b`.
fn along(a: Vec3, b: Vec3, p: Vec3) -> Rigid {
    let e3 = sub(b, a).normalized();
    let e1 = perpendicular(e3);
    frame_rigid(p, e1, e3.cross(e1), e3)
}

impl Band {
    /// The band as one straight rod for body transforms `t`.
    pub fn mesh(&self, m: &Mechanism, t: &[Rigid]) -> PolyMesh {
        let (a, b) = self.ends(t);
        let l = sub(b, a).len();
        let rod = make_cylinder(0.5 * self.drawn_d(m, l * m.unit_mm), l, 12, 1);
        transformed(&rod, &along(a, b, mul(add(a, b), 0.5)))
    }

    /// Pieces in the modelled pose and, for each pose in `poses`, how each has moved from there.
    pub fn pieces(&self, m: &Mechanism, poses: &[&[Rigid]]) -> (Vec<PolyMesh>, Vec<Vec<Rigid>>) {
        let longest = poses.iter().map(|t| self.length(m, t)).fold(0.0, f64::max);
        let rod = make_cylinder(
            0.5 * self.drawn_d(m, longest),
            longest / m.unit_mm / PIECES as f64,
            12,
            1,
        );
        let place = |a: Vec3, b: Vec3| -> Vec<Rigid> {
            (0..PIECES)
                .map(|i| {
                    let f = (i as f64 + 0.5) / PIECES as f64;
                    along(a, b, add(a, mul(sub(b, a), f)))
                })
                .collect()
        };
        let rest = place(self.pa, self.pb);
        let meshes = rest.iter().map(|r| transformed(&rod, r)).collect();
        let moves = poses
            .iter()
            .map(|t| {
                let (a, b) = self.ends(t);
                place(a, b)
                    .iter()
                    .zip(&rest)
                    .map(|(now, was)| now.then_after(&was.inverse()))
                    .collect()
            })
            .collect();
        (meshes, moves)
    }
}

/// Energy stored in every band (N·mm).
pub fn stored(m: &Mechanism, t: &[Rigid]) -> f64 {
    m.extras.bands.iter().map(|b| b.energy(m, t)).sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    const STRIP: BandLaw = BandLaw::Rubber {
        w: 2.0,
        t: 1.0,
        strands: 2.0,
        shear: 0.36,
    };

    #[test]
    fn pull_is_the_slope_of_the_energy_and_zero_when_slack() {
        for law in [BandLaw::Linear { k: 0.3 }, STRIP] {
            assert_eq!(law.pull(39.9, 40.0), 0.0);
            assert_eq!(law.energy(12.0, 40.0), 0.0);
            for l in [40.5, 50.0, 90.0, 140.0] {
                let h = 1e-4;
                let slope = (law.energy(l + h, 40.0) - law.energy(l - h, 40.0)) / (2.0 * h);
                assert!((slope - law.pull(l, 40.0)).abs() < 1e-6, "{law:?} at {l}");
            }
        }
    }

    #[test]
    fn rubber_strip_numbers() {
        // Doubled in length: G A (2 - 1/4) = 0.36 x 4 x 1.75.
        assert!((STRIP.pull(80.0, 40.0) - 2.52).abs() < 1e-9);
        // Small stretch: a spring of rate 3 G A / l0.
        let k = 3.0 * 0.36 * 4.0 / 40.0;
        assert!((STRIP.pull(40.004, 40.0) / 0.004 - k).abs() < 1e-3 * k);
    }

    #[test]
    fn rest_length_gives_back_the_pull() {
        for law in [BandLaw::Linear { k: 0.3 }, STRIP] {
            for pull in [0.0, 0.2, 1.5, 4.0] {
                let l0 = law.rest_for(50.0, pull).expect("rest");
                assert!((law.pull(50.0, l0) - pull).abs() < 1e-9, "{law:?} {pull}");
            }
        }
        assert!(BandLaw::Linear { k: 0.01 }.rest_for(50.0, 2.0).is_err());
    }
}
