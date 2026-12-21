//! Print-in-place ball and socket for `ball_joint`, ball axis vertical.
//!
//! Local frame: the ball's centre at the origin, its neck rising along +Z. The ball is cut flat
//! 45° below its equator (z = -0.707·r), which is where it and the socket ring both stand on the
//! bed, so no surface of either overhangs more than 45°. The socket is a ring whose inside is the
//! ball's sphere grown by the gap, from the bed up to a lip above the equator; the lip comes in to
//! `retain` inside the ball's radius, so the ball cannot pull out without bending the lip.

use sculta_core::primitives::make_revolve;
use sculta_core::PolyMesh;
use std::f64::consts::{FRAC_1_SQRT_2, PI};

const SEGS: usize = 96;

#[derive(Debug, Clone)]
pub struct BallSocket {
    /// Ball radius, neck radius, print gap, lip overlap, ring wall, neck length above the ball.
    pub r: f64,
    pub rn: f64,
    pub gap: f64,
    pub retain: f64,
    pub wall: f64,
    pub neck_len: f64,
    /// Wanted cone half-angle (radians).
    pub cone: f64,
}

/// What the geometry allows.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// Lip height above the centre, lip radius, lip latitude (overhang) and the cone limit.
    pub hl: f64,
    pub rho: f64,
    pub lat: f64,
    pub cone: f64,
    /// Ball centre above the bed.
    pub zc: f64,
}

impl BallSocket {
    pub fn rs(&self) -> f64 {
        self.r + self.gap
    }

    pub fn limits(&self) -> Result<Limits, String> {
        let rs = self.rs();
        let rho = self.r - self.retain;
        if self.retain <= 0.0 || rho <= self.rn {
            return Err(format!(
                "retain must be > 0 and leave the lip wider than the neck (lip radius {}, neck radius {})",
                super::click::fmt(rho),
                super::click::fmt(self.rn)
            ));
        }
        let hl = (rs * rs - rho * rho).sqrt();
        let lat = (hl / rs).asin();
        let d = rho.hypot(hl);
        let cone = rho.atan2(hl) - (self.rn / d).asin();
        Ok(Limits {
            hl,
            rho,
            lat,
            cone,
            zc: self.r * FRAC_1_SQRT_2,
        })
    }

    /// The ball and its neck, as one revolve.
    pub fn ball(&self, op_id: u32) -> Result<PolyMesh, String> {
        let r = self.r;
        let zc = r * FRAC_1_SQRT_2;
        let top_lat = (self.rn / r).acos();
        let mut prof = vec![(0.0, -zc)];
        let a0 = -PI / 4.0;
        let n = 48;
        for i in 0..=n {
            let a = a0 + (top_lat - a0) * i as f64 / n as f64;
            prof.push((r * a.cos(), r * a.sin()));
        }
        let top = r + self.neck_len;
        prof.push((self.rn, top));
        prof.push((0.0, top));
        make_revolve(&prof, SEGS, op_id)
    }

    /// The socket ring (the inside circumscribed so its facets never come inside the gap).
    pub fn socket(&self, op_id: u32) -> Result<PolyMesh, String> {
        let lim = self.limits()?;
        let rs = self.rs();
        let zc = lim.zc;
        let k = 1.0 / (PI / SEGS as f64).cos();
        let ro = rs + self.wall;
        let lo = -(zc / rs).asin();
        let mut prof = vec![(ro, -zc), (ro, lim.hl), (lim.rho * k, lim.hl)];
        let n = 64;
        for i in 1..=n {
            let a = lim.lat + (lo - lim.lat) * i as f64 / n as f64;
            prof.push((rs * a.cos() * k, rs * a.sin()));
        }
        prof.push((ro, -zc));
        make_revolve(&prof, SEGS, op_id)
    }

    /// Design checks, as report lines (ERROR lines count as issues).
    pub fn notes(&self, name: &str, mm: f64) -> Vec<String> {
        let f = |x: f64| super::click::fmt(x * mm);
        let mut out = Vec::new();
        let lim = match self.limits() {
            Ok(l) => l,
            Err(e) => return vec![format!("ERROR ball_socket {name}: {e}")],
        };
        out.push(format!(
            "ball_socket {name}: ball Ø{} on a Ø{} neck, gap {} mm; centre {} mm above the bed (put at= there so both stand on the bed)",
            f(2.0 * self.r),
            f(2.0 * self.rn),
            f(self.gap),
            f(lim.zc)
        ));
        out.push(format!(
            "ball_socket {name}: the lip rises {} mm past the equator and comes {} mm inside the ball: it holds the ball",
            f(lim.hl),
            f(self.retain)
        ));
        if lim.lat > PI / 4.0 + 1e-9 {
            out.push(format!(
                "ERROR ball_socket {name}: the lip overhangs {:.0}° (over 45°): lower retain or raise the gap",
                lim.lat.to_degrees()
            ));
        } else {
            out.push(format!(
                "ball_socket {name}: socket overhang {:.0}° at the lip, ball 45° at its flat: prints without supports with the ball axis vertical",
                lim.lat.to_degrees()
            ));
        }
        if lim.rho - self.rn < self.gap {
            out.push(format!(
                "ERROR ball_socket {name}: the neck passes {} mm from the lip (under the {} mm gap): thin the neck",
                f(lim.rho - self.rn),
                f(self.gap)
            ));
        }
        if lim.cone + 1e-9 < self.cone {
            out.push(format!(
                "ERROR ball_socket {name}: the neck meets the lip at ±{:.1}°, short of the ±{:.0}° asked: thin the neck or lower retain",
                lim.cone.to_degrees(),
                self.cone.to_degrees()
            ));
        } else {
            out.push(format!(
                "ball_socket {name}: cone limit ±{:.1}° (neck against the lip)",
                lim.cone.to_degrees()
            ));
        }
        out
    }
}
