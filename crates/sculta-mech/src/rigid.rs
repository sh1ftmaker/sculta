//! Rigid transforms (rotation + translation) in Sculta's Z-up model frame.

use sculta_core::math::Vec3;
use sculta_core::PolyMesh;

pub type Mat3 = [[f64; 3]; 3];

pub const IDENTITY3: Mat3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    v(a.x + b.x, a.y + b.y, a.z + b.z)
}

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    v(a.x - b.x, a.y - b.y, a.z - b.z)
}

pub fn mul(a: Vec3, s: f64) -> Vec3 {
    v(a.x * s, a.y * s, a.z * s)
}

pub fn mat_mul(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut o = [[0.0; 3]; 3];
    for (i, row) in o.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    o
}

pub fn transpose(a: &Mat3) -> Mat3 {
    let mut o = [[0.0; 3]; 3];
    for (i, row) in o.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = a[j][i];
        }
    }
    o
}

/// Rodrigues rotation matrix for a unit `axis` and an angle in radians.
pub fn axis_angle(axis: Vec3, angle: f64) -> Mat3 {
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    let (x, y, z) = (axis.x, axis.y, axis.z);
    [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]
}

/// A unit vector perpendicular to `n`.
pub fn perpendicular(n: Vec3) -> Vec3 {
    let pick = if n.x.abs() < 0.9 {
        v(1.0, 0.0, 0.0)
    } else {
        v(0.0, 1.0, 0.0)
    };
    let p = sub(pick, mul(n, pick.dot(n)));
    p.normalized()
}

/// `x -> r * x + t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rigid {
    pub r: Mat3,
    pub t: Vec3,
}

impl Default for Rigid {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Rigid {
    pub const IDENTITY: Rigid = Rigid {
        r: IDENTITY3,
        t: Vec3::ZERO,
    };

    pub fn translation(d: Vec3) -> Self {
        Self { r: IDENTITY3, t: d }
    }

    /// Rotation by `angle` radians about the line through `p` along unit `axis`.
    pub fn about_axis(p: Vec3, axis: Vec3, angle: f64) -> Self {
        let r = axis_angle(axis, angle);
        let t = sub(p, p.mul_mat3(&r));
        Self { r, t }
    }

    pub fn apply(&self, p: Vec3) -> Vec3 {
        add(p.mul_mat3(&self.r), self.t)
    }

    pub fn rotate(&self, d: Vec3) -> Vec3 {
        d.mul_mat3(&self.r)
    }

    /// `self ∘ other`: apply `other` first.
    pub fn then_after(&self, other: &Rigid) -> Rigid {
        Rigid {
            r: mat_mul(&self.r, &other.r),
            t: self.apply(other.t),
        }
    }

    pub fn inverse(&self) -> Rigid {
        let rt = transpose(&self.r);
        Rigid {
            r: rt,
            t: mul(self.t.mul_mat3(&rt), -1.0),
        }
    }

    pub fn is_identity(&self, eps: f64) -> bool {
        (0..3).all(|i| (0..3).all(|j| (self.r[i][j] - IDENTITY3[i][j]).abs() <= eps))
            && self.t.len() <= eps
    }

    /// Euler angles in degrees for Sculta's `rot(rx, ry, rz)` (`Rz * Ry * Rx`).
    pub fn euler_xyz_deg(&self) -> (f64, f64, f64) {
        let m = &self.r;
        let sy = (-m[2][0]).clamp(-1.0, 1.0);
        let ry = sy.asin();
        if sy.abs() < 0.999_999_9 {
            let rx = m[2][1].atan2(m[2][2]);
            let rz = m[1][0].atan2(m[0][0]);
            (rx.to_degrees(), ry.to_degrees(), rz.to_degrees())
        } else {
            let rz = (-m[0][1]).atan2(m[1][1]);
            (0.0, ry.to_degrees(), rz.to_degrees())
        }
    }

    /// Unit quaternion `[x, y, z, w]` of the rotation.
    pub fn quat(&self) -> [f64; 4] {
        mat_to_quat(&self.r)
    }
}

pub fn mat_to_quat(m: &Mat3) -> [f64; 4] {
    let tr = m[0][0] + m[1][1] + m[2][2];
    let q = if tr > 0.0 {
        let s = (tr + 1.0).sqrt() * 2.0;
        [
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
            0.25 * s,
        ]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).sqrt() * 2.0;
        [
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[2][1] - m[1][2]) / s,
        ]
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).sqrt() * 2.0;
        [
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
            (m[0][2] - m[2][0]) / s,
        ]
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).sqrt() * 2.0;
        [
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
            (m[1][0] - m[0][1]) / s,
        ]
    };
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
}

/// A copy of `mesh` moved by `x`, through Sculta's own `rot`/`move` so analytic surfaces,
/// tangent frames and certificates stay consistent.
pub fn transformed(mesh: &PolyMesh, x: &Rigid) -> PolyMesh {
    let mut m = mesh.clone();
    if x.is_identity(1e-15) {
        return m;
    }
    let (rx, ry, rz) = x.euler_xyz_deg();
    m.rotate_deg(rx, ry, rz);
    m.translate(x.t);
    m
}

/// Signed angle (radians) that takes `a` to `b` about unit `n`, both projected onto the plane
/// normal to `n`.
pub fn signed_angle(a: Vec3, b: Vec3, n: Vec3) -> f64 {
    let pa = sub(a, mul(n, a.dot(n)));
    let pb = sub(b, mul(n, b.dot(n)));
    let y = n.dot(pa.cross(pb));
    let x = pa.dot(pb);
    y.atan2(x)
}

/// `raw` shifted by whole turns to lie within half a turn of `near`.
pub fn unwrap_near(raw: f64, near: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    raw + ((near - raw) / tau).round() * tau
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_round_trip_matches_sculta_rot() {
        let x = Rigid::about_axis(v(1.0, 2.0, 3.0), v(0.3, -0.5, 0.81).normalized(), 1.1);
        let (rx, ry, rz) = x.euler_xyz_deg();
        let m = Vec3::euler_xyz_deg_matrix(rx, ry, rz);
        for i in 0..3 {
            for j in 0..3 {
                assert!((m[i][j] - x.r[i][j]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn about_axis_keeps_pivot_fixed() {
        let p = v(4.0, -2.0, 1.0);
        let x = Rigid::about_axis(p, v(0.0, 0.0, 1.0), 0.7);
        assert!(sub(x.apply(p), p).len() < 1e-12);
        let q = x.apply(v(5.0, -2.0, 1.0));
        assert!((sub(q, p).len() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn inverse_and_compose() {
        let a = Rigid::about_axis(v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), 0.4);
        let b = Rigid::translation(v(0.0, 3.0, 0.0)).then_after(&a);
        let id = b.inverse().then_after(&b);
        assert!(id.is_identity(1e-12));
    }

    #[test]
    fn quaternion_of_quarter_turn_about_z() {
        let x = Rigid::about_axis(Vec3::ZERO, v(0.0, 0.0, 1.0), std::f64::consts::FRAC_PI_2);
        let q = x.quat();
        let h = std::f64::consts::FRAC_1_SQRT_2;
        assert!((q[2] - h).abs() < 1e-12 && (q[3] - h).abs() < 1e-12);
    }
}
