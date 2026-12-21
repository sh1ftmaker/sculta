//! What each joint, coupling and slot contributes to friction, resolved once per mechanism:
//! the pair of materials (and so the coefficients), and the geometry the friction forces act
//! through (pin radius and bearing length, guide length and width, pitch radii, flank angles).

use super::table::{self, Coeffs};
use super::{FrictionDecl, FrictionDecls};
use crate::decl::{CouplingKind, Decls, JointKind};
use crate::mechanism::{CouplingModel, Mechanism};
use crate::rigid::{add, mul, perpendicular, sub};
use sculta_core::math::Vec3;
use sculta_core::PolyMesh;

/// Pin radius assumed when no bore or pin is found (an M3 screw as the axle), mm.
pub const DEFAULT_PIN_MM: f64 = 1.5;
/// Ball radius assumed when no sphere is found, mm.
pub const DEFAULT_BALL_MM: f64 = 5.0;
/// Mean thread radius assumed for a lead screw not made by `screw_rod`, mm (Tr8).
pub const DEFAULT_SCREW_RM_MM: f64 = 3.5;
/// Flank angle assumed for such a screw, degrees (ISO trapezoidal).
pub const DEFAULT_FLANK_DEG: f64 = 15.0;

/// Where a joint rubs.
#[derive(Debug, Clone)]
pub enum JointGeom {
    /// No sliding contact: fixed, flexure and blade slide ("flexures don't rub").
    None,
    /// Pin in a bore (revolute, cylindrical): radius, bearing length and thrust radius (model
    /// units), and the middle of the bearing on the axis in the modelled pose.
    Pin {
        r: f64,
        len: f64,
        thrust: f64,
        centre: Vec3,
    },
    /// Prismatic guide: spans of the parent's and the child's parts along the axis (from the
    /// joint's `at`, modelled pose), the centre of their common cross-section, its width, and
    /// the normal of one pair of guide faces (square to the axis; the other pair is square to
    /// both).
    Slide {
        parent: (f64, f64),
        child: (f64, f64),
        centre: Vec3,
        w: f64,
        face: Vec3,
    },
    /// Ball in a socket: ball radius and centre.
    Ball { r: f64, centre: Vec3 },
    /// Cardan cross: pin radius (both pins) and centre.
    Cross { r: f64, centre: Vec3 },
}

#[derive(Debug, Clone)]
pub struct JointFriction {
    pub joint: usize,
    pub geom: JointGeom,
    pub c: Coeffs,
    /// The bought bearing it runs in (rolling friction).
    pub bearing: Option<String>,
    /// Constant torque (N·mm) from `drag=` on plain revolutes.
    pub drag: f64,
    pub notes: Vec<String>,
}

/// How a coupling rubs.
#[derive(Debug, Clone)]
pub enum MeshKind {
    /// Parallel-axis gears: transverse pressure angle and helix angle (radians).
    Spur {
        pa: f64,
        helix: f64,
        internal: bool,
        z: (f64, f64),
    },
    /// Bevel gears: pressure angle, pitch cone angles (radians), tooth counts.
    Bevel {
        pa: f64,
        delta: (f64, f64),
        z: (f64, f64),
    },
    /// Skew axes (worm and wheel, crossed helical gears): the teeth slide along each other.
    /// Pitch radii of a and b, normal pressure angle; `worm` says which member is a worm and
    /// gives its lead angle.
    Skew {
        ra: f64,
        rb: f64,
        alpha_n: f64,
        worm: Option<(bool, f64)>,
        /// Crossed helical gears: helix angles of a and b (radians, from each axis).
        helix: Option<(f64, f64)>,
    },
    /// Rack and pinion: pressure angle, pinion pitch radius and teeth.
    Rack { pa: f64, r: f64, z: f64 },
    /// Lead screw: mean thread radius, normal flank angle, lead angle.
    Screw {
        r_m: f64,
        alpha_n: f64,
        lead_angle: f64,
    },
    /// Cam and translating follower: roller radius (0 knife), flat face, cam axis, follower
    /// direction and cam centre (modelled pose), roller-centre reach at q = 0, and the joint of
    /// a roller that turns on its own pin.
    Cam {
        roller: f64,
        flat: bool,
        n: Vec3,
        d: Vec3,
        centre: Vec3,
        r0: f64,
        rolls: Option<usize>,
    },
    /// Belts, `couple`, Geneva, one-way, click and cycloid couplings: treated as ideal.
    Ideal,
}

#[derive(Debug, Clone)]
pub struct CouplingFriction {
    pub coupling: usize,
    pub kind: MeshKind,
    pub c: Coeffs,
    pub notes: Vec<String>,
    /// Spur and rack meshes: the teeth's mid-plane, as a coordinate along the driving gear's
    /// axis (modelled pose), where the contact force acts.
    pub plane: Option<f64>,
    /// A rack_pair whose rack does not reach the pinion: a cord or tape wound on a drum, pulling
    /// the part along its slide (no tooth sliding, no separating force).
    pub cord: bool,
}

#[derive(Debug, Clone)]
pub struct SlotFriction {
    pub slot: usize,
    pub c: Coeffs,
}

/// Friction resolved against a mechanism.
#[derive(Debug, Clone)]
pub struct Friction {
    pub decl: FrictionDecl,
    /// The pair forced by `pair=`.
    pub forced: Option<Coeffs>,
    pub joints: Vec<JointFriction>,
    pub couplings: Vec<CouplingFriction>,
    pub slots: Vec<SlotFriction>,
    /// Where each drive pushes on its part (modelled pose), from `drive(..., at=)`.
    pub drive_points: Vec<Option<Vec3>>,
    /// The pairs in use (before any element's `mu=`).
    pub pairs: Vec<Coeffs>,
    /// Elements given their own `mu=`.
    pub overrides: Vec<(String, f64)>,
    pub notes: Vec<String>,
}

impl Friction {
    /// Whether anything can rub.
    pub fn any(&self) -> bool {
        self.joints
            .iter()
            .any(|j| !matches!(j.geom, JointGeom::None))
            || self
                .couplings
                .iter()
                .any(|c| !matches!(c.kind, MeshKind::Ideal))
            || !self.slots.is_empty()
    }
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

/// Bodies that no joint moves (the ground's parts).
fn ground_bodies(m: &Mechanism) -> Vec<usize> {
    (0..m.bodies.len())
        .filter(|&b| !m.joints.iter().any(|j| j.child == b))
        .collect()
}

fn aabb_dist(bb: &sculta_core::math::Aabb, p: Vec3) -> f64 {
    if !bb.is_valid() {
        return f64::INFINITY;
    }
    let d = |lo: f64, hi: f64, x: f64| (lo - x).max(0.0).max(x - hi);
    let (dx, dy, dz) = (
        d(bb.min.x, bb.max.x, p.x),
        d(bb.min.y, bb.max.y, p.y),
        d(bb.min.z, bb.max.z, p.z),
    );
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// The ground part nearest to `p` (inside it counts as 0).
fn ground_near(m: &Mechanism, p: Vec3) -> Option<usize> {
    ground_bodies(m)
        .into_iter()
        .map(|b| (b, aabb_dist(&m.bodies[b].aabb, p)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(b, _)| b)
}

/// Friction material of a body: bought steel hardware, `mass(material=)`, the part's `mat()`,
/// `gravity(material=)`, else PLA.
fn body_material(m: &Mechanism, decls: &Decls, b: Option<usize>) -> &'static str {
    let Some(b) = b else {
        return decls
            .loads
            .gravity
            .as_ref()
            .and_then(|g| table::material_id(&g.material))
            .unwrap_or("pla");
    };
    let body = &m.bodies[b];
    if let Some(v) = crate::hardware::vitamin_of(&body.mesh) {
        let v = v.to_ascii_lowercase();
        if v.contains("bearing")
            || v.contains("shaft")
            || v.contains("steel")
            || v.contains("motor")
        {
            return "steel";
        }
    }
    let by_mass = decls
        .loads
        .masses
        .iter()
        .rev()
        .find(|md| {
            md.part == body.name || m.joints.iter().any(|j| j.name == md.part && j.child == b)
        })
        .and_then(|md| md.material.as_deref())
        .and_then(table::material_id);
    by_mass
        .or_else(|| {
            body.mesh
                .materials
                .iter()
                .find_map(|mt| table::material_id(&mt.name))
        })
        .or_else(|| {
            decls
                .loads
                .gravity
                .as_ref()
                .and_then(|g| table::material_id(&g.material))
        })
        .unwrap_or("pla")
}

/// Generalised winding number of a closed mesh about `p` (about 1 inside, 0 outside).
fn winding(mesh: &PolyMesh, p: Vec3) -> f64 {
    let mut w = 0.0;
    for fi in 0..mesh.faces.len() {
        for [a, b, c] in mesh.triangulate_face(fi) {
            let (a, b, c) = (
                sub(mesh.verts[a], p),
                sub(mesh.verts[b], p),
                sub(mesh.verts[c], p),
            );
            let (la, lb, lc) = (a.len(), b.len(), c.len());
            let num = a.dot(b.cross(c));
            let den = la * lb * lc + a.dot(b) * lc + a.dot(c) * lb + b.dot(c) * la;
            w += 2.0 * num.atan2(den);
        }
    }
    w / (4.0 * std::f64::consts::PI)
}

/// A bore: the innermost ring of vertices about the axis (`at`, `n`) within the axial window,
/// with nothing on the axis inside it. Returns (radius, axial span of the ring).
fn bore(
    mesh: &PolyMesh,
    at: Vec3,
    n: Vec3,
    window: Option<(f64, f64)>,
    l: f64,
) -> Option<(f64, (f64, f64))> {
    let u = perpendicular(n);
    let v = n.cross(u);
    let pts: Vec<(f64, f64, f64)> = mesh
        .verts
        .iter()
        .filter_map(|p| {
            let d = sub(*p, at);
            let a = d.dot(n);
            if let Some((lo, hi)) = window {
                if a < lo || a > hi {
                    return None;
                }
            }
            let (x, y) = (d.dot(u), d.dot(v));
            Some((a, x.hypot(y), y.atan2(x)))
        })
        .collect();
    if pts.len() < 8 {
        return None;
    }
    let rmin = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    if rmin < 1e-4 * l {
        return None;
    }
    let band: Vec<&(f64, f64, f64)> = pts
        .iter()
        .filter(|p| p.1 <= rmin * 1.03 + 1e-9 * l)
        .collect();
    if band.len() < 8 {
        return None;
    }
    let mut az: Vec<f64> = band.iter().map(|p| p.2).collect();
    az.sort_by(f64::total_cmp);
    let mut gap = az[0] + 2.0 * std::f64::consts::PI - az[az.len() - 1];
    for w in az.windows(2) {
        gap = gap.max(w[1] - w[0]);
    }
    if gap > 100f64.to_radians() {
        return None;
    }
    let lo = band.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let hi = band.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    // Empty on the axis: a hole, not the root circle of a solid gear.
    let mid = add(at, mul(n, 0.5 * (lo + hi)));
    if winding(mesh, mid).abs() > 0.5 {
        return None;
    }
    Some((rmin, (lo, hi)))
}

/// Span along `n` (from `at`) of a mesh's vertices within radius `rad` of the axis.
fn span_near(mesh: &PolyMesh, at: Vec3, n: Vec3, rad: f64) -> Option<(f64, f64)> {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for p in &mesh.verts {
        let d = sub(*p, at);
        let a = d.dot(n);
        if sub(d, mul(n, a)).len() <= rad {
            lo = lo.min(a);
            hi = hi.max(a);
        }
    }
    (hi >= lo).then_some((lo, hi))
}

fn span_along(mesh: &PolyMesh, at: Vec3, n: Vec3) -> (f64, f64) {
    mesh.verts
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            let a = sub(*p, at).dot(n);
            (lo.min(a), hi.max(a))
        })
}

fn overlap(a: (f64, f64), b: (f64, f64)) -> Option<(f64, f64)> {
    let lo = a.0.max(b.0);
    let hi = a.1.min(b.1);
    (hi > lo).then_some((lo, hi))
}

/// Pin geometry of a revolute or cylindrical joint: (radius, bearing length, centre, found).
fn pin_geom(m: &Mechanism, ji: usize, given: Option<f64>) -> (f64, f64, Vec3, bool) {
    let j = &m.joints[ji];
    let n = j.axis.normalized();
    let mm = m.unit_mm;
    let l = m.length_scale;
    let child = &m.bodies[j.child].mesh;
    let others: Vec<usize> = match j.parent {
        Some(p) => vec![p],
        None => ground_bodies(m),
    };
    let child_span = span_along(child, j.at, n);
    // The child's bore on a pin, else a bore in the other part that the child turns in.
    let mut found = bore(child, j.at, n, None, l).map(|(r, s)| (r, s, true));
    if found.is_none() {
        for &o in &others {
            let win = (child_span.0 - 1e-6 * l, child_span.1 + 1e-6 * l);
            if let Some((r, s)) = bore(&m.bodies[o].mesh, j.at, n, Some(win), l) {
                if found.is_none_or(|f: (f64, (f64, f64), bool)| r < f.0) {
                    found = Some((r, s, false));
                }
            }
        }
    }
    let default_r = DEFAULT_PIN_MM / mm;
    let r = given.or(found.map(|f| f.0)).unwrap_or(default_r);
    // Bearing length: where the bore meets material of the other part near the axis.
    let near = 2.0 * r + 1.0 / mm;
    let other_span = others
        .iter()
        .filter_map(|&o| span_near(&m.bodies[o].mesh, j.at, n, near))
        .fold(None, |acc: Option<(f64, f64)>, s| {
            Some(acc.map_or(s, |a| (a.0.min(s.0), a.1.max(s.1))))
        });
    let own = match found {
        Some((_, s, true)) => s,
        Some((_, s, false)) => overlap(s, child_span).unwrap_or(s),
        None => span_near(child, j.at, n, near).unwrap_or(child_span),
    };
    let span = other_span.and_then(|o| overlap(own, o)).unwrap_or(own);
    let len = (span.1 - span.0).max(r).max(1.0 / mm);
    let centre = add(j.at, mul(n, 0.5 * (span.0 + span.1)));
    (r, len, centre, found.is_some() || given.is_some())
}

/// Guide geometry of a slider: spans along the axis, cross-section centre, width.
fn slide_geom(m: &Mechanism, ji: usize, notes: &mut Vec<String>) -> JointGeom {
    let j = &m.joints[ji];
    let a = j.axis.normalized();
    // Guide faces: square to the model axis least along the slide (flat-faced guides are
    // modelled square to the axes), else any.
    let u = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ]
    .into_iter()
    .min_by(|x, y| x.dot(a).abs().total_cmp(&y.dot(a).abs()))
    .map(|e| sub(e, mul(a, e.dot(a))))
    .filter(|e| e.len() > 1e-6)
    .map(|e| e.normalized())
    .unwrap_or_else(|| perpendicular(a));
    let v = a.cross(u);
    let boxed = |mesh: &PolyMesh| {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in &mesh.verts {
            let d = sub(*p, j.at);
            for (k, e) in [a, u, v].iter().enumerate() {
                let x = d.dot(*e);
                lo[k] = lo[k].min(x);
                hi[k] = hi[k].max(x);
            }
        }
        (lo, hi)
    };
    let (clo, chi) = boxed(&m.bodies[j.child].mesh);
    let parent = j
        .parent
        .or_else(|| ground_near(m, m.bodies[j.child].aabb.center()));
    let (plo, phi) = match parent {
        Some(p) => boxed(&m.bodies[p].mesh),
        None => (clo, chi),
    };
    let mut cen = [0.0; 3];
    let mut ext = [0.0; 3];
    for k in 1..3 {
        let (lo, hi) = match overlap((clo[k], chi[k]), (plo[k], phi[k])) {
            Some(o) => o,
            None => (clo[k], chi[k]),
        };
        cen[k] = 0.5 * (lo + hi);
        ext[k] = hi - lo;
    }
    let w = ext[1].max(ext[2]).max(1.0 / m.unit_mm);
    let centre = add(j.at, add(mul(u, cen[1]), mul(v, cen[2])));
    // No guide alongside the slider at rest: take the slider's own length as the guide.
    let guide = if overlap((clo[0], chi[0]), (plo[0], phi[0])).is_some() {
        (plo[0], phi[0])
    } else {
        notes.push(format!(
            "no guide found alongside slider {}: took its own length ({} mm) as the guide length",
            j.name,
            fmt((chi[0] - clo[0]) * m.unit_mm)
        ));
        (f64::NEG_INFINITY, f64::INFINITY)
    };
    JointGeom::Slide {
        parent: guide,
        child: (clo[0], chi[0]),
        centre,
        w,
        face: u,
    }
}

/// A bought motor whose body the joint's axis runs through (its shaft turns in the motor's
/// bearings): the motor's label.
fn motor_on_axis(m: &Mechanism, ji: usize) -> Option<String> {
    let j = &m.joints[ji];
    let a = j.axis.normalized();
    m.bodies.iter().enumerate().find_map(|(bi, b)| {
        if bi == j.child {
            return None;
        }
        let v = crate::hardware::vitamin_of(&b.mesh)?;
        let lv = v.to_ascii_lowercase();
        if !(lv.contains("motor") || lv.contains("stepper") || lv.contains("servo")) {
            return None;
        }
        let bb = &b.aabb;
        let t = sub(bb.center(), j.at).dot(a);
        let p = add(j.at, mul(a, t));
        let e = 1e-3 * m.length_scale;
        let inside = |x: f64, lo: f64, hi: f64| x >= lo - e && x <= hi + e;
        (inside(p.x, bb.min.x, bb.max.x)
            && inside(p.y, bb.min.y, bb.max.y)
            && inside(p.z, bb.min.z, bb.max.z))
        .then_some(v)
    })
}

/// Ball radius: the innermost sphere of vertices about `at` on either part.
fn ball_radius(m: &Mechanism, ji: usize) -> Option<f64> {
    let j = &m.joints[ji];
    let l = m.length_scale;
    let mut best: Option<f64> = None;
    for b in std::iter::once(j.child).chain(j.parent) {
        let ds: Vec<f64> = m.bodies[b]
            .mesh
            .verts
            .iter()
            .map(|p| sub(*p, j.at).len())
            .collect();
        let dmin = ds.iter().copied().fold(f64::INFINITY, f64::min);
        if dmin < 1e-4 * l {
            continue;
        }
        let k = ds.iter().filter(|&&d| d <= dmin * 1.03).count();
        if k >= 12 && best.is_none_or(|x| dmin < x) {
            best = Some(dmin);
        }
    }
    best
}

fn find_override<'a>(
    list: &'a [super::ElementOverride],
    name: &str,
) -> Option<&'a super::ElementOverride> {
    list.iter().rev().find(|o| o.name == name)
}

/// Apply `friction(mu=, static=)` and an element's `mu=` to a pair's coefficients.
fn adjust(c: Coeffs, d: &FrictionDecl, mu: Option<f64>) -> Coeffs {
    let mut c = match (d.mu, d.mu_static) {
        (Some(k), st) => c.with_mu(k, st),
        (None, Some(st)) => Coeffs {
            mu_s: st,
            given: true,
            ..c
        },
        (None, None) => c,
    };
    if let Some(k) = mu {
        c = c.with_mu(k, None);
    }
    c
}

/// The joint that turns body `b` (looking through fixed attachments), if any.
fn spin_joint_of(m: &Mechanism, b: usize) -> Option<usize> {
    let mut cur = b;
    for _ in 0..=m.joints.len() {
        if let Some(ji) = m
            .joints
            .iter()
            .position(|j| j.child == cur && j.kind.is_angular())
        {
            return Some(ji);
        }
        cur = m.joints.iter().find_map(|j| match j.kind {
            JointKind::Fixed if j.child == cur => j.parent,
            _ => None,
        })?;
    }
    None
}

/// Resolve `friction(...)` and the per-element overrides against a resolved mechanism.
pub fn attach(m: &mut Mechanism, decls: &Decls) -> Result<(), String> {
    let fd: &FrictionDecls = &decls.friction;
    let Some(d) = fd.global.clone() else {
        if !fd.joints.is_empty() || !fd.couplings.is_empty() || !fd.slots.is_empty() {
            m.warnings.push(
                "mu= / pin= are given but friction() is not declared: no friction is computed"
                    .into(),
            );
        }
        return Ok(());
    };
    let mm = m.unit_mm;
    let forced = d
        .pair
        .as_deref()
        .map(|p| table::pair_named(p, d.lubricated))
        .transpose()
        .map_err(|e| format!("line {}: friction: {e}", d.line))?;
    let pair = |a: Option<usize>, b: Option<usize>| -> Coeffs {
        forced.clone().unwrap_or_else(|| {
            table::pair_of(
                body_material(m, decls, a),
                body_material(m, decls, b),
                d.lubricated,
            )
        })
    };
    let mut notes = Vec::new();
    for o in &fd.joints {
        if !m.joints.iter().any(|j| j.name == o.name) {
            notes.push(format!("mu=/pin= on '{}': no such joint", o.name));
        }
    }
    let runs = crate::hardware::joint_runs(m);

    // Joints.
    let mut used: Vec<(Coeffs, String, Option<f64>)> = Vec::new();
    let mut joints = Vec::new();
    for (ji, j) in m.joints.iter().enumerate() {
        let ov = find_override(&fd.joints, &j.name);
        let given = ov.and_then(|o| o.pin);
        let other = j.parent.or_else(|| ground_near(m, j.at));
        let base = adjust(pair(Some(j.child), other), &d, None);
        let mut c = adjust(base.clone(), &d, ov.and_then(|o| o.mu));
        let mut jn = Vec::new();
        let mut bearing = None;
        let geom = match &j.kind {
            JointKind::Fixed | JointKind::Flexure(_) | JointKind::BladeSlide(_) => JointGeom::None,
            JointKind::Revolute | JointKind::Cylindrical => {
                let (mut r, len, centre, found) = pin_geom(m, ji, given);
                let motor = motor_on_axis(m, ji).filter(|_| ov.and_then(|o| o.mu).is_none());
                match runs.get(ji).copied().flatten() {
                    // A motor's shaft turns in the motor's own ball bearings.
                    _ if motor.is_some() => {
                        let label = motor.unwrap_or_default();
                        c = table::rolling(&label, false);
                        bearing = Some(format!("{label} bearing"));
                    }
                    Some(crate::hardware::Runs::Bearing {
                        label,
                        linear: false,
                        bore_mm,
                    }) if ov.and_then(|o| o.mu).is_none() => {
                        c = table::rolling(label, false);
                        r = 0.5 * bore_mm / mm;
                        bearing = Some(format!("{label} bearing"));
                    }
                    Some(crate::hardware::Runs::Bushing { bore_mm })
                        if given.is_none() && bore_mm > 0.0 =>
                    {
                        r = 0.5 * bore_mm / mm;
                    }
                    _ => {
                        if !found {
                            jn.push(format!(
                                "no bore or pin found at {}: assumed a {} mm pin; give pin= (radius)",
                                j.name,
                                fmt(2.0 * DEFAULT_PIN_MM)
                            ));
                        }
                    }
                }
                // Thrust on an annular face from the pin out to twice its radius [J], or the
                // bearing's bore.
                let thrust = if bearing.is_some() {
                    r
                } else {
                    table::thrust_radius(r, 2.0 * r)
                };
                JointGeom::Pin {
                    r,
                    len,
                    thrust,
                    centre,
                }
            }
            JointKind::Slider => {
                if let Some(crate::hardware::Runs::Bearing {
                    label,
                    linear: true,
                    ..
                }) = runs.get(ji).copied().flatten()
                {
                    if ov.and_then(|o| o.mu).is_none() {
                        c = table::rolling(label, true);
                        bearing = Some(format!("{label} bearing"));
                    }
                }
                slide_geom(m, ji, &mut jn)
            }
            JointKind::Ball => {
                let r = given.or_else(|| ball_radius(m, ji)).unwrap_or_else(|| {
                    jn.push(format!(
                        "no ball found at {}: assumed a {} mm ball; give pin= (ball radius)",
                        j.name,
                        fmt(2.0 * DEFAULT_BALL_MM)
                    ));
                    DEFAULT_BALL_MM / mm
                });
                JointGeom::Ball { r, centre: j.at }
            }
            JointKind::Universal { .. } => {
                let r = given.unwrap_or_else(|| {
                    jn.push(format!(
                        "{}: cross pins assumed {} mm; give pin= (radius)",
                        j.name,
                        fmt(2.0 * DEFAULT_PIN_MM)
                    ));
                    DEFAULT_PIN_MM / mm
                });
                JointGeom::Cross { r, centre: j.at }
            }
        };
        let drag = if matches!(j.kind, JointKind::Revolute) && bearing.is_none() {
            d.drag
        } else {
            0.0
        };
        if !matches!(geom, JointGeom::None) {
            if bearing.is_some() {
                used.push((c.clone(), j.name.clone(), None));
            } else {
                used.push((base, j.name.clone(), ov.and_then(|o| o.mu)));
            }
        }
        joints.push(JointFriction {
            joint: ji,
            geom,
            c,
            bearing,
            drag,
            notes: jn,
        });
    }

    // Couplings.
    let mut couplings = Vec::new();
    for (ci, cp) in m.couplings.iter().enumerate() {
        let ov = find_override(&fd.couplings, &cp.name);
        let base = adjust(pair(Some(cp.a_body), Some(cp.b_body)), &d, None);
        let c = adjust(base.clone(), &d, ov.and_then(|o| o.mu));
        let mut cn = Vec::new();
        let kind = coupling_kind(m, ci, &mut cn);
        let plane = mesh_plane(m, ci, &kind);
        let cord = rack_is_cord(m, ci, &kind, plane);
        if !matches!(kind, MeshKind::Ideal) && !cord {
            used.push((base, cp.name.clone(), ov.and_then(|o| o.mu)));
        }
        if cord {
            cn.push(format!(
                "{}: the rack does not reach the pinion, so it is taken as a cord or tape on a drum (no tooth friction)",
                cp.name
            ));
        }
        couplings.push(CouplingFriction {
            coupling: ci,
            kind,
            c,
            notes: cn,
            plane,
            cord,
        });
    }
    for o in &fd.couplings {
        if !m.couplings.iter().any(|c| c.name == o.name) {
            notes.push(format!("mu= on '{}': no such coupling", o.name));
        }
    }

    // Slots.
    let mut slots = Vec::new();
    for (si, s) in m.extras.slots.iter().enumerate() {
        let ov = find_override(&fd.slots, &s.name);
        let base = adjust(pair(Some(s.pin), Some(s.slotted)), &d, None);
        let c = adjust(base.clone(), &d, ov.and_then(|o| o.mu));
        used.push((base, s.name.clone(), ov.and_then(|o| o.mu)));
        slots.push(SlotFriction { slot: si, c });
    }

    // Drive points.
    let mut drive_points = vec![None; m.drives.len()];
    for (name, p) in &fd.drive_points {
        match m.joint_for(name) {
            Some(ji) => {
                if let Some(k) = m.drives.iter().position(|dr| dr.joint == ji) {
                    drive_points[k] = Some(*p);
                }
            }
            None => notes.push(format!("drive at=: no joint '{name}'")),
        }
    }

    let mut pairs: Vec<Coeffs> = Vec::new();
    let mut overrides = Vec::new();
    for (c, name, mu) in used {
        match mu {
            Some(mu) => overrides.push((name, mu)),
            None => {
                if !pairs.contains(&c) {
                    pairs.push(c);
                }
            }
        }
    }
    m.friction = Some(Friction {
        decl: d,
        forced,
        joints,
        couplings,
        slots,
        drive_points,
        pairs,
        overrides,
        notes,
    });
    Ok(())
}

/// Friction model of coupling `ci`.
/// Mid-plane of the meshing teeth along the first member's axis: the overlap of both gears'
/// tooth spans (spur), or the pinion's (rack).
fn mesh_plane(m: &Mechanism, ci: usize, kind: &MeshKind) -> Option<f64> {
    let cp = &m.couplings[ci];
    let span = |b: usize, axis: Vec3, z: Option<usize>| {
        crate::gears::gear_tags(&m.bodies[b].mesh, axis)
            .into_iter()
            .find(|t| z.is_none_or(|z| t.0.z == z))
            .map(|t| t.1)
    };
    match (kind, &cp.model) {
        (MeshKind::Spur { .. }, CouplingModel::Rolling { n, .. }) => {
            let n = n.normalized();
            let (ga, gb) = cp.gears?;
            let a = span(cp.a_body, n, Some(ga.z))?;
            match span(cp.b_body, n, Some(gb.z)).and_then(|b| overlap(a, b)) {
                Some((lo, hi)) => Some(0.5 * (lo + hi)),
                None => Some(0.5 * (a.0 + a.1)),
            }
        }
        (MeshKind::Rack { z, .. }, CouplingModel::Linear { va, .. }) => {
            let axis = m.joints[m.var_joint[*va]].axis.normalized();
            let a = span(cp.a_body, axis, Some(z.round() as usize))
                .or_else(|| span(cp.a_body, axis, None))?;
            Some(0.5 * (a.0 + a.1))
        }
        _ => None,
    }
}

/// A rack_pair whose "rack" lies clear of the pinion's pitch point (a cord tied to a part).
fn rack_is_cord(m: &Mechanism, ci: usize, kind: &MeshKind, plane: Option<f64>) -> bool {
    let cp = &m.couplings[ci];
    let (MeshKind::Rack { r, .. }, CouplingModel::Linear { va, vb, .. }) = (kind, &cp.model) else {
        return false;
    };
    let (jp, js) = (&m.joints[m.var_joint[*va]], &m.joints[m.var_joint[*vb]]);
    let (e, sd) = (jp.axis.normalized(), js.axis.normalized());
    let bb = &m.bodies[cp.b_body].aabb;
    // The pinion's pitch point, in the teeth's mid-plane.
    let at = match plane {
        Some(z) => add(jp.at, mul(e, z - jp.at.dot(e))),
        None => jp.at,
    };
    let to = sub(bb.center(), at);
    let u = sub(sub(to, mul(e, to.dot(e))), mul(sd, to.dot(sd)));
    if u.len() < 1e-9 {
        return false;
    }
    let p = add(at, mul(u.normalized(), *r));
    let out = |x: f64, lo: f64, hi: f64| (lo - x).max(x - hi).max(0.0);
    let d = Vec3::new(
        out(p.x, bb.min.x, bb.max.x),
        out(p.y, bb.min.y, bb.max.y),
        out(p.z, bb.min.z, bb.max.z),
    )
    .len();
    d > (0.5 * r).max(2.0 / m.unit_mm)
}

fn coupling_kind(m: &Mechanism, ci: usize, notes: &mut Vec<String>) -> MeshKind {
    use crate::bevel::{find_tag, parse_bevel_tag, parse_screw_form, parse_worm_tag};
    let cp = &m.couplings[ci];
    let mm = m.unit_mm;
    let (ma, mb) = (&m.bodies[cp.a_body].mesh, &m.bodies[cp.b_body].mesh);
    match (&cp.kind, &cp.model) {
        (CouplingKind::Gear { .. }, CouplingModel::Rolling { n, s, .. }) => {
            let (ga, gb) = match &cp.gears {
                Some(g) => *g,
                None => return MeshKind::Ideal,
            };
            let ex = crate::drives::shift::extra_of(ma, &ga);
            let helix = ex.helix_deg.to_radians();
            // Gear tags carry the transverse module and pressure angle.
            let pa = ga.pa_deg.to_radians();
            let _ = n;
            MeshKind::Spur {
                pa,
                helix,
                internal: *s < 0.0,
                z: (ga.z as f64, gb.z as f64),
            }
        }
        (CouplingKind::Gear { z }, CouplingModel::Crossed { ka, kb, ea, eb, .. }) => {
            let (wa, wb) = (find_tag(ma, parse_worm_tag), find_tag(mb, parse_worm_tag));
            let (ba, bb) = (find_tag(ma, parse_bevel_tag), find_tag(mb, parse_bevel_tag));
            if wa.is_some() || wb.is_some() {
                let a_is_worm = wa.is_some();
                let w = wa.or(wb).expect("worm tag");
                let gamma = crate::bevel::lead_angle(w.m, w.starts, w.d);
                let (rw, rg) = (0.5 * w.d, if a_is_worm { kb.abs() } else { ka.abs() });
                let alpha_n = table::normal_angle(w.pa_deg.to_radians(), gamma);
                let (ra, rb) = if a_is_worm { (rw, rg) } else { (rg, rw) };
                return MeshKind::Skew {
                    ra,
                    rb,
                    alpha_n,
                    worm: Some((a_is_worm, gamma)),
                    helix: None,
                };
            }
            if let (Some(x), Some(y)) = (ba, bb) {
                return MeshKind::Bevel {
                    pa: x.pa_deg.to_radians(),
                    delta: (x.delta_deg.to_radians(), y.delta_deg.to_radians()),
                    z: (x.z as f64, y.z as f64),
                };
            }
            // Crossed helical gears (both helical), else a worm pair given by z=.
            let ta = crate::gears::gear_tags(ma, *ea).first().map(|t| t.0);
            let tb = crate::gears::gear_tags(mb, *eb).first().map(|t| t.0);
            if let (Some(x), Some(y)) = (ta, tb) {
                let hx = crate::drives::shift::extra_of(ma, &x).helix_deg;
                let hy = crate::drives::shift::extra_of(mb, &y).helix_deg;
                let (_, pan) = crate::drives::helical::normal(x.m, x.pa_deg, hx);
                return MeshKind::Skew {
                    ra: 0.5 * x.m * x.z as f64,
                    rb: 0.5 * y.m * y.z as f64,
                    alpha_n: pan.to_radians(),
                    worm: None,
                    helix: Some((hx.abs().to_radians(), hy.abs().to_radians())),
                };
            }
            if z.is_some() {
                notes.push(
                    "worm or bevel pair without tagged parts: its friction is not modelled".into(),
                );
            }
            MeshKind::Ideal
        }
        (CouplingKind::Rack { .. }, CouplingModel::Linear { ratio, va, .. }) => {
            let jp = m.var_joint[*va];
            let axis = m.joints[jp].axis;
            let tag = crate::gears::gear_tags(ma, axis).first().map(|t| t.0);
            let r = ratio.abs();
            let (pa, z) = match tag {
                Some(g) => (g.pa_deg.to_radians(), g.z as f64),
                None => (20f64.to_radians(), (2.0 * r / (1.0 / mm)).max(8.0)),
            };
            MeshKind::Rack { pa, r, z }
        }
        (CouplingKind::Screw { .. }, CouplingModel::Linear { ratio, .. }) => {
            let lead = ratio.abs() * 2.0 * std::f64::consts::PI;
            let (r_m, flank) = match find_tag(ma, parse_screw_form) {
                Some((r, f)) => (r, f.to_radians()),
                None => {
                    notes.push(format!(
                        "thread size unknown (not a screw_rod): friction assumes a {} mm mean diameter with {}° flanks",
                        fmt(2.0 * DEFAULT_SCREW_RM_MM),
                        fmt(DEFAULT_FLANK_DEG)
                    ));
                    (DEFAULT_SCREW_RM_MM / mm, DEFAULT_FLANK_DEG.to_radians())
                }
            };
            let lead_angle = (lead / (2.0 * std::f64::consts::PI * r_m)).atan();
            MeshKind::Screw {
                r_m,
                alpha_n: table::normal_angle(flank, lead_angle),
                lead_angle,
            }
        }
        (CouplingKind::Cam { roller, flat, dir }, CouplingModel::Table { va, vb, .. }) => {
            let jc = &m.joints[m.var_joint[*va]];
            let jf = m.var_joint[*vb];
            let n = jc.axis.normalized();
            let d0 = dir.unwrap_or_else(|| sub(m.bodies[cp.b_body].aabb.center(), jc.at));
            let dd = sub(d0, mul(n, d0.dot(n)));
            if dd.len() < 1e-12 {
                return MeshKind::Ideal;
            }
            let dd = dd.normalized();
            let r0 = crate::cams::follower_reach(&ma.verts, jc.at, n, dd, 0.0, *roller, *flat)
                .unwrap_or(0.0);
            // A roller that turns on its own pin on the follower rolls instead of sliding.
            let tip = add(jc.at, mul(dd, r0));
            let rolls = m.joints.iter().position(|j| {
                j.parent == Some(m.joints[jf].child)
                    && j.kind.is_angular()
                    && j.axis.normalized().cross(n).len() < 1e-3
                    && sub(j.at, tip).len() <= roller.max(1e-9) * 1.5
            });
            MeshKind::Cam {
                roller: *roller,
                flat: *flat,
                n,
                d: dd,
                centre: jc.at,
                r0,
                rolls,
            }
        }
        (CouplingKind::Belt { .. }, _) => {
            notes.push(format!(
                "belt {}: belt losses and slip are not modelled (taken as lossless)",
                cp.name
            ));
            MeshKind::Ideal
        }
        (CouplingKind::Geneva | CouplingKind::OneWay { .. }, _) => {
            notes.push(format!(
                "{}: sliding in this coupling is not modelled (taken as lossless)",
                cp.name
            ));
            MeshKind::Ideal
        }
        _ => MeshKind::Ideal,
    }
}

/// The spin joint of body `b`, for the statics.
pub(crate) fn spin_of(m: &Mechanism, b: usize) -> Option<usize> {
    spin_joint_of(m, b)
}
