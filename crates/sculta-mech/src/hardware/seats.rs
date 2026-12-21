//! Bearing seats and plain bushings, and the checks run on them once the scene is finished.
//!
//! `bearing_seat` returns a cutter: the pocket the bearing presses into (with crush ribs or a
//! plain press or slip allowance), a 45° lead-in chamfer at the mouth and, below the pocket, a
//! through hole whose rim is the shoulder the outer ring sits on. `on="shaft"` returns a spigot
//! instead, for a bearing whose inner ring turns with a printed part. `bushing` returns the bore
//! cutter of a plain bearing. Every face of a cutter is tagged, so after `cut(...)` the pocket can
//! be found again in the final part and its wall measured.

use super::tables::{self, Bearing};
use super::util::{chamfered_hole, hole_outline, scaled, tag_by_normal};
use crate::mechanism::Mechanism;
use crate::rigid::{add, mul, sub};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_extrude_2d, make_loft_ext, make_revolve};
use sculta_core::PolyMesh;
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Tag prefix: `mech:seat:{kind}:{fit}:{ribs}:{bore mm}:{gap mm}`.
pub const TAG_SEAT: &str = "mech:seat:";
/// Face roles: pocket wall, ledge (shoulder face), shoulder hole, crush rib, chamfer.
const ROLE_WALL: &str = "mech:seatrole:w";
const ROLE_LEDGE: &str = "mech:seatrole:f";
const ROLE_HOLE: &str = "mech:seatrole:h";
const ROLE_RIB: &str = "mech:seatrole:r";
const ROLE_CHAMFER: &str = "mech:seatrole:c";

/// Smallest wall around a pocket or bore.
pub const MIN_WALL_MM: f64 = 2.0;

/// Printed-fit defaults (diametral, mm): a plain press-fit pocket is 0.1 over the bearing (FDM
/// holes print about 0.1-0.2 undersize, so this nets a light press); a slip fit, and the pocket
/// behind crush ribs, are 0.3 over (the print clearance); ribs reach 0.2 inside the bearing OD.
pub const PRESS_ALLOWANCE: f64 = 0.1;
pub const SLIP_ALLOWANCE: f64 = 0.3;
pub const RIB_CRUSH: f64 = 0.2;

#[derive(Debug, Clone)]
pub struct SeatSpec {
    pub bearing: &'static Bearing,
    pub press: bool,
    pub ribs: usize,
    /// Diametral oversize of the pocket over the bearing OD (model units).
    pub allowance: f64,
    /// Diametral interference of the crush ribs (model units).
    pub crush: f64,
    pub depth: f64,
    /// Length of the shoulder hole below the pocket; 0 for a blind pocket.
    pub through: f64,
    /// Shoulder diameter: the hole below the pocket (housing) or the collar (shaft).
    pub shoulder: f64,
    pub on_shaft: bool,
    pub teardrop: Option<(f64, f64)>,
    /// Model units per millimetre.
    pub s: f64,
}

/// Default shoulder diameter (mm) and the allowed range, so that the shoulder bears only on the
/// ring fitted to the part: a housing shoulder clears the inner ring land (d1) by the print
/// clearance and reaches in to the largest housing abutment; a shaft collar reaches the smallest
/// shaft abutment and clears the outer ring side (stays inside d1).
pub fn shoulder_range(b: &Bearing, on_shaft: bool) -> (f64, f64) {
    if on_shaft {
        (b.da_min, b.d1 - 0.6)
    } else {
        (b.d1 + 0.6, b.da_max_housing)
    }
}

pub fn seat_tag(kind: &str, fit: &str, ribs: usize, bore_mm: f64, gap_mm: f64) -> String {
    format!("{TAG_SEAT}{kind}:{fit}:{ribs}:{bore_mm}:{gap_mm}")
}

/// The cutter (housing) or spigot (shaft) for a bearing.
pub fn bearing_seat(p: &SeatSpec, op_id: u32) -> Result<PolyMesh, String> {
    let b = p.bearing;
    let s = p.s;
    let fit = if p.press { "press" } else { "slip" };
    let mut mesh = if p.on_shaft {
        spigot(p, op_id)?
    } else {
        pocket(p, op_id)?
    };
    let kind = if p.on_shaft {
        format!("{}-shaft", b.id)
    } else {
        b.id.to_string()
    };
    mesh.tag_all_faces(&seat_tag(&kind, fit, p.ribs, b.d, 0.0));
    let _ = s;
    Ok(mesh)
}

fn pocket(p: &SeatSpec, op_id: u32) -> Result<PolyMesh, String> {
    let b = p.bearing;
    let s = p.s;
    let n = 72;
    let rp = 0.5 * (b.od * s + p.allowance);
    let c = 0.5 * s;
    let lip = 1.0 * s;
    if p.depth <= c + 0.5 * s {
        return Err(format!("depth must be over 1 mm (got {:.3})", p.depth / s));
    }
    let base = hole_outline(rp, p.teardrop, n);
    // Pocket with its mouth chamfer as one loft: wall from -depth to -c, then 45° out past z = 0.
    let secs = vec![
        (-p.depth, base.clone()),
        (-c, base.clone()),
        (lip, scaled(&base, (rp + c + lip) / rp)),
    ];
    let mut cut = make_loft_ext(&secs, 0, 0.0, false, op_id)?;
    for fi in 0..cut.faces.len() {
        let nrm = cut.face_normal(fi);
        let centre_z = {
            let f = &cut.faces[fi];
            f.verts.iter().map(|&v| cut.verts[v].z).sum::<f64>() / f.verts.len() as f64
        };
        let role = if nrm.z.abs() > 0.95 && centre_z < -0.5 * p.depth {
            ROLE_LEDGE
        } else if nrm.z.abs() < 0.05 {
            ROLE_WALL
        } else {
            ROLE_CHAMFER
        };
        cut.faces[fi].add_tag(role);
    }
    if p.ribs > 0 {
        // Each rib is what a bar of radius rr leaves when it is taken out of the pocket: a ridge
        // about 1.1 mm wide reaching `crush` inside the bearing OD.
        let rr = 0.75 * s;
        let r_rib = 0.5 * (b.od * s - p.crush);
        if r_rib + 2.0 * rr <= rp + 0.1 * s {
            return Err("crush ribs do not reach the pocket wall; lower crush".into());
        }
        let off = match p.teardrop {
            Some((x, y)) => y.atan2(x) + PI / p.ribs as f64,
            None => 0.5 * PI,
        };
        for k in 0..p.ribs {
            let a = off + 2.0 * PI * k as f64 / p.ribs as f64;
            let cr = r_rib + rr;
            let circ: Vec<(f64, f64)> = hole_outline(rr, None, 24)
                .into_iter()
                .map(|(x, y)| (x + cr * a.cos(), y + cr * a.sin()))
                .collect();
            let mut bar = make_extrude_2d(&circ, -p.depth - 0.5 * s, -c - 0.3 * s, op_id)?;
            for f in &mut bar.faces {
                f.add_tag(ROLE_RIB);
            }
            cut = boolean_op(&cut, &bar, BoolOp::Difference, None, op_id)?;
        }
    }
    if p.through > 0.0 {
        let rs = 0.5 * p.shoulder;
        let hole = hole_outline(rs, p.teardrop, 48);
        let mut h = make_extrude_2d(&hole, -p.depth - p.through, -p.depth + 0.5 * s, op_id)?;
        for f in &mut h.faces {
            f.add_tag(ROLE_HOLE);
        }
        cut = boolean_op(&cut, &h, BoolOp::Union, None, op_id)?;
    }
    Ok(cut)
}

/// A collar from z = -2 mm to 0 and a pin from 0 to the bearing width, to add to a part.
fn spigot(p: &SeatSpec, op_id: u32) -> Result<PolyMesh, String> {
    let b = p.bearing;
    let s = p.s;
    let rp = 0.5 * (b.d * s - p.allowance);
    let rc = 0.5 * p.shoulder;
    let h = b.b * s;
    let ch = (0.4 * s).min(0.2 * rp);
    let prof = vec![
        (0.0, -2.0 * s),
        (rc, -2.0 * s),
        (rc, 0.0),
        (rp, 0.0),
        (rp, h - ch),
        (rp - ch, h),
        (0.0, h),
    ];
    let mut pin = make_revolve(&prof, 64, op_id)?;
    if p.ribs > 0 {
        let rr = 0.75 * s;
        let r_out = 0.5 * (b.d * s + p.crush);
        for k in 0..p.ribs {
            let a = 0.5 * PI + 2.0 * PI * k as f64 / p.ribs as f64;
            let cr = r_out - rr;
            let circ: Vec<(f64, f64)> = hole_outline(rr, None, 24)
                .into_iter()
                .map(|(x, y)| (x + cr * a.cos(), y + cr * a.sin()))
                .collect();
            let bar = make_extrude_2d(&circ, 0.3 * s, h - ch - 0.2 * s, op_id)?;
            pin = boolean_op(&pin, &bar, BoolOp::Union, None, op_id)?;
        }
    }
    tag_by_normal(&mut pin, Vec3::Z, ROLE_WALL, ROLE_LEDGE);
    Ok(pin)
}

/// The bore of a plain bearing: Ø(d + 2 gap) along Z, `length` long and centred on z = 0, with
/// `chamfer` lead-ins flaring past both ends.
pub fn bushing(
    d: f64,
    gap: f64,
    length: f64,
    chamfer: f64,
    teardrop: Option<(f64, f64)>,
    mm: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !(d > 0.0 && gap >= 0.0 && length > 2.0 * chamfer) {
        return Err(format!(
            "bushing needs d > 0, gap >= 0 and length > 2 * chamfer (got d {d}, gap {gap}, length {length})"
        ));
    }
    let r = 0.5 * d + gap;
    let out = hole_outline(r, teardrop, 64);
    let lip = 1.0 / mm;
    let mut m = chamfered_hole(
        &out,
        r,
        -0.5 * length,
        0.5 * length,
        chamfer,
        chamfer,
        lip,
        op_id,
    )?;
    tag_by_normal(&mut m, Vec3::Z, ROLE_WALL, ROLE_CHAMFER);
    m.tag_all_faces(&seat_tag("bushing", "plain", 0, d * mm, gap * mm));
    Ok(m)
}

/// Parsed seat tag.
#[derive(Debug, Clone)]
struct SeatMeta {
    kind: String,
    fit: String,
    ribs: usize,
    bore_mm: f64,
    gap_mm: f64,
}

fn parse(tag: &str) -> Option<SeatMeta> {
    let rest = tag.strip_prefix(TAG_SEAT)?;
    let mut it = rest.split(':');
    Some(SeatMeta {
        kind: it.next()?.to_string(),
        fit: it.next()?.to_string(),
        ribs: it.next()?.parse().ok()?,
        bore_mm: it.next()?.parse().ok()?,
        gap_mm: it.next()?.parse().ok()?,
    })
}

/// One pocket or bore found in a finished part.
#[derive(Debug, Clone)]
pub struct FoundSeat {
    pub body: usize,
    kind: String,
    fit: String,
    ribs: usize,
    bore_mm: f64,
    gap_mm: f64,
    pub axis: Vec3,
    pub centre: Vec3,
    /// Span along the axis, measured from `centre`.
    pub span: (f64, f64),
    /// Thinnest wall, model units (None when it could not be measured).
    pub wall: Option<f64>,
}

impl FoundSeat {
    /// The bearing this pocket holds (None for a bushing).
    pub fn bearing(&self) -> Option<&'static Bearing> {
        tables::bearing(&self.kind)
    }
}

/// A stand-in bearing (bought part): a plain ring d x D x B, centred on the origin, axis Z.
pub fn bearing_dummy(b: &Bearing, s: f64, op_id: u32) -> Result<PolyMesh, String> {
    let (ro, ri, h) = (0.5 * b.od * s, 0.5 * b.d * s, 0.5 * b.b * s);
    let prof = vec![(ri, -h), (ro, -h), (ro, h), (ri, h)];
    let mut m = make_revolve(&prof, 64, op_id)?;
    super::util::vitamin(&mut m, &format!("{} bearing", b.label));
    Ok(m)
}

/// Find every tagged pocket and bore in the mechanism's parts and measure its wall.
pub fn find_seats(m: &Mechanism) -> Vec<FoundSeat> {
    let mut out = Vec::new();
    for (bi, body) in m.bodies.iter().enumerate() {
        let mesh = &body.mesh;
        // Faces by seat tag.
        let mut groups: BTreeMap<String, Vec<usize>> = BTreeMap::new();
        for (fi, f) in mesh.faces.iter().enumerate() {
            for t in &f.tags {
                if t.as_str().starts_with(TAG_SEAT) {
                    groups.entry(t.as_str().to_string()).or_default().push(fi);
                }
            }
        }
        for (tag, faces) in groups {
            let Some(meta) = parse(&tag) else { continue };
            if meta.kind.ends_with("-shaft") {
                continue;
            }
            for comp in components(mesh, &faces) {
                if let Some(seat) = measure(mesh, &comp, bi, &meta) {
                    out.push(seat);
                }
            }
        }
    }
    out
}

/// Split faces into groups that share vertices (one pocket each).
fn components(mesh: &PolyMesh, faces: &[usize]) -> Vec<Vec<usize>> {
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    fn find(p: &mut [usize], i: usize) -> usize {
        let mut i = i;
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut owner: BTreeMap<usize, usize> = BTreeMap::new();
    for (k, &fi) in faces.iter().enumerate() {
        for &v in &mesh.faces[fi].verts {
            // Weld by position too: booleans may split a seam into separate vertices.
            let key = v;
            match owner.get(&key) {
                Some(&o) => {
                    let (a, b) = (find(&mut parent, k), find(&mut parent, o));
                    parent[a] = b;
                }
                None => {
                    owner.insert(key, k);
                }
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (k, &fi) in faces.iter().enumerate() {
        let r = find(&mut parent, k);
        groups.entry(r).or_default().push(fi);
    }
    groups.into_values().collect()
}

fn measure(mesh: &PolyMesh, faces: &[usize], body: usize, meta: &SeatMeta) -> Option<FoundSeat> {
    let walls: Vec<usize> = faces
        .iter()
        .copied()
        .filter(|&fi| mesh.faces[fi].has_tag(ROLE_WALL))
        .collect();
    if walls.len() < 3 {
        return None;
    }
    // Axis: square to the wall normals.
    let normals: Vec<Vec3> = walls.iter().map(|&fi| mesh.face_normal(fi)).collect();
    let n1 = normals[0];
    let n2 = normals
        .iter()
        .copied()
        .max_by(|a, b| n1.cross(*a).len().total_cmp(&n1.cross(*b).len()))?;
    let axis = n1.cross(n2);
    if axis.len() < 0.3 {
        return None;
    }
    let axis = axis.normalized();
    let e1 = crate::rigid::perpendicular(axis);
    let e2 = axis.cross(e1);
    let mut pts: Vec<Vec3> = Vec::new();
    for &fi in &walls {
        for &v in &mesh.faces[fi].verts {
            pts.push(mesh.verts[v]);
        }
    }
    // Circle fit (Kasa) in the plane square to the axis: x² + y² + D x + E y + F = 0.
    let mut a = vec![vec![0.0; 3]; 3];
    let mut rhs = vec![0.0; 3];
    for p in &pts {
        let (x, y) = (p.dot(e1), p.dot(e2));
        let row = [x, y, 1.0];
        let b = -(x * x + y * y);
        for i in 0..3 {
            rhs[i] += row[i] * b;
            for k in 0..3 {
                a[i][k] += row[i] * row[k];
            }
        }
    }
    let sol = crate::mechanism::solve_linear(a, rhs)?;
    let (cx, cy) = (-0.5 * sol[0], -0.5 * sol[1]);
    let za = pts
        .iter()
        .map(|p| p.dot(axis))
        .fold(f64::INFINITY, f64::min);
    let zb = pts
        .iter()
        .map(|p| p.dot(axis))
        .fold(f64::NEG_INFINITY, f64::max);
    let centre = add(add(mul(e1, cx), mul(e2, cy)), mul(axis, 0.5 * (za + zb)));
    let half = 0.5 * (zb - za);
    let wall = wall_thickness(mesh, faces, centre, axis, e1, e2, half);
    Some(FoundSeat {
        body,
        kind: meta.kind.clone(),
        fit: meta.fit.clone(),
        ribs: meta.ribs,
        bore_mm: meta.bore_mm,
        gap_mm: meta.gap_mm,
        axis,
        centre,
        span: (-half, half),
        wall,
    })
}

/// Thinnest material outside the pocket, along rays square to the axis at three heights: from
/// the pocket's own surface (the farthest hit on its faces, so teardrops and rib roots count)
/// to the next surface of the part.
fn wall_thickness(
    mesh: &PolyMesh,
    own: &[usize],
    centre: Vec3,
    axis: Vec3,
    e1: Vec3,
    e2: Vec3,
    half: f64,
) -> Option<f64> {
    let own: std::collections::BTreeSet<usize> = own.iter().copied().collect();
    let mut mine: Vec<[Vec3; 3]> = Vec::new();
    let mut other: Vec<[Vec3; 3]> = Vec::new();
    for fi in 0..mesh.faces.len() {
        for t in mesh.triangulate_face(fi) {
            let tri = [mesh.verts[t[0]], mesh.verts[t[1]], mesh.verts[t[2]]];
            if own.contains(&fi) {
                mine.push(tri);
            } else {
                other.push(tri);
            }
        }
    }
    let mut best = f64::INFINITY;
    for h in [-0.5 * half, 0.0, 0.5 * half] {
        let o = add(centre, mul(axis, h));
        for k in 0..72 {
            let a = 2.0 * PI * k as f64 / 72.0;
            let d = add(mul(e1, a.cos()), mul(e2, a.sin()));
            let r_own = mine
                .iter()
                .filter_map(|t| ray_tri(o, d, t))
                .fold(f64::NEG_INFINITY, f64::max);
            if !r_own.is_finite() {
                continue;
            }
            let hit = other
                .iter()
                .filter_map(|t| ray_tri(o, d, t))
                .filter(|&t| t > r_own - 1e-9)
                .fold(f64::INFINITY, f64::min);
            // No surface beyond the pocket: it breaks out of the part here.
            let w = if hit.is_finite() { hit - r_own } else { 0.0 };
            best = best.min(w.max(0.0));
        }
    }
    best.is_finite().then_some(best)
}

fn ray_tri(o: Vec3, d: Vec3, t: &[Vec3; 3]) -> Option<f64> {
    let e1 = sub(t[1], t[0]);
    let e2 = sub(t[2], t[0]);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-14 {
        return None;
    }
    let inv = 1.0 / det;
    let s = sub(o, t[0]);
    let u = s.dot(p) * inv;
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let tt = e2.dot(q) * inv;
    (tt > 0.0).then_some(tt)
}

/// Whether joint `j` runs in seat `st`: parallel axes through it, on the seat's part (or the
/// ground for a seat in a ground part).
fn carries(m: &Mechanism, st: &FoundSeat, j: &crate::mechanism::Joint) -> bool {
    let linear = st.bearing().is_some_and(|b| b.linear);
    let kind_ok = if linear {
        matches!(j.kind, crate::decl::JointKind::Slider)
    } else {
        matches!(
            j.kind,
            crate::decl::JointKind::Revolute | crate::decl::JointKind::Cylindrical
        )
    };
    let par = j.axis.normalized().dot(st.axis).abs() > 0.999;
    let off = sub(j.at, st.centre);
    // A slider's at= is only a reference point: any parallel slide runs in the seat.
    let radial = if linear {
        0.0
    } else {
        sub(off, mul(st.axis, off.dot(st.axis))).len()
    };
    let ground_seat = !m.joints.iter().any(|k| k.child == st.body);
    let on_body =
        j.child == st.body || j.parent == Some(st.body) || (j.parent.is_none() && ground_seat);
    kind_ok && par && radial < 0.5 / m.unit_mm && on_body
}

/// The seat joint `ji` runs in, if any: (bearing, when it is a bought bearing; bore of a plain
/// bushing in mm).
pub(crate) fn joint_seat(
    m: &Mechanism,
    seats: &[FoundSeat],
    ji: usize,
) -> Option<(Option<&'static Bearing>, f64)> {
    let j = &m.joints[ji];
    seats
        .iter()
        .find(|st| carries(m, st, j))
        .map(|st| (st.bearing(), st.bore_mm))
}

/// Report lines for every seat and bushing: wall thickness, and which joint each one carries.
pub fn report(m: &Mechanism, seats: &[FoundSeat]) -> Vec<String> {
    let mm = m.unit_mm;
    let mut out = Vec::new();
    for st in seats {
        let part = &m.bodies[st.body].name;
        let what = if st.kind == "bushing" && st.gap_mm == 0.0 {
            format!("press-fit hole Ø{}", fmt(st.bore_mm))
        } else if st.kind == "bushing" {
            format!(
                "plain bushing Ø{} ({} mm radial gap)",
                fmt(st.bore_mm),
                fmt(st.gap_mm)
            )
        } else {
            let label = tables::bearing(&st.kind)
                .map(|b| b.label.to_string())
                .unwrap_or_else(|| st.kind.clone());
            let fit = if st.ribs > 0 {
                format!("{} fit, {} crush ribs", st.fit, st.ribs)
            } else {
                format!("{} fit", st.fit)
            };
            format!("{label} bearing seat ({fit})")
        };
        // Joints whose axis runs through this seat.
        let carried: Vec<&str> = m
            .joints
            .iter()
            .filter(|j| carries(m, st, j))
            .map(|j| j.name.as_str())
            .collect();
        let carries = if carried.is_empty() {
            String::new()
        } else {
            format!("; carries joint {}", carried.join(", "))
        };
        let length = (st.span.1 - st.span.0) * mm;
        let ld = if st.kind == "bushing" && st.bore_mm > 0.0 {
            format!(", L/d {}", fmt(length / st.bore_mm))
        } else {
            String::new()
        };
        match st.wall {
            Some(w) if w * mm < MIN_WALL_MM - 1e-6 => {
                let fix = if w * mm < 0.05 {
                    "it breaks out of the part: move it inward or enlarge the part".to_string()
                } else {
                    format!(
                        "thicken the part or move the seat so at least {} mm of material surrounds it",
                        fmt(MIN_WALL_MM)
                    )
                };
                let level = if st.fit == "press" { "ERROR " } else { "" };
                out.push(format!(
                    "{level}{what} in '{part}': wall only {} mm (want >= {} mm); {fix}{carries}",
                    fmt(w * mm),
                    fmt(MIN_WALL_MM)
                ));
            }
            Some(w) => out.push(format!(
                "{what} in '{part}': wall {} mm{ld}{carries}",
                fmt(w * mm)
            )),
            None => out.push(format!("{what} in '{part}'{ld}{carries}")),
        }
    }
    out
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
