//! Marble-machine parts: marbles, open marble tracks, an Archimedes screw lift with its guide
//! tube, and funnels. All print without supports: tracks stand on a fin under a 45° V-shaped
//! belly, the screw's flight has a 45° underside, the tube is a vertical extrusion and funnels
//! keep their wall within 45° of vertical.

use super::util::{hole_outline, prism, vitamin};
use crate::rigid::{add, mul, sub, v};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::curves::make_extrude_2d_with_holes;
use sculta_core::math::Vec3;
use sculta_core::primitives::{make_extrude_2d, make_loft_ext, make_revolve, make_sphere};
use sculta_core::PolyMesh;
use std::f64::consts::{FRAC_PI_4, PI, SQRT_2};

/// Rule-of-thumb limits for marble runs (ROADMAP: "3° marble-track slope ... rules of thumb").
pub const MIN_SLOPE_DEG: f64 = 3.0;
pub const CLEARANCE_MM: (f64, f64) = (1.0, 2.0);

pub fn marble(d: f64, op_id: u32, mm: f64) -> PolyMesh {
    let mut m = make_sphere(0.5 * d, 48, 24, op_id);
    vitamin(&mut m, &format!("{} mm glass marble", fmt(d * mm)));
    m
}

#[derive(Debug, Clone)]
pub struct TrackSpec {
    /// Ball-centre path.
    pub path: Vec<Vec3>,
    pub ball: f64,
    pub wall: f64,
    /// Total lateral clearance (channel width minus ball).
    pub clearance: f64,
    /// Channel depth from the bottom of the U to the rail tops.
    pub depth: f64,
    /// Corner fillet radius (ball-centre path).
    pub bend: f64,
    /// Fin bottom (the bed or a base plate); None for no fin.
    pub base: Option<f64>,
    pub mm: f64,
}

/// One cross-section in (lateral u, up v) about a ball-centre point; `vb` is the fin bottom.
fn track_profile(t: &TrackSpec, vb: Option<f64>) -> Vec<(f64, f64)> {
    let r = 0.5 * t.ball;
    let ri = r + 0.5 * t.clearance;
    let ro = ri + t.wall;
    let vc = ri - r;
    let vt = -r + t.depth;
    let v1 = vc - SQRT_2 * ro + ro;
    let apex = vc - SQRT_2 * ro;
    let mut p: Vec<(f64, f64)> = Vec::new();
    match vb {
        Some(vb) => {
            let wf = 0.5 * (2.0 * t.wall).min(ro);
            let vf = wf + apex;
            p.push((wf, vb));
            p.push((wf, vf));
        }
        None => p.push((0.0, apex)),
    }
    p.push((ro, v1));
    p.push((ro, vt));
    p.push((ri, vt));
    p.push((ri, vc));
    let n = 24;
    for i in 1..n {
        let a = -PI * i as f64 / n as f64;
        p.push((ri * a.cos(), vc + ri * a.sin()));
    }
    p.push((-ri, vc));
    p.push((-ri, vt));
    p.push((-ro, vt));
    p.push((-ro, v1));
    if let Some(vb) = vb {
        let wf = 0.5 * (2.0 * t.wall).min(ro);
        let vf = wf + apex;
        p.push((-wf, vf));
        p.push((-wf, vb));
    }
    p
}

/// Round each interior corner with a quadratic Bezier of about `bend` radius.
fn fillet(path: &[Vec3], bend: f64) -> Vec<Vec3> {
    if path.len() < 3 || bend <= 0.0 {
        return path.to_vec();
    }
    let mut out = vec![path[0]];
    for i in 1..path.len() - 1 {
        let (a, b, c) = (path[i - 1], path[i], path[i + 1]);
        let (din, dout) = (sub(b, a), sub(c, b));
        let (lin, lout) = (din.len(), dout.len());
        let (hi, ho) = (
            v(din.x, din.y, 0.0).normalized(),
            v(dout.x, dout.y, 0.0).normalized(),
        );
        let turn = hi.dot(ho).clamp(-1.0, 1.0).acos();
        if turn < 1e-3 || lin < 1e-9 || lout < 1e-9 {
            out.push(b);
            continue;
        }
        let f = (bend * (0.5 * turn).tan()).min(0.45 * lin).min(0.45 * lout);
        let p0 = sub(b, mul(din, f / lin));
        let p2 = add(b, mul(dout, f / lout));
        let n = ((turn.to_degrees() / 8.0).ceil() as usize).clamp(3, 24);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let q = add(
                add(mul(p0, (1.0 - t) * (1.0 - t)), mul(b, 2.0 * t * (1.0 - t))),
                mul(p2, t * t),
            );
            out.push(q);
        }
    }
    out.push(path[path.len() - 1]);
    out
}

/// The track solid and its check lines (slope, clearance, wall, base).
pub fn marble_track(t: &TrackSpec, op_id: u32) -> Result<(PolyMesh, Vec<String>), String> {
    if t.path.len() < 2 {
        return Err("path needs at least 2 points [(x, y, z), ...]".into());
    }
    let mm = t.mm;
    let mut notes = Vec::new();
    let r = 0.5 * t.ball;
    if t.depth <= r {
        return Err(format!(
            "depth must exceed the ball radius ({}) so the rails hold the marble",
            fmt(r * mm)
        ));
    }
    if t.wall * mm < 0.8 - 1e-9 {
        notes.push(format!(
            "ERROR wall {} mm is under two 0.4 mm extrusions (0.8 mm): use wall >= 0.8",
            fmt(t.wall * mm)
        ));
    }
    let clr = t.clearance * mm;
    if clr < 0.5 {
        notes.push(format!(
            "ERROR ball clearance {} mm: printed channels come out narrow, the marble will jam (want {}-{} mm)",
            fmt(clr),
            CLEARANCE_MM.0,
            CLEARANCE_MM.1
        ));
    } else if !(CLEARANCE_MM.0 - 1e-9..=CLEARANCE_MM.1 + 1e-9).contains(&clr) {
        notes.push(format!(
            "ball clearance {} mm is outside the usual {}-{} mm",
            fmt(clr),
            CLEARANCE_MM.0,
            CLEARANCE_MM.1
        ));
    }
    // Slope of every straight run, in the direction of the path.
    let mut worst: Option<(usize, f64)> = None;
    for (k, w) in t.path.windows(2).enumerate() {
        let d = sub(w[1], w[0]);
        let horiz = (d.x * d.x + d.y * d.y).sqrt();
        let slope = (-d.z).atan2(horiz).to_degrees();
        if slope < MIN_SLOPE_DEG - 1e-9 && worst.is_none_or(|(_, s)| slope < s) {
            worst = Some((k, slope));
        }
    }
    if let Some((k, slope)) = worst {
        let d = sub(t.path[k + 1], t.path[k]);
        let horiz = (d.x * d.x + d.y * d.y).sqrt();
        let need = horiz * MIN_SLOPE_DEG.to_radians().tan() + d.z;
        notes.push(format!(
            "ERROR segment {} -> {} falls only {}° (want >= {}° or the marble stalls): lower point {} by {} mm",
            k,
            k + 1,
            fmt(slope),
            MIN_SLOPE_DEG,
            k + 1,
            fmt(need * mm)
        ));
    }
    let path = fillet(&t.path, t.bend);
    let n = path.len();
    // Horizontal lateral direction at each vertex (mitred at corners).
    let horiz_dir = |i: usize| -> Option<Vec3> {
        let a = if i + 1 < n {
            sub(path[i + 1], path[i])
        } else {
            sub(path[i], path[i - 1])
        };
        let h = v(a.x, a.y, 0.0);
        (h.len() > 1e-9).then(|| h.normalized())
    };
    let mut lat: Vec<(Vec3, f64)> = Vec::with_capacity(n);
    for i in 0..n {
        let dout = horiz_dir(i);
        let din = if i > 0 { horiz_dir(i - 1) } else { dout };
        let (Some(a), Some(b)) = (din.or(dout), dout.or(din)) else {
            return Err("the track path must not run straight up or down".into());
        };
        let tsum = add(a, b);
        let tdir = if tsum.len() > 1e-9 {
            tsum.normalized()
        } else {
            b
        };
        let l = Vec3::Z.cross(tdir).normalized();
        let k = 1.0 / tdir.dot(b).abs().max(0.3);
        lat.push((l, k));
    }
    let mut mesh = PolyMesh::new();
    let mut rings: Vec<Vec<usize>> = Vec::with_capacity(n);
    let mut low: Option<(usize, f64)> = None;
    for (i, p) in path.iter().enumerate() {
        let vb = t.base.map(|b| b - p.z);
        let prof = track_profile(t, vb);
        if let Some(vb) = vb {
            let r = 0.5 * t.ball;
            let ro = r + 0.5 * t.clearance + t.wall;
            let apex = 0.5 * t.clearance - SQRT_2 * ro;
            if vb > apex - 0.5 / mm && low.is_none_or(|(_, x)| vb > x) {
                low = Some((i, vb - apex));
            }
        }
        let (l, k) = lat[i];
        let ring: Vec<usize> = prof
            .iter()
            .map(|&(u, w)| mesh.add_vert(add(add(*p, mul(l, u * k)), v(0.0, 0.0, w))))
            .collect();
        rings.push(ring);
    }
    if let Some((i, _)) = low {
        notes.push(format!(
            "ERROR the track's belly reaches below the base near path point {} (z {}): raise the path or lower base=",
            i.min(t.path.len() - 1),
            fmt(path[i].z * mm)
        ));
    }
    let m = rings[0].len();
    for i in 0..n - 1 {
        for j in 0..m {
            let jn = (j + 1) % m;
            let (a, b, c, d) = (rings[i][j], rings[i][jn], rings[i + 1][jn], rings[i + 1][j]);
            mesh.add_face(vec![a, b, c], op_id, Some("track"));
            mesh.add_face(vec![a, c, d], op_id, Some("track"));
        }
    }
    let start: Vec<usize> = rings[0].iter().rev().copied().collect();
    mesh.add_face(start, op_id, Some("track_start"));
    let end: Vec<usize> = rings[n - 1].to_vec();
    mesh.add_face(end, op_id, Some("track_end"));
    mesh.ensure_outward_winding();
    let total: f64 = t.path.windows(2).map(|w| sub(w[1], w[0]).len()).sum();
    let drop = t.path[0].z - t.path[t.path.len() - 1].z;
    notes.push(format!(
        "marble track: {} mm long, drops {} mm, channel {} mm wide for a {} mm marble",
        fmt(total * mm),
        fmt(drop * mm),
        fmt((t.ball + t.clearance) * mm),
        fmt(t.ball * mm)
    ));
    Ok((mesh, notes))
}

#[derive(Debug, Clone)]
pub struct ScrewSpec {
    /// Flight tip diameter.
    pub d: f64,
    pub pitch: f64,
    pub length: f64,
    pub ball: f64,
    pub core: Option<f64>,
    /// Flight thickness at the tip.
    pub flight: f64,
    pub starts: usize,
    pub hand: f64,
    pub bore: f64,
    pub dflat: Option<f64>,
    /// Ball rest gap above the flight.
    pub gap: f64,
    /// Flight tip to tube wall.
    pub tube_gap: f64,
    /// Ball to guide slot walls (each side).
    pub slot_gap: f64,
    pub wall: f64,
    /// Tube extensions below the screw's base and above its top.
    pub below: f64,
    pub above: f64,
    pub mm: f64,
}

/// Derived screw geometry.
#[derive(Debug, Clone, Copy)]
pub struct ScrewGeom {
    pub rt: f64,
    pub rc: f64,
    pub rb: f64,
    pub r: f64,
    pub lead: f64,
    pub pitch: f64,
    pub tf: f64,
    pub hand: f64,
}

impl ScrewSpec {
    pub fn geom(&self, pitch: f64) -> ScrewGeom {
        let r = 0.5 * self.ball;
        let rt = 0.5 * self.d;
        let rb = rt - 0.5 * r;
        let rc = self.core.map(|c| 0.5 * c).unwrap_or(rb - r - 1.0 / self.mm);
        ScrewGeom {
            rt,
            rc,
            rb,
            r,
            lead: pitch * self.starts as f64,
            pitch,
            tf: self.flight,
            hand: self.hand,
        }
    }
}

impl ScrewGeom {
    /// Height of the flight top surface over the screw's local frame at azimuth `phi` (rad),
    /// on the flight that passes z = k * pitch at phi = 0.
    fn top(&self, phi: f64, k: f64) -> f64 {
        self.hand * self.lead * phi / (2.0 * PI) + k * self.pitch
    }

    fn thick(&self, r: f64) -> f64 {
        self.tf + (self.rt - r)
    }

    /// Smallest distance from `c` to the flight's top surface (flight k) and to the underside of
    /// the flight above (k + 1), sampled over the radius and +-70° around the ball.
    fn distances(&self, c: Vec3, k: f64) -> (f64, f64) {
        let (mut top, mut under) = (f64::INFINITY, f64::INFINITY);
        let nr = 24;
        let na = 140;
        for i in 0..=nr {
            let rr = self.rc + (self.rt - self.rc) * i as f64 / nr as f64;
            for j in 0..=na {
                let phi = (-70.0 + 140.0 * j as f64 / na as f64).to_radians();
                let (x, y) = (rr * phi.cos(), rr * phi.sin());
                let zt = self.top(phi, k);
                let zu = self.top(phi, k + 1.0) - self.thick(rr);
                let dt = sub(c, v(x, y, zt)).len();
                let du = sub(c, v(x, y, zu)).len();
                top = top.min(dt);
                under = under.min(du);
            }
        }
        // The flight tip edge of the flight above.
        (top, under)
    }

    /// Ball centre height resting `gap` above flight k at azimuth 0, and the clearance left to
    /// the flight above.
    pub fn rest(&self, k: f64, gap: f64) -> (f64, f64) {
        let target = self.r + gap;
        let (mut lo, mut hi) = (k * self.pitch, k * self.pitch + 3.0 * self.r + gap);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            let (dt, _) = self.distances(v(self.rb, 0.0, mid), k);
            if dt < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let z = 0.5 * (lo + hi);
        let (_, du) = self.distances(v(self.rb, 0.0, z), k);
        (z, du - self.r)
    }
}

/// Smallest pitch that leaves `need` above the ball (bisection).
fn min_pitch(s: &ScrewSpec, need: f64) -> f64 {
    let (mut lo, mut hi) = (s.ball * 0.5, s.ball * 6.0);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        let g = s.geom(mid);
        if g.tf + g.rt - g.rc >= mid {
            lo = mid;
            continue;
        }
        let (_, room) = g.rest(1.0, s.gap);
        if room < need {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Default pitch: the smallest that leaves 1 mm above the marble, rounded up to 1 mm.
pub fn default_pitch(s: &ScrewSpec) -> f64 {
    (min_pitch(s, 1.0 / s.mm) * s.mm).ceil() / s.mm
}

/// Polar section of the screw at z = 0 (CCW points).
fn screw_section(g: &ScrewGeom, starts: usize) -> Vec<(f64, f64)> {
    let period = 2.0 * PI / starts as f64;
    let phi_of = |u: f64| 2.0 * PI * u / g.lead;
    let u1 = g.tf;
    let u2 = g.tf + (g.rt - g.rc);
    let mut pts: Vec<(f64, f64)> = Vec::new();
    for s in 0..starts {
        let base = s as f64 * period;
        let mut seg: Vec<(f64, f64)> = Vec::new();
        // Tip arc (just below the top surface), the 45° underside, then the core.
        let n1 = ((phi_of(u1).to_degrees() / 3.0).ceil() as usize).max(1);
        for i in 0..=n1 {
            seg.push((g.rt, phi_of(u1) * i as f64 / n1 as f64));
        }
        let n2 = ((phi_of(u2 - u1).to_degrees() / 2.0).ceil() as usize).max(2);
        for i in 1..=n2 {
            let u = u1 + (u2 - u1) * i as f64 / n2 as f64;
            seg.push((g.rt + g.tf - u, phi_of(u)));
        }
        let n3 = (((period - phi_of(u2)).to_degrees() / 3.0).ceil() as usize).max(1);
        for i in 1..=n3 {
            seg.push((
                g.rc,
                phi_of(u2) + (period - phi_of(u2)) * i as f64 / n3 as f64,
            ));
        }
        for (r, a) in seg {
            pts.push((r, base + a));
        }
    }
    let mut xy: Vec<(f64, f64)> = pts
        .iter()
        .map(|&(r, a)| (r * a.cos(), r * a.sin()))
        .collect();
    if g.hand < 0.0 {
        xy = xy.into_iter().map(|(x, y)| (x, -y)).rev().collect();
    }
    xy
}

fn rotate(pts: &[(f64, f64)], a: f64) -> Vec<(f64, f64)> {
    let (s, c) = a.sin_cos();
    pts.iter()
        .map(|&(x, y)| (x * c - y * s, x * s + y * c))
        .collect()
}

/// The Archimedes screw: a core and a helical flight along +Z from 0 to `length`, the flight top
/// flat (the marble rides on it) and its underside at 45°. Tagged as a lead screw.
pub fn archimedes_screw(p: &ScrewSpec, op_id: u32) -> Result<(PolyMesh, Vec<String>), String> {
    let mm = p.mm;
    let g = p.geom(p.pitch);
    check_screw(p, &g)?;
    let sec = screw_section(&g, p.starts);
    let turns = p.length / g.lead;
    let layers = ((turns * 48.0).ceil() as usize).clamp(8, 960);
    let sections: Vec<(f64, Vec<(f64, f64)>)> = (0..=layers)
        .map(|i| {
            let z = p.length * i as f64 / layers as f64;
            (z, rotate(&sec, g.hand * 2.0 * PI * z / g.lead))
        })
        .collect();
    let mut mesh = make_loft_ext(&sections, 0, 0.0, false, op_id)?;
    if p.bore > 0.0 {
        let cut = make_extrude_2d(
            &crate::gears::bore_outline(p.bore, p.dflat),
            -1.0 / mm,
            p.length + 1.0 / mm,
            op_id,
        )?;
        mesh = boolean_op(&mesh, &cut, BoolOp::Difference, None, op_id)?;
    }
    mesh.tag_all_faces(&crate::bevel::screw_tag(g.hand * g.lead));
    let (_, room) = g.rest(1.0, p.gap);
    let (zi, zo, top) = tube_windows(p);
    let (turn, sign) = if g.hand > 0.0 {
        ("clockwise", "negative")
    } else {
        ("anticlockwise", "positive")
    };
    let notes = vec![
        format!(
            "Archimedes screw ({} hand): lifts {} mm per turn turned {turn} seen from above ({sign} drive); a {} mm marble rides at radius {} mm with {} mm to spare above it",
            if g.hand > 0.0 { "right" } else { "left" },
            fmt(g.lead * mm),
            fmt(p.ball * mm),
            fmt(g.rb * mm),
            fmt(room * mm)
        ),
        format!(
            "marble tube: inlet sill at z {} (marble centre {} on flight 0), outlet sill at z {} (centre {} on flight {}), in the screw's frame; the outlet opens toward {}y",
            fmt(zi * mm),
            fmt((zi + g.r + 0.5 / mm) * mm),
            fmt(zo * mm),
            fmt((zo + g.r + 0.5 / mm) * mm),
            top,
            if g.hand > 0.0 { "-" } else { "+" }
        ),
    ];
    Ok((mesh, notes))
}

fn check_screw(p: &ScrewSpec, g: &ScrewGeom) -> Result<(), String> {
    let mm = p.mm;
    if !(1..=4).contains(&p.starts) {
        return Err(format!("starts must be in 1..=4 (got {})", p.starts));
    }
    if p.flight * mm < 0.8 {
        return Err(format!(
            "flight {} mm is under two 0.4 mm extrusions; use flight >= 0.8",
            fmt(p.flight * mm)
        ));
    }
    if g.rc <= 0.0 || g.rc < p.bore + 2.0 / mm {
        return Err(format!(
            "the core (radius {} mm) leaves under 2 mm of wall around the bore; raise d to at least {} mm or shrink the bore",
            fmt(g.rc * mm),
            fmt((2.0 * (p.bore + 2.0 / mm + g.r + 1.0 / mm) + g.r) * mm)
        ));
    }
    if g.rb - g.r - g.rc < 0.5 / mm {
        return Err(format!(
            "core {} mm is too thick: the marble rubs it; use core <= {} mm",
            fmt(2.0 * g.rc * mm),
            fmt(2.0 * (g.rb - g.r - 0.5 / mm) * mm)
        ));
    }
    let need = 0.5 / mm;
    let solid = g.tf + g.rt - g.rc >= g.pitch;
    let room = if solid { -1.0 } else { g.rest(1.0, p.gap).1 };
    if solid || room < need {
        return Err(format!(
            "pitch {} mm leaves no room for a {} mm marble under the 45° underside of the next flight; use pitch >= {} mm",
            fmt(g.pitch * mm),
            fmt(p.ball * mm),
            fmt((min_pitch(p, need) * mm * 2.0).ceil() / 2.0)
        ));
    }
    Ok(())
}

/// A marble resting on flight `turn` at the guide (azimuth 0, +X).
pub fn screw_marble(p: &ScrewSpec, turn: f64, op_id: u32) -> Result<PolyMesh, String> {
    let g = p.geom(p.pitch);
    check_screw(p, &g)?;
    let (z, _) = g.rest(turn, p.gap);
    let mut m = marble(p.ball, op_id, p.mm);
    m.translate(v(g.rb, 0.0, z));
    Ok(m)
}

/// Union of a disc of radius `rc` and a slot |y| <= w running out along +X to `xr`.
fn keyhole(rc: f64, w: f64, xr: f64) -> Vec<(f64, f64)> {
    let a = (w / rc).clamp(-1.0, 1.0).asin();
    let xc = (rc * rc - w * w).max(0.0).sqrt();
    let mut pts = vec![(xr, -w), (xr, w), (xc, w)];
    let n = 96;
    for i in 1..n {
        let t = a + (2.0 * PI - 2.0 * a) * i as f64 / n as f64;
        pts.push((rc * t.cos(), rc * t.sin()));
    }
    pts.push((xc, -w));
    pts
}

/// The guide tube: a pipe around the screw from `-below` to `length + above`, with a slot along
/// +X that keeps the marble from turning with the screw, an inlet window through the slot's end
/// wall at the bottom and an outlet at the top that opens sideways, the way the flight pushes
/// the marble (toward -Y for a right-hand screw turned clockwise). It is a vertical extrusion,
/// so it prints upright without support; the windows have 45° roofs.
pub fn screw_tube(p: &ScrewSpec, op_id: u32) -> Result<PolyMesh, String> {
    let g = p.geom(p.pitch);
    check_screw(p, &g)?;
    let mm = p.mm;
    let ri = g.rt + p.tube_gap;
    let w = g.r + p.slot_gap;
    let xr = g.rb + g.r + p.slot_gap;
    if xr <= ri + 0.5 / mm {
        return Err("the guide slot does not reach outside the tube; raise slot_gap".into());
    }
    let wall = p.wall;
    let outer = keyhole(ri + wall, w + wall, xr + wall);
    let inner = keyhole(ri, w, xr);
    let mut tube =
        make_extrude_2d_with_holes(&outer, &[inner], -p.below, p.length + p.above, op_id)?;
    let (zi, zo, _) = tube_windows(p);
    let h = 2.0 * g.r + 1.0 / mm;
    // A rectangle (a0..a1 wide, z0..z0+h) under a 45° roof, in the window's own plane.
    let window = |a0: f64, a1: f64, z0: f64| -> Vec<(f64, f64)> {
        let c = 0.5 * (a0 + a1);
        vec![
            (a0, z0),
            (a1, z0),
            (a1, z0 + h),
            (c, z0 + h + 0.5 * (a1 - a0)),
            (a0, z0 + h),
        ]
    };
    // Inlet: through the slot's end wall, in (y, z), cut along +X.
    let inlet = prism(
        &window(-w, w, zi),
        xr - 0.5 / mm,
        xr + wall + 1.0 / mm,
        v(0.0, 1.0, 0.0),
        v(0.0, 0.0, 1.0),
        Vec3::ZERO,
        op_id,
    )?;
    tube = boolean_op(&tube, &inlet, BoolOp::Difference, None, op_id)?;
    // Outlet: in (x, z), cut from the slot's middle out through the side the flight pushes the
    // marble toward (x × z = -y, so +w is -Y).
    let reach = ri + wall + 1.0 / mm;
    let (w0, w1) = if g.hand > 0.0 {
        (0.0, reach)
    } else {
        (-reach, 0.0)
    };
    let outlet = prism(
        &window(g.rb - g.r - 0.5 / mm, xr + wall + 1.0 / mm, zo),
        w0,
        w1,
        v(1.0, 0.0, 0.0),
        v(0.0, 0.0, 1.0),
        Vec3::ZERO,
        op_id,
    )?;
    tube = boolean_op(&tube, &outlet, BoolOp::Difference, None, op_id)?;
    Ok(tube)
}

/// Window sill heights for the tube (screw frame) and the outlet's flight number: the inlet sill
/// just under a marble on flight 0, the outlet under one on the last whole turn that fits below
/// the top.
pub fn tube_windows(p: &ScrewSpec) -> (f64, f64, f64) {
    let g = p.geom(p.pitch);
    let (z0, _) = g.rest(0.0, p.gap);
    let top_turn = ((p.length - 2.0 * g.r - 2.0 / p.mm) / g.pitch)
        .floor()
        .max(1.0);
    let (z1, _) = g.rest(top_turn, p.gap);
    (z0 - g.r - 0.5 / p.mm, z1 - g.r - 0.5 / p.mm, top_turn)
}

/// A support-free funnel: cone from `d_top` at height `h` down to the spout bore `d_out`, then
/// a straight spout `spout` long down to z = 0.
#[expect(
    clippy::too_many_arguments,
    reason = "a funnel's sizes are independent"
)]
pub fn funnel(
    d_top: f64,
    d_out: f64,
    h: f64,
    wall: f64,
    spout: f64,
    ball: f64,
    mm: f64,
    op_id: u32,
) -> Result<(PolyMesh, Vec<String>), String> {
    let mut notes = Vec::new();
    let (rt, ro) = (0.5 * d_top, 0.5 * d_out);
    if !(rt > ro && h > spout && spout >= 0.0 && wall > 0.0) {
        return Err("funnel needs d_top > d_out, h > spout >= 0 and wall > 0".into());
    }
    let cone_h = h - spout;
    let ang = ((rt - ro) / cone_h).atan();
    if ang > FRAC_PI_4 + 1e-9 {
        notes.push(format!(
            "ERROR funnel wall leans {}° from vertical (over 45°: the outside needs support): make it taller, h >= {} mm",
            fmt(ang.to_degrees()),
            fmt((rt - ro + spout) * mm)
        ));
    }
    if ball > 0.0 {
        let clr = (d_out - ball) * mm;
        if clr < CLEARANCE_MM.0 - 1e-9 {
            notes.push(format!(
                "ERROR funnel spout Ø{} mm is too tight for a {} mm marble (want {}-{} mm clearance)",
                fmt(d_out * mm),
                fmt(ball * mm),
                CLEARANCE_MM.0,
                CLEARANCE_MM.1
            ));
        }
    }
    let dw = wall / ang.cos();
    let prof = vec![
        (ro, 0.0),
        (ro + wall, 0.0),
        (ro + wall, spout),
        (rt + dw, h),
        (rt, h),
        (ro, spout),
    ];
    let m = make_revolve(&prof, 96, op_id)?;
    let _ = hole_outline;
    Ok((m, notes))
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.2}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}
