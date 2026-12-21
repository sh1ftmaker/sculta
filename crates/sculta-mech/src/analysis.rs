//! The mechanism report: mobility, motion over the drive path, binding, swept interference
//! between parts, and gear, belt and flexure checks.

use crate::decl::{CouplingKind, JointKind, Settings};
use crate::materials::{self, flexure_load};
use crate::mechanism::{CouplingModel, Mechanism, Run};
use crate::pulley;
use crate::rigid::{transformed, Rigid};
use crate::sweep::{aabb_gap, moved_aabb};
use sculta_core::math::Vec3;
use sculta_core::spatial::clearance;
use serde::Serialize;
use std::f64::consts::PI;

#[derive(Debug, Clone, Serialize)]
pub struct JointReport {
    pub name: String,
    pub kind: String,
    pub child: String,
    pub parent: String,
    /// "tree" (a solver variable) or "loop" (closes a loop, measured).
    pub role: String,
    pub range: Option<[f64; 2]>,
    pub travel: Option<[f64; 2]>,
    pub unit: String,
    /// Average motion per unit of the (first) drive, for joints that are solver variables.
    pub per_drive: Option<f64>,
    /// Smallest and largest instantaneous rate against the drive, when it is not constant.
    pub rate_range: Option<[f64; 2]>,
    pub limit_hit: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct CouplingReport {
    pub name: String,
    pub kind: String,
    pub a: String,
    pub b: String,
    pub ratio: String,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Contact {
    pub a: String,
    pub b: String,
    /// Drive value where the parts first collide (None: they overlap in the modelled pose).
    pub at: Option<f64>,
    pub point: [f64; 3],
}

#[derive(Debug, Clone, Serialize)]
pub struct Gap {
    pub a: String,
    pub b: String,
    pub min: f64,
    pub at: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct FlexReport {
    pub joint: String,
    pub material: String,
    pub max_angle_deg: f64,
    pub strain: f64,
    pub strain_limit: f64,
    pub stress_mpa: f64,
    pub torque_nmm: f64,
    pub safe_angle_deg: f64,
    pub ok: bool,
    pub advice: Option<String>,
}

/// A spring or blade slide: stiffness, load and strain over the run.
#[derive(Debug, Clone, Serialize)]
pub struct SpringReport {
    pub name: String,
    pub kind: String,
    pub material: String,
    /// Stiffness in N/mm (linear) or N·mm per degree (torsion).
    pub stiffness: f64,
    pub unit: String,
    /// Deflection range over the run (mm or degrees).
    pub travel: [f64; 2],
    /// Largest force (N) or torque (N·mm).
    pub peak_load: f64,
    pub strain: f64,
    pub strain_limit: f64,
    /// Largest deflection within the strain limit (mm or degrees).
    pub safe: f64,
    pub ok: bool,
    pub notes: Vec<String>,
}

/// What it takes to move the first drive against the stored energy.
#[derive(Debug, Clone, Serialize)]
pub struct Effort {
    pub drive: String,
    /// "N·mm" (torque) or "N" (force).
    pub unit: String,
    pub peak: f64,
    /// Drive value (user units) at the peak.
    pub at: f64,
    /// Energy stored at the end of the run, N·mm.
    pub stored_end: f64,
    pub stored_peak: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct Report {
    pub unit: String,
    pub bodies: usize,
    pub moving: Vec<String>,
    pub joints: Vec<JointReport>,
    pub dof: usize,
    pub drives: Vec<String>,
    pub frames: usize,
    pub completed: bool,
    pub bind: Option<String>,
    pub couplings: Vec<CouplingReport>,
    pub collisions: Vec<Contact>,
    pub tight: Vec<Gap>,
    /// Rest gaps between parts that mesh (gears, racks, screws): backlash by design.
    pub meshing: Vec<Gap>,
    pub min_gaps: Vec<Gap>,
    pub flexures: Vec<FlexReport>,
    pub springs: Vec<SpringReport>,
    pub effort: Option<Effort>,
    /// Gravity, forces, slots, engagement windows and mechanical advantage (see `crate::loads`).
    pub loads: Option<crate::loads::report::LoadsReport>,
    /// Discrete changes along the run, in path order.
    pub events: Vec<crate::loads::events::Event>,
    /// Friction, when the script declares `friction(...)` (see `crate::friction`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub friction: Option<crate::friction::report::FrictionReport>,
    pub warnings: Vec<String>,
    pub issues: usize,
    /// Four-bar loops, slider strokes and traced paths.
    pub linkage: crate::linkages::LinkageReport,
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

/// Drive value (in user units) at path position `s`.
fn drive_label(m: &Mechanism, s: f64) -> String {
    m.drives
        .iter()
        .map(|d| {
            let j = &m.joints[d.joint];
            format!(
                "{}={}{}",
                j.name,
                fmt(j.to_user(d.lo + (d.hi - d.lo) * s)),
                j.unit_label()
            )
        })
        .collect::<Vec<_>>()
        .join(", ")
}

pub fn analyse(m: &Mechanism, run: &Run, settings: &Settings) -> Report {
    let mut warnings = m.warnings.clone();
    warnings.extend(crate::hardware::report(m));
    let mm = m.unit_mm;
    let print_gap = settings.clearance.unwrap_or(0.3 / mm);
    let (dof, _) = m.mobility();
    let drives: Vec<String> = m
        .drives
        .iter()
        .map(|d| m.joints[d.joint].name.clone())
        .collect();
    if dof > m.drives.len() {
        warnings.push(if m.has_loads() {
            format!(
                "{} degree(s) of freedom but {} drive(s): the undriven motion settles under the loads, springs and flexures",
                dof,
                m.drives.len()
            )
        } else if m.has_energy() {
            format!(
                "{} degree(s) of freedom but {} drive(s): the undriven motion settles where the springs and flexures balance",
                dof,
                m.drives.len()
            )
        } else {
            format!(
                "{} degree(s) of freedom but {} drive(s): the undriven motion is held where the solver finds it (add drive(), couplings or a spring)",
                dof,
                m.drives.len()
            )
        });
    } else if dof < m.drives.len() && !m.drives.is_empty() {
        warnings.push(format!(
            "{} drive(s) but only {} degree(s) of freedom: the drives fight each other or a loop locks",
            m.drives.len(),
            dof
        ));
    }
    if !run.assembled_at_rest {
        warnings.push(format!(
            "the modelled pose does not satisfy the joints (residual {:.2e}): check loop joints' at= points and couplings",
            run.bind.map(|b| b.1).unwrap_or(run.rest_residual)
        ));
    }

    // Body transforms per frame.
    let poses: Vec<Vec<Rigid>> = run.frames.iter().map(|f| m.transforms(&f.q)).collect();
    let n = m.bodies.len();
    let moving_body = |b: usize| poses.iter().any(|p| !p[b].is_identity(1e-9));
    let moving: Vec<String> = (0..n)
        .filter(|&b| moving_body(b))
        .map(|b| m.bodies[b].name.clone())
        .collect();

    // Joint travel and limits.
    let mut jvals: Vec<Vec<f64>> = run
        .frames
        .iter()
        .zip(&poses)
        .map(|(f, t)| m.joint_values(&f.q, t))
        .collect();
    // Measured (loop) angles come back wrapped to ±180°: unwrap them along the run.
    for (ji, j) in m.joints.iter().enumerate() {
        if j.var.is_none() && j.kind.is_angular() && !matches!(j.kind, JointKind::Ball) {
            for k in 1..jvals.len() {
                let prev = jvals[k - 1][ji];
                jvals[k][ji] = crate::rigid::unwrap_near(jvals[k][ji], prev);
            }
        }
    }
    let mut joints = Vec::new();
    for (ji, j) in m.joints.iter().enumerate() {
        let vals: Vec<f64> = jvals.iter().map(|v| v[ji]).collect();
        let travel = (!vals.is_empty()).then(|| {
            let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            [j.to_user(lo), j.to_user(hi)]
        });
        let mut limit_hit = None;
        if let Some((lo, hi)) = j.range {
            let tol = if j.kind.is_angular() {
                1e-6
            } else {
                1e-9 * m.length_scale
            };
            if let Some(k) = vals.iter().position(|&x| x < lo - tol || x > hi + tol) {
                limit_hit = Some(format!(
                    "leaves its range at {} ({}{})",
                    drive_label(m, run.frames[k].s),
                    fmt(j.to_user(vals[k])),
                    j.unit_label()
                ));
            }
        }
        let per_drive = match (
            j.var,
            m.drives.first(),
            run.frames.first(),
            run.frames.last(),
        ) {
            (Some(v), Some(d), Some(f0), Some(f1)) if (f1.q[d.var] - f0.q[d.var]).abs() > 1e-12 => {
                let dj = &m.joints[d.joint];
                let span = dj.to_user(f1.q[d.var]) - dj.to_user(f0.q[d.var]);
                Some((j.to_user(f1.q[v]) - j.to_user(f0.q[v])) / span)
            }
            (None, Some(d), Some(f0), Some(f1))
                if (f1.q[d.var] - f0.q[d.var]).abs() > 1e-12
                    && !matches!(j.kind, JointKind::Fixed | JointKind::Ball) =>
            {
                let dj = &m.joints[d.joint];
                let span = dj.to_user(f1.q[d.var]) - dj.to_user(f0.q[d.var]);
                match (vals.first(), vals.last()) {
                    (Some(a), Some(b)) => Some((j.to_user(*b) - j.to_user(*a)) / span),
                    _ => None,
                }
            }
            _ => None,
        };
        let rate_range = m.drives.first().and_then(|d| {
            if d.joint == ji || matches!(j.kind, JointKind::Fixed) || vals.len() < 3 {
                return None;
            }
            let dj = &m.joints[d.joint];
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for k in 1..vals.len() {
                let dd =
                    dj.to_user(run.frames[k].q[d.var]) - dj.to_user(run.frames[k - 1].q[d.var]);
                if dd.abs() < 1e-12 {
                    continue;
                }
                let mut dv = vals[k] - vals[k - 1];
                if j.kind.is_angular() {
                    dv = (dv + PI).rem_euclid(2.0 * PI) - PI;
                }
                let r = j.to_user(dv) / dd;
                lo = lo.min(r);
                hi = hi.max(r);
            }
            let scale = lo.abs().max(hi.abs());
            (hi.is_finite() && scale > 1e-9 && hi - lo > 0.01 * scale).then_some([lo, hi])
        });
        joints.push(JointReport {
            per_drive,
            rate_range,
            name: j.name.clone(),
            kind: j.kind.label().into(),
            child: m.bodies[j.child].name.clone(),
            parent: j
                .parent
                .map(|p| m.bodies[p].name.clone())
                .unwrap_or_else(|| "ground".into()),
            role: if j.tree { "tree" } else { "loop" }.into(),
            range: j.range.map(|(lo, hi)| [j.to_user(lo), j.to_user(hi)]),
            travel,
            unit: if j.kind.is_angular() { "deg" } else { "" }.into(),
            limit_hit,
        });
    }

    let bind = run.bind.map(|(s, res)| {
        if run.frames.is_empty() {
            format!("cannot assemble at the start of the drive (residual {res:.2e})")
        } else {
            format!(
                "binds at {} (residual {res:.2e}): a loop cannot close past here",
                drive_label(m, s)
            )
        }
    });
    let completed = run.bind.is_none() && !run.frames.is_empty();

    // Couplings.
    let mut couplings = Vec::new();
    for c in &m.couplings {
        let (a, b) = (
            m.bodies[c.a_body].name.clone(),
            m.bodies[c.b_body].name.clone(),
        );
        let mut notes = Vec::new();
        let ratio = match &c.model {
            CouplingModel::Rolling { .. } if matches!(c.kind, CouplingKind::Cycloid) => {
                notes.extend(c.notes.iter().cloned());
                crate::drives::cycloid::ratio_label(&c.model)
            }
            CouplingModel::Rolling {
                ra, rb, s, ca, cb, ..
            } => {
                let r = ra / rb;
                let dir = if *s > 0.0 { "opposite" } else { "same" };
                if let (Some((ga, gb)), CouplingKind::Gear { .. }) = (&c.gears, &c.kind) {
                    let x = (
                        crate::drives::shift::extra_of(&m.bodies[c.a_body].mesh, ga).x,
                        crate::drives::shift::extra_of(&m.bodies[c.b_body].mesh, gb).x,
                    );
                    gear_notes(&mut notes, ga, gb, crate::rigid::sub(*cb, *ca).len(), mm, x);
                }
                if let (Some((r1, r2)), CouplingKind::Belt { crossed, .. }) =
                    (c.belt_radii, &c.kind)
                {
                    belt_notes(
                        &mut notes,
                        m,
                        c.a_body,
                        c.b_body,
                        r1,
                        r2,
                        crate::rigid::sub(*cb, *ca).len(),
                        *crossed,
                        mm,
                    );
                }
                format!("{} : 1 ({dir} direction)", fmt(r))
            }
            CouplingModel::Crossed { ka, kb, .. } => {
                let ci = m.couplings.iter().position(|x| std::ptr::eq(x, c)).unwrap_or(0);
                notes.extend(c.notes.iter().map(|n| {
                    crate::friction::report::coupling_note(m, ci, n).unwrap_or_else(|| n.clone())
                }));
                format!("{} : 1 (crossed axes)", fmt((ka / kb).abs()))
            }
            CouplingModel::Table { .. } => {
                notes.extend(c.notes.iter().cloned());

                match c.kind {
                    CouplingKind::Geneva => "intermittent".to_string(),
                    _ => "follows the cam profile".to_string(),
                }
            }
            CouplingModel::OneWay { ratio, .. } => {
                format!("x{} forward only (holds when driven back)", fmt(*ratio))
            }
            CouplingModel::Click(k) => {
                notes.extend(c.notes.iter().cloned());
                notes.extend(crate::printed::click::run_notes(m, c, run));
                k.label(mm)
            }
            CouplingModel::Linear { ratio, offset, .. } => match &c.kind {
                CouplingKind::Rack { .. } => format!("{} per turn", fmt(ratio.abs() * 2.0 * PI)),
                CouplingKind::Screw { .. } => {
                    format!("{} per turn", fmt(ratio.abs() * 2.0 * PI))
                }
                _ => {
                    if *offset != 0.0 {
                        format!("x{} + {}", fmt(*ratio), fmt(*offset))
                    } else {
                        format!("x{}", fmt(*ratio))
                    }
                }
            },
        };
        couplings.push(CouplingReport {
            name: c.name.clone(),
            kind: c.kind.label().into(),
            a,
            b,
            ratio,
            notes,
        });
    }

    for note in planetary_notes(m, print_gap) {
        if let Some(cr) = couplings.iter_mut().find(|c| note.0 == c.name) {
            cr.notes.push(note.1);
        }
    }

    // Interference: rest pose, then swept.
    let mut collisions = Vec::new();
    let mut tight = Vec::new();
    let mut meshing = Vec::new();
    let cam_pair = |a: usize, b: usize| {
        m.couplings.iter().any(|c| {
            matches!(c.kind, CouplingKind::Cam { .. })
                && ((c.a_body == a && c.b_body == b) || (c.a_body == b && c.b_body == a))
        })
    };
    let meshes = |a: usize, b: usize| {
        m.couplings.iter().any(|c| {
            !matches!(
                c.kind,
                CouplingKind::Linear { .. } | CouplingKind::Belt { .. }
            ) && ((c.a_body == a && c.b_body == b) || (c.a_body == b && c.b_body == a))
        })
    };
    let mut gaps: Vec<Option<Gap>> = Vec::new();
    let mut pairs = Vec::new();
    for a in 0..n {
        for b in a + 1..n {
            let rel_moves = poses
                .iter()
                .any(|p| !p[a].inverse().then_after(&p[b]).is_identity(1e-9));
            if rel_moves {
                pairs.push((a, b));
            }
        }
    }
    let mut skip: Vec<bool> = pairs.iter().map(|&(a, b)| cam_pair(a, b)).collect();
    for (k, &(a, b)) in pairs.iter().enumerate() {
        if skip[k] {
            gaps.push(None);
            continue;
        }
        let (ma, mb) = (&m.bodies[a].mesh, &m.bodies[b].mesh);
        if aabb_gap(&m.bodies[a].aabb, &m.bodies[b].aabb) > print_gap {
            gaps.push(None);
            continue;
        }
        let rep = clearance(ma, mb);
        if rep.intersecting || rep.flush_contact {
            collisions.push(Contact {
                a: m.bodies[a].name.clone(),
                b: m.bodies[b].name.clone(),
                at: None,
                point: rep.closest_a,
            });
            skip[k] = true;
        } else if rep.min_distance < 0.98 * print_gap {
            let g = Gap {
                a: m.bodies[a].name.clone(),
                b: m.bodies[b].name.clone(),
                min: rep.min_distance,
                at: 0.0,
            };
            if meshes(a, b) {
                meshing.push(g);
            } else {
                tight.push(g);
            }
        }
        gaps.push(None);
    }
    for (k, &(a, b)) in pairs.iter().enumerate() {
        if skip[k] {
            continue;
        }
        let mut best: Option<Gap> = None;
        for (f, p) in run.frames.iter().zip(&poses) {
            let ba = moved_aabb(&m.bodies[a].aabb, &p[a]);
            let bb = moved_aabb(&m.bodies[b].aabb, &p[b]);
            let g = aabb_gap(&ba, &bb);
            let cur = best.as_ref().map(|b| b.min).unwrap_or(f64::INFINITY);
            if g > cur || g > 4.0 * print_gap.max(1e-9) + 0.05 * m.length_scale {
                continue;
            }
            let rep = clearance(
                &transformed(&m.bodies[a].mesh, &p[a]),
                &transformed(&m.bodies[b].mesh, &p[b]),
            );
            if rep.intersecting || rep.flush_contact {
                let j = &m.drives.first().map(|d| &m.joints[d.joint]);
                let at = m
                    .drives
                    .first()
                    .map(|d| d.lo + (d.hi - d.lo) * f.s)
                    .map(|x| j.map(|j| j.to_user(x)).unwrap_or(x))
                    .unwrap_or(f.s);
                collisions.push(Contact {
                    a: m.bodies[a].name.clone(),
                    b: m.bodies[b].name.clone(),
                    at: Some(at),
                    point: rep.closest_a,
                });
                best = None;
                break;
            }
            if rep.min_distance < cur {
                best = Some(Gap {
                    a: m.bodies[a].name.clone(),
                    b: m.bodies[b].name.clone(),
                    min: rep.min_distance,
                    at: f.s,
                });
            }
        }
        gaps[k] = best;
    }
    let mut min_gaps: Vec<Gap> = gaps.into_iter().flatten().collect();
    min_gaps.sort_by(|x, y| x.min.total_cmp(&y.min));
    min_gaps.truncate(8);
    for g in &mut min_gaps {
        g.at = m
            .drives
            .first()
            .map(|d| m.joints[d.joint].to_user(d.lo + (d.hi - d.lo) * g.at))
            .unwrap_or(g.at);
    }

    // Flexures.
    let mut flexures = Vec::new();
    for (ji, j) in m.joints.iter().enumerate() {
        let JointKind::Flexure(spec) = &j.kind else {
            continue;
        };
        let Some(mat) = materials::find(&spec.material) else {
            continue;
        };
        let max_q = jvals.iter().map(|v| v[ji].abs()).fold(0.0, f64::max);
        let mpu = mm / 1000.0;
        let load = flexure_load(mat, spec.l * mpu, spec.t * mpu, spec.w * mpu, max_q);
        let ok = load.strain <= mat.strain_limit;
        let advice = (!ok).then(|| {
            let l_need = spec.t * max_q / (2.0 * mat.strain_limit);
            let t_need = 2.0 * mat.strain_limit * spec.l / max_q.max(1e-12);
            format!(
                "lengthen the web to l>={} or thin it to t<={} ({} mm); or limit the bend to ±{}°",
                fmt(l_need),
                fmt(t_need),
                fmt(t_need * mm),
                fmt(load.max_angle_deg)
            )
        });
        if spec.t * mm < 0.4 {
            warnings.push(format!(
                "flexure '{}' is {} mm thick: thinner than one FDM extrusion (0.4 mm)",
                j.name,
                fmt(spec.t * mm)
            ));
        }
        flexures.push(FlexReport {
            joint: j.name.clone(),
            material: mat.id.into(),
            max_angle_deg: max_q.to_degrees(),
            strain: load.strain,
            strain_limit: mat.strain_limit,
            stress_mpa: load.stress_mpa,
            torque_nmm: load.torque_nm * 1000.0,
            safe_angle_deg: load.max_angle_deg,
            ok,
            advice,
        });
    }

    let (springs, mut effort) = spring_reports(m, run, &jvals, print_gap);
    let extra = crate::loads::report::analyse(m, run);
    if extra.effort.is_some() {
        effort = extra.effort;
    }
    crate::drives::report_notes(m, settings, &joints, effort.as_ref(), &mut couplings);
    let linkage = crate::linkages::analyse(m, run, &poses, settings);
    let friction = crate::friction::report::analyse(m, run);

    let issues = collisions.len()
        + springs.iter().filter(|s| !s.ok).count()
        + usize::from(!completed)
        + joints.iter().filter(|j| j.limit_hit.is_some()).count()
        + flexures.iter().filter(|f| !f.ok).count()
        + linkage.errors()
        + couplings
            .iter()
            .map(|c| c.notes.iter().filter(|n| n.starts_with("ERROR")).count())
            .sum::<usize>()
        + extra.report.as_ref().map_or(0, |r| r.issues)
        + friction.as_ref().map_or(0, |r| r.issues)
        + warnings.iter().filter(|w| w.starts_with("ERROR")).count();
    Report {
        unit: unit_name(mm).into(),
        bodies: n,
        moving,
        joints,
        dof,
        drives,
        frames: run.frames.len(),
        completed,
        bind,
        couplings,
        collisions,
        tight,
        meshing,
        min_gaps,
        flexures,
        springs,
        effort,
        loads: extra.report,
        events: extra.events,
        friction,
        warnings,
        issues,
        linkage,
    }
}

/// Planetary sets (a ring, a sun and two or more planets): assembly and planet clearance. Each
/// note is attached to the named coupling.
fn planetary_notes(m: &Mechanism, print_gap: f64) -> Vec<(String, String)> {
    use std::collections::BTreeMap;
    let mut out = Vec::new();
    // (body, centre, meta) for every gear coupling end.
    let mut info: BTreeMap<usize, (Vec3, crate::gears::GearMeta)> = BTreeMap::new();
    let mut edges = Vec::new();
    for c in &m.couplings {
        if let (CouplingModel::Rolling { a, b, ca, cb, .. }, Some((ga, gb))) = (&c.model, &c.gears)
        {
            info.insert(*a, (*ca, *ga));
            info.insert(*b, (*cb, *gb));
            edges.push((*a, *b, c.name.clone()));
        }
    }
    let linked = |x: usize, y: usize| {
        edges
            .iter()
            .find(|e| (e.0 == x && e.1 == y) || (e.0 == y && e.1 == x))
    };
    for (&ring, &(rc, rmeta)) in info.iter().filter(|(_, v)| v.1.internal) {
        let planets: Vec<usize> = info
            .keys()
            .copied()
            .filter(|&p| p != ring && linked(p, ring).is_some() && !info[&p].1.internal)
            .collect();
        for &sun in info
            .keys()
            .filter(|&&s| s != ring && !planets.contains(&s) && !info[&s].1.internal)
        {
            let set: Vec<usize> = planets
                .iter()
                .copied()
                .filter(|&p| linked(p, sun).is_some())
                .collect();
            if set.len() < 2 {
                continue;
            }
            let (sc, smeta) = info[&sun];
            let (zs, zr) = (smeta.z as f64, rmeta.z as f64);
            let zp = info[&set[0]].1.z as f64;
            let Some(edge) = linked(set[0], ring) else {
                continue;
            };
            let name = edge.2.clone();
            if (zr - zs - 2.0 * zp).abs() > 0.5 {
                out.push((
                    name.clone(),
                    format!(
                        "ERROR sun {zs} + 2 x planet {zp} != ring {zr}: the planets cannot sit on one circle meshing both"
                    ),
                ));
            }
            // Planet angles about the sun, measured from the first planet.
            let _ = rc;
            let axis = m
                .joints
                .iter()
                .find(|j| j.child == sun || j.child == ring)
                .map(|j| j.axis.normalized());
            let Some(axis) = axis else {
                continue;
            };
            let u0 = info[&set[0]].0 - sc;
            for &p in &set[1..] {
                let up = info[&p].0 - sc;
                let ang = crate::rigid::signed_angle(u0, up, axis).rem_euclid(2.0 * PI);
                let k = (zs + zr) * ang / (2.0 * PI);
                if (k - k.round()).abs() > 0.02 {
                    out.push((
                        name.clone(),
                        format!(
                            "ERROR planet '{}' at {:.1}° from '{}' cannot mesh with the sun and the ring together: (sun + ring) x angle / 360 = {:.2} must be whole",
                            m.bodies[p].name,
                            ang.to_degrees(),
                            m.bodies[set[0]].name,
                            k
                        ),
                    ));
                }
            }
            // Neighbouring planets must clear each other's tips.
            let tip = 0.5 * info[&set[0]].1.m * (zp + 2.0);
            for (i, &p) in set.iter().enumerate() {
                for &q in &set[i + 1..] {
                    let d = (info[&p].0 - info[&q].0).len();
                    if d < 2.0 * tip + print_gap {
                        out.push((
                            name.clone(),
                            format!(
                                "ERROR planets '{}' and '{}' are {:.3} apart; their tips need {:.3}: use fewer or smaller planets",
                                m.bodies[p].name,
                                m.bodies[q].name,
                                d,
                                2.0 * tip + print_gap
                            ),
                        ));
                    }
                }
            }
            out.push((
                name,
                format!(
                    "planetary set: sun {zs}, {} planets of {zp}, ring {zr}; carrier ratio {:.4} with the ring held",
                    set.len(),
                    zs / (zs + zr)
                ),
            ));
        }
    }
    out
}

fn spring_reports(
    m: &Mechanism,
    run: &Run,
    jvals: &[Vec<f64>],
    print_gap: f64,
) -> (Vec<SpringReport>, Option<Effort>) {
    use crate::compliant::{blade_layout, Spiral, Zigzag};
    use crate::decl::SpringShape;
    use crate::mechanism::SpringModel;
    let mm = m.unit_mm;
    let mut out = Vec::new();
    let span = |v: &[f64]| {
        (
            v.iter().copied().fold(f64::INFINITY, f64::min),
            v.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    // Blade slides.
    for (ji, j) in m.joints.iter().enumerate() {
        let JointKind::BladeSlide(b) = &j.kind else {
            continue;
        };
        let (Some(mat), Some(k)) = (materials::find(&b.material), m.flex_stiffness(j)) else {
            continue;
        };
        let vals: Vec<f64> = jvals.iter().map(|v| v[ji] * mm).collect();
        let (lo, hi) = span(&vals);
        let dmax = lo.abs().max(hi.abs());
        let (l, t) = (b.l * mm, b.t * mm);
        let strain = 3.0 * t * dmax / (l * l);
        let safe = mat.strain_limit * l * l / (3.0 * t);
        let (_, _, _, offs) = blade_layout(m, ji, b);
        let mut notes = vec![format!(
            "{} blade(s) {}x{}x{} mm; the stage dips {} mm toward the base at full travel",
            offs.len(),
            fmt(l),
            fmt(t),
            fmt(b.w * mm),
            fmt(0.6 * dmax * dmax / l)
        )];
        if t < 0.4 {
            notes.push("blades thinner than one 0.4 mm extrusion".into());
        }
        let ok = strain <= mat.strain_limit;
        if !ok {
            notes.push(format!(
                "ERROR overstrained: keep travel within ±{} mm, or lengthen the blades to l>={} mm",
                fmt(safe),
                fmt((3.0 * t * dmax / mat.strain_limit).sqrt())
            ));
        }
        out.push(SpringReport {
            name: j.name.clone(),
            kind: "blade slide".into(),
            material: mat.id.into(),
            stiffness: k,
            unit: "mm".into(),
            travel: [lo, hi],
            peak_load: k * dmax,
            strain,
            strain_limit: mat.strain_limit,
            safe,
            ok,
            notes,
        });
    }
    // Printed springs.
    let sv = m.spring_values_along(run.frames.iter().map(|f| f.q.as_slice()));
    for (si, s) in m.springs.iter().enumerate() {
        let Some(mat) = materials::find(&s.decl.material) else {
            continue;
        };
        let vals: Vec<f64> = sv.iter().map(|v| v[si]).collect();
        let (lo, hi) = span(&vals);
        let dmax = lo.abs().max(hi.abs());
        let mut notes = Vec::new();
        let mut ok = true;
        let (t, h) = (s.decl.t, s.decl.h);
        let rep = match (&s.decl.shape, &s.model) {
            (
                SpringShape::Zigzag {
                    at_a,
                    at_b,
                    coils,
                    width,
                    normal,
                },
                SpringModel::Linear { k, l0, .. },
            ) => {
                let Ok(z) = Zigzag::new(*at_a, *at_b, *coils, *width, *normal) else {
                    continue;
                };
                let stress = z.stress_per_n(mm, t, h) * k * dmax * mm;
                let strain = stress / mat.e_mpa;
                let safe = mat.strain_limit * mat.e_mpa / (z.stress_per_n(mm, t, h) * k);
                let pitch = l0 / *coils as f64;
                if pitch - t < print_gap {
                    ok = false;
                    notes.push(format!(
                        "ERROR bends only {} apart for a {} strip: they print fused (need {} clear); use fewer coils or a longer spring",
                        fmt(pitch * mm),
                        fmt(t * mm),
                        fmt(print_gap * mm)
                    ));
                }
                let shortest = l0 + lo;
                if shortest < *coils as f64 * (t + 0.5 * print_gap) {
                    ok = false;
                    notes.push(format!(
                        "ERROR squeezed to {} mm: the bends close up and bottom out",
                        fmt(shortest * mm)
                    ));
                }
                if l0 + hi >= z.straight_len() * 0.98 {
                    ok = false;
                    notes.push(format!(
                        "ERROR stretched to {} mm: the strip pulls straight at {} mm",
                        fmt((l0 + hi) * mm),
                        fmt(z.straight_len() * mm)
                    ));
                }
                notes.push(format!(
                    "{} bends {} mm wide, strip {}x{} mm",
                    coils,
                    fmt(width * mm),
                    fmt(t * mm),
                    fmt(h * mm)
                ));
                SpringReport {
                    name: s.name.clone(),
                    kind: "zigzag spring".into(),
                    material: mat.id.into(),
                    stiffness: *k,
                    unit: "mm".into(),
                    travel: [lo * mm, hi * mm],
                    peak_load: k * dmax * mm,
                    strain,
                    strain_limit: mat.strain_limit,
                    safe,
                    ok,
                    notes,
                }
            }
            (
                SpringShape::Spiral {
                    at,
                    axis,
                    r_in,
                    r_out,
                    turns,
                    start_deg,
                },
                SpringModel::Torsion { k, .. },
            ) => {
                let Ok(sp) = Spiral::new(*at, *axis, *r_in, *r_out, *turns, *start_deg) else {
                    continue;
                };
                let len = sp.arc_len() * mm;
                let tm = t * mm;
                let strain = tm * dmax / (2.0 * len);
                let safe = 2.0 * mat.strain_limit * len / tm;
                if sp.pitch() - t < print_gap {
                    ok = false;
                    notes.push(format!(
                        "ERROR coils only {} mm apart: they print fused (need {} clear)",
                        fmt((sp.pitch() - t) * mm),
                        fmt(print_gap * mm)
                    ));
                }
                notes.push(format!(
                    "{} turns from r {} to {} mm, strip {}x{} mm, {} mm long",
                    fmt(*turns),
                    fmt(r_in * mm),
                    fmt(r_out * mm),
                    fmt(tm),
                    fmt(h * mm),
                    fmt(len)
                ));
                SpringReport {
                    name: s.name.clone(),
                    kind: "spiral spring".into(),
                    material: mat.id.into(),
                    stiffness: k * PI / 180.0,
                    unit: "deg".into(),
                    travel: [lo.to_degrees(), hi.to_degrees()],
                    peak_load: k * dmax,
                    strain,
                    strain_limit: mat.strain_limit,
                    safe: safe.to_degrees(),
                    ok,
                    notes,
                }
            }
            (SpringShape::Bistable { .. }, SpringModel::Bistable(b)) => {
                crate::printed::bistable::report(m, s, b, mat, (lo, hi), print_gap)
            }
            _ => continue,
        };
        out.push(rep);
    }
    for r in &mut out {
        if r.strain > r.strain_limit && !r.notes.iter().any(|n| n.starts_with("ERROR overstrained"))
        {
            r.ok = false;
            r.notes.push(format!(
                "ERROR overstrained: {:.2}% strain over the {:.1}% limit; keep within ±{}{}",
                r.strain * 100.0,
                r.strain_limit * 100.0,
                fmt(r.safe),
                if r.unit == "deg" { "°" } else { " mm" }
            ));
        }
    }

    // Input effort along the first moving drive.
    let effort = (m.has_energy() && run.frames.len() >= 3)
        .then(|| {
            let d = m.drives.iter().find(|d| (d.hi - d.lo).abs() > 1e-12)?;
            let j = &m.joints[d.joint];
            let e: Vec<f64> = jvals
                .iter()
                .zip(&sv)
                .map(|(v, s)| m.energy_at(v, s))
                .collect();
            let x: Vec<f64> = run.frames.iter().map(|f| f.q[d.var]).collect();
            let scale = if j.kind.is_angular() { 1.0 } else { mm };
            let mut peak = (0.0f64, x[0]);
            for k in 0..e.len() {
                let (a, b) = (k.saturating_sub(1), (k + 1).min(e.len() - 1));
                let dx = (x[b] - x[a]) * scale;
                if dx.abs() < 1e-15 {
                    continue;
                }
                let f = (e[b] - e[a]) / dx;
                if f.abs() > peak.0.abs() {
                    peak = (f, x[k]);
                }
            }
            Some(Effort {
                drive: j.name.clone(),
                unit: if j.kind.is_angular() { "N·mm" } else { "N" }.into(),
                peak: peak.0,
                at: j.to_user(peak.1),
                stored_end: *e.last()?,
                stored_peak: e.iter().copied().fold(0.0, f64::max),
            })
        })
        .flatten();
    (out, effort)
}

fn unit_name(mm: f64) -> &'static str {
    match mm {
        x if (x - 1.0).abs() < 1e-12 => "mm",
        x if (x - 10.0).abs() < 1e-12 => "cm",
        x if (x - 1000.0).abs() < 1e-9 => "m",
        x if (x - 25.4).abs() < 1e-9 => "in",
        _ => "units",
    }
}

fn gear_notes(
    notes: &mut Vec<String>,
    ga: &crate::gears::GearMeta,
    gb: &crate::gears::GearMeta,
    d: f64,
    mm: f64,
    x: (f64, f64),
) {
    let (za, zb) = (ga.z as f64, gb.z as f64);
    notes.push(format!("teeth {}:{}", ga.z, gb.z));
    let internal = ga.internal || gb.internal;
    let m = if ga.m > 0.0 { ga.m } else { gb.m };
    if ga.m > 0.0 && gb.m > 0.0 && (ga.m - gb.m).abs() > 1e-6 {
        notes.push(format!(
            "ERROR modules differ ({} vs {}): the teeth cannot mesh",
            fmt(ga.m),
            fmt(gb.m)
        ));
        return;
    }
    if (ga.pa_deg - gb.pa_deg).abs() > 1e-6 {
        notes.push(format!(
            "ERROR pressure angles differ ({}° vs {}°)",
            fmt(ga.pa_deg),
            fmt(gb.pa_deg)
        ));
    }
    if m <= 0.0 {
        return;
    }
    let ideal = crate::drives::shift::working_cd(za, zb, m, ga.pa_deg, x.0, x.1, internal);
    let err = d - ideal;
    if err.abs() > 0.25 * m {
        notes.push(format!(
            "ERROR centre distance {} vs {} for these gears ({}{}): the teeth {}",
            fmt(d),
            fmt(ideal),
            if err > 0.0 { "+" } else { "" },
            fmt(err),
            if err > 0.0 { "barely engage" } else { "jam" }
        ));
    } else if err.abs() > 0.02 * m {
        notes.push(format!(
            "centre distance off by {} (adds or removes backlash)",
            fmt(err)
        ));
    }
    let alpha = ga.pa_deg.to_radians();
    let (r1, r2) = (0.5 * m * za, 0.5 * m * zb);
    let (rb1, rb2) = (r1 * alpha.cos(), r2 * alpha.cos());
    let pb = PI * m * alpha.cos();
    // Operating pressure angle at the actual distance (the working angle for shifted pairs).
    let base_sum = if internal { (rb2 - rb1).abs() } else { rb1 + rb2 };
    let alpha_w = if d > base_sum { (base_sum / d).acos() } else { alpha };
    let eps = if internal {
        let (rp, rr, rbp, rbr, xp, xr) = if ga.internal {
            (r2, r1, rb2, rb1, x.1, x.0)
        } else {
            (r1, r2, rb1, rb2, x.0, x.1)
        };
        let ra_p = rp + (1.0 + xp) * m;
        let ra_r = rr - (1.0 - xr) * m;
        ((ra_p * ra_p - rbp * rbp).max(0.0).sqrt() - (ra_r * ra_r - rbr * rbr).max(0.0).sqrt()
            + d * alpha_w.sin())
            / pb
    } else {
        let (ra1, ra2) = (r1 + (1.0 + x.0) * m, r2 + (1.0 + x.1) * m);
        ((ra1 * ra1 - rb1 * rb1).max(0.0).sqrt() + (ra2 * ra2 - rb2 * rb2).max(0.0).sqrt()
            - d * alpha_w.sin())
            / pb
    };
    notes.push(format!("contact ratio {}", fmt(eps)));
    if eps < 1.1 {
        notes.push("ERROR contact ratio below 1.1: the drive will knock or skip".into());
    } else if eps < 1.2 {
        notes.push("contact ratio below 1.2: rough running".into());
    }
    let z_min = 2.0 / alpha.sin().powi(2);
    for (g, xg) in [(ga, x.0), (gb, x.1)] {
        let x_min = crate::drives::shift::min_shift(g.z as f64, g.pa_deg);
        if !g.internal && (g.z as f64) < z_min.floor() && xg < x_min - 1e-9 {
            notes.push(format!(
                "{} teeth < {} at {}°: undercut (weaker root; the profile here is clipped, not undercut-generated); shift={} or more avoids it",
                g.z,
                z_min.floor(),
                fmt(g.pa_deg),
                fmt((x_min * 100.0).ceil() / 100.0)
            ));
        }
    }
    if internal && (za - zb).abs() < 10.0 {
        notes.push("ERROR ring and pinion differ by < 10 teeth: tip interference".into());
    }
    if m * mm < 0.8 {
        notes.push(format!(
            "module {} mm is fine for FDM; 1–2 mm prints best",
            fmt(m * mm)
        ));
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "plain numbers from one call site"
)]
fn belt_notes(
    notes: &mut Vec<String>,
    m: &Mechanism,
    a: usize,
    b: usize,
    r1: f64,
    r2: f64,
    c: f64,
    crossed: bool,
    mm: f64,
) {
    let len = if crossed {
        pulley::crossed_belt_length(r1, r2, c)
    } else {
        pulley::open_belt_length(r1, r2, c)
    };
    notes.push(format!("belt length {} ({} mm)", fmt(len), fmt(len * mm)));
    let small = r1.min(r2);
    let wrap = if crossed {
        PI + 2.0 * ((r1 + r2) / c).clamp(-1.0, 1.0).asin()
    } else {
        PI - 2.0 * ((r1 - r2).abs() / c).clamp(-1.0, 1.0).asin()
    };
    notes.push(format!(
        "wrap on the small pulley {}°",
        fmt(wrap.to_degrees())
    ));
    let tags_a = pulley::pulley_tags(&m.bodies[a].mesh);
    let tags_b = pulley::pulley_tags(&m.bodies[b].mesh);
    let gt2 = tags_a.iter().chain(&tags_b).any(|t| t.0 == "gt2");
    if gt2 {
        let lmm = len * mm;
        let teeth = (lmm / 2.0).round();
        let target = teeth * 2.0 / mm;
        // Centre distance for the nearest closed GT2 loop, by bisection.
        let (mut lo, mut hi) = ((r1 + r2) * 1.0001, c * 3.0 + 1.0);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            let l = if crossed {
                pulley::crossed_belt_length(r1, r2, mid)
            } else {
                pulley::open_belt_length(r1, r2, mid)
            };
            if l < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        notes.push(format!(
            "nearest GT2 loop {} mm ({} teeth) at centre distance {}",
            fmt(teeth * 2.0),
            teeth,
            fmt(0.5 * (lo + hi))
        ));
        let z_small = 2.0 * PI * small * mm / 2.0;
        let in_mesh = z_small * wrap / (2.0 * PI);
        if in_mesh < 6.0 {
            notes.push(format!(
                "only {} teeth in mesh on the small pulley (want >= 6)",
                fmt(in_mesh)
            ));
        }
    }
    let kinds: Vec<String> = tags_a.iter().chain(&tags_b).map(|t| t.0.clone()).collect();
    notes.extend(pulley::profile_notes(&kinds, r1, r2, c, crossed, wrap, mm));
    if let Some(chain) = kinds
        .iter()
        .find_map(|k| crate::hardware::chain_notes(k, r1, r2, c, mm))
    {
        notes.extend(chain);
    }
    if c < 1.5 * (r1 + r2) {
        notes.push("pulleys nearly touch: leave room for the belt".into());
    }
}

impl Report {
    /// Plain-text summary in Sculta's terse report style.
    pub fn text(&self) -> String {
        let mut o = String::new();
        let verdict = if self.issues == 0 { "OK" } else { "ISSUES" };
        o.push_str(&format!(
            "MECH {verdict}: {} parts ({} moving), {} joints, {} DOF, {} drive(s), {} poses\n",
            self.bodies,
            self.moving.len(),
            self.joints.len(),
            self.dof,
            self.drives.len(),
            self.frames
        ));
        for j in &self.joints {
            let range = j
                .range
                .map(|r| format!(" range {}..{}", fmt(r[0]), fmt(r[1])))
                .unwrap_or_default();
            let travel = j
                .travel
                .map(|t| {
                    format!(
                        " travel {}..{}{}",
                        fmt(t[0]),
                        fmt(t[1]),
                        if j.unit == "deg" { "°" } else { "" }
                    )
                })
                .unwrap_or_default();
            let lim = j
                .limit_hit
                .as_ref()
                .map(|l| format!("  LIMIT {l}"))
                .unwrap_or_default();
            let rate = match (j.per_drive, j.rate_range) {
                (Some(r), Some([lo, hi])) if !self.drives.contains(&j.name) => format!(
                    " ({}x drive on average, {}..{}x along the way)",
                    fmt(r),
                    fmt(lo),
                    fmt(hi)
                ),
                (Some(r), None) if !self.drives.contains(&j.name) && r.abs() > 1e-9 => {
                    format!(" ({}x drive)", fmt(r))
                }
                _ => String::new(),
            };
            o.push_str(&format!(
                "  joint {} {} {}->{} [{}]{range}{travel}{rate}{lim}\n",
                j.name, j.kind, j.parent, j.child, j.role
            ));
        }
        match &self.bind {
            Some(b) => o.push_str(&format!("  BIND {b}\n")),
            None if self.completed => o.push_str("  motion: full drive path solved\n"),
            None => {}
        }
        for c in &self.couplings {
            let pair = format!("{}~{}", c.a, c.b);
            let label = if c.name == pair {
                pair
            } else {
                format!("{} ({pair})", c.name)
            };
            o.push_str(&format!("  {} {label}: {}\n", c.kind, c.ratio));
            for n in &c.notes {
                o.push_str(&format!("    {n}\n"));
            }
        }
        for c in &self.collisions {
            match c.at {
                Some(at) => o.push_str(&format!(
                    "  COLLIDE {} x {} at drive {} near [{},{},{}]\n",
                    c.a,
                    c.b,
                    fmt(at),
                    fmt(c.point[0]),
                    fmt(c.point[1]),
                    fmt(c.point[2])
                )),
                None => o.push_str(&format!(
                    "  OVERLAP {} x {} in the modelled pose near [{},{},{}] (they would print fused)\n",
                    c.a,
                    c.b,
                    fmt(c.point[0]),
                    fmt(c.point[1]),
                    fmt(c.point[2])
                )),
            }
        }
        if !self.tight.is_empty() {
            let list: Vec<String> = self
                .tight
                .iter()
                .map(|g| format!("{} x {} {}", g.a, g.b, fmt(g.min)))
                .collect();
            o.push_str(&format!(
                "  tight (closer than the print clearance; they fuse if printed in place, fine if printed apart): {}\n",
                list.join("; ")
            ));
        }
        if !self.meshing.is_empty() {
            let list: Vec<String> = self
                .meshing
                .iter()
                .map(|g| format!("{} x {} {}", g.a, g.b, fmt(g.min)))
                .collect();
            o.push_str(&format!(
                "  meshing gaps (backlash; print these parts apart, or raise backlash to print in place): {}\n",
                list.join("; ")
            ));
        }
        if !self.min_gaps.is_empty() {
            let list: Vec<String> = self
                .min_gaps
                .iter()
                .take(4)
                .map(|g| format!("{} x {} {} at {}", g.a, g.b, fmt(g.min), fmt(g.at)))
                .collect();
            o.push_str(&format!("  closest moving gaps: {}\n", list.join("; ")));
        }
        for f in &self.flexures {
            o.push_str(&format!(
                "  flexure {} ({}): bends ±{}°, strain {:.2}% (limit {:.1}%), {} MPa, {} N·mm, safe ±{}° {}\n",
                f.joint,
                f.material,
                fmt(f.max_angle_deg),
                f.strain * 100.0,
                f.strain_limit * 100.0,
                fmt(f.stress_mpa),
                fmt(f.torque_nmm),
                fmt(f.safe_angle_deg),
                if f.ok { "OK" } else { "OVERSTRAINED" }
            ));
            if let Some(a) = &f.advice {
                o.push_str(&format!("    {a}\n"));
            }
        }
        for r in &self.springs {
            let (u, lu) = if r.unit == "deg" {
                ("°", "N·mm")
            } else {
                (" mm", "N")
            };
            o.push_str(&format!(
                "  {} {} ({}): {} {}/{}, travel {}..{}{}, peak {} {}, strain {:.2}% (limit {:.1}%), safe ±{}{} {}\n",
                r.kind,
                r.name,
                r.material,
                fmt(r.stiffness),
                lu,
                if r.unit == "deg" { "°" } else { "mm" },
                fmt(r.travel[0]),
                fmt(r.travel[1]),
                u,
                fmt(r.peak_load),
                lu,
                r.strain * 100.0,
                r.strain_limit * 100.0,
                fmt(r.safe),
                u,
                if r.ok { "OK" } else { "PROBLEM" }
            ));
            for n in &r.notes {
                o.push_str(&format!("    {n}\n"));
            }
        }
        // With loads, crate::loads::report writes the effort line instead.
        let loaded = self.loads.as_ref().is_some_and(|l| !l.drives.is_empty());
        if let (Some(e), false) = (&self.effort, loaded) {
            o.push_str(&format!(
                "  effort to drive {}: up to {} {} (at {}), stored energy {} N·mm at the end (peak {})\n",
                e.drive,
                fmt(e.peak.abs()),
                e.unit,
                fmt(e.at),
                fmt(e.stored_end),
                fmt(e.stored_peak)
            ));
        }
        crate::loads::report::write(self.loads.as_ref(), &self.events, &mut o);
        crate::friction::report::write(self.friction.as_ref(), &mut o);
        o.push_str(&self.linkage.text());
        for w in &self.warnings {
            if w.starts_with("ERROR") {
                o.push_str(&format!("  {w}\n"));
            } else {
                o.push_str(&format!("  note: {w}\n"));
            }
        }
        o
    }
}
