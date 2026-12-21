//! What `check` says about friction: the pair in use, each drive's effort with and without
//! friction, efficiency, whether the loads back-drive the mechanism, the joints and meshes that
//! rub most, and jams.

use super::model::{Friction, JointGeom, MeshKind};
use super::statics::{self, Elem, RunResult};
use super::table;
use crate::mechanism::{Mechanism, Run};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct HoldCheck {
    /// Drive value, user units.
    pub x: f64,
    /// Static friction holds the loads with the drive released.
    pub holds: bool,
    /// Holds: the push needed to back-drive it anyway. Back-drives: the effort needed to hold.
    pub effort: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct DriveFriction {
    pub drive: String,
    pub unit: String,
    /// Largest push and hold-back with friction: [value, drive value].
    pub push: Option<[f64; 2]>,
    pub hold: Option<[f64; 2]>,
    /// The same without friction.
    pub push_ideal: Option<[f64; 2]>,
    pub hold_ideal: Option<[f64; 2]>,
    /// Work out over work in across the run (when the drive does the work).
    pub efficiency: Option<f64>,
    pub end: Option<HoldCheck>,
    pub worst: Option<HoldCheck>,
}

#[derive(Debug, Clone, Serialize)]
pub struct ElementFriction {
    pub name: String,
    pub kind: String,
    /// Peak normal load, N.
    pub load: f64,
    /// Peak friction (N·mm turning, N sliding).
    pub friction: f64,
    pub unit: String,
    /// Share of the friction losses over the run, 0..1.
    pub share: f64,
    pub mu: f64,
    pub pair: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct MeshFriction {
    pub name: String,
    pub kind: String,
    /// Efficiency driven from a (the worm or screw).
    pub efficiency: f64,
    /// Driven back from b (the wheel or nut); at or below zero it self-locks.
    pub back: Option<f64>,
    pub self_locking: Option<bool>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FrictionReport {
    pub pair: String,
    pub mu: f64,
    pub mu_static: f64,
    pub lubricated: bool,
    pub source: String,
    pub drives: Vec<DriveFriction>,
    pub elements: Vec<ElementFriction>,
    pub meshes: Vec<MeshFriction>,
    pub jams: Vec<String>,
    pub notes: Vec<String>,
    pub issues: usize,
    pub lines: Vec<String>,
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

fn sig(x: f64) -> String {
    let a = x.abs();
    let s = if a >= 1e5 {
        return format!("{x:.3e}");
    } else if a >= 100.0 {
        format!("{x:.0}")
    } else if a >= 10.0 {
        format!("{x:.1}")
    } else if a >= 1.0 {
        format!("{x:.2}")
    } else {
        format!("{x:.3}")
    };
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        &s
    };
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

fn pct(x: f64) -> String {
    format!("{:.0}%", 100.0 * x)
}

fn elem_name(m: &Mechanism, fr: &Friction, e: Elem) -> (String, String) {
    match e {
        Elem::Joint(i) => {
            let j = &m.joints[fr.joints[i].joint];
            (j.name.clone(), j.kind.label().to_string())
        }
        Elem::Coupling(i) => {
            let c = &m.couplings[fr.couplings[i].coupling];
            let k = match &fr.couplings[i].kind {
                MeshKind::Spur { .. } => "gear mesh",
                MeshKind::Bevel { .. } => "bevel mesh",
                MeshKind::Skew { worm: Some(_), .. } => "worm mesh",
                MeshKind::Skew { .. } => "crossed helical mesh",
                MeshKind::Rack { .. } => "rack mesh",
                MeshKind::Screw { .. } => "screw thread",
                MeshKind::Cam { .. } => "cam contact",
                MeshKind::Ideal => "coupling",
            };
            (c.name.clone(), k.to_string())
        }
        Elem::Slot(i) => (
            m.extras.slots[fr.slots[i].slot].name.clone(),
            "slot".to_string(),
        ),
    }
}

fn elem_coeffs(fr: &Friction, e: Elem) -> &table::Coeffs {
    match e {
        Elem::Joint(i) => &fr.joints[i].c,
        Elem::Coupling(i) => &fr.couplings[i].c,
        Elem::Slot(i) => &fr.slots[i].c,
    }
}

/// Screw-like meshes: (lead angle, normal flank angle).
fn screw_angles(cf: &super::model::CouplingFriction) -> Option<(f64, f64)> {
    match &cf.kind {
        MeshKind::Screw {
            lead_angle,
            alpha_n,
            ..
        } => Some((*lead_angle, *alpha_n)),
        MeshKind::Skew {
            worm: Some((_, g)),
            alpha_n,
            ..
        } => Some((*g, *alpha_n)),
        _ => None,
    }
}

/// Mesh efficiencies with the kinetic coefficient.
fn mesh(m: &Mechanism, cf: &super::model::CouplingFriction) -> Option<MeshFriction> {
    let mu = cf.c.mu_k;
    let c = &m.couplings[cf.coupling];
    let (kind, eff, back) = match &cf.kind {
        MeshKind::Spur {
            internal, helix, z, ..
        } => (
            "gear mesh",
            table::spur_efficiency(mu, z.0, z.1, *internal, *helix),
            None,
        ),
        MeshKind::Bevel { delta, z, .. } => (
            "bevel mesh",
            table::bevel_efficiency(mu, z.0, z.1, delta.0, delta.1),
            None,
        ),
        MeshKind::Rack { z, .. } => (
            "rack mesh",
            table::spur_efficiency(mu, *z, f64::INFINITY, false, 0.0),
            None,
        ),
        MeshKind::Skew { .. } | MeshKind::Screw { .. } => match screw_angles(cf) {
            Some((g, an)) => {
                let (f, b) = table::screw_efficiency(mu, g, an);
                (
                    if matches!(cf.kind, MeshKind::Screw { .. }) {
                        "lead screw"
                    } else {
                        "worm"
                    },
                    f,
                    Some(b),
                )
            }
            None => return None,
        },
        _ => return None,
    };
    Some(MeshFriction {
        name: c.name.clone(),
        kind: kind.to_string(),
        efficiency: eff,
        back,
        self_locking: back.map(|b| b <= 0.0),
    })
}

/// The worm note `check` prints, rewritten for the pair in use (None: leave the note as it is).
pub fn coupling_note(m: &Mechanism, ci: usize, note: &str) -> Option<String> {
    let fr = m.friction.as_ref()?;
    if !note.starts_with("lead angle ") {
        return None;
    }
    let cf = fr.couplings.iter().find(|c| c.coupling == ci)?;
    let (g, an) = screw_angles(cf)?;
    let head = note.split("; ").next().unwrap_or(note);
    let mu = cf.c.mu_s;
    let (f, _) = table::screw_efficiency(cf.c.mu_k, g, an);
    let (_, b) = table::screw_efficiency(mu, g, an);
    let lock = (mu / an.cos()).atan().to_degrees();
    Some(format!(
        "{head}; with {} μ {}: {} efficient driving the worm; {}",
        cf.c.pair,
        fmt(cf.c.mu_k),
        pct(f.max(0.0)),
        if b <= 0.0 {
            format!(
                "self-locking: the wheel cannot drive the worm (friction angle {}° > lead angle)",
                fmt(lock)
            )
        } else {
            format!(
                "back-drives ({} efficient from the wheel; it would lock below a {}° lead): add a brake if the load must hold",
                pct(b),
                fmt(lock)
            )
        }
    ))
}

/// Advice for a jam whose dominant element is `e`.
fn jam_advice(m: &Mechanism, fr: &Friction, e: Elem, st: &statics::ElemState) -> String {
    let c = elem_coeffs(fr, e);
    let mu = c.mu_k;
    match e {
        Elem::Joint(i) => {
            let jf = &fr.joints[i];
            let j = &m.joints[jf.joint];
            match &jf.geom {
                JointGeom::Slide { .. } => {
                    let (len, arm) = st.guide.unwrap_or((0.0, 0.0));
                    format!(
                        "slider {}: the force acts {} mm off the guide's centre line; with μ {} the guide jams beyond L/(2μ) = {} mm; lengthen the guide (now {} mm) or move the push point",
                        j.name,
                        fmt(arm),
                        fmt(mu),
                        fmt(len / (2.0 * mu)),
                        fmt(len)
                    )
                }
                JointGeom::Pin { r, .. } => format!(
                    "{} {}: its pin (radius {} mm) rubs harder than the lever arms can turn it (friction circle μr = {} mm); use a smaller pin, a longer lever or a bearing",
                    j.kind.label(),
                    j.name,
                    fmt(r * m.unit_mm),
                    fmt(mu * r * m.unit_mm)
                ),
                _ => format!(
                    "{} {}: friction in the joint outgrows the drive; grease it or reduce the load on it",
                    j.kind.label(),
                    j.name
                ),
            }
        }
        Elem::Coupling(i) => {
            let cf = &fr.couplings[i];
            let name = &m.couplings[cf.coupling].name;
            match (&cf.kind, screw_angles(cf)) {
                (_, Some((g, an))) => {
                    let lock = (mu / an.cos()).atan();
                    if g < lock {
                        format!(
                            "{name}: self-locking (lead angle {}° under the friction angle {}°): it cannot be driven from the {}; drive the {} instead, or use a steeper lead (more starts)",
                            fmt(g.to_degrees()),
                            fmt(lock.to_degrees()),
                            if matches!(cf.kind, MeshKind::Screw { .. }) { "nut" } else { "wheel" },
                            if matches!(cf.kind, MeshKind::Screw { .. }) { "screw" } else { "worm" },
                        )
                    } else {
                        format!(
                            "{name}: the lead angle {}° is too steep for μ {}: the thread wedges (μ tan λ ≥ cos αn); use a shallower lead or grease it",
                            fmt(g.to_degrees()),
                            fmt(mu)
                        )
                    }
                }
                (MeshKind::Cam { .. }, _) => format!(
                    "{name}: the follower jams against the cam: the pressure angle is too steep for the follower's guide; keep the pressure angle under 30°, lengthen the guide, or put the roller on its own pin"
                ),
                _ => format!("{name}: the mesh losses outgrow the drive"),
            }
        }
        Elem::Slot(i) => format!(
            "slot {}: the pin wedges in the slot (friction angle {}°); turn the slot to meet the push less steeply or grease it",
            m.extras.slots[fr.slots[i].slot].name,
            fmt(mu.atan().to_degrees())
        ),
    }
}

pub fn analyse(m: &Mechanism, run: &Run) -> Option<FrictionReport> {
    let fr = m.friction.as_ref()?;
    let base = fr
        .forced
        .clone()
        .or_else(|| fr.joints.first().map(|j| j.c.clone()))
        .or_else(|| fr.couplings.first().map(|c| c.c.clone()))
        .unwrap_or_else(|| table::pair_of("pla", "pla", fr.decl.lubricated));
    let mut lines = Vec::new();
    let mut notes = fr.notes.clone();
    for j in fr.joints.iter().filter(|j| j.c.mu_k > 0.0) {
        notes.extend(j.notes.iter().cloned());
    }
    for c in &fr.couplings {
        notes.extend(c.notes.iter().cloned());
    }
    let pair_text = |c: &table::Coeffs| {
        format!(
            "{} μ {} (static {}){}",
            c.pair,
            fmt(c.mu_k),
            fmt(c.mu_s),
            match &c.stand_in {
                Some(w) => format!(" standing in for {w}"),
                None => String::new(),
            }
        )
    };
    let mut pairs: Vec<String> = fr.pairs.iter().map(pair_text).collect();
    if pairs.is_empty() {
        pairs.push(pair_text(&base));
    }
    lines.push(format!(
        "  friction: {}{}; {}",
        pairs.join(", "),
        if fr.decl.lubricated {
            ", greased"
        } else {
            ", dry"
        },
        if base.source.contains("provisional") {
            "coefficients are provisional placeholders".to_string()
        } else {
            format!("source: {}", base.source)
        }
    ));
    if !fr.overrides.is_empty() {
        lines.push(format!(
            "  own mu= on {}",
            fr.overrides
                .iter()
                .map(|(n, mu)| format!("{n} {}", fmt(*mu)))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    let mut meshes = Vec::new();
    for cf in &fr.couplings {
        if let Some(mf) = mesh(m, cf) {
            let line = match mf.back {
                Some(b) => format!(
                    "  {} {}: {} efficient driving; {}",
                    mf.kind,
                    mf.name,
                    pct(mf.efficiency.max(0.0)),
                    if b <= 0.0 {
                        "self-locking (cannot be driven back)".to_string()
                    } else {
                        format!("driven back {}", pct(b))
                    }
                ),
                None => format!(
                    "  {} {}: {} efficient",
                    mf.kind,
                    mf.name,
                    pct(mf.efficiency)
                ),
            };
            lines.push(line);
            meshes.push(mf);
        }
    }
    let empty = FrictionReport {
        pair: base.pair.clone(),
        mu: base.mu_k,
        mu_static: base.mu_s,
        lubricated: base.lubricated,
        source: base.source.to_string(),
        drives: Vec::new(),
        elements: Vec::new(),
        meshes: meshes.clone(),
        jams: Vec::new(),
        notes: notes.clone(),
        issues: 0,
        lines: Vec::new(),
    };
    if !m.has_loads() {
        lines.push(
            "  friction has nothing to act on: no loads. Add gravity() or torque(output, ...) to see what it costs"
                .into(),
        );
        for n in &notes {
            lines.push(format!("  note: {n}"));
        }
        return Some(FrictionReport { lines, ..empty });
    }
    if run.frames.len() < 2 || m.drives.is_empty() {
        for n in &notes {
            lines.push(format!("  note: {n}"));
        }
        return Some(FrictionReport { lines, ..empty });
    }
    let Some(res) = statics::run(m, run) else {
        return Some(FrictionReport { lines, ..empty });
    };
    let mut drives = Vec::new();
    let mut jams = Vec::new();
    for (di, d) in m.drives.iter().enumerate() {
        if (d.hi - d.lo).abs() < 1e-12 {
            continue;
        }
        let j = &m.joints[d.joint];
        let unit = if j.kind.is_angular() { "N·mm" } else { "N" };
        let at = |x: f64| format!("{}={}{}", j.name, fmt(x), j.unit_label());
        let xs: Vec<f64> = res
            .poses
            .iter()
            .zip(&run.frames)
            .map(|(_, f)| j.to_user(f.q[d.var]))
            .collect();
        let peaks = |vals: &[(f64, f64, f64)]| {
            let mut push: Option<[f64; 2]> = None;
            let mut hold: Option<[f64; 2]> = None;
            for &(e, dir, x) in vals {
                let a = e * dir;
                if a > 0.0 && push.is_none_or(|[v, _]| a > v) {
                    push = Some([a, x]);
                }
                if a < 0.0 && hold.is_none_or(|[v, _]| -a > v) {
                    hold = Some([-a, x]);
                }
            }
            (push, hold)
        };
        let dirs: Vec<f64> = res.poses.iter().map(|p| p.xdot[di].signum()).collect();
        let with: Vec<(f64, f64, f64)> = res
            .poses
            .iter()
            .zip(&dirs)
            .zip(&xs)
            .filter(|((p, _), _)| p.jam.is_none())
            .map(|((p, dr), x)| (p.e[di], *dr, *x))
            .collect();
        let ideal: Vec<(f64, f64, f64)> = res
            .poses
            .iter()
            .zip(&dirs)
            .zip(&xs)
            .map(|((p, dr), x)| (p.e0[di], *dr, *x))
            .collect();
        let tiny = 1e-6
            * ideal
                .iter()
                .chain(&with)
                .map(|v| v.0.abs())
                .fold(0.0, f64::max)
            + 1e-12;
        let clean = |v: Vec<(f64, f64, f64)>| -> Vec<(f64, f64, f64)> {
            v.into_iter().filter(|x| x.0.abs() > tiny).collect()
        };
        let (push, hold) = peaks(&clean(with.clone()));
        let (push0, hold0) = peaks(&clean(ideal.clone()));
        // Work along the run (trapezoids in the drive's own units).
        let mut w0 = 0.0;
        let mut wf = 0.0;
        let qx: Vec<f64> = run.frames.iter().map(|f| f.q[d.var]).collect();
        for k in 1..res.poses.len() {
            let dx = qx[k] - qx[k - 1];
            let (a, b) = (&res.poses[k - 1], &res.poses[k]);
            w0 += 0.5 * (a.e0[di] + b.e0[di]) * dx;
            wf += 0.5 * (a.e[di] + b.e[di]) * dx;
        }
        let efficiency = (w0 > tiny * (qx[qx.len() - 1] - qx[0]).abs()
            && wf > 0.0
            && res.poses.iter().all(|p| p.jam.is_none()))
        .then(|| (w0 / wf).min(1.0));
        // Holding with the drive released.
        let check = |k: usize| -> Option<HoldCheck> {
            let (back, e, jammed) = res.poses[k].hold[di]?;
            let along = e * back;
            Some(HoldCheck {
                x: xs[k],
                holds: jammed || along >= 0.0,
                effort: if jammed { f64::INFINITY } else { along.abs() },
            })
        };
        let end = check(res.poses.len() - 1);
        let mut worst: Option<HoldCheck> = None;
        for k in 0..res.poses.len() {
            let Some(h) = check(k) else { continue };
            worst = match worst {
                None => Some(h),
                Some(w) => {
                    let score = |h: &HoldCheck| if h.holds { -h.effort } else { h.effort };
                    if score(&h) > score(&w) {
                        Some(h)
                    } else {
                        Some(w)
                    }
                }
            };
        }
        // Jams.
        let mut jammed_at = None;
        for (k, p) in res.poses.iter().enumerate() {
            if let Some(e) = p.jam {
                let idx = res.elems.iter().position(|x| *x == e).unwrap_or(0);
                let st = p.elems.get(idx).copied().unwrap_or_default();
                jammed_at = Some((xs[k], jam_advice(m, fr, e, &st)));
                break;
            }
        }
        let mut parts = Vec::new();
        let both = |w: Option<[f64; 2]>, i: Option<[f64; 2]>, what: &str| -> Option<String> {
            let w = w?;
            Some(format!(
                "must {what} up to {} {unit} (at {}; {} without friction)",
                sig(w[0]),
                at(w[1]),
                i.map(|i| format!("{} {unit}", sig(i[0])))
                    .unwrap_or_else(|| "none".into())
            ))
        };
        if let Some(s) = both(push, push0, "push") {
            parts.push(s);
        }
        if let Some(s) = both(hold, hold0, "hold back") {
            parts.push(s);
        }
        if parts.is_empty() {
            parts.push("needs no effort".into());
        }
        if let Some(e) = efficiency {
            parts.push(format!("efficiency over the run {}", pct(e)));
        }
        lines.push(format!(
            "  effort on {} with friction: {}",
            j.name,
            parts.join("; ")
        ));
        let hold_text = |h: &HoldCheck| -> String {
            if h.holds {
                if h.effort.is_finite() {
                    format!(
                        "holds by friction (it takes {} {unit} to drive it back)",
                        sig(h.effort)
                    )
                } else {
                    "holds by friction (it cannot be driven back)".to_string()
                }
            } else {
                format!("back-drives: needs {} {unit} to hold", sig(h.effort))
            }
        };
        match (&end, &worst) {
            (Some(e), Some(w)) => {
                let mut s = format!(
                    "  with the drive released at the end ({}): {}",
                    at(e.x),
                    hold_text(e)
                );
                if (w.x - e.x).abs() > 1e-9
                    && ((!w.holds && w.effort > 1.02 * e.effort)
                        || (w.holds && w.effort < 0.98 * e.effort)
                        || (!w.holds && e.holds))
                {
                    s.push_str(&format!("; worst at {}: {}", at(w.x), hold_text(w)));
                }
                lines.push(s);
            }
            (None, Some(w)) => lines.push(format!(
                "  with the drive released: worst at {}: {}",
                at(w.x),
                hold_text(w)
            )),
            _ => lines.push("  with the drive released: nothing pushes it back".into()),
        }
        if let Some((x, advice)) = &jammed_at {
            let s = format!("ERROR jams at {}: {advice}", at(*x));
            lines.push(format!("  {s}"));
            jams.push(s);
        }
        drives.push(DriveFriction {
            drive: j.name.clone(),
            unit: unit.to_string(),
            push,
            hold,
            push_ideal: push0,
            hold_ideal: hold0,
            efficiency,
            end,
            worst,
        });
    }
    // Elements that rub most.
    let total: f64 = res
        .elems
        .iter()
        .enumerate()
        .map(|(i, _)| work(&res, i))
        .sum();
    let mut elements: Vec<ElementFriction> = res
        .elems
        .iter()
        .enumerate()
        .map(|(i, &e)| {
            let (name, kind) = elem_name(m, fr, e);
            let load = res
                .poses
                .iter()
                .map(|p| p.elems[i].normal)
                .fold(0.0, f64::max);
            let friction = res
                .poses
                .iter()
                .map(|p| p.elems[i].friction)
                .fold(0.0, f64::max);
            let unit = match e {
                Elem::Joint(k) => {
                    if matches!(fr.joints[k].geom, JointGeom::Slide { .. }) {
                        "N"
                    } else {
                        "N·mm"
                    }
                }
                Elem::Coupling(_) | Elem::Slot(_) => "N",
            };
            let c = elem_coeffs(fr, e);
            ElementFriction {
                name,
                kind,
                load,
                friction,
                unit: unit.to_string(),
                share: if total > 0.0 {
                    work(&res, i) / total
                } else {
                    0.0
                },
                mu: c.mu_k,
                pair: c.pair.clone(),
            }
        })
        .collect();
    elements.sort_by(|a, b| b.share.total_cmp(&a.share));
    let top: Vec<String> = elements
        .iter()
        .filter(|e| e.share >= 0.005)
        .take(4)
        .map(|e| {
            format!(
                "{} ({}) {} of losses, load up to {} N, friction up to {} {}",
                e.name,
                e.kind,
                pct(e.share),
                sig(e.load),
                sig(e.friction),
                e.unit
            )
        })
        .collect();
    if !top.is_empty() {
        lines.push(format!("  rubs most: {}", top.join("; ")));
    }
    for n in &notes {
        lines.push(format!("  note: {n}"));
    }
    let issues = jams.len();
    Some(FrictionReport {
        pair: base.pair.clone(),
        mu: base.mu_k,
        mu_static: base.mu_s,
        lubricated: base.lubricated,
        source: base.source.to_string(),
        drives,
        elements,
        meshes,
        jams,
        notes,
        issues,
        lines,
    })
}

fn work(res: &RunResult, i: usize) -> f64 {
    let mut w = 0.0;
    for k in 1..res.poses.len() {
        let ds = (res.poses[k].s - res.poses[k - 1].s).abs();
        w += 0.5 * (res.poses[k].elems[i].power.abs() + res.poses[k - 1].elems[i].power.abs()) * ds;
    }
    w
}

pub fn write(rep: Option<&FrictionReport>, o: &mut String) {
    let Some(r) = rep else { return };
    for l in &r.lines {
        o.push_str(l);
        o.push('\n');
    }
}
