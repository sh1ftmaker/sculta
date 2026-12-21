//! What `check` says about friction: the pairs and coefficients in use, each drive's effort with
//! and without friction, efficiency, whether the loads back-drive the mechanism, the joints and
//! meshes that rub most, and jams. Every figure is a screen built on estimated coefficients.

use super::model::{CouplingFriction, Friction, JointGeom, MeshKind};
use super::statics::{self, Elem, ElemState, RunResult};
use super::table::{self, Coeffs};
use crate::mechanism::{Mechanism, Run};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct PairReport {
    pub pair: String,
    pub mu_k: f64,
    pub mu_s: f64,
    /// Screening band for μk.
    pub band: [f64; 2],
    pub lubricated: bool,
    /// μk is an estimate: no measurement for this pair.
    pub estimate: bool,
    /// Set by the script (`mu=` / `static=`).
    pub given: bool,
    /// The table row stands in for this pair.
    pub stand_in: Option<String>,
    /// The data file's basis, with its [P]/[D]/[S]/[U]/[J] marks.
    pub basis: String,
    /// "key: citation".
    pub sources: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct HoldCheck {
    /// Drive value, user units.
    pub x: f64,
    /// Friction from rest holds the loads with the drive released.
    pub holds: bool,
    /// Holds: the push needed to back-drive it anyway (infinite: it cannot be). Back-drives: the
    /// effort needed to hold.
    pub effort: f64,
    /// Holds from rest but runs on once moving (kinetic friction): it can creep under vibration.
    pub creeps: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct DriveFriction {
    pub drive: String,
    pub unit: String,
    /// Largest push and hold-back with kinetic friction: [value, drive value].
    pub push: Option<[f64; 2]>,
    pub hold: Option<[f64; 2]>,
    /// The same without friction.
    pub push_ideal: Option<[f64; 2]>,
    pub hold_ideal: Option<[f64; 2]>,
    /// Largest push to start from rest (max(μs, μk)).
    pub breakaway: Option<[f64; 2]>,
    /// Largest push with μ at the top of its band (for sizing a motor or a knob).
    pub push_worst: Option<[f64; 2]>,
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
    /// Peak friction (N·mm in a turning joint, N in a slide or a mesh).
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
    /// Efficiency at μk driven from a (the worm or screw).
    pub efficiency: f64,
    /// Driven back from b (the wheel or nut) at μk; at or below zero it cannot be.
    pub back: Option<f64>,
    /// Self-locking from rest: lead angle at or below the friction angle with max(μs, μk).
    pub self_locking: Option<bool>,
    pub lead_angle_deg: Option<f64>,
    /// Friction angle atan(μ / cos αn) at μk and from rest.
    pub friction_angle_deg: Option<[f64; 2]>,
    pub verdict: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FrictionReport {
    pub pairs: Vec<PairReport>,
    pub lubricated: bool,
    pub drives: Vec<DriveFriction>,
    pub elements: Vec<ElementFriction>,
    pub meshes: Vec<MeshFriction>,
    /// Jams from rest (counted as issues).
    pub jams: Vec<String>,
    /// Jams only at the top of the μ band.
    pub warnings: Vec<String>,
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

/// A coefficient: up to four decimals (rolling bearings run at 0.0015).
fn mu_txt(x: f64) -> String {
    let s = format!("{x:.4}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn deg(x: f64) -> String {
    format!("{:.1}", x.to_degrees())
}

fn sig(x: f64) -> String {
    let a = x.abs();
    let s = if a >= 1e5 || (a < 1e-3 && a > 0.0) {
        return format!("{x:.2e}");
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

fn pair_report(c: &Coeffs) -> PairReport {
    PairReport {
        pair: c.pair.clone(),
        mu_k: c.mu_k,
        mu_s: c.mu_s,
        band: [c.mu_k_lo, c.mu_k_hi],
        lubricated: c.lubricated,
        estimate: !c.measured_k && !c.given,
        given: c.given,
        stand_in: c.stand_in.clone(),
        basis: c.basis.to_string(),
        sources: c
            .sources
            .iter()
            .map(|k| format!("{k}: {}", table::citation(k).unwrap_or("")))
            .collect(),
    }
}

fn pair_text(c: &Coeffs) -> String {
    let mut s = if c.given {
        format!(
            "{} μk {}, μs {} (set by the script)",
            c.pair,
            mu_txt(c.mu_k),
            mu_txt(c.mu_s)
        )
    } else {
        format!(
            "{} μk {} (band {}–{}{}), μs {}",
            c.pair,
            mu_txt(c.mu_k),
            mu_txt(c.mu_k_lo),
            mu_txt(c.mu_k_hi),
            if c.measured_k {
                ""
            } else if c.basis == table::ROLLING_BASIS {
                "; a judgment, not from the data"
            } else if c.basis == table::UNKNOWN.basis {
                "; a fallback: the table has no row for this pair"
            } else {
                "; an estimate: no printed-on-printed μk has been measured"
            },
            mu_txt(c.mu_s)
        )
    };
    if let Some(w) = &c.stand_in {
        s.push_str(&format!(", standing in for {w}"));
    }
    if !c.given {
        if c.sources.is_empty() {
            s.push_str(&format!(" [{}]", c.basis));
        } else {
            s.push_str(&format!(" [{}: {}]", c.sources.join(", "), c.basis));
        }
    }
    s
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

fn elem_coeffs(fr: &Friction, e: Elem) -> &Coeffs {
    match e {
        Elem::Joint(i) => &fr.joints[i].c,
        Elem::Coupling(i) => &fr.couplings[i].c,
        Elem::Slot(i) => &fr.slots[i].c,
    }
}

/// Screw-like meshes: (lead angle, normal flank angle).
fn screw_angles(cf: &CouplingFriction) -> Option<(f64, f64)> {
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

/// Self-locking by the angle test (data file 6.4, 6.5): the lead angle against the friction
/// angle ρ' = atan(μ / cos αn) across the coefficients in play.
fn lock_verdict(c: &Coeffs, g: f64, an: f64, driven_from: &str) -> (bool, String) {
    let rho = |mu: f64| table::friction_angle(mu, an);
    let (lo, k, brk, hi) = (
        rho(c.mu_k_lo),
        rho(c.mu_k),
        rho(c.mu_break()),
        rho(c.mu_worst()),
    );
    let lead = format!("lead angle {}°", deg(g));
    if g <= lo {
        (
            true,
            format!(
                "self-locking across the whole μ band ({lead} ≤ friction angle {}° at μ {}): the {driven_from} cannot drive it back",
                deg(lo),
                fmt(c.mu_k_lo)
            ),
        )
    } else if g <= k {
        (
            true,
            format!(
                "self-locking ({lead} ≤ friction angle {}° at μk {}), but not at the bottom of the band (μ {}): do not rely on it alone to hold a load",
                deg(k),
                fmt(c.mu_k),
                fmt(c.mu_k_lo)
            ),
        )
    } else if g <= brk {
        (
            true,
            format!(
                "locks from rest ({lead} ≤ friction angle {}° at μs {}) but runs on once moving (friction angle {}° at μk): it can creep under vibration",
                deg(brk),
                fmt(c.mu_break()),
                deg(k)
            ),
        )
    } else if g <= hi {
        (
            false,
            format!(
                "back-drives ({lead} > friction angle {}° at μk), but would lock at the top of the band (μ {})",
                deg(k),
                fmt(c.mu_worst())
            ),
        )
    } else {
        (
            false,
            format!(
                "back-drives ({lead} > friction angle {}° even at μ {}): add a brake if the load must hold",
                deg(hi),
                fmt(c.mu_worst())
            ),
        )
    }
}

/// Mesh efficiencies at μk.
fn mesh(m: &Mechanism, cf: &CouplingFriction) -> Option<MeshFriction> {
    let mu = cf.c.mu_k;
    let c = &m.couplings[cf.coupling];
    let mut out = MeshFriction {
        name: c.name.clone(),
        kind: String::new(),
        efficiency: 1.0,
        back: None,
        self_locking: None,
        lead_angle_deg: None,
        friction_angle_deg: None,
        verdict: None,
    };
    match &cf.kind {
        MeshKind::Spur {
            internal,
            helix,
            z,
            pa,
        } => {
            out.kind = "gear mesh".into();
            out.efficiency = table::spur_efficiency(mu, z.0, z.1, *internal, *helix, *pa);
        }
        MeshKind::Bevel { delta, z, pa } => {
            out.kind = "bevel mesh".into();
            out.efficiency = table::bevel_efficiency(mu, z.0, z.1, delta.0, delta.1, *pa);
        }
        MeshKind::Rack { .. } if cf.cord => return None,
        MeshKind::Rack { z, pa, .. } => {
            out.kind = "rack mesh".into();
            out.efficiency = table::spur_efficiency(mu, *z, f64::INFINITY, false, 0.0, *pa);
        }
        MeshKind::Skew {
            worm: None,
            helix: Some((b1, b2)),
            alpha_n,
            ..
        } => {
            out.kind = "crossed helical".into();
            out.efficiency = table::crossed_efficiency(mu, *b1, *b2, *alpha_n).max(0.0);
            out.back = Some(table::crossed_efficiency(mu, *b2, *b1, *alpha_n));
        }
        MeshKind::Skew { .. } | MeshKind::Screw { .. } => {
            let (g, an) = screw_angles(cf)?;
            let screw = matches!(cf.kind, MeshKind::Screw { .. });
            out.kind = if screw { "lead screw" } else { "worm" }.into();
            let (f, b) = table::screw_efficiency(mu, g, an);
            out.efficiency = f.max(0.0);
            out.back = Some(b);
            let (locks, text) = lock_verdict(&cf.c, g, an, if screw { "nut" } else { "wheel" });
            out.self_locking = Some(locks);
            out.lead_angle_deg = Some(g.to_degrees());
            out.friction_angle_deg = Some([
                table::friction_angle(cf.c.mu_k, an).to_degrees(),
                table::friction_angle(cf.c.mu_break(), an).to_degrees(),
            ]);
            out.verdict = Some(text);
        }
        _ => return None,
    }
    Some(out)
}

/// The worm note `check` prints, rewritten for the pair in use (None: leave the note as it is).
pub fn coupling_note(m: &Mechanism, ci: usize, note: &str) -> Option<String> {
    let fr = m.friction.as_ref()?;
    if !note.starts_with("lead angle ") {
        return None;
    }
    let cf = fr.couplings.iter().find(|c| c.coupling == ci)?;
    let mf = mesh(m, cf)?;
    // "lead angle 11.3° (right hand)"; the verdict below repeats the angle.
    let head = note.split("; ").next().unwrap_or(note);
    let hand = head
        .split_once(" (")
        .map(|(_, h)| format!(" ({h}"))
        .unwrap_or_default();
    Some(format!(
        "worm{} with {} μk {}: {} efficient driving the worm; {}",
        hand,
        cf.c.pair,
        fmt(cf.c.mu_k),
        pct(mf.efficiency),
        mf.verdict.unwrap_or_default()
    ))
}

/// Advice for a jam whose dominant element is `e`.
fn jam_advice(m: &Mechanism, fr: &Friction, e: Elem, st: &ElemState, mu: f64) -> String {
    match e {
        Elem::Joint(i) => {
            let jf = &fr.joints[i];
            let j = &m.joints[jf.joint];
            match &jf.geom {
                JointGeom::Slide { .. } => {
                    let (len, eu, ev) = st.guide.unwrap_or((0.0, 0.0, 0.0));
                    let arm = eu + ev;
                    let off = if eu.min(ev) > 0.05 * arm {
                        format!(
                            "{} mm and {} mm off the guide's centre line, square to its two pairs of faces (they add: e = {} mm)",
                            sig(eu.max(ev)),
                            sig(eu.min(ev)),
                            sig(arm)
                        )
                    } else {
                        format!("{} mm off the guide's centre line", sig(arm))
                    };
                    let mut s = format!(
                        "slider {}: the push acts {off}; the guide is {} mm long; with μ {} it binds once L ≤ 2μe (PBC binding ratio), i.e. with e beyond {} mm: lengthen the guide or move the push point toward its centre line",
                        j.name,
                        sig(len),
                        fmt(mu),
                        sig(len / (2.0 * mu))
                    );
                    // A cam follower: the same rule as a limiting pressure angle.
                    let follower = m.couplings.iter().any(|c| {
                        matches!(c.model, crate::mechanism::CouplingModel::Table { .. })
                            && c.b_body == j.child
                    });
                    if follower && arm > 0.0 {
                        s.push_str(&format!(
                            "; as a cam follower it jams above a pressure angle of atan(b / (μ (2a + b))) = {}° here (keep it under 30°, or lengthen the guide)",
                            deg((len / (2.0 * mu * arm)).atan())
                        ));
                    }
                    s
                }
                JointGeom::Pin { r, .. } => format!(
                    "{} {}: its pin (radius {} mm) rubs harder than the lever arms can turn it (friction circle about μr = {} mm); use a smaller pin, a longer lever or a bearing",
                    j.kind.label(),
                    j.name,
                    fmt(r * m.unit_mm),
                    fmt(mu * r * m.unit_mm)
                ),
                _ => format!(
                    "{} {}: friction in the joint outgrows the drive; grease it or take load off it",
                    j.kind.label(),
                    j.name
                ),
            }
        }
        Elem::Coupling(i) => {
            let cf = &fr.couplings[i];
            let name = &m.couplings[cf.coupling].name;
            let screw = matches!(cf.kind, MeshKind::Screw { .. });
            match (&cf.kind, screw_angles(cf)) {
                (_, Some((g, an))) => {
                    let rho = table::friction_angle(mu, an);
                    if g <= rho {
                        format!(
                            "{name}: self-locking (lead angle {}° ≤ friction angle {}°): it cannot be driven from the {}; drive the {} instead, or use a steeper lead (more starts)",
                            deg(g),
                            deg(rho),
                            if screw { "nut" } else { "wheel" },
                            if screw { "screw" } else { "worm" },
                        )
                    } else {
                        format!(
                            "{name}: the lead angle {}° is too steep for μ {}: the thread wedges (μ tan λ ≥ cos αn); use a shallower lead or grease it",
                            deg(g),
                            fmt(mu)
                        )
                    }
                }
                (MeshKind::Cam { .. }, _) => format!(
                    "{name}: the follower jams against the cam: the pressure angle is too steep for the follower's guide; keep it under 30° (translating followers), lengthen the guide, or put the roller on its own pin"
                ),
                _ => format!("{name}: the mesh losses outgrow the drive"),
            }
        }
        Elem::Slot(i) => format!(
            "slot {}: the pin wedges in the slot (friction angle {}°); turn the slot to meet the push less steeply or grease it",
            m.extras.slots[fr.slots[i].slot].name,
            deg(mu.atan())
        ),
    }
}

fn mu_at(fr: &Friction, e: Elem, worst: bool) -> f64 {
    let c = elem_coeffs(fr, e);
    if worst {
        c.mu_worst()
    } else {
        c.mu_break()
    }
}

pub fn analyse(m: &Mechanism, run: &Run) -> Option<FrictionReport> {
    let fr = m.friction.as_ref()?;
    let elems = statics::elements(fr);
    let mut pairs: Vec<Coeffs> = fr.pairs.clone();
    if pairs.is_empty() {
        pairs.push(
            fr.forced
                .clone()
                .unwrap_or_else(|| table::pair_of("pla", "pla", fr.decl.lubricated)),
        );
    }
    let mut lines = vec![format!(
        "  friction (a screen, not a measurement){}: {}",
        if fr.decl.lubricated {
            ", greased"
        } else {
            ", dry"
        },
        pairs.iter().map(pair_text).collect::<Vec<_>>().join("; ")
    )];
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
    let mut notes = fr.notes.clone();
    for j in fr.joints.iter().filter(|j| j.c.mu_k > 0.0) {
        notes.extend(j.notes.iter().cloned());
    }
    for c in &fr.couplings {
        notes.extend(c.notes.iter().cloned());
    }
    if fr.decl.lubricated {
        notes.push(
            "greased figures hold only while the grease lasts; after that it runs dry (the top of the band). Ester-based oils and greases attack ABS and PC (Nye [S], Korane1999 [S]); PAO, silicone and PFPE greases suit most plastics (Nye [S]); keep solvent-carrier sprays off printed parts"
                .into(),
        );
    }
    if pairs.iter().any(|c| !c.given && c.pair.contains("pla")) {
        notes.push(
            "PLA's friction about doubles, and PLA can melt, when it heats up under fast or heavily loaded sliding (Miletic2025, Hanon2019); these figures assume slow, cool running"
                .into(),
        );
    }
    let mut meshes = Vec::new();
    for cf in &fr.couplings {
        if let Some(mf) = mesh(m, cf) {
            let line = match (&mf.verdict, mf.back) {
                (Some(v), Some(b)) => format!(
                    "  {} {}: {} efficient driving{}; {v}",
                    mf.kind,
                    mf.name,
                    pct(mf.efficiency),
                    if b > 0.0 {
                        format!(", {} driven back", pct(b))
                    } else {
                        String::new()
                    }
                ),
                (None, Some(b)) => format!(
                    "  {} {}: {} efficient driving, {}",
                    mf.kind,
                    mf.name,
                    pct(mf.efficiency),
                    if b > 0.0 {
                        format!("{} driven back", pct(b))
                    } else {
                        "cannot be driven back".into()
                    }
                ),
                _ => format!(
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
    let mut out = FrictionReport {
        pairs: pairs.iter().map(pair_report).collect(),
        lubricated: fr.decl.lubricated,
        drives: Vec::new(),
        elements: Vec::new(),
        meshes,
        jams: Vec::new(),
        warnings: Vec::new(),
        notes: Vec::new(),
        issues: 0,
        lines: Vec::new(),
    };
    let finish = |mut out: FrictionReport, mut lines: Vec<String>, notes: Vec<String>| {
        for n in &notes {
            lines.push(format!("  note: {n}"));
        }
        out.notes = notes;
        out.issues = out.jams.len();
        out.lines = lines;
        Some(out)
    };
    if !m.has_loads() {
        lines.push(
            "  friction has nothing to act on: no loads. Add gravity() or torque(output, ...) to see what it costs"
                .into(),
        );
        return finish(out, lines, notes);
    }
    if run.frames.len() < 2 || m.drives.is_empty() {
        return finish(out, lines, notes);
    }
    let Some(res) = statics::run(m, run) else {
        return finish(out, lines, notes);
    };
    for (di, d) in m.drives.iter().enumerate() {
        if (d.hi - d.lo).abs() < 1e-12 {
            continue;
        }
        let j = &m.joints[d.joint];
        let unit = if j.kind.is_angular() { "N·mm" } else { "N" };
        let at = |x: f64| format!("{}={}{}", j.name, fmt(x), j.unit_label());
        let xs: Vec<f64> = run
            .frames
            .iter()
            .take(res.poses.len())
            .map(|f| j.to_user(f.q[d.var]))
            .collect();
        let dirs: Vec<f64> = res.poses.iter().map(|p| p.xdot[di].signum()).collect();
        let series = |get: &dyn Fn(&statics::PoseResult) -> Option<f64>| -> Vec<(f64, f64)> {
            res.poses
                .iter()
                .zip(&dirs)
                .zip(&xs)
                .filter_map(|((p, dr), x)| get(p).map(|e| (e * dr, *x)))
                .collect()
        };
        let with = series(&|p| p.jam.is_none().then(|| p.e[di]));
        let ideal = series(&|p| Some(p.e0[di]));
        let brk = series(&|p| p.jam_break.is_none().then(|| p.e_break[di]));
        let wst = series(&|p| p.jam_worst.is_none().then(|| p.e_worst[di]));
        let tiny = 1e-6
            * ideal
                .iter()
                .chain(&with)
                .map(|v| v.0.abs())
                .fold(0.0, f64::max)
            + 1e-6; // below a micronewton (·mm) is solver noise
        let peaks = |vals: &[(f64, f64)]| {
            let mut push: Option<[f64; 2]> = None;
            let mut hold: Option<[f64; 2]> = None;
            for &(a, x) in vals {
                if a > tiny && push.is_none_or(|[v, _]| a > v) {
                    push = Some([a, x]);
                }
                if a < -tiny && hold.is_none_or(|[v, _]| -a > v) {
                    hold = Some([-a, x]);
                }
            }
            (push, hold)
        };
        let (push, hold) = peaks(&with);
        let (push0, hold0) = peaks(&ideal);
        let (breakaway, _) = peaks(&brk);
        let (push_worst, _) = peaks(&wst);
        // Work along the run (trapezoids in the drive's own units).
        let qx: Vec<f64> = run
            .frames
            .iter()
            .take(res.poses.len())
            .map(|f| f.q[d.var])
            .collect();
        let (mut w0, mut wf) = (0.0, 0.0);
        for k in 1..res.poses.len() {
            let dx = qx[k] - qx[k - 1];
            let (a, b) = (&res.poses[k - 1], &res.poses[k]);
            w0 += 0.5 * (a.e0[di] + b.e0[di]) * dx;
            wf += 0.5 * (a.e[di] + b.e[di]) * dx;
        }
        let span = (qx[qx.len() - 1] - qx[0]).abs();
        let efficiency =
            (w0 > tiny * span && wf > 0.0 && res.poses.iter().all(|p| p.jam.is_none()))
                .then(|| (w0 / wf).min(1.0));
        // Holding with the drive released.
        let check = |k: usize| -> Option<HoldCheck> {
            let h = res.poses[k].hold[di]?;
            let along = h.e * h.back;
            let holds = h.jammed || along >= 0.0;
            let moving = h.jammed_moving || h.e_moving * h.back >= 0.0;
            Some(HoldCheck {
                x: xs[k],
                holds,
                effort: if h.jammed { f64::INFINITY } else { along.abs() },
                creeps: holds && !moving,
            })
        };
        let end = check(res.poses.len() - 1);
        let score = |h: &HoldCheck| if h.holds { -h.effort } else { h.effort };
        let mut worst: Option<HoldCheck> = None;
        for k in 0..res.poses.len() {
            if let Some(h) = check(k) {
                if worst.as_ref().is_none_or(|w| score(&h) > score(w)) {
                    worst = Some(h);
                }
            }
        }
        // Jams: from rest (an error), or only at the top of the band (a warning).
        let first = |get: &dyn Fn(&statics::PoseResult) -> Option<(Elem, ElemState)>| {
            res.poses
                .iter()
                .zip(&xs)
                .find_map(|(p, x)| get(p).map(|(e, st)| (*x, e, st)))
        };
        let jam_rest = first(&|p| p.jam_break.or(p.jam.map(|e| (e, ElemState::default()))));
        let jam_hi = first(&|p| p.jam_worst);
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
        if let Some(b) = breakaway {
            if push.is_none_or(|p| b[0] > 1.02 * p[0]) {
                parts.push(format!(
                    "to start from rest up to {} {unit} (at {})",
                    sig(b[0]),
                    at(b[1])
                ));
            }
        }
        if let Some(w) = push_worst {
            let top = breakaway.or(push).map_or(0.0, |b| b[0]);
            if w[0] > 1.02 * top {
                parts.push(format!(
                    "with μ at the top of its band, up to {} {unit} (the worst case)",
                    sig(w[0])
                ));
            }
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
            let mut s = if h.holds {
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
            };
            if h.creeps {
                s.push_str(", but once moving it runs on: it can creep under vibration");
            }
            s
        };
        match (&end, &worst) {
            (Some(e), Some(w)) => {
                let mut s = format!(
                    "  with the drive released at the end ({}): {}",
                    at(e.x),
                    hold_text(e)
                );
                let differs = (w.x - e.x).abs() > 1e-9
                    && ((!w.holds && (e.holds || w.effort > 1.02 * e.effort))
                        || (w.holds && e.holds && w.effort < 0.98 * e.effort));
                if differs {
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
        if let Some((x, e, st)) = jam_rest {
            let s = format!(
                "ERROR jams at {}: {}",
                at(x),
                jam_advice(m, fr, e, &st, mu_at(fr, e, false))
            );
            lines.push(format!("  {s}"));
            out.jams.push(s);
        } else if let Some((x, e, st)) = jam_hi {
            let s = format!(
                "may jam at {} if μ reaches the top of its band: {}",
                at(x),
                jam_advice(m, fr, e, &st, mu_at(fr, e, true))
            );
            lines.push(format!("  warning: {s}"));
            out.warnings.push(s);
        }
        out.drives.push(DriveFriction {
            drive: j.name.clone(),
            unit: unit.to_string(),
            push,
            hold,
            push_ideal: push0,
            hold_ideal: hold0,
            breakaway,
            push_worst,
            efficiency,
            end,
            worst,
        });
    }
    // Elements that rub most.
    let total: f64 = (0..res.elems.len()).map(|i| work(&res, i)).sum();
    let mut elements: Vec<ElementFriction> = elems
        .iter()
        .enumerate()
        .map(|(i, &e)| {
            let (name, kind) = elem_name(m, fr, e);
            let peak = |f: &dyn Fn(&ElemState) -> f64| {
                res.poses.iter().map(|p| f(&p.elems[i])).fold(0.0, f64::max)
            };
            let unit = match e {
                Elem::Joint(k) if !matches!(fr.joints[k].geom, JointGeom::Slide { .. }) => "N·mm",
                _ => "N",
            };
            let c = elem_coeffs(fr, e);
            ElementFriction {
                name,
                kind,
                load: peak(&|s| s.normal),
                friction: peak(&|s| s.friction),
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
    out.elements = elements;
    finish(out, lines, notes)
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
