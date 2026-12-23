//! The event timeline: discrete changes of state along the drive path (a ratchet engaging or
//! holding, a joint coming to rest on its stop, a pin reaching a slot end, a Geneva wheel starting
//! or stopping, a dog clutch engaging, a toggle passing dead centre). Each change found between
//! two solved frames is located by bisecting the drive path, re-solving from the earlier frame.

use crate::decl::CouplingKind;
use crate::mechanism::{AngleRefs, CouplingModel, Mechanism, Run};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct Event {
    /// Path position 0..1.
    pub s: f64,
    /// Drive values there, e.g. "lever=30°".
    pub at: String,
    /// "engage", "hold", "stop", "leave_stop", "slot_end" (runs off: an error), "slot_back",
    /// "slot_stop" (comes to rest on an end), "slot_leave", "index", "lock", "rise",
    /// "fall", "dwell", "engaged", "disengaged", "dead_centre", "taut", "slack".
    pub kind: String,
    /// Coupling, joint, slot, advantage or rubber band name.
    pub subject: String,
    pub text: String,
    /// Counts as a problem (a pin running off its slot).
    pub error: bool,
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

/// Drive values at path position `s`, in user units.
pub fn drive_label(m: &Mechanism, s: f64) -> String {
    m.drives
        .iter()
        .map(|d| {
            let j = &m.joints[d.joint];
            // Two decimals: bisection lands a hair either side of round values.
            let x = (j.to_user(d.value(s)) * 100.0).round() / 100.0;
            format!("{}={}{}", j.name, fmt(x), j.unit_label())
        })
        .collect::<Vec<_>>()
        .join(", ")
}

#[derive(Debug, Clone)]
enum Watch {
    /// Ratchet or freewheel: engaged while its input advances.
    OneWay {
        c: usize,
        va: usize,
    },
    /// Geneva or cam: the follower's rate from the table (dwell, rise, fall).
    Table {
        c: usize,
        va: usize,
        geneva: bool,
        tol: f64,
    },
    /// An undriven joint resting on a range end.
    Stop {
        joint: usize,
        var: usize,
    },
    Slot {
        k: usize,
    },
    Engage {
        k: usize,
    },
    /// A rubber band pulling (1) or hanging slack (0).
    Band {
        k: usize,
    },
    /// Sign of d(output)/d(input) of an `advantage` pair.
    Dead {
        k: usize,
    },
}

impl Watch {
    fn needs_rate(&self) -> bool {
        matches!(self, Watch::OneWay { .. } | Watch::Dead { .. })
    }
}

fn watches(m: &Mechanism) -> Vec<Watch> {
    let mut out = Vec::new();
    for (c, cp) in m.couplings.iter().enumerate() {
        match &cp.model {
            CouplingModel::OneWay { va, .. } => out.push(Watch::OneWay { c, va: *va }),
            CouplingModel::Table { va, table, .. } => out.push(Watch::Table {
                c,
                va: *va,
                geneva: matches!(cp.kind, CouplingKind::Geneva),
                tol: 1e-6 * table.max_slope().max(1e-300),
            }),
            _ => {}
        }
    }
    let driven: Vec<usize> = m.drives.iter().map(|d| d.var).collect();
    for (ji, j) in m.joints.iter().enumerate() {
        if let (Some(v), Some(_)) = (j.var, j.range) {
            if j.kind.dofs() == 1 && !driven.contains(&v) && (m.has_energy() || m.has_loads()) {
                out.push(Watch::Stop { joint: ji, var: v });
            }
        }
    }
    for k in 0..m.extras.slots.len() {
        out.push(Watch::Slot { k });
    }
    for k in 0..m.extras.engages.len() {
        out.push(Watch::Engage { k });
    }
    for k in 0..m.extras.bands.len() {
        out.push(Watch::Band { k });
    }
    for k in 0..m.extras.advantages.len() {
        out.push(Watch::Dead { k });
    }
    out
}

/// Path step used to measure rates.
const PROBE: f64 = 1e-4;

/// Value of joint `ji` at a pose (tree joints read q, loop joints are measured).
pub fn joint_value(m: &Mechanism, q: &[f64], ji: usize) -> f64 {
    match m.joints[ji].var {
        Some(v) => q[v],
        None => {
            let t = m.transforms(q);
            m.joint_values(q, &t)[ji]
        }
    }
}

/// Change of joint `ji` over a small step either side of path position `s`, from the pose
/// (`q`, `refs`) solved there.
pub fn joint_delta(m: &Mechanism, q: &[f64], refs: &AngleRefs, s: f64, ji: usize) -> Option<f64> {
    deltas(m, q, refs, s, &[ji]).map(|d| d[0])
}

fn deltas(m: &Mechanism, q: &[f64], refs: &AngleRefs, s: f64, js: &[usize]) -> Option<Vec<f64>> {
    let (a, b) = ((s - PROBE).max(0.0), (s + PROBE).min(1.0));
    let lo = if a < s {
        Some(m.pose_at(q, refs, a)?.0)
    } else {
        None
    };
    let hi = if b > s {
        Some(m.pose_at(q, refs, b)?.0)
    } else {
        None
    };
    let qa = lo.as_deref().unwrap_or(q);
    let qb = hi.as_deref().unwrap_or(q);
    Some(
        js.iter()
            .map(|&ji| {
                let mut d = joint_value(m, qb, ji) - joint_value(m, qa, ji);
                if m.joints[ji].var.is_none() && m.joints[ji].kind.is_angular() {
                    d = (d + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI)
                        - std::f64::consts::PI;
                }
                d
            })
            .collect(),
    )
}

fn state(m: &Mechanism, w: &Watch, q: &[f64], refs: &AngleRefs, s: f64) -> i8 {
    let scale = |v: usize| {
        if m.var_angular[v] {
            1.0
        } else {
            m.length_scale
        }
    };
    match w {
        Watch::OneWay { va, .. } => {
            let ji = m.var_joint[*va];
            match joint_delta(m, q, refs, s, ji) {
                Some(d) if d > 1e-12 * scale(*va) => 1,
                _ => 0,
            }
        }
        Watch::Table { c, va, tol, .. } => {
            let CouplingModel::Table {
                table, scale: sc, ..
            } = &m.couplings[*c].model
            else {
                return 0;
            };
            let e = 1e-5;
            let slope = sc * (table.eval(q[*va] + e) - table.eval(q[*va] - e)) / (2.0 * e);
            if slope > *tol {
                1
            } else if slope < -*tol {
                -1
            } else {
                0
            }
        }
        Watch::Stop { joint, var } => {
            let Some((lo, hi)) = m.joints[*joint].range else {
                return 0;
            };
            let tol = 1e-9 * scale(*var);
            if (q[*var] - lo).abs() <= tol {
                -1
            } else if (q[*var] - hi).abs() <= tol {
                1
            } else {
                0
            }
        }
        Watch::Slot { k } => {
            let sl = &m.extras.slots[*k];
            // -2 off the start, -1 resting on it, 0 inside, 1 resting on the end, 2 off it.
            let x = sl.s0 + q[sl.var];
            let (tol, len) = (1e-6 * m.length_scale, sl.path.len());
            if x < -tol {
                -2
            } else if x <= tol {
                -1
            } else if x > len + tol {
                2
            } else if x >= len - tol {
                1
            } else {
                0
            }
        }
        Watch::Engage { k } => {
            let st = refs.get(m.extras.ref_base + k).copied().unwrap_or([0.0; 3]);
            i8::from(st[0] > 0.5)
        }
        Watch::Band { k } => {
            let b = &m.extras.bands[*k];
            i8::from(b.length(m, &m.transforms(q)) > b.rest * (1.0 + 1e-9))
        }
        Watch::Dead { k } => {
            let a = &m.extras.advantages[*k];
            let out_scale = if m.joints[a.output].kind.is_angular() {
                1.0
            } else {
                m.length_scale
            };
            match deltas(m, q, refs, s, &[a.input, a.output]) {
                Some(d) if d[0].abs() > 1e-15 => {
                    let r = d[1] * d[0].signum();
                    if r.abs() <= 1e-13 * out_scale {
                        0
                    } else if r > 0.0 {
                        1
                    } else {
                        -1
                    }
                }
                _ => 0,
            }
        }
    }
}

fn describe(m: &Mechanism, w: &Watch, from: i8, to: i8) -> (String, String, String, bool) {
    let body = |b: usize| m.bodies[b].name.clone();
    match w {
        Watch::OneWay { c, .. } => {
            let cp = &m.couplings[*c];
            let (a, b) = (body(cp.a_body), body(cp.b_body));
            if to > 0 {
                (
                    "engage".into(),
                    cp.name.clone(),
                    format!("one-way {}: engages, {b} moves with {a}", cp.name),
                    false,
                )
            } else {
                (
                    "hold".into(),
                    cp.name.clone(),
                    format!("one-way {}: {a} goes back, {b} holds", cp.name),
                    false,
                )
            }
        }
        Watch::Table { c, geneva, .. } => {
            let cp = &m.couplings[*c];
            let b = body(cp.b_body);
            let (kind, text) = match (*geneva, from, to) {
                (true, 0, _) => ("index", format!("geneva {}: {b} starts to index", cp.name)),
                (true, _, 0) => (
                    "lock",
                    format!("geneva {}: {b} stops and is locked", cp.name),
                ),
                (true, _, _) => ("index", format!("geneva {}: {b} reverses", cp.name)),
                (false, _, 1) => ("rise", format!("cam {}: {b} starts to rise", cp.name)),
                (false, _, -1) => ("fall", format!("cam {}: {b} starts to fall", cp.name)),
                (false, _, _) => ("dwell", format!("cam {}: {b} dwells", cp.name)),
            };
            (kind.into(), cp.name.clone(), text, false)
        }
        Watch::Stop { joint, .. } => {
            let j = &m.joints[*joint];
            let (lo, hi) = j.range.unwrap_or((0.0, 0.0));
            let end = |x: i8| if x < 0 { lo } else { hi };
            if to != 0 {
                (
                    "stop".into(),
                    j.name.clone(),
                    format!(
                        "{} comes to rest on its stop at {}{}",
                        j.name,
                        fmt(j.to_user(end(to))),
                        j.unit_label()
                    ),
                    false,
                )
            } else {
                (
                    "leave_stop".into(),
                    j.name.clone(),
                    format!(
                        "{} leaves its stop at {}{}",
                        j.name,
                        fmt(j.to_user(end(from))),
                        j.unit_label()
                    ),
                    false,
                )
            }
        }
        Watch::Slot { k } => {
            let sl = &m.extras.slots[*k];
            let end = |v: i8| if v < 0 { "start" } else { "end" };
            if to.abs() == 2 {
                (
                    "slot_end".into(),
                    sl.name.clone(),
                    format!(
                        "ERROR slot {}: the pin on {} runs off the {} of the slot in {}",
                        sl.name,
                        body(sl.pin),
                        end(to),
                        body(sl.slotted)
                    ),
                    true,
                )
            } else if from.abs() == 2 {
                (
                    "slot_back".into(),
                    sl.name.clone(),
                    format!("slot {}: the pin comes back into the slot", sl.name),
                    false,
                )
            } else if to != 0 {
                (
                    "slot_stop".into(),
                    sl.name.clone(),
                    format!(
                        "slot {}: the pin comes to rest on the {} of the slot",
                        sl.name,
                        end(to)
                    ),
                    false,
                )
            } else {
                (
                    "slot_leave".into(),
                    sl.name.clone(),
                    format!(
                        "slot {}: the pin leaves the {} of the slot",
                        sl.name,
                        end(from)
                    ),
                    false,
                )
            }
        }
        Watch::Engage { k } => {
            let e = &m.extras.engages[*k];
            let (a, b) = (m.joints[e.a].name.clone(), m.joints[e.b].name.clone());
            if to > 0 {
                (
                    "engaged".into(),
                    e.name.clone(),
                    format!("engage {}: {b} locks to {a}", e.name),
                    false,
                )
            } else {
                (
                    "disengaged".into(),
                    e.name.clone(),
                    format!("engage {}: {b} lets go of {a}", e.name),
                    false,
                )
            }
        }
        Watch::Band { k } => {
            let b = &m.extras.bands[*k];
            let (kind, what) = if to > 0 {
                ("taut", "starts to pull")
            } else {
                ("slack", "goes slack")
            };
            (
                kind.into(),
                b.name.clone(),
                format!("rubber band {} {what}", b.name),
                false,
            )
        }
        Watch::Dead { k } => {
            let a = &m.extras.advantages[*k];
            (
                "dead_centre".into(),
                a.name.clone(),
                format!(
                    "{}: dead centre, {} reverses",
                    a.name, m.joints[a.output].name
                ),
                false,
            )
        }
    }
}

/// Find the events of `run`, each located to a small fraction of a frame step.
pub fn find(m: &Mechanism, run: &Run) -> Vec<Event> {
    let ws = watches(m);
    let n = run.frames.len().min(run.refs.len());
    if ws.is_empty() || n < 2 {
        return Vec::new();
    }
    let mut out = Vec::new();
    for w in &ws {
        let st: Vec<i8> = (0..n)
            .map(|k| state(m, w, &run.frames[k].q, &run.refs[k], run.frames[k].s))
            .collect();
        for k in 1..n {
            if st[k] == st[k - 1] {
                continue;
            }
            let (q0, r0) = (&run.frames[k - 1].q, &run.refs[k - 1]);
            let (mut lo, mut hi) = (run.frames[k - 1].s, run.frames[k].s);
            let old = st[k - 1];
            for _ in 0..40 {
                if hi - lo < 1e-7 {
                    break;
                }
                let mid = 0.5 * (lo + hi);
                let Some((q, r)) = m.pose_at(q0, r0, mid) else {
                    break;
                };
                let sm = state(m, w, &q, &r, mid);
                if sm == old {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let s = if w.needs_rate() { 0.5 * (lo + hi) } else { hi };
            let (kind, subject, text, error) = describe(m, w, old, st[k]);
            out.push(Event {
                s,
                at: drive_label(m, s),
                kind,
                subject,
                text,
                error,
            });
        }
    }
    // Same place: causes (couplings, engagement) before effects (stops, slot ends).
    let effect = |e: &Event| {
        matches!(
            e.kind.as_str(),
            "stop" | "leave_stop" | "slot_end" | "slot_back" | "slot_stop" | "slot_leave"
        )
    };
    out.sort_by(|a, b| {
        if (a.s - b.s).abs() > 1e-6 {
            a.s.total_cmp(&b.s)
        } else {
            effect(a).cmp(&effect(b)).then(a.s.total_cmp(&b.s))
        }
    });
    out
}
