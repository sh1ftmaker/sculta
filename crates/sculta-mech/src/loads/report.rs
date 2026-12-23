//! What `check` says about loads, slots, engagement windows, mechanical advantage and events.

use crate::analysis::Effort;
use crate::loads::band;
use crate::loads::events::{self, drive_label, Event};
use crate::loads::statics::{effort_curve, EffortPoint};
use crate::mechanism::{Mechanism, Run};
use crate::rigid::transformed;
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct MassReport {
    pub part: String,
    pub grams: f64,
    /// "pla, 46% solid", "steel" or "given".
    pub how: String,
}

/// A rubber band over the run: lengths in mm, pulls in N.
#[derive(Debug, Clone, Serialize)]
pub struct BandReport {
    pub name: String,
    /// "2 strands 3 x 1 mm, G 0.36 MPa" or "0.3 N/mm".
    pub law: String,
    pub rest: f64,
    pub length: [f64; 2],
    pub pull_start: f64,
    pub pull_end: f64,
    pub pull_max: f64,
    /// Largest stretch, length over rest length.
    pub stretch_max: f64,
    /// Largest energy stored, N·mm.
    pub stored_max: f64,
    /// Poses of the run where it hangs slack, and all poses.
    pub slack: [usize; 2],
}

/// The effort one drive needs against gravity, forces, torques and stored energy.
#[derive(Debug, Clone, Serialize)]
pub struct DriveLoad {
    pub drive: String,
    /// "N·mm" (turning drive) or "N" (sliding drive).
    pub unit: String,
    /// Largest effort pushing the way the drive moves, and the drive value there.
    pub push: Option<[f64; 2]>,
    /// Largest effort holding back while the loads push the drive on, and where.
    pub hold_back: Option<[f64; 2]>,
    /// Drive values where the effort changes sign (pushing turns into holding back or back).
    pub reverses: Vec<f64>,
    /// dV/dx at the end of the path, and the direction the drive was moving there.
    pub end: f64,
    pub end_dir: f64,
    pub curve: Vec<EffortPoint>,
}

#[derive(Debug, Clone, Serialize)]
pub struct SlotReport {
    pub name: String,
    pub kind: String,
    /// Centre-line length, mm.
    pub length: f64,
    /// Part of the slot the pin uses over the run, mm from its start.
    pub used: [f64; 2],
    /// Spare length at the start and at the end, mm (negative: the pin runs off).
    pub spare: [f64; 2],
    /// Smallest gap between the pin's part and the slotted part over the run (model units).
    pub min_gap: Option<f64>,
    pub ok: bool,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct AdvantageReport {
    pub name: String,
    pub input: String,
    pub output: String,
    /// Input value (user units) and mechanical advantage at every frame.
    pub curve: Vec<[f64; 2]>,
    /// Input value at each dead centre.
    pub dead_centres: Vec<f64>,
    pub hand: Option<f64>,
    pub notes: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct LoadsReport {
    /// g in m/s² and its direction.
    pub gravity: Option<[f64; 4]>,
    pub masses: Vec<MassReport>,
    pub forces: Vec<String>,
    pub bands: Vec<BandReport>,
    pub drives: Vec<DriveLoad>,
    pub slots: Vec<SlotReport>,
    pub engages: Vec<String>,
    pub advantages: Vec<AdvantageReport>,
    pub issues: usize,
    /// The lines `check` prints.
    pub lines: Vec<String>,
}

pub struct Analysis {
    pub report: Option<LoadsReport>,
    pub events: Vec<Event>,
    /// Effort of the first moving drive including the loads (replaces the stored-energy effort).
    pub effort: Option<Effort>,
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

/// Three significant figures, for forces and ratios that span decades.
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

/// Size of the loads in N·mm (weights and forces over the mechanism's size, torques), so that
/// efforts far below it read as zero.
pub(crate) fn load_scale(m: &Mechanism) -> f64 {
    let x = &m.extras;
    let mut f = x.forces.iter().map(|f| f.force.len()).sum::<f64>();
    if let Some(g) = &x.gravity {
        f += x.masses.iter().map(|b| b.kg * g.g).sum::<f64>();
    }
    f += x.bands.iter().map(|b| b.pull_scale(m)).sum::<f64>();
    f * m.length_scale * m.unit_mm + x.torques.iter().map(|t| t.value.abs()).sum::<f64>()
}

fn v3(p: sculta_core::math::Vec3) -> String {
    format!("({}, {}, {})", fmt(p.x), fmt(p.y), fmt(p.z))
}

pub fn analyse(m: &Mechanism, run: &Run) -> Analysis {
    let events = events::find(m, run);
    let x = &m.extras;
    let any = x.gravity.is_some()
        || !x.forces.is_empty()
        || !x.torques.is_empty()
        || !x.bands.is_empty()
        || !x.slots.is_empty()
        || !x.engages.is_empty()
        || !x.advantages.is_empty();
    if !any {
        return Analysis {
            report: None,
            events,
            effort: None,
        };
    }
    let mm = m.unit_mm;
    let mut lines = Vec::new();
    let mut issues = 0;
    let mut masses = Vec::new();
    let mut forces = Vec::new();
    if let Some(g) = &x.gravity {
        let list: Vec<String> = x
            .masses
            .iter()
            .map(|bm| {
                masses.push(MassReport {
                    part: m.bodies[bm.body].name.clone(),
                    grams: bm.kg * 1000.0,
                    how: bm.how.clone(),
                });
                format!(
                    "{} {} g ({})",
                    m.bodies[bm.body].name,
                    sig(bm.kg * 1000.0),
                    bm.how
                )
            })
            .collect();
        lines.push(format!(
            "gravity {} m/s² along {}: {}",
            fmt(g.g),
            v3(g.dir),
            if list.is_empty() {
                "no moving parts".to_string()
            } else {
                list.join(", ")
            }
        ));
        if x.masses.iter().any(|b| b.how != "given") {
            lines.push(format!("  printed parts: {}", x.print_note));
        }
    }
    for f in &x.forces {
        let s = format!(
            "force {}: {} N on {} at {}",
            f.name,
            v3(f.force),
            m.bodies[f.body].name,
            v3(f.at)
        );
        forces.push(s.clone());
        lines.push(s);
    }
    for t in &x.torques {
        let s = format!(
            "torque {}: {} {} on {}",
            t.name,
            fmt(t.value),
            if t.angular { "N·mm" } else { "N" },
            m.joints[t.joint].name
        );
        forces.push(s.clone());
        lines.push(s);
    }

    // Rubber bands.
    let mut bands = Vec::new();
    for b in &x.bands {
        let len: Vec<f64> = run
            .frames
            .iter()
            .map(|f| b.length(m, &m.transforms(&f.q)))
            .collect();
        let (Some(&first), Some(&last)) = (len.first(), len.last()) else {
            continue;
        };
        let lo = len.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = len.iter().copied().fold(0.0, f64::max);
        let pull = |l: f64| b.law.pull(l, b.rest);
        let slack = len.iter().filter(|&&l| pull(l) == 0.0).count();
        let who = |b: Option<usize>| b.map_or("ground", |b| m.bodies[b].name.as_str());
        let mut s = format!(
            "rubber band {} ({} to {}; {}, rest {} mm): {}..{} mm long, stretched up to {}x; pulls {} N at the start, {} N at the end",
            b.name,
            who(b.a),
            who(b.b),
            b.law.describe(),
            fmt(b.rest),
            sig(lo),
            sig(hi),
            sig(hi / b.rest),
            sig(pull(first)),
            sig(pull(last))
        );
        if pull(hi) > 1.001 * pull(first).max(pull(last)) {
            s.push_str(&format!(" (peak {} N)", sig(pull(hi))));
        }
        lines.push(s);
        if slack == len.len() {
            lines.push(
                "  note: it hangs slack the whole way and does nothing: use a shorter band (rest=)"
                    .into(),
            );
        } else if slack > 0 {
            lines.push(format!(
                "  note: it hangs slack in {slack} of {} poses",
                len.len()
            ));
        }
        if matches!(b.law, band::BandLaw::Rubber { .. }) && hi / b.rest > band::STRETCH_NOTE {
            lines.push(format!(
                "  note: past about {}x real rubber stiffens and pulls harder than this law says; measure it and give k=, or use a longer band",
                fmt(band::STRETCH_NOTE)
            ));
        }
        bands.push(BandReport {
            name: b.name.clone(),
            law: b.law.describe(),
            rest: b.rest,
            length: [lo, hi],
            pull_start: pull(first),
            pull_end: pull(last),
            pull_max: pull(hi),
            stretch_max: hi / b.rest,
            stored_max: b.law.energy(hi, b.rest),
            slack: [slack, len.len()],
        });
    }
    // Energy in the springs, flexures and bands at every pose of the run.
    let stored: Vec<f64> = run
        .frames
        .iter()
        .zip(&run.refs)
        .map(|(f, r)| m.energy(&f.q, r) + band::stored(m, &m.transforms(&f.q)))
        .collect();
    let springs = match (m.has_energy(), !x.bands.is_empty()) {
        (true, true) => "springs and bands store",
        (false, true) => "bands store",
        _ => "springs store",
    };

    // Drive effort under the loads.
    let mut drives = Vec::new();
    let mut effort = None;
    if m.has_loads() && run.frames.len() >= 2 {
        for (di, d) in m.drives.iter().enumerate() {
            if (d.hi - d.lo).abs() < 1e-12 {
                continue;
            }
            let j = &m.joints[d.joint];
            let unit = if j.kind.is_angular() { "N·mm" } else { "N" };
            let curve = effort_curve(m, run, di);
            let Some(last) = curve.last().copied() else {
                continue;
            };
            let big = curve.iter().fold(0.0f64, |a, p| a.max(p.effort.abs()));
            let tiny = (1e-6 * big).max(1e-4 * load_scale(m)).max(1e-12);
            let mut push: Option<[f64; 2]> = None;
            let mut hold: Option<[f64; 2]> = None;
            for p in &curve {
                let e = p.effort * p.dir;
                if e > tiny && push.is_none_or(|[v, _]| e > v) {
                    push = Some([e, p.x]);
                }
                if e < -tiny && hold.is_none_or(|[v, _]| -e > v) {
                    hold = Some([-e, p.x]);
                }
            }
            let mut reverses = Vec::new();
            let mut last_sign = 0.0;
            let mut last_pt: Option<(f64, f64)> = None;
            for p in &curve {
                let e = p.effort * p.dir;
                if e.abs() <= tiny {
                    continue;
                }
                if let Some((x0, e0)) = last_pt {
                    if e.signum() != last_sign {
                        reverses.push(x0 + (p.x - x0) * e0 / (e0 - e));
                    }
                }
                last_sign = e.signum();
                last_pt = Some((p.x, e));
            }
            let mut parts = Vec::new();
            let at = |x: f64| format!("{}={}{}", j.name, fmt(x), j.unit_label());
            if let Some([v, x0]) = push {
                parts.push(format!("must push up to {} {unit} (at {})", sig(v), at(x0)));
            }
            if let Some([v, x0]) = hold {
                parts.push(format!(
                    "must hold back up to {} {unit} (at {})",
                    sig(v),
                    at(x0)
                ));
            }
            match reverses.len() {
                0 => {}
                1..=3 => parts.push(format!(
                    "the effort changes sign at {}",
                    reverses
                        .iter()
                        .map(|&x| at(x))
                        .collect::<Vec<_>>()
                        .join(", ")
                )),
                k => parts.push(format!("the effort changes sign {k} times")),
            }
            if parts.is_empty() {
                parts.push("needs no effort".into());
            }
            let e_end = last.effort * last.dir;
            let end = if e_end.abs() <= tiny {
                "nothing to hold at the end".to_string()
            } else if e_end > 0.0 {
                format!(
                    "at the end it must hold {} {unit} against the loads",
                    sig(e_end)
                )
            } else {
                format!(
                    "at the end the loads push it on with {} {unit}, so a stop there holds it",
                    sig(-e_end)
                )
            };
            let kept = if m.has_energy() || !x.bands.is_empty() {
                format!(
                    "; {springs} {} N·mm at the end (peak {})",
                    sig(stored.last().copied().unwrap_or(0.0)),
                    sig(stored.iter().copied().fold(0.0, f64::max))
                )
            } else {
                String::new()
            };
            lines.push(format!(
                "effort on {} (gravity, loads and springs): {}; {end}{kept}",
                j.name,
                parts.join("; ")
            ));
            if effort.is_none() {
                let peak = curve
                    .iter()
                    .max_by(|a, b| a.effort.abs().total_cmp(&b.effort.abs()))
                    .copied()
                    .unwrap_or(last);
                effort = Some(Effort {
                    drive: j.name.clone(),
                    unit: unit.into(),
                    peak: peak.effort,
                    at: peak.x,
                    stored_end: stored.last().copied().unwrap_or(0.0),
                    stored_peak: stored.iter().copied().fold(0.0, f64::max),
                });
            }
            drives.push(DriveLoad {
                drive: j.name.clone(),
                unit: unit.into(),
                push,
                hold_back: hold,
                reverses,
                end: last.effort,
                end_dir: last.dir,
                curve,
            });
        }
    }

    if let Some((k, j, d)) = crate::loads::statics::runaway(m, run) {
        let jt = &m.joints[j];
        issues += 1;
        lines.push(format!(
            "ERROR {} does not come to rest at {}: the loads keep moving it ({}{} further on a second try); give it a stop (range=), a spring or a drive",
            jt.name,
            drive_label(m, run.frames[k].s),
            fmt(d),
            jt.unit_label()
        ));
    }

    // Slots.
    let mut slots = Vec::new();
    for sl in &x.slots {
        let len = sl.path.len();
        let vals: Vec<f64> = run.frames.iter().map(|f| sl.s0 + f.q[sl.var]).collect();
        if vals.is_empty() {
            continue;
        }
        let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let (pin, slotted) = (&m.bodies[sl.pin], &m.bodies[sl.slotted]);
        let mut min_gap: Option<f64> = None;
        for f in &run.frames {
            let t = m.transforms(&f.q);
            let rep = sculta_core::spatial::clearance(
                &transformed(&pin.mesh, &t[sl.pin]),
                &transformed(&slotted.mesh, &t[sl.slotted]),
            );
            let g = if rep.intersecting {
                0.0
            } else {
                rep.min_distance
            };
            min_gap = Some(min_gap.map_or(g, |x| x.min(g)));
        }
        let mut notes = Vec::new();
        let mut ok = true;
        let first_off = |end: i8| {
            let word = if end < 0 { "the start" } else { "the end" };
            events
                .iter()
                .find(|e| e.kind == "slot_end" && e.subject == sl.name && e.text.contains(word))
                .map(|e| e.at.clone())
                .unwrap_or_else(|| {
                    let k = vals
                        .iter()
                        .position(|&v| if end < 0 { v < 0.0 } else { v > len })
                        .unwrap_or(0);
                    drive_label(m, run.frames[k].s)
                })
        };
        if lo < -1e-6 * m.length_scale {
            ok = false;
            notes.push(format!(
                "ERROR the pin runs {} mm off the start of the slot (from {}), reaching {} on {}: extend the slot's start by that much or shorten the stroke",
                fmt(-lo * mm),
                first_off(-1),
                v3(sl.path.point(lo)),
                slotted.name
            ));
        }
        if hi > len + 1e-6 * m.length_scale {
            ok = false;
            notes.push(format!(
                "ERROR the pin runs {} mm off the end of the slot (from {}), reaching {} on {}: lengthen the slot to {} mm or shorten the stroke",
                fmt((hi - len) * mm),
                first_off(1),
                v3(sl.path.point(hi)),
                slotted.name,
                fmt((hi - lo.min(0.0)) * mm)
            ));
        }
        if !ok {
            issues += 1;
        }
        let gap = min_gap
            .map(|g| {
                if g <= 0.0 {
                    format!(
                        "; {} touches {} somewhere along the path",
                        pin.name, slotted.name
                    )
                } else {
                    format!(
                        "; {} clears {} by {} mm or more over the path",
                        pin.name,
                        slotted.name,
                        fmt(g * mm)
                    )
                }
            })
            .unwrap_or_default();
        lines.push(format!(
            "slot {} ({}, {} mm in {}): the pin uses {}..{} mm, {} mm spare at the start and {} at the end{gap}",
            sl.name,
            sl.path.kind(),
            fmt(len * mm),
            slotted.name,
            fmt(lo * mm),
            fmt(hi * mm),
            fmt(lo * mm),
            fmt((len - hi) * mm),
        ));
        for n in &notes {
            lines.push(format!("  {n}"));
        }
        slots.push(SlotReport {
            name: sl.name.clone(),
            kind: sl.path.kind().into(),
            length: len * mm,
            used: [lo * mm, hi * mm],
            spare: [lo * mm, (len - hi) * mm],
            min_gap,
            ok,
            notes,
        });
    }

    // Engagement windows.
    let mut engages = Vec::new();
    for (k, e) in x.engages.iter().enumerate() {
        let jw = &m.joints[e.by];
        let on = run
            .refs
            .iter()
            .filter(|r| r.get(x.ref_base + k).is_some_and(|s| s[0] > 0.5))
            .count();
        let (ja, jb) = (&m.joints[e.a], &m.joints[e.b]);
        let fa = if ja.kind.is_angular() {
            180.0 / std::f64::consts::PI
        } else {
            1.0
        };
        let fb = if jb.kind.is_angular() {
            180.0 / std::f64::consts::PI
        } else {
            1.0
        };
        let s = format!(
            "engage {}: {} = {} x {} while {} is in {}..{}{}; engaged in {} of {} poses",
            e.name,
            jb.name,
            fmt(e.ratio * fb / fa),
            ja.name,
            jw.name,
            fmt(jw.to_user(e.lo)),
            fmt(jw.to_user(e.hi)),
            jw.unit_label(),
            on,
            run.refs.len()
        );
        engages.push(s.clone());
        lines.push(s);
    }

    // Mechanical advantage.
    let mut advantages = Vec::new();
    for a in &x.advantages {
        let (ji, jo) = (&m.joints[a.input], &m.joints[a.output]);
        let ma_at = |q: &[f64], r: &crate::mechanism::AngleRefs, s: f64| -> Option<f64> {
            let din = events::joint_delta(m, q, r, s, a.input)?;
            let dout = events::joint_delta(m, q, r, s, a.output)?;
            let num = (a.arm * din).abs();
            let den = (a.out_arm * dout).abs();
            Some(if den <= 1e-6 * num { 1e6 } else { num / den })
        };
        let mut curve = Vec::new();
        for (f, r) in run.frames.iter().zip(&run.refs) {
            if let Some(v) = ma_at(&f.q, r, f.s) {
                curve.push([ji.to_user(events::joint_value(m, &f.q, a.input)), v]);
            }
        }
        let dc_events: Vec<&Event> = events
            .iter()
            .filter(|e| e.kind == "dead_centre" && e.subject == a.name)
            .collect();
        let input_at = |s: f64| -> Option<f64> {
            // Interpolate the input between the frames around s.
            let k = run.frames.iter().position(|f| f.s >= s)?;
            if k == 0 {
                return Some(events::joint_value(m, &run.frames[0].q, a.input));
            }
            let (f0, f1) = (&run.frames[k - 1], &run.frames[k]);
            let (x0, x1) = (
                events::joint_value(m, &f0.q, a.input),
                events::joint_value(m, &f1.q, a.input),
            );
            Some(x0 + (x1 - x0) * (s - f0.s) / (f1.s - f0.s).max(1e-15))
        };
        let dcs: Vec<f64> = dc_events
            .iter()
            .filter_map(|e| input_at(e.s))
            .map(|v| ji.to_user(v))
            .collect();
        let mut notes = Vec::new();
        let ul = ji.unit_label();
        let at = |v: f64| format!("{}={}{}", ji.name, fmt(v), ul);
        let arm = if ji.kind.is_angular() {
            format!(" (input pushed {} mm from its axis)", fmt(a.arm * mm))
        } else {
            String::new()
        };
        if curve.len() >= 2 {
            let first = curve[0];
            let min = curve
                .iter()
                .copied()
                .min_by(|p, q| p[1].total_cmp(&q[1]))
                .unwrap_or(first);
            let mut head = format!(
                "advantage {}{arm}: {} at the start, at least {} (at {})",
                a.name,
                sig(first[1]),
                sig(min[1]),
                at(min[0])
            );
            let mut near: Option<f64> = None;
            let near_step = if ji.kind.is_angular() { 2.0 } else { 0.2 / mm };
            if let (Some(&dc), Some(ev)) = (dcs.first(), dc_events.first()) {
                // Advantage a little before the first dead centre.
                let k = run.frames.iter().position(|f| f.s >= ev.s).unwrap_or(0);
                let before = run.frames[..k]
                    .iter()
                    .rposition(|f| {
                        (ji.to_user(events::joint_value(m, &f.q, a.input)) - dc).abs() >= near_step
                    })
                    .unwrap_or(0);
                let f0 = &run.frames[before];
                let x0 = ji.to_user(events::joint_value(m, &f0.q, a.input));
                let target = dc - near_step * (dc - x0).signum();
                // Path position of the target by linear interpolation of the input in s.
                let s_t = if (dc - x0).abs() > 1e-12 {
                    f0.s + (ev.s - f0.s) * (target - x0) / (dc - x0)
                } else {
                    f0.s
                };
                if let Some((q, r)) = m.pose_at(&f0.q, &run.refs[before], s_t) {
                    near = ma_at(&q, &r, s_t);
                }
                if let Some(v) = near {
                    head.push_str(&format!(
                        ", {} at {} ({}{} before dead centre)",
                        sig(v),
                        at(target),
                        fmt(near_step),
                        if ji.kind.is_angular() { "°" } else { " mm" }
                    ));
                }
            } else {
                let max = curve
                    .iter()
                    .copied()
                    .max_by(|p, q| p[1].total_cmp(&q[1]))
                    .unwrap_or(first);
                head.push_str(&format!(", at most {} (at {})", sig(max[1]), at(max[0])));
            }
            notes.push(head);
            if let Some(&dc) = dcs.first() {
                let end = curve.last().map(|p| p[0]).unwrap_or(dc);
                let over = (end - dc).abs();
                let unit = if ji.kind.is_angular() { "°" } else { " mm" };
                let verdict = if dcs.len() > 1 {
                    format!("it passes {} dead centres", dcs.len())
                } else if !ji.kind.is_angular() {
                    format!("the travel ends {}{unit} past it", fmt(over))
                } else if over < 1.0 {
                    format!(
                        "the travel ends only {}° past it: a knock can open it; aim for 2-5° over centre against a stop",
                        fmt(over)
                    )
                } else if over <= 8.0 {
                    format!(
                        "the travel ends {}° past it, against its stop: it locks over centre",
                        fmt(over)
                    )
                } else {
                    format!(
                        "the travel ends {}° past it: far over centre, the clamp slackens again; stop it 2-5° past",
                        fmt(over)
                    )
                };
                notes.push(format!("  dead centre at {}; {verdict}", at(dc)));
            }
            if let Some(h) = a.hand {
                let mut s = format!(
                    "  with {} N at the input: {} N out at the start, at least {} N",
                    fmt(h),
                    sig(h * first[1]),
                    sig(h * min[1])
                );
                if let Some(v) = near {
                    s.push_str(&format!(
                        ", {} N {}{} before dead centre (the ideal figure: friction and flex in printed parts take a large share)",
                        sig(h * v),
                        fmt(near_step),
                        if ji.kind.is_angular() { "°" } else { " mm" }
                    ));
                }
                notes.push(s);
            }
        }
        lines.extend(notes.iter().cloned());
        advantages.push(AdvantageReport {
            name: a.name.clone(),
            input: ji.name.clone(),
            output: jo.name.clone(),
            curve,
            dead_centres: dcs,
            hand: a.hand,
            notes,
        });
    }

    Analysis {
        report: Some(LoadsReport {
            gravity: x.gravity.map(|g| [g.g, g.dir.x, g.dir.y, g.dir.z]),
            masses,
            forces,
            bands,
            drives,
            slots,
            engages,
            advantages,
            issues,
            lines,
        }),
        events,
        effort,
    }
}

/// Append the loads lines and the event timeline to a `check` report.
pub fn write(rep: Option<&LoadsReport>, events: &[Event], o: &mut String) {
    if let Some(r) = rep {
        for l in &r.lines {
            o.push_str(&format!("  {l}\n"));
        }
    }
    if events.is_empty() {
        return;
    }
    o.push_str(&format!("  events ({}):\n", events.len()));
    let shown = 16;
    for e in events.iter().take(shown) {
        o.push_str(&format!("    {} ({:.0}%): {}\n", e.at, e.s * 100.0, e.text));
    }
    if events.len() > shown {
        o.push_str(&format!(
            "    ... and {} more (see --json)\n",
            events.len() - shown
        ));
    }
}
