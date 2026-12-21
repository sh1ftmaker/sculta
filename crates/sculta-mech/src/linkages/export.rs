//! `sculta-mech export model.sculta -o path.svg | path.csv`: the paths recorded by `trace(...)`.

use super::report::{self, fmt, TraceReport};
use crate::rigid::Rigid;
use crate::session::Session;
use std::fmt::Write as _;

const COLOURS: &[&str] = &[
    "#d1495b", "#00798c", "#edae49", "#30638e", "#66a182", "#8d5a97",
];

/// The traced paths over `samples` steps of the drive, as SVG (1 unit = 1 mm on paper) or CSV.
pub fn trace_file(s: &Session, ext: &str, samples: Option<usize>) -> Result<Vec<u8>, String> {
    let m = s.mech()?;
    if m.traces.is_empty() {
        return Err(
            "no trace(...) declared: add trace(part, point=(x, y, z)), or build with fourbar(..., point=) or linkage(...)"
                .into(),
        );
    }
    let run = m.run(samples.unwrap_or(360).clamp(8, 5000));
    if run.frames.len() < 2 {
        return Err(
            "the mechanism does not move from its start pose (it binds), so there is no path"
                .into(),
        );
    }
    let poses: Vec<Vec<Rigid>> = run.frames.iter().map(|f| m.transforms(&f.q)).collect();
    let (traces, drive, unit) = report::trace_run(m, &run, &poses);
    if let Some((sb, _)) = run.bind {
        eprintln!(
            "note: the drive binds part-way (at {:.0}% of the path); the paths stop there",
            sb * 100.0
        );
    }
    match ext {
        "csv" => Ok(csv(&traces, &drive, &unit).into_bytes()),
        _ => Ok(svg(s, &traces).into_bytes()),
    }
}

fn csv(traces: &[TraceReport], drive: &str, unit: &str) -> String {
    let mut o = String::new();
    let label = if unit == "°" {
        format!("{drive}_deg")
    } else {
        drive.to_string()
    };
    let _ = writeln!(o, "trace,step,{label},x,y,z");
    for t in traces {
        for (k, p) in t.points.iter().enumerate() {
            let _ = writeln!(
                o,
                "{},{k},{},{},{},{}",
                t.name,
                fmt(t.drive.get(k).copied().unwrap_or(0.0)),
                fmt(p.x),
                fmt(p.y),
                fmt(p.z)
            );
        }
    }
    o
}

fn svg(s: &Session, traces: &[TraceReport]) -> String {
    let mm = s.mech.as_ref().map(|m| m.unit_mm).unwrap_or(1.0);
    let get = |p: &sculta_core::math::Vec3, k: usize| [p.x, p.y, p.z][k];
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for t in traces {
        for k in 0..3 {
            lo[k] = lo[k].min(t.min[k]);
            hi[k] = hi[k].max(t.max[k]);
        }
    }
    // Fixed pivots, drawn too so a 1:1 print of the drawing can be laid on the base.
    let pivots: Vec<sculta_core::math::Vec3> = s
        .mech
        .as_ref()
        .map(|m| {
            m.joints
                .iter()
                .filter(|j| {
                    matches!(j.kind, crate::decl::JointKind::Revolute)
                        && j.parent
                            .is_none_or(|p| !m.joints.iter().any(|x| x.child == p))
                })
                .map(|j| j.at)
                .collect()
        })
        .unwrap_or_default();
    let (tlo, thi) = (lo, hi);
    for p in &pivots {
        for k in 0..3 {
            lo[k] = lo[k].min(get(p, k));
            hi[k] = hi[k].max(get(p, k));
        }
    }
    // Draw on the two axes the paths spread over most (x across, y up for a planar linkage).
    let mut axes = [0usize, 1, 2];
    axes.sort_by(|&a, &b| {
        (thi[b] - tlo[b])
            .total_cmp(&(thi[a] - tlo[a]))
            .then(a.cmp(&b))
    });
    let (ha, va) = if axes[0] < axes[1] {
        (axes[0], axes[1])
    } else {
        (axes[1], axes[0])
    };
    let names = ["x", "y", "z"];
    let margin = 10.0;

    // Legend: two lines a trace at 3 mm type (about 1.7 mm a character).
    let mut legend: Vec<(usize, String)> = Vec::new();
    for (i, t) in traces.iter().enumerate() {
        legend.push((
            i,
            format!(
                "{} on {}: {} x {} mm ({}{}), path {} mm{}",
                t.name,
                t.part,
                fmt((t.max[ha] - t.min[ha]) * mm),
                fmt((t.max[va] - t.min[va]) * mm),
                names[ha],
                names[va],
                fmt(t.length * mm),
                if t.closed { ", closed" } else { "" }
            ),
        ));
        if let Some(st) = &t.straight {
            legend.push((
                i,
                format!(
                    "straight for {} mm within ±{} mm (thick line)",
                    fmt(st.length * mm),
                    fmt(st.deviation * mm)
                ),
            ));
        }
    }
    let text_w = legend
        .iter()
        .map(|(_, l)| l.chars().count() as f64 * 1.7)
        .fold(0.0, f64::max);
    let plot_w = ((hi[ha] - lo[ha]) * mm).max(1.0) + 2.0 * margin;
    let w = plot_w.max(text_w + 2.0 * margin + 14.0);
    let plot_h = ((hi[va] - lo[va]) * mm).max(1.0) + 2.0 * margin;
    let h = plot_h + 4.5 * legend.len() as f64 + 8.0;
    let x = |u: f64| margin + (u - lo[ha]) * mm;
    let y = |u: f64| margin + (hi[va] - u) * mm;
    let mut o = String::new();
    let _ = writeln!(
        o,
        r#"<svg xmlns="http://www.w3.org/2000/svg" width="{w:.2}mm" height="{h:.2}mm" viewBox="0 0 {w:.2} {h:.2}" font-family="sans-serif">"#
    );
    let _ = writeln!(
        o,
        r##"<rect x="0" y="0" width="{w:.2}" height="{h:.2}" fill="#ffffff"/>"##
    );
    // 10 mm grid aligned to the model's own coordinates.
    let mut grid = String::new();
    let g0 = ((lo[ha] * mm - margin) / 10.0).floor() as i64;
    let g1 = ((hi[ha] * mm + margin) / 10.0).ceil() as i64;
    for i in g0..=g1 {
        let gx = x(i as f64 * 10.0 / mm);
        if (0.0..=w).contains(&gx) {
            let _ = write!(grid, "M{gx:.2} 0V{plot_h:.2}");
        }
    }
    let g0 = ((lo[va] * mm - margin) / 10.0).floor() as i64;
    let g1 = ((hi[va] * mm + margin) / 10.0).ceil() as i64;
    for i in g0..=g1 {
        let gy = y(i as f64 * 10.0 / mm);
        if (0.0..=plot_h).contains(&gy) {
            let _ = write!(grid, "M0 {gy:.2}H{w:.2}");
        }
    }
    let _ = writeln!(
        o,
        r##"<path d="{grid}" stroke="#e4e4e4" stroke-width="0.2" fill="none"/>"##
    );
    for p in &pivots {
        let _ = writeln!(
            o,
            r##"<circle cx="{:.2}" cy="{:.2}" r="1.6" fill="none" stroke="#999999" stroke-width="0.3"/>"##,
            x(get(p, ha)),
            y(get(p, va))
        );
    }
    for (i, t) in traces.iter().enumerate() {
        let c = COLOURS[i % COLOURS.len()];
        let pts: Vec<String> = t
            .points
            .iter()
            .map(|p| format!("{:.3},{:.3}", x(get(p, ha)), y(get(p, va))))
            .collect();
        let tag = if t.closed { "polygon" } else { "polyline" };
        let _ = writeln!(
            o,
            r#"<{tag} points="{}" fill="none" stroke="{c}" stroke-width="0.35" stroke-linejoin="round"/>"#,
            pts.join(" ")
        );
        if let Some(p) = t.points.first() {
            let _ = writeln!(
                o,
                r#"<circle cx="{:.3}" cy="{:.3}" r="0.8" fill="{c}"/>"#,
                x(get(p, ha)),
                y(get(p, va))
            );
        }
        if let Some(st) = &t.straight {
            // The straight stretch, drawn heavier: the points within its drive span (which wraps
            // past the end of a closed path when `to` < `from`).
            let n = t.points.len();
            let inside = |d: f64| {
                if st.to >= st.from {
                    d >= st.from - 1e-9 && d <= st.to + 1e-9
                } else {
                    d >= st.from - 1e-9 || d <= st.to + 1e-9
                }
            };
            let start = (0..n)
                .find(|&k| (t.drive[k] - st.from).abs() < 1e-9)
                .unwrap_or(0);
            let mut seg: Vec<String> = Vec::new();
            for i in 0..n {
                let k = (start + i) % n;
                if !inside(t.drive[k]) {
                    break;
                }
                let p = t.points[k];
                seg.push(format!("{:.3},{:.3}", x(get(&p, ha)), y(get(&p, va))));
            }
            if seg.len() >= 2 {
                let _ = writeln!(
                    o,
                    r#"<polyline points="{}" fill="none" stroke="{c}" stroke-opacity="0.45" stroke-width="1.2" stroke-linecap="round"/>"#,
                    seg.join(" ")
                );
            }
        }
    }
    for (row, (i, line)) in legend.iter().enumerate() {
        let _ = writeln!(
            o,
            r#"<text x="{margin:.2}" y="{:.2}" font-size="3" fill="{}">{line}</text>"#,
            plot_h + 4.5 * (row as f64 + 1.0),
            COLOURS[i % COLOURS.len()]
        );
    }
    // 10 mm scale bar.
    let by = plot_h - 3.0;
    let bx = w - 4.0 - 10.0;
    let _ = writeln!(
        o,
        r##"<path d="M{bx:.2} {by:.2}h10" stroke="#333333" stroke-width="0.5"/><text x="{bx:.2}" y="{:.2}" font-size="3" fill="#333333">10 mm</text>"##,
        by - 1.2
    );
    o.push_str("</svg>\n");
    o
}
