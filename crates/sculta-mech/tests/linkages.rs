//! Linkages: builders and presets, four-bar checks against closed forms, coupler curves and
//! slider strokes.

use sculta_mech::analysis::Report;
use sculta_mech::linkages::{trace_file, FourBar};
use sculta_mech::session::{load, Session};

fn example(name: &str) -> Session {
    let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example script");
    load(&src, &[]).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

fn checked(s: &Session, samples: usize) -> Report {
    let (_, rep) = s.check(Some(samples)).expect("check");
    assert!(rep.completed, "{}", rep.text());
    rep
}

fn loop_with<'a>(rep: &'a Report, link: &str) -> &'a FourBar {
    rep.linkage
        .four_bars
        .iter()
        .find(|f| f.links.iter().any(|l| l == link))
        .unwrap_or_else(|| panic!("no four-bar with {link}:\n{}", rep.text()))
}

/// Circle-circle intersection on the left of a->b (side 1) or the right (side -1).
fn dyad(a: [f64; 2], ra: f64, b: [f64; 2], rb: f64, side: f64) -> [f64; 2] {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let d = dx.hypot(dy);
    let x = (ra * ra - rb * rb + d * d) / (2.0 * d);
    let h = (ra * ra - x * x).max(0.0).sqrt();
    [
        a[0] + (x * dx - side * h * dy) / d,
        a[1] + (x * dy + side * h * dx) / d,
    ]
}

#[test]
fn grashof_classes_of_known_linkages() {
    let class = |src: &str, link: &str| {
        let s = script(src);
        let rep = checked(&s, 72);
        loop_with(&rep, link).class.clone()
    };
    assert_eq!(
        class(
            r#"units("mm")
fourbar(40, 10, 35, 30)"#,
            "fourbar_crank"
        ),
        "crank-rocker"
    );
    // Shortest link is the frame: both side links turn fully.
    let s = script(
        r#"units("mm")
fourbar(10, 30, 35, 40, w=6, base=false)"#,
    );
    let rep = checked(&s, 72);
    let f = loop_with(&rep, "fourbar_crank");
    assert_eq!(f.class, "double-crank", "{}", rep.text());
    assert!(f.input_turns && f.output_swing.is_none(), "{}", rep.text());
    // Chebyshev's lambda: Grashof with the coupler shortest.
    assert_eq!(
        class(
            r#"units("mm")
linkage("chebyshev")"#,
            "chebyshev_coupler"
        ),
        "double-rocker"
    );
    // Watt: non-Grashof.
    assert_eq!(
        class(
            r#"units("mm")
linkage("watt")"#,
            "watt_coupler"
        ),
        "triple-rocker"
    );
    // The pantograph's parallelogram has s + l = p + q.
    assert_eq!(
        class(
            r#"units("mm")
linkage("pantograph")"#,
            "pantograph_pen_arm"
        ),
        "change point"
    );
}

#[test]
fn transmission_angle_and_time_ratio_match_closed_form() {
    // Frame d, crank a, coupler b, rocker c.
    let (d, a, b, c) = (40.0f64, 10.0f64, 35.0f64, 30.0f64);
    let s = script(
        r#"units("mm")
fourbar(40, 10, 35, 30, name="fb")"#,
    );
    let rep = checked(&s, 360);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let f = loop_with(&rep, "fb_crank");
    for (got, want) in f.lengths.iter().zip([d, a, b, c]) {
        assert!((got - want).abs() < 1e-9, "{:?}", f.lengths);
    }
    // cos mu = (b^2 + c^2 - a^2 - d^2 + 2ad cos theta) / 2bc: extremes at theta = 0 and 180.
    let mu = |th: f64| {
        ((b * b + c * c - a * a - d * d + 2.0 * a * d * th.cos()) / (2.0 * b * c))
            .acos()
            .to_degrees()
    };
    let [lo, hi] = f.transmission.expect("transmission");
    assert!((lo - mu(0.0)).abs() < 0.02, "min {lo} vs {}", mu(0.0));
    assert!((hi - mu(std::f64::consts::PI)).abs() < 0.02, "max {hi}");
    // Rocker extremes where crank and coupler line up (|AC| = b + a and b - a).
    let psi = |l: f64| {
        ((l * l + d * d - c * c) / (2.0 * l * d))
            .acos()
            .to_degrees()
    };
    let alpha = psi(b - a) - psi(b + a);
    let tr = (180.0 + alpha) / (180.0 - alpha);
    let got = f.time_ratio.expect("time ratio");
    assert!((got - tr).abs() < 0.002, "time ratio {got} vs {tr}");
    assert_eq!(f.dead_centres.len(), 2, "{}", rep.text());
    assert!(f.toggles.is_empty());
}

#[test]
fn low_transmission_angle_is_an_error_until_accepted() {
    let s = script(
        r#"units("mm")
linkage("jansen")"#,
    );
    let rep = checked(&s, 72);
    assert!(rep.issues >= 1, "{}", rep.text());
    assert!(
        rep.text().contains("ERROR transmission angle"),
        "{}",
        rep.text()
    );
    let rep = checked(&example("jansen_leg"), 72);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!(
        rep.text().contains("transmission angle drops to 8."),
        "{}",
        rep.text()
    );
}

#[test]
fn jansen_foot_path_matches_the_holy_numbers() {
    // Independent sweep of Jansen's leg (crank at the origin, fixed pivot at (-38, -7.8)).
    let o = [0.0, 0.0];
    let bp = [-38.0, -7.8];
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for k in 0..3600 {
        let th = (k as f64 / 10.0).to_radians();
        let a = [o[0] + 15.0 * th.cos(), o[1] + 15.0 * th.sin()];
        let cc = dyad(a, 50.0, bp, 41.5, -1.0);
        let e = dyad(a, 61.9, bp, 39.3, 1.0);
        let dd = dyad(cc, 55.8, bp, 40.1, -1.0);
        let f = dyad(dd, 39.4, e, 36.7, -1.0);
        let g = dyad(f, 65.7, e, 49.0, -1.0);
        for i in 0..2 {
            lo[i] = lo[i].min(g[i]);
            hi[i] = hi[i].max(g[i]);
        }
    }
    let rep = checked(&example("jansen_leg"), 720);
    let t = rep
        .linkage
        .traces
        .iter()
        .find(|t| t.name == "leg_path")
        .expect("foot trace");
    assert!(t.closed);
    for i in 0..2 {
        assert!(
            (t.min[i] - lo[i]).abs() < 0.05,
            "min {i}: {} vs {}",
            t.min[i],
            lo[i]
        );
        assert!(
            (t.max[i] - hi[i]).abs() < 0.05,
            "max {i}: {} vs {}",
            t.max[i],
            hi[i]
        );
    }
    // The flat bottom: a long stretch within a fraction of a millimetre.
    let st = t.straight.as_ref().expect("straight stretch");
    assert!(st.length > 35.0 && st.deviation < 0.2, "{st:?}");
}

#[test]
fn straight_line_linkages_are_straight() {
    // Chebyshev: about 0.1 mm off over 25 mm.
    let rep = checked(&script("units(\"mm\")\nlinkage(\"chebyshev\")"), 240);
    let t = &rep.linkage.traces[0];
    assert!(t.max[0] - t.min[0] > 25.0, "{}", rep.text());
    assert!(t.max[1] - t.min[1] < 0.1, "{}", rep.text());
    // Hoeken: the straight stretch runs about two thirds of the way round.
    let rep = checked(&example("hoeken_straight"), 360);
    let st = rep.linkage.traces[0].straight.as_ref().expect("straight");
    assert!(st.length > 65.0 && st.deviation < 0.2, "{st:?}");
    // Peaucellier-Lipkin: exact.
    let rep = checked(&script("units(\"mm\")\nlinkage(\"peaucellier\")"), 120);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let t = &rep.linkage.traces[0];
    assert!(t.max[0] - t.min[0] < 1e-4, "{}", rep.text());
    assert!(t.max[1] - t.min[1] > 35.0, "{}", rep.text());
}

#[test]
fn quick_return_time_ratio_matches_closed_form() {
    let rep = checked(&example("quick_return"), 720);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let ram = rep
        .linkage
        .strokes
        .iter()
        .find(|s| s.joint == "ram")
        .expect("ram stroke");
    assert!((ram.stroke - 50.0).abs() < 0.01, "{ram:?}");
    let beta = (10.0f64 / 34.0).asin().to_degrees();
    let tr = (180.0 + 2.0 * beta) / (180.0 - 2.0 * beta);
    assert!(
        (ram.time_ratio - tr).abs() < 0.003,
        "{} vs {tr}",
        ram.time_ratio
    );
    assert!((ram.out_deg - (180.0 + 2.0 * beta)).abs() < 0.3, "{ram:?}");
}

#[test]
fn offset_crank_slider_and_scotch_yoke_strokes() {
    let rep = checked(&example("crank_slider"), 720);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let s = &rep.linkage.strokes[0];
    let (r, l, e) = (12.0f64, 40.0f64, 6.0f64);
    let stroke = ((l + r).powi(2) - e * e).sqrt() - ((l - r).powi(2) - e * e).sqrt();
    assert!((s.stroke - stroke).abs() < 0.01, "{s:?} vs {stroke}");
    let alpha = ((e / (l - r)).asin() - (e / (l + r)).asin()).to_degrees();
    let tr = (180.0 + alpha) / (180.0 - alpha);
    assert!(
        (s.time_ratio - tr).abs() < 0.002,
        "{} vs {tr}",
        s.time_ratio
    );

    let rep = checked(&example("scotch_yoke"), 360);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let s = rep
        .linkage
        .strokes
        .iter()
        .find(|s| s.joint == "stroke")
        .expect("yoke stroke");
    assert!((s.stroke - 24.0).abs() < 1e-3, "{s:?}");
    assert!((s.time_ratio - 1.0).abs() < 1e-3, "{s:?}");
}

#[test]
fn trace_exports_svg_and_csv() {
    let s = example("coupler_curve");
    let svg = String::from_utf8(trace_file(&s, "svg", Some(90)).expect("svg")).expect("utf8");
    assert!(svg.starts_with("<svg") && svg.contains("<polygon"), "{svg}");
    assert!(svg.contains("fb_path") && svg.contains("coupler_mid"));
    let csv = String::from_utf8(trace_file(&s, "csv", Some(90)).expect("csv")).expect("utf8");
    let lines: Vec<&str> = csv.lines().collect();
    assert_eq!(lines[0], "trace,step,drive,drive_value,x,y,z");
    assert!(lines[1].starts_with("fb_path,0,fb_A,0,"), "{}", lines[1]);
    // Two traces, 91 poses each.
    assert_eq!(lines.len(), 1 + 2 * 91);
    let none = script("units(\"mm\")\nfourbar(40, 10, 35, 30, trace=false)");
    assert!(trace_file(&none, "svg", None).is_err());
}

#[test]
fn builder_names_parts_and_reports_mistakes() {
    let s = script(
        r#"units("mm")
p = fourbar(40, 10, 35, 30, point=(17.5, 10), name="arm")
"#,
    );
    for part in ["arm_base", "arm_crank", "arm_coupler", "arm_rocker"] {
        assert!(s.scene.get_part(part).is_ok(), "missing {part}");
    }
    let rep = checked(&s, 48);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!(rep.text().contains("M3x"), "{}", rep.text());
    // Lengths that cannot close.
    let e = load("units(\"mm\")\nfourbar(100, 10, 20, 20)", &[])
        .err()
        .expect("error");
    assert!(e.contains("cannot"), "{e}");
    // Two linkages with one name.
    let e = load(
        "units(\"mm\")\nlinkage(\"hoeken\")\nlinkage(\"hoeken\", drive=false)",
        &[],
    )
    .err()
    .expect("error");
    assert!(e.contains("another name"), "{e}");
    let e = load("units(\"mm\")\nlinkage(\"strandbeest\")", &[])
        .err()
        .expect("error");
    assert!(e.contains("jansen"), "{e}");
}

#[test]
fn linkage_examples_check_clean_and_print() {
    for name in [
        "jansen_leg",
        "hoeken_straight",
        "pantograph",
        "coupler_curve",
        "scotch_yoke",
        "crank_slider",
        "quick_return",
    ] {
        let s = example(name);
        let rep = checked(&s, 48);
        assert_eq!(rep.issues, 0, "{name}:\n{}", rep.text());
        assert!(rep.collisions.is_empty(), "{name}:\n{}", rep.text());
        let (_, warnings) = s.print_scene().expect("print scene");
        assert!(warnings.is_empty(), "{name}: {warnings:?}");
    }
}
