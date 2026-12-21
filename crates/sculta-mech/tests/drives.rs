//! Gear drives end to end: profile shift, Lewis strength, crossed helical and cycloidal drives.

use sculta_mech::analysis::Report;
use sculta_mech::drives::{shift, strength};
use sculta_mech::session::{load, Session};

fn example(name: &str) -> Session {
    let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example script");
    load(&src, &[]).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

fn per_drive(rep: &Report, joint: &str) -> f64 {
    rep.joints
        .iter()
        .find(|j| j.name == joint)
        .unwrap_or_else(|| panic!("joint {joint}"))
        .per_drive
        .expect("rate")
}

fn notes(rep: &Report) -> String {
    rep.couplings
        .iter()
        .flat_map(|c| c.notes.iter().cloned())
        .collect::<Vec<_>>()
        .join("\n")
}

/// Involute function and its inverse by bisection, written out independently of `shift`.
fn inv(a: f64) -> f64 {
    a.tan() - a
}

fn closed_form_cd(z1: f64, z2: f64, m: f64, x1: f64, x2: f64, internal: bool) -> f64 {
    let a0 = 20f64.to_radians();
    let (zs, xs) = if internal {
        (z2 - z1, x2 - x1)
    } else {
        (z2 + z1, x2 + x1)
    };
    let target = 2.0 * a0.tan() * xs / zs + inv(a0);
    let (mut lo, mut hi) = (1e-6, 1.4);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if inv(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * m * zs * a0.cos() / lo.cos()
}

#[test]
fn shifted_centre_distance_matches_closed_form() {
    // KHK's worked examples: external m 3, 12/24 teeth, x 0.6/0.36 -> a = 56.4999;
    // internal m 3, 16 in 24, x 0/0.5 -> a = 13.1683.
    let a = shift::working_cd(12.0, 24.0, 3.0, 20.0, 0.6, 0.36, false);
    assert!((a - 56.4999).abs() < 1e-3, "{a}");
    let a = shift::working_cd(16.0, 24.0, 3.0, 20.0, 0.0, 0.5, true);
    assert!((a - 13.1683).abs() < 1e-3, "{a}");
    for (z1, z2, x1, x2, internal) in [
        (13.0, 39.0, 0.24, 0.0, false),
        (10.0, 30.0, 0.5, -0.2, false),
        (12.0, 48.0, 0.3, 0.3, true),
        (18.0, 60.0, 0.0, 0.0, true),
    ] {
        let got = shift::working_cd(z1, z2, 1.5, 20.0, x1, x2, internal);
        let want = closed_form_cd(z1, z2, 1.5, x1, x2, internal);
        assert!((got - want).abs() < 1e-9, "{z1}/{z2}: {got} vs {want}");
    }

    // The example sits at the working distance and checks clean.
    let s = example("shifted_pinion");
    let (_, rep) = s.check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let n = notes(&rep);
    assert!(n.contains("centre distance 52.465 (standard 52)"), "{n}");
    assert!(!n.contains("undercut"), "{n}");
    assert!((per_drive(&rep, "wheel") + 1.0 / 3.0).abs() < 1e-6);
}

#[test]
fn shift_clears_undercut_and_is_placed_by_gear_cd() {
    let pair = |x: f64| {
        format!(
            r#"units("mm")
cd = gear_cd(13, 39, 2, shift=({x}, 0))
p = spur(13, 2, 10, bore=2.6, shift={x})
w = spur(39, 2, 10, bore=4, at=(cd, 0, 0), rot=(0, 0, mesh_phase(13, 39, 0)))
revolute(p)
revolute(w, at=(cd, 0, 0))
gear_pair(p, w)
"#
        )
    };
    let (_, plain) = script(&pair(0.0)).check(Some(24)).expect("check");
    assert!(notes(&plain).contains("undercut"), "{}", plain.text());
    let (_, shifted) = script(&pair(0.24)).check(Some(24)).expect("check");
    assert!(!notes(&shifted).contains("undercut"), "{}", shifted.text());
    assert_eq!(shifted.issues, 0, "{}", shifted.text());

    // A shifted pinion left at the standard distance is flagged.
    let src = pair(0.6).replace("shift=(0.6, 0))", ")");
    let (_, rep) = script(&src).check(Some(24)).expect("check");
    assert!(rep.issues > 0, "{}", rep.text());
    assert!(
        notes(&rep).contains("ERROR centre distance"),
        "{}",
        rep.text()
    );
}

#[test]
fn lewis_allowable_torque_known_case() {
    // 20 teeth, m 1, 10 mm face, PLA: Y = 0.322 (Shigley table 14-2), allowable
    // 0.3 x 55 = 16.5 MPa, Ft = 16.5 x 10 x 1 x 0.322 = 53.13 N on a 10 mm pitch radius.
    let (_, sigma, tensile) = strength::allowable_mpa("pla").expect("pla");
    assert!((sigma - strength::DERATE * tensile).abs() < 1e-12);
    let cap = strength::capacity(20.0, 1.0, 10.0, 20.0, 0.0, 0.0, false, sigma);
    assert!((cap.y - 0.322).abs() < 1e-9, "{}", cap.y);
    let want = sigma * 10.0 * 1.0 * 0.322 * 10.0;
    assert!((cap.torque_allow - want).abs() < 1e-9);
    if (tensile - 55.0).abs() < 1e-9 {
        assert!(
            (cap.torque_allow - 531.3).abs() < 0.05,
            "{}",
            cap.torque_allow
        );
    }

    let pair = |torque: f64| {
        format!(
            r#"units("mm")
a = spur(20, 1, 10, bore=2)
b = spur(40, 1, 10, bore=2, at=(gear_cd(20, 40, 1), 0, 0), rot=(0, 0, mesh_phase(20, 40, 0)))
revolute(a)
revolute(b, at=(gear_cd(20, 40, 1), 0, 0))
gear_pair(a, b, torque={torque}, material="pla")
"#
        )
    };
    let (_, ok) = script(&pair(0.8 * want)).check(Some(12)).expect("check");
    assert_eq!(ok.issues, 0, "{}", ok.text());
    assert!(notes(&ok).contains("a screen, not a qualification"));
    let (_, over) = script(&pair(1.2 * want)).check(Some(12)).expect("check");
    assert!(over.issues > 0, "{}", over.text());
    assert!(
        notes(&over).contains("widen the face to"),
        "{}",
        over.text()
    );
}

#[test]
fn cycloidal_ratio_is_minus_one_over_lobes() {
    let s = example("cycloidal");
    let (_, rep) = s.check(None).expect("check");
    assert_eq!(rep.dof, 1, "{}", rep.text());
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!((per_drive(&rep, "output") + 1.0 / 11.0).abs() < 1e-6);
    // Discs ride on the eccentric: relative to it they turn -(1 + 1/11) per input turn.
    assert!((per_drive(&rep, "disc1") + 12.0 / 11.0).abs() < 1e-6);
    assert!(notes(&rep).contains("two discs at 180°: balanced"));
}

#[test]
fn cycloid_geometry_limits() {
    let looped = r#"units("mm")
d = cycloid_disc(12, 28, 3, 2.5)
"#;
    let err = load(looped, &[]).err().expect("looping disc refused");
    assert!(err.contains("must be below 1"), "{err}");
    let cusped = r#"units("mm")
d = cycloid_disc(12, 28, 4, 2.2)
"#;
    let err = load(cusped, &[]).err().expect("cusped disc refused");
    assert!(err.contains("curvature"), "{err}");
}

#[test]
fn crossed_helical_ratio_follows_teeth_not_diameters() {
    // 15 and 20 teeth at 30° + 60° on a 90° shaft angle: the pitch diameters are 1:2.31 but the
    // ratio is 15:20.
    let src = r#"units("mm")
mn = 1.5
a = crossed_cd(15, 20, mn, 30, 90)
g1 = crossed_helical(15, mn, 8, helix=30, bore=2.6, phase=tooth_phase(15, 90) + 180/15)
g2 = crossed_helical(20, mn, 8, helix=60, bore=2.6, phase=tooth_phase(20, -90), rot=(0, 90, 0), at=(0, a, 0))
revolute(g1, axis="z")
revolute(g2, at=(0, a, 0), axis="x")
gear_pair(g1, g2)
"#;
    let (_, rep) = script(src).check(Some(24)).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!(
        (per_drive(&rep, "g2").abs() - 0.75).abs() < 1e-6,
        "{}",
        rep.text()
    );

    let s = example("crossed_helical");
    let (_, rep) = s.check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!((per_drive(&rep, "output") - 0.5).abs() < 1e-6);

    // Opposite hands at 45/45 cannot mesh on a 90° shaft angle.
    let bad = src
        .replace("helix=30", "helix=45")
        .replace("helix=60", "helix=-45")
        .replace(
            "crossed_cd(15, 20, mn, 30, 90)",
            "crossed_cd(15, 20, mn, 45, 90)",
        );
    let (_, rep) = script(&bad).check(Some(12)).expect("check");
    assert!(rep.issues > 0, "{}", rep.text());
    assert!(notes(&rep).contains("opposite hands"), "{}", rep.text());
}
