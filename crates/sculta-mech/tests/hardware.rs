//! Standard hardware: dimensions against the tables, the checks on them, and the examples.

use sculta_core::math::Vec3;
use sculta_core::PolyMesh;
use sculta_mech::session::{load, Session};
use std::f64::consts::PI;

fn example(name: &str) -> Session {
    let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example script");
    load(&src, &[]).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

fn part<'a>(s: &'a Session, name: &str) -> &'a PolyMesh {
    s.scene.get_part(name).expect("part")
}

fn radius(p: Vec3) -> f64 {
    (p.x * p.x + p.y * p.y).sqrt()
}

/// Radii of the vertices with z strictly inside (z0, z1).
fn radii(m: &PolyMesh, z0: f64, z1: f64) -> Vec<f64> {
    m.verts
        .iter()
        .filter(|p| p.z > z0 && p.z < z1)
        .map(|&p| radius(p))
        .collect()
}

fn max(v: &[f64]) -> f64 {
    v.iter().copied().fold(f64::NEG_INFINITY, f64::max)
}

fn min(v: &[f64]) -> f64 {
    v.iter().copied().fold(f64::INFINITY, f64::min)
}

/// (d, D, B, inner ring land d1, housing abutment Da max) from the published tables.
const BEARINGS: &[(&str, f64, f64, f64, f64, f64)] = &[
    ("608", 8.0, 22.0, 7.0, 12.15, 20.0),
    ("623", 3.0, 10.0, 4.0, 4.8, 8.8),
    ("625", 5.0, 16.0, 5.0, 8.4, 13.6),
    ("688", 8.0, 16.0, 4.0, 10.5, 14.6),
    ("6800", 10.0, 19.0, 5.0, 12.74, 17.0),
];

#[test]
fn bearing_seat_pockets_match_the_table() {
    for &(kind, _, od, b, d1, da_max) in BEARINGS {
        let s = script(&format!(
            "units(\"mm\")\nplain = bearing_seat(\"{kind}\", ribs=0)\nribbed = bearing_seat(\"{kind}\")\nslip = bearing_seat(\"{kind}\", fit=\"slip\")\n"
        ));
        // Plain press fit: pocket 0.1 mm over the OD, B deep, 0.5 mm lead-in.
        let plain = part(&s, "plain");
        let wall = radii(plain, -b - 0.01, -0.4);
        assert!(
            (max(&wall) - 0.5 * (od + 0.1)).abs() < 1e-6,
            "{kind}: pocket radius {}",
            max(&wall)
        );
        let zmin_pocket = plain
            .verts
            .iter()
            .filter(|p| radius(**p) > 0.5 * od - 0.01)
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min);
        assert!(
            (zmin_pocket + b).abs() < 1e-6,
            "{kind}: depth {}",
            -zmin_pocket
        );
        // The shoulder hole sits between the inner ring land (+ clearance) and Da max, so the
        // ledge carries the outer ring only.
        let hole = max(&radii(plain, -b - 11.0, -b - 0.01));
        assert!(
            2.0 * hole > d1 + 0.6 - 1e-6 && 2.0 * hole < da_max + 1e-6,
            "{kind}: shoulder Ø{}",
            2.0 * hole
        );
        // Slip fit: 0.3 mm over.
        let slip = max(&radii(part(&s, "slip"), -b - 0.01, -0.4));
        assert!(
            (slip - 0.5 * (od + 0.3)).abs() < 1e-6,
            "{kind}: slip {slip}"
        );
        // Crush ribs reach 0.2 mm inside the OD.
        let ribbed = radii(part(&s, "ribbed"), -b + 0.01, -0.7);
        let crest = min(&ribbed
            .into_iter()
            .filter(|r| *r > 0.5 * od - 1.0)
            .collect::<Vec<_>>());
        assert!(
            (crest - 0.5 * (od - 0.2)).abs() < 1e-6,
            "{kind}: rib crest radius {crest}"
        );
    }
}

#[test]
fn shaft_spigot_bears_on_the_inner_ring_only() {
    let s = script("units(\"mm\")\npin = bearing_seat(\"608\", on=\"shaft\")\n");
    let pin = part(&s, "pin");
    // Pin: the bore diameter, the bearing's width long.
    let r_pin = max(&radii(pin, 0.01, 6.7));
    assert!((r_pin - 4.0).abs() < 1e-6, "pin radius {r_pin}");
    // Collar: between the shaft abutment minimum (10) and the inner ring land less clearance.
    let collar = 2.0 * max(&radii(pin, -2.01, -0.01));
    assert!(
        (10.0 - 1e-6..=12.15 - 0.6 + 1e-6).contains(&collar),
        "collar Ø{collar}"
    );
}

#[test]
fn shoulder_on_the_wrong_ring_is_an_error() {
    let s = script("units(\"mm\")\nc = bearing_seat(\"608\", shoulder=11)\n");
    assert!(
        s.decls
            .notes
            .iter()
            .any(|n| n.starts_with("ERROR") && n.contains("inner ring")),
        "{:?}",
        s.decls.notes
    );
    let s = script("units(\"mm\")\nc = bearing_seat(\"608\", shoulder=21)\n");
    assert!(
        s.decls
            .notes
            .iter()
            .any(|n| n.starts_with("ERROR") && n.contains("nothing to sit on")),
        "{:?}",
        s.decls.notes
    );
}

#[test]
fn thin_wall_round_a_press_fit_seat_is_an_issue() {
    let src = |w: f64| {
        format!(
            "units(\"mm\")\nhousing = box({w}, {w}, 10, z0=-10) | cut(bearing_seat(\"608\"))\nshaft8 = cyl(3.5, 30, z0=-12)\nrevolute(shaft8, at=(0, 0, 0))\n"
        )
    };
    let (_, rep) = script(&src(30.0)).check(Some(4)).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let seat = rep
        .warnings
        .iter()
        .find(|w| w.contains("bearing seat"))
        .expect("seat line");
    assert!(seat.contains("wall 3.85 mm"), "{seat}");
    assert!(seat.contains("carries joint shaft8"), "{seat}");
    let (_, rep) = script(&src(25.0)).check(Some(4)).expect("check");
    assert!(rep.issues >= 1, "{}", rep.text());
    assert!(rep.text().contains("ERROR 608"), "{}", rep.text());
}

/// Whether the plate has an open hole of radius `r` centred at (x, y): vertices on that circle
/// and none inside it.
fn has_hole(m: &PolyMesh, x: f64, y: f64, r: f64) -> bool {
    let d = |p: &Vec3| ((p.x - x).powi(2) + (p.y - y).powi(2)).sqrt();
    m.verts.iter().any(|p| (d(p) - r).abs() < 1e-6) && !m.verts.iter().any(|p| d(p) < r - 1e-3)
}

#[test]
fn motor_mount_hole_patterns() {
    let s = script(
        "units(\"mm\")\nn17 = motor_mount(\"nema17\")\nbyj = motor_mount(\"28byj48\", t=4)\nbyj_i = motor_mount(\"28byj48\", t=8, screws=\"insert\")\nn20 = motor_mount(\"n20\", t=3)\n",
    );
    let n17 = part(&s, "n17");
    // 31 mm square pattern, M3 clearance, Ø22 pilot + 0.3.
    for (x, y) in [(15.5, 15.5), (-15.5, 15.5), (-15.5, -15.5), (15.5, -15.5)] {
        assert!(has_hole(n17, x, y, 1.6), "NEMA 17 hole at ({x}, {y})");
    }
    assert!(has_hole(n17, 0.0, 0.0, 11.15), "NEMA 17 pilot");
    // 28BYJ-48: ears 35 apart through the body centre, 8 mm behind the shaft; self-tap 2.9.
    let byj = part(&s, "byj");
    for x in [17.5, -17.5] {
        assert!(has_hole(byj, x, -8.0, 1.45), "28BYJ-48 ear hole at {x}");
    }
    assert!(has_hole(byj, 0.0, 0.0, 4.65), "28BYJ-48 boss");
    // Heat-set inserts: Ø4 blind holes from the top, 6.7 deep.
    let byj_i = part(&s, "byj_i");
    let floor = byj_i
        .verts
        .iter()
        .filter(|p| ((p.x - 17.5).powi(2) + (p.y + 8.0).powi(2)).sqrt() < 2.0 + 1e-6)
        .map(|p| p.z)
        .fold(f64::INFINITY, f64::min);
    assert!(
        (floor - (8.0 - 6.7)).abs() < 1e-6,
        "insert hole floor {floor}"
    );
    // N20: M1.6 clearance 9 mm apart.
    let n20 = part(&s, "n20");
    for x in [4.5, -4.5] {
        assert!(has_hole(n20, x, 0.0, 1.0), "N20 hole at {x}");
    }
    assert!(
        s.decls.notes.iter().any(|n| n.contains("M3 x 8")),
        "{:?}",
        s.decls.notes
    );
}

#[test]
fn sg90_without_published_holes_asks_for_them() {
    let s = script("units(\"mm\")\nm = motor_mount(\"sg90\", t=3)\n");
    assert!(
        s.decls.notes.iter().any(|n| n.contains("holes=")),
        "{:?}",
        s.decls.notes
    );
    let s = script("units(\"mm\")\nm = motor_mount(\"sg90\", t=3, holes=[(14, 0), (-14, 0)])\n");
    let m = part(&s, "m");
    // SG90 tab screws are M2: self-tapping into the ISO tap-drill size, 1.6.
    assert!(has_hole(m, 14.0, 0.0, 0.8), "custom hole");
}

#[test]
fn shafts_have_the_requested_flats() {
    let s = script(
        "units(\"mm\")\nd = shaft(5, 20, flats=1)\ndd = shaft(5, 10, flats=2, dflat=1.5)\nhx = shaft(6, 10, flats=\"hex\")\n",
    );
    // NEMA 17 D cut: 4.5 across the flat by default.
    let d = part(&s, "d");
    let xs: Vec<f64> = d
        .verts
        .iter()
        .filter(|p| p.z > 0.4 && p.z < 19.6)
        .map(|p| p.x)
        .collect();
    assert!(
        (max(&xs) - min(&xs) - 4.5).abs() < 1e-6,
        "D across flat {}",
        max(&xs) - min(&xs)
    );
    let dd = part(&s, "dd");
    let xs: Vec<f64> = dd
        .verts
        .iter()
        .filter(|p| p.z > 0.4 && p.z < 9.6)
        .map(|p| p.x)
        .collect();
    assert!(
        (max(&xs) - min(&xs) - 3.0).abs() < 1e-6,
        "double D {}",
        max(&xs) - min(&xs)
    );
    let hx = part(&s, "hx");
    let ys: Vec<f64> = hx
        .verts
        .iter()
        .filter(|p| p.z > 0.4 && p.z < 9.6)
        .map(|p| p.y)
        .collect();
    assert!(
        (max(&ys) - min(&ys) - 6.0).abs() < 1e-6,
        "hex across flats {}",
        max(&ys) - min(&ys)
    );
}

#[test]
fn oldham_coupling_motion_and_dof() {
    let s = example("oldham_drive");
    let (_, rep) = s.check(Some(72)).expect("check");
    assert_eq!(rep.dof, 1, "{}", rep.text());
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let travel = |n: &str| {
        rep.joints
            .iter()
            .find(|j| j.name == n)
            .and_then(|j| j.travel)
            .unwrap_or_else(|| panic!("{n}"))
    };
    // Offset e = 0.5: the disc slides e (cos q - 1) along hub a's tongue and hub b slides
    // -e sin q along the disc's groove.
    let [lo, hi] = travel("disc");
    assert!(
        (lo + 1.0).abs() < 1e-3 && hi.abs() < 1e-3,
        "disc {lo}..{hi}"
    );
    let [lo, hi] = travel("cross");
    assert!(
        (lo + 0.5).abs() < 1e-3 && (hi - 0.5).abs() < 1e-3,
        "cross {lo}..{hi}"
    );
    // Constant velocity: the output turns with the motor.
    let [lo, hi] = travel("hub_b");
    assert!((hi - lo - 360.0).abs() < 1e-3, "hub_b {lo}..{hi}");
    // Bought parts stay out of the print.
    let (print, _) = s.print_scene().expect("print scene");
    let names = print.part_names();
    for v in ["stepper", "mshaft", "oshaft"] {
        assert!(!names.iter().any(|n| n == v), "{v} in print: {names:?}");
    }
    for p in ["mount", "frame", "hub_a", "disc", "hub_b"] {
        assert!(names.iter().any(|n| n == p), "{p} missing: {names:?}");
    }
}

#[test]
fn sprocket_pitch_diameter_and_chain() {
    // ISO 606 04C: p 6.35, roller 3.30; seat radius 0.505 d1 + 0.069 cbrt(d1) + 0.15 allowance.
    let s = script("units(\"mm\")\ns16 = sprocket(16)\ns10 = sprocket(10)\n");
    let p = 6.35;
    let ri = 0.505 * 3.3 + 0.069 * 3.3f64.cbrt() + 0.15;
    for (name, z) in [("s16", 16.0), ("s10", 10.0)] {
        let d = p / (PI / z).sin();
        let m = part(&s, name);
        let r = radii(m, -1.0, 10.0);
        assert!(
            (min(&r) - (0.5 * d - ri)).abs() < 1e-6,
            "{name}: root {}",
            min(&r)
        );
        let tip = 0.5 * p * (0.6 + 1.0 / (PI / z).tan());
        assert!((max(&r) - tip).abs() < 1e-6, "{name}: tip {}", max(&r));
    }
    // 10 teeth: 1 - cos 18° = 4.9% ripple.
    assert!(
        s.decls
            .notes
            .iter()
            .any(|n| n.contains("chordal speed ripple")),
        "{:?}",
        s.decls.notes
    );
    let (_, rep) = example("chain_drive").check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let big = rep.joints.iter().find(|j| j.name == "big").expect("big");
    let ratio = big.per_drive.expect("ratio");
    assert!((ratio - 0.5).abs() < 1e-6, "ratio {ratio}");
    let chain = rep
        .couplings
        .iter()
        .find(|c| c.name == "small~big")
        .expect("chain");
    assert!(
        chain
            .notes
            .iter()
            .any(|n| n.contains("48 links") && n.contains("needs 48 links")),
        "{:?}",
        chain.notes
    );
}

#[test]
fn chain_link_count_rounds_to_even() {
    let s = script(
        "units(\"mm\")\na = sprocket(16)\nb = sprocket(16, at=(70, 0, 0))\nrevolute(a, at=(0, 0, 0))\nrevolute(b, at=(70, 0, 0))\nchain(a, b)\n",
    );
    let (_, rep) = s.check(Some(4)).expect("check");
    let notes = &rep.couplings[0].notes;
    // 2 x 70 / 6.35 + 16 = 38.05 links: 38, and the centre distance for exactly 38.
    assert!(
        notes
            .iter()
            .any(|n| n.contains("38 links") && n.contains("centre distance 69.85 mm")),
        "{notes:?}"
    );
}

#[test]
fn marble_track_slope_check() {
    let flat =
        script("units(\"mm\")\nt = marble_track(path=[(0, 0, 30), (100, 0, 26.5)], base=0)\n");
    // 3.5 mm over 100 mm is 2.0°.
    assert!(
        flat.decls
            .notes
            .iter()
            .any(|n| n.starts_with("ERROR") && n.contains("falls only 2°")),
        "{:?}",
        flat.decls.notes
    );
    let good = script(
        "units(\"mm\")\nt = marble_track(path=[(0, 0, 30), (100, 0, 24), (100, 60, 20)], base=0)\n",
    );
    assert!(
        !good.decls.notes.iter().any(|n| n.starts_with("ERROR")),
        "{:?}",
        good.decls.notes
    );
    // ERROR notes count as issues in check.
    let s = script(
        "units(\"mm\")\nt = marble_track(path=[(0, 0, 30), (100, 0, 29)], base=0)\nball = marble(at=(0, 0, 30))\nslider(ball, axis=\"x\", range=(0, 10))\n",
    );
    let (_, rep) = s.check(Some(4)).expect("check");
    assert!(rep.issues >= 1, "{}", rep.text());
    // Clearance outside 1-2 mm is noted; under 0.5 mm it is an error.
    let tight =
        script("units(\"mm\")\nt = marble_track(path=[(0, 0, 30), (100, 0, 20)], clearance=0.3)\n");
    assert!(tight
        .decls
        .notes
        .iter()
        .any(|n| n.starts_with("ERROR") && n.contains("jam")));
}

#[test]
fn archimedes_screw_lifts_one_pitch_per_turn() {
    let (_, rep) = example("marble_lift").check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    for m in ["m0", "m1", "m2"] {
        let j = rep.joints.iter().find(|j| j.name == m).expect("marble");
        let [lo, hi] = j.travel.expect("travel");
        assert!((hi - lo - 28.0).abs() < 1e-6, "{m}: {lo}..{hi}");
    }
    // A pitch too small for the marble is refused with the smallest that works.
    let err = load("units(\"mm\")\ns = archimedes_screw(40, 20, 100)\n", &[])
        .err()
        .expect("pitch 20 must fail");
    assert!(err.contains("use pitch >="), "{err}");
}

#[test]
fn belt_profiles_build_and_check() {
    let s = script(
        "units(\"mm\")\na = pulley(10, belt=\"htd5m\", h=10, flange=0)\nb = pulley(30, belt=\"htd5m\", h=10, flange=0, at=(80, 0, 0))\nrevolute(a, at=(0, 0, 0))\nrevolute(b, at=(80, 0, 0))\nbelt(a, b)\nm = pulley(20, belt=\"mxl\", flange=0, at=(0, 60, 0))\nt = pulley(20, belt=\"t2.5\", flange=0, at=(0, 120, 0))\ng = pulley(20, belt=\"gt3\", flange=0, at=(0, 180, 0))\n",
    );
    // Outside radius = pitch radius - PLD.
    for (name, z, p, pld) in [
        ("m", 20.0, 2.032, 0.254),
        ("t", 20.0, 2.5, 0.25),
        ("g", 20.0, 3.0, 0.381),
        ("a", 10.0, 5.0, 0.5715),
    ] {
        let m = part(&s, name);
        let c = m.aabb().center();
        let r = m
            .verts
            .iter()
            .filter(|v| v.z > -0.01 && v.z < 7.01)
            .map(|v| ((v.x - c.x).powi(2) + (v.y - c.y).powi(2)).sqrt())
            .fold(0.0, f64::max);
        let ro = z * p / (2.0 * PI) - pld;
        assert!((r - ro).abs() < 1e-6, "{name}: outside radius {r} vs {ro}");
    }
    let (_, rep) = s.check(Some(4)).expect("check");
    let notes = &rep.couplings[0].notes;
    assert!(
        notes.iter().any(|n| n.contains("nearest HTD5M loop")),
        "{notes:?}"
    );
    assert!(
        notes
            .iter()
            .any(|n| n.contains("under the 14-tooth minimum")),
        "{notes:?}"
    );
    assert!(
        (rep.joints
            .iter()
            .find(|j| j.name == "b")
            .and_then(|j| j.per_drive)
            .expect("ratio")
            - 1.0 / 3.0)
            .abs()
            < 1e-6
    );
}

#[test]
fn hardware_examples_check_clean() {
    for name in ["oldham_drive", "belt_idler", "marble_lift", "chain_drive"] {
        let s = example(name);
        let (_, rep) = s.check(None).expect("check");
        assert_eq!(rep.issues, 0, "{name}: {}", rep.text());
        assert!(rep.completed, "{name}: {}", rep.text());
        let (_, warnings) = s.print_scene().expect("print scene");
        assert!(warnings.is_empty(), "{name}: {warnings:?}");
    }
}
