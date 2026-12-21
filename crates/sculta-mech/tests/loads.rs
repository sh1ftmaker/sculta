//! Gravity, applied loads, pin-in-slot contact, engagement windows and the event timeline.

use sculta_mech::analysis::Report;
use sculta_mech::session::{load, Session};

fn example(name: &str) -> Session {
    let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example script");
    load(&src, &[]).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

fn check(s: &Session, samples: Option<usize>) -> Report {
    s.check(samples).expect("check").1
}

fn travel(rep: &Report, joint: &str) -> [f64; 2] {
    rep.joints
        .iter()
        .find(|j| j.name == joint)
        .unwrap_or_else(|| panic!("no joint {joint}"))
        .travel
        .expect("travel")
}

/// A 100 mm arm on a horizontal pin at its end, 50 g, swung by a drive from -30° to +30°
/// (positive tips it down).
const ARM: &str = r#"
units("mm")
base = box(20, 20, 4, at=(0, 0, -30))
arm = box(100, 6, 6, at=(50, 0, 0))
revolute(arm, at=(0, 0, 0), axis="y")
gravity()
mass(arm, grams=50)
drive(arm, range=(-30, 30))
"#;

#[test]
fn horizontal_arm_needs_m_g_half_l() {
    let rep = check(&script(ARM), None);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let loads = rep.loads.as_ref().expect("loads report");
    let d = &loads.drives[0];
    // Gravity pulls the arm the way the drive turns: the drive holds it back, hardest level.
    let [hold, at] = d.hold_back.expect("holds back");
    let mgl2 = 0.050 * 9.81 * 50.0;
    assert!((hold - mgl2).abs() < 0.01 * mgl2, "hold {hold} vs {mgl2}");
    assert!(at.abs() < 1.5, "hardest at {at}°");
    assert!(d.push.is_none(), "{}", rep.text());
    // At +30° the arm still pulls with m g L/2 cos 30°.
    let end = d.end.abs();
    assert!(
        (end - mgl2 * 30f64.to_radians().cos()).abs() < 0.01 * mgl2,
        "end {end}"
    );
    let e = rep.effort.as_ref().expect("effort");
    assert!((e.peak.abs() - mgl2).abs() < 0.01 * mgl2);
    assert!(
        rep.text().contains("must hold back up to 24.5 N·mm"),
        "{}",
        rep.text()
    );
}

#[test]
fn arm_on_a_flexure_droops_where_spring_and_weight_balance() {
    // The arm hangs on a PETG flexure from a post that a drive turns about z: the droop stays
    // put while the post turns, and the flexure's moment equals the weight's: k θ = m g r cos θ.
    let rep = check(
        &script(
            r#"
units("mm")
base = box(20, 20, 4, at=(0, 0, -30))
post = box(6, 6, 20, at=(-8, 0, 0))
arm = box(100, 6, 6, at=(53, 0, 0))
revolute(post, at=(0, 0, 0), axis="z")
flexure(arm, post, at=(0, 0, 0), axis="y", dir=(1, 0, 0), l=6, t=1.2, w=6, material="petg")
gravity()
mass(arm, grams=50)
drive(post, range=(0, 90))
"#,
        ),
        None,
    );
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let [lo, hi] = travel(&rep, "arm");
    assert!(
        (hi - lo).abs() < 1e-3,
        "droop changes as the post turns: {lo}..{hi}"
    );
    assert!(lo > 1.0 && lo < 20.0, "droop {lo}°");
    let flex = &rep.flexures[0];
    let weight = 0.050 * 9.81 * 53.0 * lo.to_radians().cos();
    assert!(
        (flex.torque_nmm - weight).abs() < 0.005 * weight,
        "flexure {} N·mm vs weight {weight}",
        flex.torque_nmm
    );
}

#[test]
fn pendulum_hangs_down_or_rests_on_its_stop() {
    let free = r#"
units("mm")
base = box(20, 20, 4, at=(0, 0, -130))
post = box(6, 6, 20, at=(-8, 0, 0))
arm = box(100, 6, 6, at=(53, 0, 0))
revolute(post, at=(0, 0, 0), axis="z")
revolute(arm, post, at=(0, 0, 0), axis="y"RANGE)
gravity()
drive(post, range=(0, 90))
"#;
    let rep = check(&script(&free.replace("RANGE", "")), None);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let [lo, hi] = travel(&rep, "arm");
    assert!(
        (lo - 90.0).abs() < 0.01 && (hi - 90.0).abs() < 0.01,
        "{lo}..{hi}"
    );

    let rep = check(&script(&free.replace("RANGE", ", range=(-10, 40)")), None);
    let [lo, hi] = travel(&rep, "arm");
    assert!(
        (lo - 40.0).abs() < 0.01 && (hi - 40.0).abs() < 0.01,
        "{lo}..{hi}"
    );
}

#[test]
fn printed_mass_counts_walls_and_infill() {
    let rep = check(
        &script(
            r#"
units("mm")
base = box(40, 40, 4, at=(0, 0, -30))
cube = box(20, 20, 20, at=(30, 0, 0))
steel = box(20, 20, 20, at=(-30, 0, 0))
revolute(cube, at=(0, 0, 0), axis="y")
revolute(steel, at=(0, 0, 0), axis="y")
gravity(material="pla", infill=0.2)
mass(steel, material="steel")
drive(cube, range=(0, 10))
drive(steel, range=(0, 10))
"#,
        ),
        None,
    );
    let loads = rep.loads.as_ref().expect("loads");
    let g = |p: &str| {
        loads
            .masses
            .iter()
            .find(|m| m.part == p)
            .unwrap_or_else(|| panic!("no mass for {p}"))
            .grams
    };
    // 1.2 mm of solid wall over the 2400 mm² skin, 20% infill inside: 48.8% of 8 cm³ of PLA.
    let fill = (2400.0 * 1.2 + 0.2 * (8000.0 - 2400.0 * 1.2)) / 8000.0;
    assert!(
        (g("cube") - 8.0 * 1.24 * fill).abs() < 0.05,
        "{}",
        g("cube")
    );
    assert!((g("steel") - 8.0 * 7.85).abs() < 0.05, "{}", g("steel"));
}

#[test]
fn unknown_material_and_bad_infill_are_errors() {
    let base = "units(\"mm\")\nbase = box(10, 10, 2)\narm = box(20, 4, 4, at=(10, 0, 5))\nrevolute(arm, at=(0, 0, 5), axis=\"y\")\n";
    let e = load(&format!("{base}gravity(material=\"unobtainium\")\n"), &[]).err();
    assert!(
        e.is_some_and(|e| e.contains("pla")),
        "should list known materials"
    );
    let e = load(&format!("{base}gravity(infill=20)\n"), &[]).err();
    assert!(
        e.is_some_and(|e| e.contains("0.2")),
        "should say infill is a fraction"
    );
}

#[test]
fn toggle_clamp_advantage_rises_toward_dead_centre_and_locks() {
    let rep = check(&example("toggle_clamp"), None);
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let loads = rep.loads.as_ref().expect("loads");
    let adv = &loads.advantages[0];
    assert_eq!(adv.dead_centres.len(), 1, "{}", rep.text());
    // Dead centre where pin A lines up with pin B: the handle at -110°.
    assert!(
        (adv.dead_centres[0] + 110.0).abs() < 0.05,
        "{:?}",
        adv.dead_centres
    );
    let ma = |x: f64| {
        adv.curve
            .iter()
            .min_by(|a, b| (a[0] - x).abs().total_cmp(&(b[0] - x).abs()))
            .expect("curve")[1]
    };
    let min = adv.curve.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
    assert!(
        ma(-105.0) > 3.0 * min,
        "MA at -105° {} vs min {min}",
        ma(-105.0)
    );
    assert!(ma(-105.0) > ma(-90.0) && ma(-90.0) > ma(-60.0));
    // Past dead centre the work's push-back holds the handle onto its stop.
    let d = &loads.drives[0];
    assert!(d.end * d.end_dir < 0.0, "{}", rep.text());
    let text = rep.text();
    assert!(text.contains("locks over centre"), "{text}");
    assert!(text.contains("dead centre, plunger reverses"), "{text}");
}

#[test]
fn quick_return_strokes_and_returns_faster() {
    let rep = check(&example("quick_return"), Some(720));
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let [lo, hi] = travel(&rep, "ram");
    // Ram stroke = 2 R r / d = 40 mm; rocker swing ±asin(r/d).
    assert!((hi - lo - 40.0).abs() < 0.05, "stroke {}", hi - lo);
    let [rl, rh] = travel(&rep, "rocker");
    assert!((rh - (12.0f64 / 30.0).asin().to_degrees()).abs() < 0.05 && (rl + rh).abs() < 0.05);
    let loads = rep.loads.as_ref().expect("loads");
    assert_eq!(loads.slots.len(), 2);
    for s in &loads.slots {
        assert!(
            s.ok && s.spare[0] >= 0.0 && s.spare[1] >= 0.0,
            "{}",
            rep.text()
        );
    }
    // The crank pin uses the slot from d - r to d + r.
    let crank_slot = &loads.slots[0];
    assert!((crank_slot.used[1] - crank_slot.used[0] - 24.0).abs() < 0.01);
}

#[test]
fn quick_return_ratio_matches_closed_form() {
    let s = example("quick_return");
    let (run, _) = s.check(Some(1440)).expect("check");
    let m = s.mech.as_ref().expect("mechanism");
    let ram = m.joints.iter().position(|j| j.name == "ram").expect("ram");
    let v = m.joints[ram].var.expect("ram var");
    let xs: Vec<f64> = run.frames.iter().map(|f| f.q[v]).collect();
    let (kmin, kmax) = (
        (0..xs.len())
            .min_by(|&a, &b| xs[a].total_cmp(&xs[b]))
            .unwrap(),
        (0..xs.len())
            .max_by(|&a, &b| xs[a].total_cmp(&xs[b]))
            .unwrap(),
    );
    let crank = |k: usize| 360.0 * run.frames[k].s;
    let slow = (crank(kmax) - crank(kmin)).rem_euclid(360.0);
    let slow = slow.max(360.0 - slow);
    // Return stroke over 2 acos(r/d) of crank turn.
    let fast = 2.0 * (12.0f64 / 30.0).acos().to_degrees();
    assert!((360.0 - slow - fast).abs() < 0.6, "slow {slow} fast {fast}");
}

#[test]
fn pin_running_off_its_slot_is_an_error_with_where() {
    let src = std::fs::read_to_string(format!(
        "{}/examples/quick_return.sculta",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("example")
    .replace(
        "slot(crank, rocker, at=(0, d + r, 6.6), path=[(0, d - r - 2), (0, d + r + 2)])",
        "slot(crank, rocker, at=(0, d + r, 6.6), path=[(0, d - r + 3), (0, d + r + 2)])",
    );
    let rep = check(&script(&src), None);
    assert!(rep.issues > 0);
    let text = rep.text();
    assert!(
        text.contains("ERROR the pin runs 3 mm off the start of the slot"),
        "{text}"
    );
    assert!(text.contains("extend the slot"), "{text}");
    let off = rep
        .events
        .iter()
        .find(|e| e.kind == "slot_end")
        .expect("run-off event");
    assert!(off.error);
    // The pin reaches the slot's inner end, d - r = 18 mm from the pivot, at crank 180° ± acos.
    let back = rep
        .events
        .iter()
        .find(|e| e.kind == "slot_back")
        .expect("back");
    assert!((off.s + back.s - 1.0).abs() < 1e-3, "symmetric about 180°");
}

#[test]
fn arc_slot_about_the_pivot_follows_the_pin() {
    let rep = check(
        &script(
            r#"
units("mm")
base = box(60, 60, 4, at=(0, 0, -6))
wheel = box(26, 6, 4, at=(10, 0, 2))
revolute(wheel, base, at=(0, 0, 0))
slot(wheel, base, at=(20, 0, 8), centre=(0, 0, 8), arc=(0, 120))
drive(wheel, range=(0, 90))
"#,
        ),
        None,
    );
    assert_eq!(rep.dof, 1, "{}", rep.text());
    let s = &rep.loads.as_ref().expect("loads").slots[0];
    assert_eq!(s.kind, "arc");
    assert!((s.length - 20.0 * 120f64.to_radians()).abs() < 1e-3);
    assert!(
        (s.used[1] - 20.0 * 90f64.to_radians()).abs() < 1e-3,
        "{:?}",
        s.used
    );
}

#[test]
fn ratchet_and_geneva_events_are_listed_in_order() {
    let rep = check(&example("ratchet"), None);
    let engage = rep.events.iter().filter(|e| e.kind == "engage").count();
    let hold = rep.events.iter().filter(|e| e.kind == "hold").count();
    assert_eq!((engage, hold), (2, 3), "{}", rep.text());
    assert!(rep.events.windows(2).all(|w| w[0].s <= w[1].s));

    let rep = check(&example("geneva"), None);
    let index: Vec<_> = rep.events.iter().filter(|e| e.kind == "index").collect();
    let lock = rep.events.iter().filter(|e| e.kind == "lock").count();
    assert_eq!((index.len(), lock), (2, 2), "{}", rep.text());
    // The pin enters the slot 45° before the centre line: driver at 135° on its first turn.
    assert!(index[0].at.contains("135"), "{}", index[0].at);
}

#[test]
fn engage_window_couples_only_while_the_fork_is_in() {
    let rep = check(
        &script(
            r#"
units("mm")
base = box(80, 40, 4, at=(20, 0, -8))
a = box(30, 6, 4, at=(15, 0, 2))
b = box(30, 6, 4, at=(55, 0, 2))
fork = box(6, 6, 6, at=(20, 14, 4))
revolute(a, base, at=(0, 0, 0))
revolute(b, base, at=(40, 0, 0), range=(-30, 400))
slider(fork, base, axis="x", range=(-5, 5))
engage(a, b, when=("fork", 2, 5), ratio=1)
drive(a, range=(0, 360))
drive(fork, range=(-5, 5))
torque(b, -100)
"#,
        ),
        None,
    );
    let ev: Vec<_> = rep.events.iter().filter(|e| e.kind == "engaged").collect();
    assert_eq!(ev.len(), 1, "{}", rep.text());
    // The fork reaches 2 at 70% of the path, when a is at 252°.
    assert!((ev[0].s - 0.7).abs() < 1e-4, "{}", ev[0].s);
    // Until then b rests on its stop; then it turns with a, 108° by the end.
    let [lo, hi] = travel(&rep, "b");
    assert!(
        (lo + 30.0).abs() < 0.01 && (hi - 78.0).abs() < 0.05,
        "{lo}..{hi}"
    );
    // a drives b against the torque once engaged: 100 N·mm, and no jump from the window.
    let loads = rep.loads.as_ref().expect("loads");
    let a = loads.drives.iter().find(|d| d.drive == "a").expect("a");
    assert!(
        (a.push.expect("push")[0] - 100.0).abs() < 0.5,
        "{}",
        rep.text()
    );
    let fork = loads
        .drives
        .iter()
        .find(|d| d.drive == "fork")
        .expect("fork");
    assert!(
        fork.push.is_none() && fork.hold_back.is_none(),
        "{}",
        rep.text()
    );
}

#[test]
fn a_joint_the_loads_keep_turning_is_an_error() {
    let rep = check(
        &script(
            r#"
units("mm")
base = box(40, 40, 4, at=(0, 0, -8))
a = box(30, 6, 4, at=(15, 0, 2))
b = box(6, 30, 4, at=(0, 15, 8))
revolute(a, base, at=(0, 0, 0))
revolute(b, base, at=(0, 0, 0))
torque(b, 50)
drive(a, range=(0, 90))
"#,
        ),
        None,
    );
    assert!(rep.issues > 0);
    assert!(
        rep.text().contains("ERROR b does not come to rest"),
        "{}",
        rep.text()
    );
}

#[test]
fn torque_through_a_gear_pair_scales_by_the_ratio() {
    // 20 and 40 teeth: holding 100 N·mm on the big gear costs 50 N·mm at the pinion.
    let rep = check(
        &script(
            r#"
units("mm")
base = box(80, 50, 4, at=(15, 0, -6))
g1 = spur(20, m=1, h=4)
g2 = spur(40, m=1, h=4, at=(30, 0, 0), rot=(0, 0, mesh_phase(20, 40)))
revolute(g1, base, at=(0, 0, 0))
revolute(g2, base, at=(30, 0, 0))
gear_pair(g1, g2)
torque(g2, 100)
drive(g1, range=(0, 90))
"#,
        ),
        None,
    );
    let loads = rep.loads.as_ref().expect("loads");
    let d = &loads.drives[0];
    let e = d.end.abs();
    assert!((e - 50.0).abs() < 0.1, "pinion holds {e}: {}", rep.text());
}

#[test]
fn dog_winch_lifts_only_while_the_pin_is_in() {
    let rep = check(&example("dog_winch"), Some(240));
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let kinds: Vec<&str> = rep.events.iter().map(|e| e.kind.as_str()).collect();
    assert_eq!(
        kinds,
        ["engaged", "leave_stop", "disengaged", "stop"],
        "{}",
        rep.text()
    );
    assert!(
        rep.events[0].at.contains("crank=45°"),
        "{}",
        rep.events[0].at
    );
    assert!(
        rep.events[2].at.contains("crank=105°"),
        "{}",
        rep.events[2].at
    );
    // Engaged from 45° to 105°: the drum turns 60° and winds 12 mm x 60° of cord.
    let [_, hi] = travel(&rep, "hook");
    assert!((hi - 12.0 * 60f64.to_radians()).abs() < 0.1, "hook {hi}");
    // Lifting 500 g on a 12 mm drum: m g r.
    let loads = rep.loads.as_ref().expect("loads");
    let crank = loads
        .drives
        .iter()
        .find(|d| d.drive == "crank")
        .expect("crank");
    let [push, _] = crank.push.expect("push");
    assert!((push - 0.5 * 9.81 * 12.0).abs() < 0.3, "{}", rep.text());
}

#[test]
fn pin_resting_on_a_slot_end_is_an_event_not_an_error() {
    // An arm hangs from a pin in an arc slot of a plate that turns about the same axis: the
    // slot's end holds the arm up until the plate has turned 70°, then the arm hangs straight
    // down, until the slot's start reaches it at 120° and carries it on.
    let rep = check(
        &script(
            r#"
units("mm")
base = box(10, 4, 10, at=(0, 20, 0))
plate = box(130, 4, 130, at=(0, 10, 0))
arm = box(56, 6, 6, at=(25, 0, 0))
revolute(plate, at=(0, 0, 0), axis="y")
revolute(arm, at=(0, 0, 0), axis="y")
slot(arm, plate, at=(50, 0, 0), centre=(0, 0, 0), arc=(-30, 20), axis="y")
gravity()
drive(plate, range=(0, 130))
"#,
        ),
        None,
    );
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let ev: Vec<(&str, &str)> = rep
        .events
        .iter()
        .map(|e| (e.kind.as_str(), e.at.as_str()))
        .collect();
    assert_eq!(
        ev,
        [("slot_leave", "plate=70°"), ("slot_stop", "plate=120°")],
        "{}",
        rep.text()
    );
    let [lo, hi] = travel(&rep, "arm");
    assert!(
        (lo - 20.0).abs() < 1e-3 && (hi - 100.0).abs() < 1e-3,
        "{lo}..{hi}"
    );
}
