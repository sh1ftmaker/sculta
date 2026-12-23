//! Friction: closed-form checks of the Coulomb model against textbook cases.

use sculta_mech::analysis::Report;
use sculta_mech::friction::report::FrictionReport;
use sculta_mech::session::{load, Session};

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

fn check(s: &Session, samples: Option<usize>) -> Report {
    s.check(samples).expect("check").1
}

fn friction(rep: &Report) -> &FrictionReport {
    rep.friction
        .as_ref()
        .unwrap_or_else(|| panic!("no friction report:\n{}", rep.text()))
}

const G: f64 = 9.80665;

fn close(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} vs {b} (±{tol})");
}

/// With friction(mu=0) the effort from the Lagrange multipliers must equal the effort the loads
/// report takes from the energy (dV/dx) at every pose.
#[test]
fn frictionless_multipliers_match_the_drive_effort() {
    for name in [
        "cam_lifter",
        "dog_winch",
        "dovetail_slide",
        "rubber_switch",
        "spiral_knob",
        "toggle_clamp",
    ] {
        let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
        let mut src = std::fs::read_to_string(&path).expect("example script");
        src.push_str("\nfriction(mu=0)\n");
        let s = script(&src);
        let (run, _) = s.check(Some(24)).expect("check");
        let m = s.mech().expect("mechanism");
        let res = sculta_mech::friction::statics::run(m, &run).expect("friction run");
        let mut scale: f64 = 0.0;
        let mut pairs = Vec::new();
        for (k, p) in res.poses.iter().enumerate() {
            let f = &run.frames[k];
            for d in 0..m.drives.len() {
                let dir = if p.xdot[d] < 0.0 { -1.0 } else { 1.0 };
                let Some(e) =
                    sculta_mech::loads::statics::drive_effort(m, &f.q, &run.refs[k], d, dir)
                else {
                    continue;
                };
                scale = scale.max(e.abs());
                pairs.push((k, e, p.e0[d], p.e[d]));
            }
        }
        assert!(!pairs.is_empty(), "{name}: no poses");
        // dV/dx is a one-sided difference over 4 mrad; across the cam's tabulated profile it
        // wanders by up to 1 % of the peak (the multipliers stay symmetric rise to fall).
        let tol = if name == "cam_lifter" { 1.5e-2 } else { 2e-3 } * scale + 1e-9;
        for (k, e, e0, ef) in pairs {
            close(
                e0,
                e,
                tol,
                &format!("{name} pose {k}: multipliers vs dV/dx"),
            );
            close(
                ef,
                e0,
                1e-9 * scale,
                &format!("{name} pose {k}: mu=0 vs multipliers"),
            );
        }
    }
}

/// A 100 mm, 50 g arm on a 3 mm pin (radius 1.5), level at 0°.
fn arm(range: &str) -> String {
    format!(
        r#"
units("mm")
base = box(20, 20, 4, at=(0, 0, -30))
arm = box(100, 6, 6, at=(50, 0, 0))
revolute(arm, at=(0, 0, 0), axis="y", pin=1.5)
gravity()
mass(arm, grams=50)
drive(arm, range={range})
friction(mu=0.3, static=0.4)
"#
    )
}

/// The pin rubs (4/π) μ r |R| (run-in plain bearing); level, |R| = m g.
#[test]
fn lever_on_a_pin_pays_the_friction_circle() {
    let w = 0.050 * G;
    let mgl = w * 50.0;
    let rub = |mu: f64| 4.0 / std::f64::consts::PI * mu * 1.5 * w;
    // Lowering (+ tips it down): the drive holds back m g L less the pin friction.
    let rep = check(&script(&arm("(-30, 30)")), None);
    let fr = friction(&rep);
    let d = &fr.drives[0];
    let [hold, at] = d.hold.expect("holds back");
    close(hold, mgl - rub(0.3), 2e-3 * mgl, "lowering hold");
    assert!(at.abs() < 1.5, "hardest level, at {at}");
    // Released: gravity back-drives it; holding takes m g L less the static pin friction.
    let worst = d.worst.as_ref().expect("hold check");
    assert!(!worst.holds);
    close(worst.effort, mgl - rub(0.4), 2e-3 * mgl, "static hold");
    // Lifting: m g L plus the pin friction.
    let rep = check(&script(&arm("(30, -30)")), None);
    let fr = friction(&rep);
    let [push, _] = fr.drives[0].push.expect("pushes");
    close(push, mgl + rub(0.3), 2e-3 * mgl, "lifting push");
    let [start, _] = fr.drives[0].breakaway.expect("breakaway");
    close(start, mgl + rub(0.4), 2e-3 * mgl, "lifting from rest");
}

/// A 100 g block on a slide inclined at `deg` to the horizontal, driven up or down its length.
fn incline(deg: f64, range: &str) -> String {
    let (s, c) = deg.to_radians().sin_cos();
    format!(
        r#"
units("mm")
base = box(10, 10, 4, at=(0, 0, -200))
block = box(20, 20, 10, at=(0, 0, 0))
slider(block, at=(0, 0, 0), axis=({c}, 0, {s}))
gravity()
mass(block, grams=100)
drive(block, range={range})
friction(mu=0.3, static=0.4)
"#
    )
}

#[test]
fn block_on_an_incline() {
    let w = 0.100 * G;
    for deg in [20.0f64, 30.0] {
        let t = deg.to_radians();
        // Up: m g (sin θ + μ cos θ).
        let rep = check(&script(&incline(deg, "(0, 20)")), None);
        let fr = friction(&rep);
        let [push, _] = fr.drives[0].push.expect("push");
        close(push, w * (t.sin() + 0.3 * t.cos()), 1e-3 * w, "up");
        // Released: it holds when tan θ ≤ μs; else holding takes m g (sin θ − μs cos θ).
        let end = fr.drives[0].end.as_ref().expect("hold check");
        assert_eq!(end.holds, t.tan() <= 0.4, "{deg}°: {}", rep.text());
        if !end.holds {
            close(end.effort, w * (t.sin() - 0.4 * t.cos()), 1e-3 * w, "hold");
        }
        // Down: m g (sin θ − μ cos θ), held back (30°) or pushed (20°: tan θ < μk).
        let rep = check(&script(&incline(deg, "(20, 0)")), None);
        let fr = friction(&rep);
        let net = w * (t.sin() - 0.3 * t.cos());
        let d = &fr.drives[0];
        let got = match (d.push, d.hold) {
            (Some([p, _]), None) => -p,
            (None, Some([h, _])) => h,
            _ => panic!("{deg}°: {}", rep.text()),
        };
        close(got, net, 1e-3 * w, "down");
    }
}

/// M12 x 3 single-start screw (30° flanks) lifting 1 kg; only the thread rubs.
fn screw(starts: u32, mu: &str) -> String {
    format!(
        r#"
units("mm")
frame = box(60, 40, 3, z0=-3, at=(10, 0, 0))
  | add(box(6, 6, 60, z0=-1, at=(20.5, 0, 0)))
rod = screw_rod(12, 3, 40, starts={starts}, flank=30, at=(0, 0, 2))
nut = screw_nut(12, 3, 10, starts={starts}, flank=30, along=18, at=(0, 0, 20))
  | add(box(19, 10, 10, z0=20, at=(8 + 19/2, 0, 0)))
  | sub(box(6.7, 6.7, 30, at=(20.5, 0, 20)))
revolute(rod, at=(0, 0, 0), axis="z", mu=0)
slider(nut, frame, axis="z", range=(-15, 15), mu=0)
lead_screw(rod, nut)
gravity()
mass(nut, grams=1000)
drive(rod, range=(0, -360))
friction({mu})
"#
    )
}

/// Power-screw torques (Shigley Ch.8) with the normal flank angle: raise and lower.
fn screw_torques(f: f64, lead: f64, lambda: f64, mu: f64) -> (f64, f64) {
    let dm = lead / (std::f64::consts::PI * lambda.tan());
    let an = (30f64.to_radians().tan() * lambda.cos()).atan();
    let pi_dm = std::f64::consts::PI * dm;
    let raise = f * dm / 2.0 * (lead * an.cos() + pi_dm * mu) / (pi_dm * an.cos() - mu * lead);
    let lower = f * dm / 2.0 * (pi_dm * mu - lead * an.cos()) / (pi_dm * an.cos() + mu * lead);
    (raise, lower)
}

#[test]
fn lead_screw_matches_the_power_screw_formula() {
    let w = 1.0 * G;
    // Single start (lead 3): self-locking at μ 0.25 (λ 5.2° < ρ' 16°).
    let rep = check(&script(&screw(1, "mu=0.25, static=0.3")), Some(24));
    let fr = friction(&rep);
    let mesh = fr.meshes.first().expect("screw mesh");
    let lambda = mesh.lead_angle_deg.expect("lead angle").to_radians();
    close(
        lambda.tan() * std::f64::consts::PI * 10.5,
        3.0,
        0.1,
        "lead angle",
    );
    let (raise, _) = screw_torques(w, 3.0, lambda, 0.25);
    let [push, _] = fr.drives[0].push.expect("push");
    close(push, raise, 2e-3 * raise, "raise torque");
    let ideal = w * 3.0 / (2.0 * std::f64::consts::PI);
    close(
        fr.drives[0].efficiency.expect("efficiency"),
        ideal / raise,
        2e-3,
        "efficiency",
    );
    assert_eq!(mesh.self_locking, Some(true));
    let end = fr.drives[0].end.as_ref().expect("hold check");
    assert!(end.holds, "{}", rep.text());
    let (_, lower) = screw_torques(w, 3.0, lambda, 0.3);
    close(
        end.effort,
        lower,
        2e-3 * lower,
        "torque to drive it back down",
    );
    // Four starts (lead 12, λ 20°) back-drive at μ 0.2 (ρ' 13°): holding takes the lowering
    // torque with the sign turned.
    let rep = check(&script(&screw(4, "mu=0.2, static=0.2")), Some(24));
    let fr = friction(&rep);
    let mesh = fr.meshes.first().expect("screw mesh");
    let lambda = mesh.lead_angle_deg.expect("lead angle").to_radians();
    assert_eq!(mesh.self_locking, Some(false));
    let end = fr.drives[0].end.as_ref().expect("hold check");
    assert!(!end.holds, "{}", rep.text());
    let (_, lower) = screw_torques(w, 12.0, lambda, 0.2);
    assert!(lower < 0.0);
    close(end.effort, -lower, 3e-3 * -lower, "holding torque");
}

/// Two-start worm (m 1.5, 15 mm, 30° axial pressure angle) on a 20-tooth wheel loaded with
/// 100 N·mm; only the mesh rubs.
fn worm(mu: &str) -> String {
    format!(
        r#"
units("mm")
cd = worm_cd(20, 1.5, 15)
wheel = worm_wheel(20, 1.5, starts=2, worm_d=15, pa=30, bore=2.85, rot=(0, 0, tooth_phase(20, 90)))
wm = worm(1.5, starts=2, d=15, length=24, pa=30, phase=worm_phase(2), at=(0, cd, 0), rot=(0, 90, 0))
frame = box(40, 60, 3, z0=-14, at=(0, 10, 0))
revolute(wm, at=(0, cd, 0), axis="x", mu=0)
revolute(wheel, at=(0, 0, 0), axis="z", mu=0)
gear_pair(wm, wheel)
drive(wm, range=(0, -720))
torque(wheel, 100)
friction({mu})
"#
    )
}

#[test]
fn worm_efficiency_and_self_locking() {
    let gamma = (2.0f64 * 1.5 / 15.0).atan();
    let an = (30f64.to_radians().tan() * gamma.cos()).atan();
    let eta_w = |mu: f64| (an.cos() - mu * gamma.tan()) / (an.cos() + mu / gamma.tan());
    let eta_g = |mu: f64| (an.cos() - mu / gamma.tan()) / (an.cos() + mu * gamma.tan());
    // μ 0.3: ρ' = atan(0.3 / cos αn) = 19° > γ 11.3°: self-locking.
    let rep = check(&script(&worm("mu=0.3, static=0.35")), Some(24));
    let fr = friction(&rep);
    let mesh = fr.meshes.first().expect("worm mesh");
    close(mesh.efficiency, eta_w(0.3), 1e-6, "worm efficiency");
    assert_eq!(mesh.self_locking, Some(true));
    let [push, _] = fr.drives[0].push.expect("push");
    close(push, 10.0 / eta_w(0.3), 0.01 * 10.0, "worm torque");
    let end = fr.drives[0].end.as_ref().expect("hold check");
    assert!(end.holds, "{}", rep.text());
    // μ 0.1: ρ' 6.6° < γ: the wheel back-drives the worm; holding takes 10 η_G.
    let rep = check(&script(&worm("mu=0.1, static=0.1")), Some(24));
    let fr = friction(&rep);
    let mesh = fr.meshes.first().expect("worm mesh");
    assert_eq!(mesh.self_locking, Some(false));
    let end = fr.drives[0].end.as_ref().expect("hold check");
    assert!(!end.holds, "{}", rep.text());
    close(end.effort, 10.0 * eta_g(0.1), 0.01 * 10.0, "holding torque");
}

/// An 80 mm drawer in a 20 mm guide, a 1 N load on its centre line, pushed from `push_y` off
/// that line.
fn drawer(push_y: f64, mu: &str) -> String {
    format!(
        r#"
units("mm")
guide = box(20, 40, 5, at=(10, 0, -3))
drawer = box(80, 40, 20, at=(40, 0, 10))
slider(drawer, axis="x")
force(drawer, (-1, 0, 0), at=(40, 0, 10))
drive(drawer, range=(0, 5), at=(0, {push_y}, 10))
friction({mu})
"#
    )
}

/// PBC binding ratio: pushed e off line in a guide of length L it takes F / (1 − 2μe/L) and
/// jams once 2μe/L ≥ 1.
#[test]
fn drawer_jams_beyond_the_binding_ratio() {
    // e 18, L 20 − x: 2μe/L = 0.54 at the start, 0.72 at 5 mm out.
    let rep = check(&script(&drawer(18.0, "mu=0.3, static=0.3")), None);
    let fr = friction(&rep);
    assert!(fr.jams.is_empty(), "{}", rep.text());
    let [push, at] = fr.drives[0].push.expect("push");
    close(at, 5.0, 1e-9, "hardest fully out");
    close(
        push,
        1.0 / (1.0 - 2.0 * 0.3 * 18.0 / 15.0),
        1e-3,
        "off-line push",
    );
    // From the centre line it only carries the load.
    let rep = check(&script(&drawer(0.0, "mu=0.3, static=0.3")), None);
    let [push, _] = friction(&rep).drives[0].push.expect("push");
    close(push, 1.0, 1e-6, "centre push");
    // μ 0.6: 2μe/L = 1.08 already at the start: it jams.
    let rep = check(&script(&drawer(18.0, "mu=0.6, static=0.6")), None);
    let fr = friction(&rep);
    assert!(!fr.jams.is_empty(), "{}", rep.text());
    assert!(rep.issues > 0);
    assert!(fr.jams[0].contains("2μe"), "{}", fr.jams[0]);
}

/// 20- and 60-tooth spur gears, m 1.5, on frictionless pins, 300 N·mm on the wheel.
const SPUR: &str = r#"
units("mm")
cd = gear_cd(20, 60, 1.5)
pinion = spur(20, 1.5, 6, bore=2.85)
wheel = spur(60, 1.5, 6, bore=2.85, at=(cd, 0, 0), rot=(0, 0, mesh_phase(20, 60, 0)))
frame = box(80, 60, 3, z0=-7, at=(cd/2, 0, 0))
revolute(pinion, at=(0, 0, 0), mu=0)
revolute(wheel, at=(cd, 0, 0), mu=0)
gear_pair(pinion, wheel)
drive(pinion, range=(0, 360))
torque(wheel, 300)
friction(mu=0.5)
"#;

/// Buckingham's path-averaged mesh loss for 20/60 teeth at μ 0.5: 8.8 % (data file 6.1).
#[test]
fn spur_pair_input_is_output_over_ratio_and_efficiency() {
    let rep = check(&script(SPUR), Some(24));
    let fr = friction(&rep);
    let mesh = fr.meshes.first().expect("gear mesh");
    close(1.0 - mesh.efficiency, 0.088, 0.0015, "mesh loss");
    let [push, _] = fr.drives[0].push.expect("push");
    close(push, 100.0 / mesh.efficiency, 0.002 * 100.0, "input torque");
    close(
        push,
        100.0 / (1.0 - 0.088),
        0.25,
        "input torque from the data file",
    );
}

/// Without friction() nothing changes: no friction report, no friction lines; mu= or pin= on
/// their own only earn a note.
#[test]
fn reports_without_friction_are_unchanged() {
    let src = arm("(-30, 30)").replace("friction(mu=0.3, static=0.4)", "");
    let plain = src.replace(", pin=1.5", "");
    let rep = check(&script(&plain), None);
    assert!(rep.friction.is_none());
    assert!(!rep.text().contains("friction"), "{}", rep.text());
    let json = serde_json::to_string(&rep).expect("json");
    assert!(!json.contains("\"friction\""));
    let rep = check(&script(&src), None);
    assert!(rep.friction.is_none());
    assert!(
        rep.text().contains("friction() is not declared"),
        "{}",
        rep.text()
    );
}

/// The default pair is PLA on PLA from the table, flagged as an estimate with its sources.
#[test]
fn default_pair_is_pla_on_pla_and_says_it_is_an_estimate() {
    let src = arm("(-30, 30)").replace("friction(mu=0.3, static=0.4)", "friction()");
    let rep = check(&script(&src), None);
    let fr = friction(&rep);
    let p = &fr.pairs[0];
    assert_eq!(p.pair, "pla/pla");
    close(p.mu_k, 0.28, 1e-12, "μk");
    close(p.mu_s, 0.35, 1e-12, "μs");
    assert!(p.estimate);
    assert!(p.sources.iter().any(|s| s.starts_with("Santana2021")));
    assert!(rep.text().contains("an estimate"), "{}", rep.text());
}

/// A rope on a drum modelled with rack_pair (the "rack" is a hook far from the drum) pulls the
/// hook along its slide: no tooth friction and no false jam.
#[test]
fn rope_on_a_drum_is_not_a_rack() {
    let path = format!("{}/examples/dog_winch.sculta", env!("CARGO_MANIFEST_DIR"));
    let mut src = std::fs::read_to_string(&path).expect("example script");
    src.push_str("\nfriction()\n");
    let rep = check(&script(&src), None);
    let fr = friction(&rep);
    assert!(fr.jams.is_empty(), "{}", rep.text());
    assert!(fr.meshes.is_empty(), "{:?}", fr.meshes);
    assert!(rep.text().contains("taken as a cord"), "{}", rep.text());
    let d = fr
        .drives
        .iter()
        .find(|d| d.drive == "crank")
        .expect("crank");
    let [push, _] = d.push.expect("push");
    let [ideal, _] = d.push_ideal.expect("ideal");
    assert!(push > ideal && push < 1.3 * ideal, "{push} vs {ideal}");
}
