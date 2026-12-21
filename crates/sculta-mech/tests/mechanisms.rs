//! End-to-end checks: scripts in, reports and exports out.

use sculta_mech::glb_anim::glb_json;
use sculta_mech::session::{load, Session};

fn example(name: &str) -> Session {
    let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example script");
    load(&src, &[]).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

#[test]
fn fourbar_rocker_swing_matches_closed_form() {
    let s = example("fourbar");
    let (_, rep) = s.check(Some(180)).expect("check");
    assert_eq!(rep.dof, 1);
    assert!(rep.completed, "{}", rep.text());
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let rocker = rep
        .joints
        .iter()
        .find(|j| j.name == "rocker")
        .expect("rocker");
    let [lo, hi] = rocker.travel.expect("travel");
    // Extremes where crank and coupler line up: |AC| = 45 and 25 give a 39.96° swing.
    assert!((hi - lo - 39.96).abs() < 0.1, "swing {}", hi - lo);
}

#[test]
fn planetary_carrier_turns_one_fifth() {
    let s = example("planetary");
    let (_, rep) = s.check(None).expect("check");
    assert_eq!(rep.dof, 1, "{}", rep.text());
    assert!(rep.collisions.is_empty(), "{}", rep.text());
    let carrier = rep
        .joints
        .iter()
        .find(|j| j.name == "carrier")
        .expect("carrier");
    assert!((carrier.per_drive.expect("ratio") - 0.2).abs() < 1e-6);
}

#[test]
fn drivetrain_rack_travel() {
    let s = example("drivetrain");
    let (_, rep) = s.check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    let rack = rep.joints.iter().find(|j| j.name == "rk").expect("rack");
    let [lo, hi] = rack.travel.expect("travel");
    assert!(
        (hi - lo - 2.0 * std::f64::consts::PI * 12.0 / 3.0).abs() < 1e-3,
        "rack travel {}",
        hi - lo
    );
    let belt = rep
        .couplings
        .iter()
        .find(|c| c.kind == "belt")
        .expect("belt");
    assert!(
        belt.notes
            .iter()
            .any(|n| n.contains("nearest GT2 loop 180 mm")),
        "{:?}",
        belt.notes
    );
}

#[test]
fn flexure_and_hinge_examples_pass() {
    for name in ["flexure_lever", "pip_hinge"] {
        let s = example(name);
        let (_, rep) = s.check(None).expect("check");
        assert_eq!(rep.issues, 0, "{name}: {}", rep.text());
    }
}

#[test]
fn misphased_gears_are_reported() {
    let s = script(
        r#"units("mm")
a = spur(12, 1.5, 6)
b = spur(20, 1.5, 6, at=(gear_cd(12, 20, 1.5), 0, 0))
revolute(a)
revolute(b, at=(gear_cd(12, 20, 1.5), 0, 0))
gear_pair(a, b)
"#,
    );
    let (_, rep) = s.check(Some(24)).expect("check");
    assert!(!rep.collisions.is_empty(), "{}", rep.text());
    assert!(rep.issues > 0);
}

#[test]
fn non_grashof_crank_binds() {
    // 20 + 40 > 25 + 30: no link can turn fully, so a full crank turn must bind.
    let s = script(
        r#"units("mm")
L1 = 40
L2 = 25
L3 = 20
L4 = 30
bx = 0
by = L2
dx = L1 - bx
dy = -by
dd = sqrt(dx*dx + dy*dy)
a = (L3*L3 - L4*L4 + dd*dd) / (2*dd)
hh = sqrt(L3*L3 - a*a)
cx = bx + a*dx/dd - hh*dy/dd
cy = by + a*dy/dd + hh*dx/dd
crank = link(L2, rot=(0, 0, 90))
coupler = link(L3, rot=(0, 0, deg(atan2(cy - by, cx - bx))), at=(bx, by, 5))
rocker = link(L4, rot=(0, 0, deg(atan2(cy, cx - L1))), at=(L1, 0, 10))
revolute(crank, at=(0, 0, 0))
revolute(coupler, crank, at=(bx, by, 0))
revolute(rocker, at=(L1, 0, 0))
revolute(coupler, rocker, at=(cx, cy, 0), name="C")
drive(crank, range=(0, 360))
"#,
    );
    let (_, rep) = s.check(Some(72)).expect("check");
    assert!(!rep.completed, "{}", rep.text());
    assert!(rep.bind.is_some());
}

#[test]
fn overbent_flexure_gets_advice() {
    let s = script(
        r#"units("mm")
anchor = box(17, 20, 6, z0=0, at=(-11.5, 0, 0))
lever = box(57, 8, 6, z0=0, at=(31.5, 0, 0))
flexure(lever, anchor, at=(0, 0, 3), axis="z", dir=(1, 0, 0), l=6, t=0.6, w=6, material="pla")
drive(lever, range=(0, 40))
"#,
    );
    let (_, rep) = s.check(Some(16)).expect("check");
    let f = &rep.flexures[0];
    assert!(!f.ok);
    assert!(f
        .advice
        .as_deref()
        .unwrap_or("")
        .contains("lengthen the web"));
}

#[test]
fn slider_range_limit_is_reported() {
    let s = script(
        r#"units("mm")
rail = box(100, 10, 4)
car = box(10, 10, 4, at=(0, 0, 6))
s = slider(car, rail, axis="x", range=(0, 20))
drive(s, range=(0, 30))
"#,
    );
    let (_, rep) = s.check(Some(10)).expect("check");
    let j = &rep.joints[0];
    assert!(j.limit_hit.is_some(), "{}", rep.text());
}

#[test]
fn declarations_return_names_usable_later() {
    let s = script(
        r#"units("mm")
arm = link(30)
j = revolute(arm, at=(0, 0, 0), name="shoulder")
drive(j, range=(0, 90))
"#,
    );
    let m = s.mech.as_ref().expect("mechanism");
    assert_eq!(m.joints[0].name, "shoulder");
    assert_eq!(m.drives.len(), 1);
}

#[test]
fn unknown_part_and_bad_keyword_are_errors() {
    let e = load(
        "units(\"mm\")\narm = link(30)\nrevolute(arm, \"nothere\")\n",
        &[],
    )
    .err()
    .expect("error");
    assert!(e.contains("not a part"), "{e}");
    let e = load(
        "units(\"mm\")\narm = link(30)\nrevolute(arm, spin=3)\n",
        &[],
    )
    .err()
    .expect("error");
    assert!(e.contains("unknown keyword argument 'spin'"), "{e}");
}

#[test]
fn swing_and_slide_clear_queries() {
    let s = script(
        r#"units("mm")
wall = box(4, 40, 30, z0=0, at=(30, 0, 0))
lid = box(20, 30, 2, z0=0, at=(10, 0, 0))
far = swing_clear(lid, wall, origin=(0, 0, 0), axis="y", deg=-60)
hit = slide_clear(lid, wall, dir="x", dist=20)
"#,
    );
    assert!(s.scene.get_scalar("far").unwrap_or(0.0) > 1.0);
    assert_eq!(s.scene.get_scalar("hit").unwrap_or(-1.0), 0.0);
    assert!(s.observation.contains("COLLIDES"), "{}", s.observation);
}

#[test]
fn animated_glb_has_keyed_moving_nodes() {
    let s = example("fourbar");
    let (glb, run) = s.animated_glb(Some(24), Some(2.0)).expect("glb");
    let doc = glb_json(&glb).expect("json");
    let anim = &doc["animations"][0];
    // Three moving links, translation + rotation each.
    assert_eq!(anim["channels"].as_array().map(Vec::len), Some(6));
    let input = anim["samplers"][0]["input"].as_u64().expect("input") as usize;
    assert_eq!(doc["accessors"][input]["max"][0].as_f64(), Some(2.0));
    assert_eq!(
        doc["accessors"][input]["count"].as_u64(),
        Some(run.frames.len() as u64)
    );
}

#[test]
fn print_export_unions_flexure_webs() {
    let s = example("flexure_lever");
    let (scene, warnings) = s.print_scene().expect("print scene");
    assert!(warnings.is_empty(), "{warnings:?}");
    assert_eq!(scene.part_names(), vec!["anchor".to_string()]);
    let mesh = scene.get_part("anchor").expect("anchor");
    let inv = sculta_core::MeshInvariants::compute(mesh);
    assert!(
        inv.watertight && inv.non_manifold_edges == 0 && inv.components == 1,
        "{inv:?}"
    );
}

#[test]
fn filmstrip_renders() {
    let s = example("pip_hinge");
    let png = s.filmstrip_png(4, "iso", 200).expect("png");
    assert_eq!(&png[1..4], b"PNG");
}

/// `actl` frame count and the number of `fcTL` chunks of an animated PNG.
fn apng_frames(png: &[u8]) -> (u32, usize) {
    let (mut i, mut actl, mut fctl) = (8, 0, 0);
    while i + 12 <= png.len() {
        let word = |k: usize| u32::from_be_bytes([png[k], png[k + 1], png[k + 2], png[k + 3]]);
        let n = word(i) as usize;
        match &png[i + 4..i + 8] {
            b"acTL" => actl = word(i + 8),
            b"fcTL" => fctl += 1,
            _ => {}
        }
        i += 12 + n;
    }
    (actl, fctl)
}

#[test]
fn animation_loops_full_turns_and_swings_partial_ones() {
    // The planetary sun turns once, but the carrier doesn't come back: forward and back.
    let png = example("planetary").animation_png(12, 2.0, "top", 160).expect("apng");
    assert_eq!(&png[1..4], b"PNG");
    assert_eq!(apng_frames(&png), (12, 12));
    // A full-turn four-bar ends where it starts: every frame is a new pose.
    let png = example("fourbar").animation_png(9, 1.0, "iso", 160).expect("apng");
    assert_eq!(apng_frames(&png), (9, 9));
}

fn joint<'a>(
    rep: &'a sculta_mech::analysis::Report,
    name: &str,
) -> &'a sculta_mech::analysis::JointReport {
    rep.joints
        .iter()
        .find(|j| j.name == name)
        .unwrap_or_else(|| panic!("no joint {name}: {}", rep.text()))
}

fn span(j: &sculta_mech::analysis::JointReport) -> f64 {
    let [lo, hi] = j.travel.expect("travel");
    hi - lo
}

#[test]
fn bevel_pair_turns_two_thirds_and_misplaced_apex_is_an_error() {
    let (_, rep) = example("right_angle").check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!(
        (span(joint(&rep, "wheel")) - 240.0).abs() < 0.5,
        "{}",
        rep.text()
    );

    let src = std::fs::read_to_string(format!(
        "{}/examples/right_angle.sculta",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("script")
    .replace("rot=(0, 90, 0))", "rot=(0, 90, 0), at=(2, 0, 0))")
    .replace(
        "revolute(wheel, at=(0, 0, 0)",
        "revolute(wheel, at=(2, 0, 0)",
    );
    let text = match load(&src, &[]) {
        Err(e) => e,
        Ok(s) => s.check(None).expect("check").1.text(),
    };
    assert!(text.contains("apex"), "{text}");
}

#[test]
fn differential_splits_carrier_motion() {
    let (_, rep) = example("differential").check(None).expect("check");
    assert_eq!(rep.dof, 2, "{}", rep.text());
    assert_eq!(rep.issues, 0, "{}", rep.text());
    assert!(
        (span(joint(&rep, "right")) - 360.0).abs() < 0.5,
        "{}",
        rep.text()
    );
}

#[test]
fn worm_and_lead_screw_lift_the_nut_one_lead_per_turn() {
    let (_, rep) = example("screw_lift").check(None).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    // 10 worm turns, 20-tooth wheel with a 2-start worm: one wheel turn, 2 x 3 mm lead.
    assert!(
        (span(joint(&rep, "wheel")) - 360.0).abs() < 0.5,
        "{}",
        rep.text()
    );
    assert!(
        (span(joint(&rep, "nut")) - 6.0).abs() < 1e-3,
        "{}",
        rep.text()
    );
}

#[test]
fn printed_springs_report_stiffness_and_print_as_one_piece() {
    for (name, k) in [
        // Zigzag: k = E h t³ / ((coils - 0.75) w² ℓ), ℓ = √((L/coils)² + w²). The slide's spring
        // is 0.8 mm (two extrusions), 11 bends, w 12, h 4 over L = 40 in PETG (E 2100 MPa):
        // ℓ = 12.54, k = 2100·4·0.512 / (10.25·144·12.54) = 0.232 N/mm.
        ("dovetail_slide", 0.232),
        ("blade_stage", 3.111),
        ("spiral_knob", 0.026),
    ] {
        let s = example(name);
        let (_, rep) = s.check(None).expect("check");
        assert_eq!(rep.issues, 0, "{name}: {}", rep.text());
        let sp = rep
            .springs
            .first()
            .unwrap_or_else(|| panic!("{name}: no spring"));
        assert!(
            (sp.stiffness - k).abs() < 0.002,
            "{name}: k {}",
            sp.stiffness
        );
        let (_, warnings) = s.print_scene().expect("print");
        assert!(warnings.is_empty(), "{name}: {warnings:?}");
    }
}

#[test]
fn springs_in_series_share_the_drive_by_stiffness() {
    let s = script(
        r#"units("mm")
frame = box(140, 10, 4, at=(40, 0, -2)) | add(box(4, 10, 14, at=(102, 0, 7)))
a = box(10, 10, 10, at=(0, 0, 6))
b = box(10, 10, 10, at=(50, 0, 6))
slider(a, frame, axis="x", range=(-20, 20))
slider(b, frame, axis="x", range=(-20, 20))
zigzag_spring(a, b, at_a=(5, 0, 6), at_b=(45, 0, 6), coils=8, width=12, t=0.6, h=4, name="s1")
zigzag_spring(b, frame, at_a=(55, 0, 6), at_b=(100, 0, 6), coils=8, width=12, t=0.6, h=4, name="s2")
drive(a, range=(0, -8))
"#,
    );
    let (_, rep) = s.check(None).expect("check");
    assert_eq!(rep.dof, 2, "{}", rep.text());
    let k: Vec<f64> = rep.springs.iter().map(|s| s.stiffness).collect();
    let want = 8.0 * k[0] / (k[0] + k[1]);
    let got = span(joint(&rep, "b"));
    assert!(
        (got - want).abs() < 0.02 * want,
        "b moved {got}, expected {want}"
    );
    assert!(rep.effort.is_some(), "{}", rep.text());

    // The same with a hard stop at -3: b rests against it.
    let stopped = script(&s_src_with_stop());
    let (_, rep) = stopped.check(None).expect("check");
    assert!(
        (span(joint(&rep, "b")) - 3.0).abs() < 1e-6,
        "{}",
        rep.text()
    );
}

fn s_src_with_stop() -> String {
    r#"units("mm")
frame = box(140, 10, 4, at=(40, 0, -2)) | add(box(4, 10, 14, at=(102, 0, 7)))
a = box(10, 10, 10, at=(0, 0, 6))
b = box(10, 10, 10, at=(50, 0, 6))
slider(a, frame, axis="x", range=(-20, 20))
slider(b, frame, axis="x", range=(-3, 20))
zigzag_spring(a, b, at_a=(5, 0, 6), at_b=(45, 0, 6), coils=8, width=12, t=0.6, h=4, name="s1")
zigzag_spring(b, frame, at_a=(55, 0, 6), at_b=(100, 0, 6), coils=8, width=12, t=0.6, h=4, name="s2")
drive(a, range=(0, -8))
"#
    .to_string()
}

#[test]
fn cardan_joint_output_speed_swings_by_cos_angle() {
    let (_, rep) = example("cardan").check(Some(180)).expect("check");
    assert_eq!(rep.issues, 0, "{}", rep.text());
    // The output shaft's bearing closes the loop; it is measured against the ground.
    let [lo, hi] = joint(&rep, "bearing_b")
        .rate_range
        .unwrap_or_else(|| panic!("no rate range: {}", rep.text()));
    let c = 30f64.to_radians().cos();
    assert!((lo.abs().min(hi.abs()) - c).abs() < 0.01, "{lo}..{hi}");
    assert!(
        (lo.abs().max(hi.abs()) - 1.0 / c).abs() < 0.01,
        "{lo}..{hi}"
    );
}

#[test]
fn ball_ends_leave_an_idle_spin_that_a_universal_removes() {
    let base = r#"units("mm")
crank = box(15, 4, 4, at=(7.5, 0, 0))
rocker = box(4, 4, 30, at=(40, 40, 15))
coupler = box(4, 4, 4, at=(27.5, 20, 15))
revolute(crank, at=(0, 0, 0), axis="z")
revolute(rocker, at=(40, 40, 0), axis="y")
END
ball_joint(coupler, rocker, at=(40, 40, 30), name="tip")
drive(crank, range=(0, 200))
"#;
    let rssr = script(&base.replace("END", "ball_joint(coupler, crank, at=(15, 0, 0))"));
    let rsur = script(&base.replace(
        "END",
        "universal(coupler, crank, at=(15, 0, 0), axis=\"z\", axis2=(0.8, -0.6, 0))",
    ));
    let (_, a) = rssr.check(None).expect("check");
    let (_, b) = rsur.check(None).expect("check");
    assert!(a.completed && b.completed, "{}\n{}", a.text(), b.text());
    assert_eq!(a.dof, 2, "{}", a.text());
    assert_eq!(b.dof, 1, "{}", b.text());
    // The idle spin does not change where the rocker goes.
    assert!((span(joint(&a, "rocker")) - span(joint(&b, "rocker"))).abs() < 0.05);
}

#[test]
fn cam_geneva_and_ratchet_move_as_programmed() {
    let (_, cam) = example("cam_lifter").check(None).expect("check");
    assert_eq!(cam.issues, 0, "{}", cam.text());
    assert!(
        (span(joint(&cam, "follower")) - 8.0).abs() < 0.02,
        "{}",
        cam.text()
    );

    let (_, gen) = example("geneva").check(None).expect("check");
    assert_eq!(gen.issues, 0, "{}", gen.text());
    // Two driver turns index the four-slot wheel half a turn.
    assert!(
        (span(joint(&gen, "wheel")) - 180.0).abs() < 0.01,
        "{}",
        gen.text()
    );

    let (_, rat) = example("ratchet").check(None).expect("check");
    assert_eq!(rat.issues, 0, "{}", rat.text());
    // Three 30° forward strokes; the returns do not turn the wheel back.
    assert!(
        (span(joint(&rat, "wheel")) - 90.0).abs() < 0.01,
        "{}",
        rat.text()
    );
}

#[test]
fn cam_follower_off_the_cam_is_an_error() {
    let src = std::fs::read_to_string(format!(
        "{}/examples/cam_lifter.sculta",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("script")
    .replace("ry = base_r + roller", "ry = base_r + roller + 2");
    let (_, rep) = script(&src).check(None).expect("check");
    assert!(rep.text().contains("floats"), "{}", rep.text());
    assert!(rep.issues > 0);
}

#[test]
fn planet_spacing_and_gear_train_helpers() {
    let src = std::fs::read_to_string(format!(
        "{}/examples/planetary.sculta",
        env!("CARGO_MANIFEST_DIR")
    ))
    .expect("script")
    .replace("rad(120)", "rad(100)")
    .replace(
        "mesh_phase(zr, zp, 120, 0, internal=true)",
        "mesh_phase(zr, zp, 100, 0, internal=true)",
    );
    let (_, rep) = script(&src).check(None).expect("check");
    assert!(rep.text().contains("must be whole"), "{}", rep.text());

    let s = script(
        r#"units("mm")
t = gear_train(19)
a = gear_train_z(19, 0)
b = gear_train_z(19, 1)
c = gear_train_z(19, 2)
d = gear_train_z(19, 3)
x = box(1, 1, 1)
revolute(x, at=(0, 0, 0))
"#,
    );
    let (_, rep) = s.check(None).expect("check");
    assert!(rep.text().contains("= 19.0000:1 (exact)"), "{}", rep.text());
    assert!(load("units(\"mm\")\nt = gear_train(400)\n", &[]).is_err());
}
