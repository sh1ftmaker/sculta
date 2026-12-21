//! Print-in-place parts: closed-form checks and end-to-end example runs.

use sculta_mech::decl::JointKind;
use sculta_mech::printed::ball::BallSocket;
use sculta_mech::printed::bistable::{curve, Arch, QIU_RATIO};
use sculta_mech::printed::snap::{bayer, Beam};
use sculta_mech::session::{load, Session};

fn example(name: &str) -> Session {
    let path = format!("{}/examples/{name}.sculta", env!("CARGO_MANIFEST_DIR"));
    let src = std::fs::read_to_string(&path).expect("example script");
    load(&src, &[]).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn script(src: &str) -> Session {
    load(src, &[]).unwrap_or_else(|e| panic!("{e}"))
}

/// The first number after `key` in `text`.
fn number_after(text: &str, key: &str) -> f64 {
    let at = text
        .find(key)
        .unwrap_or_else(|| panic!("no '{key}' in:\n{text}"))
        + key.len();
    let num: String = text[at..]
        .chars()
        .skip_while(|c| !c.is_ascii_digit())
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    num.parse()
        .unwrap_or_else(|_| panic!("no number after '{key}'"))
}

#[test]
fn every_printed_example_checks_clean() {
    for name in [
        "pip_ratchet_wrench",
        "snap_buckle",
        "pip_click_dial",
        "pip_bistable_toggle",
        "pip_flex_stage",
        "pip_ball_arm",
        "pip_universal_joint",
    ] {
        let s = example(name);
        let (_, rep) = s.check(None).expect("check");
        assert!(rep.completed, "{name}: {}", rep.text());
        assert_eq!(rep.issues, 0, "{name}: {}", rep.text());
        assert!(rep.collisions.is_empty(), "{name}: {}", rep.text());
    }
}

#[test]
fn snap_hook_force_matches_bayer_closed_form() {
    let (l, t, w, y, e, mu) = (16.0, 2.0, 5.0, 1.6, 2100.0, 0.3);
    let (lead, ret) = (30f64.to_radians(), 60f64.to_radians());
    let b = bayer(Beam { l, t, w }, y, e, mu, lead, ret);
    // Bayer, constant-section cantilever: y = 0.67 ε l² / t, P = w t² E ε / (6 l).
    let strain = y * t / (0.67 * l * l);
    let p = w * t * t * e * strain / (6.0 * l);
    let push = |a: f64| p * (mu + a.tan()) / (1.0 - mu * a.tan());
    assert!((b.strain - strain).abs() < 1e-12, "strain {}", b.strain);
    assert!((b.strain - 0.01865).abs() < 1e-4, "strain {}", b.strain);
    assert!(
        (b.p - p).abs() < 1e-9 && (b.p - 8.162).abs() < 0.001,
        "P {}",
        b.p
    );
    assert!((b.mate - push(lead)).abs() < 1e-9, "mate {}", b.mate);
    assert!(
        (b.part.unwrap() - push(ret)).abs() < 1e-9,
        "part {:?}",
        b.part
    );
    // A square retention face locks: no pull-apart force.
    assert!(bayer(Beam { l, t, w }, y, e, mu, lead, 90f64.to_radians())
        .part
        .is_none());
}

#[test]
fn bistable_threshold_is_qiu_ratio() {
    assert!((QIU_RATIO - 2.31).abs() < 1e-9);
    let arch = |h: f64| Arch {
        l: 70.0,
        h,
        t: 0.8,
        w: 6.0,
        e: 2100.0,
    };
    let below = curve(arch(2.2 * 0.8), 0.0, 2.4, 240);
    assert!(below.stable2().is_none(), "h/t 2.2 should spring back");
    let h = 2.5 * 0.8;
    let above = curve(arch(h), 0.0, 2.4, 240);
    let d2 = above.stable2().expect("h/t 2.5 should hold a second state");
    assert!(d2 > h && d2 < 2.0 * h, "second state at {d2} mm");
    // A switch below the threshold is an error in the report, which says what to change.
    let toggle = |h: f64| {
        let s = script(&format!(
            "units(\"mm\")\nframe = box(90, 34, 6, z0=0, at=(0, 3, 0)) | sub(box(70, 22, 20, at=(0, 3, 0)))\nshuttle = box(8, 14, 6, z0=0)\nbistable(frame, shuttle, 70, {h}, 0.8, 6, at=(0, 0, 3), spacing=9)\ndrive(shuttle)\n"
        ));
        s.check(None).expect("check").1
    };
    let low = toggle(1.6);
    assert!(low.issues >= 1, "{}", low.text());
    assert!(
        low.text().contains("ERROR h/t = 2.00 is under 2.31"),
        "{}",
        low.text()
    );
    assert_eq!(toggle(3.0).issues, 0);
}

#[test]
fn bistable_snap_force_scales_with_e_i_h_over_l_cubed() {
    // Deep arches: Qiu's 740 E I h / l³ (an upper bound; the 6-mode model lands near it).
    let (l, t, w, e) = (70.0, 0.8, 6.0, 2100.0);
    let h = 8.0 * t;
    let c = curve(Arch { l, h, t, w, e }, 0.0, 2.4, 240);
    let f_top =
        c.d.iter()
            .zip(&c.f)
            .filter(|(d, _)| **d <= h)
            .map(|(_, f)| *f)
            .fold(0.0, f64::max);
    let ei_h = e * w * t.powi(3) / 12.0 * h / l.powi(3);
    let k = f_top / ei_h;
    assert!((550.0..=800.0).contains(&k), "F_top = {k:.0} E I h / l³");
}

#[test]
fn ratchet_resolution_is_pitch_over_pawl_phases() {
    let base = |stagger: &str| {
        format!(
            "units(\"mm\")\nwheel = ratchet_wheel(24, 15, 7)\np1 = pawl(wheel, angle=90)\np2 = pawl(wheel, angle=270{stagger})\nlever = cyl(30, 7, z0=0) | sub(ratchet_wheel(24, 15, 7, side=\"seat\")) | sub(pawl(wheel, angle=90, side=\"pocket\")) | sub(pawl(wheel, angle=270{stagger}, side=\"pocket\"))\nrevolute(wheel)\nrevolute(lever)\nclick(p1, lever, wheel)\nclick(p2, lever, wheel)\none_way(lever, wheel)\ndrive(lever, range=(0, 30), cycles=3)\n"
        )
    };
    for (stagger, want, pawl_phases) in [("", 15.0, 1.0), (", stagger=0.5", 7.5, 2.0)] {
        let s = script(&base(stagger));
        let (_, rep) = s.check(None).expect("check");
        assert_eq!(rep.issues, 0, "{}", rep.text());
        let text = rep.text();
        assert!(
            (number_after(&text, "resolution") - want).abs() < 1e-9,
            "{text}"
        );
        assert!(
            (number_after(&text, "= pitch /") - pawl_phases).abs() < 1e-9,
            "{text}"
        );
    }
    // The wrench's two pawls sit in step, so they share the load at full pitch.
    let text = example("pip_ratchet_wrench").check(None).unwrap().1.text();
    assert!(text.contains("resolution 15° = pitch / 1"), "{text}");
}

#[test]
fn ball_socket_cone_limit_matches_neck_on_lip_geometry() {
    let bs = BallSocket {
        r: 6.0,
        rn: 2.5,
        gap: 0.35,
        retain: 0.15,
        wall: 2.0,
        neck_len: 6.0,
        cone: 30f64.to_radians(),
    };
    let lim = bs.limits().expect("limits");
    // Tilt the neck until its surface reaches the lip's inner edge (rho, hl) in the tilt plane.
    let (rho, hl) = (bs.r - bs.retain, lim.hl);
    assert!((rho.hypot(hl) - (bs.r + bs.gap)).abs() < 1e-9);
    let clearance = |a: f64| (rho * a.cos() - hl * a.sin()) - bs.rn;
    let (mut lo, mut hi) = (0.0, 89f64.to_radians());
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if clearance(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    assert!(
        (lim.cone - lo).abs() < 1e-9,
        "cone {} vs {}",
        lim.cone.to_degrees(),
        lo.to_degrees()
    );
    assert!((lim.cone.to_degrees() - 43.9).abs() < 0.05);
    // Lip past the equator, socket overhang under 45° (ball axis vertical).
    assert!(lim.hl > 0.0 && lim.lat < 45f64.to_radians());
    // Asking for more cone than the neck allows is an error in the report.
    let ask = |cone: f64| {
        let s = script(&format!(
            "units(\"mm\")\nzc = 6 * 0.7071\npost = ball_socket(12, 5, {cone}, at=(0, 0, zc)) | add(cyl(5, 30, z0=zc + 9))\nbase = ball_socket(12, 5, {cone}, side=\"socket\", at=(0, 0, zc)) | add(box(40, 40, 3, z0=0) | sub(cyl(6.5, 10)))\nball_joint(post, base, at=(0, 0, zc))\ndrive(post, range=(-30, 30))\n"
        ));
        s.check(None).expect("check").1
    };
    assert_eq!(ask(40.0).issues, 0);
    let rep = ask(50.0);
    assert!(
        rep.issues >= 1 && rep.text().contains("short of the ±50°"),
        "{}",
        rep.text()
    );
}

#[test]
fn detent_holding_torque_has_the_closed_form_scale() {
    let s = example("pip_click_dial");
    let (_, rep) = s.check(None).expect("check");
    let text = rep.text();
    let fwd = number_after(&text, "slips to the next position at about");
    let back = number_after(&text, "N·mm one way and");
    assert!(fwd > 0.0 && back > 0.0, "{text}");
    // Spring torque K·ψ·ψ' at the top of a flank: ψ ≈ d/arm, ψ' ≈ r·tanβ/arm (β from the
    // tangent, 45° here), so T ≈ K·d·r·tanβ/arm².
    let m = s.mech().unwrap();
    let j = m
        .joints
        .iter()
        .find(|j| matches!(j.kind, JointKind::Flexure(_)))
        .expect("arm flexure");
    let JointKind::Flexure(f) = &j.kind else {
        unreachable!()
    };
    let k = 2100.0 * f.w * f.t.powi(3) / (12.0 * f.l);
    let (r, d) = (14.0, 1.5);
    let nose = (0.0, r);
    let arm = (j.at.x - nose.0).hypot(j.at.y - nose.1);
    let t = k * d * r / (arm * arm);
    for got in [fwd, back] {
        assert!(
            got > 0.5 * t && got < 1.5 * t,
            "{got} N·mm vs about {t:.1}\n{text}"
        );
    }
    // With friction it holds more, never less.
    let with_mu = number_after(&text, "(spring only); about");
    assert!(with_mu > fwd, "{text}");
}

#[test]
fn folded_flex_stage_cancels_the_dip() {
    let s = example("pip_flex_stage");
    let (_, rep) = s.check(None).expect("check");
    let text = rep.text();
    assert!(text.contains("folded double parallelogram"), "{text}");
    // 0.6 d²/l with d = 1.5 mm per stage and l = 30 mm.
    let dip = number_after(&text, "the middle bar dips");
    assert!((dip - 0.6 * 1.5 * 1.5 / 30.0).abs() < 1e-3, "{text}");
}

#[test]
fn universal_joint_reports_where_the_yokes_meet() {
    let src = |r: f64| {
        format!(
            "units(\"mm\")\na = ujoint_yoke(12, side=\"a\", shaft=25)\ncross = ujoint_cross(12)\nb = ujoint_yoke(12, side=\"b\", shaft=25)\nujoint_joints(cross, a, b)\ndrive(cross, range=(-{r}, {r}))\ndrive(b, range=(-{r}, {r}), cycles=2)\n"
        )
    };
    let ok = script(&src(45.0)).check(None).expect("check").1;
    assert!(ok.collisions.is_empty() && ok.issues == 0, "{}", ok.text());
    let bad = script(&src(65.0)).check(None).expect("check").1;
    assert!(!bad.collisions.is_empty(), "{}", bad.text());
}
