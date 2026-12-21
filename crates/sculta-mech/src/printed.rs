//! Print-in-place compliant and snap parts: ratchets and pawls, snap fits, detents, bistable switches, flexure presets, ball sockets and Cardan parts.
//!
//! Every part here prints flat on the bed (z = 0 up) with its moving or flexing pieces bending in
//! the XY plane, never across layers. Parts carry their design data in face tags, so the
//! declaration that uses them (`click(...)`) and the checks can read it back wherever the part
//! was moved or turned.

pub mod ball;
pub mod bistable;
pub mod click;
pub mod detent;
pub mod flexpar;
pub mod geom2;
pub mod ratchet;
pub mod snap;
pub mod ujoint;

use crate::decl::{self, CouplingDecl, CouplingKind, FlexSpec, JointDecl, JointKind};
use crate::ext::{allow, count, num, ref_name, string, Area};
use crate::mechanism::{Coupling, Mechanism, Run};
use crate::rigid::v;
use click::{fmt, ClickModel};
use geom2::{any_info, find_info, p_len, p_sub, Info};
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};
use std::f64::consts::PI;
use std::sync::Arc;

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &[
    "ratchet_wheel",
    "pawl",
    "snap_hook",
    "detent",
    "detent_arm",
    "bistable",
    "flex_parallel",
    "flex_parallel_joints",
    "ball_socket",
    "ujoint_cross",
    "ujoint_yoke",
    "ujoint_joints",
    "click",
];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"PRINTED PARTS (print flat on the bed, z = 0 up; everything that flexes bends in XY; gap = print-in-place clearance)
  ratchet_wheel(teeth, r, h, depth=, face=0, chamfer=0, bore=0, hex=0, gap=0.3mm, side="wheel"|"seat")
                                          wheel turning freely counter-clockwise past its pawls; r = tip radius;
                                          face = undercut (deg); chamfer = 45° capture rim; hex = across flats;
                                          side="seat": the cut that holds a chamfered wheel captive in a housing
  pawl(wheel, angle=0, arm=, rise=15, l=6mm, t=0.8mm, width=2.4mm, gap=0.3mm, stagger=0, material="petg",
       side="pawl"|"pocket")             pawl built in place in the tooth gap nearest `angle` (deg) around the
                                          placed wheel, with a flexure web at its pivot; side="pocket": the cut
                                          its carrier needs. stagger = fraction of a pitch (finer resolution)
  snap_hook(l, t, w, undercut, lead=30, ret=90, land=, mu=0.3, flip=false, gap=0.3mm, material="petg",
            side="hook"|"slot", at=, rot=)  cantilever snap built flat: root at the origin, beam along +X (l long,
                                          t thick in Y, w tall), catch `undercut` proud on +Y (-Y with flip);
                                          the part is the head, click() adds the beam as its flexure web;
                                          side="slot": the room it flexes in, to cut from a plate around it
  detent(n, r, h, depth=1.2mm, flank=45, flat=, chamfer=0, bore=0, hex=0, gap=0.3mm, side="wheel"|"seat")
                                          wheel with n V notches (flank = degrees off radial); side="seat" as above
  detent_arm(wheel, angle=0, arm=, l=6mm, t=0.8mm, width=2.4mm, gap=0.3mm, material="petg", side="arm"|"pocket")
                                          arm built in place with its nose in the notch nearest `angle` (deg) and
                                          a flexure web at its far end; side="pocket": the cut its carrier needs
  bistable(frame, shuttle, l, h, t, w, at=, dir=(0,1,0), n=2, spacing=0.15*l, material="petg", name=)
                                          snap-through switch: n cosine beams l long rising h (t thick in XY, w tall),
                                          ends on the frame, middles through the shuttle (beam apexes centred on
                                          `at`, stacked along dir); the shuttle snaps along dir to about 2h. Declares
                                          the shuttle's slider if it has no joint. Bistable only if h/t >= 2.31
  flex_parallel(l, t, w, travel, side="stage"|"mid"|"base", double=true, spacing=, gap=0.3mm, material="petg", at=, rot=)
                                          parallelogram flexure stage built flat: blades along X (l x t, w tall) bending
                                          in XY, stage travelling ±travel along Y; double = folded pair whose dips cancel.
                                          The blocks only: the blades come from flex_parallel_joints
  flex_parallel_joints(stage, base, mid=)  blade-slide joints (and the folded pair's 1:1 coupling) read from the
                                          stage block's data; drive the stage (for the double, its joint is the
                                          inner pair: the stage moves twice the joint value)
  ball_socket(d, neck, cone, gap=0.35mm, retain=0.15mm, wall=2mm, neck_len=d/2, side="ball"|"socket", at=)
                                          print-in-place ball (Ø d, cut flat 45° below its equator, neck Ø `neck` rising +Z)
                                          and socket ring (lip `retain` inside the ball) for ball_joint(..., at=same at);
                                          the origin is the ball centre, 0.707 x d/2 above the bed. Checks the cone limit
                                          against `cone` (deg), the lip past the equator and the 45° overhangs
  ujoint_cross(s, pin=0.36s, wall=0.22s, gap=0.3mm, material="petg", at=, rot=)
  ujoint_yoke(s, side="a"|"b", pin=, wall=, gap=, shaft=0, at=, rot=)
                                          print-in-place universal joint lying flat, shafts along X: an s-sized cross
                                          with four blind holes, two yokes whose pins (axes leaning ±45°) point into it;
                                          side "a" reaches toward -X, "b" toward +X; pin = pin diameter (>= 2.4 mm),
                                          wall = arm thickness (>= 2.4 mm); give all three the same s, pin, wall, gap
                                          and placement (turn only about Z). shaft= adds a square shaft that long
  ujoint_joints(cross, a, b)              revolute joints for them: the cross turns in yoke a, yoke b on the cross
  click(follower, carrier, driver, name=)  the follower (pawl, snap hook, detent arm) bends on its flexure
                                          (declared from the part's data) only as far as the driver pushes it;
                                          reports lift, spring strain, forces and part checks
"#;

pub const AREA: Area = Area {
    names: NAMES,
    spec: SPEC,
    call,
};

/// Run one of this module's functions; `None` when `name` is not one of them.
fn call(scene: &mut Scene, name: &str, args: &ExtArgs) -> Option<Result<ExtVal, String>> {
    if !NAMES.contains(&name) {
        return None;
    }
    let mm = scene.unit.meters_per_unit() * 1000.0;
    let mmu = move |x: f64| x / mm;
    Some(match name {
        "ratchet_wheel" => ratchet_wheel(args, mm, mmu),
        "pawl" => pawl(args, mm, mmu),
        "snap_hook" => snap_hook(args, mm, mmu),
        "detent" => detent_wheel(args, mm, mmu),
        "detent_arm" => detent_arm(args, mm, mmu),
        "bistable" => bistable_decl(scene, args, mm, mmu),
        "flex_parallel" => flex_parallel(args, mm, mmu),
        "flex_parallel_joints" => flex_parallel_joints(scene, args, mm),
        "ball_socket" => ball_socket(args, mm, mmu),
        "ujoint_cross" | "ujoint_yoke" => ujoint_part(name, args, mm, mmu),
        "ujoint_joints" => ujoint_joints(scene, args, mm),
        "click" => click_decl(scene, args),
        _ => Err(format!("unknown printed-part function '{name}'")),
    })
}

fn side_of(args: &ExtArgs, allowed: &[&str]) -> Result<String, String> {
    let s = string(args, 99, &["side"])?.unwrap_or_else(|| allowed[0].to_string());
    if !allowed.contains(&s.as_str()) {
        return Err(format!(
            "side must be one of {} (got '{s}')",
            allowed
                .iter()
                .map(|a| format!("\"{a}\""))
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }
    Ok(s)
}

fn material(args: &ExtArgs) -> Result<String, String> {
    crate::ext::material_arg(args)
}

fn ratchet_wheel(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "teeth", "z", "r", "h", "depth", "face", "chamfer", "bore", "hex", "gap", "side",
        ],
        true,
    )?;
    let z = count(args, 0, &["teeth", "z"], None)?;
    let r = num(args, 1, &["r"], None)?;
    let h = num(args, 2, &["h"], None)?;
    let arc_pitch = 2.0 * std::f64::consts::PI * r / z.max(1) as f64;
    let depth = num(
        args,
        99,
        &["depth"],
        Some((0.45 * arc_pitch).clamp(mmu(1.2), mmu(3.0))),
    )?;
    let w = ratchet::Wheel {
        z,
        r,
        rr: r - depth,
        h,
        land: mmu(0.6).min(0.2 * arc_pitch),
        root: mmu(1.0).min(0.25 * arc_pitch),
        face: num(args, 99, &["face"], Some(0.0))?.to_radians(),
        chamfer: num(args, 99, &["chamfer"], Some(0.0))?,
    };
    w.check(mm)?;
    let gap = num(args, 99, &["gap"], Some(mmu(0.3)))?;
    let mesh = match side_of(args, &["wheel", "seat"])?.as_str() {
        "seat" => ratchet::seat(&w, gap, args.op_id)?,
        _ => ratchet::wheel(
            &w,
            num(args, 99, &["bore"], Some(0.0))?,
            num(args, 99, &["hex"], Some(0.0))?,
            args.op_id,
        )?,
    };
    Ok(ExtVal::Mesh(Arc::new(mesh)))
}

fn pawl(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "wheel", "angle", "arm", "rise", "l", "t", "width", "gap", "stagger", "material",
            "side",
        ],
        false,
    )?;
    let wm = args
        .get(0, &["wheel"])
        .and_then(ExtVal::as_mesh)
        .ok_or("pawl needs the ratchet wheel part first: pawl(wheel, angle=...)")?;
    let (w, c, th, z0) = ratchet::find_wheel(wm)?;
    let spec = ratchet::PawlSpec {
        angle: num(args, 1, &["angle"], Some(0.0))?.to_radians(),
        arm: num(args, 99, &["arm"], Some((0.8 * w.r).max(mmu(10.0))))?,
        rise: num(args, 99, &["rise"], Some(15.0))?.to_radians(),
        gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
        l: num(args, 99, &["l"], Some(mmu(6.0)))?,
        t: num(args, 99, &["t"], Some(mmu(0.8)))?,
        width: num(args, 99, &["width"], Some(mmu(2.4)))?,
        stagger: num(args, 99, &["stagger"], Some(0.0))?,
        material: material(args)?,
    };
    if spec.t * mm < 0.4 {
        return Err(format!(
            "t = {} mm is thinner than one 0.4 mm extrusion; use t >= 0.8 mm",
            fmt(spec.t * mm)
        ));
    }
    let pw = ratchet::layout(&w, c, th, z0, &spec)?;
    let pocket = side_of(args, &["pawl", "pocket"])? == "pocket";
    Ok(ExtVal::Mesh(Arc::new(ratchet::pawl_mesh(
        &pw, &spec, pocket, args.op_id,
    )?)))
}

fn snap_hook(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    let mut keys = vec![
        "l", "t", "w", "undercut", "u", "lead", "ret", "land", "mu", "flip", "gap", "material",
        "side",
    ];
    keys.extend(crate::ext::PLACEMENT);
    allow(args, &keys, true)?;
    let t = num(args, 1, &["t"], None)?;
    let h = snap::Hook {
        l: num(args, 0, &["l"], None)?,
        t,
        w: num(args, 2, &["w"], None)?,
        u: num(args, 3, &["undercut", "u"], None)?,
        lead: num(args, 99, &["lead"], Some(30.0))?.to_radians(),
        ret: num(args, 99, &["ret"], Some(90.0))?.to_radians(),
        land: num(args, 99, &["land"], Some(mmu(0.8).max(0.5 * t)))?,
        mu: num(args, 99, &["mu"], Some(0.3))?,
        flip: crate::ext::flag(args, &["flip"], false)?,
        material: material(args)?,
    };
    h.check(mm)?;
    let gap = num(args, 99, &["gap"], Some(mmu(0.3)))?;
    let mesh = match side_of(args, &["hook", "slot"])?.as_str() {
        "slot" => h.slot(gap, args.op_id)?,
        _ => h.mesh(args.op_id)?,
    };
    Ok(ExtVal::Mesh(Arc::new(mesh)))
}

fn detent_wheel(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "n", "r", "h", "depth", "flank", "flat", "chamfer", "bore", "hex", "gap", "side",
        ],
        true,
    )?;
    let gap = num(args, 99, &["gap"], Some(mmu(0.3)))?;
    let w = detent::Notches {
        n: count(args, 0, &["n"], None)?,
        r: num(args, 1, &["r"], None)?,
        h: num(args, 2, &["h"], None)?,
        depth: num(args, 99, &["depth"], Some(mmu(1.2)))?,
        flank: num(args, 99, &["flank"], Some(45.0))?.to_radians(),
        flat: num(args, 99, &["flat"], Some(mmu(0.8) + 2.0 * gap))?,
        chamfer: num(args, 99, &["chamfer"], Some(0.0))?,
    };
    w.check(mm)?;
    let mesh = match side_of(args, &["wheel", "seat"])?.as_str() {
        "seat" => ratchet::seat_cut(w.r, w.h, w.chamfer, gap, args.op_id)?,
        _ => w.mesh(
            num(args, 99, &["bore"], Some(0.0))?,
            num(args, 99, &["hex"], Some(0.0))?,
            args.op_id,
        )?,
    };
    Ok(ExtVal::Mesh(Arc::new(mesh)))
}

fn detent_arm(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "wheel", "angle", "arm", "l", "t", "width", "gap", "material", "side",
        ],
        false,
    )?;
    let wm = args
        .get(0, &["wheel"])
        .and_then(ExtVal::as_mesh)
        .ok_or("detent_arm needs the detent wheel part first: detent_arm(wheel, angle=...)")?;
    let (w, c, th, z0) = detent::find_wheel(wm)?;
    let spec = detent::ArmSpec {
        angle: num(args, 1, &["angle"], Some(0.0))?.to_radians(),
        arm: num(args, 99, &["arm"], Some((0.8 * w.r).max(mmu(10.0))))?,
        gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
        l: num(args, 99, &["l"], Some(mmu(6.0)))?,
        t: num(args, 99, &["t"], Some(mmu(0.8)))?,
        width: num(args, 99, &["width"], Some(mmu(2.4)))?,
        material: material(args)?,
    };
    if spec.t * mm < 0.4 {
        return Err(format!(
            "t = {} mm is thinner than one 0.4 mm extrusion; use t >= 0.8 mm",
            fmt(spec.t * mm)
        ));
    }
    let arm = detent::layout(&w, c, th, z0, &spec)?;
    let pocket = side_of(args, &["arm", "pocket"])? == "pocket";
    Ok(ExtVal::Mesh(Arc::new(detent::arm_mesh(
        &arm, &spec, pocket, args.op_id,
    )?)))
}

/// `bistable(frame, shuttle, l, h, t, w, ...)`: the snap-through beams as a spring between the
/// frame and the shuttle, and the shuttle's slider along `dir` unless it already has a joint.
fn bistable_decl(
    scene: &mut Scene,
    args: &ExtArgs,
    mm: f64,
    mmu: impl Fn(f64) -> f64,
) -> Result<ExtVal, String> {
    allow(
        args,
        &[
            "frame", "shuttle", "l", "h", "t", "w", "at", "dir", "n", "spacing", "material", "name",
        ],
        false,
    )?;
    let frame = ref_name(scene, args, 0, &["frame"], true)?;
    let shuttle = ref_name(scene, args, 1, &["shuttle"], true)?
        .ok_or("the shuttle must be a part (the block that joins the beams' middles)")?;
    let (l, h, t, w) = (
        num(args, 2, &["l"], None)?,
        num(args, 3, &["h"], None)?,
        num(args, 4, &["t"], None)?,
        num(args, 5, &["w"], None)?,
    );
    if !(l > 0.0 && h > 0.0 && t > 0.0 && w > 0.0) {
        return Err("bistable needs l, h, t and w > 0".into());
    }
    if t * mm < 0.8 {
        return Err(format!(
            "t = {} mm is under two 0.4 mm extrusions; use t >= 0.8 mm",
            fmt(t * mm)
        ));
    }
    if h > 0.25 * l {
        return Err(format!(
            "a rise of {} on a {} beam is too steep for the shallow-arch model: keep h under l/4",
            fmt(h),
            fmt(l)
        ));
    }
    let at = match args.get(99, &["at"]) {
        Some(val) => crate::ext::vec3(val)?,
        None => return Err("give at=(x, y, z): the middle of the beams' apexes".into()),
    };
    let dir = match args.get(99, &["dir"]) {
        Some(val) => crate::ext::axis_of(val)?,
        None => v(0.0, 1.0, 0.0),
    };
    if dir.z.abs() > 1e-9 {
        return Err(
            "the switch snaps in XY so the beams bend across layers never: give dir with no Z part"
                .into(),
        );
    }
    let dir = dir.normalized();
    let n = count(args, 99, &["n"], Some(2))?;
    if !(2..=4).contains(&n) {
        return Err(
            "n must be 2..4: one beam twists through its antisymmetric mode and loses the snap"
                .into(),
        );
    }
    let spacing = num(args, 99, &["spacing"], Some(0.15 * l))?;
    if spacing < t + mmu(0.3) {
        return Err(format!(
            "beams {} apart fuse at {} thick: space them at least {} apart",
            fmt(spacing),
            fmt(t),
            fmt(t + mmu(0.3))
        ));
    }
    let material = material(args)?;
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{shuttle}_snap"));
    let mat = crate::materials::find(&material).ok_or("unknown material")?;
    // The far stable position, for the slider's range.
    let c = bistable::curve(
        bistable::Arch {
            l: l * mm,
            h: h * mm,
            t: t * mm,
            w: w * mm,
            e: mat.e_mpa,
        },
        0.0,
        2.4,
        240,
    );
    let far = c.stable2().map(|d| d / mm).unwrap_or(2.0 * h);
    let has_joint = decl::with(|d| d.joints.iter().any(|j| j.child == shuttle));
    if !has_joint {
        let jd = JointDecl {
            name: shuttle.clone(),
            kind: JointKind::Slider,
            child: shuttle.clone(),
            parent: frame.clone(),
            at,
            axis: dir,
            range: Some((0.0, far)),
            line: args.line,
        };
        decl::with(|d| {
            if d.joints.iter().any(|j| j.name == jd.name) {
                return Err(format!(
                    "a joint named '{}' already exists; name the shuttle part differently",
                    jd.name
                ));
            }
            d.joints.push(jd);
            Ok(())
        })?;
    }
    decl::with(|d| {
        if d.springs.iter().any(|s| s.name == name) {
            return Err(format!(
                "a spring named '{name}' already exists (give this one name=\"...\")"
            ));
        }
        d.springs.push(decl::SpringDecl {
            name: name.clone(),
            a: frame,
            b: Some(shuttle),
            shape: decl::SpringShape::Bistable {
                at,
                dir,
                l,
                rise: h,
                n,
                spacing,
            },
            t,
            h: w,
            material,
            line: args.line,
        });
        Ok(())
    })?;
    Ok(ExtVal::Str(name))
}

fn flex_parallel(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    let mut keys = vec![
        "l", "t", "w", "travel", "side", "double", "spacing", "gap", "material",
    ];
    keys.extend(crate::ext::PLACEMENT);
    allow(args, &keys, true)?;
    let (l, t) = (num(args, 0, &["l"], None)?, num(args, 1, &["t"], None)?);
    let st = flexpar::Stage {
        l,
        t,
        w: num(args, 2, &["w"], None)?,
        travel: num(args, 3, &["travel"], None)?,
        gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
        double: crate::ext::flag(args, &["double"], true)?,
        s_in: num(args, 99, &["spacing"], Some((0.4 * l).max(mmu(8.0))))?,
        m: mmu(2.0).max(2.0 * t),
        bs: mmu(5.0).max(3.0 * t),
        material: material(args)?,
    };
    st.check(mm)?;
    let side = side_of(args, &["stage", "mid", "base"])?;
    Ok(ExtVal::Mesh(Arc::new(st.mesh(&side, args.op_id)?)))
}

fn flex_parallel_joints(scene: &mut Scene, args: &ExtArgs, mm: f64) -> Result<ExtVal, String> {
    allow(args, &["stage", "base", "mid"], false)?;
    let stage = ref_name(scene, args, 0, &["stage"], true)?.ok_or("the stage must be a part")?;
    let base = ref_name(scene, args, 1, &["base"], true)?;
    let mid = ref_name(scene, args, 99, &["mid"], true)?;
    let mesh = scene.get_part(&stage).map_err(|e| e.to_string())?;
    let i = find_info(mesh, "flexpar")
        .ok_or_else(|| format!("'{stage}' is not a flex_parallel(..., side=\"stage\") part"))?;
    let pl = geom2::place(mesh, &i).map_err(|e| format!("'{stage}': {e}"))?;
    let (first, second) = flexpar::layouts(&i)?;
    let (l, t, w) = (i.get("l")?, i.get("t")?, i.get("w")?);
    let material = i.str("mat").unwrap_or("petg").to_string();
    let z = pl.dz + 0.5 * w;
    let travel = pl.d((0.0, 1.0));
    let joint = |child: &str, parent: Option<String>, lay: &flexpar::Layout| {
        let at = pl.p(lay.at);
        let d = pl.d((lay.sign, 0.0));
        JointDecl {
            name: child.to_string(),
            kind: JointKind::BladeSlide(decl::BladeSpec {
                l,
                t,
                w,
                n: 2,
                spacing: Some(lay.spacing),
                dir: Some(v(d.0, d.1, 0.0)),
                material: material.clone(),
                slices: 8,
            }),
            child: child.to_string(),
            parent,
            at: v(at.0, at.1, z),
            axis: v(travel.0, travel.1, 0.0),
            range: Some((-lay.range, lay.range)),
            line: args.line,
        }
    };
    let mut joints = Vec::new();
    let mut couplings = Vec::new();
    let dip = |d: f64| 0.6 * d * d / l;
    let d = i.get("travel")?;
    let note = match (second, &mid) {
        (Some(inner), Some(mid)) => {
            joints.push(joint(mid, base, &first));
            joints.push(joint(&stage, Some(mid.clone()), &inner));
            couplings.push(CouplingDecl {
                name: format!("{mid}~{stage}"),
                kind: CouplingKind::Linear {
                    ratio: 1.0,
                    offset: 0.0,
                },
                a: mid.clone(),
                b: stage.clone(),
                line: args.line,
            });
            format!(
                "flex_parallel '{stage}': folded double parallelogram; at ±{} mm the middle bar dips {} mm toward the base and the stage's own pair dips it back the same, so the stage runs straight to first order (the stage's joint value is half its travel)",
                fmt(d * mm),
                fmt(dip(0.5 * d) * mm)
            )
        }
        (Some(_), None) => {
            return Err("a double flex_parallel needs mid= (its side=\"mid\" part)".into())
        }
        (None, _) => {
            joints.push(joint(&stage, base, &first));
            format!(
                "flex_parallel '{stage}': single parallelogram; at ±{} mm the stage dips {} mm toward the base (use double=true to cancel it)",
                fmt(d * mm),
                fmt(dip(d) * mm)
            )
        }
    };
    decl::with(|dc| {
        for jd in &joints {
            if dc
                .joints
                .iter()
                .any(|j| j.child == jd.child || j.name == jd.name)
            {
                return Err(format!("'{}' already has a joint", jd.child));
            }
        }
        dc.joints.extend(joints);
        dc.couplings.extend(couplings);
        dc.notes.push(note);
        Ok(())
    })?;
    Ok(ExtVal::Str(stage))
}

fn ujoint_part(
    name: &str,
    args: &ExtArgs,
    mm: f64,
    mmu: impl Fn(f64) -> f64,
) -> Result<ExtVal, String> {
    let mut keys = vec!["s", "pin", "wall", "gap", "material", "side", "shaft"];
    keys.extend(crate::ext::PLACEMENT);
    allow(args, &keys, true)?;
    let s = num(args, 0, &["s"], None)?;
    let rp = 0.5 * num(args, 99, &["pin"], Some((0.36 * s).max(mmu(2.4))))?;
    let ta = num(args, 99, &["wall"], Some((0.22 * s).max(mmu(2.4))))?;
    let uj = ujoint::UJoint {
        s,
        rp,
        ta,
        g: num(args, 99, &["gap"], Some(mmu(0.3)))?,
        m: mmu(1.2).max(0.5 * rp),
        tb: mmu(3.0).max(0.25 * s),
        material: material(args)?,
    };
    uj.check(mm)?;
    let mesh = if name == "ujoint_cross" {
        if args.get(99, &["side"]).is_some() || args.get(99, &["shaft"]).is_some() {
            return Err("ujoint_cross takes no side= or shaft= (those are for ujoint_yoke)".into());
        }
        let mut m = uj.cross(mm, args.op_id)?;
        m.tag_all_faces(&uj.tag(mm));
        m
    } else {
        let side = side_of(args, &["a", "b"])?;
        let shaft = num(args, 99, &["shaft"], Some(0.0))?;
        uj.yoke(&side, shaft.max(0.0), mm, args.op_id)?
    };
    Ok(ExtVal::Mesh(Arc::new(mesh)))
}

fn ujoint_joints(scene: &mut Scene, args: &ExtArgs, mm: f64) -> Result<ExtVal, String> {
    allow(args, &["cross", "a", "b"], false)?;
    let cross = ref_name(scene, args, 0, &["cross"], true)?.ok_or("the cross must be a part")?;
    let a = ref_name(scene, args, 1, &["a"], true)?;
    let b = ref_name(scene, args, 2, &["b"], true)?.ok_or("yoke b must be a part")?;
    let mesh = scene.get_part(&cross).map_err(|e| e.to_string())?;
    let i = find_info(mesh, "ujoint")
        .ok_or_else(|| format!("'{cross}' is not a ujoint_cross(...) part"))?;
    let mut nx = v(0.0, 0.0, 0.0);
    for fi in 0..mesh.faces.len() {
        if mesh.faces[fi].has_tag(ujoint::REF) {
            let n = mesh.face_normal(fi);
            nx = v(nx.x + n.x, nx.y + n.y, nx.z + n.z);
        }
    }
    if nx.len() < 1e-12 {
        return Err(format!(
            "'{cross}': its reference face is gone (was it cut away?)"
        ));
    }
    let nx = nx.normalized();
    if nx.z.abs() > 1e-6 {
        return Err(format!(
            "'{cross}' is not lying flat: turn it only about Z so the pins keep their 45° lean"
        ));
    }
    let bb = mesh.aabb();
    let at = v(
        0.5 * (bb.min.x + bb.max.x),
        0.5 * (bb.min.y + bb.max.y),
        bb.min.z + i.get("zc")?,
    );
    let (a1, a2) = ujoint::axes(nx.y.atan2(nx.x));
    let rev = |name: &str, child: &str, parent: Option<String>, axis| JointDecl {
        name: name.to_string(),
        kind: JointKind::Revolute,
        child: child.to_string(),
        parent,
        at,
        axis,
        range: None,
        line: args.line,
    };
    let joints = [
        rev(&cross, &cross, a, a1),
        rev(&b, &b, Some(cross.clone()), a2),
    ];
    let uj = ujoint::UJoint {
        s: i.get("s")?,
        rp: i.get("rp")?,
        ta: i.get("ta")?,
        g: i.get("g")?,
        m: i.get("m")?,
        tb: i.get("tb")?,
        material: i.str("mat").unwrap_or("petg").to_string(),
    };
    let yield_mpa = crate::materials::find(&uj.material)
        .map(|m| m.yield_mpa)
        .ok_or("unknown material")?;
    let notes = uj.notes(&cross, mm, yield_mpa);
    decl::with(|dc| {
        for jd in &joints {
            if dc
                .joints
                .iter()
                .any(|j| j.child == jd.child || j.name == jd.name)
            {
                return Err(format!("'{}' already has a joint", jd.child));
            }
        }
        dc.joints.extend(joints);
        dc.notes.extend(notes);
        Ok(())
    })?;
    Ok(ExtVal::Str(cross))
}

fn ball_socket(args: &ExtArgs, mm: f64, mmu: impl Fn(f64) -> f64) -> Result<ExtVal, String> {
    if args.get(99, &["rot", "rotate"]).is_some() {
        return Err(
            "ball_socket keeps the ball axis vertical so nothing overhangs past 45°: place it with at= only"
                .into(),
        );
    }
    allow(
        args,
        &[
            "d", "neck", "cone", "gap", "retain", "wall", "neck_len", "side", "at", "center", "z0",
        ],
        true,
    )?;
    let d = num(args, 0, &["d"], None)?;
    let neck = num(args, 1, &["neck"], None)?;
    let bs = ball::BallSocket {
        r: 0.5 * d,
        rn: 0.5 * neck,
        gap: num(args, 99, &["gap"], Some(mmu(0.35)))?,
        retain: num(args, 99, &["retain"], Some(mmu(0.15)))?,
        wall: num(args, 99, &["wall"], Some(mmu(2.0)))?,
        neck_len: num(args, 99, &["neck_len"], Some(0.5 * d))?,
        cone: num(args, 2, &["cone"], Some(30.0))?.to_radians(),
    };
    if !(d > 0.0 && neck > 0.0 && neck < d) {
        return Err("ball_socket needs d > neck > 0".into());
    }
    if neck * mm < 2.0 {
        return Err(format!(
            "a neck Ø{} mm is too thin to print and hold; use neck >= 2 mm",
            fmt(neck * mm)
        ));
    }
    let mesh = match side_of(args, &["ball", "socket"])?.as_str() {
        "socket" => {
            let notes = bs.notes(&format!("(line {})", args.line), mm);
            decl::with(|dc| dc.notes.extend(notes));
            bs.socket(args.op_id)?
        }
        _ => {
            bs.limits()?;
            bs.ball(args.op_id)?
        }
    };
    Ok(ExtVal::Mesh(Arc::new(mesh)))
}

/// Design data with a flexure: (kind, data).
fn flex_info(mesh: &sculta_core::PolyMesh) -> Option<Info> {
    let i = any_info(mesh)?;
    (i.num("px").is_some() && i.num("l").is_some()).then_some(i)
}

/// `click(follower, carrier, driver)`: declare the follower's flexure (from its part data) unless
/// it already has a joint, then the click coupling.
fn click_decl(scene: &mut Scene, args: &ExtArgs) -> Result<ExtVal, String> {
    allow(args, &["follower", "carrier", "driver", "name"], false)?;
    let fol = ref_name(scene, args, 0, &["follower"], true)?
        .ok_or("the follower cannot be the ground")?;
    let carrier = ref_name(scene, args, 1, &["carrier"], true)?;
    let driver = ref_name(scene, args, 2, &["driver"], true)?.ok_or(
        "the driver must be a part (the wheel, catch or notched part that pushes the follower)",
    )?;
    if driver == fol || carrier.as_deref() == Some(fol.as_str()) {
        return Err("follower, carrier and driver must be three different parts".into());
    }
    let has_joint = decl::with(|d| d.joints.iter().any(|j| j.child == fol));
    if !has_joint {
        let mesh = scene.get_part(&fol).map_err(|e| e.to_string())?;
        let i = flex_info(mesh).ok_or_else(|| {
            format!(
                "'{fol}' has no joint and no built-in flexure: declare flexure({fol}, ...) or revolute({fol}, ...) first"
            )
        })?;
        // Parts built about the origin carry their flexure in local coordinates.
        let (at, dir) = if i.num("local") == Some(1.0) {
            let pl = geom2::place(mesh, &i).map_err(|e| format!("'{fol}': {e}"))?;
            let p = pl.p(i.p2("p")?);
            let d = pl.d(i.p2("d")?);
            (v(p.0, p.1, pl.dz + i.get("pz")?), v(d.0, d.1, 0.0))
        } else {
            (
                v(i.get("px")?, i.get("py")?, i.get("pz")?),
                v(i.get("dx")?, i.get("dy")?, 0.0),
            )
        };
        let spec = FlexSpec {
            l: i.get("l")?,
            t: i.get("t")?,
            w: i.get("w")?,
            dir: Some(dir),
            material: i.str("mat").unwrap_or("petg").to_string(),
            slices: 8,
        };
        let jd = JointDecl {
            name: fol.clone(),
            kind: JointKind::Flexure(spec),
            child: fol.clone(),
            parent: carrier,
            at,
            axis: v(0.0, 0.0, 1.0),
            range: None,
            line: args.line,
        };
        decl::with(|d| {
            if d.joints.iter().any(|j| j.name == jd.name) {
                return Err(format!(
                    "a joint named '{}' already exists; name the follower part differently",
                    jd.name
                ));
            }
            d.joints.push(jd);
            Ok(())
        })?;
    }
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{driver}~{fol}"));
    decl::with(|d| {
        d.couplings.push(CouplingDecl {
            name: name.clone(),
            kind: CouplingKind::Click,
            a: driver,
            b: fol,
            line: args.line,
        })
    });
    Ok(ExtVal::Str(name))
}

/// Part-specific checks for a click coupling, read from the parts' design data.
pub fn notes(m: &Mechanism, k: &ClickModel) -> Vec<String> {
    let fol = &m.bodies[m.joints[k.joint].child].mesh;
    let drv = &m.bodies[k.driver].mesh;
    let mut out = attach_notes(m, k);
    let unit = if k.turn { "N·mm" } else { "N" };
    if let Some(i) = find_info(fol, "snap") {
        out.extend(snap_notes(m, k, &i));
        return out;
    }
    out.extend(spring_notes(m, k));
    if let (Some(_), Some(wi)) = (find_info(fol, "detent_arm"), find_info(drv, "detent")) {
        match detent::Notches::from_info(&wi) {
            Ok(w) => out.extend(detent_notes(m, k, &w)),
            Err(e) => out.push(format!("ERROR {e}")),
        }
    } else if let (Some(p), Some(_)) = (find_info(fol, "pawl"), find_info(drv, "ratchet")) {
        match ratchet::find_wheel(drv) {
            Ok((w, ..)) => out.extend(ratchet_notes(m, k, &p, &w)),
            Err(e) => out.push(format!("ERROR {e}")),
        }
    } else if let Some((fwd, back)) = pushes(m, k) {
        out.push(format!(
            "pushing it over takes up to {} {unit} forward and {} {unit} back (spring only, no friction)",
            fmt(fwd),
            fmt(back)
        ));
    }
    out
}

/// The follower's flexure web must reach into both parts it joins, or it prints loose.
fn attach_notes(m: &Mechanism, k: &ClickModel) -> Vec<String> {
    let mut out = Vec::new();
    let j = &m.joints[k.joint];
    let JointKind::Flexure(f) = &j.kind else {
        return out;
    };
    let Some(dir) = f.dir.map(|d| d.normalized()) else {
        return out;
    };
    let reach = 0.5 * f.l + 0.5 * crate::compliant::extend_len(f.t, f.l);
    let plane = geom2::Plane::new(j.at, j.axis.normalized());
    let id = crate::rigid::Rigid::IDENTITY;
    let mut ends = vec![(j.child, 1.0)];
    if let Some(p) = j.parent {
        ends.push((p, -1.0));
    }
    for (b, sg) in ends {
        let segs = geom2::section(&m.bodies[b].mesh, &id, &plane);
        let p = crate::rigid::add(j.at, crate::rigid::mul(dir, sg * reach));
        if !geom2::inside_segs(plane.to2(p), &segs) {
            out.push(format!(
                "ERROR the {} end of '{}''s flexure web does not sit inside '{}': it would print loose; {}",
                if sg > 0.0 { "free" } else { "root" },
                j.name,
                m.bodies[b].name,
                if sg > 0.0 {
                    "rebuild the part rather than cutting it"
                } else {
                    "move the part so its root is on the carrier, or extend the carrier there"
                }
            ));
        }
    }
    out
}

/// Snap hook: Bayer's closed forms at the deflection the mating part forces.
fn snap_notes(m: &Mechanism, k: &ClickModel, i: &Info) -> Vec<String> {
    let mut out = Vec::new();
    let Ok(h) = snap::from_info(i) else {
        return out;
    };
    let Some(mat) = crate::materials::find(&h.material) else {
        return out;
    };
    let mm = m.unit_mm;
    let reach = i.num("reach").unwrap_or(h.l);
    // The head turns about the beam's middle in the model: the land moves this far.
    let y = k.lift.max() * (reach - 0.5 * h.l);
    let b = snap::bayer(
        snap::Beam {
            l: reach * mm,
            t: h.t * mm,
            w: h.w * mm,
        },
        y * mm,
        mat.e_mpa,
        h.mu,
        h.lead,
        h.ret,
    );
    let safe_y = 0.67 * mat.strain_limit * (reach * mm).powi(2) / (h.t * mm);
    out.push(if b.strain > mat.strain_limit {
        format!(
            "ERROR the hook deflects {} mm at the catch: {:.2}% root strain over the {:.1}% {} limit (it takes {} mm); lengthen l, thin t or reduce the undercut",
            fmt(y * mm),
            b.strain * 100.0,
            mat.strain_limit * 100.0,
            mat.id,
            fmt(safe_y)
        )
    } else {
        format!(
            "snap hook deflects {} mm at the catch: {:.2}% root strain (limit {:.1}% for {}, good to {} mm); Bayer y = 0.67·ε·l²/t with l = {} mm to the catch",
            fmt(y * mm),
            b.strain * 100.0,
            mat.strain_limit * 100.0,
            mat.id,
            fmt(safe_y),
            fmt(reach * mm)
        )
    });
    out.push(
        "the flexure line below assumes an even bend; an end-loaded hook strains about 1.5x that at its root (the line above)".into(),
    );
    out.push(format!(
        "deflection force {} N; pushing it home takes about {} N (μ {}, {:.0}° lead)",
        fmt(b.p),
        fmt(b.mate),
        fmt(h.mu),
        h.lead.to_degrees()
    ));
    out.push(match b.part {
        Some(f) => format!(
            "pulling it apart takes about {} N ({:.0}° retention face)",
            fmt(f),
            h.ret.to_degrees()
        ),
        None => format!(
            "it does not pull apart ({:.0}° retention face locks with μ {}): press the hook in to release it",
            h.ret.to_degrees(),
            fmt(h.mu)
        ),
    });
    if mat.id == "pla" {
        out.push("PLA snaps are fine for a few assemblies but crack with repeated use; PETG, PP or nylon last".into());
    }
    out
}

/// The follower's spring: strain at full lift and the work to push it over.
fn spring_notes(m: &Mechanism, k: &ClickModel) -> Vec<String> {
    let mut out = Vec::new();
    let j = &m.joints[k.joint];
    let JointKind::Flexure(f) = &j.kind else {
        return out;
    };
    let Some(mat) = crate::materials::find(&f.material) else {
        return out;
    };
    let mm = m.unit_mm;
    let psi = k.lift.max();
    let strain = f.t * psi / (2.0 * f.l);
    let safe = (2.0 * mat.strain_limit * f.l / f.t).to_degrees();
    out.push(if strain > mat.strain_limit {
        format!(
            "ERROR its spring bends {:.1}° per click: {:.2}% strain over the {:.1}% {} limit (safe ±{}°); lengthen the web (l) or thin it (t)",
            psi.to_degrees(),
            strain * 100.0,
            mat.strain_limit * 100.0,
            mat.id,
            fmt(safe)
        )
    } else {
        format!(
            "spring web {}x{} mm bends {:.1}° per click: {:.2}% strain (limit {:.1}% for {})",
            fmt(f.l * mm),
            fmt(f.t * mm),
            psi.to_degrees(),
            strain * 100.0,
            mat.strain_limit * 100.0,
            mat.id
        )
    });
    if mat.id == "pla" {
        out.push(
            "PLA creeps and fatigues: the spring weakens over time; print it in PETG, PP or nylon"
                .into(),
        );
    }
    out
}

/// Largest push (torque in N·mm, or force in N) to move the driver forward and back against
/// the follower's spring, frictionless: E = ½ K ψ², push = dE/ds.
pub fn pushes(m: &Mechanism, k: &ClickModel) -> Option<(f64, f64)> {
    let kf = m.flex_stiffness(&m.joints[k.joint])?;
    let (mut fwd, mut back) = (0.0f64, 0.0f64);
    for i in 0..k.lift.ys.len() {
        let push = kf * k.lift.ys[i] * k.lift.slope(i);
        fwd = fwd.max(push);
        back = back.max(-push);
    }
    let scale = if k.turn { 1.0 } else { 1.0 / m.unit_mm };
    Some((fwd * scale, back * scale))
}

/// Detent: positions, free play, and the torque to turn it out of a position each way.
fn detent_notes(m: &Mechanism, k: &ClickModel, w: &detent::Notches) -> Vec<String> {
    let mut out = vec![format!(
        "detent: {} positions {}° apart, notches {} mm deep with {}° flanks",
        w.n,
        fmt(w.pitch().to_degrees()),
        fmt(w.depth * m.unit_mm),
        fmt(w.flank.to_degrees())
    )];
    // Free play: how far the wheel turns from a position before the arm moves.
    let n = k.lift.ys.len();
    let rest = |i: usize| k.lift.ys[i] <= 1e-9;
    let fwd = (0..n).take_while(|&i| rest(i)).count();
    let back = (0..n).take_while(|&i| rest((n - i) % n)).count();
    let step = k.lift.span / n as f64;
    out.push(format!(
        "free play about +{:.1}° / -{:.1}° before the arm bears (the print gap)",
        (fwd.saturating_sub(1)) as f64 * step.to_degrees(),
        back.saturating_sub(1) as f64 * step.to_degrees()
    ));
    if let Some((f, b)) = pushes(m, k) {
        let beta = 0.5 * PI - w.flank;
        let mu = 0.3;
        let factor = (beta.tan() + mu) / (beta.tan() * (1.0 - mu * beta.tan()).max(1e-9));
        out.push(format!(
            "holding torque: it slips to the next position at about {} N·mm one way and {} N·mm the other (spring only); about {} and {} N·mm with μ {} on the flanks",
            fmt(f),
            fmt(b),
            fmt(f * factor),
            fmt(b * factor),
            fmt(mu)
        ));
        if 1.0 - mu * beta.tan() <= 0.0 {
            out.push(format!(
                "ERROR {}° flanks lock with friction (μ {}): the arm cannot climb out; use flank >= {}°",
                fmt(w.flank.to_degrees()),
                fmt(mu),
                fmt((0.5 * PI - (1.0 / mu).atan()).to_degrees().ceil())
            ));
        }
    }
    out
}

fn ratchet_notes(m: &Mechanism, k: &ClickModel, p: &Info, w: &ratchet::Wheel) -> Vec<String> {
    let mut out = Vec::new();
    let mm = m.unit_mm;
    let pitch = w.pitch().to_degrees();
    out.push(format!(
        "ratchet: {} teeth, pitch {}°, {} mm deep; turns freely counter-clockwise (seen from +Z) past the pawl, locks clockwise",
        w.z,
        fmt(pitch),
        fmt((w.r - w.rr) * mm)
    ));
    let get = |key: &str| p.num(key).unwrap_or(0.0);
    let (c, n, o, piv) = (
        (get("cx"), get("cy")),
        (get("nx"), get("ny")),
        (get("ox"), get("oy")),
        (get("px"), get("py")),
    );
    // Line of action through the contact along the face normal: centre and pivot on opposite
    // sides means the load pulls the pawl into the teeth.
    let side = |q: (f64, f64)| geom2::p_cross(n, p_sub(q, c));
    let (so, sp) = (side(o), side(piv));
    if so * sp < 0.0 {
        out.push(format!(
            "tooth-face normal passes between the wheel centre and the pawl pivot ({} mm inside the pivot): load pulls the pawl into the teeth",
            fmt(sp.abs() * mm)
        ));
    } else {
        out.push(format!(
            "ERROR the tooth-face normal passes outside the pawl pivot ({} mm): under load the face pushes the pawl out of the teeth; raise rise= or undercut the face (face=)",
            fmt(sp.abs() * mm)
        ));
    }
    let engage = get("engage");
    let depth = w.r - w.rr;
    out.push(if engage < 0.5 * depth {
        format!(
            "the tip covers only {} of the {} mm face (it prints lifted, with no preload): it holds less",
            fmt(engage * mm),
            fmt(depth * mm)
        )
    } else {
        format!(
            "the tip covers {} of the {} mm face",
            fmt(engage * mm),
            fmt(depth * mm)
        )
    });
    // Tip shear across the tip where it leaves the gap; tooth shear across its root.
    let mat = crate::materials::find(p.str("mat").unwrap_or("petg"));
    if let Some(mat) = mat {
        let tau = 0.5 * mat.yield_mpa;
        let h = w.h * mm;
        let tip = get("tipw") * mm * h * tau;
        let tooth = (w.pitch() - w.root / w.rr) * w.rr * mm * h * tau;
        let rc = p_len(p_sub(c, o)) * mm;
        let f = tip.min(tooth);
        let (weak, other, other_f) = if tip <= tooth {
            ("pawl tip", "tooth root", tooth)
        } else {
            ("tooth root", "pawl tip", tip)
        };
        out.push(format!(
            "shear limit: about {} N at the face ({} N·m on the wheel) before the {weak} shears ({other} {} N; shear at 0.5 x yield, no bending, no safety factor)",
            fmt(f),
            fmt(f * rc / 1000.0),
            fmt(other_f)
        ));
    }
    if let Some((fwd, _)) = pushes(m, k) {
        out.push(format!(
            "ratcheting forward takes up to {} N·mm to lift the pawl (spring only, no friction)",
            fmt(fwd)
        ));
    }
    out
}

/// Checks over the solved run.
pub fn run_notes(m: &Mechanism, c: &Coupling, k: &ClickModel, run: &Run) -> Vec<String> {
    let mut out = Vec::new();
    let fol = &m.bodies[c.b_body].mesh;
    let drv = &m.bodies[k.driver].mesh;
    let (Some(p), Some(wi)) = (find_info(fol, "pawl"), find_info(drv, "ratchet")) else {
        return out;
    };
    let Ok(w) = ratchet::Wheel::from_info(&wi) else {
        return out;
    };
    // Backwards drive: the relative turn must never fall back by more than the slop.
    let s = click::inputs(m, k, run);
    let rc = p_len(p_sub(
        (p.num("cx").unwrap_or(0.0), p.num("cy").unwrap_or(0.0)),
        (p.num("ox").unwrap_or(0.0), p.num("oy").unwrap_or(0.0)),
    ))
    .max(1e-9);
    let slop = 1.5 * p.num("gap").unwrap_or(0.0) / rc + 1e-6;
    let mut top = f64::NEG_INFINITY;
    for (f, x) in run.frames.iter().zip(&s) {
        top = top.max(*x);
        if *x < top - slop {
            let at = m
                .drives
                .first()
                .map(|d| {
                    let j = &m.joints[d.joint];
                    format!(
                        " at {}={}{}",
                        j.name,
                        fmt(j.to_user(d.value(f.s))),
                        j.unit_label()
                    )
                })
                .unwrap_or_default();
            out.push(format!(
                "ERROR the wheel is driven backwards against the pawl{at}: it would jam (a ratchet only turns counter-clockwise past its pawl; use one_way(...) for the driving side)"
            ));
            break;
        }
    }
    // Resolution: pawls on the same wheel and carrier, by phase (reported once per group).
    let mut phases: Vec<f64> = Vec::new();
    let mut pawls = 0;
    let mut first: Option<&str> = None;
    for oc in &m.couplings {
        let crate::mechanism::CouplingModel::Click(ok) = &oc.model else {
            continue;
        };
        if ok.driver != k.driver || ok.carrier != k.carrier {
            continue;
        }
        if let Some(pi) = find_info(&m.bodies[oc.b_body].mesh, "pawl") {
            first.get_or_insert(oc.name.as_str());
            pawls += 1;
            let ph = pi.num("phase").unwrap_or(0.0);
            if !phases.iter().any(|q| (q - ph).abs() < 1e-3) {
                phases.push(ph);
            }
        }
    }
    if first == Some(c.name.as_str()) {
        let n = phases.len().max(1);
        out.push(format!(
            "resolution {}° = pitch / {} ({} pawl(s){})",
            fmt(w.pitch().to_degrees() / n as f64),
            n,
            pawls,
            if n < pawls {
                ", in step: they share the load"
            } else if n > 1 {
                ", staggered"
            } else {
                ""
            }
        ));
    }
    out
}
