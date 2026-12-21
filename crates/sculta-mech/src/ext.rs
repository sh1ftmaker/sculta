//! The `Sculta-Pipe` functions this crate adds, registered through `sculta_lang::ext`.

use crate::bevel::{self, BevelSpec, ScrewSpec, WormSpec};
use crate::cams;
use crate::decl::{self, CouplingDecl, CouplingKind, DriveDecl, FlexSpec, JointDecl, JointKind};
use crate::gears::{self, SpurSpec};
use crate::parts::{self, HingeSpec};
use crate::pulley::{self, PulleySpec};
use crate::rigid::v;
use crate::{materials, sweep};
use sculta_core::math::Vec3;
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal, Extension};
use std::sync::{Arc, OnceLock};

/// Every function name, for the registry and `sculta-mech spec`.
pub const NAMES: &[&str] = &[
    "spur",
    "ring_gear",
    "rack",
    "bevel_gear",
    "bevel_phase",
    "bevel_angle",
    "worm",
    "worm_wheel",
    "worm_cd",
    "worm_phase",
    "screw_rod",
    "screw_nut",
    "pulley",
    "link",
    "pin",
    "pip_hinge",
    "gear_cd",
    "gear_train",
    "gear_train_z",
    "mesh_phase",
    "tooth_phase",
    "belt_len",
    "revolute",
    "slider",
    "fixed",
    "flexure",
    "gear_pair",
    "cam",
    "cam_follower",
    "geneva_wheel",
    "geneva_driver",
    "geneva",
    "geneva_cd",
    "one_way",
    "belt",
    "rack_pair",
    "lead_screw",
    "couple",
    "drive",
    "mech_config",
    "swing_clear",
    "slide_clear",
    "blade_slide",
    "ball_joint",
    "universal",
    "cylindrical",
    "zigzag_spring",
    "spiral_spring",
    "dovetail_rail",
    "dovetail_carriage",
];

pub(crate) const PLACEMENT: &[&str] = &["at", "center", "rot", "rotate", "z0"];

/// A group of functions kept in its own module: `names` are added to the registry, `call` is tried
/// for any name not handled here (returning `None` when the name is not its own), and `spec` is
/// appended to `sculta-mech spec`.
pub struct Area {
    pub names: &'static [&'static str],
    pub spec: &'static str,
    pub call: fn(&mut Scene, &str, &ExtArgs) -> Option<Result<ExtVal, String>>,
}

/// The function groups that live outside this file.
pub const AREAS: &[&Area] = &[
    &crate::linkages::AREA,
    &crate::drives::AREA,
    &crate::hardware::AREA,
    &crate::printed::AREA,
    &crate::loads::AREA,
    &crate::friction::AREA,
];

/// This file's names plus every area's.
pub fn all_names() -> &'static [&'static str] {
    static ALL: OnceLock<Vec<&'static str>> = OnceLock::new();
    ALL.get_or_init(|| {
        let mut v: Vec<&'static str> = NAMES.to_vec();
        for a in AREAS {
            v.extend_from_slice(a.names);
        }
        v
    })
}

pub struct MechExtension;

/// Register the mechanism functions once per process.
pub fn register() {
    static EXT: OnceLock<Arc<MechExtension>> = OnceLock::new();
    let ext = EXT.get_or_init(|| Arc::new(MechExtension));
    sculta_lang::ext::register_extension(Arc::clone(ext) as Arc<dyn Extension>);
}

impl Extension for MechExtension {
    fn names(&self) -> &[&'static str] {
        all_names()
    }

    fn call(&self, scene: &mut Scene, name: &str, args: &ExtArgs) -> Result<ExtVal, String> {
        let mm = scene.unit.meters_per_unit() * 1000.0;
        // Lengths given in millimetres, in model units.
        let mmu = |x: f64| x / mm;
        match name {
            "spur" => {
                allow(
                    args,
                    &[
                        "z",
                        "teeth",
                        "m",
                        "module",
                        "h",
                        "pa",
                        "pressure_angle",
                        "backlash",
                        "bore",
                        "dflat",
                        "helix",
                        "herringbone",
                        "shift",
                    ],
                    true,
                )?;
                let z = count(args, 0, &["z", "teeth"], None)?;
                let m = num(args, 1, &["m", "module"], Some(1.0))?;
                let h = num(args, 2, &["h"], Some(5.0 * m))?;
                let spec = SpurSpec {
                    z,
                    m,
                    h,
                    pa_deg: num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                    backlash: num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * m))?,
                    bore: num(args, 3, &["bore"], Some(0.0))?,
                    dflat: opt_num(args, &["dflat"])?,
                    helix_deg: num(args, 99, &["helix"], Some(0.0))?,
                    herringbone: flag(args, &["herringbone"], false)?,
                };
                let shift = num(args, 99, &["shift"], Some(0.0))?;
                Ok(ExtVal::Mesh(Arc::new(gears::spur_shifted(
                    &spec, shift, args.op_id,
                )?)))
            }
            "bevel_gear" => {
                allow(
                    args,
                    &[
                        "z",
                        "teeth",
                        "mate",
                        "m",
                        "module",
                        "face",
                        "pa",
                        "pressure_angle",
                        "shaft",
                        "backlash",
                        "bore",
                        "dflat",
                        "back",
                        "phase",
                    ],
                    true,
                )?;
                let z = count(args, 0, &["z", "teeth"], None)?;
                let mate = count(args, 1, &["mate"], None)?;
                let m = num(args, 2, &["m", "module"], Some(1.0))?;
                let shaft = num(args, 99, &["shaft"], Some(90.0))?;
                let delta = bevel::pitch_angle(z as f64, mate as f64, shaft);
                let cone = 0.5 * m * z as f64 / delta.sin();
                let spec = BevelSpec {
                    z,
                    mate,
                    m,
                    face: num(args, 3, &["face"], Some((cone / 3.0).min(10.0 * m)))?,
                    pa_deg: num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                    shaft_deg: shaft,
                    backlash: num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * m))?,
                    bore: num(args, 4, &["bore"], Some(0.0))?,
                    dflat: opt_num(args, &["dflat"])?,
                    back: num(args, 99, &["back"], Some(1.5 * m))?,
                    phase_deg: num(args, 99, &["phase"], Some(0.0))?,
                };
                Ok(ExtVal::Mesh(Arc::new(bevel::bevel_gear(
                    &spec, args.op_id,
                )?)))
            }
            "bevel_phase" => {
                allow(args, &["za", "zb", "rot_a"], false)?;
                Ok(ExtVal::Num(bevel::bevel_phase(
                    num(args, 0, &["za"], None)?,
                    num(args, 1, &["zb"], None)?,
                    num(args, 2, &["rot_a"], Some(0.0))?,
                )))
            }
            "bevel_angle" => {
                allow(args, &["z", "mate", "shaft"], false)?;
                Ok(ExtVal::Num(
                    bevel::pitch_angle(
                        num(args, 0, &["z"], None)?,
                        num(args, 1, &["mate"], None)?,
                        num(args, 2, &["shaft"], Some(90.0))?,
                    )
                    .to_degrees(),
                ))
            }
            "worm" => {
                allow(
                    args,
                    &[
                        "m",
                        "module",
                        "starts",
                        "d",
                        "length",
                        "pa",
                        "pressure_angle",
                        "backlash",
                        "bore",
                        "hand",
                        "phase",
                    ],
                    true,
                )?;
                let m = num(args, 0, &["m", "module"], Some(1.0))?;
                let starts = count(args, 1, &["starts"], Some(1))?;
                let spec = WormSpec {
                    m,
                    starts,
                    d: num(args, 2, &["d"], Some(10.0 * m))?,
                    length: num(args, 3, &["length"], Some(4.0 * std::f64::consts::PI * m))?,
                    pa_deg: num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                    backlash: num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * m))?,
                    bore: num(args, 4, &["bore"], Some(0.0))?,
                    hand: string(args, 99, &["hand"])?.unwrap_or_else(|| "right".into()),
                    phase_deg: num(args, 99, &["phase"], Some(0.0))?,
                };
                Ok(ExtVal::Mesh(Arc::new(bevel::worm(&spec, args.op_id)?)))
            }
            "worm_wheel" => {
                allow(
                    args,
                    &[
                        "z",
                        "teeth",
                        "m",
                        "module",
                        "starts",
                        "worm_d",
                        "h",
                        "pa",
                        "pressure_angle",
                        "backlash",
                        "bore",
                        "hand",
                    ],
                    true,
                )?;
                let z = count(args, 0, &["z", "teeth"], None)?;
                let m = num(args, 1, &["m", "module"], Some(1.0))?;
                Ok(ExtVal::Mesh(Arc::new(bevel::worm_wheel(
                    z,
                    m,
                    count(args, 2, &["starts"], Some(1))?,
                    num(args, 3, &["worm_d"], Some(10.0 * m))?,
                    num(args, 4, &["h"], Some(5.0 * m))?,
                    num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                    num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * m))?,
                    num(args, 5, &["bore"], Some(0.0))?,
                    &string(args, 99, &["hand"])?.unwrap_or_else(|| "right".into()),
                    args.op_id,
                )?)))
            }
            "worm_cd" => {
                allow(args, &["z", "m", "module", "worm_d"], false)?;
                let m = num(args, 1, &["m", "module"], Some(1.0))?;
                Ok(ExtVal::Num(bevel::worm_cd(
                    num(args, 0, &["z"], None)?,
                    m,
                    num(args, 2, &["worm_d"], Some(10.0 * m))?,
                )))
            }
            "worm_phase" => {
                allow(args, &["starts", "hand"], false)?;
                let hand = string(args, 1, &["hand"])?.unwrap_or_else(|| "right".into());
                let h = if hand.to_ascii_lowercase().starts_with('l') {
                    -1.0
                } else {
                    1.0
                };
                Ok(ExtVal::Num(bevel::worm_phase(
                    count(args, 0, &["starts"], Some(1))?,
                    h,
                )))
            }
            "screw_rod" | "screw_nut" => {
                let nut = name == "screw_nut";
                let mut keys = vec!["d", "pitch", "length", "starts", "flank", "hand", "bore"];
                if nut {
                    keys.extend(["od", "gap", "along"]);
                }
                allow(args, &keys, true)?;
                let d = num(args, 0, &["d"], None)?;
                let pitch = num(args, 1, &["pitch"], Some((0.2 * d).max(mmu(1.5))))?;
                let length = num(args, 2, &["length"], None)?;
                let spec = ScrewSpec {
                    d,
                    pitch,
                    starts: count(args, 99, &["starts"], Some(1))?,
                    length,
                    flank_deg: num(args, 99, &["flank"], Some(30.0))?,
                    hand: string(args, 99, &["hand"])?.unwrap_or_else(|| "right".into()),
                    bore: if nut {
                        0.0
                    } else {
                        num(args, 99, &["bore"], Some(0.0))?
                    },
                };
                let mesh = if nut {
                    bevel::nut(
                        &spec,
                        num(args, 3, &["od"], Some(d + mmu(8.0)))?,
                        length,
                        num(args, 99, &["gap"], Some(mmu(0.25)))?,
                        num(args, 99, &["along"], Some(0.0))?,
                        args.op_id,
                    )?
                } else {
                    bevel::screw(&spec, args.op_id)?
                };
                Ok(ExtVal::Mesh(Arc::new(mesh)))
            }
            "ring_gear" => {
                allow(
                    args,
                    &[
                        "z",
                        "teeth",
                        "m",
                        "module",
                        "h",
                        "pa",
                        "pressure_angle",
                        "backlash",
                        "rim",
                        "shift",
                    ],
                    true,
                )?;
                let z = count(args, 0, &["z", "teeth"], None)?;
                let m = num(args, 1, &["m", "module"], Some(1.0))?;
                let h = num(args, 2, &["h"], Some(5.0 * m))?;
                let mesh = gears::ring_gear_shifted(
                    z,
                    m,
                    h,
                    num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                    num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * m))?,
                    num(args, 99, &["rim"], Some(2.5 * m))?,
                    num(args, 99, &["shift"], Some(0.0))?,
                    args.op_id,
                )?;
                Ok(ExtVal::Mesh(Arc::new(mesh)))
            }
            "rack" => {
                allow(
                    args,
                    &[
                        "n",
                        "teeth",
                        "m",
                        "module",
                        "h",
                        "pa",
                        "pressure_angle",
                        "backlash",
                        "back",
                    ],
                    true,
                )?;
                let n = count(args, 0, &["n", "teeth"], None)?;
                let m = num(args, 1, &["m", "module"], Some(1.0))?;
                let h = num(args, 2, &["h"], Some(5.0 * m))?;
                let mesh = gears::rack(
                    n,
                    m,
                    h,
                    num(args, 99, &["pa", "pressure_angle"], Some(20.0))?,
                    num(args, 99, &["backlash"], Some(mmu(0.1) + 0.04 * m))?,
                    num(args, 99, &["back"], Some(2.0 * m))?,
                    args.op_id,
                )?;
                Ok(ExtVal::Mesh(Arc::new(mesh)))
            }
            "pulley" => {
                allow(
                    args,
                    &[
                        "z", "teeth", "belt", "h", "bore", "dflat", "flange", "flange_t", "d",
                        "cord",
                    ],
                    true,
                )?;
                let belt = string(args, 99, &["belt"])?
                    .unwrap_or_else(|| "gt2".into())
                    .to_ascii_lowercase();
                let spec = PulleySpec {
                    z: if belt == "gt2" || pulley::belt_profile(&belt).is_some() {
                        count(args, 0, &["z", "teeth"], Some(20))?
                    } else {
                        0
                    },
                    d: num(args, 99, &["d"], Some(0.0))?,
                    cord: num(args, 99, &["cord"], Some(mmu(3.0)))?,
                    h: num(args, 99, &["h"], Some(mmu(7.0)))?,
                    bore: num(args, 99, &["bore"], Some(0.0))?,
                    dflat: opt_num(args, &["dflat"])?,
                    flange: num(args, 99, &["flange"], Some(mmu(1.0)))?,
                    flange_t: num(args, 99, &["flange_t"], Some(mmu(1.0)))?,
                    unit_mm: mm,
                    belt,
                };
                Ok(ExtVal::Mesh(Arc::new(pulley::pulley(&spec, args.op_id)?.0)))
            }
            "link" => {
                allow(args, &["l", "length", "w", "t", "hole", "holes"], true)?;
                let l = num(args, 0, &["l", "length"], None)?;
                let w = num(args, 1, &["w"], Some(mmu(8.0)))?;
                let t = num(args, 2, &["t"], Some(mmu(4.0)))?;
                let hole = num(args, 3, &["hole"], Some(mmu(3.2)))?;
                let holes = match args.get(99, &["holes"]) {
                    Some(val) => val
                        .as_nums()
                        .or_else(|| val.as_num().map(|x| vec![x]))
                        .ok_or("holes must be a list of x positions")?,
                    None => vec![0.0, l],
                };
                Ok(ExtVal::Mesh(Arc::new(parts::link(
                    l, w, t, hole, &holes, args.op_id,
                )?)))
            }
            "pin" => {
                allow(args, &["d", "l", "head", "head_h"], true)?;
                let d = num(args, 0, &["d"], Some(mmu(3.0)))?;
                let l = num(args, 1, &["l"], Some(mmu(10.0)))?;
                let mesh = parts::pin(
                    d,
                    l,
                    num(args, 99, &["head"], Some(2.0 * d))?,
                    num(args, 99, &["head_h"], Some(0.5 * d))?,
                    args.op_id,
                )?;
                Ok(ExtVal::Mesh(Arc::new(mesh)))
            }
            "pip_hinge" => {
                allow(args, &["l", "d", "knuckles", "gap", "w", "t", "side"], true)?;
                let d = num(args, 1, &["d"], Some(mmu(6.0)))?;
                let spec = HingeSpec {
                    l: num(args, 0, &["l"], Some(mmu(40.0)))?,
                    d,
                    knuckles: count(args, 99, &["knuckles"], Some(5))?,
                    gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
                    w: num(args, 99, &["w"], Some(2.5 * d))?,
                    t: num(args, 99, &["t"], Some(mmu(2.0).min(d)))?,
                };
                let side = count(args, 99, &["side"], Some(0))?;
                Ok(ExtVal::Mesh(Arc::new(parts::pip_hinge_leaf(
                    &spec, side, args.op_id,
                )?)))
            }
            "gear_cd" => {
                allow(
                    args,
                    &["z1", "z2", "m", "module", "internal", "shift", "pa"],
                    false,
                )?;
                let z1 = num(args, 0, &["z1"], None)?;
                let z2 = num(args, 1, &["z2"], None)?;
                let m = num(args, 2, &["m", "module"], Some(1.0))?;
                if let Some(x) = args.get(99, &["shift"]) {
                    let (x1, x2) = pair(x)
                        .map_err(|_| "shift must be a pair (x1, x2) in modules".to_string())?;
                    return Ok(ExtVal::Num(crate::drives::shift::working_cd(
                        z1,
                        z2,
                        m,
                        num(args, 99, &["pa"], Some(20.0))?,
                        x1,
                        x2,
                        flag(args, &["internal"], false)?,
                    )));
                }
                Ok(ExtVal::Num(gears::centre_distance(
                    z1,
                    z2,
                    m,
                    flag(args, &["internal"], false)?,
                )))
            }
            "gear_train" | "gear_train_z" => {
                let pick = name == "gear_train_z";
                let mut keys = vec!["ratio", "stages", "min", "max"];
                if pick {
                    keys.push("k");
                }
                allow(args, &keys, false)?;
                let ratio = num(args, 0, &["ratio"], None)?;
                let k = if pick {
                    Some(count(args, 1, &["k"], None)?)
                } else {
                    None
                };
                let stages = count(args, 99, &["stages"], Some(2))?;
                let min = count(args, 99, &["min"], Some(12))?;
                let max = count(args, 99, &["max"], Some(60))?;
                let (teeth, got) = gears::gear_train(ratio, stages, min, max)?;
                if let Some(k) = k {
                    return teeth.get(k).map(|z| ExtVal::Num(*z as f64)).ok_or_else(|| {
                        format!("k must be below {} for a {stages}-stage train", teeth.len())
                    });
                }
                let pairs: Vec<String> = teeth
                    .chunks(2)
                    .map(|p| format!("{}:{}", p[0], p[1]))
                    .collect();
                let err = (got / ratio - 1.0) * 100.0;
                let text = format!(
                    "gear train for {ratio}:1 -> {} = {:.4}:1{}",
                    pairs.join(" then "),
                    got,
                    if err.abs() < 1e-9 {
                        " (exact)".to_string()
                    } else {
                        format!(" ({err:+.3}%)")
                    }
                );
                decl::with(|d| d.notes.push(text.clone()));
                Ok(ExtVal::Str(text))
            }
            "mesh_phase" => {
                allow(args, &["za", "zb", "angle", "rot_a", "internal"], false)?;
                let za = num(args, 0, &["za"], None)?;
                let zb = num(args, 1, &["zb"], None)?;
                Ok(ExtVal::Num(gears::mesh_phase(
                    za,
                    zb,
                    num(args, 2, &["angle"], Some(0.0))?,
                    num(args, 3, &["rot_a"], Some(0.0))?,
                    flag(args, &["internal"], false)?,
                )))
            }
            "tooth_phase" => {
                allow(args, &["z", "angle"], false)?;
                Ok(ExtVal::Num(gears::tooth_phase(
                    num(args, 0, &["z"], None)?,
                    num(args, 1, &["angle"], Some(0.0))?,
                )))
            }
            "belt_len" => {
                allow(args, &["r1", "r2", "c", "crossed"], false)?;
                let (r1, r2, c) = (
                    num(args, 0, &["r1"], None)?,
                    num(args, 1, &["r2"], None)?,
                    num(args, 2, &["c"], None)?,
                );
                Ok(ExtVal::Num(if flag(args, &["crossed"], false)? {
                    pulley::crossed_belt_length(r1, r2, c)
                } else {
                    pulley::open_belt_length(r1, r2, c)
                }))
            }
            "revolute" | "slider" | "fixed" | "flexure" | "blade_slide" | "ball_joint"
            | "universal" | "cylindrical" => joint(scene, name, args),
            "zigzag_spring" | "spiral_spring" => spring(scene, name, args, mmu(1.0)),
            "dovetail_rail" | "dovetail_carriage" => {
                let carriage = name == "dovetail_carriage";
                let mut keys = vec!["length", "w", "neck", "h"];
                if carriage {
                    keys.extend(["gap", "wall"]);
                }
                allow(args, &keys, true)?;
                let w = num(args, 1, &["w"], Some(mmu(10.0)))?;
                let dt = parts::Dovetail {
                    w,
                    neck: num(args, 2, &["neck"], Some(0.6 * w))?,
                    h: num(args, 3, &["h"], Some(0.6 * w))?,
                    gap: num(args, 4, &["gap"], Some(mmu(0.3)))?,
                    wall: num(args, 5, &["wall"], Some(mmu(2.0)))?,
                };
                let length = num(args, 0, &["length"], None)?;
                let prof = if carriage {
                    dt.carriage_profile()?
                } else {
                    dt.rail_profile()?
                };
                Ok(ExtVal::Mesh(Arc::new(parts::extrude_along_x(
                    &prof, length, args.op_id,
                )?)))
            }
            "cam" => {
                allow(
                    args,
                    &[
                        "base_r", "lift", "rise", "fall", "law", "roller", "h", "bore", "dflat",
                    ],
                    true,
                )?;
                let spec = cams::CamSpec {
                    base_r: num(args, 0, &["base_r"], None)?,
                    lift: num(args, 1, &["lift"], None)?,
                    rise: args
                        .get(99, &["rise"])
                        .map(pair)
                        .transpose()?
                        .unwrap_or((0.0, 120.0)),
                    fall: args
                        .get(99, &["fall"])
                        .map(pair)
                        .transpose()?
                        .unwrap_or((180.0, 300.0)),
                    law: string(args, 99, &["law"])?.unwrap_or_else(|| "cycloidal".into()),
                    roller: num(args, 99, &["roller"], Some(0.0))?,
                    h: num(args, 99, &["h"], Some(mmu(6.0)))?,
                    bore: num(args, 99, &["bore"], Some(0.0))?,
                    dflat: opt_num(args, &["dflat"])?,
                };
                Ok(ExtVal::Mesh(Arc::new(cams::cam(&spec, args.op_id)?)))
            }
            "geneva_wheel" | "geneva_driver" | "geneva_cd" => {
                let wheel = name == "geneva_wheel";
                let mut keys = vec!["n", "slots", "c", "pin_r", "gap"];
                if name != "geneva_cd" {
                    keys.extend(["h", "bore"]);
                }
                if name == "geneva_driver" {
                    keys.push("plate");
                }
                allow(args, &keys, name != "geneva_cd")?;
                let n = count(args, 0, &["n", "slots"], None)?;
                if name == "geneva_cd" {
                    // Centre distance for a crank radius `c` (here: the pin's radius on the driver).
                    let a = num(args, 1, &["c"], None)?;
                    return Ok(ExtVal::Num(a / (std::f64::consts::PI / n as f64).sin()));
                }
                let g = cams::Geneva {
                    n,
                    c: num(args, 1, &["c"], None)?,
                    pin_r: num(args, 2, &["pin_r"], Some(mmu(2.5)))?,
                    gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
                };
                let h = num(args, 99, &["h"], Some(mmu(5.0)))?;
                let bore = num(args, 99, &["bore"], Some(0.0))?;
                let mesh = if wheel {
                    g.wheel(h, bore, args.op_id)?
                } else {
                    g.driver(
                        h,
                        num(args, 99, &["plate"], Some(mmu(3.0)))?,
                        bore,
                        args.op_id,
                    )?
                };
                Ok(ExtVal::Mesh(Arc::new(mesh)))
            }
            "gear_pair" | "belt" | "rack_pair" | "lead_screw" | "couple" | "cam_follower"
            | "geneva" | "one_way" => coupling(scene, name, args),
            "drive" => {
                allow(args, &["joint", "range", "cycles", "at"], false)?;
                let joint = ref_name(scene, args, 0, &["joint"], false)?
                    .ok_or("drive needs a joint or part")?;
                let range = args.get(1, &["range"]).map(pair).transpose()?;
                let cycles = args
                    .get(99, &["cycles"])
                    .map(|_| count(args, 99, &["cycles"], None))
                    .transpose()?;
                if cycles == Some(0) {
                    return Err("cycles must be at least 1".into());
                }
                let push = args.get(99, &["at"]).map(vec3).transpose()?;
                decl::with(|d| {
                    d.drives.push(DriveDecl {
                        joint: joint.clone(),
                        range,
                        cycles,
                        line: args.line,
                    });
                    if let Some(p) = push {
                        d.friction.drive_points.push((joint.clone(), p));
                    }
                });
                Ok(ExtVal::Str(joint))
            }
            "mech_config" => {
                allow(args, &["clearance", "samples", "frames", "seconds"], false)?;
                let clearance = opt_num(args, &["clearance"])?;
                let samples = args
                    .get(99, &["samples"])
                    .map(|_| count(args, 99, &["samples"], None))
                    .transpose()?;
                let frames = args
                    .get(99, &["frames"])
                    .map(|_| count(args, 99, &["frames"], None))
                    .transpose()?;
                let seconds = opt_num(args, &["seconds"])?;
                decl::with(|d| {
                    let s = &mut d.settings;
                    s.clearance = clearance.or(s.clearance);
                    s.samples = samples.or(s.samples);
                    s.frames = frames.or(s.frames);
                    s.seconds = seconds.or(s.seconds);
                });
                Ok(ExtVal::Bool(true))
            }
            "swing_clear" | "slide_clear" => {
                let swing = name == "swing_clear";
                if swing {
                    allow(
                        args,
                        &["a", "b", "origin", "axis", "deg", "tol", "steps"],
                        false,
                    )?;
                } else {
                    allow(args, &["a", "b", "dir", "dist", "tol", "steps"], false)?;
                }
                let a = args
                    .get(0, &["a"])
                    .and_then(ExtVal::as_mesh)
                    .ok_or("first argument must be a part")?;
                let b = args
                    .get(1, &["b"])
                    .and_then(ExtVal::as_mesh)
                    .ok_or("second argument must be a part")?;
                let an = args.name_of(0, &["a"]).unwrap_or("a").to_string();
                let bn = args.name_of(1, &["b"]).unwrap_or("b").to_string();
                let tol = num(args, 99, &["tol"], Some(0.0))?;
                let steps = args
                    .get(99, &["steps"])
                    .map(|_| count(args, 99, &["steps"], None))
                    .transpose()?;
                let (motion, span, unit) = if swing {
                    let origin = vec3(args.get(99, &["origin"]).ok_or("missing origin=(x,y,z)")?)?;
                    let axis = axis_of(args.get(99, &["axis"]).ok_or("missing axis=")?)?;
                    let deg = num(args, 99, &["deg"], None)?;
                    (sweep::Motion::Swing { origin, axis }, deg, "deg")
                } else {
                    let dir = axis_of(args.get(99, &["dir"]).ok_or("missing dir=")?)?;
                    let dist = num(args, 99, &["dist"], None)?;
                    (sweep::Motion::Slide { dir }, dist, "")
                };
                let rep = sweep::sweep_clear(a, b, &motion, span, tol, steps);
                scene.push_note(rep.summary(name, &an, &bn, unit));
                Ok(ExtVal::Num(rep.min_distance))
            }
            other => AREAS
                .iter()
                .find_map(|a| (a.call)(scene, other, args))
                .unwrap_or_else(|| Err(format!("unknown mechanism function '{other}'"))),
        }
    }
}

pub(crate) fn allow(args: &ExtArgs, keys: &[&str], placement: bool) -> Result<(), String> {
    for k in args.kw.keys() {
        if !keys.contains(&k.as_str()) && !(placement && PLACEMENT.contains(&k.as_str())) {
            let mut valid: Vec<&str> = keys.to_vec();
            if placement {
                valid.extend(PLACEMENT);
            }
            return Err(format!(
                "unknown keyword argument '{k}' (valid: {})",
                valid.join(", ")
            ));
        }
    }
    Ok(())
}

pub(crate) fn num(args: &ExtArgs, idx: usize, keys: &[&str], def: Option<f64>) -> Result<f64, String> {
    match args.get(idx, keys) {
        Some(v) => v
            .as_num()
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("'{}' must be a number", keys[0])),
        None => def.ok_or_else(|| format!("missing argument '{}'", keys[0])),
    }
}

pub(crate) fn opt_num(args: &ExtArgs, keys: &[&str]) -> Result<Option<f64>, String> {
    args.get(usize::MAX, keys)
        .map(|v| {
            v.as_num()
                .filter(|x| x.is_finite())
                .ok_or_else(|| format!("'{}' must be a number", keys[0]))
        })
        .transpose()
}

pub(crate) fn count(args: &ExtArgs, idx: usize, keys: &[&str], def: Option<usize>) -> Result<usize, String> {
    match args.get(idx, keys) {
        Some(v) => {
            let x = v
                .as_num()
                .ok_or_else(|| format!("'{}' must be a whole number", keys[0]))?;
            if x.fract() != 0.0 || !(0.0..=1e6).contains(&x) {
                return Err(format!(
                    "'{}' must be a whole number >= 0 (got {x})",
                    keys[0]
                ));
            }
            Ok(x as usize)
        }
        None => def.ok_or_else(|| format!("missing argument '{}'", keys[0])),
    }
}

pub(crate) fn flag(args: &ExtArgs, keys: &[&str], def: bool) -> Result<bool, String> {
    match args.get(usize::MAX, keys) {
        Some(v) => v
            .as_bool()
            .ok_or_else(|| format!("'{}' must be true or false", keys[0])),
        None => Ok(def),
    }
}

pub(crate) fn string(args: &ExtArgs, idx: usize, keys: &[&str]) -> Result<Option<String>, String> {
    args.get(idx, keys)
        .map(|v| {
            v.as_str()
                .map(str::to_string)
                .ok_or_else(|| format!("'{}' must be a string", keys[0]))
        })
        .transpose()
}

pub(crate) fn vec3(val: &ExtVal) -> Result<Vec3, String> {
    match val.as_nums().as_deref() {
        Some([x, y, z]) => Ok(v(*x, *y, *z)),
        _ => Err("expected (x, y, z)".into()),
    }
}

pub(crate) fn pair(val: &ExtVal) -> Result<(f64, f64), String> {
    match val.as_nums().as_deref() {
        Some([a, b]) => Ok((*a, *b)),
        _ => Err("expected a pair (a, b)".into()),
    }
}

pub(crate) fn axis_of(val: &ExtVal) -> Result<Vec3, String> {
    let a = match val {
        ExtVal::Str(s) => match s.as_str() {
            "x" => v(1.0, 0.0, 0.0),
            "y" => v(0.0, 1.0, 0.0),
            "z" => v(0.0, 0.0, 1.0),
            other => {
                return Err(format!(
                    "axis must be x, y, z or (dx, dy, dz) (got '{other}')"
                ))
            }
        },
        other => vec3(other)?,
    };
    if a.len() < 1e-12 {
        return Err("axis must not be zero".into());
    }
    Ok(a.normalized())
}

/// A part (or joint) named by a bare part name or a string. `None` is the ground.
pub(crate) fn ref_name(
    scene: &Scene,
    args: &ExtArgs,
    idx: usize,
    keys: &[&str],
    must_be_part: bool,
) -> Result<Option<String>, String> {
    let Some(val) = args.get(idx, keys) else {
        return Ok(None);
    };
    let name = match val {
        ExtVal::Str(s) => s.clone(),
        ExtVal::Mesh(_) => match args.name_of(idx, keys) {
            Some(n) => n.to_string(),
            None => {
                return Err(format!(
                    "'{}' must name a part (write its name, not an expression)",
                    keys[0]
                ))
            }
        },
        _ => return Err(format!("'{}' must be a part name", keys[0])),
    };
    if matches!(name.as_str(), "ground" | "world") {
        return Ok(None);
    }
    if must_be_part && scene.get_part(&name).is_err() {
        return Err(if name.starts_with('_') {
            format!(
                "'{name}' is a local helper; joints need named scene parts (drop the leading _)"
            )
        } else {
            format!("'{name}' is not a part in the scene")
        });
    }
    Ok(Some(name))
}

pub(crate) fn joint(scene: &mut Scene, kind: &str, args: &ExtArgs) -> Result<ExtVal, String> {
    let base: &[&str] = &["child", "parent", "at", "axis", "range", "name", "mu", "pin"];
    let flex: &[&str] = &[
        "child", "parent", "at", "axis", "range", "name", "l", "t", "w", "dir", "material",
        "slices",
    ];
    let blade: &[&str] = &[
        "child", "parent", "at", "axis", "range", "name", "l", "t", "w", "dir", "material",
        "slices", "n", "spacing",
    ];
    let uni: &[&str] = &[
        "child", "parent", "at", "axis", "axis2", "range", "name", "mu", "pin",
    ];
    allow(
        args,
        match kind {
            "flexure" => flex,
            "blade_slide" => blade,
            "universal" => uni,
            _ => base,
        },
        false,
    )?;
    let child = ref_name(scene, args, 0, &["child"], true)?
        .ok_or("the moving part cannot be the ground")?;
    let parent = ref_name(scene, args, 1, &["parent"], true)?;
    if parent.as_deref() == Some(child.as_str()) {
        return Err("a part cannot be jointed to itself".into());
    }
    let at = args
        .get(99, &["at"])
        .map(vec3)
        .transpose()?
        .unwrap_or(Vec3::ZERO);
    let default_axis = if kind == "slider" || kind == "blade_slide" {
        "x"
    } else {
        "z"
    };
    let axis = axis_of(
        args.get(99, &["axis"])
            .unwrap_or(&ExtVal::Str(default_axis.into())),
    )?;
    let range = args.get(99, &["range"]).map(pair).transpose()?;
    if let Some((lo, hi)) = range {
        if lo > hi {
            return Err(format!("range low {lo} is above high {hi}"));
        }
    }
    let jk = match kind {
        "revolute" => JointKind::Revolute,
        "slider" => JointKind::Slider,
        "fixed" => JointKind::Fixed,
        "ball_joint" => JointKind::Ball,
        "cylindrical" => JointKind::Cylindrical,
        "universal" => JointKind::Universal {
            axis2: args
                .get(99, &["axis2"])
                .map(axis_of)
                .transpose()?
                .ok_or("universal needs axis2= (the child's cross pin, square to axis)")?,
        },
        "blade_slide" => {
            let l = num(args, 99, &["l"], None)?;
            let t = num(args, 99, &["t"], None)?;
            let w = num(args, 99, &["w"], None)?;
            if !(l > 0.0 && t > 0.0 && w > 0.0) {
                return Err("blade_slide needs l, t, w > 0".into());
            }
            let material = material_arg(args)?;
            JointKind::BladeSlide(decl::BladeSpec {
                l,
                t,
                w,
                n: count(args, 99, &["n"], Some(2))?.clamp(1, 8),
                spacing: opt_num(args, &["spacing"])?,
                dir: args.get(99, &["dir"]).map(vec3).transpose()?,
                material,
                slices: count(args, 99, &["slices"], Some(8))?.clamp(2, 32),
            })
        }
        _ => {
            let l = num(args, 99, &["l"], None)?;
            let t = num(args, 99, &["t"], None)?;
            let w = num(args, 99, &["w"], None)?;
            if !(l > 0.0 && t > 0.0 && w > 0.0) {
                return Err("flexure needs l, t, w > 0".into());
            }
            let material = material_arg(args)?;
            JointKind::Flexure(FlexSpec {
                l,
                t,
                w,
                dir: args.get(99, &["dir"]).map(vec3).transpose()?,
                material,
                slices: count(args, 99, &["slices"], Some(8))?.clamp(2, 32),
            })
        }
    };
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| child.clone());
    decl::with(|d| {
        if d.joints.iter().any(|j| j.name == name) {
            return Err(format!(
                "a joint named '{name}' already exists (give this one name=\"...\")"
            ));
        }
        d.joints.push(JointDecl {
            name: name.clone(),
            kind: jk,
            child,
            parent,
            at,
            axis,
            range,
            line: args.line,
        });
        Ok(())
    })?;
    crate::friction::record_override(
        "joint",
        &name,
        opt_num(args, &["mu"])?,
        opt_num(args, &["pin"])?,
    )?;
    Ok(ExtVal::Str(name))
}

pub(crate) fn material_arg(args: &ExtArgs) -> Result<String, String> {
    let material = string(args, 99, &["material"])?.unwrap_or_else(|| "petg".into());
    if materials::find(&material).is_none() {
        return Err(format!(
            "unknown material '{material}' (known: {})",
            materials::ids()
        ));
    }
    Ok(material)
}

/// `zigzag_spring(a, b, at_a=, at_b=, ...)` / `spiral_spring(hub, rim, at=, axis=, ...)`.
pub(crate) fn spring(scene: &mut Scene, kind: &str, args: &ExtArgs, mmu: f64) -> Result<ExtVal, String> {
    let zig = kind == "zigzag_spring";
    let mut keys = vec!["a", "b", "t", "h", "material", "name"];
    if zig {
        keys.extend(["at_a", "at_b", "coils", "width", "normal"]);
    } else {
        keys.extend(["at", "axis", "r_in", "r_out", "turns", "start"]);
    }
    allow(args, &keys, false)?;
    let a = ref_name(scene, args, 0, &["a"], true)?;
    let b = ref_name(scene, args, 1, &["b"], true)?;
    if a.is_none() && b.is_none() {
        return Err("a spring needs at least one part (the other may be the ground)".into());
    }
    let need = |k: &str| -> Result<Vec3, String> {
        args.get(99, &[k])
            .map(vec3)
            .transpose()?
            .ok_or_else(|| format!("{kind} needs {k}=(x, y, z)"))
    };
    let shape = if zig {
        decl::SpringShape::Zigzag {
            at_a: need("at_a")?,
            at_b: need("at_b")?,
            coils: count(args, 99, &["coils"], Some(6))?,
            width: num(args, 99, &["width"], Some(8.0 * mmu))?,
            normal: args.get(99, &["normal"]).map(axis_of).transpose()?,
        }
    } else {
        decl::SpringShape::Spiral {
            at: args
                .get(99, &["at"])
                .map(vec3)
                .transpose()?
                .unwrap_or(Vec3::ZERO),
            axis: axis_of(args.get(99, &["axis"]).unwrap_or(&ExtVal::Str("z".into())))?,
            r_in: num(args, 99, &["r_in"], None)?,
            r_out: num(args, 99, &["r_out"], None)?,
            turns: num(args, 99, &["turns"], Some(3.0))?,
            start_deg: num(args, 99, &["start"], Some(0.0))?,
        }
    };
    let t = num(args, 99, &["t"], Some(0.8 * mmu))?;
    let h = num(args, 99, &["h"], Some(4.0 * mmu))?;
    if !(t > 0.0 && h > 0.0) {
        return Err("spring t and h must be > 0".into());
    }
    let material = material_arg(args)?;
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| {
        format!(
            "{}_{}",
            if zig { "spring" } else { "spiral" },
            b.clone().or_else(|| a.clone()).unwrap_or_default()
        )
    });
    decl::with(|d| {
        if d.springs.iter().any(|s| s.name == name) {
            return Err(format!(
                "a spring named '{name}' already exists (give this one name=\"...\")"
            ));
        }
        d.springs.push(decl::SpringDecl {
            name: name.clone(),
            a,
            b,
            shape,
            t,
            h,
            material,
            line: args.line,
        });
        Ok(())
    })?;
    Ok(ExtVal::Str(name))
}

pub(crate) fn coupling(scene: &mut Scene, kind: &str, args: &ExtArgs) -> Result<ExtVal, String> {
    let (ka, kb): (&[&str], &[&str]) = match kind {
        "rack_pair" => (&["pinion", "a"], &["rack", "b"]),
        "lead_screw" => (&["screw", "a"], &["nut", "b"]),
        "cam_follower" => (&["cam", "a"], &["follower", "b"]),
        "geneva" => (&["driver", "a"], &["wheel", "b"]),
        _ => (&["a"], &["b"]),
    };
    let extra: &[&str] = match kind {
        "gear_pair" => &["z", "name", "torque", "material", "mu"],
        "belt" => &["r", "crossed", "thickness", "show", "name"],
        "rack_pair" => &["r", "name", "mu"],
        "lead_screw" => &["lead", "name", "mu"],
        "cam_follower" => &["roller", "flat", "dir", "name", "mu"],
        "geneva" => &["name"],
        "one_way" => &["ratio", "name"],
        _ => &["ratio", "offset", "name"],
    };
    let mut keys: Vec<&str> = ka.iter().chain(kb).copied().collect();
    keys.extend(extra);
    allow(args, &keys, false)?;
    let a = ref_name(scene, args, 0, ka, false)?.ok_or("first member cannot be the ground")?;
    let b = ref_name(scene, args, 1, kb, false)?.ok_or("second member cannot be the ground")?;
    let ck = match kind {
        "gear_pair" => CouplingKind::Gear {
            z: args.get(99, &["z"]).map(pair).transpose()?,
        },
        "belt" => CouplingKind::Belt {
            r: args.get(99, &["r"]).map(pair).transpose()?,
            crossed: flag(args, &["crossed"], false)?,
            thickness: opt_num(args, &["thickness"])?,
            show: flag(args, &["show"], true)?,
        },
        "rack_pair" => CouplingKind::Rack {
            r: opt_num(args, &["r"])?,
        },
        "lead_screw" => CouplingKind::Screw {
            lead: opt_num(args, &["lead"])?,
        },
        "cam_follower" => CouplingKind::Cam {
            roller: num(args, 99, &["roller"], Some(0.0))?,
            flat: flag(args, &["flat"], false)?,
            dir: args.get(99, &["dir"]).map(vec3).transpose()?,
        },
        "geneva" => CouplingKind::Geneva,
        "one_way" => CouplingKind::OneWay {
            ratio: num(args, 99, &["ratio"], Some(1.0))?,
        },
        _ => CouplingKind::Linear {
            ratio: num(args, 99, &["ratio"], None)?,
            offset: num(args, 99, &["offset"], Some(0.0))?,
        },
    };
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{a}~{b}"));
    if kind == "gear_pair" {
        let torque = opt_num(args, &["torque"])?;
        let material = args
            .get(99, &["material"])
            .map(|_| material_arg(args))
            .transpose()?;
        if torque.is_some() || material.is_some() {
            decl::with(|d| {
                d.settings.gear_loads.push(decl::GearLoad {
                    pair: name.clone(),
                    torque,
                    material,
                })
            });
        }
    }
    decl::with(|d| {
        d.couplings.push(CouplingDecl {
            name: name.clone(),
            kind: ck,
            a,
            b,
            line: args.line,
        })
    });
    if matches!(kind, "gear_pair" | "rack_pair" | "lead_screw" | "cam_follower") {
        crate::friction::record_override("coupling", &name, opt_num(args, &["mu"])?, None)?;
    }
    Ok(ExtVal::Str(name))
}
