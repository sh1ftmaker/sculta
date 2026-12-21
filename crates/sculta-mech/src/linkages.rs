//! Linkages and slider-crank mechanisms: linkage builders and presets, Grashof and transmission-angle checks, coupler curves.

mod build;
mod export;
mod planar;
mod report;

pub use export::trace_file;
pub use report::{analyse, FourBar, LinkageReport, Straight, Stroke, TraceReport};

use crate::decl::{self, TraceDecl};
use crate::ext::{allow, flag, num, opt_num, pair, ref_name, string, vec3, Area};
use build::{DriveOpt, Options, Place, Print};
use sculta_core::math::Vec3;
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &["fourbar", "linkage", "trace", "linkage_config"];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = r#"LINKAGES (build printable links on stacked layers, their pivots, the drive and the output trace;
          return the name prefix: parts are <name>_crank, <name>_coupler, ..., <name>_base, joints <name>_<pivot>)
  fourbar(ground, crank, coupler, rocker, point=(u,v), angle=90, branch=1, name="fourbar", ...)
                                          ground pivots A=(0,0), D=(ground,0); crank AB at angle°; C on the
                                          branch side (1 left, -1 right) of B->D; point = coupler point, u along
                                          B->C, v to its left (traced as <name>_path, with a pen hole)
  linkage(kind, scale=, ratio=2, name=kind, ...)   kind: "chebyshev" | "hoeken" | "watt" | "peaucellier" |
                                          "jansen" | "klann" | "pantograph"; scale = input link length (jansen
                                          crank 15mm, klann 12mm, hoeken 15mm, chebyshev 50mm, watt 40mm,
                                          peaucellier 16mm, pantograph arm 80mm); ratio = pantograph enlargement
      shared keywords: w=8mm t=4mm gap=0.3mm (link width, thickness, layer gap), hole=3.2mm (M3 clearance),
      tap=2.9mm (M3 self-tap hole in the lowest part of each pivot), pen=hole (hole at the output point, 0 none),
      base=true (a ground plate under the fixed pivots; false: pivots on the world), drive=true|false|(lo,hi)
      (default: a full turn, or the span with transmission angles >= 40°), trace=true, at=(x,y,z), rot=(rx,ry,rz)
      links print flat, no supports; check notes the M3 screw lengths
  trace(part, point=(x,y,z), name=part_path)   record the path of a point on a part over the run: check
                                          reports its extents, length and straightest stretch;
                                          export -o path.svg | path.csv writes it
  linkage_config(warn=40, error=20)       transmission-angle limits (degrees) for the four-bar checks
  check also reports, for every loop of four parallel revolutes: Grashof class (crank-rocker, double-crank,
  double-rocker, triple-rocker, change point), transmission angle range (note below warn, ERROR below error),
  dead centres and toggles, the output's time ratio; and for sliders under a one-turn drive, the stroke and
  quick-return time ratio
CLI (linkages)
  sculta-mech export model.sculta -o path.svg [--samples 360]   traced paths, 1 unit = 1 mm (viewBox in mm)
  sculta-mech export model.sculta -o path.csv [--samples 360]   trace, step, drive, x, y, z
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
    Some(match name {
        "fourbar" | "linkage" => builder(scene, name, args),
        "trace" => trace(scene, args),
        _ => config(args),
    })
}

const SHARED: &[&str] = &[
    "name", "w", "t", "gap", "hole", "tap", "pen", "base", "drive", "trace", "at", "rot",
];

fn builder(scene: &mut Scene, fname: &str, args: &ExtArgs) -> Result<ExtVal, String> {
    let per_mm = 1.0 / (scene.unit.meters_per_unit() * 1000.0);
    let mmu = |x: f64| x * per_mm;
    let mut keys: Vec<&str> = SHARED.to_vec();
    let prog = if fname == "fourbar" {
        keys.extend([
            "ground", "crank", "coupler", "rocker", "point", "angle", "branch",
        ]);
        allow(args, &keys, false)?;
        let point = args.get(99, &["point"]).map(pair).transpose()?;
        let branch = num(args, 99, &["branch"], Some(1.0))?;
        if branch != 1.0 && branch != -1.0 {
            return Err(format!("branch must be 1 or -1 (got {branch})"));
        }
        planar::fourbar(
            num(args, 0, &["ground"], None)?,
            num(args, 1, &["crank"], None)?,
            num(args, 2, &["coupler"], None)?,
            num(args, 3, &["rocker"], None)?,
            num(args, 99, &["angle"], Some(90.0))?,
            branch,
            point,
        )?
    } else {
        keys.extend(["kind", "scale", "ratio"]);
        allow(args, &keys, false)?;
        let kind = string(args, 0, &["kind"])?
            .ok_or_else(|| format!("linkage needs a kind: {}", planar::KINDS.join(", ")))?
            .to_ascii_lowercase();
        let default_mm = match kind.as_str() {
            "jansen" | "hoeken" => 15.0,
            "klann" => 12.0,
            "chebyshev" => 50.0,
            "watt" => 40.0,
            "peaucellier" => 16.0,
            "pantograph" => 80.0,
            _ => 1.0,
        };
        planar::preset(
            &kind,
            num(args, 1, &["scale"], Some(mmu(default_mm)))?,
            num(args, 99, &["ratio"], Some(2.0))?,
        )?
    };
    let prefix = match string(args, 99, &["name"])? {
        Some(n) => n,
        None if fname == "fourbar" => "fourbar".into(),
        None => prog.kind.to_string(),
    };
    let valid = prefix
        .chars()
        .next()
        .is_some_and(|c| c.is_ascii_alphabetic())
        && prefix.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    if !valid {
        return Err(format!(
            "name '{prefix}' must start with a letter and use letters, digits and _ (it prefixes the part names)"
        ));
    }
    let hole = num(args, 99, &["hole"], Some(mmu(3.2)))?;
    let pr = Print {
        w: num(args, 99, &["w"], Some(mmu(8.0)))?,
        t: num(args, 99, &["t"], Some(mmu(4.0)))?,
        gap: num(args, 99, &["gap"], Some(mmu(0.3)))?,
        hole,
        tap: num(args, 99, &["tap"], Some(mmu(2.9)))?,
        head: mmu(5.5),
        pen: num(args, 99, &["pen"], Some(hole))?,
        per_mm,
    };
    let drive = match args.get(99, &["drive"]) {
        None => DriveOpt::Auto,
        Some(ExtVal::List(_)) => {
            let (lo, hi) = pair(args.get(99, &["drive"]).ok_or("drive")?)?;
            if lo >= hi {
                return Err(format!("drive=(lo, hi) needs lo < hi (got {lo}, {hi})"));
            }
            DriveOpt::Range(lo, hi)
        }
        Some(_) => {
            if flag(args, &["drive"], true)? {
                DriveOpt::Auto
            } else {
                DriveOpt::Off
            }
        }
    };
    let rot = match args.get(99, &["rot"]) {
        None => [0.0; 3],
        Some(ExtVal::Num(z)) => [0.0, 0.0, *z],
        Some(val) => {
            let r = vec3(val)?;
            [r.x, r.y, r.z]
        }
    };
    let at = args.get(99, &["at"]).map(vec3).transpose()?.unwrap_or(Vec3::ZERO);
    let opt = Options {
        prefix: prefix.clone(),
        base: flag(args, &["base"], true)?,
        drive,
        trace: flag(args, &["trace"], true)?,
        place: Place { rot, at },
        line: args.line,
    };
    let built = build::build(&prog, &pr, &opt, || scene.next_op())?;
    for (pname, _) in &built.parts {
        if scene.get_part(pname).is_ok() {
            return Err(format!(
                "a part named '{pname}' already exists: give this {} another name=",
                prog.kind
            ));
        }
    }
    decl::with(|d| {
        for j in &built.joints {
            if d.joints.iter().any(|x| x.name == j.name) {
                return Err(format!(
                    "a joint named '{}' already exists: give this {} another name=",
                    j.name, prog.kind
                ));
            }
        }
        if !built.drives.is_empty() && !d.drives.is_empty() {
            return Err(
                "a drive is already declared: build this linkage with drive=false and drive one joint yourself"
                    .into(),
            );
        }
        Ok(())
    })?;
    for (pname, mesh) in built.parts {
        scene
            .set_part(pname.clone(), mesh)
            .map_err(|e| format!("{pname}: {e}"))?;
    }
    decl::with(|d| {
        d.joints.extend(built.joints);
        d.drives.extend(built.drives);
        d.traces.extend(built.traces);
        d.notes.extend(built.notes);
    });
    Ok(ExtVal::Str(prefix))
}

fn trace(scene: &mut Scene, args: &ExtArgs) -> Result<ExtVal, String> {
    allow(args, &["part", "point", "name"], false)?;
    let part = ref_name(scene, args, 0, &["part"], true)?
        .ok_or("trace needs a moving part (not the ground)")?;
    let point = args
        .get(1, &["point"])
        .map(vec3)
        .transpose()?
        .ok_or("trace needs point=(x, y, z): where on the part, in the modelled pose")?;
    let name = string(args, 99, &["name"])?.unwrap_or_else(|| format!("{part}_path"));
    decl::with(|d| {
        if d.traces.iter().any(|t| t.name == name) {
            return Err(format!(
                "a trace named '{name}' already exists (give this one name=\"...\")"
            ));
        }
        d.traces.push(TraceDecl {
            name: name.clone(),
            part,
            point,
            line: args.line,
        });
        Ok(())
    })?;
    Ok(ExtVal::Str(name))
}

fn config(args: &ExtArgs) -> Result<ExtVal, String> {
    allow(args, &["warn", "error"], false)?;
    let warn = opt_num(args, &["warn"])?;
    let error = opt_num(args, &["error"])?;
    decl::with(|d| {
        let (w0, e0) = d.settings.transmission.unwrap_or((40.0, 20.0));
        let (w, e) = (warn.unwrap_or(w0), error.unwrap_or(e0));
        if !(0.0..=90.0).contains(&e) || !(0.0..=90.0).contains(&w) || e > w {
            return Err(format!(
                "need 0 <= error <= warn <= 90 degrees (got warn={w}, error={e})"
            ));
        }
        d.settings.transmission = Some((w, e));
        Ok(())
    })?;
    Ok(ExtVal::Bool(true))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spec_lists_every_name() {
        for n in NAMES {
            assert!(SPEC.contains(&format!("{n}(")), "{n}");
        }
    }
}
