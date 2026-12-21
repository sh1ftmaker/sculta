//! `sculta-mech`: check, animate and export Sculta mechanisms.

use sculta_mech::session::{load, Session};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const USAGE: &str = "usage:
  sculta-mech check <script.sculta> [--samples N] [--json]
  sculta-mech export <script.sculta> -o <out.glb|out.png|out.3mf|out.stl|out.obj> [--frames N] [--seconds S] [--poses K] [--view iso] [--size PX] [--static]
  sculta-mech export <script.sculta> -o <out.png> --frames N [--seconds S] [--view iso] [--size PX]   looping animated PNG
  sculta-mech export <script.sculta> -o <path.svg|path.csv> [--samples N]   paths of trace(...) points
  sculta-mech spec";

struct Opts {
    cmd: String,
    input: Option<PathBuf>,
    out: Option<PathBuf>,
    samples: Option<usize>,
    frames: Option<usize>,
    seconds: Option<f64>,
    poses: usize,
    view: String,
    size: usize,
    json: bool,
    stat: bool,
}

fn parse(args: &[String]) -> Result<Opts, String> {
    let mut o = Opts {
        cmd: args.first().cloned().unwrap_or_default(),
        input: None,
        out: None,
        samples: None,
        frames: None,
        seconds: None,
        poses: 6,
        view: "iso".into(),
        size: 360,
        json: false,
        stat: false,
    };
    let mut it = args.iter().skip(1);
    while let Some(a) = it.next() {
        let mut val = |name: &str| {
            it.next()
                .cloned()
                .ok_or_else(|| format!("{name} needs a value"))
        };
        match a.as_str() {
            "-o" | "--out" => o.out = Some(PathBuf::from(val(a)?)),
            "--samples" => {
                o.samples = Some(
                    val(a)?
                        .parse()
                        .map_err(|_| "--samples needs a whole number")?,
                )
            }
            "--frames" => {
                o.frames = Some(
                    val(a)?
                        .parse()
                        .map_err(|_| "--frames needs a whole number")?,
                )
            }
            "--seconds" => {
                o.seconds = Some(val(a)?.parse().map_err(|_| "--seconds needs a number")?)
            }
            "--poses" => {
                o.poses = val(a)?
                    .parse()
                    .map_err(|_| "--poses needs a whole number")?
            }
            "--view" => o.view = val(a)?,
            "--size" => o.size = val(a)?.parse().map_err(|_| "--size needs a whole number")?,
            "--json" => o.json = true,
            "--static" => o.stat = true,
            s if s.starts_with('-') => return Err(format!("unknown option {s}")),
            s if o.input.is_none() => o.input = Some(PathBuf::from(s)),
            s => return Err(format!("unexpected argument {s}")),
        }
    }
    Ok(o)
}

fn open(path: &Path) -> Result<Session, String> {
    let src = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let root = path
        .parent()
        .map(|p| {
            if p.as_os_str().is_empty() {
                PathBuf::from(".")
            } else {
                p.to_path_buf()
            }
        })
        .unwrap_or_else(|| PathBuf::from("."));
    load(&src, &[root])
}

fn run(o: &Opts) -> Result<u8, String> {
    match o.cmd.as_str() {
        "spec" => {
            print!("{}", sculta_mech::spec::SPEC);
            for a in sculta_mech::ext::AREAS {
                print!("{}", a.spec);
            }
            Ok(0)
        }
        "check" => {
            let s = open(o.input.as_deref().ok_or(USAGE)?)?;
            let (_, rep) = s.check(o.samples)?;
            if o.json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
                );
            } else {
                print!("{}", rep.text());
            }
            Ok(u8::from(rep.issues > 0))
        }
        "export" => {
            let s = open(o.input.as_deref().ok_or(USAGE)?)?;
            let out = o.out.as_deref().ok_or("export needs -o <file>")?;
            let ext = out
                .extension()
                .and_then(|e| e.to_str())
                .map(str::to_ascii_lowercase)
                .unwrap_or_default();
            let bytes = match ext.as_str() {
                "glb" if !o.stat => {
                    let (b, run) = s.animated_glb(o.frames, o.seconds)?;
                    if let Some((_, res)) = run.bind {
                        eprintln!(
                            "note: the drive binds part-way (residual {res:.3e}); the animation stops there"
                        );
                    }
                    eprintln!("{} keyed poses", run.frames.len());
                    b
                }
                "png" => match o.frames {
                    Some(n) => s.animation_png(n, o.seconds.unwrap_or(3.0), &o.view, o.size)?,
                    None => s.filmstrip_png(o.poses, &o.view, o.size)?,
                },
                "svg" | "csv" => sculta_mech::linkages::trace_file(&s, &ext, o.samples)?,
                "glb" | "3mf" | "stl" | "obj" | "step" | "stp" => {
                    let (scene, warnings) = s.print_scene()?;
                    for w in warnings {
                        eprintln!("note: {w}");
                    }
                    scene.export_scene_bytes(&ext).map_err(|e| e.to_string())?
                }
                other => return Err(format!("unsupported output type '.{other}'")),
            };
            std::fs::write(out, &bytes).map_err(|e| format!("{}: {e}", out.display()))?;
            eprintln!("wrote {} ({} bytes)", out.display(), bytes.len());
            Ok(0)
        }
        _ => Err(USAGE.into()),
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match parse(&args).and_then(|o| run(&o)) {
        Ok(code) => ExitCode::from(code),
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::from(2)
        }
    }
}
