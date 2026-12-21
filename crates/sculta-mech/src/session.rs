//! Loading a script and producing the mechanism's outputs: report, animated GLB, pose filmstrip
//! and print-ready scene.

use crate::analysis::{analyse, Report};
use crate::compliant::{elements, Element};
use crate::decl::{self, CouplingKind, Decls};
use crate::glb_anim::{add_animation, Track};
use crate::mechanism::{CouplingModel, Mechanism, Run};
use crate::rigid::{add, mul, sub, transformed, Rigid};
use sculta_core::boolean::{boolean_op, BoolOp};
use sculta_core::math::{Aabb, Vec3};
use sculta_core::render::{render_camera_png_bytes, Camera};
use sculta_core::{PolyMesh, Scene};
use sculta_lang::{eval_script, Dialect};
use std::f64::consts::PI;
use std::path::PathBuf;

pub struct Session {
    pub scene: Scene,
    pub decls: Decls,
    pub mech: Option<Mechanism>,
    /// Sculta's own observation text for the evaluation.
    pub observation: String,
}

/// Evaluate a `Sculta-Pipe` script with the mechanism functions available.
pub fn load(src: &str, roots: &[PathBuf]) -> Result<Session, String> {
    crate::ext::register();
    decl::begin();
    let mut scene = Scene::new();
    if !roots.is_empty() {
        scene.set_fs_import_roots(roots.to_vec());
    }
    let obs = eval_script(&mut scene, Dialect::Pipe, src);
    let decls = decl::take();
    let obs = obs?;
    let mech = if decls.joints.is_empty() {
        None
    } else {
        Some(Mechanism::resolve(&scene, &decls)?)
    };
    Ok(Session {
        scene,
        decls,
        mech,
        observation: obs.text,
    })
}

impl Session {
    pub fn mech(&self) -> Result<&Mechanism, String> {
        self.mech.as_ref().ok_or_else(|| {
            "no joints declared: add revolute(...), slider(...), flexure(...) or fixed(...)"
                .to_string()
        })
    }

    pub fn run(&self, samples: usize) -> Result<Run, String> {
        Ok(self.mech()?.run(samples))
    }

    pub fn check(&self, samples: Option<usize>) -> Result<(Run, Report), String> {
        let m = self.mech()?;
        let samples = samples.or(self.decls.settings.samples).unwrap_or(48);
        let run = m.run(samples);
        let rep = analyse(m, &run, &self.decls.settings);
        Ok((run, rep))
    }

    /// Flexure webs, blade slides and springs.
    pub fn elements(&self) -> Result<Vec<Element>, String> {
        match &self.mech {
            Some(m) => elements(m),
            None => Ok(Vec::new()),
        }
    }

    /// Motions of every body, then every element piece, for one solved pose.
    fn pose_tracks(
        m: &Mechanism,
        els: &[Element],
        q: &[f64],
        springs: &[f64],
    ) -> (Vec<Rigid>, Vec<Vec<Rigid>>) {
        let t = m.transforms(q);
        let vals = m.joint_values(q, &t);
        let pieces = els.iter().map(|e| e.poses(m, &t, &vals, springs)).collect();
        (t, pieces)
    }

    fn periodic(m: &Mechanism) -> bool {
        !m.drives.is_empty()
            && m.drives.iter().all(|d| {
                let j = &m.joints[d.joint];
                let turns = (d.hi - d.lo).abs() / (2.0 * PI);
                j.kind.is_angular() && turns >= 0.999 && (turns - turns.round()).abs() < 1e-6
            })
    }

    /// Solve enough poses that no part turns more than 40° between keys.
    fn animation_run(&self, m: &Mechanism, frames: usize) -> Run {
        let mut n = frames.max(2);
        loop {
            let run = m.run(n);
            let poses: Vec<Vec<Rigid>> = run.frames.iter().map(|f| m.transforms(&f.q)).collect();
            let max_step = poses
                .windows(2)
                .flat_map(|w| {
                    w[0].iter().zip(&w[1]).map(|(a, b)| {
                        let rel = a.inverse().then_after(b);
                        let tr = rel.r[0][0] + rel.r[1][1] + rel.r[2][2];
                        ((tr - 1.0) * 0.5).clamp(-1.0, 1.0).acos()
                    })
                })
                .fold(0.0, f64::max);
            if max_step <= 40f64.to_radians() || n >= 1440 || run.bind.is_some() {
                return run;
            }
            n = (n * 2).min(1440);
        }
    }

    /// Static belt loops for open belts whose pulleys only spin in place over `run`.
    fn belt_meshes(&self, m: &Mechanism, run: &Run) -> Vec<(String, PolyMesh)> {
        let poses: Vec<Vec<Rigid>> = run.frames.iter().map(|f| m.transforms(&f.q)).collect();
        let mut out = Vec::new();
        for c in &m.couplings {
            let CouplingKind::Belt {
                crossed: false,
                thickness,
                show: true,
                ..
            } = c.kind
            else {
                continue;
            };
            let (
                CouplingModel::Rolling {
                    a, b, ca, cb, n, ..
                },
                Some((r1, r2)),
            ) = (&c.model, c.belt_radii)
            else {
                continue;
            };
            let fixed_centre = |body: usize, p: Vec3| {
                poses
                    .iter()
                    .all(|t| sub(t[body].apply(p), p).len() < 1e-6 * m.length_scale)
            };
            if !fixed_centre(*a, *ca) || !fixed_centre(*b, *cb) {
                continue;
            }
            // Belt plane: middle of the first pulley's grooved faces.
            let mesh = &m.bodies[*a].mesh;
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for f in &mesh.faces {
                if f.tags
                    .iter()
                    .any(|t| t.starts_with(crate::pulley::TAG_PULLEY))
                {
                    for &vi in &f.verts {
                        let d = mesh.verts[vi].dot(*n);
                        lo = lo.min(d);
                        hi = hi.max(d);
                    }
                }
            }
            let mid = if lo.is_finite() {
                0.5 * (lo + hi)
            } else {
                m.bodies[*a].aabb.center().dot(*n)
            };
            let on_plane = |p: Vec3| add(p, mul(*n, mid - p.dot(*n)));
            let th = thickness.unwrap_or(1.4 / m.unit_mm);
            let Some(path) = crate::pulley::belt_path(on_plane(*ca), r1, on_plane(*cb), r2, *n)
            else {
                continue;
            };
            if let Ok(mesh) = crate::pulley::belt_mesh(&path, th, 1) {
                let name: String = c
                    .name
                    .chars()
                    .map(|ch| if ch.is_ascii_alphanumeric() { ch } else { '_' })
                    .collect();
                out.push((format!("belt_{name}"), mesh));
            }
        }
        out
    }

    /// The scene with flexure slices added, and every moving node keyframed over the drive path.
    pub fn animated_glb(
        &self,
        frames: Option<usize>,
        seconds: Option<f64>,
    ) -> Result<(Vec<u8>, Run), String> {
        let m = self.mech()?;
        let frames = frames.or(self.decls.settings.frames).unwrap_or(72);
        let seconds = seconds
            .or(self.decls.settings.seconds)
            .unwrap_or(4.0)
            .max(0.1);
        let run = self.animation_run(m, frames);
        if run.frames.len() < 2 {
            return Err(format!(
                "the mechanism does not move: {}",
                run.bind
                    .map(|b| format!("it binds at the start (residual {:.3e})", b.1))
                    .unwrap_or_default()
            ));
        }
        let mut scene = self.scene.clone();
        scene.strict_manifold = false;
        for (name, mesh) in self.belt_meshes(m, &run) {
            scene.set_part(name, mesh).map_err(|e| e.to_string())?;
        }
        let els = self.elements()?;
        let mut slice_names: Vec<Vec<String>> = Vec::new();
        for el in &els {
            let mut names = Vec::new();
            for (i, mesh) in el.pieces.iter().enumerate() {
                let name = format!("{}_piece{}", el.name, i);
                scene
                    .set_part(name.clone(), mesh.clone())
                    .map_err(|e| e.to_string())?;
                names.push(name);
            }
            slice_names.push(names);
        }
        let sv = m.spring_values_along(run.frames.iter().map(|f| f.q.as_slice()));
        let mut keys: Vec<(Vec<Rigid>, Vec<Vec<Rigid>>)> = run
            .frames
            .iter()
            .zip(&sv)
            .map(|(f, s)| Self::pose_tracks(m, &els, &f.q, s))
            .collect();
        if !Self::periodic(m) {
            let back: Vec<_> = keys.iter().rev().skip(1).cloned().collect();
            keys.extend(back);
        }
        let times: Vec<f64> = (0..keys.len())
            .map(|i| seconds * i as f64 / (keys.len() - 1) as f64)
            .collect();
        let mut tracks = Vec::new();
        for (b, body) in m.bodies.iter().enumerate() {
            let motions: Vec<Rigid> = keys.iter().map(|k| k.0[b]).collect();
            if motions.iter().any(|x| !x.is_identity(1e-12)) {
                tracks.push(Track {
                    node: &body.name,
                    motions,
                });
            }
        }
        for (ji, names) in slice_names.iter().enumerate() {
            for (i, name) in names.iter().enumerate() {
                let motions: Vec<Rigid> = keys.iter().map(|k| k.1[ji][i]).collect();
                if motions.iter().any(|x| !x.is_identity(1e-12)) {
                    tracks.push(Track {
                        node: name,
                        motions,
                    });
                }
            }
        }
        let glb = scene
            .export_scene_glb_bytes(true)
            .map_err(|e| e.to_string())?;
        let mpu = m.unit_mm / 1000.0;
        let out = add_animation(&glb, "mechanism", &times, &tracks, true, mpu)?;
        Ok((out, run))
    }

    /// A grid of `poses` evenly spaced poses rendered from one fixed camera.
    pub fn filmstrip_png(
        &self,
        poses: usize,
        view: &str,
        cell_px: usize,
    ) -> Result<Vec<u8>, String> {
        let m = self.mech()?;
        let poses = poses.clamp(1, 16);
        let run = m.run(poses.max(2) * 8);
        if run.frames.is_empty() {
            return Err("the mechanism cannot be assembled at the start of its drive".into());
        }
        let picks: Vec<usize> = if poses == 1 {
            vec![0]
        } else {
            (0..poses)
                .map(|i| (i * (run.frames.len() - 1)) / (poses - 1))
                .collect()
        };
        let els = self.elements()?;
        let sv = m.spring_values_along(run.frames.iter().map(|f| f.q.as_slice()));
        let mut statics: Vec<PolyMesh> = self
            .scene
            .placed_nodes()
            .filter(|n| m.bodies.iter().all(|b| b.name != n.name))
            .map(|n| n.world_mesh().into_owned())
            .collect();
        statics.extend(self.belt_meshes(m, &run).into_iter().map(|(_, mesh)| mesh));
        let pose_mesh = |k: usize| -> PolyMesh {
            let (t, st) = Self::pose_tracks(m, &els, &run.frames[k].q, &sv[k]);
            let mut acc = PolyMesh::new();
            for (b, body) in m.bodies.iter().enumerate() {
                acc.append_mesh(&transformed(&body.mesh, &t[b]));
            }
            for (el, poses) in els.iter().zip(&st) {
                for (mesh, p) in el.pieces.iter().zip(poses) {
                    acc.append_mesh(&transformed(mesh, p));
                }
            }
            for s in &statics {
                acc.append_mesh(s);
            }
            acc
        };
        let meshes: Vec<PolyMesh> = picks.iter().map(|&k| pose_mesh(k)).collect();
        let (fwd, up) = match view {
            "front" => (Vec3::new(0.0, 1.0, 0.0), Vec3::Z),
            "back" => (Vec3::new(0.0, -1.0, 0.0), Vec3::Z),
            "right" => (Vec3::new(-1.0, 0.0, 0.0), Vec3::Z),
            "left" => (Vec3::new(1.0, 0.0, 0.0), Vec3::Z),
            "top" => (Vec3::new(0.0, 0.0, -1.0), Vec3::Y),
            "iso" | "" => (Vec3::new(-1.0, 1.0, -0.8).normalized(), Vec3::Z),
            other => {
                return Err(format!(
                    "unknown view '{other}' (iso, front, back, left, right, top)"
                ))
            }
        };
        let right = fwd.cross(up).normalized();
        let cam_up = right.cross(fwd).normalized();
        let mut bb = Aabb::empty();
        for mesh in &meshes {
            for p in &mesh.verts {
                bb.include(*p);
            }
        }
        if !bb.is_valid() {
            return Err("nothing to render".into());
        }
        let (mut u0, mut u1, mut v0, mut v1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for i in 0..8 {
            let p = Vec3::new(
                if i & 1 == 0 { bb.min.x } else { bb.max.x },
                if i & 2 == 0 { bb.min.y } else { bb.max.y },
                if i & 4 == 0 { bb.min.z } else { bb.max.z },
            );
            u0 = u0.min(p.dot(right));
            u1 = u1.max(p.dot(right));
            v0 = v0.min(p.dot(cam_up));
            v1 = v1.max(p.dot(cam_up));
        }
        let cw = (u1 - u0).max(1e-9) * 1.12;
        let ch = (v1 - v0).max(1e-9) * 1.12;
        let cols = match poses {
            0..=4 => poses,
            5 | 6 | 9 => 3,
            _ => 4,
        };
        let rows = poses.div_ceil(cols);
        let scale = cell_px as f64 / cw;
        let width = (cols * cell_px).min(2048);
        let height = ((rows as f64 * ch * scale).round() as usize).clamp(16, 2048);
        let scale = (width as f64 / (cols as f64 * cw)).min(height as f64 / (rows as f64 * ch));
        let mut grid = PolyMesh::new();
        for (i, mesh) in meshes.iter().enumerate() {
            let (c, r) = (i % cols, i / cols);
            let off = add(mul(right, c as f64 * cw), mul(cam_up, -(r as f64) * ch));
            grid.append_mesh(&transformed(mesh, &Rigid::translation(off)));
        }
        let centre = add(
            bb.center(),
            add(
                mul(right, 0.5 * (cols as f64 - 1.0) * cw),
                mul(cam_up, -0.5 * (rows as f64 - 1.0) * ch),
            ),
        );
        let dist = 4.0 * (bb.size().len() + cw * cols as f64 + ch * rows as f64);
        let eye = sub(centre, mul(fwd, dist));
        let cam = Camera {
            eye: eye.to_array(),
            target: centre.to_array(),
            up: up.to_array(),
            width,
            height,
            ortho_height: Some(height as f64 / scale),
            fov_y_degrees: None,
        };
        render_camera_png_bytes(&grid, &cam)
    }

    /// The modelled pose for printing: flexure webs unioned with the parts they join, so each
    /// compliant assembly is one object. Returns the scene and any warnings.
    pub fn print_scene(&self) -> Result<(Scene, Vec<String>), String> {
        let mut scene = self.scene.clone();
        scene.strict_manifold = false;
        let mut warnings = Vec::new();
        // Bought hardware (motors, steel shafts, marbles) is drawn but not printed.
        for name in scene.part_names() {
            if scene.get_part(&name).is_ok_and(|p| crate::hardware::vitamin_of(p).is_some()) {
                scene.remove_part(&name).map_err(|e| e.to_string())?;
            }
        }
        let Some(m) = &self.mech else {
            return Ok((scene, warnings));
        };
        let mut owner: Vec<String> = m.bodies.iter().map(|b| b.name.clone()).collect();
        for el in self.elements()? {
            let ends: Vec<String> = [el.parent, el.child]
                .iter()
                .flatten()
                .map(|&b| owner[b].clone())
                .collect();
            let mut keep = ends.first().cloned();
            let merged = (|| -> Result<PolyMesh, String> {
                let mut acc: Option<PolyMesh> = None;
                for solid in &el.solids {
                    acc = Some(match acc {
                        None => solid.clone(),
                        Some(a) => boolean_op(&a, solid, BoolOp::Union, None, 1)?,
                    });
                }
                let mut acc = acc.ok_or("nothing to print")?;
                let mut seen: Vec<&String> = Vec::new();
                for name in &ends {
                    if seen.contains(&name) {
                        continue;
                    }
                    seen.push(name);
                    let pm = scene.get_part(name).map_err(|e| e.to_string())?;
                    acc = boolean_op(pm, &acc, BoolOp::Union, None, 1)?;
                }
                Ok(acc)
            })();
            match (merged, keep.take()) {
                (Ok(mesh), Some(first)) => {
                    scene
                        .set_part(first.clone(), mesh)
                        .map_err(|e| e.to_string())?;
                    for other in ends.iter().filter(|n| **n != first) {
                        if scene.get_part(other).is_ok() {
                            scene.remove_part(other).map_err(|e| e.to_string())?;
                        }
                        for o in owner.iter_mut().filter(|o| *o == other) {
                            *o = first.clone();
                        }
                    }
                    if ends.len() < 2 {
                        warnings.push(format!(
                            "'{}' joins '{first}' to the ground: printed as part of '{first}'",
                            el.name
                        ));
                    }
                }
                (merged, _) => {
                    let why = merged.err().unwrap_or_else(|| "it joins nothing".into());
                    for (i, solid) in el.solids.iter().enumerate() {
                        scene
                            .set_part(format!("{}_solid{i}", el.name), solid.clone())
                            .map_err(|e| e.to_string())?;
                    }
                    warnings.push(format!(
                        "could not union '{}' with the parts it joins ({why}); exported it as its own object",
                        el.name
                    ));
                }
            }
        }
        Ok((scene, warnings))
    }
}
