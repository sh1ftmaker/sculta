//! Resolved mechanism model and kinematic solver.
//!
//! Every joint variable is an offset from the modelled pose (q = 0 is the pose the script built).
//! Joints form a spanning tree from the ground; any joint that closes a loop becomes a constraint.
//! Couplings add one scalar constraint each. A frame is solved by damped least squares
//! (Levenberg-Marquardt) over the undriven tree variables, warm-started from the previous frame,
//! so free degrees of freedom stay where they were and assembly branches don't flip.

use crate::decl::{CouplingKind, Decls, JointKind, SpringDecl, SpringShape};
use crate::gears::{count_teeth, gear_tags, GearMeta};
use crate::pulley::pulley_tags;
use crate::rigid::{
    add, mat_mul, mul, perpendicular, signed_angle, sub, transpose, unwrap_near, Rigid,
};
use sculta_core::math::{Aabb, Vec3};
use sculta_core::{PolyMesh, Scene};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;
use std::sync::Arc;

#[derive(Debug, Clone)]
pub struct Body {
    pub name: String,
    pub mesh: Arc<PolyMesh>,
    pub aabb: Aabb,
}

#[derive(Debug, Clone)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    pub child: usize,
    pub parent: Option<usize>,
    pub at: Vec3,
    pub axis: Vec3,
    /// Internal units: radians or model units.
    pub range: Option<(f64, f64)>,
    pub var: Option<usize>,
    pub tree: bool,
    pub reversed: bool,
    pub line: usize,
}

impl Joint {
    /// Motion for the joint's variables, read from `q` at `self.var` onwards.
    pub fn motion(&self, q: &[f64]) -> Rigid {
        let v = |k: usize| self.var.map(|i| q[i + k]).unwrap_or(0.0);
        match &self.kind {
            JointKind::Revolute | JointKind::Flexure(_) => {
                Rigid::about_axis(self.at, self.axis, v(0))
            }
            JointKind::Slider | JointKind::BladeSlide(_) => {
                Rigid::translation(mul(self.axis, v(0)))
            }
            JointKind::Fixed => Rigid::IDENTITY,
            JointKind::Ball => {
                let w = Vec3::new(v(0), v(1), v(2));
                let a = w.len();
                if a < 1e-15 {
                    Rigid::IDENTITY
                } else {
                    Rigid::about_axis(self.at, mul(w, 1.0 / a), a)
                }
            }
            JointKind::Universal { axis2 } => Rigid::about_axis(self.at, self.axis, v(0))
                .then_after(&Rigid::about_axis(self.at, *axis2, v(1))),
            JointKind::Cylindrical => Rigid::translation(mul(self.axis, v(1)))
                .then_after(&Rigid::about_axis(self.at, self.axis, v(0))),
        }
    }

    /// Joint value in user units (degrees or model units).
    pub fn to_user(&self, q: f64) -> f64 {
        if self.kind.is_angular() {
            q.to_degrees()
        } else {
            q
        }
    }

    pub fn from_user(&self, x: f64) -> f64 {
        if self.kind.is_angular() {
            x.to_radians()
        } else {
            x
        }
    }

    pub fn unit_label(&self) -> &'static str {
        if self.kind.is_angular() {
            "°"
        } else {
            ""
        }
    }
}

#[derive(Debug, Clone)]
pub enum CouplingModel {
    /// Rolling contact between two parallel-axis bodies (gears, belts): with angles measured
    /// relative to the line of centres, `ra * (θa - θc) + s * rb * (θb - θc) = 0`.
    Rolling {
        a: usize,
        b: usize,
        ca: Vec3,
        cb: Vec3,
        n: Vec3,
        ra: f64,
        rb: f64,
        s: f64,
    },
    /// Gearing between non-parallel axes (bevel gears: intersecting, worms: skew). Each body's
    /// spin is measured about its own current axis `e` from the direction of the other body's
    /// axis, so the relation also holds when a carrier swings both axes (a differential):
    /// `ka * θa + kb * θb = 0`. `u` is that reference direction at rest.
    Crossed {
        a: usize,
        b: usize,
        ea: Vec3,
        eb: Vec3,
        ua: Vec3,
        ub: Vec3,
        ka: f64,
        kb: f64,
    },
    /// `q_b = scale * f(q_a)` from a sampled function (cams, Geneva drives).
    Table {
        va: usize,
        vb: usize,
        table: crate::cams::Table,
        scale: f64,
        b_angular: bool,
    },
    /// Ratchet or freewheel: b advances `ratio` times every forward move of a and holds when a
    /// goes back. The angle refs carry a's last value and the forward motion summed so far.
    OneWay {
        va: usize,
        vb: usize,
        ratio: f64,
        b_angular: bool,
    },
    /// `q_b = ratio * q_a + offset` on joint variables (internal units).
    Linear {
        va: usize,
        vb: usize,
        ratio: f64,
        offset: f64,
        b_angular: bool,
    },
    /// A flexing follower held clear of a driver's profile (see `printed::click`).
    Click(crate::printed::click::ClickModel),
}

#[derive(Debug, Clone)]
pub struct Coupling {
    pub name: String,
    pub kind: CouplingKind,
    pub model: CouplingModel,
    pub a_body: usize,
    pub b_body: usize,
    /// Gear data used by the checks: (meta of a, meta of b) when known.
    pub gears: Option<(GearMeta, GearMeta)>,
    pub belt_radii: Option<(f64, f64)>,
    /// Checks made while resolving (crossed-axis gearing); "ERROR ..." notes count as issues.
    pub notes: Vec<String>,
    pub line: usize,
}

/// A printed spring as a force element: it adds energy, not a constraint.
#[derive(Debug, Clone)]
pub struct Spring {
    pub name: String,
    pub a: Option<usize>,
    pub b: Option<usize>,
    pub decl: SpringDecl,
    pub model: SpringModel,
}

#[derive(Debug, Clone)]
pub enum SpringModel {
    /// Pulls `pa` (on a) toward `pb` (on b): energy ½ k (|pb − pa| − l0)², k in N/mm.
    Linear { pa: Vec3, pb: Vec3, l0: f64, k: f64 },
    /// Resists turning a against b about `axis`: energy ½ k θ², k in N·mm/rad.
    Torsion { axis: Vec3, u: Vec3, k: f64 },
    /// Snap-through beams: energy tabulated along b's travel (see `printed::bistable`).
    Bistable(crate::printed::bistable::Model),
}

#[derive(Debug, Clone)]
pub struct Drive {
    pub joint: usize,
    pub var: usize,
    pub lo: f64,
    pub hi: f64,
    /// Swing back and forth this many times along the path.
    pub cycles: Option<usize>,
}

impl Drive {
    /// Drive value at path position `s` (0..1).
    pub fn value(&self, s: f64) -> f64 {
        match self.cycles {
            None => self.lo + (self.hi - self.lo) * s,
            Some(n) => {
                let p = s * n as f64;
                let f = p - p.floor();
                let f = if s >= 1.0 { 0.0 } else { f };
                self.lo + (self.hi - self.lo) * (1.0 - (2.0 * f - 1.0).abs())
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct Mechanism {
    pub unit_mm: f64,
    pub bodies: Vec<Body>,
    pub joints: Vec<Joint>,
    pub couplings: Vec<Coupling>,
    pub drives: Vec<Drive>,
    pub nvar: usize,
    /// Joint of each variable; `usize::MAX` for a pin-in-slot contact parameter, which belongs
    /// to no joint (see `extras.slots`).
    pub var_joint: Vec<usize>,
    /// Whether each variable is an angle (else a length).
    pub var_angular: Vec<bool>,
    /// Tree joints in evaluation order.
    pub order: Vec<usize>,
    pub loops: Vec<usize>,
    pub length_scale: f64,
    pub springs: Vec<Spring>,
    pub warnings: Vec<String>,
    /// Gravity, forces, torques, pin-in-slot contacts and engagement windows.
    pub extras: crate::loads::Extras,
    /// Points whose paths `check` and `export -o path.svg` report.
    pub traces: Vec<crate::decl::TraceDecl>,
    /// Friction, when the script declares `friction(...)`.
    pub friction: Option<crate::friction::model::Friction>,
}

fn fmt3(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

/// Per-coupling unwrapped angles (θa, θb, θc) of the last solved pose.
pub type AngleRefs = Vec<[f64; 3]>;

fn body_index(bodies: &[Body]) -> HashMap<&str, usize> {
    bodies
        .iter()
        .enumerate()
        .map(|(i, b)| (b.name.as_str(), i))
        .collect()
}

fn axial_span(mesh: &PolyMesh, n: Vec3) -> (f64, f64) {
    mesh.verts
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            let s = p.dot(n);
            (lo.min(s), hi.max(s))
        })
}

fn overlap(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.1.min(b.1) - a.0.max(b.0)
}

impl Mechanism {
    /// Build the model from a finished scene and the declarations its script made.
    pub fn resolve(scene: &Scene, decls: &Decls) -> Result<Mechanism, String> {
        let unit_mm = scene.unit.meters_per_unit() * 1000.0;
        let mut bodies: Vec<Body> = Vec::new();
        for name in scene.part_names() {
            let mesh = Arc::clone(scene.get_part(&name).map_err(|e| e.to_string())?);
            let aabb = mesh.aabb();
            bodies.push(Body { name, mesh, aabb });
        }
        let idx = body_index(&bodies);
        let lookup = |n: &str, line: usize| -> Result<usize, String> {
            idx.get(n)
                .copied()
                .ok_or_else(|| format!("line {line}: '{n}' is not a part in the final scene (was it deleted or renamed?)"))
        };
        let mut joints: Vec<Joint> = Vec::new();
        for j in &decls.joints {
            let child = lookup(&j.child, j.line)?;
            let parent = j.parent.as_deref().map(|p| lookup(p, j.line)).transpose()?;
            let mut jt = Joint {
                name: j.name.clone(),
                kind: j.kind.clone(),
                child,
                parent,
                at: j.at,
                axis: j.axis,
                range: None,
                var: None,
                tree: false,
                reversed: false,
                line: j.line,
            };
            jt.range = j.range.map(|(lo, hi)| (jt.from_user(lo), jt.from_user(hi)));
            joints.push(jt);
        }
        let joint_named = |n: &str| joints.iter().position(|j| j.name == n);

        // Drives first, so driven joints land on the spanning tree.
        let mut priority: Vec<usize> = Vec::new();
        for d in &decls.drives {
            let ji = joint_named(&d.joint)
                .or_else(|| {
                    idx.get(d.joint.as_str())
                        .and_then(|&b| joints.iter().position(|j| j.child == b))
                })
                .ok_or_else(|| {
                    format!(
                        "line {}: drive: no joint or jointed part named '{}'",
                        d.line, d.joint
                    )
                })?;
            if !priority.contains(&ji) {
                priority.push(ji);
            }
        }
        for i in 0..joints.len() {
            if !priority.contains(&i) {
                priority.push(i);
            }
        }
        let is_child: Vec<bool> = (0..bodies.len())
            .map(|b| joints.iter().any(|j| j.child == b))
            .collect();
        let mut visited: Vec<bool> = is_child.iter().map(|c| !c).collect();
        let mut order = Vec::new();
        loop {
            let mut changed = false;
            for &ji in &priority {
                if joints[ji].tree {
                    continue;
                }
                let (p, c) = (joints[ji].parent, joints[ji].child);
                let p_vis = p.map(|p| visited[p]).unwrap_or(true);
                if p_vis && !visited[c] {
                    joints[ji].tree = true;
                    visited[c] = true;
                    order.push(ji);
                    changed = true;
                    break;
                }
                if let Some(p) = p {
                    if visited[c] && !visited[p] {
                        joints[ji].tree = true;
                        joints[ji].reversed = true;
                        visited[p] = true;
                        order.push(ji);
                        changed = true;
                        break;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        let stranded: Vec<&str> = (0..bodies.len())
            .filter(|&b| !visited[b])
            .map(|b| bodies[b].name.as_str())
            .collect();
        if !stranded.is_empty() {
            return Err(format!(
                "parts {} are jointed only to each other; attach one of them to the ground or a grounded part",
                stranded.join(", ")
            ));
        }
        let loops: Vec<usize> = (0..joints.len()).filter(|&i| !joints[i].tree).collect();
        let mut var_joint = Vec::new();
        let mut var_angular = Vec::new();
        for &ji in &order {
            let n = joints[ji].kind.dofs();
            if n > 0 {
                joints[ji].var = Some(var_joint.len());
            }
            for k in 0..n {
                var_joint.push(ji);
                let linear = joints[ji].kind.is_linear()
                    || (matches!(joints[ji].kind, JointKind::Cylindrical) && k == 1);
                var_angular.push(!linear);
            }
        }
        for j in &joints {
            if let JointKind::Universal { axis2 } = &j.kind {
                if j.axis.normalized().dot(axis2.normalized()).abs() > 1e-6 {
                    return Err(format!(
                        "line {}: universal '{}': axis and axis2 must be square to each other in the modelled pose",
                        j.line, j.name
                    ));
                }
            }
        }
        let nvar = var_joint.len();

        let mut bb = Aabb::empty();
        for b in &bodies {
            if b.aabb.is_valid() {
                bb.include(b.aabb.min);
                bb.include(b.aabb.max);
            }
        }
        let length_scale = if bb.is_valid() {
            bb.size().len().max(1e-9)
        } else {
            1.0
        };

        let mut mech = Mechanism {
            unit_mm,
            bodies,
            joints,
            couplings: Vec::new(),
            drives: Vec::new(),
            nvar,
            var_joint,
            var_angular,
            order,
            loops,
            length_scale,
            springs: Vec::new(),
            warnings: decls.notes.clone(),
            extras: Default::default(),
            traces: decls.traces.clone(),
            friction: None,
        };

        for d in &decls.drives {
            let ji = mech
                .joint_for(&d.joint)
                .ok_or_else(|| format!("line {}: drive: no joint named '{}'", d.line, d.joint))?;
            let j = &mech.joints[ji];
            let var = j.var.ok_or_else(|| {
                format!(
                    "line {}: drive: joint '{}' closes a loop and has no free variable; drive a joint on the path from the ground",
                    d.line, j.name
                )
            })?;
            let (lo, hi) = match d.range {
                Some((lo, hi)) => (j.from_user(lo), j.from_user(hi)),
                None => j.range.unwrap_or(if j.kind.is_angular() {
                    (0.0, 2.0 * PI)
                } else {
                    (0.0, 0.0)
                }),
            };
            if !j.kind.is_angular() && lo == hi && d.range.is_none() {
                return Err(format!(
                    "line {}: drive: slider '{}' needs range=(lo, hi)",
                    d.line, j.name
                ));
            }
            mech.drives.push(Drive {
                joint: ji,
                var,
                lo,
                hi,
                cycles: d.cycles,
            });
        }
        if mech.drives.is_empty() {
            // Default: the first movable tree joint, over its range or a full turn.
            if let Some(&ji) = mech.order.iter().find(|&&ji| mech.joints[ji].var.is_some()) {
                let j = &mech.joints[ji];
                let (lo, hi) = j.range.unwrap_or(if j.kind.is_angular() {
                    (0.0, 2.0 * PI)
                } else {
                    (0.0, 0.1 * mech.length_scale)
                });
                let var = j.var.unwrap_or(0);
                mech.warnings.push(format!(
                    "no drive(...) given; driving '{}' over {:.4}..{:.4}{}",
                    j.name,
                    j.to_user(lo),
                    j.to_user(hi),
                    j.unit_label()
                ));
                mech.drives.push(Drive {
                    joint: ji,
                    var,
                    lo,
                    hi,
                    cycles: None,
                });
            }
        }

        for sd in &decls.springs {
            let sp = mech.resolve_spring(sd)?;
            mech.springs.push(sp);
        }
        for c in &decls.couplings {
            let cpl = mech.resolve_coupling(c)?;
            mech.couplings.push(cpl);
        }
        crate::loads::attach(&mut mech, &decls.loads)?;
        crate::friction::model::attach(&mut mech, decls)?;
        Ok(mech)
    }

    /// A joint by name, or the tree joint that moves the part of that name.
    pub fn joint_for(&self, name: &str) -> Option<usize> {
        self.joints.iter().position(|j| j.name == name).or_else(|| {
            let b = self.bodies.iter().position(|b| b.name == name)?;
            self.joints
                .iter()
                .position(|j| {
                    j.tree && ((j.child == b && !j.reversed) || (j.parent == Some(b) && j.reversed))
                })
                .or_else(|| self.joints.iter().position(|j| j.child == b))
        })
    }

    fn body_for(&self, name: &str) -> Option<usize> {
        self.bodies
            .iter()
            .position(|b| b.name == name)
            .or_else(|| self.joints.iter().find(|j| j.name == name).map(|j| j.child))
    }

    /// The joint of kind `want` that moves body `b`, looking through `fixed` attachments.
    fn moving_joint(&self, b: usize, want: impl Fn(&JointKind) -> bool) -> Option<&Joint> {
        let mut cur = b;
        for _ in 0..=self.joints.len() {
            let own = self
                .joints
                .iter()
                .find(|j| j.child == cur && want(&j.kind) && j.tree && !j.reversed)
                .or_else(|| self.joints.iter().find(|j| j.child == cur && want(&j.kind)));
            if own.is_some() {
                return own;
            }
            // Fixed to another part (either way round): follow it.
            let next = self.joints.iter().find_map(|j| match j.kind {
                JointKind::Fixed if j.child == cur => j.parent,
                JointKind::Fixed if j.parent == Some(cur) && j.reversed => Some(j.child),
                _ => None,
            })?;
            cur = next;
        }
        None
    }

    /// The revolute (or flexure) joint that turns body `b`, if any.
    fn spin_joint(&self, b: usize) -> Option<&Joint> {
        self.moving_joint(b, JointKind::is_angular)
    }

    fn slide_joint(&self, b: usize) -> Option<&Joint> {
        self.moving_joint(b, JointKind::is_linear)
    }

    fn resolve_coupling(&self, c: &crate::decl::CouplingDecl) -> Result<Coupling, String> {
        let line = c.line;
        let a_body = self
            .body_for(&c.a)
            .ok_or_else(|| format!("line {line}: '{}' is not a part or joint", c.a))?;
        let b_body = self
            .body_for(&c.b)
            .ok_or_else(|| format!("line {line}: '{}' is not a part or joint", c.b))?;
        let mut gears = None;
        let mut belt_radii = None;
        let model = match &c.kind {
            CouplingKind::Gear { .. } | CouplingKind::Belt { .. } => {
                let ja = self.spin_joint(a_body);
                let jb = self.spin_joint(b_body);
                let n = ja.or(jb).map(|j| j.axis).ok_or_else(|| {
                    format!(
                        "line {line}: neither '{}' nor '{}' has a revolute joint to turn on",
                        c.a, c.b
                    )
                })?;
                if let (Some(ja), Some(jb)) = (ja, jb) {
                    if ja.axis.cross(jb.axis).len() > 1e-3 {
                        if let CouplingKind::Gear { z } = &c.kind {
                            return self.resolve_crossed(c, a_body, b_body, ja, jb, *z);
                        }
                        return Err(format!(
                            "line {line}: '{}' and '{}' turn on axes that are not parallel; a belt needs parallel pulleys",
                            c.a, c.b
                        ));
                    }
                }
                let centre = |b: usize, j: Option<&Joint>| -> Vec3 {
                    match j {
                        Some(j) => j.at,
                        None => self.tagged_centre(b),
                    }
                };
                let mut ca = centre(a_body, ja);
                let mut cb = centre(b_body, jb);
                // Put both centres on a common plane normal to n.
                let da = sub(cb, ca);
                cb = sub(cb, mul(n, da.dot(n)));
                let d = sub(cb, ca).len();
                if d < 1e-9 * self.length_scale {
                    return Err(format!(
                        "line {line}: '{}' and '{}' share an axis; they cannot mesh",
                        c.a, c.b
                    ));
                }
                let _ = &mut ca;
                match &c.kind {
                    CouplingKind::Gear { z } => {
                        let (meta_a, meta_b, internal) =
                            self.gear_pair_meta(a_body, b_body, ca, cb, n, *z, line)?;
                        gears = Some((meta_a, meta_b));
                        // Tooth counts fix the ratio exactly, so redundant loops (several planets)
                        // stay consistent even when a centre is placed slightly off.
                        let (za, zb) = (meta_a.z as f64, meta_b.z as f64);
                        let (ra, rb, s) = if internal {
                            let k = d / (za - zb).abs().max(1.0);
                            (k * za, k * zb, -1.0)
                        } else {
                            let k = d / (za + zb);
                            (k * za, k * zb, 1.0)
                        };
                        CouplingModel::Rolling {
                            a: a_body,
                            b: b_body,
                            ca,
                            cb,
                            n,
                            ra,
                            rb,
                            s,
                        }
                    }
                    CouplingKind::Belt { r, crossed, .. } => {
                        let (ra, rb) = match r {
                            Some(r) => *r,
                            None => {
                                let ta = pulley_tags(&self.bodies[a_body].mesh);
                                let tb = pulley_tags(&self.bodies[b_body].mesh);
                                match (ta.first(), tb.first()) {
                                    (Some(a), Some(b)) => (a.1, b.1),
                                    _ => {
                                        return Err(format!(
                                            "line {line}: belt: give r=(ra, rb) unless both parts come from pulley()"
                                        ))
                                    }
                                }
                            }
                        };
                        belt_radii = Some((ra, rb));
                        CouplingModel::Rolling {
                            a: a_body,
                            b: b_body,
                            ca,
                            cb,
                            n,
                            ra,
                            rb,
                            s: if *crossed { 1.0 } else { -1.0 },
                        }
                    }
                    _ => unreachable!("only gear and belt reach here"),
                }
            }
            CouplingKind::Cycloid => {
                return crate::drives::cycloid::resolve(
                    self,
                    c,
                    a_body,
                    b_body,
                    self.spin_joint(a_body),
                    self.spin_joint(b_body),
                );
            }
            CouplingKind::Rack { r } => {
                let jp = self.spin_joint(a_body).ok_or_else(|| {
                    format!(
                        "line {line}: rack_pair: pinion '{}' has no revolute joint",
                        c.a
                    )
                })?;
                let jr = self.slide_joint(b_body).ok_or_else(|| {
                    format!("line {line}: rack_pair: rack '{}' has no slider joint", c.b)
                })?;
                let (vp, vr) = (
                    jp.var.ok_or_else(|| {
                        format!("line {line}: rack_pair: pinion joint closes a loop")
                    })?,
                    jr.var.ok_or_else(|| {
                        format!("line {line}: rack_pair: rack joint closes a loop")
                    })?,
                );
                let radius = match r {
                    Some(r) => *r,
                    None => {
                        let tags = gear_tags(&self.bodies[a_body].mesh, jp.axis);
                        if let Some((g, _)) = tags.first() {
                            g.m * g.z as f64 * 0.5
                        } else if let Some((z, ra)) =
                            count_teeth(&self.bodies[a_body].mesh, jp.at, jp.axis, None, false)
                        {
                            ra * z as f64 / (z as f64 + 2.0)
                        } else {
                            return Err(format!(
                                "line {line}: rack_pair: give r= (pinion pitch radius)"
                            ));
                        }
                    }
                };
                // Sign: which way the pinion's contact point moves along the rack's axis.
                let to_rack = sub(self.bodies[b_body].aabb.center(), jp.at);
                let mut u = sub(to_rack, mul(jp.axis, to_rack.dot(jp.axis)));
                u = sub(u, mul(jr.axis, u.dot(jr.axis)));
                let sgn = if u.len() > 1e-12 {
                    jp.axis.cross(u.normalized()).dot(jr.axis).signum()
                } else {
                    1.0
                };
                CouplingModel::Linear {
                    va: vp,
                    vb: vr,
                    ratio: sgn * radius,
                    offset: 0.0,
                    b_angular: false,
                }
            }
            CouplingKind::Screw { lead } => {
                let js = self.spin_joint(a_body).ok_or_else(|| {
                    format!("line {line}: lead_screw: '{}' has no revolute joint", c.a)
                })?;
                let jn = self.slide_joint(b_body).ok_or_else(|| {
                    format!("line {line}: lead_screw: nut '{}' has no slider joint", c.b)
                })?;
                let lead = match lead {
                    Some(l) => *l,
                    None => crate::bevel::find_tag(
                        &self.bodies[a_body].mesh,
                        crate::bevel::parse_screw_tag,
                    )
                    .ok_or_else(|| {
                        format!(
                            "line {line}: lead_screw: give lead= unless '{}' comes from screw_rod()",
                            c.a
                        )
                    })?,
                };
                // A non-turning nut on a turning right-hand screw backs off along the screw's
                // spin axis: -lead per turn (right-hand rule).
                let along = js.axis.normalized().dot(jn.axis.normalized());
                if along.abs() < 0.999 {
                    return Err(format!(
                        "line {line}: lead_screw: the nut's slider must run along the screw's axis"
                    ));
                }
                CouplingModel::Linear {
                    va: js.var.ok_or_else(|| {
                        format!("line {line}: lead_screw: screw joint closes a loop")
                    })?,
                    vb: jn.var.ok_or_else(|| {
                        format!("line {line}: lead_screw: nut joint closes a loop")
                    })?,
                    ratio: -lead / (2.0 * PI) * along.signum(),
                    offset: 0.0,
                    b_angular: false,
                }
            }
            CouplingKind::Cam { roller, flat, dir } => {
                let jc = self.spin_joint(a_body).ok_or_else(|| {
                    format!(
                        "line {line}: cam_follower: cam '{}' has no revolute joint",
                        c.a
                    )
                })?;
                let jf = self.slide_joint(b_body).ok_or_else(|| {
                    format!(
                        "line {line}: cam_follower: follower '{}' has no slider joint (swinging followers are not supported yet)",
                        c.b
                    )
                })?;
                let (vc, vf) = (
                    jc.var.ok_or_else(|| {
                        format!("line {line}: cam_follower: the cam's joint closes a loop")
                    })?,
                    jf.var.ok_or_else(|| {
                        format!("line {line}: cam_follower: the follower's joint closes a loop")
                    })?,
                );
                let n = jc.axis.normalized();
                let d0 = dir.unwrap_or_else(|| sub(self.bodies[b_body].aabb.center(), jc.at));
                let d = sub(d0, mul(n, d0.dot(n)));
                if d.len() < 1e-9 * self.length_scale {
                    return Err(format!(
                        "line {line}: cam_follower: the follower sits on the cam's axis; give dir="
                    ));
                }
                let d = d.normalized();
                let along = jf.axis.normalized().dot(d);
                if along.abs() < 0.99 {
                    return Err(format!(
                        "line {line}: cam_follower: the follower must slide toward the cam's axis (its slider axis is {:.1}° off)",
                        along.abs().clamp(-1.0, 1.0).acos().to_degrees()
                    ));
                }
                let pts = &self.bodies[a_body].mesh.verts;
                let reach =
                    |th: f64| crate::cams::follower_reach(pts, jc.at, n, d, th, *roller, *flat);
                let r0 = reach(0.0).ok_or_else(|| {
                    format!("line {line}: cam_follower: the cam does not reach the follower's line")
                })?;
                let ns = 720;
                let ys: Vec<f64> = (0..ns)
                    .map(|i| reach(2.0 * PI * i as f64 / ns as f64).unwrap_or(r0) - r0)
                    .collect();
                let table = crate::cams::Table {
                    period: 2.0 * PI,
                    step: 0.0,
                    ys,
                };
                let lo = table.ys.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = table.ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                let slope = table.max_slope();
                let mm = self.unit_mm;
                let mut notes = vec![format!(
                    "lift {} mm ({}..{} from the modelled pose)",
                    fmt3((hi - lo) * mm),
                    fmt3(lo * mm),
                    fmt3(hi * mm)
                )];
                if *flat {
                    notes.push(format!(
                        "flat face: contact wanders up to {} mm either side of the follower's centre line; make the face wider than that",
                        fmt3(slope * mm)
                    ));
                } else {
                    let pa = (0..ns)
                        .map(|i| {
                            let y0 = table.ys[i];
                            let y1 = table.ys[(i + 1) % ns];
                            let dy = (y1 - y0) / (2.0 * PI / ns as f64);
                            (dy / (r0 + y0)).atan().abs()
                        })
                        .fold(0.0, f64::max)
                        .to_degrees();
                    notes.push(if pa > 45.0 {
                        format!("ERROR pressure angle reaches {pa:.1}°: the follower will jam; use a larger base circle or a longer rise")
                    } else if pa > 30.0 {
                        format!("pressure angle reaches {pa:.1}° (over 30°: side load on the follower guide is high)")
                    } else {
                        format!("pressure angle up to {pa:.1}°")
                    });
                }
                // The follower must touch the cam in the modelled pose (the coupling keeps it there).
                {
                    let tol = (0.05 / mm).max(0.002 * self.length_scale);
                    let cam_mesh = &self.bodies[a_body].mesh;
                    let fol = &self.bodies[b_body].mesh;
                    let shifted = |k: f64| {
                        sculta_core::spatial::clearance(
                            cam_mesh,
                            &crate::rigid::transformed(fol, &Rigid::translation(mul(d, k * tol))),
                        )
                    };
                    let out = shifted(1.0);
                    let inn = shifted(-1.0);
                    if out.intersecting {
                        notes.push("ERROR the follower sinks into the cam in the modelled pose; move it out along its slide until it just touches".into());
                    } else if !inn.intersecting && !inn.flush_contact {
                        let gap = sculta_core::spatial::clearance(cam_mesh, fol).min_distance;
                        notes.push(format!(
                            "ERROR the follower floats {} mm off the cam in the modelled pose; move it in until it just touches",
                            fmt3(gap * mm)
                        ));
                    }
                }
                if !self
                    .springs
                    .iter()
                    .any(|s| s.a == Some(b_body) || s.b == Some(b_body))
                {
                    notes.push("the follower needs a spring or gravity to stay on the cam".into());
                }
                return Ok(Coupling {
                    name: c.name.clone(),
                    kind: c.kind.clone(),
                    model: CouplingModel::Table {
                        va: vc,
                        vb: vf,
                        table,
                        scale: along.signum(),
                        b_angular: false,
                    },
                    a_body,
                    b_body,
                    gears: None,
                    belt_radii: None,
                    notes,
                    line,
                });
            }
            CouplingKind::Geneva => {
                let jd = self.spin_joint(a_body).ok_or_else(|| {
                    format!(
                        "line {line}: geneva: driver '{}' has no revolute joint",
                        c.a
                    )
                })?;
                let jw = self.spin_joint(b_body).ok_or_else(|| {
                    format!("line {line}: geneva: wheel '{}' has no revolute joint", c.b)
                })?;
                let n = jd.axis.normalized();
                if n.cross(jw.axis.normalized()).len() > 1e-3 {
                    return Err(format!(
                        "line {line}: geneva: driver and wheel must turn on parallel axes"
                    ));
                }
                let slots = [b_body, a_body]
                    .iter()
                    .find_map(|&b| {
                        crate::bevel::find_tag(&self.bodies[b].mesh, |t| {
                            t.strip_prefix(crate::cams::TAG_GENEVA)?
                                .rsplit(':')
                                .next()?
                                .parse::<usize>()
                                .ok()
                        })
                    })
                    .ok_or_else(|| {
                        format!("line {line}: geneva: build the parts with geneva_wheel() and geneva_driver()")
                    })?;
                let dv = sub(jd.at, jw.at);
                let dv = sub(dv, mul(n, dv.dot(n)));
                let g = crate::cams::Geneva {
                    n: slots,
                    c: dv.len(),
                    pin_r: 1.0,
                    gap: 0.0,
                };
                let moving = 180.0 - 360.0 / slots as f64;
                return Ok(Coupling {
                    name: c.name.clone(),
                    kind: c.kind.clone(),
                    model: CouplingModel::Table {
                        va: jd.var.ok_or_else(|| format!("line {line}: geneva: the driver's joint closes a loop"))?,
                        vb: jw.var.ok_or_else(|| format!("line {line}: geneva: the wheel's joint closes a loop"))?,
                        table: g.table(),
                        scale: jw.axis.normalized().dot(n).signum(),
                        b_angular: true,
                    },
                    a_body,
                    b_body,
                    gears: None,
                    belt_radii: None,
                    notes: vec![format!(
                        "indexes {}° per driver turn, moving for {}° of it ({:.0}% dwell); centre distance {}",
                        fmt3(360.0 / slots as f64),
                        fmt3(moving),
                        100.0 * (1.0 - moving / 360.0),
                        fmt3(g.c)
                    )],
                    line,
                });
            }
            CouplingKind::OneWay { ratio } => {
                let ja = self
                    .joint_for(&c.a)
                    .ok_or_else(|| format!("line {line}: one_way: no joint for '{}'", c.a))?;
                let jb = self
                    .joint_for(&c.b)
                    .ok_or_else(|| format!("line {line}: one_way: no joint for '{}'", c.b))?;
                let (ja, jb) = (&self.joints[ja], &self.joints[jb]);
                let fa = if ja.kind.is_angular() {
                    180.0 / PI
                } else {
                    1.0
                };
                let fb = if jb.kind.is_angular() {
                    180.0 / PI
                } else {
                    1.0
                };
                CouplingModel::OneWay {
                    va: ja.var.ok_or_else(|| {
                        format!("line {line}: one_way: '{}' closes a loop", ja.name)
                    })?,
                    vb: jb.var.ok_or_else(|| {
                        format!("line {line}: one_way: '{}' closes a loop", jb.name)
                    })?,
                    ratio: ratio * fa / fb,
                    b_angular: jb.kind.is_angular(),
                }
            }
            CouplingKind::Linear { ratio, offset } => {
                let ja = self
                    .joint_for(&c.a)
                    .ok_or_else(|| format!("line {line}: couple: no joint for '{}'", c.a))?;
                let jb = self
                    .joint_for(&c.b)
                    .ok_or_else(|| format!("line {line}: couple: no joint for '{}'", c.b))?;
                let (ja, jb) = (&self.joints[ja], &self.joints[jb]);
                let fa = if ja.kind.is_angular() {
                    180.0 / PI
                } else {
                    1.0
                };
                let fb = if jb.kind.is_angular() {
                    180.0 / PI
                } else {
                    1.0
                };
                CouplingModel::Linear {
                    va: ja.var.ok_or_else(|| {
                        format!("line {line}: couple: '{}' closes a loop", ja.name)
                    })?,
                    vb: jb.var.ok_or_else(|| {
                        format!("line {line}: couple: '{}' closes a loop", jb.name)
                    })?,
                    ratio: ratio * fa / fb,
                    offset: offset / fb,
                    b_angular: jb.kind.is_angular(),
                }
            }
            CouplingKind::Click => return crate::printed::click::resolve(self, c, a_body, b_body),
        };
        Ok(Coupling {
            name: c.name.clone(),
            kind: c.kind.clone(),
            model,
            a_body,
            b_body,
            gears,
            belt_radii,
            notes: Vec::new(),
            line,
        })
    }

    /// Box centre of the tagged (toothed) faces: exact for symmetric gears and pulleys, unlike
    /// a vertex centroid.
    fn tagged_centre(&self, b: usize) -> Vec3 {
        self.tagged_centre_of(b, "mech:")
    }

    /// Box centre of the faces whose tag starts with `prefix`, so a gear compounded with other
    /// tagged parts (a worm wheel carrying a lead screw) is measured on its own teeth.
    fn tagged_centre_of(&self, b: usize, prefix: &str) -> Vec3 {
        let m = &self.bodies[b].mesh;
        let mut bb = Aabb::empty();
        for f in &m.faces {
            if f.tags.iter().any(|t| t.starts_with(prefix)) {
                for &vi in &f.verts {
                    bb.include(m.verts[vi]);
                }
            }
        }
        if bb.is_valid() {
            bb.center()
        } else {
            self.bodies[b].aabb.center()
        }
    }

    /// Bevel gears (intersecting axes) or a worm and wheel (skew axes).
    fn resolve_crossed(
        &self,
        c: &crate::decl::CouplingDecl,
        a_body: usize,
        b_body: usize,
        ja: &Joint,
        jb: &Joint,
        z: Option<(f64, f64)>,
    ) -> Result<Coupling, String> {
        use crate::bevel::{find_tag, parse_bevel_tag, parse_worm_tag, worm_cd};
        if let Some(cpl) = crate::drives::helical::resolve(self, c, a_body, b_body, ja, jb)? {
            return Ok(cpl);
        }
        let line = c.line;
        let (da, db) = (ja.axis.normalized(), jb.axis.normalized());
        // Closest points of the two axis lines.
        let w0 = sub(ja.at, jb.at);
        let b = da.dot(db);
        let (d, e) = (da.dot(w0), db.dot(w0));
        let den = (1.0 - b * b).max(1e-12);
        let pa = add(ja.at, mul(da, (b * e - d) / den));
        let pb = add(jb.at, mul(db, (e - b * d) / den));
        let gap = sub(pb, pa).len();
        let shaft = da.dot(db).abs().clamp(-1.0, 1.0).acos().to_degrees();
        let ma = &self.bodies[a_body].mesh;
        let mb = &self.bodies[b_body].mesh;
        let (wa, wb) = (find_tag(ma, parse_worm_tag), find_tag(mb, parse_worm_tag));
        let (ga, gb) = (
            gear_tags(ma, da).first().map(|t| t.0),
            gear_tags(mb, db).first().map(|t| t.0),
        );
        let (ba, bb) = (find_tag(ma, parse_bevel_tag), find_tag(mb, parse_bevel_tag));
        let mut notes = Vec::new();
        let fmt = |x: f64| {
            format!("{:.3}", x)
                .trim_end_matches('0')
                .trim_end_matches('.')
                .to_string()
        };
        let crossed = |ea: Vec3, eb: Vec3, ka: f64, kb: f64| {
            let ua = sub(eb, mul(ea, eb.dot(ea))).normalized();
            let ub = sub(ea, mul(eb, ea.dot(eb))).normalized();
            CouplingModel::Crossed {
                a: a_body,
                b: b_body,
                ea,
                eb,
                ua,
                ub,
                ka,
                kb,
            }
        };
        let model = if wa.is_some() || wb.is_some() || gap > 0.02 * self.length_scale {
            // Worm and wheel.
            let worm_first = wa.is_some() || (wb.is_none() && ga.is_none());
            let (worm, wheel_meta, ew, eg, pw, pg, wbody, gbody) = if worm_first {
                (wa, gb, da, db, pa, pb, a_body, b_body)
            } else {
                (wb, ga, db, da, pb, pa, b_body, a_body)
            };
            let (starts, hand, module, dw) = match (worm, z) {
                (Some(w), Some((za, _))) if worm_first => (za.round() as usize, w.hand, w.m, w.d),
                (Some(w), Some((_, zb))) => (zb.round() as usize, w.hand, w.m, w.d),
                (Some(w), None) => (w.starts, w.hand, w.m, w.d),
                (None, Some((za, zb))) => {
                    let s = if worm_first { za } else { zb };
                    (s.round() as usize, 1.0, 0.0, 0.0)
                }
                (None, None) => {
                    return Err(format!(
                        "line {line}: gear_pair: '{}' and '{}' turn on skew axes; that needs a worm() and worm_wheel() pair (or pass z=(starts, teeth))",
                        c.a, c.b
                    ))
                }
            };
            let zg = match (wheel_meta, z) {
                (_, Some((za, zb))) => {
                    if worm_first {
                        zb
                    } else {
                        za
                    }
                }
                (Some(g), None) => g.z as f64,
                (None, None) => {
                    return Err(format!(
                    "line {line}: gear_pair: cannot tell the wheel's teeth; pass z=(starts, teeth)"
                ))
                }
            };
            let dvec = sub(pw, pg);
            let cd = dvec.len();
            if cd < 1e-9 {
                return Err(format!("line {line}: gear_pair: the worm and wheel axes cross; a worm needs its axis offset from the wheel"));
            }
            let dhat = mul(dvec, 1.0 / cd);
            let sigma = eg.cross(dhat).dot(ew);
            if (shaft - 90.0).abs() > 0.5 {
                notes.push(format!(
                    "ERROR worm and wheel axes are {:.1}° apart; they must be square (90°)",
                    shaft
                ));
            }
            if let Some(g) = wheel_meta {
                if module > 0.0 && (g.m - module).abs() > 1e-6 {
                    notes.push(format!(
                        "ERROR worm module {} vs wheel module {}",
                        fmt(module),
                        fmt(g.m)
                    ));
                }
            }
            if module > 0.0 && dw > 0.0 {
                let want = worm_cd(zg, module, dw);
                if (cd - want).abs() > 0.02 * module {
                    notes.push(format!(
                        "ERROR centre distance {} vs {} for this worm and wheel: move them {} {}",
                        fmt(cd),
                        fmt(want),
                        fmt((cd - want).abs()),
                        if cd > want { "closer" } else { "apart" }
                    ));
                }
                let gamma = crate::bevel::lead_angle(module, starts, dw).to_degrees();
                notes.push(format!(
                    "lead angle {:.1}° ({}); {}",
                    gamma,
                    if hand > 0.0 {
                        "right hand"
                    } else {
                        "left hand"
                    },
                    if gamma < 8.0 {
                        "self-locking in practice: the wheel cannot drive the worm"
                    } else if gamma < 15.0 {
                        "may back-drive when lubricated"
                    } else {
                        "back-drives: add a brake if the load must hold"
                    }
                ));
            }
            // The worm axis should cross the wheel's mid-plane.
            let mid = self.tagged_centre_of(gbody, crate::gears::TAG_GEAR);
            let off = sub(pw, mid).dot(eg);
            if module > 0.0 && off.abs() > 0.1 * module {
                notes.push(format!(
                    "ERROR worm axis is {} off the wheel's mid-plane (along the wheel axis)",
                    fmt(off.abs())
                ));
            }
            let mm = if module > 0.0 { module } else { 1.0 };
            let (kw, kg) = (0.5 * mm * hand * starts as f64, 0.5 * mm * sigma * zg);
            let _ = wbody;
            if worm_first {
                crossed(ew, eg, kw, kg)
            } else {
                crossed(eg, ew, kg, kw)
            }
        } else {
            // Bevel pair: axes oriented from the apex toward each gear body.
            let apex = mul(add(pa, pb), 0.5);
            let orient = |body: usize, dir: Vec3| {
                if sub(self.tagged_centre(body), apex).dot(dir) >= 0.0 {
                    dir
                } else {
                    mul(dir, -1.0)
                }
            };
            let (ea, eb) = (orient(a_body, da), orient(b_body, db));
            let (za, zb) = match (z, ba, bb) {
                (Some(z), _, _) => z,
                (None, Some(x), Some(y)) => (x.z as f64, y.z as f64),
                _ => {
                    return Err(format!(
                        "line {line}: gear_pair: '{}' and '{}' have intersecting axes; use bevel_gear() for both (or pass z=(za, zb))",
                        c.a, c.b
                    ))
                }
            };
            let shaft = ea.dot(eb).clamp(-1.0, 1.0).acos().to_degrees();
            let mut module = 1.0;
            if let (Some(x), Some(y)) = (ba, bb) {
                module = x.m;
                if (x.m - y.m).abs() > 1e-6 || (x.pa_deg - y.pa_deg).abs() > 1e-6 {
                    notes.push(format!(
                        "ERROR module/pressure angle differ: {}/{}° vs {}/{}°",
                        fmt(x.m),
                        fmt(x.pa_deg),
                        fmt(y.m),
                        fmt(y.pa_deg)
                    ));
                }
                if (x.delta_deg + y.delta_deg - shaft).abs() > 0.5 {
                    notes.push(format!(
                        "ERROR these gears were cut for a {:.1}° shaft angle but sit at {:.1}°",
                        x.delta_deg + y.delta_deg,
                        shaft
                    ));
                }
                // Each gear's cone apex must sit where the axes cross.
                for (meta, body, e, who) in [(x, a_body, ea, &c.a), (y, b_body, eb, &c.b)] {
                    let mesh = &self.bodies[body].mesh;
                    let rad = |p: &Vec3| {
                        let q = sub(*p, apex);
                        sub(q, mul(e, q.dot(e))).len()
                    };
                    let rmax = mesh.verts.iter().map(rad).fold(0.0, f64::max);
                    let tips: Vec<f64> = mesh
                        .verts
                        .iter()
                        .filter(|p| rad(p) > rmax - 1e-6 * self.length_scale)
                        .map(|p| sub(*p, apex).dot(e))
                        .collect();
                    let (want, _) = meta.outer_tip();
                    if let Some(got) =
                        (!tips.is_empty()).then(|| tips.iter().sum::<f64>() / tips.len() as f64)
                    {
                        if (got - want).abs() > 0.1 * meta.m {
                            notes.push(format!(
                                "ERROR {who}'s cone apex is {} from where the axes cross: move it {} along its axis",
                                fmt((got - want).abs()),
                                if got > want { "toward the other gear" } else { "away from the other gear" }
                            ));
                        }
                    }
                }
            }
            notes.push(format!("bevel, shaft angle {:.1}°", shaft));
            crossed(ea, eb, 0.5 * module * za, 0.5 * module * zb)
        };
        Ok(Coupling {
            name: c.name.clone(),
            kind: c.kind.clone(),
            model,
            a_body,
            b_body,
            gears: None,
            belt_radii: None,
            notes,
            line,
        })
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "one call site; the pieces are all distinct"
    )]
    fn gear_pair_meta(
        &self,
        a: usize,
        b: usize,
        ca: Vec3,
        cb: Vec3,
        n: Vec3,
        z: Option<(f64, f64)>,
        line: usize,
    ) -> Result<(GearMeta, GearMeta, bool), String> {
        let ma = &self.bodies[a].mesh;
        let mb = &self.bodies[b].mesh;
        let span_a = axial_span(ma, n);
        let span_b = axial_span(mb, n);
        let pick = |m: &PolyMesh, partner: (f64, f64)| -> Option<GearMeta> {
            gear_tags(m, n)
                .into_iter()
                .max_by(|x, y| overlap(x.1, partner).total_cmp(&overlap(y.1, partner)))
                .map(|(g, _)| g)
        };
        let ta = pick(ma, span_b);
        let tb = pick(mb, span_a);
        let d = sub(cb, ca).len();
        // Internal when one gear sits inside the other's outline.
        let r_out = |m: &PolyMesh, c: Vec3| -> f64 {
            m.verts
                .iter()
                .map(|p| {
                    let q = sub(*p, c);
                    sub(q, mul(n, q.dot(n))).len()
                })
                .fold(0.0, f64::max)
        };
        let internal = match (ta, tb) {
            (Some(x), Some(y)) => x.internal || y.internal,
            _ => {
                let (ra, rb) = (r_out(ma, ca), r_out(mb, cb));
                d + ra.min(rb) < ra.max(rb)
            }
        };
        let a_is_ring = internal && r_out(ma, ca) > r_out(mb, cb);
        let slab = |own: (f64, f64), other: (f64, f64), c: Vec3| -> Option<(f64, f64)> {
            let lo = own.0.max(other.0);
            let hi = own.1.min(other.1);
            (hi > lo).then(|| (lo - c.dot(n), hi - c.dot(n)))
        };
        let infer = |m: &PolyMesh, c: Vec3, own, other, ring: bool| -> Option<GearMeta> {
            let (zc, r) = count_teeth(m, c, n, slab(own, other, c), ring)?;
            let zf = zc as f64;
            let module = if ring {
                2.0 * r / (zf - 2.0)
            } else {
                2.0 * r / (zf + 2.0)
            };
            Some(GearMeta {
                internal: ring,
                z: zc,
                m: module,
                pa_deg: 20.0,
            })
        };
        let ga = match (z, ta) {
            (Some((za, _)), t) => GearMeta {
                internal: a_is_ring,
                z: za.round().max(1.0) as usize,
                m: t.map(|t| t.m).unwrap_or(0.0),
                pa_deg: t.map(|t| t.pa_deg).unwrap_or(20.0),
            },
            (None, Some(t)) => t,
            (None, None) => infer(ma, ca, span_a, span_b, a_is_ring).ok_or_else(|| {
                format!(
                    "line {line}: gear_pair: cannot count the teeth of '{}'; pass z=(za, zb)",
                    self.bodies[a].name
                )
            })?,
        };
        let gb = match (z, tb) {
            (Some((_, zb)), t) => GearMeta {
                internal: internal && !a_is_ring,
                z: zb.round().max(1.0) as usize,
                m: t.map(|t| t.m).unwrap_or(0.0),
                pa_deg: t.map(|t| t.pa_deg).unwrap_or(20.0),
            },
            (None, Some(t)) => t,
            (None, None) => {
                infer(mb, cb, span_b, span_a, internal && !a_is_ring).ok_or_else(|| {
                    format!(
                        "line {line}: gear_pair: cannot count the teeth of '{}'; pass z=(za, zb)",
                        self.bodies[b].name
                    )
                })?
            }
        };
        Ok((ga, gb, internal))
    }

    fn resolve_spring(&self, sd: &SpringDecl) -> Result<Spring, String> {
        let line = sd.line;
        let body = |n: &Option<String>| -> Result<Option<usize>, String> {
            n.as_deref()
                .map(|n| {
                    self.body_for(n)
                        .ok_or_else(|| format!("line {line}: '{n}' is not a part or joint"))
                })
                .transpose()
        };
        let (a, b) = (body(&sd.a)?, body(&sd.b)?);
        if a == b {
            return Err(format!("line {line}: a spring needs two different parts"));
        }
        let mat = crate::materials::find(&sd.material)
            .ok_or_else(|| format!("line {line}: unknown material '{}'", sd.material))?;
        let mm = self.unit_mm;
        let model = match &sd.shape {
            SpringShape::Zigzag {
                at_a,
                at_b,
                coils,
                width,
                normal,
            } => {
                let z = crate::compliant::Zigzag::new(*at_a, *at_b, *coils, *width, *normal)
                    .map_err(|e| format!("line {line}: {e}"))?;
                SpringModel::Linear {
                    pa: *at_a,
                    pb: *at_b,
                    l0: z.len,
                    k: z.stiffness(mm, mat.e_mpa, sd.t, sd.h),
                }
            }
            SpringShape::Spiral {
                at,
                axis,
                r_in,
                r_out,
                turns,
                start_deg,
            } => {
                let sp =
                    crate::compliant::Spiral::new(*at, *axis, *r_in, *r_out, *turns, *start_deg)
                        .map_err(|e| format!("line {line}: {e}"))?;
                SpringModel::Torsion {
                    axis: sp.e,
                    u: sp.u0,
                    k: sp.stiffness(mm, mat.e_mpa, sd.t, sd.h),
                }
            }
            SpringShape::Bistable { .. } => SpringModel::Bistable(
                crate::printed::bistable::Model::new(sd, mat, mm)
                    .map_err(|e| format!("line {line}: {e}"))?,
            ),
        };
        Ok(Spring {
            name: sd.name.clone(),
            a,
            b,
            decl: sd.clone(),
            model,
        })
    }

    /// Deflection of spring `s`: stretch in model units, or twist in radians unwrapped near
    /// `prev`.
    pub fn spring_value(&self, s: &Spring, t: &[Rigid], prev: f64) -> f64 {
        let body = |b: Option<usize>| b.map(|b| t[b]).unwrap_or(Rigid::IDENTITY);
        let (ta, tb) = (body(s.a), body(s.b));
        match &s.model {
            SpringModel::Linear { pa, pb, l0, .. } => sub(tb.apply(*pb), ta.apply(*pa)).len() - l0,
            SpringModel::Torsion { axis, u, .. } => {
                let rel = tb.inverse().then_after(&ta);
                unwrap_near(signed_angle(*u, rel.rotate(*u), *axis), prev)
            }
            SpringModel::Bistable(b) => b.value(&ta, &tb),
        }
    }

    /// Stiffness of every energy term, in N/mm or N·mm/rad, and whether it is linear.
    pub fn flex_stiffness(&self, j: &Joint) -> Option<f64> {
        let mm = self.unit_mm;
        match &j.kind {
            JointKind::Flexure(f) => {
                let mat = crate::materials::find(&f.material)?;
                Some(mat.e_mpa * f.w * mm * (f.t * mm).powi(3) / (12.0 * f.l * mm))
            }
            JointKind::BladeSlide(b) => {
                let mat = crate::materials::find(&b.material)?;
                Some(b.n as f64 * mat.e_mpa * b.w * mm * (b.t * mm).powi(3) / (b.l * mm).powi(3))
            }
            _ => None,
        }
    }

    /// Whether any spring, flexure or blade slide stores energy.
    pub fn has_energy(&self) -> bool {
        !self.springs.is_empty() || self.joints.iter().any(|j| self.flex_stiffness(j).is_some())
    }

    /// Whether gravity, forces or torques act (see `crate::loads`).
    pub fn has_loads(&self) -> bool {
        self.extras.has_potential()
    }

    /// Energy terms as residuals: stored energy (N·mm) is half their sum of squares.
    pub fn soft_residuals(&self, q: &[f64], refs: &AngleRefs, out: &mut Vec<f64>) {
        let t = self.transforms(q);
        self.soft_residuals_with(q, &t, refs, out);
    }

    /// [`Self::soft_residuals`] with the body transforms given (they may differ from
    /// `transforms(q)`: friction moves parts rigidly to measure joint reactions).
    pub fn soft_residuals_with(&self, q: &[f64], t: &[Rigid], refs: &AngleRefs, out: &mut Vec<f64>) {
        out.clear();
        let mm = self.unit_mm;
        let vals = self.joint_values(q, t);
        for (j, v) in self.joints.iter().zip(&vals) {
            if let Some(k) = self.flex_stiffness(j) {
                let d = if j.kind.is_angular() { *v } else { v * mm };
                out.push(k.sqrt() * d);
            }
        }
        let nc = self.couplings.len();
        for (si, s) in self.springs.iter().enumerate() {
            let prev = refs.get(nc + si).map(|r| r[0]).unwrap_or(0.0);
            let d = self.spring_value(s, t, prev);
            match &s.model {
                SpringModel::Linear { k, .. } => out.push(k.sqrt() * d * mm),
                SpringModel::Torsion { k, .. } => out.push(k.sqrt() * d),
                SpringModel::Bistable(b) => out.push(b.residual(d)),
            }
        }
    }

    /// Stored energy (N·mm) for joint values `vals` and spring deflections `springs`.
    pub fn energy_at(&self, vals: &[f64], springs: &[f64]) -> f64 {
        let mm = self.unit_mm;
        let mut e = 0.0;
        for (j, v) in self.joints.iter().zip(vals) {
            if let Some(k) = self.flex_stiffness(j) {
                let d = if j.kind.is_angular() { *v } else { v * mm };
                e += 0.5 * k * d * d;
            }
        }
        for (s, d) in self.springs.iter().zip(springs) {
            if let SpringModel::Bistable(b) = &s.model {
                e += b.energy(*d);
                continue;
            }
            let d = match s.model {
                SpringModel::Linear { .. } => d * mm,
                SpringModel::Torsion { .. } | SpringModel::Bistable(_) => *d,
            };
            let k = match s.model {
                SpringModel::Linear { k, .. } | SpringModel::Torsion { k, .. } => k,
                SpringModel::Bistable(_) => 0.0,
            };
            e += 0.5 * k * d * d;
        }
        e
    }

    pub fn energy(&self, q: &[f64], refs: &AngleRefs) -> f64 {
        let mut r = Vec::new();
        self.soft_residuals(q, refs, &mut r);
        0.5 * r.iter().map(|x| x * x).sum::<f64>()
    }

    /// [`Self::energy`] with the body transforms given.
    pub fn energy_with(&self, q: &[f64], t: &[Rigid], refs: &AngleRefs) -> f64 {
        let mut r = Vec::new();
        self.soft_residuals_with(q, t, refs, &mut r);
        0.5 * r.iter().map(|x| x * x).sum::<f64>()
    }

    /// Statics: with the constraints held, let undriven freedoms settle where the stored energy
    /// is least (Gauss-Newton on the energy residuals, constrained to the constraint tangent
    /// space, then projected back onto the constraints).
    fn settle(&self, q: &mut [f64], free: &[usize], refs: &AngleRefs) {
        if self.has_loads() || !self.extras.slots.is_empty() {
            return crate::loads::statics::settle(self, q, free, refs);
        }
        if free.is_empty() || !self.has_energy() {
            return;
        }
        // Hard stops: an undriven joint with a range rests against its end instead of passing
        // it. Variables that reach a stop are held there for the rest of this settle.
        let bound = |v: usize| -> Option<(f64, f64)> {
            let j = &self.joints[self.var_joint[v]];
            (j.var == Some(v) && j.kind.dofs() == 1)
                .then_some(j.range)
                .flatten()
        };
        let mut free: Vec<usize> = free.to_vec();
        let mut hard = Vec::new();
        let mut soft = Vec::new();
        self.soft_residuals(q, refs, &mut soft);
        let mut v = 0.5 * soft.iter().map(|x| x * x).sum::<f64>();
        for _ in 0..40 {
            self.residuals(q, refs, &mut hard);
            if free.is_empty() {
                return;
            }
            let jh = self.jacobian(q, refs, &free, &hard);
            let js = self.soft_jacobian(q, refs, &free, &soft);
            let (n, mrow) = (free.len(), hard.len());
            let dim = n + mrow;
            let mut a = vec![vec![0.0; dim]; dim];
            let mut rhs = vec![0.0; dim];
            let mut trace = 0.0;
            for (row, si) in js.iter().zip(&soft) {
                for i in 0..n {
                    rhs[i] -= row[i] * si;
                    for k in 0..n {
                        a[i][k] += row[i] * row[k];
                    }
                }
            }
            for (i, row) in a.iter().enumerate().take(n) {
                trace += row[i];
            }
            if trace <= 0.0 {
                return;
            }
            for (i, row) in a.iter_mut().enumerate().take(n) {
                row[i] += 1e-9 * trace / n as f64;
            }
            for (r, row) in jh.iter().enumerate() {
                for i in 0..n {
                    a[n + r][i] = row[i];
                    a[i][n + r] = row[i];
                }
                a[n + r][n + r] = -1e-12 * trace / n as f64;
                rhs[n + r] = -hard[r];
            }
            let Some(sol) = solve_linear(a, rhs) else {
                return;
            };
            let step = &sol[..n];
            let size = step
                .iter()
                .zip(&free)
                .map(|(d, &var)| d.abs() / self.step_size(var))
                .fold(0.0, f64::max);
            if size < 10.0 {
                return;
            }
            let mut alpha = 1.0;
            let mut moved = false;
            for _ in 0..8 {
                let mut trial = q.to_vec();
                for (k, &var) in free.iter().enumerate() {
                    trial[var] += alpha * step[k];
                }
                let mut held = Vec::new();
                for &var in &free {
                    if let Some((lo, hi)) = bound(var) {
                        if trial[var] < lo || trial[var] > hi {
                            trial[var] = trial[var].clamp(lo, hi);
                            held.push(var);
                        }
                    }
                }
                let rest: Vec<usize> = free.iter().copied().filter(|v| !held.contains(v)).collect();
                if self.solve(&mut trial, &rest, refs).is_ok() {
                    let mut st = Vec::new();
                    self.soft_residuals(&trial, refs, &mut st);
                    let vt = 0.5 * st.iter().map(|x| x * x).sum::<f64>();
                    if vt < v - 1e-12 * v.abs().max(1e-12) {
                        q.copy_from_slice(&trial);
                        soft = st;
                        v = vt;
                        moved = true;
                        free = rest;
                        break;
                    }
                }
                alpha *= 0.5;
            }
            if !moved {
                return;
            }
        }
    }

    pub(crate) fn soft_jacobian(
        &self,
        q: &[f64],
        refs: &AngleRefs,
        cols: &[usize],
        r0: &[f64],
    ) -> Vec<Vec<f64>> {
        let mut jac = vec![vec![0.0; cols.len()]; r0.len()];
        let mut qq = q.to_vec();
        let mut rp = Vec::new();
        let mut rm = Vec::new();
        for (ci, &v) in cols.iter().enumerate() {
            let h = self.step_size(v);
            qq[v] = q[v] + h;
            self.soft_residuals(&qq, refs, &mut rp);
            qq[v] = q[v] - h;
            self.soft_residuals(&qq, refs, &mut rm);
            qq[v] = q[v];
            for (row, (a, b)) in jac.iter_mut().zip(rp.iter().zip(&rm)) {
                row[ci] = (a - b) / (2.0 * h);
            }
        }
        jac
    }

    /// Unwrapped spring deflections along a sequence of poses.
    pub fn spring_values_along<'a>(
        &self,
        qs: impl IntoIterator<Item = &'a [f64]>,
    ) -> Vec<Vec<f64>> {
        let mut prev = vec![0.0; self.springs.len()];
        qs.into_iter()
            .map(|q| {
                let t = self.transforms(q);
                let cur: Vec<f64> = self
                    .springs
                    .iter()
                    .zip(&prev)
                    .map(|(s, p)| self.spring_value(s, &t, *p))
                    .collect();
                prev.clone_from(&cur);
                cur
            })
            .collect()
    }

    /// World transform of every body for joint variables `q`.
    pub fn transforms(&self, q: &[f64]) -> Vec<Rigid> {
        let mut t = vec![Rigid::IDENTITY; self.bodies.len()];
        for &ji in &self.order {
            let j = &self.joints[ji];
            let m = j.motion(q);
            let tp = j.parent.map(|p| t[p]).unwrap_or(Rigid::IDENTITY);
            if j.reversed {
                if let Some(p) = j.parent {
                    t[p] = t[j.child].then_after(&m.inverse());
                }
            } else {
                t[j.child] = tp.then_after(&m);
            }
        }
        t
    }

    /// Joint value of every joint (tree joints read `q`, loop joints are measured).
    pub fn joint_values(&self, q: &[f64], t: &[Rigid]) -> Vec<f64> {
        self.joints
            .iter()
            .map(|j| match j.var {
                Some(v) if matches!(j.kind, JointKind::Ball) => {
                    Vec3::new(q[v], q[v + 1], q[v + 2]).len()
                }
                Some(v) => q[v],
                None => {
                    let tp = j.parent.map(|p| t[p]).unwrap_or(Rigid::IDENTITY);
                    let rel = tp.inverse().then_after(&t[j.child]);
                    match j.kind {
                        JointKind::Revolute
                        | JointKind::Flexure(_)
                        | JointKind::Universal { .. }
                        | JointKind::Cylindrical => {
                            let u = perpendicular(j.axis);
                            signed_angle(u, rel.rotate(u), j.axis)
                        }
                        JointKind::Ball => {
                            let tr = rel.r[0][0] + rel.r[1][1] + rel.r[2][2];
                            ((tr - 1.0) * 0.5).clamp(-1.0, 1.0).acos()
                        }
                        JointKind::Slider | JointKind::BladeSlide(_) => rel.t.dot(j.axis),
                        JointKind::Fixed => 0.0,
                    }
                }
            })
            .collect()
    }

    pub(crate) fn coupling_angles(&self, c: &CouplingModel, t: &[Rigid], prev: &[f64; 3]) -> [f64; 3] {
        if let CouplingModel::Rolling {
            a, b, ca, cb, n, ..
        } = c
        {
            let u = perpendicular(*n);
            let ta = t[*a];
            let tb = t[*b];
            let th_a = unwrap_near(signed_angle(u, ta.rotate(u), *n), prev[0]);
            let th_b = unwrap_near(signed_angle(u, tb.rotate(u), *n), prev[1]);
            let d0 = sub(*cb, *ca);
            let d1 = sub(tb.apply(*cb), ta.apply(*ca));
            let th_c = if d1.len() > 1e-12 {
                unwrap_near(signed_angle(d0, d1, *n), prev[2])
            } else {
                prev[2]
            };
            [th_a, th_b, th_c]
        } else if let CouplingModel::Crossed {
            a,
            b,
            ea,
            eb,
            ua,
            ub,
            ..
        } = c
        {
            let (ta, tb) = (t[*a], t[*b]);
            let (na, nb) = (ta.rotate(*ea), tb.rotate(*eb));
            let spin = |n: Vec3, other: Vec3, u: Vec3, tr: &Rigid, prev: f64| {
                let w = sub(other, mul(n, other.dot(n)));
                if w.len() < 1e-12 {
                    prev
                } else {
                    unwrap_near(signed_angle(w, tr.rotate(u), n), prev)
                }
            };
            [
                spin(na, nb, *ua, &ta, prev[0]),
                spin(nb, na, *ub, &tb, prev[1]),
                0.0,
            ]
        } else if let CouplingModel::Click(k) = c {
            [k.input(t, prev[0]), 0.0, 0.0]
        } else {
            [0.0; 3]
        }
    }

    pub fn coupling_refs(&self, q: &[f64], prev: &AngleRefs) -> AngleRefs {
        let t = self.transforms(q);
        let nc = self.couplings.len();
        let mut out: AngleRefs = self
            .couplings
            .iter()
            .zip(prev)
            .map(|(c, p)| match &c.model {
                CouplingModel::OneWay { va, .. } => [q[*va], p[1] + (q[*va] - p[0]).max(0.0), 0.0],
                m => self.coupling_angles(m, &t, p),
            })
            .collect();
        for (si, s) in self.springs.iter().enumerate() {
            let p = prev.get(nc + si).map(|r| r[0]).unwrap_or(0.0);
            let th = match s.model {
                SpringModel::Torsion { .. } => self.spring_value(s, &t, p),
                SpringModel::Linear { .. } | SpringModel::Bistable(_) => 0.0,
            };
            out.push([th, 0.0, 0.0]);
        }
        crate::loads::contact::push_refs(self, q, prev, &mut out);
        out
    }

    pub(crate) fn empty_refs(&self) -> AngleRefs {
        let mut r = vec![[0.0; 3]; self.couplings.len() + self.springs.len()];
        r.extend(self.extras.rest_refs());
        r
    }

    /// Constraint residuals (all in length units).
    pub fn residuals(&self, q: &[f64], refs: &AngleRefs, out: &mut Vec<f64>) {
        let t = self.transforms(q);
        self.residuals_with(q, &t, refs, out);
    }

    /// [`Self::residuals`] with the body transforms given (they may differ from
    /// `transforms(q)`: friction moves parts rigidly to measure joint reactions).
    pub fn residuals_with(&self, q: &[f64], t: &[Rigid], refs: &AngleRefs, out: &mut Vec<f64>) {
        out.clear();
        let l = self.length_scale;
        for &ji in &self.loops {
            let j = &self.joints[ji];
            let tp = j.parent.map(|p| t[p]).unwrap_or(Rigid::IDENTITY);
            let tc = t[j.child];
            let rot_err = || {
                let m = mat_mul(&transpose(&tp.r), &tc.r);
                [
                    0.5 * l * (m[2][1] - m[1][2]),
                    0.5 * l * (m[0][2] - m[2][0]),
                    0.5 * l * (m[1][0] - m[0][1]),
                ]
            };
            match j.kind {
                JointKind::Revolute | JointKind::Flexure(_) => {
                    let d = sub(tp.apply(j.at), tc.apply(j.at));
                    let x = mul(tp.rotate(j.axis).cross(tc.rotate(j.axis)), l);
                    out.extend([d.x, d.y, d.z, x.x, x.y, x.z]);
                }
                JointKind::Slider | JointKind::BladeSlide(_) => {
                    out.extend(rot_err());
                    let d = sub(tc.apply(j.at), tp.apply(j.at));
                    let x = d.cross(tp.rotate(j.axis));
                    out.extend([x.x, x.y, x.z]);
                }
                JointKind::Fixed => {
                    out.extend(rot_err());
                    let d = sub(tp.apply(j.at), tc.apply(j.at));
                    out.extend([d.x, d.y, d.z]);
                }
                JointKind::Ball => {
                    let d = sub(tp.apply(j.at), tc.apply(j.at));
                    out.extend([d.x, d.y, d.z]);
                }
                JointKind::Universal { axis2 } => {
                    let d = sub(tp.apply(j.at), tc.apply(j.at));
                    out.extend([d.x, d.y, d.z, l * tp.rotate(j.axis).dot(tc.rotate(axis2))]);
                }
                JointKind::Cylindrical => {
                    let x = mul(tp.rotate(j.axis).cross(tc.rotate(j.axis)), l);
                    let d = sub(tc.apply(j.at), tp.apply(j.at));
                    let y = d.cross(tp.rotate(j.axis));
                    out.extend([x.x, x.y, x.z, y.x, y.y, y.z]);
                }
            }
        }
        for (c, prev) in self.couplings.iter().zip(refs) {
            match &c.model {
                CouplingModel::Rolling { ra, rb, s, .. } => {
                    let [a, b, cc] = self.coupling_angles(&c.model, t, prev);
                    out.push(ra * (a - cc) + s * rb * (b - cc));
                }
                CouplingModel::Crossed { ka, kb, .. } => {
                    let [a, b, _] = self.coupling_angles(&c.model, t, prev);
                    out.push(ka * a + kb * b);
                }
                CouplingModel::Table {
                    va,
                    vb,
                    table,
                    scale,
                    b_angular,
                } => {
                    let r = q[*vb] - scale * table.eval(q[*va]);
                    out.push(if *b_angular { r * l } else { r });
                }
                CouplingModel::OneWay {
                    va,
                    vb,
                    ratio,
                    b_angular,
                } => {
                    let fwd = prev[1] + (q[*va] - prev[0]).max(0.0);
                    let r = q[*vb] - ratio * fwd;
                    out.push(if *b_angular { r * l } else { r });
                }
                CouplingModel::Linear {
                    va,
                    vb,
                    ratio,
                    offset,
                    b_angular,
                } => {
                    let r = q[*vb] - ratio * q[*va] - offset;
                    out.push(if *b_angular { r * l } else { r });
                }
                CouplingModel::Click(k) => out.push(k.residual(q, t, prev[0]) * l),
            }
        }
        crate::loads::contact::residuals(self, q, t, refs, out);
    }

    pub(crate) fn step_size(&self, var: usize) -> f64 {
        if self.var_angular[var] {
            1e-7
        } else {
            1e-7 * self.length_scale
        }
    }

    /// Numeric Jacobian of the residuals over `cols`.
    pub(crate) fn jacobian(&self, q: &[f64], refs: &AngleRefs, cols: &[usize], r0: &[f64]) -> Vec<Vec<f64>> {
        let mut jac = vec![vec![0.0; cols.len()]; r0.len()];
        let mut qq = q.to_vec();
        let mut rp = Vec::new();
        let mut rm = Vec::new();
        for (ci, &v) in cols.iter().enumerate() {
            let h = self.step_size(v);
            qq[v] = q[v] + h;
            self.residuals(&qq, refs, &mut rp);
            qq[v] = q[v] - h;
            self.residuals(&qq, refs, &mut rm);
            qq[v] = q[v];
            for (row, (a, b)) in jac.iter_mut().zip(rp.iter().zip(&rm)) {
                row[ci] = (a - b) / (2.0 * h);
            }
        }
        jac
    }

    /// Solve the undriven variables in place. Returns the final max residual.
    pub fn solve(&self, q: &mut [f64], free: &[usize], refs: &AngleRefs) -> Result<f64, f64> {
        let tol = 1e-8 * self.length_scale;
        let mut r = Vec::new();
        self.residuals(q, refs, &mut r);
        let norm = |r: &[f64]| r.iter().map(|x| x * x).sum::<f64>().sqrt();
        let maxabs = |r: &[f64]| r.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        if r.is_empty() || free.is_empty() {
            let m = maxabs(&r);
            return if m <= tol { Ok(m) } else { Err(m) };
        }
        let mut lambda = 1e-3;
        let mut cur = norm(&r);
        for _ in 0..200 {
            if maxabs(&r) <= tol {
                return Ok(maxabs(&r));
            }
            let jac = self.jacobian(q, refs, free, &r);
            let n = free.len();
            let mut jtj = vec![vec![0.0; n]; n];
            let mut jtr = vec![0.0; n];
            for (row, ri) in jac.iter().zip(&r) {
                for i in 0..n {
                    jtr[i] += row[i] * ri;
                    for k in 0..n {
                        jtj[i][k] += row[i] * row[k];
                    }
                }
            }
            hold_idle_columns(&mut jtj, &mut jtr);
            let trace: f64 = (0..n).map(|i| jtj[i][i]).sum::<f64>().max(1e-30);
            let mut improved = false;
            for _ in 0..12 {
                let mut a = jtj.clone();
                for (i, row) in a.iter_mut().enumerate() {
                    row[i] += lambda * jtj[i][i] + 1e-12 * trace / n as f64;
                }
                let Some(delta) = solve_linear(a, jtr.iter().map(|x| -x).collect()) else {
                    lambda *= 10.0;
                    continue;
                };
                let mut trial = q.to_vec();
                for (k, &v) in free.iter().enumerate() {
                    trial[v] += delta[k];
                }
                let mut rt = Vec::new();
                self.residuals(&trial, refs, &mut rt);
                let nt = norm(&rt);
                if nt < cur {
                    q.copy_from_slice(&trial);
                    r = rt;
                    cur = nt;
                    lambda = (lambda / 4.0).max(1e-12);
                    improved = true;
                    break;
                }
                lambda *= 6.0;
            }
            if !improved {
                break;
            }
        }
        let m = maxabs(&r);
        if m <= tol {
            Ok(m)
        } else {
            Err(m)
        }
    }

    pub fn free_vars(&self) -> Vec<usize> {
        (0..self.nvar)
            .filter(|v| !self.drives.iter().any(|d| d.var == *v))
            .collect()
    }

    /// Degrees of freedom at the modelled pose: variables minus the rank of the constraints.
    pub fn mobility(&self) -> (usize, usize) {
        let q = vec![0.0; self.nvar];
        let refs = self.empty_refs();
        let mut r = Vec::new();
        self.residuals(&q, &refs, &mut r);
        let cols: Vec<usize> = (0..self.nvar).collect();
        let jac = self.jacobian(&q, &refs, &cols, &r);
        let rank = matrix_rank(jac, 1e-6);
        (self.nvar.saturating_sub(rank), rank)
    }
}

/// Variables the residuals do not depend on (a part spinning about a pin on its own axis) have a
/// Jacobian column of rounding noise only; left in, the noise steers them hundreds of turns.
/// Hold them: zero their row and column (a large diagonal) so the step leaves them where they are.
fn hold_idle_columns(jtj: &mut [Vec<f64>], jtr: &mut [f64]) {
    let n = jtr.len();
    let big = (0..n).fold(0.0f64, |a, i| a.max(jtj[i][i]));
    for i in 0..n {
        if big > 0.0 && jtj[i][i] < 1e-14 * big {
            for k in 0..n {
                jtj[i][k] = 0.0;
                jtj[k][i] = 0.0;
            }
            jtj[i][i] = big;
            jtr[i] = 0.0;
        }
    }
}

/// Gaussian elimination with partial pivoting.
pub fn solve_linear(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let piv = (col..n).max_by(|&i, &k| a[i][col].abs().total_cmp(&a[k][col].abs()))?;
        if a[piv][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, piv);
        b.swap(col, piv);
        for row in col + 1..n {
            let f = a[row][col] / a[col][col];
            if f != 0.0 {
                for k in col..n {
                    a[row][k] -= f * a[col][k];
                }
                b[row] -= f * b[col];
            }
        }
    }
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let s: f64 = (i + 1..n).map(|k| a[i][k] * x[k]).sum();
        x[i] = (b[i] - s) / a[i][i];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

pub fn matrix_rank(mut a: Vec<Vec<f64>>, rel_tol: f64) -> usize {
    let rows = a.len();
    if rows == 0 {
        return 0;
    }
    let cols = a[0].len();
    let scale = a.iter().flatten().fold(0.0f64, |m, x| m.max(x.abs()));
    if scale == 0.0 {
        return 0;
    }
    let tol = rel_tol * scale;
    let mut rank = 0;
    for col in 0..cols {
        if rank == rows {
            break;
        }
        let piv = (rank..rows).max_by(|&i, &k| a[i][col].abs().total_cmp(&a[k][col].abs()));
        let Some(piv) = piv else { break };
        if a[piv][col].abs() <= tol {
            continue;
        }
        a.swap(rank, piv);
        for row in 0..rows {
            if row != rank {
                let f = a[row][col] / a[rank][col];
                if f != 0.0 {
                    for k in col..cols {
                        a[row][k] -= f * a[rank][k];
                    }
                }
            }
        }
        rank += 1;
    }
    rank
}

/// One solved pose along the drive path.
#[derive(Debug, Clone)]
pub struct Frame {
    /// Position along the drive path, 0..1.
    pub s: f64,
    pub q: Vec<f64>,
    pub residual: f64,
}

#[derive(Debug, Clone, Default)]
pub struct Run {
    pub frames: Vec<Frame>,
    /// Drive path position where the solver could not continue, and the residual there.
    pub bind: Option<(f64, f64)>,
    /// Residual of the modelled pose before solving (non-zero when a loop doesn't close).
    pub rest_residual: f64,
    pub assembled_at_rest: bool,
    /// Angle refs (coupling, spring and engagement state) after each frame.
    pub refs: Vec<AngleRefs>,
}

impl Mechanism {
    pub(crate) fn drive_values(&self, s: f64) -> Vec<f64> {
        self.drives.iter().map(|d| d.value(s)).collect()
    }

    fn max_angle_jump(&self, a: &AngleRefs, b: &AngleRefs) -> f64 {
        // Engagement states (after couplings and springs) jump by design.
        a.iter()
            .zip(b)
            .take(self.couplings.len() + self.springs.len())
            .flat_map(|(x, y)| (0..3).map(move |i| (x[i] - y[i]).abs()))
            .fold(0.0, f64::max)
    }

    /// Advance from the drive values in `q` to `target`, subdividing when needed.
    fn advance(
        &self,
        q: &mut Vec<f64>,
        refs: &mut AngleRefs,
        from: &[f64],
        target: &[f64],
        depth: u32,
    ) -> Result<f64, f64> {
        let free = self.free_vars();
        let mut trial = q.clone();
        for (d, val) in self.drives.iter().zip(target) {
            trial[d.var] = *val;
        }
        // Linear warm start for coupled variables is left to the solver.
        let mut res = self.solve(&mut trial, &free, refs);
        if res.is_ok() {
            self.settle(&mut trial, &free, refs);
        }
        let mut new_refs = self.coupling_refs(&trial, refs);
        if res.is_ok() && crate::loads::contact::engagement_changed(self, refs, &new_refs) {
            // An engagement window opened or closed: solve the pose again in its new state.
            res = self.solve(&mut trial, &free, &new_refs);
            if res.is_ok() {
                self.settle(&mut trial, &free, &new_refs);
            }
            new_refs = self.coupling_refs(&trial, &new_refs);
        }
        let jump = self.max_angle_jump(refs, &new_refs);
        match res {
            Ok(r) if jump < 1.2 => {
                *q = trial;
                *refs = new_refs;
                Ok(r)
            }
            other => {
                if depth >= 10 {
                    return Err(match other {
                        Ok(r) | Err(r) => r,
                    });
                }
                let mid: Vec<f64> = from
                    .iter()
                    .zip(target)
                    .map(|(a, b)| 0.5 * (a + b))
                    .collect();
                self.advance(q, refs, from, &mid, depth + 1)?;
                self.advance(q, refs, &mid, target, depth + 1)
            }
        }
    }

    /// Walk the drives from their low to high values, recording `samples + 1` poses.
    pub fn run(&self, samples: usize) -> Run {
        let samples = samples.max(1);
        let mut q = vec![0.0; self.nvar];
        let mut refs = self.empty_refs();
        let mut r = Vec::new();
        self.residuals(&q, &refs, &mut r);
        let rest_residual = r.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        let mut out = Run {
            rest_residual,
            ..Default::default()
        };
        let free = self.free_vars();
        out.assembled_at_rest = match self.solve(&mut q, &free, &refs) {
            Ok(_) => {
                self.settle(&mut q, &free, &refs);
                true
            }
            Err(res) => {
                out.bind = Some((0.0, res));
                false
            }
        };
        if !out.assembled_at_rest {
            return out;
        }
        refs = self.coupling_refs(&q, &refs);
        // Pre-roll from the modelled pose (drives at 0) to the start of the path, in small steps.
        let zero: Vec<f64> = vec![0.0; self.drives.len()];
        let start = self.drive_values(0.0);
        let pre_steps = self.steps_between(&zero, &start);
        let mut cur = zero;
        for k in 1..=pre_steps {
            let t: Vec<f64> = zero_lerp(&start, k as f64 / pre_steps as f64);
            if let Err(res) = self.advance(&mut q, &mut refs, &cur, &t, 0) {
                out.bind = Some((0.0, res));
                return out;
            }
            cur = t;
        }
        out.frames.push(Frame {
            s: 0.0,
            q: q.clone(),
            residual: 0.0,
        });
        out.refs.push(refs.clone());
        for k in 1..=samples {
            let s = k as f64 / samples as f64;
            let target = self.drive_values(s);
            let n = self.steps_between(&cur, &target);
            let mut ok = true;
            let mut last = 0.0;
            for i in 1..=n {
                let t: Vec<f64> = cur
                    .iter()
                    .zip(&target)
                    .map(|(a, b)| a + (b - a) * i as f64 / n as f64)
                    .collect();
                let from: Vec<f64> = cur
                    .iter()
                    .zip(&target)
                    .map(|(a, b)| a + (b - a) * (i - 1) as f64 / n as f64)
                    .collect();
                match self.advance(&mut q, &mut refs, &from, &t, 0) {
                    Ok(res) => last = res,
                    Err(res) => {
                        let s_fail =
                            (k as f64 - 1.0 + (i as f64 - 1.0) / n as f64) / samples as f64;
                        out.bind = Some((s_fail, res));
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                break;
            }
            cur = target;
            out.frames.push(Frame {
                s,
                q: q.clone(),
                residual: last,
            });
            out.refs.push(refs.clone());
        }
        out
    }

    /// Solve the pose with the drives moved from their values in `q` to `target`, starting from
    /// the solved pose `q` with its angle refs. `None` when the mechanism binds on the way.
    pub fn move_drives(
        &self,
        q: &[f64],
        refs: &AngleRefs,
        from: &[f64],
        target: &[f64],
    ) -> Option<(Vec<f64>, AngleRefs)> {
        let mut q = q.to_vec();
        let mut refs = refs.clone();
        let n = self.steps_between(from, target);
        for i in 1..=n {
            let lerp = |k: usize| -> Vec<f64> {
                from.iter()
                    .zip(target)
                    .map(|(a, b)| a + (b - a) * k as f64 / n as f64)
                    .collect()
            };
            self.advance(&mut q, &mut refs, &lerp(i - 1), &lerp(i), 0)
                .ok()?;
        }
        Some((q, refs))
    }

    /// The pose at path position `s`, continuing from a solved pose (`q`, `refs`).
    pub fn pose_at(&self, q: &[f64], refs: &AngleRefs, s: f64) -> Option<(Vec<f64>, AngleRefs)> {
        let from: Vec<f64> = self.drives.iter().map(|d| q[d.var]).collect();
        self.move_drives(q, refs, &from, &self.drive_values(s.clamp(0.0, 1.0)))
    }

    fn steps_between(&self, a: &[f64], b: &[f64]) -> usize {
        let mut n = 1usize;
        for (d, (x, y)) in self.drives.iter().zip(a.iter().zip(b)) {
            let j = &self.joints[d.joint];
            let span = (y - x).abs();
            let per = if j.kind.is_angular() {
                4f64.to_radians()
            } else {
                0.02 * self.length_scale
            };
            n = n.max((span / per).ceil() as usize);
        }
        n.clamp(1, 2000)
    }

    /// Body name → index.
    pub fn names(&self) -> BTreeMap<&str, usize> {
        self.bodies
            .iter()
            .enumerate()
            .map(|(i, b)| (b.name.as_str(), i))
            .collect()
    }
}

fn zero_lerp(b: &[f64], t: f64) -> Vec<f64> {
    b.iter().map(|x| x * t).collect()
}
