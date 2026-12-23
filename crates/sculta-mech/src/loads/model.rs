//! What a script declares about loads, contacts and engagement windows, and the same resolved
//! against the mechanism's bodies, joints and solver variables.

use crate::loads::band::{Band, BandDecl, BandSet};
use crate::loads::contact::SlotPath;
use crate::mechanism::Mechanism;
use crate::rigid::{add, mul, sub};
use sculta_core::math::Vec3;
use sculta_core::PolyMesh;
use std::f64::consts::PI;

/// Default sparse infill (fraction of the interior) for printed parts.
pub const INFILL: f64 = 0.2;
/// Default solid shell (perimeters, top and bottom layers), mm.
pub const WALLS_MM: f64 = 1.2;

#[derive(Debug, Clone)]
pub struct GravityDecl {
    /// m/s².
    pub g: f64,
    pub dir: Vec3,
    pub material: String,
    pub infill: f64,
    /// Model units.
    pub walls: f64,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub struct MassDecl {
    pub part: String,
    pub grams: Option<f64>,
    pub material: Option<String>,
    pub infill: Option<f64>,
    pub walls: Option<f64>,
    pub com: Option<Vec3>,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub struct ForceDecl {
    pub name: String,
    pub part: String,
    /// Newtons.
    pub force: Vec3,
    pub at: Option<Vec3>,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub struct TorqueDecl {
    pub name: String,
    pub joint: String,
    /// N·mm on an angular joint, N along a slider.
    pub value: f64,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub enum PathDecl {
    Polyline(Vec<Vec3>),
    /// About `centre`, through the pin point, from `from_deg` to `to_deg` (measured about the
    /// slot's axis from +X, or from the axis's first perpendicular when it is not Z).
    Arc {
        centre: Vec3,
        from_deg: f64,
        to_deg: f64,
    },
}

#[derive(Debug, Clone)]
pub struct SlotDecl {
    pub name: String,
    pub pin: String,
    pub slotted: String,
    pub at: Vec3,
    pub path: PathDecl,
    pub axis: Vec3,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub struct EngageDecl {
    pub name: String,
    pub a: String,
    pub b: String,
    pub by: String,
    /// User units of the `by` joint.
    pub lo: f64,
    pub hi: f64,
    pub ratio: f64,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub struct AdvantageDecl {
    pub name: String,
    pub input: String,
    pub output: String,
    pub arm: Option<f64>,
    pub out_arm: Option<f64>,
    pub hand: Option<f64>,
    pub line: usize,
}

/// Everything this module's functions declared while the script ran.
#[derive(Debug, Clone, Default)]
pub struct LoadDecls {
    pub gravity: Option<GravityDecl>,
    pub masses: Vec<MassDecl>,
    pub forces: Vec<ForceDecl>,
    pub torques: Vec<TorqueDecl>,
    pub bands: Vec<BandDecl>,
    pub slots: Vec<SlotDecl>,
    pub engages: Vec<EngageDecl>,
    pub advantages: Vec<AdvantageDecl>,
}

#[derive(Debug, Clone, Copy)]
pub struct Gravity {
    /// m/s².
    pub g: f64,
    /// Unit direction.
    pub dir: Vec3,
}

/// Mass of one moving body.
#[derive(Debug, Clone)]
pub struct BodyMass {
    pub body: usize,
    pub kg: f64,
    /// Centre of mass in the modelled pose.
    pub com: Vec3,
    /// How the mass was found, for the report ("pla, 46% solid", "given").
    pub how: String,
}

#[derive(Debug, Clone)]
pub struct Force {
    pub name: String,
    pub body: usize,
    pub at: Vec3,
    /// Newtons, fixed in the world.
    pub force: Vec3,
}

#[derive(Debug, Clone)]
pub struct Torque {
    pub name: String,
    pub joint: usize,
    pub var: usize,
    /// N·mm (angular) or N (linear).
    pub value: f64,
    pub angular: bool,
}

/// A pin on one body riding a slot (a curve) on another. The pin's position along the slot is
/// an extra solver variable: `s = s0 + q[var]` in model units from the slot's start.
#[derive(Debug, Clone)]
pub struct Slot {
    pub name: String,
    pub pin: usize,
    pub slotted: usize,
    pub at: Vec3,
    pub path: SlotPath,
    pub axis: Vec3,
    pub var: usize,
    pub s0: f64,
}

/// `q_b = ratio * q_a + offset` while the `by` joint is inside `lo..hi`; the offset is taken
/// when it enters. Its state rides in the angle refs: `[engaged, offset, 0]`.
#[derive(Debug, Clone)]
pub struct Engage {
    pub name: String,
    pub a: usize,
    pub b: usize,
    pub by: usize,
    pub va: usize,
    pub vb: usize,
    pub vw: usize,
    /// Internal units of the `by` joint.
    pub lo: f64,
    pub hi: f64,
    /// Internal units (b per a).
    pub ratio: f64,
    pub b_angular: bool,
}

#[derive(Debug, Clone)]
pub struct Advantage {
    pub name: String,
    pub input: usize,
    pub output: usize,
    /// Lever arm of the input (model units) when it turns; 1 when it slides.
    pub arm: f64,
    pub out_arm: f64,
    /// Hand (input) force, N.
    pub hand: Option<f64>,
}

/// Loads, contacts and engagement windows of a resolved mechanism.
#[derive(Debug, Clone, Default)]
pub struct Extras {
    pub gravity: Option<Gravity>,
    pub masses: Vec<BodyMass>,
    pub forces: Vec<Force>,
    pub torques: Vec<Torque>,
    pub bands: Vec<Band>,
    pub slots: Vec<Slot>,
    pub engages: Vec<Engage>,
    pub advantages: Vec<Advantage>,
    /// Where this module's entries start in the angle refs (after couplings and springs).
    pub ref_base: usize,
    /// Default material description for the gravity line.
    pub print_note: String,
}

impl Extras {
    /// Whether gravity, forces, torques or rubber bands add to the potential.
    pub fn has_potential(&self) -> bool {
        self.gravity.is_some()
            || !self.forces.is_empty()
            || !self.torques.is_empty()
            || !self.bands.is_empty()
    }

    /// Angle refs of this module's entries in the modelled pose.
    pub fn rest_refs(&self) -> Vec<[f64; 3]> {
        self.engages
            .iter()
            .map(|e| [f64::from(u8::from(e.lo <= 0.0 && 0.0 <= e.hi)), 0.0, 0.0])
            .collect()
    }
}

/// Volume, centre of mass (uniform density) and surface area of a closed mesh.
pub fn mass_props(mesh: &PolyMesh) -> (f64, Vec3, f64) {
    let o = mesh.verts.first().copied().unwrap_or(Vec3::ZERO);
    let (mut v6, mut acc, mut area) = (0.0, Vec3::ZERO, 0.0);
    for fi in 0..mesh.faces.len() {
        for [a, b, c] in mesh.triangulate_face(fi) {
            let (pa, pb, pc) = (
                sub(mesh.verts[a], o),
                sub(mesh.verts[b], o),
                sub(mesh.verts[c], o),
            );
            let d = pa.dot(pb.cross(pc));
            v6 += d;
            acc = add(acc, mul(add(add(pa, pb), pc), d));
            area += 0.5 * sub(pb, pa).cross(sub(pc, pa)).len();
        }
    }
    if v6.abs() < 1e-300 {
        return (0.0, mesh.aabb().center(), area);
    }
    (v6.abs() / 6.0, add(o, mul(acc, 1.0 / (4.0 * v6))), area)
}

/// Fraction of a printed part that is plastic: a solid shell `walls` thick over the surface,
/// `infill` of what is inside it. Lengths in mm.
pub fn printed_fill(volume_mm3: f64, area_mm2: f64, walls_mm: f64, infill: f64) -> f64 {
    if volume_mm3 <= 0.0 {
        return 1.0;
    }
    let shell = (area_mm2 * walls_mm).min(volume_mm3);
    ((shell + infill * (volume_mm3 - shell)) / volume_mm3).clamp(0.0, 1.0)
}

fn body_of(m: &Mechanism, name: &str) -> Option<usize> {
    m.bodies
        .iter()
        .position(|b| b.name == name)
        .or_else(|| m.joints.iter().find(|j| j.name == name).map(|j| j.child))
}

fn fmt(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.to_string()
    }
}

/// Resolve this module's declarations against a mechanism whose joints, couplings and springs
/// are already resolved. Pin-in-slot contacts add one solver variable each.
pub fn attach(m: &mut Mechanism, d: &LoadDecls) -> Result<(), String> {
    let mm = m.unit_mm;
    let mut x = Extras {
        ref_base: m.couplings.len() + m.springs.len(),
        ..Default::default()
    };
    let mut warnings = Vec::new();
    let moving: Vec<bool> = (0..m.bodies.len())
        .map(|b| m.joints.iter().any(|j| j.child == b))
        .collect();
    for md in &d.masses {
        if body_of(m, &md.part).is_none() {
            return Err(format!(
                "line {}: mass: '{}' is not a part in the final scene",
                md.line, md.part
            ));
        }
    }
    // Masses: every moving body when gravity is on; bodies named in force(at=default) too.
    let mass_of = |b: usize, gd: Option<&GravityDecl>| -> Result<BodyMass, String> {
        let body = &m.bodies[b];
        let md = d
            .masses
            .iter()
            .rev()
            .find(|md| body_of(m, &md.part) == Some(b));
        let (vol, centroid, area) = mass_props(&body.mesh);
        let com = md.and_then(|md| md.com).unwrap_or(centroid);
        if let Some(g) = md.and_then(|md| md.grams) {
            return Ok(BodyMass {
                body: b,
                kg: g / 1000.0,
                com,
                how: "given".into(),
            });
        }
        let part_mat = body
            .mesh
            .materials
            .iter()
            .find_map(|mt| crate::materials::density(&mt.name))
            .map(|dn| dn.id.to_string());
        let mat_name = md
            .and_then(|md| md.material.clone())
            .or(part_mat)
            .or_else(|| gd.map(|g| g.material.clone()))
            .unwrap_or_else(|| "pla".into());
        let dn = crate::materials::density(&mat_name).ok_or_else(|| {
            format!(
                "unknown material '{mat_name}' for the mass of '{}' (known: {})",
                body.name,
                crate::materials::density_ids()
            )
        })?;
        let infill = md
            .and_then(|md| md.infill)
            .or(gd.map(|g| g.infill))
            .unwrap_or(INFILL);
        let walls = md
            .and_then(|md| md.walls)
            .or(gd.map(|g| g.walls))
            .unwrap_or(WALLS_MM / mm);
        let (v_mm3, a_mm2) = (vol * mm.powi(3), area * mm * mm);
        let fill = if dn.printed {
            printed_fill(v_mm3, a_mm2, walls * mm, infill)
        } else {
            1.0
        };
        let grams = dn.g_cm3 * fill * v_mm3 / 1000.0;
        Ok(BodyMass {
            body: b,
            kg: grams / 1000.0,
            com,
            how: if dn.printed {
                format!("{}, {:.0}% solid", dn.id, fill * 100.0)
            } else {
                dn.id.to_string()
            },
        })
    };
    if let Some(gd) = &d.gravity {
        let dl = gd.dir.len();
        if dl < 1e-12 {
            return Err(format!("line {}: gravity: dir must not be zero", gd.line));
        }
        x.gravity = Some(Gravity {
            g: gd.g,
            dir: mul(gd.dir, 1.0 / dl),
        });
        for (b, mv) in moving.iter().enumerate() {
            if *mv {
                x.masses.push(mass_of(b, Some(gd))?);
            }
        }
        x.print_note = format!(
            "{} unless set by mat() or mass(); {} mm walls + {:.0}% infill",
            gd.material,
            fmt(gd.walls * mm),
            gd.infill * 100.0
        );
    }
    for fd in &d.forces {
        let b = body_of(m, &fd.part).ok_or_else(|| {
            format!(
                "line {}: force: '{}' is not a part in the final scene",
                fd.line, fd.part
            )
        })?;
        let at = match fd.at {
            Some(p) => p,
            None => match x.masses.iter().find(|bm| bm.body == b) {
                Some(bm) => bm.com,
                None => mass_of(b, d.gravity.as_ref())?.com,
            },
        };
        if !moving[b] {
            warnings.push(format!(
                "force '{}' acts on '{}', which does not move: it changes nothing",
                fd.name, fd.part
            ));
        }
        x.forces.push(Force {
            name: fd.name.clone(),
            body: b,
            at,
            force: fd.force,
        });
    }
    for td in &d.torques {
        let ji = m.joint_for(&td.joint).ok_or_else(|| {
            format!(
                "line {}: torque: no joint or jointed part named '{}'",
                td.line, td.joint
            )
        })?;
        let j = &m.joints[ji];
        let var = j.var.ok_or_else(|| {
            format!(
                "line {}: torque: joint '{}' closes a loop; put the torque on a joint on the path from the ground",
                td.line, j.name
            )
        })?;
        if j.kind.dofs() != 1 {
            return Err(format!(
                "line {}: torque: joint '{}' has {} freedoms; torque() needs a revolute, slider or flexure",
                td.line,
                j.name,
                j.kind.dofs()
            ));
        }
        x.torques.push(Torque {
            name: td.name.clone(),
            joint: ji,
            var,
            value: td.value,
            angular: j.kind.is_angular(),
        });
    }
    for bd in &d.bands {
        let end = |part: &Option<String>| -> Result<Option<usize>, String> {
            part.as_ref()
                .map(|p| {
                    body_of(m, p).ok_or_else(|| {
                        format!(
                            "line {}: rubber_band: '{p}' is not a part in the final scene",
                            bd.line
                        )
                    })
                })
                .transpose()
        };
        let (a, b) = (end(&bd.a)?, end(&bd.b)?);
        if ![a, b].into_iter().flatten().any(|b| moving[b]) {
            warnings.push(format!(
                "rubber band '{}' joins two parts that do not move: it changes nothing",
                bd.name
            ));
        }
        let rest = match bd.set {
            BandSet::Rest(r) => r * mm,
            BandSet::Pull(p) => bd
                .law
                .rest_for(sub(bd.at_b, bd.at_a).len() * mm, p)
                .map_err(|e| format!("line {}: rubber_band '{}': {e}", bd.line, bd.name))?,
        };
        x.bands.push(Band {
            name: bd.name.clone(),
            a,
            b,
            pa: bd.at_a,
            pb: bd.at_b,
            law: bd.law,
            rest,
        });
    }
    for sd in &d.slots {
        let pin = body_of(m, &sd.pin)
            .ok_or_else(|| format!("line {}: slot: '{}' is not a part", sd.line, sd.pin))?;
        let slotted = body_of(m, &sd.slotted)
            .ok_or_else(|| format!("line {}: slot: '{}' is not a part", sd.line, sd.slotted))?;
        if pin == slotted {
            return Err(format!(
                "line {}: slot: the pin and the slot must be on different parts",
                sd.line
            ));
        }
        let axis = sd.axis.normalized();
        let path = SlotPath::new(&sd.path, sd.at, axis)
            .map_err(|e| format!("line {}: slot '{}': {e}", sd.line, sd.name))?;
        let (s0, dist) = path.closest(sd.at);
        let tol = (0.01 / mm).max(1e-6 * m.length_scale);
        if dist > tol {
            return Err(format!(
                "line {}: slot '{}': the pin point at=({}, {}, {}) is {} mm off the slot's centre line; put at= on the path (the pin must sit in the slot in the modelled pose)",
                sd.line,
                sd.name,
                fmt(sd.at.x),
                fmt(sd.at.y),
                fmt(sd.at.z),
                fmt(dist * mm)
            ));
        }
        if s0 < -tol || s0 > path.len() + tol {
            return Err(format!(
                "line {}: slot '{}': the pin sits beyond the end of the slot in the modelled pose",
                sd.line, sd.name
            ));
        }
        let var = m.nvar;
        m.var_joint.push(usize::MAX);
        m.var_angular.push(false);
        m.nvar += 1;
        x.slots.push(Slot {
            name: sd.name.clone(),
            pin,
            slotted,
            at: sd.at,
            path,
            axis,
            var,
            s0: s0.clamp(0.0, f64::MAX),
        });
    }
    for ed in &d.engages {
        let find = |n: &str, what: &str| -> Result<usize, String> {
            m.joint_for(n).ok_or_else(|| {
                format!(
                    "line {}: engage: no joint or jointed part named '{n}' ({what})",
                    ed.line
                )
            })
        };
        let (a, b, by) = (
            find(&ed.a, "input")?,
            find(&ed.b, "output")?,
            find(&ed.by, "the shifter in when=")?,
        );
        let var = |ji: usize| -> Result<usize, String> {
            m.joints[ji].var.ok_or_else(|| {
                format!(
                    "line {}: engage: joint '{}' closes a loop; use a joint on the path from the ground",
                    ed.line, m.joints[ji].name
                )
            })
        };
        let (ja, jb, jw) = (&m.joints[a], &m.joints[b], &m.joints[by]);
        if ed.lo > ed.hi {
            return Err(format!(
                "line {}: engage: the window low {} is above its high {}",
                ed.line, ed.lo, ed.hi
            ));
        }
        let fa = if ja.kind.is_angular() {
            PI / 180.0
        } else {
            1.0
        };
        let fb = if jb.kind.is_angular() {
            PI / 180.0
        } else {
            1.0
        };
        x.engages.push(Engage {
            name: ed.name.clone(),
            a,
            b,
            by,
            va: var(a)?,
            vb: var(b)?,
            vw: var(by)?,
            lo: jw.from_user(ed.lo),
            hi: jw.from_user(ed.hi),
            ratio: ed.ratio * fb / fa,
            b_angular: jb.kind.is_angular(),
        });
    }
    for ad in &d.advantages {
        let find = |n: &str| -> Result<usize, String> {
            m.joint_for(n).ok_or_else(|| {
                format!(
                    "line {}: advantage: no joint or jointed part named '{n}'",
                    ad.line
                )
            })
        };
        let (input, output) = (find(&ad.input)?, find(&ad.output)?);
        if input == output {
            return Err(format!(
                "line {}: advantage: input and output must be different joints",
                ad.line
            ));
        }
        let (ji, jo) = (&m.joints[input], &m.joints[output]);
        let arm = match (ji.kind.is_angular(), ad.arm) {
            (true, Some(a)) if a > 0.0 => a,
            (true, _) => {
                return Err(format!(
                "line {}: advantage: '{}' turns; give arm= (where the hand pushes, from its axis)",
                ad.line, ji.name
            ))
            }
            (false, _) => 1.0,
        };
        let out_arm = match (jo.kind.is_angular(), ad.out_arm) {
            (true, Some(a)) if a > 0.0 => a,
            (true, _) => {
                return Err(format!(
                    "line {}: advantage: '{}' turns; give out_arm= (where it pushes the work, from its axis)",
                    ad.line, jo.name
                ))
            }
            (false, _) => 1.0,
        };
        x.advantages.push(Advantage {
            name: ad.name.clone(),
            input,
            output,
            arm,
            out_arm,
            hand: ad.hand,
        });
    }
    m.extras = x;
    m.warnings.extend(warnings);
    Ok(())
}
