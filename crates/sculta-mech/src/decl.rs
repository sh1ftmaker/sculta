//! What a script declares: joints, couplings, drives and settings, collected while the script
//! runs and resolved against the finished scene afterwards.

use sculta_core::math::Vec3;
use std::cell::RefCell;

#[derive(Debug, Clone, PartialEq)]
pub struct FlexSpec {
    pub l: f64,
    pub t: f64,
    pub w: f64,
    pub dir: Option<Vec3>,
    pub material: String,
    pub slices: usize,
}

/// Parallel-blade flexure slide: `n` blades of length `l` (along `dir`), thickness `t` (along the
/// travel axis) and width `w`, spread over `spacing` along the travel axis.
#[derive(Debug, Clone, PartialEq)]
pub struct BladeSpec {
    pub l: f64,
    pub t: f64,
    pub w: f64,
    pub n: usize,
    pub spacing: Option<f64>,
    pub dir: Option<Vec3>,
    pub material: String,
    pub slices: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub enum JointKind {
    Revolute,
    Slider,
    Fixed,
    Flexure(FlexSpec),
    BladeSlide(BladeSpec),
    /// Spherical joint: three rotations about `at`.
    Ball,
    /// Cardan joint: turns about the parent's `axis` and the child's `axis2` (square to it).
    Universal {
        axis2: Vec3,
    },
    /// Turns about and slides along `axis`.
    Cylindrical,
}

impl JointKind {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Revolute => "revolute",
            Self::Slider => "slider",
            Self::Fixed => "fixed",
            Self::Flexure(_) => "flexure",
            Self::BladeSlide(_) => "blade_slide",
            Self::Ball => "ball",
            Self::Universal { .. } => "universal",
            Self::Cylindrical => "cylindrical",
        }
    }

    /// Number of joint variables.
    pub fn dofs(&self) -> usize {
        match self {
            Self::Fixed => 0,
            Self::Ball => 3,
            Self::Universal { .. } | Self::Cylindrical => 2,
            _ => 1,
        }
    }

    /// Translates along its axis (slider or blade slide).
    pub fn is_linear(&self) -> bool {
        matches!(self, Self::Slider | Self::BladeSlide(_))
    }

    pub fn is_angular(&self) -> bool {
        matches!(
            self,
            Self::Revolute
                | Self::Flexure(_)
                | Self::Ball
                | Self::Universal { .. }
                | Self::Cylindrical
        )
    }
}

#[derive(Debug, Clone)]
pub struct JointDecl {
    pub name: String,
    pub kind: JointKind,
    pub child: String,
    /// `None` is the ground (world).
    pub parent: Option<String>,
    pub at: Vec3,
    pub axis: Vec3,
    /// Degrees for angular joints, model units for sliders; offsets from the modelled pose.
    pub range: Option<(f64, f64)>,
    pub line: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub enum CouplingKind {
    Gear {
        z: Option<(f64, f64)>,
    },
    Belt {
        r: Option<(f64, f64)>,
        crossed: bool,
        thickness: Option<f64>,
        show: bool,
    },
    Rack {
        r: Option<f64>,
    },
    /// Follower slider pushed by a turning cam; its travel is measured from the cam's shape.
    Cam {
        roller: f64,
        flat: bool,
        dir: Option<Vec3>,
    },
    /// Geneva driver indexing a slotted wheel.
    Geneva,
    /// Ratchet / freewheel: b follows `ratio` times a's furthest advance and never goes back.
    OneWay {
        ratio: f64,
    },
    Screw {
        /// Lead per turn, positive for a right-hand thread; read from a `screw_rod` when omitted.
        lead: Option<f64>,
    },
    Linear {
        ratio: f64,
        offset: f64,
    },
    /// Cycloidal disc rolling in its pin ring, or output pins following the disc.
    Cycloid,
    /// A flexing follower (pawl, detent arm, snap hook) that rides over a driver's profile: it
    /// moves only as far as the driver pushes it (`a` = driver, `b` = follower).
    Click,
}

impl CouplingKind {
    pub fn label(&self) -> &'static str {
        match self {
            Self::Gear { .. } => "gear",
            Self::Belt { .. } => "belt",
            Self::Rack { .. } => "rack",
            Self::Cam { .. } => "cam",
            Self::Geneva => "geneva",
            Self::OneWay { .. } => "one-way",
            Self::Screw { .. } => "screw",
            Self::Linear { .. } => "couple",
            Self::Cycloid => "cycloid",
            Self::Click => "click",
        }
    }
}

#[derive(Debug, Clone)]
pub struct CouplingDecl {
    pub name: String,
    pub kind: CouplingKind,
    /// Body or joint names.
    pub a: String,
    pub b: String,
    pub line: usize,
}

/// A printed spring's shape, in the modelled pose (where it is unstressed).
#[derive(Debug, Clone, PartialEq)]
pub enum SpringShape {
    /// Planar zigzag from `at_a` (on part a) to `at_b` (on part b): `coils` bends of lateral span
    /// `width`, in the plane whose normal is `normal`.
    Zigzag {
        at_a: Vec3,
        at_b: Vec3,
        coils: usize,
        width: f64,
        normal: Option<Vec3>,
    },
    /// Flat spiral about `axis` through `at`: inner end on part a (the hub), outer end on part b.
    Spiral {
        at: Vec3,
        axis: Vec3,
        r_in: f64,
        r_out: f64,
        turns: f64,
        start_deg: f64,
    },
    /// Bistable switch (see `printed::bistable`): `n` cosine beams `l` long rising `rise`,
    /// stacked `spacing` apart along `dir`, ends on part a, middles joined by part b; `at` is
    /// the middle of the beams' apexes and part b snaps along `dir`.
    Bistable {
        at: Vec3,
        dir: Vec3,
        l: f64,
        rise: f64,
        n: usize,
        spacing: f64,
    },
}

#[derive(Debug, Clone)]
pub struct SpringDecl {
    pub name: String,
    /// `None` is the ground (world).
    pub a: Option<String>,
    pub b: Option<String>,
    pub shape: SpringShape,
    /// Strip thickness (bending direction) and height (print direction).
    pub t: f64,
    pub h: f64,
    pub material: String,
    pub line: usize,
}

#[derive(Debug, Clone)]
pub struct DriveDecl {
    pub joint: String,
    pub range: Option<(f64, f64)>,
    /// Swing low → high → low this many times instead of running low → high once.
    pub cycles: Option<usize>,
    pub line: usize,
}

#[derive(Debug, Clone, Default)]
pub struct Settings {
    pub clearance: Option<f64>,
    pub samples: Option<usize>,
    pub frames: Option<usize>,
    pub seconds: Option<f64>,
    /// `gear_pair(..., torque=, material=)` for the strength screen.
    pub gear_loads: Vec<GearLoad>,
    /// Transmission-angle limits (warn, error) in degrees for four-bar loops (`linkage_config`).
    pub transmission: Option<(f64, f64)>,
}

/// Load and material named on a gear pair.
#[derive(Debug, Clone)]
pub struct GearLoad {
    /// Coupling name.
    pub pair: String,
    /// Torque on the pair's first gear, N·mm.
    pub torque: Option<f64>,
    pub material: Option<String>,
}

/// A point on a part whose path is recorded over the run (`trace(...)`), in the modelled pose.
#[derive(Debug, Clone)]
pub struct TraceDecl {
    pub name: String,
    pub part: String,
    pub point: Vec3,
    pub line: usize,
}

#[derive(Debug, Clone, Default)]
pub struct Decls {
    pub joints: Vec<JointDecl>,
    pub couplings: Vec<CouplingDecl>,
    pub drives: Vec<DriveDecl>,
    pub springs: Vec<SpringDecl>,
    pub traces: Vec<TraceDecl>,
    /// Design notes from helper functions (gear_train), shown with the report.
    pub notes: Vec<String>,
    pub settings: Settings,
    /// Gravity, masses, forces, torques, slots, engagement windows and advantage queries.
    pub loads: crate::loads::LoadDecls,
    /// `friction(...)` and the per-element `mu=` / `pin=` overrides.
    pub friction: crate::friction::FrictionDecls,
}

thread_local! {
    static CURRENT: RefCell<Decls> = RefCell::new(Decls::default());
}

/// Start collecting for a new evaluation on this thread.
pub fn begin() {
    CURRENT.with(|c| *c.borrow_mut() = Decls::default());
}

/// Everything declared since [`begin`].
pub fn take() -> Decls {
    CURRENT.with(|c| std::mem::take(&mut *c.borrow_mut()))
}

pub fn with<R>(f: impl FnOnce(&mut Decls) -> R) -> R {
    CURRENT.with(|c| f(&mut c.borrow_mut()))
}
