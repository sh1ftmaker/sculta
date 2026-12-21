//! Planar linkages as dyad programs: each joint position follows from the input angle by circle
//! intersections, so a linkage can be posed, swept and checked before any part is built. The
//! published linkages (`linkage(kind)`) are defined here.

use std::f64::consts::PI;

pub type P2 = [f64; 2];

/// One construction step; `p` is the point it places.
#[derive(Debug, Clone)]
pub enum Step {
    /// A ground pivot.
    Fixed { p: usize, at: P2 },
    /// The input: `p` turns about `c` at radius `r`, at the input angle.
    Crank { p: usize, c: usize, r: f64 },
    /// `p` is `ra` from `a` and `rb` from `b`, on the `side` (+1 left, -1 right) of a -> b.
    Dyad {
        p: usize,
        a: usize,
        ra: f64,
        b: usize,
        rb: f64,
        side: f64,
    },
    /// `p` is fixed on the link through `a` and `b`: `u` along a -> b, `v` to its left.
    Rigid {
        p: usize,
        a: usize,
        b: usize,
        u: f64,
        v: f64,
    },
}

/// A rigid link and the points it carries (the first two set its orientation).
#[derive(Debug, Clone)]
pub struct LinkDef {
    pub name: &'static str,
    pub pts: Vec<usize>,
}

/// A point whose path is the linkage's output (a coupler point, a foot or a pen).
#[derive(Debug, Clone, Copy)]
pub struct Output {
    pub link: usize,
    pub pt: usize,
    /// A foot: no hole at the tip.
    pub foot: bool,
}

#[derive(Debug, Clone)]
pub struct Program {
    pub kind: &'static str,
    pub names: Vec<&'static str>,
    pub steps: Vec<Step>,
    pub links: Vec<LinkDef>,
    /// The modelled input angle (radians).
    pub theta0: f64,
    /// Default drive range in degrees from the modelled pose; `None`: a full turn when the input
    /// can turn fully, else the widest span with transmission angles of 40° or more.
    pub range: Option<(f64, f64)>,
    pub output: Option<Output>,
}

fn dist(a: P2, b: P2) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

/// Intersection of the circles (a, ra) and (b, rb) on the given side of a -> b.
pub fn dyad(a: P2, ra: f64, b: P2, rb: f64, side: f64) -> Option<P2> {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let d = dx.hypot(dy);
    if d < 1e-12 || d > ra + rb || d < (ra - rb).abs() {
        return None;
    }
    let x = (ra * ra - rb * rb + d * d) / (2.0 * d);
    let h = (ra * ra - x * x).max(0.0).sqrt();
    let (ex, ey) = (dx / d, dy / d);
    Some([a[0] + x * ex - side * h * ey, a[1] + x * ey + side * h * ex])
}

fn rigid(a: P2, b: P2, u: f64, v: f64) -> P2 {
    let d = dist(a, b).max(1e-300);
    let (ex, ey) = ((b[0] - a[0]) / d, (b[1] - a[1]) / d);
    [a[0] + u * ex - v * ey, a[1] + u * ey + v * ex]
}

/// `p` in the frame of a -> b: (along, left).
fn local(a: P2, b: P2, p: P2) -> (f64, f64) {
    let d = dist(a, b).max(1e-300);
    let (ex, ey) = ((b[0] - a[0]) / d, (b[1] - a[1]) / d);
    let (dx, dy) = (p[0] - a[0], p[1] - a[1]);
    (dx * ex + dy * ey, -dx * ey + dy * ex)
}

fn side_of(a: P2, b: P2, p: P2) -> f64 {
    let c = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    if c >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// Angle at `p` between p -> a and p -> b, in degrees (0..180).
pub fn angle_at(p: P2, a: P2, b: P2) -> f64 {
    let (ax, ay) = (a[0] - p[0], a[1] - p[1]);
    let (bx, by) = (b[0] - p[0], b[1] - p[1]);
    let n = ax.hypot(ay) * bx.hypot(by);
    if n < 1e-300 {
        return 0.0;
    }
    ((ax * bx + ay * by) / n)
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
}

impl Program {
    /// Every point at input angle `theta` (radians), or `None` where the linkage cannot close.
    pub fn solve(&self, theta: f64) -> Option<Vec<P2>> {
        let mut pos = vec![[f64::NAN; 2]; self.names.len()];
        for s in &self.steps {
            match *s {
                Step::Fixed { p, at } => pos[p] = at,
                Step::Crank { p, c, r } => {
                    pos[p] = [pos[c][0] + r * theta.cos(), pos[c][1] + r * theta.sin()]
                }
                Step::Dyad {
                    p,
                    a,
                    ra,
                    b,
                    rb,
                    side,
                } => pos[p] = dyad(pos[a], ra, pos[b], rb, side)?,
                Step::Rigid { p, a, b, u, v } => pos[p] = rigid(pos[a], pos[b], u, v),
            }
        }
        Some(pos)
    }

    /// The input link's index and its ground pivot.
    pub fn crank(&self) -> (usize, usize, usize) {
        let (p, c) = self
            .steps
            .iter()
            .find_map(|s| match *s {
                Step::Crank { p, c, .. } => Some((p, c)),
                _ => None,
            })
            .unwrap_or((0, 0));
        let link = self
            .links
            .iter()
            .position(|l| l.pts.contains(&p) && l.pts.contains(&c))
            .unwrap_or(0);
        (link, c, p)
    }

    pub fn fixed(&self) -> Vec<usize> {
        self.steps
            .iter()
            .filter_map(|s| match *s {
                Step::Fixed { p, .. } => Some(p),
                _ => None,
            })
            .collect()
    }

    /// Angle at every dyad point between its two links (degrees), the transmission angle of
    /// the loop that places it.
    pub fn dyad_angles(&self, pos: &[P2]) -> Vec<f64> {
        self.steps
            .iter()
            .filter_map(|s| match *s {
                Step::Dyad { p, a, b, .. } => Some(angle_at(pos[p], pos[a], pos[b])),
                _ => None,
            })
            .collect()
    }

    /// Whether every dyad keeps at least `min_deg` away from a straight line.
    pub fn well_conditioned(&self, pos: &[P2], min_deg: f64) -> bool {
        self.dyad_angles(pos)
            .iter()
            .all(|a| *a >= min_deg && *a <= 180.0 - min_deg)
    }

    /// Whether the input turns a full circle (checked every half degree).
    pub fn full_turn(&self) -> bool {
        (0..720).all(|i| {
            self.solve(self.theta0 + (i as f64) * PI / 360.0)
                .is_some_and(|pos| self.well_conditioned(&pos, 1.0))
        })
    }

    /// The widest span (degrees from the modelled pose) over which every dyad stays at least
    /// `min_deg` from a straight line.
    pub fn span(&self, min_deg: f64) -> (f64, f64) {
        let ok = |d: f64| {
            self.solve(self.theta0 + d.to_radians())
                .is_some_and(|pos| self.well_conditioned(&pos, min_deg))
        };
        let step = 0.5;
        let mut hi = 0.0;
        while hi < 179.0 && ok(hi + step) {
            hi += step;
        }
        let mut lo = 0.0;
        while lo > -179.0 && ok(lo - step) {
            lo -= step;
        }
        (lo, hi)
    }

    /// Default drive range in degrees from the modelled pose.
    pub fn drive_range(&self) -> Result<(f64, f64), String> {
        if let Some(r) = self.range {
            return Ok(r);
        }
        if self.full_turn() {
            return Ok((0.0, 360.0));
        }
        let (lo, hi) = self.span(40.0);
        if hi - lo < 4.0 {
            let (lo2, hi2) = self.span(20.0);
            if hi2 - lo2 < 4.0 {
                return Err(format!(
                    "the {} hardly moves from this pose (every way it turns, a joint lines up \
                     with its links): change the lengths or angle=",
                    self.kind
                ));
            }
            return Ok((lo2, hi2));
        }
        Ok((lo, hi))
    }
}

/// Points and lengths are set from a reference pose: this helper turns a list of named points in
/// that pose into dyads with the right branches.
struct Builder {
    names: Vec<&'static str>,
    pose: Vec<P2>,
    steps: Vec<Step>,
}

impl Builder {
    fn new() -> Self {
        Self {
            names: Vec::new(),
            pose: Vec::new(),
            steps: Vec::new(),
        }
    }

    fn add(&mut self, name: &'static str, at: P2) -> usize {
        self.names.push(name);
        self.pose.push(at);
        self.names.len() - 1
    }

    fn fixed(&mut self, name: &'static str, at: P2) -> usize {
        let p = self.add(name, at);
        self.steps.push(Step::Fixed { p, at });
        p
    }

    fn crank(&mut self, name: &'static str, c: usize, at: P2) -> usize {
        let r = dist(self.pose[c], at);
        let p = self.add(name, at);
        self.steps.push(Step::Crank { p, c, r });
        p
    }

    fn dyad(&mut self, name: &'static str, a: usize, b: usize, at: P2) -> usize {
        let (pa, pb) = (self.pose[a], self.pose[b]);
        let p = self.add(name, at);
        self.steps.push(Step::Dyad {
            p,
            a,
            ra: dist(pa, at),
            b,
            rb: dist(pb, at),
            side: side_of(pa, pb, at),
        });
        p
    }

    fn rigid(&mut self, name: &'static str, a: usize, b: usize, at: P2) -> usize {
        let (u, v) = local(self.pose[a], self.pose[b], at);
        let p = self.add(name, at);
        self.steps.push(Step::Rigid { p, a, b, u, v });
        p
    }

    fn finish(
        self,
        kind: &'static str,
        links: Vec<LinkDef>,
        theta0: f64,
        range: Option<(f64, f64)>,
        output: Option<Output>,
    ) -> Program {
        Program {
            kind,
            names: self.names,
            steps: self.steps,
            links,
            theta0,
            range,
            output,
        }
    }
}

fn link(name: &'static str, pts: &[usize]) -> LinkDef {
    LinkDef {
        name,
        pts: pts.to_vec(),
    }
}

fn polar(c: P2, r: f64, deg: f64) -> P2 {
    let a = deg.to_radians();
    [c[0] + r * a.cos(), c[1] + r * a.sin()]
}

fn scaled(p: P2, f: f64) -> P2 {
    [p[0] * f, p[1] * f]
}

/// A four-bar from its link lengths: ground pivots A = (0, 0) and D = (ground, 0), crank AB at
/// `angle` degrees, C on the `branch` side of B -> D, and an optional coupler point (along B -> C,
/// to its left).
pub fn fourbar(
    ground: f64,
    crank: f64,
    coupler: f64,
    rocker: f64,
    angle_deg: f64,
    branch: f64,
    point: Option<(f64, f64)>,
) -> Result<Program, String> {
    for (n, x) in [
        ("ground", ground),
        ("crank", crank),
        ("coupler", coupler),
        ("rocker", rocker),
    ] {
        if !(x.is_finite() && x > 0.0) {
            return Err(format!("{n} length must be > 0 (got {x})"));
        }
    }
    let a = [0.0, 0.0];
    let d = [ground, 0.0];
    let b = polar(a, crank, angle_deg);
    let c = dyad(b, coupler, d, rocker, branch).ok_or_else(|| {
        format!(
            "the coupler ({coupler}) and rocker ({rocker}) cannot meet with the crank at {angle_deg}°: \
             |BD| = {:.4}; pick another angle= or change the lengths",
            dist(b, d)
        )
    })?;
    let mut bl = Builder::new();
    let pa = bl.fixed("A", a);
    let pd = bl.fixed("D", d);
    let pb = bl.crank("B", pa, b);
    let pc = bl.dyad("C", pb, pd, c);
    let mut coupler_pts = vec![pb, pc];
    let mut output = None;
    if let Some((u, v)) = point {
        let p = rigid(b, c, u, v);
        let pp = bl.rigid("P", pb, pc, p);
        coupler_pts.push(pp);
        output = Some(Output {
            link: 1,
            pt: pp,
            foot: false,
        });
    }
    let links = vec![
        link("crank", &[pa, pb]),
        link("coupler", &coupler_pts),
        link("rocker", &[pd, pc]),
    ];
    Ok(bl.finish("four-bar", links, angle_deg.to_radians(), None, output))
}

/// Preset kinds for `linkage(kind)`.
pub const KINDS: &[&str] = &[
    "chebyshev",
    "hoeken",
    "watt",
    "peaucellier",
    "jansen",
    "klann",
    "pantograph",
];

/// A published linkage scaled so its input link (`scale`) has that length. `ratio` is the
/// pantograph's enlargement.
pub fn preset(kind: &str, scale: f64, ratio: f64) -> Result<Program, String> {
    if !(scale.is_finite() && scale > 0.0) {
        return Err(format!("scale must be > 0 (got {scale})"));
    }
    let o = [0.0, 0.0];
    match kind {
        // Chebyshev's straight-line linkage, crossed rockers 5 : ground 4 : coupler 2, P at the
        // coupler's middle; P runs along y = 4 between x = 0 and 4 (units of scale / 5).
        "chebyshev" => {
            let f = scale / 5.0;
            let mut bl = Builder::new();
            let a = bl.fixed("A", o);
            let d = bl.fixed("D", [4.0 * f, 0.0]);
            let b = bl.crank("B", a, [3.0 * f, 4.0 * f]);
            let c = bl.dyad("C", b, d, [f, 4.0 * f]);
            let p = bl.rigid("P", b, c, [2.0 * f, 4.0 * f]);
            let links = vec![
                link("crank", &[a, b]),
                link("coupler", &[b, c, p]),
                link("rocker", &[d, c]),
            ];
            Ok(bl.finish(
                "chebyshev",
                links,
                (4.0f64).atan2(3.0),
                // P from x = 2.46 to -0.13 (units of scale / 5) with transmission >= 40°.
                Some((-6.0, 40.0)),
                Some(Output {
                    link: 1,
                    pt: p,
                    foot: false,
                }),
            ))
        }
        // Hoeken's linkage: crank 1, ground 2, coupler 2.5, rocker 2.5, P at 5 along the coupler
        // (its rocker pin at the middle). P runs straight for about half the turn.
        "hoeken" => {
            let f = scale;
            let mut bl = Builder::new();
            let a = bl.fixed("A", o);
            let d = bl.fixed("D", [2.0 * f, 0.0]);
            let bp = polar(o, f, 90.0);
            let b = bl.crank("B", a, bp);
            let cp = dyad(bp, 2.5 * f, [2.0 * f, 0.0], 2.5 * f, 1.0).ok_or("hoeken pose")?;
            let c = bl.dyad("C", b, d, cp);
            let p = bl.rigid("P", b, c, rigid(bp, cp, 5.0 * f, 0.0));
            let links = vec![
                link("crank", &[a, b]),
                link("coupler", &[b, c, p]),
                link("rocker", &[d, c]),
            ];
            Ok(bl.finish(
                "hoeken",
                links,
                PI / 2.0,
                None,
                Some(Output {
                    link: 1,
                    pt: p,
                    foot: false,
                }),
            ))
        }
        // Watt's linkage: equal rockers (scale) on either side, coupler half as long, P at its
        // middle runs along a near-straight line (the middle of a figure eight).
        "watt" => {
            let a_len = scale;
            let c_len = 0.5 * scale;
            let mut bl = Builder::new();
            let a = bl.fixed("A", [-a_len, 0.5 * c_len]);
            let d = bl.fixed("D", [a_len, -0.5 * c_len]);
            let b = bl.crank("B", a, [0.0, 0.5 * c_len]);
            let c = bl.dyad("C", b, d, [0.0, -0.5 * c_len]);
            let p = bl.rigid("P", b, c, [0.0, 0.0]);
            let links = vec![
                link("crank", &[a, b]),
                link("coupler", &[b, c, p]),
                link("rocker", &[d, c]),
            ];
            Ok(bl.finish(
                "watt",
                links,
                0.0,
                Some((-20.0, 20.0)),
                Some(Output {
                    link: 1,
                    pt: p,
                    foot: false,
                }),
            ))
        }
        // Peaucellier-Lipkin inversor: crank QC = OQ (scale) puts C on a circle through O; arms
        // OA = OB = 2.5, rhombus sides 1 (units of scale). P, the inverse of C, runs exactly
        // along the line x = (2.5² - 1²) / 2 = 2.625.
        "peaucellier" => {
            let f = scale;
            let (arm, side) = (2.5 * f, f);
            let q = [f, 0.0];
            let cpos = [2.0 * f, 0.0];
            let apos = dyad(o, arm, cpos, side, 1.0).ok_or("peaucellier pose")?;
            let bpos = dyad(o, arm, cpos, side, -1.0).ok_or("peaucellier pose")?;
            let ppos = [(arm * arm - side * side) / (2.0 * f), 0.0];
            let mut bl = Builder::new();
            let po = bl.fixed("O", o);
            let pq = bl.fixed("Q", q);
            let pc = bl.crank("C", pq, cpos);
            let pa = bl.dyad("A", po, pc, apos);
            let pb = bl.dyad("B", po, pc, bpos);
            let pp = bl.dyad("P", pa, pb, ppos);
            let links = vec![
                link("crank", &[pq, pc]),
                link("arm_a", &[po, pa]),
                link("arm_b", &[po, pb]),
                link("side_ca", &[pc, pa]),
                link("side_cb", &[pc, pb]),
                link("side_ap", &[pa, pp]),
                link("side_bp", &[pb, pp]),
            ];
            Ok(bl.finish(
                "peaucellier",
                links,
                0.0,
                Some((-50.0, 50.0)),
                Some(Output {
                    link: 5,
                    pt: pp,
                    foot: false,
                }),
            ))
        }
        // Theo Jansen's leg (Strandbeest), the "holy numbers" a..m [R11]: crank m = 15 about O,
        // second ground pivot B at (-a, -l) = (-38, -7.8); j = 50 and k = 61.9 from the crank
        // pin; triangle b, d, e = 41.5, 40.1, 55.8 on B; c = 39.3 from B; f = 39.4; foot triangle
        // g, h, i = 36.7, 65.7, 49.0.
        "jansen" => {
            let f = scale / 15.0;
            let t0 = 0.0;
            let pa_ = polar(o, 15.0 * f, t0);
            let pb_ = scaled([-38.0, -7.8], f);
            let pc_ = dyad(pa_, 50.0 * f, pb_, 41.5 * f, -1.0).ok_or("jansen pose")?;
            let pe_ = dyad(pa_, 61.9 * f, pb_, 39.3 * f, 1.0).ok_or("jansen pose")?;
            let pd_ = dyad(pc_, 55.8 * f, pb_, 40.1 * f, -1.0).ok_or("jansen pose")?;
            let pf_ = dyad(pd_, 39.4 * f, pe_, 36.7 * f, -1.0).ok_or("jansen pose")?;
            let pg_ = dyad(pf_, 65.7 * f, pe_, 49.0 * f, -1.0).ok_or("jansen pose")?;
            let mut bl = Builder::new();
            let po = bl.fixed("O", o);
            let pb = bl.fixed("B", pb_);
            let pa = bl.crank("A", po, pa_);
            let pc = bl.dyad("C", pa, pb, pc_);
            let pe = bl.dyad("E", pa, pb, pe_);
            let pd = bl.dyad("D", pc, pb, pd_);
            let pf = bl.dyad("F", pd, pe, pf_);
            let pg = bl.dyad("G", pf, pe, pg_);
            let links = vec![
                link("crank", &[po, pa]),
                link("upper", &[pa, pc]),
                link("lower", &[pa, pe]),
                link("hip", &[pb, pc, pd]),
                link("rocker", &[pb, pe]),
                link("thigh", &[pd, pf]),
                link("foot", &[pe, pf, pg]),
            ];
            Ok(bl.finish(
                "jansen",
                links,
                t0.to_radians(),
                None,
                Some(Output {
                    link: 6,
                    pt: pg,
                    foot: true,
                }),
            ))
        }
        // Klann's leg from the patent's Table 1 (US 6,260,862), pose "fully extended stride":
        // crank shaft 15, crank pin 29, elbow 27, rocker axles 9 and 11, knee 35, hip 37, foot 33.
        "klann" => {
            let shaft = [1.599, 0.750];
            let f = scale / 0.268;
            let at = |p: P2| [(p[0] - shaft[0]) * f, (p[1] - shaft[1]) * f];
            let mut bl = Builder::new();
            let po = bl.fixed("O", at(shaft));
            let r_low = bl.fixed("R2", at([1.009, 0.574]));
            let r_up = bl.fixed("R1", at([1.366, 1.366]));
            let pa = bl.crank("A", po, at([1.331, 0.750]));
            let pb = bl.dyad("B", pa, r_low, at([0.741, 0.750]));
            let pk = bl.rigid("K", pa, pb, at([0.232, 0.866]));
            let ph = bl.dyad("H", pk, r_up, at([0.866, 1.500]));
            let pf = bl.rigid("F", pk, ph, at([0.0, 0.0]));
            let links = vec![
                link("crank", &[po, pa]),
                link("rod", &[pa, pb, pk]),
                link("lower_rocker", &[r_low, pb]),
                link("leg", &[pk, ph, pf]),
                link("upper_rocker", &[r_up, ph]),
            ];
            Ok(bl.finish(
                "klann",
                links,
                PI,
                None,
                Some(Output {
                    link: 3,
                    pt: pf,
                    foot: true,
                }),
            ))
        }
        // Drawing pantograph: arms OA and AP of length `scale`; the parallelogram B-A-C-T keeps O,
        // T and P in line with OP = ratio * OT. A crank (0.15 scale) about Q = (0.55 scale, 0)
        // drives the tracer T round a circle, so the pen P draws it `ratio` times larger.
        "pantograph" => {
            if !(ratio.is_finite() && ratio > 1.05 && ratio <= 10.0) {
                return Err(format!("ratio must be between 1.05 and 10 (got {ratio})"));
            }
            let a = scale;
            let k = ratio;
            let q = [0.55 * a, 0.0];
            let rho = 0.15 * a;
            let t0 = 90.0;
            let t = polar(q, rho, t0);
            let b = dyad(o, a / k, t, a / k, 1.0).ok_or("pantograph pose")?;
            let apos = [b[0] * k, b[1] * k];
            let c = [apos[0] + t[0] - b[0], apos[1] + t[1] - b[1]];
            let p = [t[0] * k, t[1] * k];
            let mut bl = Builder::new();
            let po = bl.fixed("O", o);
            let pq = bl.fixed("Q", q);
            let pt = bl.crank("T", pq, t);
            let pb = bl.dyad("B", po, pt, b);
            let pa = bl.rigid("A", po, pb, apos);
            let pc = bl.dyad("C", pa, pt, c);
            let pp = bl.rigid("P", pa, pc, p);
            let links = vec![
                link("crank", &[pq, pt]),
                link("arm", &[po, pb, pa]),
                link("pen_arm", &[pa, pc, pp]),
                link("tracer_bar", &[pb, pt]),
                link("tracer_link", &[pt, pc]),
            ];
            Ok(bl.finish(
                "pantograph",
                links,
                t0.to_radians(),
                None,
                Some(Output {
                    link: 2,
                    pt: pp,
                    foot: false,
                }),
            ))
        }
        other => Err(format!(
            "unknown linkage '{other}' (known: {})",
            KINDS.join(", ")
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_close_and_move() {
        for k in KINDS {
            let p = preset(k, 10.0, 2.0).expect("preset");
            let pos = p.solve(p.theta0).expect("modelled pose");
            assert!(pos.iter().all(|q| q[0].is_finite()), "{k}");
            let (lo, hi) = p.drive_range().expect("range");
            assert!(hi - lo > 20.0, "{k}: {lo}..{hi}");
        }
    }

    #[test]
    fn jansen_and_klann_turn_fully() {
        assert!(preset("jansen", 15.0, 2.0).unwrap().full_turn());
        assert!(preset("klann", 12.0, 2.0).unwrap().full_turn());
        assert!(preset("hoeken", 10.0, 2.0).unwrap().full_turn());
    }
}
