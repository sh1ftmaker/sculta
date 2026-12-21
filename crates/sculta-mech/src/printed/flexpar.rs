//! Parallelogram flexure stages built flat: blades along X bending in XY, travel along Y.
//!
//! Local frame (stage block centred on the origin, z = 0 up to w):
//! single: the base holds two blades at their -X ends, the stage block their +X ends;
//! double (folded): the base holds the outer pair, a middle bar joins the outer pair's +X ends
//! to an inner pair that runs back to the stage. Each parallelogram dips toward its root by
//! about 0.6·d²/l at travel d; in the folded pair the two dips oppose, so the stage runs
//! straight (to first order) while the middle bar dips.
//!
//! The blades are the blade-slide joints' webs (printed by `print_scene`); these parts are the
//! rigid blocks between them.

use super::geom2::{encode, tag_place, Info, P2};
use sculta_core::primitives::make_extrude_2d;
use sculta_core::PolyMesh;

#[derive(Debug, Clone)]
pub struct Stage {
    pub l: f64,
    pub t: f64,
    pub w: f64,
    pub travel: f64,
    pub gap: f64,
    pub double: bool,
    /// Blade spacing (inner pair for the double; the only pair for the single).
    pub s_in: f64,
    /// Block margin around blade ends and block length along X.
    pub m: f64,
    pub bs: f64,
    pub material: String,
}

/// An axis-aligned rectangle as a counter-clockwise outline.
fn rect(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<P2> {
    vec![(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
}

impl Stage {
    /// Outer blade spacing (the double's base pair).
    pub fn s_out(&self) -> f64 {
        if self.double {
            self.s_in + 2.0 * self.t + 4.0 * self.m + 2.0 * (self.travel + self.gap)
        } else {
            self.s_in
        }
    }

    /// X of the blades' -X ends (the blades run from here for `l`).
    fn x0(&self) -> f64 {
        if self.double {
            0.5 * self.bs
        } else {
            0.5 * self.bs - self.l - self.bs
        }
    }

    fn half(&self, s: f64) -> f64 {
        0.5 * s + 0.5 * self.t + self.m
    }

    pub fn check(&self, mm: f64) -> Result<(), String> {
        if !(self.l > 0.0 && self.t > 0.0 && self.w > 0.0 && self.travel > 0.0) {
            return Err("flex_parallel needs l, t, w and travel > 0".into());
        }
        if self.t * mm < 0.8 {
            return Err(format!(
                "blades {} mm thick are under two 0.4 mm extrusions; use t >= 0.8 mm",
                super::click::fmt(self.t * mm)
            ));
        }
        let per = if self.double { 0.5 } else { 1.0 } * self.travel;
        if per > 0.25 * self.l {
            return Err(format!(
                "±{} of travel on {} blades bends them too far for the blade model: lengthen l (or use double=true)",
                super::click::fmt(self.travel),
                super::click::fmt(self.l)
            ));
        }
        if self.s_in < 2.0 * self.t + self.gap {
            return Err("spacing too small for the blades".into());
        }
        Ok(())
    }

    /// The stage block (where the moving blades end).
    pub fn stage(&self) -> Vec<P2> {
        let h = self.half(self.s_in);
        rect(-0.5 * self.bs, 0.5 * self.bs, -h, h)
    }

    /// The middle bar of the double stage.
    pub fn mid(&self) -> Vec<P2> {
        let x = self.x0() + self.l;
        let h = self.half(self.s_out());
        rect(x, x + self.bs, -h, h)
    }

    /// The base: anchors for the root blade ends and a back bar joining them, clear of the
    /// stage (and the middle bar) by the travel and the gap.
    pub fn base(&self) -> Vec<Vec<P2>> {
        let g = self.gap;
        let s = self.s_out();
        let (ho, hi) = (self.half(s), 0.5 * s - 0.5 * self.t - self.m);
        if self.double {
            // Anchors beside the stage, a bar behind it (the stage only moves in Y).
            let xb = -0.5 * self.bs - 2.0 * g;
            vec![
                rect(xb - self.bs, 0.5 * self.bs, hi, ho),
                rect(xb - self.bs, 0.5 * self.bs, -ho, -hi),
                rect(xb - self.bs, xb, -ho, ho),
            ]
        } else {
            let x = self.x0();
            vec![rect(x - self.bs, x, -ho, ho)]
        }
    }

    pub fn tag(&self) -> String {
        let h = self.half(self.s_in);
        let x = 0.5 * self.bs;
        encode(
            "flexpar",
            &[
                ("local", 1.0),
                ("l", self.l),
                ("t", self.t),
                ("w", self.w),
                ("travel", self.travel),
                ("double", if self.double { 1.0 } else { 0.0 }),
                ("sin", self.s_in),
                ("sout", self.s_out()),
                ("x0", self.x0()),
                ("ax", x),
                ("ay", -h),
                ("bx", x),
                ("by", h),
                ("nx", 1.0),
                ("ny", 0.0),
                ("mx", 0.0),
                ("my", 1.0),
            ],
            &[("mat", &self.material)],
        )
    }

    pub fn mesh(&self, side: &str, op_id: u32) -> Result<PolyMesh, String> {
        let polys = match side {
            "stage" => vec![self.stage()],
            "mid" if self.double => vec![self.mid()],
            "mid" => return Err("a single parallelogram has no middle bar (double=true)".into()),
            _ => self.base(),
        };
        let mut acc: Option<PolyMesh> = None;
        for p in polys {
            let m = make_extrude_2d(&p, 0.0, self.w, op_id)?;
            acc = Some(match acc {
                None => m,
                Some(a) => sculta_core::boolean::boolean_op(
                    &a,
                    &m,
                    sculta_core::boolean::BoolOp::Union,
                    None,
                    op_id,
                )?,
            });
        }
        let mut m = acc.ok_or("nothing to build")?;
        if side == "stage" {
            let h = self.half(self.s_in);
            let x = 0.5 * self.bs;
            tag_place(
                &mut m,
                (x, -h),
                (x, h),
                (1.0, 0.0),
                ((x, h), (-x, h), (0.0, 1.0)),
            );
            m.tag_all_faces(&self.tag());
        }
        Ok(m)
    }
}

/// The joints a tagged stage needs, in its local frame: (from, to, at (x, y), blade dir x sign,
/// spacing, range).
pub struct Layout {
    pub at: P2,
    pub sign: f64,
    pub spacing: f64,
    pub range: f64,
}

pub fn layouts(i: &Info) -> Result<(Layout, Option<Layout>), String> {
    let (l, x0, d) = (i.get("l")?, i.get("x0")?, i.get("travel")?);
    let at = (x0 + 0.5 * l, 0.0);
    if i.get("double")? == 1.0 {
        Ok((
            // Base to middle (outer pair, rooted at -X), then middle to stage (inner, rooted at +X).
            Layout {
                at,
                sign: 1.0,
                spacing: i.get("sout")?,
                range: 0.5 * d,
            },
            Some(Layout {
                at,
                sign: -1.0,
                spacing: i.get("sin")?,
                range: 0.5 * d,
            }),
        ))
    } else {
        Ok((
            Layout {
                at,
                sign: 1.0,
                spacing: i.get("sin")?,
                range: d,
            },
            None,
        ))
    }
}
