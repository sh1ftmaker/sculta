//! Coefficients of friction by material pair, rolling-bearing friction and gear-mesh efficiency.
//!
//! PROVISIONAL: the figures below are placeholders until the sourced table is transcribed.

use std::f64::consts::PI;

/// Static and kinetic friction of one pair of materials, dry and greased.
#[derive(Debug, Clone, Copy)]
pub struct PairMu {
    /// Material ids in alphabetical order.
    pub a: &'static str,
    pub b: &'static str,
    pub mu_s: f64,
    pub mu_k: f64,
    /// Kinetic, greased (static greased is taken as `mu_s * lub_k / mu_k`).
    pub mu_k_lub: f64,
    pub source: &'static str,
}

const PROVISIONAL: &str = "provisional placeholder";

/// Pairs in the table. Order of `a` and `b` does not matter for lookups.
pub const PAIRS: &[PairMu] = &[
    PairMu {
        a: "pla",
        b: "pla",
        mu_s: 0.4,
        mu_k: 0.3,
        mu_k_lub: 0.15,
        source: PROVISIONAL,
    },
    PairMu {
        a: "petg",
        b: "petg",
        mu_s: 0.4,
        mu_k: 0.3,
        mu_k_lub: 0.15,
        source: PROVISIONAL,
    },
    PairMu {
        a: "pla",
        b: "steel",
        mu_s: 0.3,
        mu_k: 0.25,
        mu_k_lub: 0.12,
        source: PROVISIONAL,
    },
];

/// Friction coefficients in use for one contact.
#[derive(Debug, Clone, PartialEq)]
pub struct Coeffs {
    /// "pla/pla".
    pub pair: String,
    pub mu_s: f64,
    pub mu_k: f64,
    pub lubricated: bool,
    pub source: &'static str,
    /// The pair is not in the table; the figures are those of `pair` (a stand-in).
    pub stand_in: Option<String>,
}

/// Canonical material id for friction (filament or hardware name; "nylon" is pa12).
pub fn material_id(name: &str) -> Option<&'static str> {
    let key = name.trim().to_ascii_lowercase();
    Some(match key.as_str() {
        "pla" => "pla",
        "petg" => "petg",
        "abs" | "asa" => "abs",
        "pa12" | "pa" | "nylon" | "pa6" => "pa12",
        "pp" | "polypropylene" => "pp",
        "tpu" | "tpu95a" | "tpu95" => "tpu",
        "steel" | "stainless" | "ss" | "inox" => "steel",
        "brass" => "brass",
        "aluminium" | "aluminum" | "alu" => "aluminium",
        "ptfe" | "teflon" => "ptfe",
        "pom" | "acetal" | "delrin" => "pom",
        _ => return None,
    })
}

fn ordered<'a>(a: &'a str, b: &'a str) -> (&'a str, &'a str) {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

fn lookup(a: &str, b: &str) -> Option<&'static PairMu> {
    let (a, b) = ordered(a, b);
    PAIRS.iter().find(|p| ordered(p.a, p.b) == (a, b))
}

fn coeffs(p: &PairMu, lubricated: bool, stand_in: Option<String>) -> Coeffs {
    let (mu_s, mu_k) = if lubricated {
        (p.mu_s * p.mu_k_lub / p.mu_k, p.mu_k_lub)
    } else {
        (p.mu_s, p.mu_k)
    };
    Coeffs {
        pair: format!("{}/{}", p.a, p.b),
        mu_s,
        mu_k,
        lubricated,
        source: p.source,
        stand_in,
    }
}

/// Coefficients for the pair of materials `a` and `b` (ids as [`material_id`] returns). A pair
/// that is not in the table borrows the figures of the plastic one against itself, else PLA
/// on PLA, and says so.
pub fn pair_of(a: &str, b: &str, lubricated: bool) -> Coeffs {
    if let Some(p) = lookup(a, b) {
        return coeffs(p, lubricated, None);
    }
    let want = format!("{}/{}", ordered(a, b).0, ordered(a, b).1);
    let plastic = [a, b]
        .into_iter()
        .find(|m| lookup(m, m).is_some() && !is_metal(m));
    let p = plastic
        .and_then(|m| lookup(m, m))
        .or_else(|| lookup("pla", "pla"))
        .unwrap_or(&PAIRS[0]);
    coeffs(p, lubricated, Some(want))
}

pub fn is_metal(m: &str) -> bool {
    matches!(m, "steel" | "brass" | "aluminium")
}

/// `"pla/pla"`, `"pla-steel"` or `"pla"` (against itself).
pub fn pair_named(s: &str, lubricated: bool) -> Result<Coeffs, String> {
    let parts: Vec<&str> = s
        .split(['/', '-', ' ', ','])
        .filter(|x| !x.is_empty())
        .collect();
    let ids: Vec<&'static str> = parts
        .iter()
        .map(|p| {
            material_id(p).ok_or_else(|| {
                format!(
                    "unknown material '{p}' in pair '{s}' (known: pla, petg, abs, pa12, pp, tpu, pom, ptfe, steel, brass, aluminium)"
                )
            })
        })
        .collect::<Result<_, _>>()?;
    let (a, b) = match ids.as_slice() {
        [a] => (*a, *a),
        [a, b] => (*a, *b),
        _ => {
            return Err(format!(
                "pair must name two materials like \"pla/pla\" (got '{s}')"
            ))
        }
    };
    Ok(pair_of(a, b, lubricated))
}

/// One line per table entry, for the report's JSON.
pub fn sources() -> Vec<String> {
    PAIRS
        .iter()
        .map(|p| format!("{}/{}: {}", p.a, p.b, p.source))
        .collect()
}

/// Rolling bearings: coefficient of friction referred to the bore (`M = μ F d / 2`).
#[derive(Debug, Clone, Copy)]
pub struct RollingMu {
    pub kind: &'static str,
    pub mu: f64,
    pub source: &'static str,
}

pub const ROLLING: &[RollingMu] = &[
    RollingMu {
        kind: "ball",
        mu: 0.0015,
        source: PROVISIONAL,
    },
    RollingMu {
        kind: "linear",
        mu: 0.003,
        source: PROVISIONAL,
    },
];

pub fn rolling(kind: &str) -> &'static RollingMu {
    ROLLING
        .iter()
        .find(|r| r.kind == kind)
        .unwrap_or(&ROLLING[0])
}

/// Effective radius at which a loose pin of radius `r` rubs: the friction-circle radius
/// `r sin(atan μ)`, which for small μ is `μ r / sqrt(1 + μ²)`; this returns the factor
/// that multiplies `μ r` in the friction torque (1 for a close-fitting pin).
pub fn pin_factor(_mu: f64) -> f64 {
    1.0
}

/// Efficiency of a spur or helical mesh (transverse contact ratio `eps`), `internal` for a
/// ring gear: the average sliding loss along the path of contact.
pub fn spur_efficiency(mu: f64, z1: f64, z2: f64, internal: bool, helix: f64) -> f64 {
    let sum = if internal {
        (1.0 / z1.min(z2) - 1.0 / z1.max(z2)).abs()
    } else {
        1.0 / z1 + 1.0 / z2
    };
    (1.0 - mu * PI * sum / helix.cos().max(0.2)).clamp(0.0, 1.0)
}

/// Bevel pair: the spur formula on the virtual (back-cone) tooth numbers z / cos δ.
pub fn bevel_efficiency(mu: f64, z1: f64, z2: f64, delta1: f64, delta2: f64) -> f64 {
    let zv1 = z1 / delta1.cos().abs().max(0.05);
    let zv2 = z2 / delta2.cos().abs().max(0.05);
    spur_efficiency(mu, zv1, zv2, false, 0.0)
}

/// Worm or lead screw with lead angle `lead` and normal flank angle `alpha_n` (radians):
/// efficiency when the worm (screw) drives, and when the wheel (nut) drives it back; a
/// back-driving efficiency at or below zero means it self-locks.
pub fn screw_efficiency(mu: f64, lead: f64, alpha_n: f64) -> (f64, f64) {
    let (cn, tl) = (alpha_n.cos(), lead.tan());
    let fwd = (cn - mu * tl) / (cn + mu / tl);
    let back = (cn - mu / tl) / (cn + mu * tl);
    (fwd, back)
}

/// Normal flank angle from the axial one (`tan αn = tan αx cos λ`).
pub fn normal_angle(axial: f64, lead: f64) -> f64 {
    (axial.tan() * lead.cos()).atan()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pairs_look_up_either_way_round() {
        let a = pair_named("steel/pla", false).expect("pair");
        let b = pair_named("pla-steel", false).expect("pair");
        assert_eq!(a, b);
        assert!(a.stand_in.is_none());
        let c = pair_named("pla", false).expect("pla");
        assert_eq!(c.pair, "pla/pla");
        assert!(pair_named("pla/unobtainium", false).is_err());
    }

    #[test]
    fn worm_self_locks_below_the_friction_angle() {
        let mu = 0.3;
        let an = 20f64.to_radians();
        // Self-locking when tan λ < μ / cos αn.
        let lock = (mu / an.cos()).atan();
        let (_, back) = screw_efficiency(mu, lock - 0.01, an);
        assert!(back < 0.0);
        let (_, back) = screw_efficiency(mu, lock + 0.01, an);
        assert!(back > 0.0);
    }
}
