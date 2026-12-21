//! Coefficients of friction by material pair, and the efficiency formulas, for a screening
//! tool: transcribed from the friction data compiled for this module (2026-12-20), section 2
//! ("Table for code") and section 6 ("Formulas").
//!
//! No kinetic coefficient has been published for any printed pair sliding on itself: the only
//! printed-on-printed data is static, from one inclined-plane study (Santana2021). The kinetic
//! values of the printed pairs are estimates inferred from printed-on-steel data and the
//! self-mated-against-steel trend of bulk datasheets; `measured_k` is false for them.
//!
//! Which coefficient for which check (data file section 1):
//! - running effort and efficiency: `mu_k`;
//! - breakaway, holding and jamming from rest: `max(mu_s, mu_k)` (POM is reported with
//!   mu_s < mu_k);
//! - worst-case jam or self-locking warnings: the top of the band, `max(mu_k_hi, mu_s)`;
//! - belt slip (not modelled here): the bottom, `mu_k_lo`.
//!
//! Basis marks, as in the data file: [P] read in the primary source, [D] arithmetic from a
//! primary source's numbers, [S] seen via a secondary compilation or summary, [U] unverified
//! snippet, [J] engineering judgment (no source).

use std::f64::consts::PI;

/// One pair of materials (dry unless `lub`).
#[derive(Debug, Clone, Copy)]
pub struct PairMu {
    /// Material ids in alphabetical order.
    pub a: &'static str,
    pub b: &'static str,
    pub mu_s: f64,
    pub mu_k: f64,
    /// Plausible screening band for mu_k.
    pub mu_k_lo: f64,
    pub mu_k_hi: f64,
    /// Greased or oiled, while the film lasts.
    pub mu_s_lub: f64,
    pub mu_k_lub: f64,
    /// The data file's basis column, marks included.
    pub basis: &'static str,
    /// Source keys (see [`SOURCES`]).
    pub sources: &'static [&'static str],
    /// The kinetic value was measured for this pair (false: inferred or judged).
    pub measured_k: bool,
}

macro_rules! pair {
    ($a:literal, $b:literal, $s:literal, $k:literal, $lo:literal, $hi:literal, $sl:literal, $kl:literal, $basis:literal, [$($src:literal),*], $mk:literal) => {
        PairMu {
            a: $a,
            b: $b,
            mu_s: $s,
            mu_k: $k,
            mu_k_lo: $lo,
            mu_k_hi: $hi,
            mu_s_lub: $sl,
            mu_k_lub: $kl,
            basis: $basis,
            sources: &[$($src),*],
            measured_k: $mk,
        }
    };
}

/// Data file section 2. Order of `a` and `b` does not matter for lookups.
#[rustfmt::skip]
pub const PAIRS: &[PairMu] = &[
    pair!("pla", "pla", 0.35, 0.28, 0.18, 0.50, 0.15, 0.10,
        "μs printed [P]; μk inferred [J]",
        ["Santana2021", "Mahmood2023", "Stoimenov2024", "He2023"], false),
    pair!("petg", "petg", 0.22, 0.18, 0.12, 0.35, 0.15, 0.10,
        "μs printed [P]; μk inferred [J]", ["Santana2021", "Stoimenov2024"], false),
    pair!("petg", "pla", 0.28, 0.23, 0.12, 0.40, 0.15, 0.10,
        "interpolated [J]", ["Santana2021"], false),
    pair!("abs", "abs", 0.40, 0.32, 0.20, 0.50, 0.14, 0.10,
        "ABS/steel + like-on-like trend [J]", ["Mahmood2023", "Ramadan2023", "DuPontM1"], false),
    pair!("pa", "pa", 0.40, 0.18, 0.11, 0.30, 0.12, 0.08,
        "bulk PA66, conditioned [P]", ["DuPontZytel"], true),
    pair!("pp", "pp", 0.70, 0.44, 0.30, 0.50, 0.15, 0.10,
        "bulk \"PP on plastic\" [P]; lub [J]", ["INEOS-PP"], true),
    pair!("pla", "tpu", 0.65, 0.50, 0.30, 0.80, 0.25, 0.20,
        "95–98A vs steel/cardboard [S]; lub [J]", ["Braileanu2025b", "Stoica2025", "Gates-U"], false),
    pair!("petg", "tpu", 0.65, 0.50, 0.30, 0.80, 0.25, 0.20,
        "as tpu/pla [J]", ["Braileanu2025b", "Stoica2025", "Gates-U"], false),
    pair!("pla", "steel", 0.33, 0.27, 0.20, 0.45, 0.15, 0.10,
        "printed PLA [P]; heated → 0.7",
        ["Mahmood2023", "Ramadan2023", "Stoimenov2024", "Miletic2025", "He2023"], true),
    pair!("petg", "steel", 0.30, 0.27, 0.15, 0.35, 0.15, 0.10,
        "printed PETG / co-polyester [P,D]", ["Stoimenov2024", "Ramadan2023"], true),
    pair!("abs", "steel", 0.40, 0.30, 0.20, 0.45, 0.12, 0.10,
        "printed ABS [P]; μs bulk [P]",
        ["Mahmood2023", "Ramadan2023", "DuPontM1", "Miletic2025"], true),
    pair!("pa", "steel", 0.40, 0.28, 0.15, 0.50, 0.12, 0.08,
        "bulk PA6/PA66 [P]; printed PA12 1-min 0.07–0.17 [S]",
        ["DuPontZytel", "MCAM-N101", "MCAM-Ertalon", "Zhang2025"], true),
    pair!("pp", "steel", 0.30, 0.28, 0.25, 0.35, 0.15, 0.10,
        "bulk [P]; lub [J]", ["INEOS-PP", "Fox2016"], true),
    pair!("pom", "steel", 0.25, 0.30, 0.20, 0.45, 0.12, 0.10,
        "bulk [P]; lub [J]", ["DuPontDelrin", "MCAM-Acetron", "MCAM-Sterra"], true),
    pair!("pom", "pom", 0.30, 0.40, 0.30, 0.45, 0.12, 0.10,
        "bulk [P]; squeak-prone [P]; lub [J]", ["DuPontDelrin", "Celanese"], true),
    pair!("ptfe", "steel", 0.06, 0.10, 0.05, 0.13, 0.06, 0.08,
        "bulk [P]; lub [J]", ["DuPontPTFE"], true),
    pair!("ptfe", "ptfe", 0.04, 0.04, 0.04, 0.10, 0.04, 0.04,
        "compilation [S]", ["EngToolbox"], true),
];

/// The data file's fallback for a pair it has no row for.
#[rustfmt::skip]
pub const UNKNOWN: PairMu = pair!("unknown", "printed", 0.40, 0.30, 0.15, 0.55, 0.15, 0.10,
    "fallback [J]", [], false);

/// Source keys with their citations (data file section 8).
#[rustfmt::skip]
pub const SOURCES: &[(&str, &str)] = &[
    ("Santana2021", "Santana, Lino Alves, da Costa Sabino Netto, Proc. IMechE L 235(6):1351-1367, 2021. https://doi.org/10.1177/1464420720978997"),
    ("Stoimenov2024", "Stoimenov, Kandeva, Zagorski, Panev, Tribology in Industry 46(1):97-106, 2024. https://tribology.rs/journals/2024/2024-1/9-1546.pdf"),
    ("Mahmood2023", "Mahmood, Guo, Stirling, Schulze, Tribology Online 18(6):302-312, 2023. https://www.jstage.jst.go.jp/article/trol/18/6/18_302/_article"),
    ("Ramadan2023", "Ramadan, Sabour, El-Shenawy, Tribology in Industry 45(1):161-167, 2023. http://www.tribology.rs/journals/2023/2023-1/13-1410.pdf"),
    ("Miletic2025", "Miletić et al., SERBIATRIB '25, 2025. https://scidar.kg.ac.rs/bitstream/123456789/22509/1/184.pdf"),
    ("He2023", "He, Xu, Khan, Polymers 15(20):4112, 2023 [S]. https://www.mdpi.com/2073-4360/15/20/4112"),
    ("Zhang2025", "Zhang, He, Khan, Polymers 17(10):1401, 2025 [S]. https://www.mdpi.com/2073-4360/17/10/1401"),
    ("Braileanu2025b", "Brăileanu et al., Polymers 17(19):2716, 2025 [S]. https://www.mdpi.com/2073-4360/17/19/2716"),
    ("Stoica2025", "Stoica et al., Coatings 15(1):84, 2025 [S]. https://www.mdpi.com/2079-6412/15/1/84"),
    ("DuPontM1", "DuPont, General Design Principles, Module I, Ch.7. https://www.emcoplastics.com/assets/pdf/acetal/General%20Design%20Principles%20for%20Engineering%20Polymers.pdf"),
    ("DuPontDelrin", "Delrin Design Guide Module III. https://www.delrin.com/wp-content/uploads/2023/10/Delrin-Design-Guide-Mod-3.pdf"),
    ("DuPontZytel", "Minlon and Zytel Design Information Module II. https://formerra.com/sites/default/files/2021-07/minlon-and-zytel-design-info.pdf"),
    ("DuPontPTFE", "Teflon PTFE Properties Handbook H-37051-3 (unofficial copy). https://cdn.toxicdocs.org/K6/K6RD4NNj8dVar4pb7aORgak4X/K6RD4NNj8dVar4pb7aORgak4X.pdf"),
    ("MCAM-Acetron", "Acetron GP datasheet. https://www.polymershapes.com/wp-content/uploads/2020/04/Polymershapes_MitsubishiChemicalAdvancedMaterials_DataSheet-Acetron-GP.pdf"),
    ("MCAM-N101", "MCAM Nylon 101 datasheet (same series as MCAM-Acetron). https://www.polymershapes.com/wp-content/uploads/2020/04/Polymershapes_MitsubishiChemicalAdvancedMaterials_DataSheet-Acetron-GP.pdf"),
    ("MCAM-Sterra", "Acetron C Sterra POM-C. https://www.mcam.com/mam/54384/GEP-Acetron™%20C%20Sterra™%20POM-C%20_en_US.pdf"),
    ("MCAM-Ertalon", "Ertalon 6 SA PA6. https://mcam.com/mam/51011/Bronymec-GEP-Ertalon®%206%20SA%20PA6_en_US.pdf"),
    ("Celanese", "Hostaform POM Product Manual §3.1.6. https://s3.amazonaws.com/static.entecpolymers.com/v3/uploads/pdfs/POM-Hostaform-Product-Manual.pdf"),
    ("INEOS-PP", "INEOS, Typical Engineering Properties of Polypropylene, 2014. https://www.ineos.com/globalassets/ineos-group/businesses/ineos-olefins-and-polymers-usa/products/technical-information--patents/ineos-engineering-properties-of-pp.pdf"),
    ("Fox2016", "Fox, Polymer Tribology, LUBE Magazine 135, 2016 [S]. https://cdn.toxicdocs.org/38/38EqNRxZqNR58VrL3wk4GjY3/38EqNRxZqNR58VrL3wk4GjY3.pdf"),
    ("EngToolbox", "Engineering ToolBox, friction coefficients (no provenance) [S]. https://www.engineeringtoolbox.com/friction-coefficients-d_778.html"),
    ("Gates-U", "Gates urethane belt catalogue (unverified snippet) [U]. https://gates.com/content/dam/gates/home/knowledge-center/mectrol/catalogs/urethane-belt-program-catalog.pdf"),
    ("Yada1997", "Yada, Review of Gear Efficiency Equation and Force Treatment, JSME Int. J. C 40(1):1-8, 1997. https://www.jstage.jst.go.jp/article/jsmec1993/40/1/40_1_1/_article"),
    ("ShigleyCh13", "Shigley Ch.13 (worm efficiency, bevel virtual teeth). https://www.philadelphia.edu.jo/academics/mgogazeh/uploads/DESIGN2%20CH13.pdf"),
    ("ShigleyCh8", "Shigley Ch.8 (power screws). https://web.itu.edu.tr/~halit/Makel/Ch_8_slides_m.pdf"),
    ("Paschold2020", "DIN 3996:2019 worm efficiency, PTE Dec 2020. https://ik.imagekit.io/agmamedia/issues/1220/worm-gears.pdf"),
    ("BakerHaynes", "Baker & Haynes, Engineering Statics §9.6-9.7. https://engineeringstatics.org/Chapter_09-journal-bearing-friction.html"),
    ("PBC-Schroeder", "Schroeder (PBC Linear), Demystifying the 2:1 Ratio and the Stick-Slip Phenomenon. https://media.pbclinear.com/pdfs/pbc-linear-white-papers/white-paper-demystifying-the-2-1-ratio-and-stick-slip-phenomenon.pdf"),
    ("Nye", "Nye Lubricants, material compatibility (via summary) [S]. https://www.nyelubricants.com/material-compatibility"),
    ("Korane1999", "Korane, Ensuring plastic and lubricant compatibility, Machine Design, 1999 [S]. https://www.machinedesign.com/archive/ensuring-plastic-and-lubricant-compatibility"),
    ("Hanon2019", "Hanon, Kovács, Zsidai, Int. Rev. Appl. Sci. Eng. 10(2):173-181, 2019. https://dea.lib.unideb.hu/bitstreams/8344aabb-c6c6-4d3c-9222-812a0a29d9bb/download"),
    ("Norton-CamHB", "Norton, Cam Design and Manufacturing Handbook, Ch.7 pp.160-162. https://designofmachinery.com/wp-content/uploads/2018/11/Chap07pp160-162.pdf"),
];

/// Citation of a source key.
pub fn citation(key: &str) -> Option<&'static str> {
    SOURCES.iter().find(|s| s.0 == key).map(|s| s.1)
}

/// Friction coefficients in use for one contact.
#[derive(Debug, Clone, PartialEq)]
pub struct Coeffs {
    /// "pla/pla".
    pub pair: String,
    pub mu_s: f64,
    pub mu_k: f64,
    pub mu_k_lo: f64,
    pub mu_k_hi: f64,
    pub lubricated: bool,
    pub basis: &'static str,
    pub sources: &'static [&'static str],
    pub measured_k: bool,
    /// The pair is not in the table: the figures stand in for this pair.
    pub stand_in: Option<String>,
    /// Set by the script (`mu=` / `static=`), not taken from the table.
    pub given: bool,
}

impl Coeffs {
    /// Breakaway, holding and jamming from rest.
    pub fn mu_break(&self) -> f64 {
        self.mu_s.max(self.mu_k)
    }

    /// Worst case: the top of the band, or the static coefficient if higher.
    pub fn mu_worst(&self) -> f64 {
        self.mu_k_hi.max(self.mu_s).max(self.mu_k)
    }

    /// Set a kinetic coefficient (`mu=`), keeping the static-to-kinetic ratio; the band
    /// collapses onto it.
    pub fn with_mu(mut self, mu: f64, mu_static: Option<f64>) -> Coeffs {
        let ratio = if self.mu_k > 0.0 {
            self.mu_s / self.mu_k
        } else {
            1.0
        };
        self.mu_k = mu;
        self.mu_s = mu_static.unwrap_or(mu * ratio);
        self.mu_k_lo = mu;
        self.mu_k_hi = mu;
        self.given = true;
        self
    }
}

/// Canonical material id for friction (filament or hardware name).
pub fn material_id(name: &str) -> Option<&'static str> {
    let key = name.trim().to_ascii_lowercase();
    Some(match key.as_str() {
        "pla" | "pla+" => "pla",
        "petg" | "pet" => "petg",
        "abs" | "asa" => "abs",
        "pa12" | "pa" | "nylon" | "pa6" | "pa66" => "pa",
        "pp" | "polypropylene" => "pp",
        "tpu" | "tpu95a" | "tpu95" | "tpu98a" => "tpu",
        "steel" | "stainless" | "ss" | "inox" => "steel",
        "brass" => "brass",
        "aluminium" | "aluminum" | "alu" => "aluminium",
        "ptfe" | "teflon" => "ptfe",
        "pom" | "acetal" | "delrin" => "pom",
        _ => return None,
    })
}

pub fn is_metal(m: &str) -> bool {
    matches!(m, "steel" | "brass" | "aluminium")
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
    // Greased: the band runs from the greased value up to dry running, which is what a
    // bearing becomes once the film is gone (data file section 4).
    let (mu_s, mu_k, lo, hi) = if lubricated {
        (p.mu_s_lub, p.mu_k_lub, p.mu_k_lub, p.mu_k)
    } else {
        (p.mu_s, p.mu_k, p.mu_k_lo, p.mu_k_hi)
    };
    Coeffs {
        pair: format!("{}/{}", p.a, p.b),
        mu_s,
        mu_k,
        mu_k_lo: lo,
        mu_k_hi: hi,
        lubricated,
        basis: p.basis,
        sources: p.sources,
        measured_k: p.measured_k,
        stand_in,
        given: false,
    }
}

/// Coefficients for materials `a` and `b` (ids as [`material_id`] returns). Brass and
/// aluminium use the steel rows; a pair the table lacks uses the data file's fallback row.
pub fn pair_of(a: &str, b: &str, lubricated: bool) -> Coeffs {
    let (x, y) = ordered(a, b);
    let want = format!("{x}/{y}");
    let a2 = if is_metal(a) { "steel" } else { a };
    let b2 = if is_metal(b) { "steel" } else { b };
    match lookup(a2, b2) {
        Some(p) => {
            let (x2, y2) = ordered(a2, b2);
            let stand = (format!("{x2}/{y2}") != want).then_some(want);
            coeffs(p, lubricated, stand)
        }
        None => coeffs(&UNKNOWN, lubricated, Some(want)),
    }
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
                    "unknown material '{p}' in pair '{s}' (known: pla, petg, abs, pa, pp, tpu, pom, ptfe, steel, brass, aluminium)"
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

/// Rolling bearings: coefficient referred to the bore (`M = μ F d / 2`). Not from the friction
/// data file, which has no rolling-bearing data: an unsourced judgment [J], far below any
/// plastic pin either way.
pub const ROLLING_BALL: f64 = 0.0015;
pub const ROLLING_LINEAR: f64 = 0.003;
pub const ROLLING_BASIS: &str = "rolling bearing, unsourced judgment [J]";

/// Coefficients of a bought rolling bearing.
pub fn rolling(label: &str, linear: bool) -> Coeffs {
    let mu = if linear { ROLLING_LINEAR } else { ROLLING_BALL };
    Coeffs {
        pair: format!("{label} bearing"),
        mu_s: mu,
        mu_k: mu,
        mu_k_lo: mu,
        mu_k_hi: 2.0 * mu,
        lubricated: true,
        basis: ROLLING_BASIS,
        sources: &[],
        measured_k: false,
        stand_in: None,
        given: false,
    }
}

/// Plain printed pin, run in (data file 6.6: pressure ∝ cos θ over the half bore gives
/// T = (4/π) μ F r; the researcher's derivation [J]).
pub const PIN_FACTOR: f64 = 4.0 / PI;

/// Annular thrust face, new (uniform pressure; data file 6.6, BakerHaynes §9.7):
/// effective radius (2/3)(Ro³ − Ri³)/(Ro² − Ri²).
pub fn thrust_radius(ri: f64, ro: f64) -> f64 {
    if ro <= ri {
        return ri;
    }
    2.0 / 3.0 * (ro.powi(3) - ri.powi(3)) / (ro * ro - ri * ri)
}

/// Addendum contact ratio of one external gear (data file 6.1): (z/2π)(√((da/db)² − 1) − tan α).
fn eps_ext(z: f64, da_db: f64, tan_a: f64) -> f64 {
    z / (2.0 * PI) * ((da_db * da_db - 1.0).max(0.0).sqrt() - tan_a)
}

/// Mesh efficiency of a spur or helical pair, Buckingham/Merritt path average (data file 6.1(b),
/// 6.2; Yada1997): 1 − η = μ π (1/z1 ± 1/z2)(ε1² + ε2²)/ε_α / cos β_b. Standard addendum (one
/// normal module), transverse pressure angle `pa_t` and helix `helix` (radians). `z2` infinite
/// is a rack; `internal` makes the larger gear a ring.
pub fn spur_efficiency(mu: f64, z1: f64, z2: f64, internal: bool, helix: f64, pa_t: f64) -> f64 {
    let cb = helix.cos().abs().max(0.2);
    let tan_a = pa_t.tan();
    let ca = pa_t.cos();
    // Tip over base diameter for a standard addendum: (z ± 2 cos β)/(z cos α_t).
    let ratio = |z: f64, sign: f64| (z + sign * 2.0 * cb) / (z * ca);
    let (z1, z2) = if internal && z1 > z2 {
        (z2, z1)
    } else {
        (z1, z2)
    };
    let e1 = eps_ext(z1, ratio(z1, 1.0), tan_a);
    let (e2, sum) = if z2.is_infinite() {
        (cb / (PI * ca * pa_t.sin().max(1e-6)), 1.0 / z1)
    } else if internal {
        let r = ratio(z2, -1.0);
        (
            z2 / (2.0 * PI) * (tan_a - (r * r - 1.0).max(0.0).sqrt()),
            (1.0 / z1 - 1.0 / z2).abs(),
        )
    } else {
        (eps_ext(z2, ratio(z2, 1.0), tan_a), 1.0 / z1 + 1.0 / z2)
    };
    let (e1, e2) = (e1.max(0.0), e2.max(0.0));
    let ea = (e1 + e2).max(1.0);
    let beta_b = (helix.tan() * ca).atan();
    let loss = mu * PI * sum * (e1 * e1 + e2 * e2) / ea / beta_b.cos().max(0.2);
    (1.0 - loss).clamp(0.0, 1.0)
}

/// Bevel pair: the spur formula on the virtual tooth numbers z / cos δ (data file 6.2,
/// ShigleyCh13).
pub fn bevel_efficiency(mu: f64, z1: f64, z2: f64, delta1: f64, delta2: f64, pa: f64) -> f64 {
    let zv1 = z1 / delta1.cos().abs().max(0.05);
    let zv2 = z2 / delta2.cos().abs().max(0.05);
    spur_efficiency(mu, zv1, zv2, false, 0.0, pa)
}

/// Worm or lead screw with lead angle `lead` and normal flank angle `alpha_n` (radians): the
/// efficiency driven from the worm (screw), and driven back from the wheel (nut) (data file 6.4,
/// 6.5; ShigleyCh13 Eq. 13-46, Paschold2020, ShigleyCh8). Exact in the Coulomb model.
pub fn screw_efficiency(mu: f64, lead: f64, alpha_n: f64) -> (f64, f64) {
    let (cn, tl) = (alpha_n.cos(), lead.tan());
    let fwd = (cn - mu * tl) / (cn + mu / tl);
    let back = (cn - mu / tl) / (cn + mu * tl);
    (fwd, back)
}

/// Friction angle in the normal section of an inclined flank, ρ' = atan(μ / cos αn). A worm or
/// screw self-locks when its lead angle is at or below it (data file 6.4, 6.5; not the "η < 0.5"
/// rule, which fails at plastic μ).
pub fn friction_angle(mu: f64, alpha_n: f64) -> f64 {
    (mu / alpha_n.cos()).atan()
}

/// Crossed helical gears, gear 1 driving (data file 6.3): helix angles from each axis, same
/// hand, Σ = β1 + β2: η = cos β1 cos(β2 + ρ') / (cos β2 cos(β1 − ρ')).
pub fn crossed_efficiency(mu: f64, beta1: f64, beta2: f64, alpha_n: f64) -> f64 {
    let rho = friction_angle(mu, alpha_n);
    let den = beta2.cos() * (beta1 - rho).cos();
    if den.abs() < 1e-12 {
        return 0.0;
    }
    beta1.cos() * (beta2 + rho).cos() / den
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
        assert!((c.mu_k - 0.28).abs() < 1e-12 && (c.mu_s - 0.35).abs() < 1e-12);
        assert!(!c.measured_k);
        assert!(pair_named("pla/unobtainium", false).is_err());
        // Brass stands in as steel; an unlisted pair takes the fallback row.
        let d = pair_named("brass/pla", false).expect("pair");
        assert_eq!(d.pair, "pla/steel");
        assert!(d.stand_in.is_some());
        let e = pair_named("abs/pla", false).expect("pair");
        assert_eq!(e.pair, "unknown/printed");
        for p in PAIRS {
            for s in p.sources {
                assert!(citation(s).is_some(), "no citation for {s}");
            }
        }
    }

    #[test]
    fn worm_self_locks_at_the_friction_angle() {
        let mu = 0.3;
        let an = 20f64.to_radians();
        let lock = friction_angle(mu, an);
        let (_, back) = screw_efficiency(mu, lock - 0.01, an);
        assert!(back < 0.0);
        let (_, back) = screw_efficiency(mu, lock + 0.01, an);
        assert!(back > 0.0);
        // Data file 6.4: αn 20°, μ 0.3, γ 5° → η_W 0.21.
        let (f, _) = screw_efficiency(0.3, 5f64.to_radians(), an);
        assert!((f - 0.21).abs() < 0.01, "{f}");
        // Tangent forms: tan γ / tan(γ + ρ') and tan(γ − ρ') / tan γ.
        let g = 12f64.to_radians();
        let (f, b) = screw_efficiency(mu, g, an);
        assert!((f - g.tan() / (g + lock).tan()).abs() < 1e-12);
        assert!((b - (g - lock).tan() / g.tan()).abs() < 1e-12);
    }

    #[test]
    fn spur_loss_matches_the_data_file() {
        // Data file 6.1 table, Buckingham column: 20/20 at μ 0.3 → 7.3 %, at 0.5 → 12.2 %;
        // 10/10 at 0.5 → 21.5 %; 20/60 at 0.5 → 8.8 %.
        let a = 20f64.to_radians();
        for (z1, z2, mu, loss) in [
            (20.0, 20.0, 0.3, 7.3),
            (20.0, 20.0, 0.5, 12.2),
            (10.0, 10.0, 0.5, 21.5),
            (20.0, 60.0, 0.5, 8.8),
        ] {
            let l = 100.0 * (1.0 - spur_efficiency(mu, z1, z2, false, 0.0, a));
            assert!((l - loss).abs() < 0.15, "{z1}/{z2} μ {mu}: {l} vs {loss}");
        }
    }

    #[test]
    fn crossed_reduces_to_the_worm_at_ninety_degrees() {
        let (mu, an, g) = (0.3, 20f64.to_radians(), 20f64.to_radians());
        let w = screw_efficiency(mu, g, an).0;
        let c = crossed_efficiency(mu, std::f64::consts::FRAC_PI_2 - g, g, an);
        assert!((w - c).abs() < 1e-9, "{w} vs {c}");
    }
}
