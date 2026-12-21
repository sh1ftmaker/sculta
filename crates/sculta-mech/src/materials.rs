//! Flexure materials for the pseudo-rigid-body checks.
//!
//! Values are typical datasheet figures for printed parts (XY orientation, room temperature) and
//! vary by brand, colour, print settings and layer direction: treat the checks as a screen, not a
//! qualification. `strain_limit` is a conservative strain for repeated bending, well under the
//! yield strain for materials with poor fatigue (PLA) and closer to it for hinge-friendly ones
//! (PP, nylon, TPU).

#[derive(Debug, Clone, Copy)]
pub struct FlexMaterial {
    pub id: &'static str,
    /// Young's modulus, MPa.
    pub e_mpa: f64,
    /// Tensile yield (or 0.2 % offset) strength, MPa.
    pub yield_mpa: f64,
    /// Allowed outer-fibre strain for repeated flexing.
    pub strain_limit: f64,
    pub note: &'static str,
}

pub const MATERIALS: &[FlexMaterial] = &[
    FlexMaterial {
        id: "pla",
        e_mpa: 3500.0,
        yield_mpa: 55.0,
        strain_limit: 0.012,
        note: "stiff and brittle; fine for a few cycles, poor for living hinges",
    },
    FlexMaterial {
        id: "petg",
        e_mpa: 2100.0,
        yield_mpa: 50.0,
        strain_limit: 0.02,
        note: "tougher than PLA; acceptable flexures",
    },
    FlexMaterial {
        id: "abs",
        e_mpa: 2200.0,
        yield_mpa: 40.0,
        strain_limit: 0.018,
        note: "moderate fatigue life",
    },
    FlexMaterial {
        id: "pp",
        e_mpa: 1300.0,
        yield_mpa: 30.0,
        strain_limit: 0.04,
        note: "the classic living-hinge material; hard to print flat",
    },
    FlexMaterial {
        id: "pa12",
        e_mpa: 1700.0,
        yield_mpa: 48.0,
        strain_limit: 0.03,
        note: "nylon (SLS or FDM); good fatigue",
    },
    FlexMaterial {
        id: "tpu",
        e_mpa: 26.0,
        yield_mpa: 8.0,
        strain_limit: 0.25,
        note: "TPU 95A elastomer; very compliant, low torque",
    },
];

pub fn find(id: &str) -> Option<&'static FlexMaterial> {
    let key = id.trim().to_ascii_lowercase();
    let key = match key.as_str() {
        "nylon" | "pa" => "pa12",
        "polypropylene" => "pp",
        "tpu95a" | "tpu95" => "tpu",
        other => other,
    };
    MATERIALS.iter().find(|m| m.id == key)
}

pub fn ids() -> String {
    MATERIALS
        .iter()
        .map(|m| m.id)
        .collect::<Vec<_>>()
        .join(", ")
}

/// Small-length flexural pivot (Howell's pseudo-rigid-body model): a web of length `l`,
/// thickness `t` and width `w` (metres) bent by `theta` radians.
#[derive(Debug, Clone, Copy, serde::Serialize)]
pub struct FlexureLoad {
    pub strain: f64,
    pub stress_mpa: f64,
    /// Bending moment needed to hold the deflection, N·m.
    pub torque_nm: f64,
    /// Largest bend within the strain limit, degrees.
    pub max_angle_deg: f64,
}

pub fn flexure_load(mat: &FlexMaterial, l: f64, t: f64, w: f64, theta: f64) -> FlexureLoad {
    // Uniform curvature theta / l over the web: outer-fibre strain t * theta / (2 l).
    let strain = t * theta.abs() / (2.0 * l);
    let e = mat.e_mpa * 1e6;
    let i = w * t.powi(3) / 12.0;
    FlexureLoad {
        strain,
        stress_mpa: e * strain / 1e6,
        torque_nm: e * i * theta.abs() / l,
        max_angle_deg: (2.0 * mat.strain_limit * l / t).to_degrees(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn petg_web_numbers() {
        let m = find("PETG").expect("petg");
        // 6 mm long, 0.6 mm thick, 8 mm wide, bent 30 degrees.
        let r = flexure_load(m, 0.006, 0.0006, 0.008, 30f64.to_radians());
        assert!((r.strain - 0.0262).abs() < 1e-3);
        assert!((r.max_angle_deg - 22.9).abs() < 0.2);
    }
}

/// Density of a printing filament or a hardware metal, g/cm³, with where the figure comes from.
#[derive(Debug, Clone, Copy)]
pub struct Density {
    pub id: &'static str,
    pub g_cm3: f64,
    /// Printed parts are mostly hollow (walls + sparse infill); metals are solid.
    pub printed: bool,
    pub source: &'static str,
}

/// Solid densities. Filaments: typical resin datasheet values (the printed part is lighter; see
/// `gravity(infill=, walls=)`). Metals: handbook values for the usual hardware alloys.
pub const DENSITIES: &[Density] = &[
    Density {
        id: "pla",
        g_cm3: 1.24,
        printed: true,
        source: "NatureWorks Ingeo 4043D datasheet (1.24)",
    },
    Density {
        id: "petg",
        g_cm3: 1.27,
        printed: true,
        source: "Eastman Eastar 6763 copolyester datasheet (1.27)",
    },
    Density {
        id: "abs",
        g_cm3: 1.04,
        printed: true,
        source: "typical general-purpose ABS datasheets (1.03-1.05)",
    },
    Density {
        id: "pp",
        g_cm3: 0.90,
        printed: true,
        source: "polypropylene homopolymer datasheets (0.90-0.91)",
    },
    Density {
        id: "pa12",
        g_cm3: 1.01,
        printed: true,
        source: "Evonik VESTAMID L PA12 datasheet (1.01); SLS parts are about 0.93",
    },
    Density {
        id: "tpu",
        g_cm3: 1.21,
        printed: true,
        source: "TPU 95A filament datasheets (1.19-1.22)",
    },
    Density {
        id: "steel",
        g_cm3: 7.85,
        printed: false,
        source: "carbon steel, handbook value",
    },
    Density {
        id: "stainless",
        g_cm3: 7.93,
        printed: false,
        source: "AISI 304 stainless, handbook value",
    },
    Density {
        id: "brass",
        g_cm3: 8.5,
        printed: false,
        source: "CuZn37 brass, handbook value (8.4-8.7)",
    },
    Density {
        id: "aluminium",
        g_cm3: 2.70,
        printed: false,
        source: "aluminium alloys, handbook value (2.66-2.80)",
    },
];

pub fn density(id: &str) -> Option<&'static Density> {
    let key = id.trim().to_ascii_lowercase();
    let key = match key.as_str() {
        "nylon" | "pa" => "pa12",
        "polypropylene" => "pp",
        "tpu95a" | "tpu95" => "tpu",
        "aluminum" | "alu" => "aluminium",
        "ss" | "inox" => "stainless",
        other => other,
    };
    DENSITIES.iter().find(|d| d.id == key)
}

pub fn density_ids() -> String {
    DENSITIES
        .iter()
        .map(|d| d.id)
        .collect::<Vec<_>>()
        .join(", ")
}
