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
