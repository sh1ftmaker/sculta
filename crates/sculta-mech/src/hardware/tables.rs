//! Standard hardware dimensions, in millimetres. Every entry names its source; values that are
//! not published (or only derived) say so. Nothing here is guessed: a dimension without a source
//! is left out and the functions that would need it say what to measure.

/// A rotary rolling bearing: boundary dimensions and the abutment diameters used to place
/// shoulders so they bear on one ring only.
#[derive(Debug, Clone, Copy)]
pub struct Bearing {
    pub id: &'static str,
    pub label: &'static str,
    /// Bore.
    pub d: f64,
    /// Outside diameter.
    pub od: f64,
    /// Width.
    pub b: f64,
    /// Inner ring shoulder (land) diameter: a housing shoulder must stay clear of it.
    pub d1: f64,
    /// Smallest shaft abutment diameter (a shaft shoulder must reach at least this far out).
    pub da_min: f64,
    /// Largest housing abutment diameter (a housing shoulder must reach at least this far in).
    pub da_max_housing: f64,
    /// Linear bearing (sleeve on a rod): no inner ring, nothing turns.
    pub linear: bool,
    pub source: &'static str,
}

// SKF pages: https://www.skf.com/group/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-<designation>
// (608, 623, 625, 618%2F8, 61800).

pub const BEARINGS: &[Bearing] = &[
    // SKF 608 product page (technical specification): d 8, D 22, B 7, d1 ≈ 12.15,
    // da min 10, Da max 20. NTN 608 agrees on da min / Da max.
    Bearing {
        id: "608",
        label: "608 (8x22x7)",
        d: 8.0,
        od: 22.0,
        b: 7.0,
        d1: 12.15,
        da_min: 10.0,
        da_max_housing: 20.0,
        linear: false,
        source: "SKF 608",
    },
    // SKF 623: d 3, D 10, B 4, d1 ≈ 4.8, da min 4.2, Da max 8.8.
    Bearing {
        id: "623",
        label: "623 (3x10x4)",
        d: 3.0,
        od: 10.0,
        b: 4.0,
        d1: 4.8,
        da_min: 4.2,
        da_max_housing: 8.8,
        linear: false,
        source: "SKF 623",
    },
    // SKF 625: d 5, D 16, B 5, d1 ≈ 8.4, da min 7.4, Da max 13.6.
    Bearing {
        id: "625",
        label: "625 (5x16x5)",
        d: 5.0,
        od: 16.0,
        b: 5.0,
        d1: 8.4,
        da_min: 7.4,
        da_max_housing: 13.6,
        linear: false,
        source: "SKF 625",
    },
    // Open 688 = SKF 618/8: d 8, D 16, B 4, d1 ≈ 10.5, da min 9.4, Da max 14.6.
    Bearing {
        id: "688",
        label: "688 (8x16x4, open)",
        d: 8.0,
        od: 16.0,
        b: 4.0,
        d1: 10.5,
        da_min: 9.4,
        da_max_housing: 14.6,
        linear: false,
        source: "SKF 618/8",
    },
    // Shielded/sealed 688 is 5 mm wide: MinebeaMitsumi L-1680DD 8x16x5
    // (https://product.minebeamitsumi.com/en/product/category/bearing/miniature_small/parts/L1680DD.html), reference diameters
    // Li 9.68 (inner ring) / Lo 14.18 (outer ring). No abutment table is published for it, so
    // the shaft shoulder minimum is the inner ring land and the housing maximum is Lo.
    Bearing {
        id: "688zz",
        label: "688ZZ/2RS (8x16x5)",
        d: 8.0,
        od: 16.0,
        b: 5.0,
        d1: 9.68,
        da_min: 9.68,
        da_max_housing: 14.18,
        linear: false,
        source: "MinebeaMitsumi L-1680DD",
    },
    // 6800 = SKF 61800: d 10, D 19, B 5, d1 ≈ 12.74, da min 12, Da max 17.
    Bearing {
        id: "6800",
        label: "6800 (10x19x5)",
        d: 10.0,
        od: 19.0,
        b: 5.0,
        d1: 12.74,
        da_min: 12.0,
        da_max_housing: 17.0,
        linear: false,
        source: "SKF 61800",
    },
    // LM8UU linear bushing, Samick catalogue 1501E pp. 62-63
    // (https://aimsindustrial.com.au/cdn/shop/files/Samick-Closed-Linear-Bushing-LM-Asian-Standard-Catalogue-Cover-and-Pages-62-63.pdf):
    // dr 8, D 15, L 24 (retaining ring
    // grooves D1 14.3, W 1.1, B 17.5 apart). The "inner ring" entry is the rod: a shoulder must
    // clear the rod, so d1 is the rod diameter.
    Bearing {
        id: "lm8uu",
        label: "LM8UU (8x15x24)",
        d: 8.0,
        od: 15.0,
        b: 24.0,
        d1: 8.0,
        da_min: 8.0,
        da_max_housing: 14.3,
        linear: true,
        source: "Samick LM8UU",
    },
];

pub fn bearing(id: &str) -> Option<&'static Bearing> {
    let key = id.to_ascii_lowercase().replace(['-', ' '], "");
    let key = match key.as_str() {
        "6882rs" | "688rs" | "688z" => "688zz",
        "61800" => "6800",
        "6188" | "618/8" => "688",
        "6082rs" | "608zz" | "608rs" | "608z" => "608",
        "6232rs" | "623zz" => "623",
        "6252rs" | "625zz" => "625",
        "68002rs" | "6800zz" => "6800",
        other => other,
    };
    BEARINGS.iter().find(|b| b.id == key)
}

pub fn bearing_ids() -> String {
    BEARINGS.iter().map(|b| b.id).collect::<Vec<_>>().join(", ")
}

/// Screw holes for M3 hardware in printed parts.
pub mod m3 {
    /// Clearance hole (ISO 273 fine series), also the user's stated printed default.
    pub const CLEARANCE: f64 = 3.2;
    /// Hole an M3 screw cuts its own thread into (printed practice the user asked for).
    pub const SELF_TAP: f64 = 2.9;
    /// Heat-set insert pilot hole and depth: the `M3_std` entry of sculta-print's insert table
    /// (crates/sculta-print/src/profiles.rs: pilot 4.0, blind depth 6.7, min boss 8.5).
    pub const INSERT: f64 = 4.0;
    pub const INSERT_DEPTH: f64 = 6.7;
    /// Socket head cap screw head diameter (ISO 4762), as in sculta-cad's fastener table
    /// (crates/sculta-cad/src/fits.rs).
    pub const HEAD: f64 = 5.5;
}

/// Holes for the M2 screws of servo tabs, from the same tables as M3: clearance 2.4 (ISO 273
/// normal) and tap drill 1.6 in sculta-cad's fastener table (crates/sculta-cad/src/fits.rs);
/// heat-set insert pilot 3.2, blind depth 4.0 from sculta-print's `M2` insert entry
/// (crates/sculta-print/src/profiles.rs).
pub mod m2 {
    pub const CLEARANCE: f64 = 2.4;
    pub const TAP: f64 = 1.6;
    pub const INSERT: f64 = 3.2;
    pub const INSERT_DEPTH: f64 = 4.0;
}

/// ISO 273 coarse-series clearance hole for M1.6 (printed holes shrink, so the coarse series).
pub const M1_6_CLEARANCE: f64 = 2.0;

/// Mounting data for a motor, in a frame with the output shaft on +Z through the origin and the
/// mounting face on z = 0.
#[derive(Debug, Clone, Copy)]
pub struct Motor {
    pub id: &'static str,
    pub label: &'static str,
    pub shaft_d: f64,
    /// Distance across the shaft flat(s); equal to `shaft_d` for a round shaft.
    pub shaft_flat: f64,
    /// Two flats (double D) rather than one.
    pub double_flat: bool,
    /// Shaft length from the mounting face.
    pub shaft_len: f64,
    /// Pilot boss (register) diameter and height on the mounting face.
    pub boss_d: f64,
    pub boss_h: f64,
    /// Mounting hole centres (x, y) relative to the shaft; empty when not published.
    pub holes: &'static [(f64, f64)],
    /// "motor" holes are threaded in the motor (plate gets clearance holes); "ear" holes are
    /// through holes in the motor's ears (plate gets self-tap or insert holes).
    pub ear_holes: bool,
    /// Screw size for the holes, for notes.
    pub screw: &'static str,
    /// Depth of the motor's own threaded holes (0 when not published or not threaded).
    pub thread_depth: f64,
    /// Body outline for the dummy and the plate: centre (x, y), size (x, y), depth below the face.
    pub body_c: (f64, f64),
    pub body: (f64, f64),
    pub body_depth: f64,
    pub round_body: bool,
    pub source: &'static str,
}

pub const MOTORS: &[Motor] = &[
    // StepperOnline 17HS19-2004S1 drawing (https://www.omc-stepperonline.com/download/17HS19-2004S1.pdf):
    // flange 42.3 max, 4-M3 depth 4.5 on 31 ± 0.2 centres, pilot Ø22 x 2, shaft Ø5 x 24 with a
    // 4.5 across-flat D cut 15 long, body 48 long. NEMA ICS 16 pilot 0.8661 in = 22 mm.
    Motor {
        id: "nema17",
        label: "NEMA 17 stepper",
        shaft_d: 5.0,
        shaft_flat: 4.5,
        double_flat: false,
        shaft_len: 24.0,
        boss_d: 22.0,
        boss_h: 2.0,
        holes: &[(15.5, 15.5), (-15.5, 15.5), (-15.5, -15.5), (15.5, -15.5)],
        ear_holes: false,
        screw: "M3",
        thread_depth: 4.5,
        body_c: (0.0, 0.0),
        body: (42.3, 42.3),
        body_depth: 48.0,
        round_body: false,
        source: "StepperOnline 17HS19-2004S1",
    },
    // Kiatronics 28BYJ-48 drawing (Mouser stepd-01 data sheet): body Ø28 x 19, ear holes
    // 2-Ø4.2 on 35 centres through the body centre, shaft Ø5 with 3 across two flats, 10 long
    // from the face, boss Ø9 x 1.5, shaft 8 off the body centre.
    Motor {
        id: "28byj48",
        label: "28BYJ-48 geared stepper",
        shaft_d: 5.0,
        shaft_flat: 3.0,
        double_flat: true,
        shaft_len: 10.0,
        boss_d: 9.0,
        boss_h: 1.5,
        holes: &[(17.5, -8.0), (-17.5, -8.0)],
        ear_holes: true,
        screw: "M3 (ear holes are 4.2)",
        thread_depth: 0.0,
        body_c: (0.0, -8.0),
        body: (28.0, 28.0),
        body_depth: 19.0,
        round_body: true,
        source: "Kiatronics 28BYJ-48",
    },
    // Pololu micro metal gearmotor drawing (https://www.pololu.com/file/0J949/micro-metal-gearmotors-dimensions.pdf):
    // gearbox face 12 x 10, shaft Ø3 with 2.5 across the D flat, 10 from the face including a
    // Ø4 x 0.7 collar, 2 x M1.6 holes 4.5 either side of the shaft, gearbox 9 long.
    Motor {
        id: "n20",
        label: "N20 micro gearmotor",
        shaft_d: 3.0,
        shaft_flat: 2.5,
        double_flat: false,
        shaft_len: 10.0,
        boss_d: 4.0,
        boss_h: 0.7,
        holes: &[(4.5, 0.0), (-4.5, 0.0)],
        ear_holes: false,
        screw: "M1.6",
        thread_depth: 0.0,
        body_c: (0.0, 0.0),
        body: (12.0, 10.0),
        body_depth: 9.0,
        round_body: false,
        source: "Pololu micro metal gearmotor",
    },
    // TowerPro SG90 (https://towerpro.com.tw/product/sg90-7/): body 22.7 x 12.2, 32.3 across the
    // tabs, tab underside 17 above the body bottom, case top 27. TowerPro publishes neither the
    // tab hole spacing nor the output shaft position, so no holes are listed: pass holes=.
    Motor {
        id: "sg90",
        label: "SG90 micro servo",
        shaft_d: 0.0,
        shaft_flat: 0.0,
        double_flat: false,
        shaft_len: 0.0,
        boss_d: 0.0,
        boss_h: 0.0,
        holes: &[],
        ear_holes: true,
        screw: "M2",
        thread_depth: 0.0,
        body_c: (0.0, 0.0),
        body: (22.7, 12.2),
        body_depth: 17.0,
        round_body: false,
        source: "TowerPro SG90",
    },
];

/// SG90 tab span and case height above the tab underside (TowerPro E = 32.3, C - F = 10).
pub const SG90_TABS: f64 = 32.3;
pub const SG90_ABOVE_TABS: f64 = 10.0;

pub fn motor(id: &str) -> Option<&'static Motor> {
    let key = id.to_ascii_lowercase().replace(['-', '_', ' '], "");
    let key = match key.as_str() {
        "nema17" | "17hs" | "nema" => "nema17",
        "28byj48" | "28byj" | "byj48" => "28byj48",
        "n20" | "micrometal" => "n20",
        "sg90" | "servo" | "9g" => "sg90",
        other => other,
    };
    MOTORS.iter().find(|m| m.id == key)
}

pub fn motor_ids() -> String {
    MOTORS.iter().map(|m| m.id).collect::<Vec<_>>().join(", ")
}

/// A roller (or bush) chain.
#[derive(Debug, Clone, Copy)]
pub struct Chain {
    pub id: &'static str,
    pub label: &'static str,
    pub pitch: f64,
    /// Roller (or bush) diameter d1 max.
    pub d1: f64,
    /// Inner width b1 min.
    pub b1: f64,
    pub source: &'static str,
}

pub const CHAINS: &[Chain] = &[
    // ISO 1395 Table 1M (04C bush chain = ANSI 25): p 6.35, d1 3.30, b1 3.18.
    // https://cdn.standards.iteh.ai/samples/5980/3643e934b5824ee2a3be7b132b849e6c/ISO-1395-1977.pdf
    Chain {
        id: "04c",
        label: "04C / ANSI 25",
        pitch: 6.35,
        d1: 3.30,
        b1: 3.18,
        source: "ISO 1395 Table 1M",
    },
    // ISO 1395 Table 1M (06C = ANSI 35): p 9.525, d1 5.08, b1 4.77.
    Chain {
        id: "06c",
        label: "06C / ANSI 35",
        pitch: 9.525,
        d1: 5.08,
        b1: 4.77,
        source: "ISO 1395 Table 1M",
    },
    // ISO 606 Table 1 (05B), Wippermann catalogue p. 22 agrees: p 8.00, d1 5.00, b1 3.00.
    // https://cdn.standards.iteh.ai/samples/4720/74f478bfa4594fa39ee87d765414e102/ISO-606-1994.pdf
    Chain {
        id: "05b",
        label: "05B",
        pitch: 8.0,
        d1: 5.0,
        b1: 3.0,
        source: "ISO 606 Table 1",
    },
];

pub fn chain(id: &str) -> Option<&'static Chain> {
    let key = id.to_ascii_lowercase().replace(['-', ' ', '#'], "");
    let key = match key.as_str() {
        "25" | "ansi25" | "04c" | "04" => "04c",
        "35" | "ansi35" | "06c" => "06c",
        other => other,
    };
    CHAINS.iter().find(|c| c.id == key)
}

pub fn chain_ids() -> String {
    "04C (= 25), 06C (= 35), 05B".into()
}
