//! Standard hardware and drive interfaces: shafts, couplers, motor mounts, bearing seats, bushings, sprockets and chains, belt profiles, marble-run parts.

use crate::ext::Area;
use sculta_core::Scene;
use sculta_lang::ext::{ExtArgs, ExtVal};

/// Function names this module adds to `Sculta-Pipe`.
pub const NAMES: &[&str] = &[];

/// Lines for `sculta-mech spec`.
pub const SPEC: &str = "";

pub const AREA: Area = Area {
    names: NAMES,
    spec: SPEC,
    call,
};

/// Run one of this module's functions; `None` when `name` is not one of them.
fn call(_scene: &mut Scene, name: &str, _args: &ExtArgs) -> Option<Result<ExtVal, String>> {
    if !NAMES.contains(&name) {
        return None;
    }
    None
}
