//! Movable joints, gears, pulleys and compliant mechanisms for Sculta.
//!
//! An opt-in crate: it registers extra `Sculta-Pipe` functions through
//! [`sculta_lang::ext`], collects the joints and couplings a script declares, solves the
//! mechanism's motion and reports travel, binding, swept interference and printability checks.

pub mod analysis;
pub mod apng;
pub mod bevel;
pub mod cams;
pub mod compliant;
pub mod decl;
pub mod drives;
pub mod ext;
pub mod friction;
pub mod gears;
pub mod glb_anim;
pub mod hardware;
pub mod linkages;
pub mod loads;
pub mod materials;
pub mod mechanism;
pub mod parts;
pub mod printed;
pub mod pulley;
pub mod rigid;
pub mod session;
pub mod spec;
pub mod sweep;
