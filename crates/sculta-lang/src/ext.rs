//! Opt-in extension functions for `Sculta-Pipe`.
//!
//! An opt-in crate (for example `sculta-mech`) can register functions that a script calls like a
//! built-in: `arm = link(60, hole=3) | move(0, 0, 4)`. Core binaries register nothing, so the
//! language, its spec and the MCP schemas are unchanged for them.
//!
//! An extension is consulted only after every built-in name and every `def` macro, so it can never
//! change the meaning of a script that already runs. A returned mesh takes the usual placement
//! keywords (`at=`, `rot=`, `z0=`) like any primitive; other values are returned as they are.

use sculta_core::{PolyMesh, Scene};
use std::collections::HashMap;
use std::sync::{Arc, RwLock};

/// A value passed to or returned from an extension function.
#[derive(Debug, Clone)]
pub enum ExtVal {
    Num(f64),
    Bool(bool),
    /// A string, or a bare selector word such as `x` or `top`.
    Str(String),
    List(Vec<ExtVal>),
    Mesh(Arc<PolyMesh>),
}

impl ExtVal {
    pub fn as_num(&self) -> Option<f64> {
        match self {
            Self::Num(n) => Some(*n),
            Self::Bool(b) => Some(if *b { 1.0 } else { 0.0 }),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            Self::Num(n) => Some(*n != 0.0),
            _ => None,
        }
    }

    pub fn as_list(&self) -> Option<&[ExtVal]> {
        match self {
            Self::List(v) => Some(v),
            _ => None,
        }
    }

    pub fn as_mesh(&self) -> Option<&Arc<PolyMesh>> {
        match self {
            Self::Mesh(m) => Some(m),
            _ => None,
        }
    }

    /// A list of numbers, such as `(lo, hi)` or `(x, y, z)`.
    pub fn as_nums(&self) -> Option<Vec<f64>> {
        self.as_list()?.iter().map(Self::as_num).collect()
    }
}

/// The arguments of one call, with the source name of every argument written as a bare name.
#[derive(Debug, Clone, Default)]
pub struct ExtArgs {
    pub pos: Vec<ExtVal>,
    pub kw: HashMap<String, ExtVal>,
    /// `Some("arm")` for a positional argument written as the bare name `arm`.
    pub pos_names: Vec<Option<String>>,
    /// Keyword to bare source name, as in `parent=base`.
    pub kw_names: HashMap<String, String>,
    /// Script line of the call, for error messages.
    pub line: usize,
    /// Operation id for meshes built by this call.
    pub op_id: u32,
}

impl ExtArgs {
    /// The value at position `idx` or under any of `keys`, keywords first.
    pub fn get(&self, idx: usize, keys: &[&str]) -> Option<&ExtVal> {
        keys.iter()
            .find_map(|k| self.kw.get(*k))
            .or_else(|| self.pos.get(idx))
    }

    /// The source name of the argument at position `idx` or under any of `keys`.
    pub fn name_of(&self, idx: usize, keys: &[&str]) -> Option<&str> {
        for k in keys {
            if self.kw.contains_key(*k) {
                return self.kw_names.get(*k).map(String::as_str);
            }
        }
        self.pos_names.get(idx).and_then(|n| n.as_deref())
    }
}

/// A set of functions that scripts can call.
pub trait Extension: Send + Sync {
    /// Every function name this extension answers.
    fn names(&self) -> &[&'static str];
    /// Evaluate `name`. Errors are reported as `line N: name(): <message>`.
    fn call(&self, scene: &mut Scene, name: &str, args: &ExtArgs) -> Result<ExtVal, String>;
}

static REGISTRY: RwLock<Vec<Arc<dyn Extension>>> = RwLock::new(Vec::new());

/// Make `ext`'s functions callable from every later evaluation in this process. Registering the
/// same extension twice has no further effect.
pub fn register_extension(ext: Arc<dyn Extension>) {
    let mut reg = REGISTRY
        .write()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if !reg.iter().any(|e| Arc::ptr_eq(e, &ext)) {
        reg.push(ext);
    }
}

/// Names of all registered extension functions.
pub fn extension_names() -> Vec<&'static str> {
    let reg = REGISTRY
        .read()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    reg.iter().flat_map(|e| e.names().iter().copied()).collect()
}

pub(crate) fn find(name: &str) -> Option<Arc<dyn Extension>> {
    let reg = REGISTRY
        .read()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    reg.iter().find(|e| e.names().contains(&name)).cloned()
}
