//! The normalised CAD model both readers return (same shape as the web app's `{ ents, blocks, layers, hidden, insunits, rotUnit }`).

use std::collections::{HashMap, HashSet};
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq)]
pub enum Geom {
    Line {
        a: [f64; 2],
        b: [f64; 2],
    },
    /// vertices `[x, y, bulge]`
    Poly {
        v: Vec<[f64; 3]>,
        closed: bool,
    },
    Arc {
        c: [f64; 2],
        r: f64,
        a0: f64,
        a1: f64,
    },
    Circle {
        c: [f64; 2],
        r: f64,
    },
    Ellipse {
        c: [f64; 2],
        maj: [f64; 2],
        ratio: f64,
        a0: f64,
        a1: f64,
    },
    Insert {
        name: Option<Arc<str>>,
        p: [f64; 2],
        sx: f64,
        sy: f64,
        rot: f64,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Ent {
    pub g: Geom,
    pub layer: Arc<str>,
}

impl Ent {
    /// The element type code the app stores in `entType` (line 1, poly 2, arc 3, circle 4, ellipse 5, insert 6).
    pub fn type_code(&self) -> u8 {
        match self.g {
            Geom::Line { .. } => 1,
            Geom::Poly { .. } => 2,
            Geom::Arc { .. } => 3,
            Geom::Circle { .. } => 4,
            Geom::Ellipse { .. } => 5,
            Geom::Insert { .. } => 6,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Block {
    pub base: [f64; 2],
    pub ents: Vec<Ent>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotUnit {
    Rad,
    Deg,
}

#[derive(Clone, Debug, Default)]
pub struct ReadInfo {
    pub format: String,
    pub version: String,
    pub release: u32,
    pub entities: usize,
    pub errors: usize,
    pub skipped: usize,
    pub polyface_skipped: usize,
    pub dynamic_blocks: usize,
    pub mirrored: usize,
    pub xrefs: Vec<String>,
    pub bytes: usize,
    pub ms: f64,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub ents: Vec<Ent>,
    pub blocks: HashMap<Arc<str>, Block>,
    pub layers: Vec<String>,
    pub hidden: HashSet<String>,
    pub insunits: Option<i32>,
    pub rot_unit: RotUnit,
    pub info: ReadInfo,
}

/// Insertion-ordered map with JS `Map` semantics: setting an existing key keeps its place and replaces the value.
#[derive(Clone, Debug)]
pub struct OrdMap<K: std::hash::Hash + Eq + Clone, V> {
    pub keys: Vec<K>,
    pub vals: Vec<V>,
    idx: HashMap<K, usize>,
}

impl<K: std::hash::Hash + Eq + Clone, V> Default for OrdMap<K, V> {
    fn default() -> Self {
        OrdMap {
            keys: Vec::new(),
            vals: Vec::new(),
            idx: HashMap::new(),
        }
    }
}

impl<K: std::hash::Hash + Eq + Clone, V> OrdMap<K, V> {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set(&mut self, k: K, v: V) {
        if let Some(&i) = self.idx.get(&k) {
            self.vals[i] = v;
        } else {
            self.idx.insert(k.clone(), self.keys.len());
            self.keys.push(k);
            self.vals.push(v);
        }
    }
    pub fn get(&self, k: &K) -> Option<&V> {
        self.idx.get(k).map(|&i| &self.vals[i])
    }
    pub fn get_mut(&mut self, k: &K) -> Option<&mut V> {
        match self.idx.get(k) {
            Some(&i) => Some(&mut self.vals[i]),
            None => None,
        }
    }
    pub fn has(&self, k: &K) -> bool {
        self.idx.contains_key(k)
    }
    pub fn len(&self) -> usize {
        self.keys.len()
    }
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
    pub fn iter(&self) -> impl Iterator<Item = (&K, &V)> {
        self.keys.iter().zip(self.vals.iter())
    }
}
