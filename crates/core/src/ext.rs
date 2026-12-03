//! Flatten a CAD model to line segments, packed door-swing curves and packed polylines (port of cadToExt / pickOrigin).
//! Coordinates are in drawing units relative to `origin`. Segments are stored as f32, exactly as the web app's Float32Array.

use crate::jsmath::{atan, atan2, cos, hypot, round, sin, tan, PI};
use crate::model::{Ent, Geom, Model, RotUnit};
use regex::Regex;
use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

#[derive(Clone, Debug, PartialEq)]
pub struct ExtLayer {
    /// None for the "(no layer)" slot 0
    pub id: Option<String>,
    pub name: String,
}

#[derive(Clone, Debug, Default)]
pub struct Ext {
    pub segs: Vec<f32>,
    pub seg_layer: Vec<i32>,
    pub seg_lw: Vec<f32>,
    pub curve_p: Vec<f64>,
    pub curve_l: Vec<i32>,
    pub curve_s: Vec<i32>,
    pub poly_p: Vec<f32>,
    pub poly_o: Vec<usize>,
    pub poly_l: Vec<i32>,
    pub poly_s: Vec<i32>,
    pub layers: Vec<ExtLayer>,
    pub origin: [f64; 2],
    pub unit_m: Option<f64>,
    pub insunits: Option<i32>,
    pub hidden_layers: usize,
    pub ent_start: Vec<i32>,
    pub ent_type: Vec<u8>,
    pub ent_layer: Vec<i32>,
    pub ent_block: Vec<i32>,
    pub block_names: Vec<String>,
    pub truncated_at: Option<usize>,
}

impl Ext {
    pub fn n_segs(&self) -> usize {
        self.segs.len() / 4
    }
    #[inline]
    pub fn seg(&self, i: usize) -> [f64; 4] {
        let s = &self.segs[4 * i..4 * i + 4];
        [s[0] as f64, s[1] as f64, s[2] as f64, s[3] as f64]
    }
    pub fn n_curves(&self) -> usize {
        self.curve_l.len()
    }
    pub fn curve(&self, i: usize) -> [[f64; 2]; 4] {
        let p = &self.curve_p[8 * i..8 * i + 8];
        [[p[0], p[1]], [p[2], p[3]], [p[4], p[5]], [p[6], p[7]]]
    }
    pub fn n_polys(&self) -> usize {
        self.poly_l.len()
    }
    pub fn poly(&self, i: usize) -> &[f32] {
        &self.poly_p[self.poly_o[i]..self.poly_o[i + 1]]
    }
}

pub fn unit_metres(insunits: Option<i32>) -> Option<f64> {
    match insunits? {
        1 => Some(0.0254),
        2 => Some(0.3048),
        4 => Some(0.001),
        5 => Some(0.01),
        6 => Some(1.0),
        14 => Some(0.1),
        _ => None,
    }
}

/// Origin for the flattened drawing: median of up to ~20,000 sample points, a multiple of 6000 units (whole units for inches
/// and feet); [0,0] unless the drawing is centred beyond 1,048,576 units (or `always`).
pub fn pick_origin(ents: &[Ent], insunits: Option<i32>, always: bool) -> [f64; 2] {
    let n = ents.len();
    let step = ((n as f64 / 10000.0).ceil() as usize).max(1);
    let (mut xs, mut ys) = (Vec::new(), Vec::new());
    let mut add = |p: [f64; 2]| {
        if p[0].is_finite() && p[1].is_finite() {
            xs.push(p[0]);
            ys.push(p[1]);
        }
    };
    let mut i = 0;
    while i < n {
        match &ents[i].g {
            Geom::Line { a, b } => {
                add(*a);
                add(*b);
            }
            Geom::Poly { v, .. } => {
                if let (Some(f), Some(l)) = (v.first(), v.last()) {
                    add([f[0], f[1]]);
                    add([l[0], l[1]]);
                }
            }
            Geom::Arc { c, .. } | Geom::Circle { c, .. } | Geom::Ellipse { c, .. } => add(*c),
            Geom::Insert { p, .. } => add(*p),
        }
        i += step;
    }
    if xs.is_empty() {
        return [0.0, 0.0];
    }
    let q = if insunits == Some(1) || insunits == Some(2) {
        1.0
    } else {
        6000.0
    };
    let med = |a: &mut Vec<f64>| {
        a.sort_by(|p, q| crate::jsmath::cmp(*p, *q));
        a[a.len() >> 1]
    };
    let mx = med(&mut xs);
    let my = med(&mut ys);
    if !always && mx.abs() <= 1048576.0 && my.abs() <= 1048576.0 {
        return [0.0, 0.0];
    }
    [round(mx / q) * q, round(my / q) * q]
}

#[derive(Clone, Copy)]
struct Xf {
    bx: f64,
    by: f64,
    sx: f64,
    sy: f64,
    px: f64,
    py: f64,
    c: f64,
    s: f64,
}

struct Flat<'a> {
    model: &'a Model,
    ox: f64,
    oy: f64,
    max_segs: usize,
    truncated: bool,
    segs: Vec<f32>,
    seg_layer: Vec<i32>,
    curve_p: Vec<f64>,
    curve_l: Vec<i32>,
    curve_s: Vec<i32>,
    poly_p: Vec<f32>,
    poly_o: Vec<usize>,
    poly_l: Vec<i32>,
    poly_s: Vec<i32>,
    layer_idx: HashMap<Arc<str>, i32>,
    layers: Vec<ExtLayer>,
    ent_start: Vec<i32>,
    ent_type: Vec<u8>,
    ent_layer: Vec<i32>,
    ent_block: Vec<i32>,
    block_names: Vec<String>,
    block_idx: HashMap<Arc<str>, i32>,
    top_i: usize,
    stack: Vec<Xf>,
}

fn door_res() -> &'static (Regex, Regex, Regex) {
    static R: OnceLock<(Regex, Regex, Regex)> = OnceLock::new();
    R.get_or_init(|| {
        (
            Regex::new(r"(?i)(^|[^a-z])(doors?|dr|leaf)([^a-z]|$)|^d[0-9]{2}").unwrap(),
            Regex::new(r"(?i)window|handle|ironmongery|closer|tag|symbol|outdoor").unwrap(),
            Regex::new(r" \{\*U[0-9A-F]+\}$").unwrap(),
        )
    })
}

/// Block name without the anonymous-copy suffix " {*U123}" that dynamic block copies carry.
pub fn strip_dyn_suffix(name: &str) -> String {
    door_res().2.replace(name, "").into_owned()
}

impl<'a> Flat<'a> {
    #[inline]
    fn t(&self, pt: [f64; 2]) -> [f64; 2] {
        let mut p = pt;
        for x in self.stack.iter().rev() {
            let xx = (p[0] - x.bx) * x.sx;
            let yy = (p[1] - x.by) * x.sy;
            p = [x.px + xx * x.c - yy * x.s, x.py + xx * x.s + yy * x.c];
        }
        [p[0] - self.ox, p[1] - self.oy]
    }
    fn layer(&mut self, name: &Arc<str>) -> i32 {
        if let Some(&i) = self.layer_idx.get(name) {
            return i;
        }
        let i = self.layers.len() as i32;
        self.layer_idx.insert(name.clone(), i);
        self.layers.push(ExtLayer {
            id: Some(name.to_string()),
            name: name.to_string(),
        });
        i
    }
    #[inline]
    fn seg(&mut self, p: [f64; 2], q: [f64; 2], li: i32) {
        if self.seg_layer.len() >= self.max_segs {
            self.truncated = true;
            return;
        }
        self.segs
            .extend_from_slice(&[p[0] as f32, p[1] as f32, q[0] as f32, q[1] as f32]);
        self.seg_layer.push(li);
    }
    fn arc_out(&mut self, cx: f64, cy: f64, r: f64, a0: f64, a1: f64, li: i32) {
        if self.truncated {
            return;
        }
        let mut sw = a1 - a0;
        if !sw.is_finite() {
            return;
        }
        while sw <= 0.0 {
            sw += 2.0 * PI;
        }
        if sw > 2.0 * PI {
            sw = 2.0 * PI;
        }
        let n = ((sw / (PI / 18.0)).ceil() as usize).max(4);
        let mut prev = self.t([cx + r * cos(a0), cy + r * sin(a0)]);
        let pb = self.poly_p.len();
        let s0 = self.seg_layer.len() as i32;
        self.poly_p.push(prev[0] as f32);
        self.poly_p.push(prev[1] as f32);
        for i in 1..=n {
            let a = a0 + sw * i as f64 / n as f64;
            let q = self.t([cx + r * cos(a), cy + r * sin(a)]);
            self.seg(prev, q, li);
            self.poly_p.push(q[0] as f32);
            self.poly_p.push(q[1] as f32);
            prev = q;
        }
        if self.truncated {
            self.poly_p.truncate(pb);
            return;
        }
        if sw <= 2.1 {
            let k = 4.0 / 3.0 * tan(sw / 4.0);
            let (c0, s0_, c1, s1) = (cos(a0), sin(a0), cos(a0 + sw), sin(a0 + sw));
            let pts = [
                [cx + r * c0, cy + r * s0_],
                [cx + r * (c0 - k * s0_), cy + r * (s0_ + k * c0)],
                [cx + r * (c1 + k * s1), cy + r * (s1 - k * c1)],
                [cx + r * c1, cy + r * s1],
            ];
            for p in pts {
                let q = self.t(p);
                self.curve_p.push(q[0]);
                self.curve_p.push(q[1]);
            }
            self.curve_s.push(s0);
            self.curve_l.push(li);
        }
        self.poly_o.push(pb);
        self.poly_s.push(s0);
        self.poly_l.push(li);
    }
    fn emit(
        &mut self,
        list: &'a [Ent],
        inh_layer: Option<&Arc<str>>,
        depth: usize,
        force: Option<&Arc<str>>,
    ) {
        let model = self.model;
        for e in list {
            if self.truncated {
                return;
            }
            if depth == 0 {
                let ti = self.top_i;
                self.ent_start[ti] = self.seg_layer.len() as i32;
                self.ent_type[ti] = e.type_code();
                if let Geom::Insert { name: Some(nm), .. } = &e.g {
                    let bi = match self.block_idx.get(nm) {
                        Some(&b) => b,
                        None => {
                            let b = self.block_names.len() as i32;
                            self.block_names.push(nm.to_string());
                            self.block_idx.insert(nm.clone(), b);
                            b
                        }
                    };
                    self.ent_block[ti] = bi;
                }
                self.top_i += 1;
            }
            let lname: Arc<str> = match force {
                Some(f) => f.clone(),
                None => match inh_layer {
                    Some(inh) if &*e.layer == "0" => inh.clone(),
                    _ => e.layer.clone(),
                },
            };
            if model.hidden.contains(&*lname) {
                continue;
            }
            let li = self.layer(&lname);
            if depth == 0 {
                self.ent_layer[self.top_i - 1] = li;
            }
            match &e.g {
                Geom::Line { a, b } => {
                    let (p, q) = (self.t(*a), self.t(*b));
                    self.seg(p, q, li);
                }
                Geom::Poly { v, closed } => {
                    let n = v.len();
                    let last = if *closed { n } else { n.saturating_sub(1) };
                    for i in 0..last {
                        if self.truncated {
                            return;
                        }
                        let p = v[i];
                        let q = v[(i + 1) % n];
                        if p[2].abs() > 1e-9 {
                            let th = 4.0 * atan(p[2]);
                            let dx = q[0] - p[0];
                            let dy = q[1] - p[1];
                            let ch = hypot(dx, dy);
                            if ch < 1e-12 {
                                continue;
                            }
                            let r = ch / (2.0 * sin(th.abs() / 2.0));
                            let mx = (p[0] + q[0]) / 2.0;
                            let my = (p[1] + q[1]) / 2.0;
                            let h = r * cos(th.abs() / 2.0);
                            let sgn = if th > 0.0 { 1.0 } else { -1.0 };
                            let cx = mx - sgn * h * dy / ch;
                            let cy = my + sgn * h * dx / ch;
                            let a0 = atan2(p[1] - cy, p[0] - cx);
                            let a1 = atan2(q[1] - cy, q[0] - cx);
                            if th > 0.0 {
                                self.arc_out(cx, cy, r, a0, a1, li);
                            } else {
                                self.arc_out(cx, cy, r, a1, a0, li);
                            }
                        } else {
                            let (pp, qq) = (self.t([p[0], p[1]]), self.t([q[0], q[1]]));
                            self.seg(pp, qq, li);
                        }
                    }
                }
                Geom::Arc { c, r, a0, a1 } => self.arc_out(c[0], c[1], *r, *a0, *a1, li),
                Geom::Circle { c, r } => self.arc_out(c[0], c[1], *r, 0.0, 2.0 * PI, li),
                Geom::Ellipse {
                    c,
                    maj,
                    ratio,
                    a0,
                    a1,
                } => {
                    let big_r = hypot(maj[0], maj[1]);
                    let ang = atan2(maj[1], maj[0]);
                    let r2 = big_r * ratio;
                    let mut sw = a1 - a0;
                    if sw <= 0.0 {
                        sw += 2.0 * PI;
                    }
                    let n = 24;
                    let mut prev: Option<[f64; 2]> = None;
                    for i in 0..=n {
                        let t = a0 + sw * i as f64 / n as f64;
                        let x = big_r * cos(t);
                        let y = r2 * sin(t);
                        let q = self.t([
                            c[0] + x * cos(ang) - y * sin(ang),
                            c[1] + x * sin(ang) + y * cos(ang),
                        ]);
                        if let Some(p) = prev {
                            self.seg(p, q, li);
                        }
                        prev = Some(q);
                    }
                }
                Geom::Insert {
                    name,
                    p,
                    sx,
                    sy,
                    rot,
                } => {
                    if depth >= 8 {
                        continue;
                    }
                    let nm = match name {
                        Some(n) => n,
                        None => continue,
                    };
                    let b = match model.blocks.get(nm) {
                        Some(b) => b,
                        None => continue,
                    };
                    let rr = if model.rot_unit == RotUnit::Deg {
                        rot * PI / 180.0
                    } else {
                        *rot
                    };
                    let (c, s) = (cos(rr), sin(rr));
                    // a block whose name says it is a door is treated as a door whatever layer its parts are on
                    let f: Option<Arc<str>> = match force {
                        Some(f) => Some(f.clone()),
                        None => {
                            let (door, not_door, _) = door_res();
                            if door.is_match(nm) && !not_door.is_match(nm) {
                                Some(Arc::from(
                                    format!("BLOCK: {}", strip_dyn_suffix(nm)).as_str(),
                                ))
                            } else {
                                None
                            }
                        }
                    };
                    self.stack.push(Xf {
                        bx: b.base[0],
                        by: b.base[1],
                        sx: *sx,
                        sy: *sy,
                        px: p[0],
                        py: p[1],
                        c,
                        s,
                    });
                    self.emit(&b.ents, Some(&lname), depth + 1, f.as_ref());
                    self.stack.pop();
                }
            }
        }
    }
}

pub struct ExtOptions {
    /// Some(origin) forces one; `always` shifts even a small drawing (tests)
    pub origin: Option<[f64; 2]>,
    pub always: bool,
    pub max_segs: usize,
}
impl Default for ExtOptions {
    fn default() -> Self {
        ExtOptions {
            origin: None,
            always: false,
            max_segs: 30_000_000,
        }
    }
}

pub fn cad_to_ext(model: &Model, opt: &ExtOptions) -> Ext {
    let origin = opt
        .origin
        .unwrap_or_else(|| pick_origin(&model.ents, model.insunits, opt.always));
    let n_top = model.ents.len();
    let mut f = Flat {
        model,
        ox: origin[0],
        oy: origin[1],
        max_segs: if opt.max_segs > 0 {
            opt.max_segs
        } else {
            30_000_000
        },
        truncated: false,
        segs: Vec::new(),
        seg_layer: Vec::new(),
        curve_p: Vec::new(),
        curve_l: Vec::new(),
        curve_s: Vec::new(),
        poly_p: Vec::new(),
        poly_o: Vec::new(),
        poly_l: Vec::new(),
        poly_s: Vec::new(),
        layer_idx: HashMap::new(),
        layers: vec![ExtLayer {
            id: None,
            name: "(no layer)".into(),
        }],
        ent_start: vec![0; n_top + 1],
        ent_type: vec![0; n_top],
        ent_layer: vec![-1; n_top],
        ent_block: vec![-1; n_top],
        block_names: Vec::new(),
        block_idx: HashMap::new(),
        top_i: 0,
        stack: Vec::new(),
    };
    f.emit(&model.ents, None, 0, None);
    let n_seg = f.seg_layer.len() as i32;
    for k in f.top_i..=n_top {
        f.ent_start[k] = n_seg;
    }
    let mut poly_o = f.poly_o;
    poly_o.push(f.poly_p.len());
    Ext {
        seg_lw: vec![0.0; f.seg_layer.len()],
        segs: f.segs,
        seg_layer: f.seg_layer,
        curve_p: f.curve_p,
        curve_l: f.curve_l,
        curve_s: f.curve_s,
        poly_p: f.poly_p,
        poly_o,
        poly_l: f.poly_l,
        poly_s: f.poly_s,
        layers: f.layers,
        origin,
        unit_m: unit_metres(model.insunits),
        insunits: model.insunits,
        hidden_layers: model.hidden.len(),
        ent_start: f.ent_start,
        ent_type: f.ent_type,
        ent_layer: f.ent_layer,
        ent_block: f.ent_block,
        block_names: f.block_names,
        truncated_at: if f.truncated {
            Some(n_seg as usize)
        } else {
            None
        },
    }
}
