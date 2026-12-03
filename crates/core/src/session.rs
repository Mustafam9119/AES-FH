//! The app-level workflow the web app runs in app_body.html: load -> unit check -> layer roles -> detect walls and doors
//! (with A-WALL-PATT pairs) -> Detect furniture -> calculate coverage (crop, grid, obstructions, pockets, evaluate),
//! including the crop auto-fix. The desktop UI and the command line both drive this.

use crate::detect::{
    auto_crop, detect_door_clusters, detect_doors, detect_walls_geometry, sniff_units, Door,
    UnitCount, WallOpts,
};
use crate::ext::{cad_to_ext, strip_dyn_suffix, Ext, ExtOptions};
use crate::furniture::{block_kind, layer_furniture_role};
use crate::grid::{
    add_obstructions, build_grid, drop_soft_pockets, evaluate, hose_distance, inside_mask,
    raster_line, rasterise, Evaluation, Extra, Grid, ObsInfo, PocketInfo, Source,
};
use crate::jsmath::{hypot, round};
use crate::layers::{parse_layer, LayerInfo};
use crate::model::Model;
use std::collections::HashSet;

pub const ROLE_OPTS: [&str; 8] = [
    "wall",
    "door",
    "window",
    "opening",
    "obstruction",
    "loose",
    "stair",
    "ignore",
];

pub fn intern_role(r: &str) -> &'static str {
    ROLE_OPTS
        .iter()
        .copied()
        .find(|&x| x == r)
        .unwrap_or(if r == "unassigned" {
            "unassigned"
        } else {
            "ignore"
        })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SrcType {
    Appliance,
    Feed,
    Attack,
    Internal,
}

#[derive(Clone, Debug)]
pub struct Mark {
    pub typ: SrcType,
    pub x: f64,
    pub y: f64,
    pub n: usize,
}

#[derive(Clone, Debug)]
pub struct Settings {
    pub hose_ext: f64,
    pub hose_int: f64,
    pub stream: f64,
    pub cell: f64,
    pub loose_blocks: bool,
}
impl Default for Settings {
    fn default() -> Self {
        Settings {
            hose_ext: 60.0,
            hose_int: 30.0,
            stream: 10.0,
            cell: 0.2,
            loose_blocks: false,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct PattInfo {
    pub layers: usize,
    pub kept: usize,
    pub dropped: usize,
}

#[derive(Clone, Debug)]
pub struct RunResult {
    pub grid: Grid,
    pub inside: Vec<u8>,
    pub eval: Evaluation,
    pub cell_used: f64,
    pub cell_asked: f64,
    pub obs_info: Option<ObsInfo>,
    pub pocket: PocketInfo,
    /// nothing enclosed: walls inside the crop
    pub diag_walls_in: Option<usize>,
}

pub struct Session {
    pub ext: Ext,
    pub unit_m: f64,
    pub unit_guessed: bool,
    pub unit_fix: Option<UnitCount>,
    pub layer_info: Vec<LayerInfo>,
    pub roles: Vec<&'static str>,
    pub geo_mode: bool,
    /// layer index of "(removed by you)", or -1
    pub rm_layer: i32,
    pub is_wall: Option<Vec<u8>>,
    pub soft_seg: Option<Vec<u8>>,
    pub patt: Option<PattInfo>,
    pub doors: Vec<Door>,
    pub crop: Option<[f64; 4]>,
    pub crop_note: Option<String>,
    pub obs_seg: Option<Vec<u8>>,
    pub loose_seg: Option<Vec<u8>>,
    pub is_obs: Option<Vec<u8>>,
    pub is_loose: Option<Vec<u8>>,
    pub extra: Extra,
    pub src: Vec<Mark>,
    pub settings: Settings,
    pub result: Option<RunResult>,
    /// Some(1:N) when the drawing is a PDF page
    pub pdf_scale: Option<f64>,
}

fn blank_info() -> LayerInfo {
    LayerInfo {
        name: String::new(),
        base: String::new(),
        via: vec![],
        role: "ignore",
        std: "",
        why: String::new(),
        pairs_only: false,
    }
}

impl Session {
    /// finishCad + setupLayers: flatten, check the units against door swings, classify the layers.
    pub fn from_model(model: &Model) -> Session {
        let ext = cad_to_ext(model, &ExtOptions::default());
        Self::from_ext(ext)
    }
    /// A vector PDF page: drawing units are PDF points, metres per point from the drawing scale (1:scale).
    pub fn from_pdf(ext: Ext, scale: f64) -> Session {
        let mut s = Self::from_ext(ext);
        s.unit_fix = None;
        s.unit_guessed = false;
        s.pdf_scale = Some(scale);
        s.unit_m = crate::pdf::PT_MM * scale / 1000.0;
        s
    }
    pub fn set_pdf_scale(&mut self, scale: f64) {
        self.pdf_scale = Some(scale);
        self.unit_m = crate::pdf::PT_MM * scale / 1000.0;
    }
    pub fn from_ext(ext: Ext) -> Session {
        let layer_info: Vec<LayerInfo> = ext
            .layers
            .iter()
            .map(|l| {
                if l.id.is_none() {
                    blank_info()
                } else {
                    parse_layer(&l.name)
                }
            })
            .collect();
        let roles0: Vec<&'static str> = layer_info.iter().map(|p| p.role).collect();
        let sn = sniff_units(&ext, &|i| roles0[i as usize]);
        let fix = sn.as_ref().and_then(|s| s.check(ext.unit_m));
        let mut um = ext.unit_m;
        if let Some(f) = &fix {
            um = Some(f.unit_m);
        }
        let roles = roles0.clone();
        let geo_mode =
            ext.layers.len() <= 1 || !roles.iter().any(|&r| r == "wall" || r == "opening");
        Session {
            unit_m: um.unwrap_or(0.001),
            unit_guessed: um.is_none(),
            unit_fix: fix,
            ext,
            layer_info,
            roles,
            geo_mode,
            rm_layer: -1,
            is_wall: None,
            soft_seg: None,
            patt: None,
            doors: Vec::new(),
            crop: None,
            crop_note: None,
            obs_seg: None,
            loose_seg: None,
            is_obs: None,
            is_loose: None,
            extra: Extra::default(),
            src: Vec::new(),
            settings: Settings::default(),
            result: None,
            pdf_scale: None,
        }
    }

    pub fn real_layer_count(&self) -> usize {
        self.ext.layers.len() - if self.rm_layer >= 0 { 1 } else { 0 }
    }

    /// roles as detection sees them; behaves exactly as before when nothing is removed
    pub fn detect_role(&self, i: i32) -> &'static str {
        let r = self.rm_layer;
        if r < 0 {
            return self.roles[i as usize];
        }
        if i == r {
            return "ignore";
        }
        if self.real_layer_count() > 1 {
            self.roles[i as usize]
        } else if self.roles[i as usize] == "ignore" {
            "unassigned"
        } else {
            self.roles[i as usize]
        }
    }

    /// Detect walls and doors (the app's detect()).
    pub fn detect(&mut self) {
        let m = self.unit_m;
        let rr = self.rm_layer;
        let geo = self.geo_mode;
        let roles = self.roles.clone();
        let det_roles: Vec<&'static str> = (0..self.ext.layers.len() as i32)
            .map(|i| self.detect_role(i))
            .collect();
        let role_of = |i: i32| det_roles[i as usize];
        self.patt = None;
        self.soft_seg = None;
        let mut is_wall: Vec<u8>;
        if geo {
            let use_roles = self.real_layer_count() > 1 || rr >= 0;
            let opts = WallOpts {
                role_of: if use_roles { Some(&role_of) } else { None },
                ..Default::default()
            };
            is_wall = detect_walls_geometry(&self.ext, m, &opts);
            for (i, w) in is_wall.iter_mut().enumerate() {
                if roles[self.ext.seg_layer[i] as usize] == "obstruction" {
                    *w = 0;
                }
            }
        } else {
            is_wall = self
                .ext
                .seg_layer
                .iter()
                .map(|&l| matches!(roles[l as usize], "wall" | "window" | "opening") as u8)
                .collect();
        }
        if rr >= 0 {
            for (i, w) in is_wall.iter_mut().enumerate() {
                if self.ext.seg_layer[i] == rr {
                    *w = 0;
                }
            }
        }
        if !geo {
            // wall pattern layers (A-WALL-PATT): keep only lines with a parallel partner at wall thickness (85–300 mm)
            let pl: HashSet<i32> = self
                .layer_info
                .iter()
                .enumerate()
                .filter(|(i, p)| p.pairs_only && roles[*i] == "wall")
                .map(|(i, _)| i as i32)
                .collect();
            if !pl.is_empty() {
                let ro = |l: i32| if pl.contains(&l) { "wall" } else { "ignore" };
                let pairs = detect_walls_geometry(
                    &self.ext,
                    m,
                    &WallOpts {
                        role_of: Some(&ro),
                        thick: 1e9,
                        min_t: 0.085,
                        max_t: 0.3,
                        ..Default::default()
                    },
                );
                let (mut kept, mut dropped) = (0, 0);
                let mut soft = vec![0u8; is_wall.len()];
                for i in 0..is_wall.len() {
                    if pl.contains(&self.ext.seg_layer[i]) {
                        if pairs[i] != 0 {
                            kept += 1;
                            soft[i] = 1;
                        } else {
                            is_wall[i] = 0;
                            dropped += 1;
                        }
                    }
                }
                self.soft_seg = Some(soft);
                self.patt = Some(PattInfo {
                    layers: pl.len(),
                    kept,
                    dropped,
                });
            }
        }
        let mut doors = detect_doors(&self.ext, m, &role_of, geo);
        if !geo {
            for d in detect_door_clusters(&self.ext, m, &role_of) {
                if !doors
                    .iter()
                    .any(|e| hypot(e.hx - d.hx, e.hy - d.hy) * m < 0.15)
                {
                    doors.push(d);
                }
            }
        }
        self.doors = doors;
        if self.crop.is_none() {
            self.crop = auto_crop(&self.ext, &is_wall, m, 15.0);
        }
        self.is_wall = Some(is_wall);
        self.result = None;
        self.update_obs();
    }

    /// Obstruction and loose flags follow the layer roles at once.
    pub fn update_obs(&mut self) {
        let lb = self.settings.loose_blocks;
        let rr = self.rm_layer;
        let roles = &self.roles;
        let (x, y) = (self.obs_seg.as_ref(), self.loose_seg.as_ref());
        let hard = |l: usize| matches!(roles[l], "wall" | "door" | "window" | "opening");
        let mut any_o = x.is_some() || (lb && y.is_some());
        let mut any_l = y.is_some();
        for &r in roles.iter() {
            if r == "obstruction" || (lb && r == "loose") {
                any_o = true;
            }
            if r == "loose" {
                any_l = true;
            }
        }
        let l = &self.ext.seg_layer;
        self.is_obs = if any_o {
            Some(
                l.iter()
                    .enumerate()
                    .map(|(i, &li)| {
                        let lu = li as usize;
                        (li != rr
                            && (roles[lu] == "obstruction"
                                || (lb && roles[lu] == "loose")
                                || (!hard(lu)
                                    && (x.map_or(false, |v| v[i] != 0)
                                        || (lb && y.map_or(false, |v| v[i] != 0))))))
                            as u8
                    })
                    .collect(),
            )
        } else {
            None
        };
        self.is_loose = if any_l && !lb {
            Some(
                l.iter()
                    .enumerate()
                    .map(|(i, &li)| {
                        let lu = li as usize;
                        (li != rr
                            && (roles[lu] == "loose"
                                || (y.map_or(false, |v| v[i] != 0)
                                    && !hard(lu)
                                    && !x.map_or(false, |v| v[i] != 0))))
                            as u8
                    })
                    .collect(),
            )
        } else {
            None
        };
    }

    /// Detect furniture: returns (fixed layer names, loose layer names, fixed blocks, loose blocks, block names).
    pub fn detect_furniture(&mut self) -> (Vec<String>, Vec<String>, usize, usize, Vec<String>) {
        let (mut fixed_l, mut loose_l) = (Vec::new(), Vec::new());
        for i in 1..self.ext.layers.len() {
            if i as i32 == self.rm_layer {
                continue;
            }
            let base = if self.layer_info[i].base.is_empty() {
                self.ext.layers[i].name.clone()
            } else {
                self.layer_info[i].base.clone()
            };
            if matches!(self.roles[i], "wall" | "door" | "window" | "opening") {
                continue;
            }
            let role = match layer_furniture_role(&base) {
                Some(r) => r,
                None => continue,
            };
            if self.roles[i] == role {
                continue;
            }
            self.roles[i] = role;
            let list = if role == "loose" {
                &mut loose_l
            } else {
                &mut fixed_l
            };
            if !list.contains(&base) {
                list.push(base);
            }
        }
        let (mut n_f, mut n_l) = (0, 0);
        let mut names: Vec<String> = Vec::new();
        let bn: Vec<String> = self
            .ext
            .block_names
            .iter()
            .map(|n| strip_dyn_suffix(n))
            .collect();
        let kind: Vec<u8> = bn.iter().map(|n| block_kind(n)).collect();
        let es = &self.ext.ent_start;
        let n = self.ext.seg_layer.len();
        let mut x = self.obs_seg.take();
        let mut y: Option<Vec<u8>> = None;
        for e in 0..es.len().saturating_sub(1) {
            let b = self.ext.ent_block[e];
            if b < 0 || kind[b as usize] == 0 || es[e] == es[e + 1] {
                continue;
            }
            let arr = if kind[b as usize] == 1 {
                x.get_or_insert_with(|| vec![0u8; n])
            } else {
                y.get_or_insert_with(|| vec![0u8; n])
            };
            for i in es[e]..es[e + 1] {
                arr[i as usize] = 1;
            }
            if kind[b as usize] == 1 {
                n_f += 1;
            } else {
                n_l += 1;
            }
            if !names.contains(&bn[b as usize]) {
                names.push(bn[b as usize].clone());
            }
        }
        self.obs_seg = x;
        self.loose_seg = y;
        self.update_obs();
        (fixed_l, loose_l, n_f, n_l, names)
    }

    fn in_crop(c: &[f64; 4], x: f64, y: f64) -> bool {
        x >= c[0] && x <= c[2] && y >= c[1] && y <= c[3]
    }

    /// The crop around the building that holds the hydrants: walls within hose reach of a placed source, largest cluster of them.
    pub fn crop_around_sources(&self) -> Option<[f64; 4]> {
        let is_wall = self.is_wall.as_ref()?;
        if self.src.is_empty() {
            return None;
        }
        let m = self.unit_m;
        let reach = (self.settings.hose_ext + 15.0) / m;
        let r2 = reach * reach;
        let near: Vec<u8> = is_wall
            .iter()
            .enumerate()
            .map(|(i, &w)| {
                if w == 0 {
                    return 0;
                }
                let s = self.ext.seg(i);
                let x = (s[0] + s[2]) / 2.0;
                let y = (s[1] + s[3]) / 2.0;
                self.src
                    .iter()
                    .any(|s| (s.x - x).powi(2) + (s.y - y).powi(2) < r2) as u8
            })
            .collect();
        let mut c = auto_crop(&self.ext, &near, m, 15.0)?;
        let mg = 15.0 / m;
        for s in &self.src {
            c = [
                c[0].min(s.x - mg),
                c[1].min(s.y - mg),
                c[2].max(s.x + mg),
                c[3].max(s.y + mg),
            ];
        }
        Some(c)
    }

    /// Calculate coverage (the app's run()). Err when nothing can be calculated yet.
    pub fn run(&mut self) -> Result<(), String> {
        self.run_inner(false)
    }

    fn run_inner(&mut self, retried: bool) -> Result<(), String> {
        if self.is_wall.is_none() {
            self.detect();
        }
        let m = self.unit_m;
        if !retried {
            self.crop_note = None;
        }
        if self.crop.is_none() {
            self.crop = auto_crop(&self.ext, self.is_wall.as_ref().unwrap(), m, 15.0);
        }
        if let Some(crop) = self.crop {
            let out: Vec<&Mark> = self
                .src
                .iter()
                .filter(|s| !Self::in_crop(&crop, s.x, s.y))
                .collect();
            if !out.is_empty() {
                let mg = 15.0 / m;
                let mut c = crop;
                for s in &out {
                    c = [
                        c[0].min(s.x - mg),
                        c[1].min(s.y - mg),
                        c[2].max(s.x + mg),
                        c[3].max(s.y + mg),
                    ];
                }
                let n_out = out.len();
                let c2 = self.crop_around_sources();
                self.crop = Some(c2.unwrap_or(c));
                let note = format!(
                    "{} hydrant/appliance mark(s) were outside the crop area, so the crop was {}. Check the dashed box.",
                    n_out,
                    if c2.is_some() { "reset to the building around your hydrants" } else { "extended to include them" }
                );
                self.crop_note = Some(match self.crop_note.take() {
                    Some(n) => format!("{} {}", n, note),
                    None => note,
                });
            }
        }
        let srcs: Vec<Source> = self
            .src
            .iter()
            .filter(|s| s.typ != SrcType::Feed)
            .map(|s| Source {
                x: s.x,
                y: s.y,
                len: if s.typ == SrcType::Internal {
                    self.settings.hose_int
                } else {
                    self.settings.hose_ext
                },
                offset: 0.0,
            })
            .collect();
        if srcs.is_empty() {
            return Err("Place at least one pumping appliance or hydrant first.".into());
        }
        let c = self.crop.ok_or("No walls found to crop around.")?;
        let asked = self.settings.cell;
        let mut cell = asked;
        let area = (c[2] - c[0]) * (c[3] - c[1]) * m * m;
        while area / (cell * cell) > 2.5e6 {
            cell = round((cell + 0.1) * 10.0) / 10.0;
        }
        let mut g = build_grid(c, m, cell);
        let is_wall = self.is_wall.as_ref().unwrap();
        let sel: Vec<u8> = is_wall
            .iter()
            .enumerate()
            .map(|(i, &w)| {
                if w == 0 {
                    return 0;
                }
                let s = self.ext.seg(i);
                (Self::in_crop(&c, s[0], s[1]) || Self::in_crop(&c, s[2], s[3])) as u8
            })
            .collect();
        rasterise(&mut g, &self.ext, &sel, &self.doors, &self.extra);
        let mut inside = inside_mask(&g, 1.0);
        self.update_obs();
        let mut obs_info = None;
        if let Some(is_obs) = &self.is_obs {
            let sel_o: Vec<u8> = is_obs
                .iter()
                .enumerate()
                .map(|(i, &w)| {
                    if w == 0 {
                        return 0;
                    }
                    let s = self.ext.seg(i);
                    (Self::in_crop(&c, s[0], s[1]) || Self::in_crop(&c, s[2], s[3])) as u8
                })
                .collect();
            obs_info = Some(add_obstructions(&mut g, &self.ext, &sel_o, &mut inside));
        }
        let mut soft = vec![0u8; g.w * g.h];
        if let Some(ss) = &self.soft_seg {
            for i in 0..ss.len() {
                if ss[i] != 0 && sel[i] != 0 {
                    let s = self.ext.seg(i);
                    raster_line(&g, &mut soft, s[0], s[1], s[2], s[3], 1);
                }
            }
        }
        let pocket = drop_soft_pockets(&g, &mut inside, &soft);
        let ev = evaluate(&g, &srcs, self.settings.stream, &inside);
        let walls_in: usize = sel.iter().map(|&v| v as usize).sum();
        let diag = if ev.inside_area < 1.0 {
            Some(walls_in)
        } else {
            None
        };
        if diag.is_some() && !retried {
            if let Some(c2) = self.crop_around_sources() {
                let cur = self.crop.unwrap();
                if ((c2[0] - cur[0]).abs()
                    + (c2[2] - cur[2]).abs()
                    + (c2[1] - cur[1]).abs()
                    + (c2[3] - cur[3]).abs())
                    * m
                    > 1.0
                {
                    self.crop = Some(c2);
                    self.crop_note = Some("The crop area held no closed building, so it was reset to the building around your hydrants. Check the dashed box.".into());
                    return self.run_inner(true);
                }
            }
        }
        self.result = Some(RunResult {
            grid: g,
            inside,
            eval: ev,
            cell_used: cell,
            cell_asked: asked,
            obs_info,
            pocket,
            diag_walls_in: diag,
        });
        Ok(())
    }

    /// Hose-route metres from point a to point b on the current grid (around walls and obstructions).
    pub fn walk_m(&self, a: (f64, f64), b: (f64, f64)) -> f64 {
        let g = match &self.result {
            Some(r) => &r.grid,
            None => return f64::INFINITY,
        };
        let d = hose_distance(
            g,
            &[Source {
                x: a.0,
                y: a.1,
                len: 400.0,
                offset: 0.0,
            }],
            400.0,
        );
        let (i, j) = crate::grid::to_cell(g, b.0, b.1);
        let mut best = f64::INFINITY;
        let mut r = 0;
        while r <= 3 && !best.is_finite() {
            for dj in -r..=r {
                for di in -r..=r {
                    let (p, q) = (i + di, j + dj);
                    if p < 0 || q < 0 || p >= g.w as i64 || q >= g.h as i64 {
                        continue;
                    }
                    let v = d[(q * g.w as i64 + p) as usize] + hypot(di as f64, dj as f64) * g.cell;
                    if v < best {
                        best = v;
                    }
                }
            }
            r += 1;
        }
        best
    }

    /// Straight-line distance from a point to the nearest wall cell (obstructions are not the building), within 12 m.
    pub fn nearest_wall_m(&self, x: f64, y: f64) -> f64 {
        let g = match &self.result {
            Some(r) => &r.grid,
            None => return f64::INFINITY,
        };
        let (i, j) = crate::grid::to_cell(g, x, y);
        let rr = (12.0 / g.cell).ceil() as i64;
        let mut best = f64::INFINITY;
        for dj in -rr..=rr {
            for di in -rr..=rr {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= g.w as i64 || b >= g.h as i64 {
                    continue;
                }
                let k = (b * g.w as i64 + a) as usize;
                if g.block[k] != 0 && !g.obs.as_ref().map_or(false, |o| o[k] != 0) {
                    let d = hypot(di as f64, dj as f64) * g.cell;
                    if d < best {
                        best = d;
                    }
                }
            }
        }
        best
    }

    pub fn wall_count(&self) -> usize {
        self.is_wall
            .as_ref()
            .map_or(0, |w| w.iter().map(|&v| v as usize).sum())
    }
}
