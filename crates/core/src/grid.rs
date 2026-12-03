//! Coverage grid: rasterising walls, doors and obstructions, the building footprint, hose-lay distance (16-connected Dijkstra),
//! hose stream line of sight, rooms and the room report. Port of buildGrid .. evaluate in hydcore.js.

use crate::detect::Door;
use crate::ext::Ext;
use crate::jsmath::{cos, hypot, round, sin, PI};

#[derive(Clone, Debug)]
pub struct Grid {
    pub w: usize,
    pub h: usize,
    /// cell size in metres
    pub cell: f64,
    /// metres per drawing unit
    pub m: f64,
    pub x0: f64,
    pub y0: f64,
    pub block: Vec<u8>,
    pub door: Vec<u8>,
    pub obs: Option<Vec<u8>>,
}

/// bbox in drawing units [x0,y0,x1,y1]; cell in metres.
pub fn build_grid(bbox: [f64; 4], m: f64, cell: f64) -> Grid {
    let w = ((bbox[2] - bbox[0]) * m / cell).ceil() as usize + 2;
    let h = ((bbox[3] - bbox[1]) * m / cell).ceil() as usize + 2;
    Grid {
        w,
        h,
        cell,
        m,
        x0: bbox[0],
        y0: bbox[1],
        block: vec![0; w * h],
        door: vec![0; w * h],
        obs: None,
    }
}

#[inline]
pub fn to_cell(g: &Grid, x: f64, y: f64) -> (i64, i64) {
    (
        ((x - g.x0) * g.m / g.cell).floor() as i64 + 1,
        ((y - g.y0) * g.m / g.cell).floor() as i64 + 1,
    )
}
#[inline]
pub fn to_pt(g: &Grid, i: i64, j: i64) -> [f64; 2] {
    [
        g.x0 + (i as f64 - 1.0 + 0.5) * g.cell / g.m,
        g.y0 + (j as f64 - 1.0 + 0.5) * g.cell / g.m,
    ]
}

pub fn raster_line(g: &Grid, arr: &mut [u8], x1: f64, y1: f64, x2: f64, y2: f64, val: u8) {
    let (mut i0, mut j0) = to_cell(g, x1, y1);
    let (i1, j1) = to_cell(g, x2, y2);
    let di = (i1 - i0).abs();
    let dj = (j1 - j0).abs();
    let si = if i0 < i1 { 1 } else { -1 };
    let sj = if j0 < j1 { 1 } else { -1 };
    let mut e = di - dj;
    let (w, h) = (g.w as i64, g.h as i64);
    for _ in 0..100000 {
        if i0 >= 0 && j0 >= 0 && i0 < w && j0 < h {
            arr[(j0 * w + i0) as usize] = val;
        }
        if i0 == i1 && j0 == j1 {
            break;
        }
        let e2 = 2 * e;
        if e2 > -dj {
            e -= dj;
            i0 += si;
        }
        if e2 < di {
            e += di;
            j0 += sj;
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Extra {
    /// user-drawn walls [x1,y1,x2,y2] in drawing units
    pub walls: Vec<[f64; 4]>,
    /// user openings [x, y, radius in drawing units]
    pub openings: Vec<[f64; 3]>,
}

/// Rasterise wall segments; doors' closed leaves become door barriers (used only for room splitting).
pub fn rasterise(g: &mut Grid, ext: &Ext, is_wall: &[u8], doors: &[Door], extra: &Extra) {
    let mut block = std::mem::take(&mut g.block);
    for i in 0..ext.n_segs() {
        if is_wall[i] != 0 {
            let s = ext.seg(i);
            raster_line(g, &mut block, s[0], s[1], s[2], s[3], 1);
        }
    }
    for w in &extra.walls {
        raster_line(g, &mut block, w[0], w[1], w[2], w[3], 1);
    }
    let (gw, gh) = (g.w as i64, g.h as i64);
    for o in &extra.openings {
        let (i, j) = to_cell(g, o[0], o[1]);
        let rr = (o[2] * g.m / g.cell).ceil() as i64;
        for dj in -rr..=rr {
            for di in -rr..=rr {
                let (a, b) = (i + di, j + dj);
                if a >= 0 && b >= 0 && a < gw && b < gh && di * di + dj * dj <= rr * rr {
                    block[(b * gw + a) as usize] = 0;
                }
            }
        }
    }
    let mut door = std::mem::take(&mut g.door);
    for d in doors {
        for e in [d.e0, d.e1] {
            let steps = (d.r * g.m / g.cell * 2.0).ceil() as i64;
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                let x = d.hx + (e[0] - d.hx) * t;
                let y = d.hy + (e[1] - d.hy) * t;
                let (i, j) = to_cell(g, x, y);
                for dj in -1..=1 {
                    for di in -1..=1 {
                        let (a, b) = (i + di, j + dj);
                        if a >= 0 && b >= 0 && a < gw && b < gh {
                            block[(b * gw + a) as usize] = 0;
                        }
                    }
                }
            }
        }
        raster_line(g, &mut door, d.hx, d.hy, d.e0[0], d.e0[1], 1);
        raster_line(g, &mut door, d.hx, d.hy, d.e1[0], d.e1[1], 1);
    }
    g.block = block;
    g.door = door;
}

pub const NB: [(i64, i64); 16] = [
    (1, 0),
    (0, 1),
    (-1, 0),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
    (2, 1),
    (1, 2),
    (-2, 1),
    (-1, 2),
    (2, -1),
    (1, -2),
    (-2, -1),
    (-1, -2),
];

#[derive(Clone, Copy, Debug)]
pub struct Source {
    pub x: f64,
    pub y: f64,
    /// hose length in metres
    pub len: f64,
    pub offset: f64,
}

/// Hose-lay distance in metres from the sources (16-connected Dijkstra, no corner cutting through walls), up to max_m.
pub fn hose_distance(g: &Grid, sources: &[Source], max_m: f64) -> Vec<f64> {
    let n = g.w * g.h;
    let (w, h) = (g.w as i64, g.h as i64);
    let mut dist = vec![f64::INFINITY; n];
    let nbw: Vec<(i64, i64, f64)> = NB
        .iter()
        .map(|&(a, b)| (a, b, hypot(a as f64, b as f64)))
        .collect();
    // binary heap of (d, idx), sifted exactly as the web app's heap (ties pop in the same order)
    let mut heap: Vec<(f64, usize)> = Vec::new();
    fn push(heap: &mut Vec<(f64, usize)>, d: f64, k: usize) {
        heap.push((d, k));
        let mut i = heap.len() - 1;
        while i > 0 {
            let p = (i - 1) >> 1;
            if heap[p].0 <= heap[i].0 {
                break;
            }
            heap.swap(p, i);
            i = p;
        }
    }
    fn pop(heap: &mut Vec<(f64, usize)>) -> (f64, usize) {
        let top = heap[0];
        let last = heap.pop().unwrap();
        if !heap.is_empty() {
            heap[0] = last;
            let mut i = 0;
            loop {
                let l = 2 * i + 1;
                let r = l + 1;
                let mut s = i;
                if l < heap.len() && heap[l].0 < heap[s].0 {
                    s = l;
                }
                if r < heap.len() && heap[r].0 < heap[s].0 {
                    s = r;
                }
                if s == i {
                    break;
                }
                heap.swap(s, i);
                i = s;
            }
        }
        top
    }
    for s in sources {
        let (i, j) = to_cell(g, s.x, s.y);
        if i < 0 || j < 0 || i >= w || j >= h {
            continue;
        }
        let k = (j * w + i) as usize;
        let d0 = s.offset;
        if d0 < dist[k] {
            dist[k] = d0;
            push(&mut heap, d0, k);
        }
    }
    let cm = g.cell;
    let blk = &g.block;
    while !heap.is_empty() {
        let (d, k) = pop(&mut heap);
        if d > dist[k] || d > max_m {
            continue;
        }
        let i = (k % g.w) as i64;
        let j = (k / g.w) as i64;
        for &(di, dj, wt) in &nbw {
            let (a, b) = (i + di, j + dj);
            if a < 0 || b < 0 || a >= w || b >= h {
                continue;
            }
            let kk = (b * w + a) as usize;
            if blk[kk] != 0 {
                continue;
            }
            if di.abs() + dj.abs() > 1 {
                if blk[(j * w + a) as usize] != 0 || blk[(b * w + i) as usize] != 0 {
                    continue;
                }
                if di.abs() == 2 && blk[(j * w + i + di.signum()) as usize] != 0 {
                    continue;
                }
                if dj.abs() == 2 && blk[((j + dj.signum()) * w + i) as usize] != 0 {
                    continue;
                }
            }
            let nd = d + wt * cm;
            if nd < dist[kk] {
                dist[kk] = nd;
                push(&mut heap, nd, kk);
            }
        }
    }
    dist
}

/// Hose stream: line-of-sight rays from every frontier cell the hose reaches. 2 = hose, 1 = stream, 0 = not covered.
pub fn stream_cover(g: &Grid, hose_dist: &[f64], hose_len: f64, stream_m: f64) -> Vec<u8> {
    let n = g.w * g.h;
    let (w, h) = (g.w as i64, g.h as i64);
    let mut cov = vec![0u8; n];
    let rr = stream_m / g.cell;
    let n_ray = 64;
    let dirs: Vec<(f64, f64)> = (0..n_ray)
        .map(|r| {
            let a = r as f64 * 2.0 * PI / n_ray as f64;
            (cos(a), sin(a))
        })
        .collect();
    for k in 0..n {
        if !(hose_dist[k] <= hose_len) {
            continue;
        }
        cov[k] = 2;
        let i = (k % g.w) as i64;
        let j = (k / g.w) as i64;
        let mut front = false;
        for q in 0..4 {
            if front {
                break;
            }
            let (a, b) = (i + NB[q].0, j + NB[q].1);
            if a >= 0 && b >= 0 && a < w && b < h {
                let kk = (b * w + a) as usize;
                if g.block[kk] == 0 && !(hose_dist[kk] <= hose_len) {
                    front = true;
                }
            }
        }
        if !front {
            continue;
        }
        for &(dx, dy) in &dirs {
            let mut s = 1.0;
            while s <= rr {
                let a = round(i as f64 + dx * s) as i64;
                let b = round(j as f64 + dy * s) as i64;
                if a < 0 || b < 0 || a >= w || b >= h {
                    break;
                }
                let kk = (b * w + a) as usize;
                if g.block[kk] != 0 {
                    break;
                }
                if cov[kk] == 0 {
                    cov[kk] = 1;
                }
                s += 1.0;
            }
        }
    }
    cov
}

#[derive(Clone, Debug)]
pub struct RoomCell {
    pub id: usize,
    pub cells: usize,
    pub area: f64,
    pub outside: bool,
}

/// Free space split by walls and closed door leaves.
pub fn rooms(g: &Grid, inside: Option<&[u8]>) -> (Vec<i32>, Vec<RoomCell>) {
    let n = g.w * g.h;
    let (w, h) = (g.w as i64, g.h as i64);
    let mut lab = vec![-1i32; n];
    let mut list: Vec<RoomCell> = Vec::new();
    let mut q = vec![0usize; n];
    let free =
        |k: usize| g.block[k] == 0 && g.door[k] == 0 && inside.map_or(true, |ins| ins[k] != 0);
    for s in 0..n {
        if lab[s] != -1 || !free(s) {
            continue;
        }
        let (mut hd, mut tl) = (0usize, 0usize);
        q[tl] = s;
        tl += 1;
        lab[s] = list.len() as i32;
        let mut cells = 0;
        let mut edge = false;
        while hd < tl {
            let k = q[hd];
            hd += 1;
            cells += 1;
            let i = (k % g.w) as i64;
            let j = (k / g.w) as i64;
            if i == 0 || j == 0 || i == w - 1 || j == h - 1 {
                edge = true;
            }
            for d in 0..4 {
                let (a, b) = (i + NB[d].0, j + NB[d].1);
                if a < 0 || b < 0 || a >= w || b >= h {
                    continue;
                }
                let kk = (b * w + a) as usize;
                if lab[kk] != -1 || !free(kk) {
                    continue;
                }
                lab[kk] = list.len() as i32;
                q[tl] = kk;
                tl += 1;
            }
        }
        list.push(RoomCell {
            id: list.len(),
            cells,
            area: cells as f64 * g.cell * g.cell,
            outside: edge,
        });
    }
    (lab, list)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ObsInfo {
    pub segs: usize,
    pub cells: usize,
    pub dropped_m2: f64,
}

const N4: [(i64, i64); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];

/// Obstructions block the hose and the stream but do not shape the building (called after inside_mask). Pockets enclosed only
/// by obstruction lines, and slivers under 2 m² that obstructions close off, leave the floor area.
pub fn add_obstructions(g: &mut Grid, ext: &Ext, is_obs: &[u8], inside: &mut [u8]) -> ObsInfo {
    let (w, h) = (g.w as i64, g.h as i64);
    let n = g.w * g.h;
    let wall = g.block.clone();
    let mut obs = vec![0u8; n];
    let mut n_obs = 0;
    for i in 0..ext.n_segs() {
        if is_obs[i] != 0 {
            let s = ext.seg(i);
            raster_line(g, &mut obs, s[0], s[1], s[2], s[3], 1);
            n_obs += 1;
        }
    }
    if n_obs == 0 {
        g.obs = Some(obs);
        return ObsInfo::default();
    }
    let mut cells = 0;
    for k in 0..n {
        if obs[k] != 0 && wall[k] == 0 {
            g.block[k] = 1;
            cells += 1;
        }
    }
    let mut dropped = 0usize;
    let mut seen = vec![0u8; n];
    let mut q = vec![0usize; n];
    for s in 0..n {
        if inside[s] == 0 || g.block[s] != 0 || seen[s] != 0 {
            continue;
        }
        let (mut hd, mut tl) = (0usize, 0usize);
        let mut touches = false;
        let mut near_obs = false;
        q[tl] = s;
        tl += 1;
        seen[s] = 1;
        while hd < tl {
            let k = q[hd];
            hd += 1;
            let i = (k % g.w) as i64;
            let j = (k / g.w) as i64;
            if i == 0 || j == 0 || i == w - 1 || j == h - 1 {
                touches = true;
            }
            for &(di, dj) in &N4 {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= w || b >= h {
                    continue;
                }
                let kk = (b * w + a) as usize;
                if wall[kk] != 0 || g.door[kk] != 0 || inside[kk] == 0 {
                    if obs[kk] == 0 || wall[kk] != 0 {
                        touches = true;
                    }
                    continue;
                }
                if obs[kk] != 0 && wall[kk] == 0 {
                    near_obs = true;
                }
                if g.block[kk] != 0 || seen[kk] != 0 {
                    continue;
                }
                seen[kk] = 1;
                q[tl] = kk;
                tl += 1;
            }
        }
        if !touches || (near_obs && tl as f64 * g.cell * g.cell < 2.0) {
            for &k in &q[..tl] {
                inside[k] = 0;
            }
            dropped += tl;
        }
    }
    for k in 0..n {
        if obs[k] != 0 && wall[k] == 0 {
            inside[k] = 0;
        }
    }
    g.obs = Some(obs);
    ObsInfo {
        segs: n_obs,
        cells,
        dropped_m2: dropped as f64 * g.cell * g.cell,
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PocketInfo {
    pub tiny_m2: f64,
    pub tiny_n: usize,
    pub furn_m2: f64,
    pub furn_n: usize,
}

/// Enclosed pockets that are not floor to reach: under 0.5 m² (cavities), or under 8 m² with at least half of the edge on soft
/// lines (obstructions, furniture, paired wall-pattern lines): the inside of a bed, wardrobe or kitchen run.
pub fn drop_soft_pockets(g: &Grid, inside: &mut [u8], soft: &[u8]) -> PocketInfo {
    let (w, h) = (g.w as i64, g.h as i64);
    let n = g.w * g.h;
    let mut seen = vec![0u8; n];
    let mut q = vec![0usize; n];
    let a2 = g.cell * g.cell;
    let mut pi = PocketInfo::default();
    for s in 0..n {
        if inside[s] == 0 || g.block[s] != 0 || seen[s] != 0 {
            continue;
        }
        let (mut hd, mut tl) = (0usize, 0usize);
        let (mut edge, mut soft_edge, mut touches_out) = (0usize, 0usize, false);
        q[tl] = s;
        tl += 1;
        seen[s] = 1;
        while hd < tl {
            let k = q[hd];
            hd += 1;
            let i = (k % g.w) as i64;
            let j = (k / g.w) as i64;
            for &(di, dj) in &N4 {
                let (a, b) = (i + di, j + dj);
                if a < 0 || b < 0 || a >= w || b >= h {
                    touches_out = true;
                    continue;
                }
                let kk = (b * w + a) as usize;
                if g.block[kk] != 0 {
                    edge += 1;
                    if soft[kk] != 0 || g.obs.as_ref().map_or(false, |o| o[kk] != 0) {
                        soft_edge += 1;
                    }
                    continue;
                }
                if inside[kk] == 0 {
                    touches_out = true;
                    continue;
                }
                if seen[kk] == 0 {
                    seen[kk] = 1;
                    q[tl] = kk;
                    tl += 1;
                }
            }
        }
        let area = tl as f64 * a2;
        if touches_out {
            continue;
        }
        let drop = if area < 0.5 {
            1
        } else if area < 8.0 && edge > 0 && soft_edge as f64 / edge as f64 >= 0.5 {
            2
        } else {
            0
        };
        if drop != 0 {
            for &k in &q[..tl] {
                inside[k] = 0;
            }
            if drop == 1 {
                pi.tiny_m2 += area;
                pi.tiny_n += 1;
            } else {
                pi.furn_m2 += area;
                pi.furn_n += 1;
            }
        }
    }
    pi
}

/// Building footprint: close gaps up to ~2 m (doors) by dilation, flood the outside from the grid edge.
pub fn inside_mask(g: &Grid, close_m: f64) -> Vec<u8> {
    let (w, h) = (g.w, g.h);
    let n = w * h;
    let cm = if close_m == 0.0 || close_m.is_nan() {
        1.0
    } else {
        close_m
    };
    let r = (round(cm / g.cell) as i64).max(1);
    let dil = dilate(&g.block, w, h, r);
    let mut out0 = vec![0u8; n];
    let mut q = vec![0usize; n];
    let (mut hd, mut tl) = (0usize, 0usize);
    for i in 0..w {
        for j in [0, h - 1] {
            let k = j * w + i;
            if dil[k] == 0 && out0[k] == 0 {
                out0[k] = 1;
                q[tl] = k;
                tl += 1;
            }
        }
    }
    for j in 0..h {
        for i in [0, w - 1] {
            let k = j * w + i;
            if dil[k] == 0 && out0[k] == 0 {
                out0[k] = 1;
                q[tl] = k;
                tl += 1;
            }
        }
    }
    let (wi, hi) = (w as i64, h as i64);
    while hd < tl {
        let k = q[hd];
        hd += 1;
        let i = (k % w) as i64;
        let j = (k / w) as i64;
        for &(di, dj) in &N4 {
            let (a, b) = (i + di, j + dj);
            if a < 0 || b < 0 || a >= wi || b >= hi {
                continue;
            }
            let kk = (b * wi + a) as usize;
            if dil[kk] == 0 && out0[kk] == 0 {
                out0[kk] = 1;
                q[tl] = kk;
                tl += 1;
            }
        }
    }
    let out = dilate(&out0, w, h, r);
    let mut inside = vec![0u8; n];
    for k in 0..n {
        inside[k] = if out[k] != 0 && g.block[k] == 0 { 0 } else { 1 };
    }
    for k in 0..n {
        if g.block[k] != 0 {
            inside[k] = 0;
        }
    }
    inside
}

fn dilate(src: &[u8], w: usize, h: usize, r: i64) -> Vec<u8> {
    let mut tmp = vec![0u8; w * h];
    let mut out = vec![0u8; w * h];
    for j in 0..h {
        let mut last: i64 = -1_000_000_000;
        for i in 0..w {
            if src[j * w + i] != 0 {
                last = i as i64;
            }
            if i as i64 - last <= r {
                tmp[j * w + i] = 1;
            }
        }
        last = 1_000_000_000;
        for i in (0..w).rev() {
            if src[j * w + i] != 0 {
                last = i as i64;
            }
            if last - i as i64 <= r {
                tmp[j * w + i] = 1;
            }
        }
    }
    for i in 0..w {
        let mut last: i64 = -1_000_000_000;
        for j in 0..h {
            if tmp[j * w + i] != 0 {
                last = j as i64;
            }
            if j as i64 - last <= r {
                out[j * w + i] = 1;
            }
        }
        last = 1_000_000_000;
        for j in (0..h).rev() {
            if tmp[j * w + i] != 0 {
                last = j as i64;
            }
            if last - j as i64 <= r {
                out[j * w + i] = 1;
            }
        }
    }
    out
}

#[derive(Clone, Debug)]
pub struct Room {
    pub id: usize,
    pub no: usize,
    pub area: f64,
    pub cells: usize,
    pub covered: usize,
    pub min_slack: f64,
    /// centroid in grid cells
    pub cx: f64,
    pub cy: f64,
    pub frac: f64,
    pub hose_in_1m: bool,
    pub pass: bool,
}

#[derive(Clone, Debug)]
pub struct Evaluation {
    pub cov: Vec<u8>,
    pub best: Vec<f64>,
    pub rooms: Vec<Room>,
    pub lab: Vec<i32>,
    pub inside_area: f64,
    pub covered_area: f64,
}

/// Room report: each source with its own hose length. A room passes when the hose reaches 1 m into it and hose + stream cover
/// at least 98 % of it.
pub fn evaluate(g: &Grid, srcs: &[Source], stream_m: f64, inside: &[u8]) -> Evaluation {
    let n = g.w * g.h;
    let mut best = vec![f64::INFINITY; n];
    let mut cov = vec![0u8; n];
    let mut ok_depth = vec![f64::INFINITY; n];
    for s in srcs {
        let d = hose_distance(g, std::slice::from_ref(s), s.len);
        let c = stream_cover(g, &d, s.len, stream_m);
        for k in 0..n {
            if c[k] > cov[k] {
                cov[k] = c[k];
            }
            let slack = d[k] - s.len;
            if slack < ok_depth[k] {
                ok_depth[k] = slack;
            }
            if d[k] < best[k] {
                best[k] = d[k];
            }
        }
    }
    let (lab, list) = rooms(g, Some(inside));
    struct Acc {
        cells: usize,
        covered: usize,
        min_slack: f64,
        sx: f64,
        sy: f64,
    }
    let mut info: Vec<Acc> = list
        .iter()
        .map(|_| Acc {
            cells: 0,
            covered: 0,
            min_slack: f64::INFINITY,
            sx: 0.0,
            sy: 0.0,
        })
        .collect();
    for k in 0..n {
        let l = lab[k];
        if l < 0 {
            continue;
        }
        let o = &mut info[l as usize];
        o.cells += 1;
        if cov[k] != 0 {
            o.covered += 1;
        }
        if ok_depth[k] < o.min_slack {
            o.min_slack = ok_depth[k];
        }
        o.sx += (k % g.w) as f64;
        o.sy += (k / g.w) as f64;
    }
    let mut rooms_out = Vec::new();
    for (r, o) in list.iter().zip(info.iter()) {
        if r.outside || r.area < 1.0 {
            continue;
        }
        let frac = o.covered as f64 / o.cells as f64;
        let hose_in_1m = o.min_slack <= -1.0;
        rooms_out.push(Room {
            id: r.id,
            no: rooms_out.len() + 1,
            area: r.area,
            cells: o.cells,
            covered: o.covered,
            min_slack: o.min_slack,
            cx: o.sx / o.cells as f64,
            cy: o.sy / o.cells as f64,
            frac,
            hose_in_1m,
            pass: hose_in_1m && frac >= 0.98,
        });
    }
    let (mut in_a, mut cov_a) = (0usize, 0usize);
    for k in 0..n {
        if inside[k] != 0 && g.block[k] == 0 {
            in_a += 1;
            if cov[k] != 0 {
                cov_a += 1;
            }
        }
    }
    Evaluation {
        cov,
        best,
        rooms: rooms_out,
        lab,
        inside_area: in_a as f64 * g.cell * g.cell,
        covered_area: cov_a as f64 * g.cell * g.cell,
    }
}
