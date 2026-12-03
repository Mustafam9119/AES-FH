//! Unit check, door detection (arcs, polyline runs, line chains, door-layer clusters), geometric wall pairs and auto crop.
//! Port of sniffUnits, detectDoors, buildEndpointIndex, hasLeaf, detectDoorClusters, detectWallsGeometry and autoCrop.

use crate::ext::Ext;
use crate::jsmath::{acos, atan2, hypot, round, PI};
use crate::model::OrdMap;
use std::collections::{HashMap, HashSet};

#[derive(Clone, Debug, PartialEq)]
pub struct Door {
    pub hx: f64,
    pub hy: f64,
    /// radius in drawing units
    pub r: f64,
    pub e0: [f64; 2],
    pub e1: [f64; 2],
    /// radius in metres
    pub rm: f64,
    pub need_leaf: bool,
}

#[derive(Clone, Debug)]
pub struct UnitCount {
    pub unit_m: f64,
    pub name: &'static str,
    pub n: usize,
}

#[derive(Clone, Debug)]
pub struct Sniff {
    pub counts: Vec<UnitCount>,
    pub median: f64,
    pub best: Option<UnitCount>,
    pub from_door_layers: bool,
    pub arcs: usize,
}

impl Sniff {
    /// the file's own unit is kept unless it gives (almost) no door-sized swings and another unit gives many
    pub fn check(&self, file_unit_m: Option<f64>) -> Option<UnitCount> {
        let fu = match file_unit_m {
            None => return self.best.clone(),
            Some(u) if u == 0.0 => return self.best.clone(),
            Some(u) => u,
        };
        let own = self.counts.iter().find(|k| (k.unit_m - fu).abs() < 1e-9);
        match (own, &self.best) {
            (Some(o), Some(b)) if o.n < 3 && b.n >= 5 && b.unit_m != fu => Some(b.clone()),
            _ => None,
        }
    }
}

/// 90-degree door swings are 0.55–1.35 m in any building: see which unit makes that true.
pub fn sniff_units(ext: &Ext, role_of: &dyn Fn(i32) -> &'static str) -> Option<Sniff> {
    let mut rs = Vec::new();
    let mut rs_door = Vec::new();
    for ci in 0..ext.n_curves() {
        let [p0, p1, p2, p3] = ext.curve(ci);
        let (t0x, t0y, t1x, t1y) = (p1[0] - p0[0], p1[1] - p0[1], p3[0] - p2[0], p3[1] - p2[1]);
        let den = t0x * t1y - t0y * t1x;
        if den.abs() < 1e-12 {
            continue;
        }
        let (dx, dy) = (p3[0] - p0[0], p3[1] - p0[1]);
        let s = (dx * t1x + dy * t1y) / (-t0y * t1x + t0x * t1y);
        let cx = p0[0] - s * t0y;
        let cy = p0[1] + s * t0x;
        let r0 = hypot(p0[0] - cx, p0[1] - cy);
        let r3 = hypot(p3[0] - cx, p3[1] - cy);
        if !(r0 > 0.0) || (r0 - r3).abs() > 0.02 * r0 {
            continue;
        }
        let cosv = ((p0[0] - cx) * (p3[0] - cx) + (p0[1] - cy) * (p3[1] - cy)) / (r0 * r3);
        let sw = acos(crate::jsmath::max(-1.0, crate::jsmath::min(1.0, cosv)));
        if (sw - PI / 2.0).abs() > 0.12 {
            continue;
        }
        rs.push(r0);
        if role_of(ext.curve_l[ci]) == "door" {
            rs_door.push(r0);
        }
    }
    let from_door = rs_door.len() >= 3;
    let mut use_ = if from_door { rs_door } else { rs };
    if use_.len() < 3 {
        return None;
    }
    use_.sort_by(|a, b| crate::jsmath::cmp(*a, *b));
    let units: [(f64, &'static str); 6] = [
        (0.001, "millimetres"),
        (0.01, "centimetres"),
        (0.0254, "inches"),
        (0.1, "decimetres"),
        (0.3048, "feet"),
        (1.0, "metres"),
    ];
    let counts: Vec<UnitCount> = units
        .iter()
        .map(|&(u, name)| UnitCount {
            unit_m: u,
            name,
            n: use_
                .iter()
                .filter(|&&r| r * u >= 0.55 && r * u <= 1.35)
                .count(),
        })
        .collect();
    // stable sort by n descending: the first unit with the highest count
    let mut best = counts[0].clone();
    for c in &counts[1..] {
        if c.n > best.n {
            best = c.clone();
        }
    }
    Some(Sniff {
        median: use_[use_.len() >> 1],
        best: if best.n >= 5 { Some(best) } else { None },
        counts,
        from_door_layers: from_door,
        arcs: use_.len(),
    })
}

fn circle3(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 3]> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() < 1e-9 {
        return None;
    }
    let a2 = a[0] * a[0] + a[1] * a[1];
    let b2 = b[0] * b[0] + b[1] * b[1];
    let c2 = c[0] * c[0] + c[1] * c[1];
    let x = (a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d;
    let y = (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d;
    Some([x, y, hypot(a[0] - x, a[1] - y)])
}
fn bez(p: &[[f64; 2]; 4], t: f64) -> [f64; 2] {
    let u = 1.0 - t;
    [
        u * u * u * p[0][0]
            + 3.0 * u * u * t * p[1][0]
            + 3.0 * u * t * t * p[2][0]
            + t * t * t * p[3][0],
        u * u * u * p[0][1]
            + 3.0 * u * u * t * p[1][1]
            + 3.0 * u * t * t * p[2][1]
            + t * t * t * p[3][1],
    ]
}

/// m = metres per drawing unit. Returns doors with hinge, radius and both swing ends, in drawing units.
pub fn detect_doors(
    ext: &Ext,
    m: f64,
    role_of: &dyn Fn(i32) -> &'static str,
    use_any_layer: bool,
) -> Vec<Door> {
    let multi = ext.layers.len() > 1;
    let wanted = |role: &str| -> bool {
        if use_any_layer {
            !(role == "ignore" && multi)
        } else {
            role == "door" || role == "opening" || role == "wall"
        }
    };
    let mut out: Vec<Door> = Vec::new();
    for ci in 0..ext.n_curves() {
        let role = role_of(ext.curve_l[ci]);
        if !wanted(role) {
            continue;
        }
        let need_leaf = use_any_layer || role == "wall";
        let p = ext.curve(ci);
        let mid = bez(&p, 0.5);
        let cc = match circle3(p[0], mid, p[3]) {
            Some(c) => c,
            None => continue,
        };
        let r = cc[2] * m;
        if r < 0.55 || r > 1.35 {
            continue;
        }
        let q1 = bez(&p, 0.25);
        let q3 = bez(&p, 0.75);
        if (hypot(q1[0] - cc[0], q1[1] - cc[1]) - cc[2]).abs() * m > 0.03 {
            continue;
        }
        if (hypot(q3[0] - cc[0], q3[1] - cc[1]) - cc[2]).abs() * m > 0.03 {
            continue;
        }
        let a0 = atan2(p[0][1] - cc[1], p[0][0] - cc[0]);
        let a1 = atan2(p[3][1] - cc[1], p[3][0] - cc[0]);
        let mut sw = (a1 - a0).abs();
        if sw > PI {
            sw = 2.0 * PI - sw;
        }
        let deg = sw * 180.0 / PI;
        if !(60.0..=100.0).contains(&deg) {
            continue;
        }
        out.push(Door {
            hx: cc[0],
            hy: cc[1],
            r: cc[2],
            e0: p[0],
            e1: p[3],
            rm: r,
            need_leaf,
        });
    }
    // chains of separate segments that meet end-to-start
    let mut chains: Vec<(Vec<f64>, i32)> = Vec::new();
    {
        let n = ext.n_segs();
        let mut cur: Option<Vec<f64>> = None;
        let mut prev_lay = -1;
        for i in 0..n {
            let lay = ext.seg_layer[i];
            if !wanted(role_of(lay)) {
                cur = None;
                continue;
            }
            let [x1, y1, x2, y2] = ext.seg(i);
            let joined = match cur.as_mut() {
                Some(c)
                    if lay == prev_lay
                        && hypot(c[c.len() - 2] - x1, c[c.len() - 1] - y1) * m < 0.003 =>
                {
                    c.push(x2);
                    c.push(y2);
                    true
                }
                _ => false,
            };
            if !joined {
                if let Some(c) = cur.take() {
                    if c.len() >= 10 {
                        chains.push((c, prev_lay));
                    }
                }
                cur = Some(vec![x1, y1, x2, y2]);
            }
            prev_lay = lay;
        }
        if let Some(c) = cur {
            if c.len() >= 10 {
                chains.push((c, prev_lay));
            }
        }
    }
    let n_polys = ext.n_polys();
    let mut buf: Vec<f64> = Vec::new();
    for pi in 0..n_polys + chains.len() {
        let (pts, layer): (&[f64], i32) = if pi < n_polys {
            buf.clear();
            buf.extend(ext.poly(pi).iter().map(|&v| v as f64));
            (&buf, ext.poly_l[pi])
        } else {
            let c = &chains[pi - n_polys];
            (&c.0, c.1)
        };
        let role = role_of(layer);
        if !wanted(role) {
            continue;
        }
        let need_leaf = use_any_layer || role == "wall";
        let pp = pts;
        let n = pp.len() / 2;
        let flush = |a: usize, b: usize, out: &mut Vec<Door>| {
            if b < a + 4 {
                return;
            }
            let pa = [pp[2 * a], pp[2 * a + 1]];
            let pb = [pp[2 * b], pp[2 * b + 1]];
            let mi = (a + b) >> 1;
            let pm = [pp[2 * mi], pp[2 * mi + 1]];
            let cc = match circle3(pa, pm, pb) {
                Some(c) => c,
                None => return,
            };
            let r = cc[2] * m;
            if r < 0.55 || r > 1.35 {
                return;
            }
            for t in a..=b {
                if (hypot(pp[2 * t] - cc[0], pp[2 * t + 1] - cc[1]) - cc[2]).abs() * m > 0.03 {
                    return;
                }
            }
            let a0 = atan2(pa[1] - cc[1], pa[0] - cc[0]);
            let a1 = atan2(pb[1] - cc[1], pb[0] - cc[0]);
            let mut sw = (a1 - a0).abs();
            if sw > PI {
                sw = 2.0 * PI - sw;
            }
            let deg = sw * 180.0 / PI;
            if !(60.0..=100.0).contains(&deg) {
                return;
            }
            out.push(Door {
                hx: cc[0],
                hy: cc[1],
                r: cc[2],
                e0: pa,
                e1: pb,
                rm: r,
                need_leaf,
            });
        };
        let mut s0 = 0usize;
        for t in 1..n {
            let len = hypot(pp[2 * t] - pp[2 * t - 2], pp[2 * t + 1] - pp[2 * t - 1]) * m;
            let mut ok = len > 0.0 && len < 0.25;
            if ok && t >= 2 {
                let ax = pp[2 * t - 2] - pp[2 * t - 4];
                let ay = pp[2 * t - 1] - pp[2 * t - 3];
                let bx = pp[2 * t] - pp[2 * t - 2];
                let by = pp[2 * t + 1] - pp[2 * t - 1];
                let turn = atan2(ax * by - ay * bx, ax * bx + ay * by).abs() * 180.0 / PI;
                if turn > 20.0 || turn < 0.2 {
                    ok = if t - 1 == s0 { ok } else { false };
                }
            }
            if !ok {
                if t >= 1 {
                    flush(s0, t - 1, &mut out);
                }
                s0 = t;
            }
        }
        if n >= 1 {
            flush(s0, n - 1, &mut out);
        }
    }
    // merge duplicates (same hinge & radius)
    let mut res: Vec<Door> = Vec::new();
    for d in out {
        if !res
            .iter()
            .any(|e| hypot(e.hx - d.hx, e.hy - d.hy) * m < 0.05 && (e.rm - d.rm).abs() < 0.05)
        {
            res.push(d);
        }
    }
    // An arc on a wall layer or found by geometry only counts as a door when a straight leaf runs from its hinge to one end.
    let mut leaf_idx: Option<EndpointIndex> = None;
    res.into_iter()
        .filter(|d| {
            if !d.need_leaf {
                return true;
            }
            if leaf_idx.is_none() {
                leaf_idx = Some(build_endpoint_index(ext, m, role_of));
            }
            has_leaf(ext, m, d, leaf_idx.as_ref().unwrap())
        })
        .collect()
}

pub struct EndpointIndex {
    q: f64,
    map: HashMap<(i64, i64), Vec<usize>>,
}

fn ckey(v: f64) -> i64 {
    let r = round(v);
    if r == 0.0 {
        0
    } else {
        r as i64
    }
}

pub fn build_endpoint_index(
    ext: &Ext,
    m: f64,
    role_of: &dyn Fn(i32) -> &'static str,
) -> EndpointIndex {
    let q = 0.05 / m;
    let mut map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let multi = ext.layers.len() > 1;
    for i in 0..ext.n_segs() {
        if role_of(ext.seg_layer[i]) == "ignore" && multi {
            continue;
        }
        let s = ext.seg(i);
        for e in [0, 2] {
            map.entry((ckey(s[e] / q), ckey(s[e + 1] / q)))
                .or_default()
                .push(i);
        }
    }
    EndpointIndex { q, map }
}

pub fn has_leaf(ext: &Ext, m: f64, d: &Door, idx: &EndpointIndex) -> bool {
    let cx = ckey(d.hx / idx.q);
    let cy = ckey(d.hy / idx.q);
    let tol = 0.06 / m;
    for dx in -1..=1 {
        for dy in -1..=1 {
            if let Some(list) = idx.map.get(&(cx + dx, cy + dy)) {
                for &i in list {
                    let s = ext.seg(i);
                    let a = [s[0], s[1]];
                    let b = [s[2], s[3]];
                    let far = if hypot(a[0] - d.hx, a[1] - d.hy) < hypot(b[0] - d.hx, b[1] - d.hy) {
                        b
                    } else {
                        a
                    };
                    if (hypot(far[0] - d.hx, far[1] - d.hy) - d.r).abs() > 0.1 * d.r {
                        continue;
                    }
                    for e in [d.e0, d.e1] {
                        if hypot(far[0] - e[0], far[1] - e[1]) < tol {
                            return true;
                        }
                    }
                }
            }
        }
    }
    false
}

/// Door detection from door-layer blocks (leaf + swing, however the swing is drawn).
pub fn detect_door_clusters(ext: &Ext, m: f64, role_of: &dyn Fn(i32) -> &'static str) -> Vec<Door> {
    let n = ext.n_segs();
    let mut idx: Vec<usize> = Vec::new();
    for i in 0..n {
        let rr = role_of(ext.seg_layer[i]);
        if rr != "door" && rr != "opening" {
            continue;
        }
        let s = ext.seg(i);
        let l = hypot(s[2] - s[0], s[3] - s[1]) * m;
        if l > 0.0 && l < 2.5 {
            idx.push(i);
        }
    }
    let mut par: Vec<usize> = (0..idx.len()).collect();
    fn find(par: &mut [usize], mut a: usize) -> usize {
        while par[a] != a {
            par[a] = par[par[a]];
            a = par[a];
        }
        a
    }
    let q = 0.03 / m;
    let mut cells: HashMap<(i64, i64), usize> = HashMap::new();
    for (a, &i) in idx.iter().enumerate() {
        let s = ext.seg(i);
        for e in [0, 2] {
            let cx = ckey(s[e] / q);
            let cy = ckey(s[e + 1] / q);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(&b) = cells.get(&(cx + dx, cy + dy)) {
                        let ra = find(&mut par, a);
                        let rb = find(&mut par, b);
                        if ra != rb {
                            par[ra] = rb;
                        }
                    }
                }
            }
            cells.insert((cx, cy), a);
        }
    }
    let mut groups: OrdMap<usize, Vec<usize>> = OrdMap::new();
    for (a, &i) in idx.iter().enumerate() {
        let r = find(&mut par, a);
        match groups.get_mut(&r) {
            Some(g) => g.push(i),
            None => groups.set(r, vec![i]),
        }
    }
    let mut doors = Vec::new();
    let mut scratch: Vec<usize> = Vec::new();
    for g in groups.vals.iter() {
        let np = 2 * g.len();
        let mut px = vec![0f64; np];
        let mut py = vec![0f64; np];
        for (k, &i) in g.iter().enumerate() {
            let s = ext.seg(i);
            px[2 * k] = s[0];
            py[2 * k] = s[1];
            px[2 * k + 1] = s[2];
            py[2 * k + 1] = s[3];
        }
        struct Grid {
            cs: f64,
            mnx: f64,
            mny: f64,
            stride: f64,
            map: HashMap<(i64, i64), Vec<usize>>,
        }
        let mut grid: Option<Grid> = None;
        if np > 300 {
            let cs = 0.25 / m;
            let (mut mnx, mut mny, mut mxy) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY);
            let mut gx = vec![0f64; np];
            let mut gy = vec![0f64; np];
            for k in 0..np {
                let a = (px[k] / cs).floor();
                let b = (py[k] / cs).floor();
                gx[k] = a;
                gy[k] = b;
                if a < mnx {
                    mnx = a;
                }
                if b < mny {
                    mny = b;
                }
                if b > mxy {
                    mxy = b;
                }
            }
            let stride = mxy - mny + 1.0;
            let mut map: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
            for k in 0..np {
                map.entry(((gx[k] - mnx) as i64, (gy[k] - mny) as i64))
                    .or_default()
                    .push(k);
            }
            grid = Some(Grid {
                cs,
                mnx,
                mny,
                stride,
                map,
            });
        }
        let near = |hx: f64, hy: f64, w: f64, reach: f64, scratch: &mut Vec<usize>, gr: &Grid| {
            let r = reach * w;
            let ax = ((hx - r) / gr.cs).floor() - gr.mnx;
            let bx = ((hx + r) / gr.cs).floor() - gr.mnx;
            let ay = (((hy - r) / gr.cs).floor() - gr.mny).max(0.0);
            let by = (((hy + r) / gr.cs).floor() - gr.mny).min(gr.stride - 1.0);
            scratch.clear();
            let mut x = ax.max(0.0);
            while x <= bx {
                let mut y = ay;
                while y <= by {
                    if let Some(l) = gr.map.get(&(x as i64, y as i64)) {
                        scratch.extend_from_slice(l);
                    }
                    y += 1.0;
                }
                x += 1.0;
            }
            scratch.sort_unstable();
        };
        struct Best {
            d: Door,
            score: f64,
        }
        let mut best: Option<Best> = None;
        for &i in g {
            let s = ext.seg(i);
            let a = [s[0], s[1]];
            let b = [s[2], s[3]];
            let w = hypot(b[0] - a[0], b[1] - a[1]);
            let wm = w * m;
            if !(0.55..=1.35).contains(&wm) {
                continue;
            }
            for (h, f) in [(a, b), (b, a)] {
                let (fx, fy, hx, hy) = (f[0] - h[0], f[1] - h[1], h[0], h[1]);
                let nc = match grid.as_ref() {
                    Some(gr) => {
                        near(hx, hy, w, 1.1, &mut scratch, gr);
                        scratch.len()
                    }
                    None => np,
                };
                let cand = |ci: usize| if grid.is_some() { scratch[ci] } else { ci };
                let mut on_arc: i64 = -1;
                for ci in 0..nc {
                    let k = cand(ci);
                    let cx = px[k] - hx;
                    let cy = py[k] - hy;
                    let d = hypot(cx, cy);
                    if (d - w).abs() > 0.08 * w {
                        continue;
                    }
                    let ang = atan2(fx * cy - fy * cx, fx * cx + fy * cy).abs() * 180.0 / PI;
                    if !(75.0..=105.0).contains(&ang) {
                        continue;
                    }
                    if on_arc < 0 {
                        on_arc = 0;
                        for j in 0..nc {
                            let kk = cand(j);
                            let dd = hypot(px[kk] - hx, py[kk] - hy);
                            if (dd - w).abs() < 0.04 * w {
                                on_arc += 1;
                            }
                        }
                    }
                    if on_arc < 3 {
                        break;
                    }
                    let score = on_arc as f64 - (ang - 90.0).abs() / 30.0;
                    if best.as_ref().map_or(true, |b| score > b.score) {
                        let c = [px[k], py[k]];
                        best = Some(Best {
                            d: Door {
                                hx,
                                hy,
                                r: w,
                                e0: f,
                                e1: c,
                                rm: wm,
                                need_leaf: false,
                            },
                            score,
                        });
                    }
                }
            }
        }
        if let Some(b) = best {
            doors.push(b.d);
        }
    }
    doors
}

pub struct WallOpts<'a> {
    pub min_len: f64,
    pub min_t: f64,
    pub max_t: f64,
    pub ang_tol: f64,
    pub thick: f64,
    pub role_of: Option<&'a dyn Fn(i32) -> &'static str>,
}
impl<'a> Default for WallOpts<'a> {
    fn default() -> Self {
        WallOpts {
            min_len: 0.6,
            min_t: 0.07,
            max_t: 0.45,
            ang_tol: 2.0,
            thick: 0.08,
            role_of: None,
        }
    }
}

/// Geometry wall fallback: parallel line pairs (and thick strokes). One flag per segment (1 = wall).
pub fn detect_walls_geometry(ext: &Ext, m: f64, opt: &WallOpts) -> Vec<u8> {
    let n = ext.n_segs();
    let mut flag = vec![0u8; n];
    struct Cand {
        i: usize,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        ang: f64,
    }
    let mut cand: Vec<Cand> = Vec::new();
    let multi = ext.layers.len() > 1;
    for i in 0..n {
        if let Some(ro) = opt.role_of {
            if ro(ext.seg_layer[i]) == "ignore" && multi {
                continue;
            }
        }
        let [x1, y1, x2, y2] = ext.seg(i);
        let len = hypot(x2 - x1, y2 - y1) * m;
        if ext.seg_lw[i] as f64 * m >= opt.thick && len >= 0.2 {
            flag[i] = 1;
            continue;
        }
        if len < opt.min_len {
            continue;
        }
        let mut ang = atan2(y2 - y1, x2 - x1) * 180.0 / PI;
        if ang < 0.0 {
            ang += 180.0;
        }
        if ang >= 180.0 {
            ang -= 180.0;
        }
        cand.push(Cand {
            i,
            x1,
            y1,
            x2,
            y2,
            ang,
        });
    }
    let bw = opt.ang_tol;
    let nb = 180.0 / bw;
    let mut bucket: OrdMap<i64, Vec<usize>> = OrdMap::new();
    for (ci, c) in cand.iter().enumerate() {
        let b = round(c.ang / bw);
        let k = ((b % nb) + nb) % nb;
        let k = k as i64;
        match bucket.get_mut(&k) {
            Some(v) => v.push(ci),
            None => bucket.set(k, vec![ci]),
        }
    }
    let keys = bucket.keys.clone();
    struct Item {
        c: usize,
        own: bool,
        o: f64,
        s0: f64,
        s1: f64,
    }
    for &k in &keys {
        let own = bucket.get(&k).cloned().unwrap_or_default();
        let nk = (((k + 1) as f64) % nb) as i64;
        let next: Vec<usize> = bucket.get(&nk).cloned().unwrap_or_default();
        let th = k as f64 * bw * PI / 180.0;
        let (nx, ny, tx, ty) = (
            -crate::jsmath::sin(th),
            crate::jsmath::cos(th),
            crate::jsmath::cos(th),
            crate::jsmath::sin(th),
        );
        let mut items: Vec<Item> = own
            .iter()
            .map(|&c| (c, true))
            .chain(next.iter().map(|&c| (c, false)))
            .map(|(ci, is_own)| {
                let c = &cand[ci];
                let o = ((c.x1 + c.x2) / 2.0 * nx + (c.y1 + c.y2) / 2.0 * ny) * m;
                let mut s0 = (c.x1 * tx + c.y1 * ty) * m;
                let mut s1 = (c.x2 * tx + c.y2 * ty) * m;
                if s0 > s1 {
                    std::mem::swap(&mut s0, &mut s1);
                }
                Item {
                    c: ci,
                    own: is_own,
                    o,
                    s0,
                    s1,
                }
            })
            .collect();
        items.sort_by(|p, q| crate::jsmath::cmp(p.o, q.o));
        for a in 0..items.len() {
            let ia = &items[a];
            if !ia.own {
                continue;
            }
            let ca = &cand[ia.c];
            let mut b = a + 1;
            while b < items.len() && items[b].o - ia.o <= opt.max_t {
                let ib = &items[b];
                b += 1;
                if ib.o - ia.o < opt.min_t {
                    continue;
                }
                let cb = &cand[ib.c];
                let da = (ca.ang - cb.ang).abs();
                if da > opt.ang_tol && (da - 180.0).abs() > opt.ang_tol {
                    continue;
                }
                let ov = ia.s1.min(ib.s1) - ia.s0.max(ib.s0);
                if ov <= 0.0 {
                    continue;
                }
                if ov >= 0.6 * (ia.s1 - ia.s0).min(ib.s1 - ib.s0) {
                    flag[ca.i] = 1;
                    flag[cb.i] = 1;
                }
            }
        }
    }
    flag
}

/// Auto crop: the largest cluster of wall geometry (2 m cells, joined within 2 cells), plus a margin for the street/hardstand.
pub fn auto_crop(ext: &Ext, is_wall: &[u8], m: f64, margin_m: f64) -> Option<[f64; 4]> {
    let c = 2.0 / m;
    let mut cells: OrdMap<(i64, i64), usize> = OrdMap::new();
    for i in 0..ext.n_segs() {
        if is_wall[i] == 0 {
            continue;
        }
        let s = ext.seg(i);
        let k = (
            crate::jsmath::key((s[0] / c).floor()),
            crate::jsmath::key((s[1] / c).floor()),
        );
        match cells.get_mut(&k) {
            Some(v) => *v += 1,
            None => cells.set(k, 1),
        }
    }
    let mut seen: HashSet<(i64, i64)> = HashSet::new();
    let mut best: Option<(usize, [i64; 4])> = None;
    for k0 in cells.keys.iter() {
        if seen.contains(k0) {
            continue;
        }
        let mut q = vec![*k0];
        seen.insert(*k0);
        let mut sum = 0usize;
        let mut bb = [i64::MAX, i64::MAX, i64::MIN, i64::MIN];
        while let Some(k) = q.pop() {
            sum += *cells.get(&k).unwrap();
            let (x, y) = k;
            bb = [bb[0].min(x), bb[1].min(y), bb[2].max(x), bb[3].max(y)];
            for dx in -2..=2 {
                for dy in -2..=2 {
                    let kk = (x + dx, y + dy);
                    if cells.has(&kk) && !seen.contains(&kk) {
                        seen.insert(kk);
                        q.push(kk);
                    }
                }
            }
        }
        if best.map_or(true, |b| sum > b.0) {
            best = Some((sum, bb));
        }
    }
    let (_, bb) = best?;
    let mg = margin_m / m;
    Some([
        bb[0] as f64 * c - mg,
        bb[1] as f64 * c - mg,
        (bb[2] + 1) as f64 * c + mg,
        (bb[3] + 1) as f64 * c + mg,
    ])
}
