//! AES streaming DXF reader (port of readDxf in dwgreader.js). Scans the bytes pair by pair (group code line, value line).
//! Sections HEADER ($INSUNITS), TABLES/LAYER, BLOCKS, ENTITIES; everything else is skipped.
//! Entities read: LINE, LWPOLYLINE, POLYLINE+VERTEX+SEQEND, ARC, CIRCLE, ELLIPSE, SOLID, SPLINE, INSERT (with column/row arrays).

use crate::jsmath::{cos, parse_float, sin, PI};
use crate::model::{Block, Ent, Geom, Model, ReadInfo, RotUnit};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

const W1252: [u16; 32] = [
    0x20AC, 0x81, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160, 0x2039,
    0x0152, 0x8D, 0x017D, 0x8F, 0x90, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014,
    0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0x9D, 0x017E, 0x0178,
];

/// ASCII as is; UTF-8 when the bytes are valid UTF-8, otherwise windows-1252; `\U+XXXX` escapes honoured.
pub fn decode_text(b: &[u8]) -> String {
    let s = match std::str::from_utf8(b) {
        Ok(s) => s.to_string(),
        Err(_) => b
            .iter()
            .map(|&c| {
                if (0x80..0xA0).contains(&c) {
                    char::from_u32(W1252[(c - 0x80) as usize] as u32).unwrap_or('?')
                } else {
                    c as char
                }
            })
            .collect(),
    };
    if !s.contains("\\U+") {
        return s;
    }
    let mut out = String::with_capacity(s.len());
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < s.len() {
        if bytes[i] == b'\\'
            && i + 7 <= s.len()
            && &s[i..i + 3] == "\\U+"
            && s.is_char_boundary(i + 7)
            && s[i + 3..i + 7].chars().all(|c| c.is_ascii_hexdigit())
        {
            let v = u32::from_str_radix(&s[i + 3..i + 7], 16).unwrap_or(0xFFFD);
            out.push(char::from_u32(v).unwrap_or('\u{FFFD}'));
            i += 7;
        } else {
            let ch = s[i..].chars().next().unwrap();
            out.push(ch);
            i += ch.len_utf8();
        }
    }
    out
}

const POW10: [f64; 23] = [
    1.0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16,
    1e17, 1e18, 1e19, 1e20, 1e21, 1e22,
];
const DEG: f64 = PI / 180.0;

struct Rd<'a> {
    b: &'a [u8],
    n: usize,
    pos: usize,
    code: i64,
    vs: usize,
    ve: usize,
    line_no: usize,
    cache: HashMap<Vec<u8>, Arc<str>>,
}

impl<'a> Rd<'a> {
    #[inline]
    fn at(&self, i: usize) -> u8 {
        if i < self.n {
            self.b[i]
        } else {
            0
        }
    }
    /// reads the next pair; Ok(false) at the end of the data. The value range is trimmed of blanks.
    fn next_pair(&mut self) -> Result<bool, String> {
        let (b, n) = (self.b, self.n);
        if self.pos >= n {
            return Ok(false);
        }
        let mut i = self.pos;
        while i < n && (b[i] == 32 || b[i] == 9) {
            i += 1;
        }
        let mut c: i64 = 0;
        let mut digits = 0;
        while i < n && b[i].is_ascii_digit() {
            c = c.wrapping_mul(10).wrapping_add((b[i] - 48) as i64);
            i += 1;
            digits += 1;
        }
        let mut neg = false;
        if digits == 0 && self.at(i) == 45 && i < n {
            neg = true;
            i += 1;
            while i < n && b[i].is_ascii_digit() {
                c = c.wrapping_mul(10).wrapping_add((b[i] - 48) as i64);
                i += 1;
                digits += 1;
            }
        }
        while i < n && (b[i] == 32 || b[i] == 9) {
            i += 1;
        }
        if digits == 0 || (i < n && b[i] != 10 && b[i] != 13) {
            return Err(format!(
                "This DXF looks damaged (expected a group code at byte {}).",
                self.pos
            ));
        }
        if i < n && b[i] == 13 && self.at(i + 1) == 10 {
            i += 1;
        }
        i += 1;
        self.code = if neg { -c } else { c };
        let mut s = i;
        while i < n && b[i] != 10 && b[i] != 13 {
            i += 1;
        }
        let mut e = i.min(n);
        if i < n && b[i] == 13 && self.at(i + 1) == 10 {
            i += 1;
        }
        i += 1;
        let s0 = s.min(n);
        s = s0;
        while s < e && (b[s] == 32 || b[s] == 9) {
            s += 1;
        }
        while e > s && (b[e - 1] == 32 || b[e - 1] == 9) {
            e -= 1;
        }
        self.vs = s;
        self.ve = e;
        self.pos = i;
        self.line_no += 1;
        Ok(true)
    }
    fn val(&self) -> &'a [u8] {
        &self.b[self.vs..self.ve]
    }
    fn str(&mut self) -> Arc<str> {
        let v = self.val();
        if let Some(s) = self.cache.get(v) {
            return s.clone();
        }
        let s: Arc<str> = Arc::from(decode_text(v).as_str());
        self.cache.insert(v.to_vec(), s.clone());
        s
    }
    fn ascii(&self) -> String {
        self.val().iter().map(|&c| c as char).collect()
    }
    fn type_is(&self, t: &str) -> bool {
        self.val() == t.as_bytes()
    }
    /// exact for up to 15 significant digits and |exponent| <= 22 (one correctly rounded operation), parseFloat otherwise
    fn num(&self) -> f64 {
        let b = self.b;
        let (vs, ve) = (self.vs, self.ve);
        let at = |i: usize| {
            if i < ve {
                b[i]
            } else if i < self.n {
                b[i]
            } else {
                0
            }
        };
        let mut i = vs;
        let mut neg = false;
        if i < ve && b[i] == 45 {
            neg = true;
            i += 1;
        } else if i < ve && b[i] == 43 {
            i += 1;
        }
        let mut m = 0f64;
        let mut nd = 0;
        let mut ex: i64 = 0;
        let mut dot = false;
        let mut any = false;
        while i < ve {
            let c = b[i];
            if c.is_ascii_digit() {
                any = true;
                if m > 0.0 || c != 48 {
                    nd += 1;
                }
                m = m * 10.0 + (c - 48) as f64;
                if dot {
                    ex -= 1;
                }
            } else if c == 46 && !dot {
                dot = true;
            } else {
                break;
            }
            i += 1;
        }
        if any && i < ve && (b[i] == 69 || b[i] == 101) {
            i += 1;
            let mut es = 1;
            let mut ev: i64 = 0;
            let mut ed = false;
            if at(i) == 45 && i < ve {
                es = -1;
                i += 1;
            } else if at(i) == 43 && i < ve {
                i += 1;
            }
            while i < ve && b[i].is_ascii_digit() {
                ev = (ev * 10 + (b[i] - 48) as i64).min(1 << 40);
                ed = true;
                i += 1;
            }
            if !ed {
                any = false;
            } else {
                ex += es * ev;
            }
        }
        if any && i == ve && nd <= 15 && (-22..=22).contains(&ex) {
            let v = if ex < 0 {
                m / POW10[(-ex) as usize]
            } else {
                m * POW10[ex as usize]
            };
            return if neg { -v } else { v };
        }
        let v = parse_float(&self.ascii());
        if v.is_nan() {
            0.0
        } else {
            v
        }
    }
    fn int(&self) -> i64 {
        let b = self.b;
        let mut i = self.vs;
        let mut neg = false;
        let mut v: i64 = 0;
        if i < self.ve && b[i] == 45 {
            neg = true;
            i += 1;
        }
        while i < self.ve && b[i].is_ascii_digit() {
            v = v.wrapping_mul(10).wrapping_add((b[i] - 48) as i64);
            i += 1;
        }
        if neg {
            -v
        } else {
            v
        }
    }
}

#[derive(Default)]
struct Counts {
    n_ent: usize,
    n_skipped: usize,
    n_polyface: usize,
}

/// Reads entities from the current pair until a group 0 ENDBLK / ENDSEC / BLOCK / SECTION / EOF (left as the current pair,
/// returns true) or the end of the data (returns false).
fn read_entities(
    r: &mut Rd,
    out: &mut Vec<Ent>,
    k: &mut Counts,
    layer0: &Arc<str>,
) -> Result<bool, String> {
    let mut have = true;
    while have {
        if r.code != 0 {
            have = r.next_pair()?;
            continue;
        }
        if r.type_is("ENDBLK")
            || r.type_is("ENDSEC")
            || r.type_is("EOF")
            || r.type_is("BLOCK")
            || r.type_is("SECTION")
        {
            return Ok(true);
        }
        macro_rules! groups {
            (|$c:ident| $body:block) => {{
                loop {
                    have = r.next_pair()?;
                    if !have || r.code == 0 {
                        break;
                    }
                    let $c = r.code;
                    $body
                }
            }};
        }
        if r.type_is("LINE") {
            let mut layer = layer0.clone();
            let (mut ax, mut ay, mut bx, mut by, mut ha, mut hb) =
                (0.0, 0.0, 0.0, 0.0, false, false);
            groups!(|c| {
                match c {
                    8 => layer = r.str(),
                    10 => {
                        ax = r.num();
                        ha = true
                    }
                    20 => ay = r.num(),
                    11 => {
                        bx = r.num();
                        hb = true
                    }
                    21 => by = r.num(),
                    _ => {}
                }
            });
            if ha && hb {
                out.push(Ent {
                    g: Geom::Line {
                        a: [ax, ay],
                        b: [bx, by],
                    },
                    layer,
                });
                k.n_ent += 1;
            } else {
                k.n_skipped += 1;
            }
        } else if r.type_is("LWPOLYLINE") {
            let mut layer = layer0.clone();
            let mut fl = 0i64;
            let mut v: Vec<[f64; 3]> = Vec::new();
            groups!(|c| {
                match c {
                    8 => layer = r.str(),
                    70 => fl = r.int(),
                    10 => v.push([r.num(), 0.0, 0.0]),
                    20 => {
                        if let Some(q) = v.last_mut() {
                            q[1] = r.num()
                        }
                    }
                    42 => {
                        if let Some(q) = v.last_mut() {
                            q[2] = r.num()
                        }
                    }
                    _ => {}
                }
            });
            if v.len() >= 2 {
                out.push(Ent {
                    g: Geom::Poly {
                        v,
                        closed: fl & 1 != 0,
                    },
                    layer,
                });
                k.n_ent += 1;
            } else {
                k.n_skipped += 1;
            }
        } else if r.type_is("POLYLINE") {
            let mut layer = layer0.clone();
            let mut fl = 0i64;
            let mut v: Vec<[f64; 3]> = Vec::new();
            groups!(|c| {
                if c == 8 {
                    layer = r.str();
                } else if c == 70 {
                    fl = r.int();
                }
            });
            while have && r.code == 0 && r.type_is("VERTEX") {
                let (mut x, mut y, mut bu) = (0.0, 0.0, 0.0);
                groups!(|c| {
                    match c {
                        10 => x = r.num(),
                        20 => y = r.num(),
                        42 => bu = r.num(),
                        _ => {}
                    }
                });
                v.push([x, y, bu]);
            }
            if have && r.code == 0 && r.type_is("SEQEND") {
                groups!(|_c| {});
            }
            if fl & 64 != 0 {
                k.n_polyface += 1;
            } else if v.len() >= 2 {
                out.push(Ent {
                    g: Geom::Poly {
                        v,
                        closed: fl & 1 != 0,
                    },
                    layer,
                });
                k.n_ent += 1;
            } else {
                k.n_skipped += 1;
            }
        } else if r.type_is("ARC") || r.type_is("CIRCLE") {
            let is_arc = r.type_is("ARC");
            let mut layer = layer0.clone();
            let (mut cx, mut cy, mut rad, mut a0, mut a1) = (0.0, 0.0, 0.0, 0.0, 360.0);
            groups!(|c| {
                match c {
                    8 => layer = r.str(),
                    10 => cx = r.num(),
                    20 => cy = r.num(),
                    40 => rad = r.num(),
                    50 => a0 = r.num(),
                    51 => a1 = r.num(),
                    _ => {}
                }
            });
            let g = if is_arc {
                Geom::Arc {
                    c: [cx, cy],
                    r: rad,
                    a0: a0 * DEG,
                    a1: a1 * DEG,
                }
            } else {
                Geom::Circle {
                    c: [cx, cy],
                    r: rad,
                }
            };
            out.push(Ent { g, layer });
            k.n_ent += 1;
        } else if r.type_is("ELLIPSE") {
            let mut layer = layer0.clone();
            let (mut cx, mut cy, mut mx, mut my, mut ratio, mut a0, mut a1) =
                (0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 2.0 * PI);
            groups!(|c| {
                match c {
                    8 => layer = r.str(),
                    10 => cx = r.num(),
                    20 => cy = r.num(),
                    11 => mx = r.num(),
                    21 => my = r.num(),
                    40 => ratio = r.num(),
                    41 => a0 = r.num(),
                    42 => a1 = r.num(),
                    _ => {}
                }
            });
            out.push(Ent {
                g: Geom::Ellipse {
                    c: [cx, cy],
                    maj: [mx, my],
                    ratio,
                    a0,
                    a1,
                },
                layer,
            });
            k.n_ent += 1;
        } else if r.type_is("SOLID") {
            let mut layer = layer0.clone();
            let mut p = [[0.0f64; 2]; 4];
            let mut got = [false; 4];
            groups!(|c| {
                if c == 8 {
                    layer = r.str();
                } else if (10..=13).contains(&c) {
                    p[(c - 10) as usize][0] = r.num();
                    got[(c - 10) as usize] = true;
                } else if (20..=23).contains(&c) {
                    p[(c - 20) as usize][1] = r.num();
                }
            });
            let pts: Vec<[f64; 2]> = (0..4).filter(|&i| got[i]).map(|i| p[i]).collect();
            if pts.len() >= 3 {
                let q: Vec<[f64; 2]> = if pts.len() == 4 {
                    vec![pts[0], pts[1], pts[3], pts[2]]
                } else {
                    pts
                };
                out.push(Ent {
                    g: Geom::Poly {
                        v: q.iter().map(|a| [a[0], a[1], 0.0]).collect(),
                        closed: true,
                    },
                    layer,
                });
                k.n_ent += 1;
            } else {
                k.n_skipped += 1;
            }
        } else if r.type_is("SPLINE") {
            let mut layer = layer0.clone();
            let mut ctrl: Vec<[f64; 2]> = Vec::new();
            let mut fit: Vec<[f64; 2]> = Vec::new();
            groups!(|c| {
                match c {
                    8 => layer = r.str(),
                    10 => ctrl.push([r.num(), 0.0]),
                    20 => {
                        if let Some(q) = ctrl.last_mut() {
                            q[1] = r.num()
                        }
                    }
                    11 => fit.push([r.num(), 0.0]),
                    21 => {
                        if let Some(q) = fit.last_mut() {
                            q[1] = r.num()
                        }
                    }
                    _ => {}
                }
            });
            let pts = if !fit.is_empty() { fit } else { ctrl };
            if pts.len() > 1 {
                out.push(Ent {
                    g: Geom::Poly {
                        v: pts.iter().map(|a| [a[0], a[1], 0.0]).collect(),
                        closed: false,
                    },
                    layer,
                });
                k.n_ent += 1;
            } else {
                k.n_skipped += 1;
            }
        } else if r.type_is("INSERT") {
            let mut layer = layer0.clone();
            let mut name: Option<Arc<str>> = None;
            let (mut px, mut py, mut sx, mut sy, mut rot) = (0.0, 0.0, 1.0, 1.0, 0.0);
            let (mut cols, mut rows, mut cs, mut rs) = (1i64, 1i64, 0.0, 0.0);
            groups!(|c| {
                match c {
                    8 => layer = r.str(),
                    2 => name = Some(r.str()),
                    10 => px = r.num(),
                    20 => py = r.num(),
                    41 => sx = r.num(),
                    42 => sy = r.num(),
                    50 => rot = r.num(),
                    70 => cols = r.int(),
                    71 => rows = r.int(),
                    44 => cs = r.num(),
                    45 => rs = r.num(),
                    _ => {}
                }
            });
            if name.is_some() {
                k.n_ent += 1;
                if (cols > 1 || rows > 1) && (cols as i128) * (rows as i128) <= 1_000_000 {
                    let rr = rot * DEG;
                    let (c, s) = (cos(rr), sin(rr));
                    for i in 0..rows.max(1) {
                        for j in 0..cols.max(1) {
                            let dx = j as f64 * cs;
                            let dy = i as f64 * rs;
                            out.push(Ent {
                                g: Geom::Insert {
                                    name: name.clone(),
                                    p: [px + dx * c - dy * s, py + dx * s + dy * c],
                                    sx,
                                    sy,
                                    rot,
                                },
                                layer: layer.clone(),
                            });
                        }
                    }
                } else {
                    out.push(Ent {
                        g: Geom::Insert {
                            name,
                            p: [px, py],
                            sx,
                            sy,
                            rot,
                        },
                        layer,
                    });
                }
            }
        } else {
            groups!(|_c| {});
        }
    }
    Ok(false)
}

/// Read an ASCII DXF into the normalised model (rotations in degrees, as DXF stores them).
pub fn read_dxf(buf: &[u8]) -> Result<Model, String> {
    let t0 = std::time::Instant::now();
    let n = buf.len();
    let mut pos = 0;
    if n >= 3 && buf[0] == 0xEF && buf[1] == 0xBB && buf[2] == 0xBF {
        pos = 3;
    }
    if n >= pos + 18 && &buf[pos..pos + 18] == b"AutoCAD Binary DXF" {
        return Err("Binary DXF is not supported: save as ASCII DXF or as DWG 2013/2018.".into());
    }
    let mut r = Rd {
        b: buf,
        n,
        pos,
        code: 0,
        vs: 0,
        ve: 0,
        line_no: 0,
        cache: HashMap::new(),
    };
    let layer0: Arc<str> = Arc::from("0");
    let mut layers: Vec<String> = Vec::new();
    let mut layer_seen: HashSet<String> = HashSet::new();
    let mut hidden: HashSet<String> = HashSet::new();
    let mut blocks: HashMap<Arc<str>, Block> = HashMap::new();
    let mut ents: Vec<Ent> = Vec::new();
    let mut insunits: Option<i64> = None;
    let mut k = Counts::default();
    while r.next_pair()? {
        if r.code != 0 {
            continue;
        }
        if r.type_is("EOF") {
            break;
        }
        if !r.type_is("SECTION") {
            continue;
        }
        if !r.next_pair()? || r.code != 2 {
            continue;
        }
        let name = r.ascii();
        if name == "HEADER" {
            while r.next_pair()? && !(r.code == 0 && r.type_is("ENDSEC")) {
                if r.code == 9 && r.type_is("$INSUNITS") && r.next_pair()? && r.code == 70 {
                    insunits = Some(r.int());
                }
            }
        } else if name == "TABLES" {
            let mut in_layer = false;
            let mut cur: Option<(String, i64, i64)> = None;
            let mut have = r.next_pair()?;
            let flush = |cur: &mut Option<(String, i64, i64)>,
                         layers: &mut Vec<String>,
                         seen: &mut HashSet<String>,
                         hidden: &mut HashSet<String>| {
                if let Some((nm, flags, color)) = cur.take() {
                    if !seen.contains(&nm) {
                        seen.insert(nm.clone());
                        layers.push(nm.clone());
                    }
                    if flags & 3 != 0 || color < 0 {
                        hidden.insert(nm);
                    }
                }
            };
            while have {
                if r.code == 0 {
                    if r.type_is("ENDSEC") {
                        break;
                    }
                    flush(&mut cur, &mut layers, &mut layer_seen, &mut hidden);
                    if r.type_is("TABLE") {
                        in_layer = false;
                        have = r.next_pair()?;
                        if have && r.code == 2 {
                            in_layer = r.type_is("LAYER");
                            have = r.next_pair()?;
                        }
                        continue;
                    }
                    if r.type_is("ENDTAB") {
                        in_layer = false;
                    } else if in_layer && r.type_is("LAYER") {
                        cur = Some((String::new(), 0, 7));
                    }
                    have = r.next_pair()?;
                    continue;
                }
                if let Some(c) = cur.as_mut() {
                    if r.code == 2 {
                        c.0 = r.str().to_string();
                    } else if r.code == 70 {
                        c.1 = r.int();
                    } else if r.code == 62 {
                        c.2 = r.int();
                    }
                }
                have = r.next_pair()?;
            }
            flush(&mut cur, &mut layers, &mut layer_seen, &mut hidden);
        } else if name == "BLOCKS" {
            let mut have = r.next_pair()?;
            while have {
                if r.code != 0 {
                    have = r.next_pair()?;
                    continue;
                }
                if r.type_is("ENDSEC") {
                    break;
                }
                if r.type_is("BLOCK") {
                    let mut bname: Arc<str> = Arc::from("");
                    let (mut bx, mut by) = (0.0, 0.0);
                    loop {
                        have = r.next_pair()?;
                        if !have || r.code == 0 {
                            break;
                        }
                        if r.code == 2 {
                            bname = r.str();
                        } else if r.code == 10 {
                            bx = r.num();
                        } else if r.code == 20 {
                            by = r.num();
                        }
                    }
                    let mut list = Vec::new();
                    if have {
                        have = read_entities(&mut r, &mut list, &mut k, &layer0)?;
                    }
                    blocks.insert(
                        bname,
                        Block {
                            base: [bx, by],
                            ents: list,
                        },
                    );
                    if have && r.code == 0 && r.type_is("ENDBLK") {
                        have = r.next_pair()?;
                    }
                } else {
                    have = r.next_pair()?;
                }
            }
        } else if name == "ENTITIES" {
            if r.next_pair()? {
                read_entities(&mut r, &mut ents, &mut k, &layer0)?;
            }
        } else {
            while r.next_pair()? && !(r.code == 0 && r.type_is("ENDSEC")) {}
        }
    }
    if r.line_no == 0 {
        return Err("This DXF looks damaged (the file is empty).".into());
    }
    let info = ReadInfo {
        format: "DXF".into(),
        entities: k.n_ent,
        skipped: k.n_skipped,
        polyface_skipped: k.n_polyface,
        bytes: n,
        ms: t0.elapsed().as_secs_f64() * 1000.0,
        ..Default::default()
    };
    Ok(Model {
        ents,
        blocks,
        layers,
        hidden,
        insunits: insunits.map(|v| v as i32),
        rot_unit: RotUnit::Deg,
        info,
    })
}
