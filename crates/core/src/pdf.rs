//! Vector PDF import (port of `extract` in hydcore.js, which reads a pdf.js operator list). The PDF objects come from lopdf;
//! the page content is interpreted here the way pdf.js builds its operator list: path construction, painting, clipping,
//! q/Q/cm, line width, optional-content groups (CAD layers) on BDC /OC and on form XObjects, form XObjects with their matrix.
//! Windows "Print to PDF" triangle fills are merged back into outlines. The drawing scale is looked for in the sheet text.

use crate::ext::{Ext, ExtLayer};
use crate::jsmath::round;
use lopdf::{Dictionary, Document, Object, ObjectId};
use std::collections::HashMap;

pub const PT_MM: f64 = 25.4 / 72.0;

type M6 = [f64; 6];
fn mul(m: &M6, n: &M6) -> M6 {
    [
        m[0] * n[0] + m[2] * n[1],
        m[1] * n[0] + m[3] * n[1],
        m[0] * n[2] + m[2] * n[3],
        m[1] * n[2] + m[3] * n[3],
        m[0] * n[4] + m[2] * n[5] + m[4],
        m[1] * n[4] + m[3] * n[5] + m[5],
    ]
}
#[inline]
fn ap(m: &M6, x: f64, y: f64) -> [f64; 2] {
    [m[0] * x + m[2] * y + m[4], m[1] * x + m[3] * y + m[5]]
}

// ---------- clipping (hatch patterns are long lines trimmed by a clip path) ----------
#[derive(Clone)]
struct Clip {
    e: Vec<[f64; 4]>,
    bb: [f64; 4],
    rect: bool,
}
fn in_poly(x: f64, y: f64, e: &[[f64; 4]]) -> bool {
    let mut c = false;
    for s in e {
        if (s[1] > y) != (s[3] > y) {
            let xi = s[0] + (y - s[1]) * (s[2] - s[0]) / (s[3] - s[1]);
            if x < xi {
                c = !c;
            }
        }
    }
    c
}
fn clip_seg(p: [f64; 2], q: [f64; 2], clips: &[Clip]) -> Vec<[f64; 4]> {
    let mut parts = vec![[p[0], p[1], q[0], q[1]]];
    for c in clips {
        let mut out = Vec::new();
        for s in &parts {
            let [ax, ay, bx, by] = *s;
            let (dx, dy) = (bx - ax, by - ay);
            if ax.max(bx) < c.bb[0]
                || ax.min(bx) > c.bb[2]
                || ay.max(by) < c.bb[1]
                || ay.min(by) > c.bb[3]
            {
                continue;
            }
            if c.rect
                && ax.min(bx) >= c.bb[0]
                && ax.max(bx) <= c.bb[2]
                && ay.min(by) >= c.bb[1]
                && ay.max(by) <= c.bb[3]
            {
                out.push(*s);
                continue;
            }
            let mut ts = vec![0.0, 1.0];
            for e in &c.e {
                let (ex, ey) = (e[2] - e[0], e[3] - e[1]);
                let den = dx * ey - dy * ex;
                if den.abs() < 1e-12 {
                    continue;
                }
                let t = ((e[0] - ax) * ey - (e[1] - ay) * ex) / den;
                let u = ((e[0] - ax) * dy - (e[1] - ay) * dx) / den;
                if t > 0.0 && t < 1.0 && (0.0..=1.0).contains(&u) {
                    ts.push(t);
                }
            }
            ts.sort_by(|a, b| crate::jsmath::cmp(*a, *b));
            for i in 0..ts.len().saturating_sub(1) {
                let (t0, t1) = (ts[i], ts[i + 1]);
                if t1 - t0 < 1e-6 {
                    continue;
                }
                let tm = (t0 + t1) / 2.0;
                if in_poly(ax + dx * tm, ay + dy * tm, &c.e) {
                    out.push([ax + dx * t0, ay + dy * t0, ax + dx * t1, ay + dy * t1]);
                }
            }
        }
        parts = out;
        if parts.is_empty() {
            break;
        }
    }
    parts
}

// ---------- content stream lexer ----------
#[derive(Clone, Debug)]
enum Tok {
    Num(f64),
    Name(String),
    Str(Vec<u8>),
    Arr(Vec<Tok>),
    #[allow(dead_code)]
    Dict(Vec<(String, Tok)>),
    Other,
}

struct Lex<'a> {
    b: &'a [u8],
    i: usize,
}
fn is_ws(c: u8) -> bool {
    matches!(c, 0 | 9 | 10 | 12 | 13 | 32)
}
fn is_delim(c: u8) -> bool {
    matches!(
        c,
        b'(' | b')' | b'<' | b'>' | b'[' | b']' | b'{' | b'}' | b'/' | b'%'
    )
}
enum Item {
    Operand(Tok),
    Op(String),
    ArrEnd,
    DictEnd,
    Eof,
}
impl<'a> Lex<'a> {
    fn skip_ws(&mut self) {
        while self.i < self.b.len() {
            let c = self.b[self.i];
            if is_ws(c) {
                self.i += 1;
            } else if c == b'%' {
                while self.i < self.b.len() && self.b[self.i] != 10 && self.b[self.i] != 13 {
                    self.i += 1;
                }
            } else {
                break;
            }
        }
    }
    fn regular(&mut self) -> &'a [u8] {
        let s = self.i;
        while self.i < self.b.len() && !is_ws(self.b[self.i]) && !is_delim(self.b[self.i]) {
            self.i += 1;
        }
        &self.b[s..self.i]
    }
    fn next(&mut self) -> Item {
        self.skip_ws();
        if self.i >= self.b.len() {
            return Item::Eof;
        }
        let c = self.b[self.i];
        match c {
            b'/' => {
                self.i += 1;
                let r = self.regular();
                let mut name = Vec::with_capacity(r.len());
                let mut k = 0;
                while k < r.len() {
                    if r[k] == b'#' && k + 3 <= r.len() {
                        if let Some(v) = std::str::from_utf8(&r[k + 1..k + 3])
                            .ok()
                            .and_then(|h| u8::from_str_radix(h, 16).ok())
                        {
                            name.push(v);
                            k += 3;
                            continue;
                        }
                    }
                    name.push(r[k]);
                    k += 1;
                }
                Item::Operand(Tok::Name(String::from_utf8_lossy(&name).into_owned()))
            }
            b'(' => {
                self.i += 1;
                let mut depth = 1;
                let mut out = Vec::new();
                while self.i < self.b.len() {
                    let ch = self.b[self.i];
                    self.i += 1;
                    match ch {
                        b'\\' => {
                            if self.i >= self.b.len() {
                                break;
                            }
                            let e = self.b[self.i];
                            self.i += 1;
                            match e {
                                b'n' => out.push(10),
                                b'r' => out.push(13),
                                b't' => out.push(9),
                                b'b' => out.push(8),
                                b'f' => out.push(12),
                                b'0'..=b'7' => {
                                    let mut v = (e - b'0') as u32;
                                    for _ in 0..2 {
                                        if self.i < self.b.len()
                                            && (b'0'..=b'7').contains(&self.b[self.i])
                                        {
                                            v = v * 8 + (self.b[self.i] - b'0') as u32;
                                            self.i += 1;
                                        }
                                    }
                                    out.push(v as u8);
                                }
                                10 => {}
                                13 => {
                                    if self.i < self.b.len() && self.b[self.i] == 10 {
                                        self.i += 1;
                                    }
                                }
                                x => out.push(x),
                            }
                        }
                        b'(' => {
                            depth += 1;
                            out.push(ch);
                        }
                        b')' => {
                            depth -= 1;
                            if depth == 0 {
                                break;
                            }
                            out.push(ch);
                        }
                        x => out.push(x),
                    }
                }
                Item::Operand(Tok::Str(out))
            }
            b'<' => {
                if self.b.get(self.i + 1) == Some(&b'<') {
                    self.i += 2;
                    let mut d = Vec::new();
                    loop {
                        match self.next() {
                            Item::DictEnd | Item::Eof => break,
                            Item::Operand(Tok::Name(k)) => {
                                let v = match self.next() {
                                    Item::Operand(t) => t,
                                    Item::DictEnd | Item::Eof => break,
                                    _ => Tok::Other,
                                };
                                d.push((k, v));
                            }
                            _ => {}
                        }
                    }
                    Item::Operand(Tok::Dict(d))
                } else {
                    self.i += 1;
                    let mut hex = Vec::new();
                    while self.i < self.b.len() && self.b[self.i] != b'>' {
                        let ch = self.b[self.i];
                        if ch.is_ascii_hexdigit() {
                            hex.push(ch);
                        }
                        self.i += 1;
                    }
                    self.i += 1;
                    if hex.len() % 2 == 1 {
                        hex.push(b'0');
                    }
                    let out = hex
                        .chunks(2)
                        .map(|p| {
                            u8::from_str_radix(std::str::from_utf8(p).unwrap(), 16).unwrap_or(0)
                        })
                        .collect();
                    Item::Operand(Tok::Str(out))
                }
            }
            b'>' => {
                self.i += 1;
                if self.b.get(self.i) == Some(&b'>') {
                    self.i += 1;
                }
                Item::DictEnd
            }
            b'[' => {
                self.i += 1;
                let mut a = Vec::new();
                loop {
                    match self.next() {
                        Item::ArrEnd | Item::Eof => break,
                        Item::Operand(t) => a.push(t),
                        Item::Op(_) => a.push(Tok::Other),
                        Item::DictEnd => {}
                    }
                }
                Item::Operand(Tok::Arr(a))
            }
            b']' => {
                self.i += 1;
                Item::ArrEnd
            }
            b'{' | b'}' | b')' => {
                self.i += 1;
                Item::Operand(Tok::Other)
            }
            _ => {
                let r = self.regular();
                if r.is_empty() {
                    self.i += 1;
                    return Item::Operand(Tok::Other);
                }
                let c0 = r[0];
                if c0.is_ascii_digit() || c0 == b'-' || c0 == b'+' || c0 == b'.' {
                    // pdf.js-style number: sign(s), digits, one dot
                    let mut k = 0;
                    let mut neg = false;
                    while k < r.len() && (r[k] == b'-' || r[k] == b'+') {
                        if r[k] == b'-' {
                            neg = true;
                        }
                        k += 1;
                    }
                    let s = k;
                    let mut dot = false;
                    while k < r.len() && (r[k].is_ascii_digit() || (r[k] == b'.' && !dot)) {
                        if r[k] == b'.' {
                            dot = true;
                        }
                        k += 1;
                    }
                    let txt = std::str::from_utf8(&r[s..k]).unwrap_or("0");
                    let v = if txt == "." || txt.is_empty() {
                        0.0
                    } else {
                        txt.parse::<f64>().unwrap_or(0.0)
                    };
                    return Item::Operand(Tok::Num(if neg { -v } else { v }));
                }
                match r {
                    b"true" | b"false" | b"null" => Item::Operand(Tok::Other),
                    _ => Item::Op(String::from_utf8_lossy(r).into_owned()),
                }
            }
        }
    }
    /// after the ID operator of an inline image: skip the image data up to "EI"
    fn skip_inline_image(&mut self) {
        self.i += 1;
        while self.i + 1 < self.b.len() {
            if self.b[self.i] == b'E'
                && self.b[self.i + 1] == b'I'
                && (self.i == 0 || is_ws(self.b[self.i - 1]))
                && self.b.get(self.i + 2).map_or(true, |&c| is_ws(c))
            {
                self.i += 2;
                return;
            }
            self.i += 1;
        }
        self.i = self.b.len();
    }
}

// ---------- fonts, for the scale text only ----------
struct Font {
    two_byte: bool,
    map: HashMap<u32, String>,
}
fn parse_cmap(data: &[u8]) -> HashMap<u32, String> {
    let mut map = HashMap::new();
    let mut lx = Lex { b: data, i: 0 };
    let mut ops: Vec<Tok> = Vec::new();
    let hex_u = |v: &[u8]| -> u32 { v.iter().fold(0u32, |a, &b| a.wrapping_shl(8) | b as u32) };
    let utf16 = |v: &[u8]| -> String {
        let u: Vec<u16> = v
            .chunks(2)
            .map(|p| {
                if p.len() == 2 {
                    ((p[0] as u16) << 8) | p[1] as u16
                } else {
                    p[0] as u16
                }
            })
            .collect();
        String::from_utf16_lossy(&u)
    };
    let mut mode = 0;
    loop {
        match lx.next() {
            Item::Eof => break,
            Item::Op(o) => {
                match o.as_str() {
                    "beginbfchar" => mode = 1,
                    "beginbfrange" => mode = 2,
                    "endbfchar" | "endbfrange" => {
                        if mode == 1 {
                            for p in ops.chunks(2) {
                                if let [Tok::Str(s), Tok::Str(d)] = p {
                                    map.insert(hex_u(s), utf16(d));
                                }
                            }
                        } else if mode == 2 {
                            for p in ops.chunks(3) {
                                if let [Tok::Str(lo), Tok::Str(hi), d] = p {
                                    let (lo, hi) = (hex_u(lo), hex_u(hi));
                                    if hi < lo || hi - lo > 65535 {
                                        continue;
                                    }
                                    match d {
                                        Tok::Str(d) => {
                                            let base = utf16(d);
                                            let mut cs: Vec<u16> = base.encode_utf16().collect();
                                            for c in lo..=hi {
                                                map.insert(c, String::from_utf16_lossy(&cs));
                                                if let Some(l) = cs.last_mut() {
                                                    *l = l.wrapping_add(1);
                                                }
                                            }
                                        }
                                        Tok::Arr(a) => {
                                            for (k, t) in a.iter().enumerate() {
                                                if let Tok::Str(d) = t {
                                                    map.insert(lo + k as u32, utf16(d));
                                                }
                                            }
                                        }
                                        _ => {}
                                    }
                                }
                            }
                        }
                        mode = 0;
                    }
                    _ => {}
                }
                ops.clear();
            }
            Item::Operand(t) => ops.push(t),
            _ => {}
        }
    }
    map
}

fn deref<'d>(doc: &'d Document, o: &'d Object) -> &'d Object {
    let mut cur = o;
    for _ in 0..16 {
        match cur {
            Object::Reference(id) => match doc.get_object(*id) {
                Ok(x) => cur = x,
                Err(_) => return cur,
            },
            _ => return cur,
        }
    }
    cur
}
fn dict_get<'d>(doc: &'d Document, d: &'d Dictionary, k: &[u8]) -> Option<&'d Object> {
    d.get(k).ok().map(|o| deref(doc, o))
}
fn as_dict<'d>(o: &'d Object) -> Option<&'d Dictionary> {
    match o {
        Object::Dictionary(d) => Some(d),
        Object::Stream(s) => Some(&s.dict),
        _ => None,
    }
}
fn num(o: &Object) -> Option<f64> {
    match o {
        Object::Integer(i) => Some(*i as f64),
        Object::Real(r) => Some(*r as f64),
        _ => None,
    }
}
fn ref_id(id: ObjectId) -> String {
    if id.1 == 0 {
        format!("{}R", id.0)
    } else {
        format!("{}R{}", id.0, id.1)
    }
}
/// PDF text string: UTF-16BE with BOM, else PDFDocEncoding (taken as Latin-1)
fn pdf_string(b: &[u8]) -> String {
    if b.len() >= 2 && b[0] == 0xFE && b[1] == 0xFF {
        let u: Vec<u16> = b[2..]
            .chunks(2)
            .filter(|p| p.len() == 2)
            .map(|p| ((p[0] as u16) << 8) | p[1] as u16)
            .collect();
        return String::from_utf16_lossy(&u);
    }
    if b.len() >= 3 && b[0] == 0xEF && b[1] == 0xBB && b[2] == 0xBF {
        return String::from_utf8_lossy(&b[3..]).into_owned();
    }
    b.iter().map(|&c| c as char).collect()
}

#[derive(Clone, Debug, Default)]
pub struct PdfInfo {
    pub pages: usize,
    pub page: usize,
    /// 1:N found in the sheet text
    pub scale: Option<f64>,
    pub triangle_edges: usize,
    pub triangle_outline: usize,
    pub ops: usize,
}

struct TriEdge {
    p: [f64; 2],
    q: [f64; 2],
    n: u32,
    lay: i32,
    w: f64,
}

struct St<'d> {
    doc: &'d Document,
    ctm: M6,
    lw: f64,
    clips: Vec<Clip>,
    stack: Vec<(M6, f64, Vec<Clip>)>,
    oc_stack: Vec<Option<i32>>,
    path: Option<Vec<[f64; 4]>>,
    path_curves: Vec<[f64; 8]>,
    path_polys: Vec<Vec<f64>>,
    poly_open: bool,
    cx: f64,
    cy: f64,
    sx: f64,
    sy: f64,
    layer_idx: HashMap<String, i32>,
    layers: Vec<ExtLayer>,
    oc_names: HashMap<String, String>,
    segs: Vec<f32>,
    seg_layer: Vec<i32>,
    seg_lw: Vec<f32>,
    curves: Vec<f64>,
    curve_l: Vec<i32>,
    poly_p: Vec<f32>,
    poly_o: Vec<usize>,
    poly_l: Vec<i32>,
    tri: HashMap<String, usize>,
    tri_list: Vec<TriEdge>,
    text: Vec<String>,
    font: Option<std::rc::Rc<Font>>,
    fonts: HashMap<ObjectId, std::rc::Rc<Font>>,
    depth: usize,
    ops: usize,
}

impl<'d> St<'d> {
    fn layer(&mut self, id: &str) -> i32 {
        if let Some(&i) = self.layer_idx.get(id) {
            return i;
        }
        let i = self.layers.len() as i32;
        self.layer_idx.insert(id.to_string(), i);
        let name = self
            .oc_names
            .get(id)
            .filter(|n| !n.is_empty())
            .cloned()
            .unwrap_or_else(|| id.to_string());
        self.layers.push(ExtLayer {
            id: Some(id.to_string()),
            name,
        });
        i
    }
    fn cur_layer(&self) -> i32 {
        for v in self.oc_stack.iter().rev() {
            if let Some(l) = v {
                return *l;
            }
        }
        0
    }
    fn ensure_path(&mut self) {
        if self.path.is_none() {
            self.path = Some(Vec::new());
            self.path_curves.clear();
            self.path_polys.clear();
            self.poly_open = false;
        }
    }
    /// optional content: the OCG id (pdf.js "12R") of a Properties entry or an /OC entry
    fn oc_id(&self, o: &Object) -> Option<String> {
        let (id, d) = match o {
            Object::Reference(r) => (Some(*r), as_dict(deref(self.doc, o))?),
            _ => (None, as_dict(o)?),
        };
        let typ = d.get(b"Type").ok().and_then(|t| t.as_name().ok());
        match typ {
            Some(b"OCG") => id.map(ref_id),
            Some(b"OCMD") => match d.get(b"OCGs").ok() {
                Some(Object::Array(a)) => a.first().and_then(|x| {
                    if let Object::Reference(r) = x {
                        Some(ref_id(*r))
                    } else {
                        None
                    }
                }),
                Some(Object::Reference(r)) => Some(ref_id(*r)),
                _ => None,
            },
            _ => None,
        }
    }
    fn paint(&mut self, op: &str) {
        let path = match self.path.take() {
            Some(p) => p,
            None => return,
        };
        let lay = self.cur_layer();
        let m = self.ctm;
        let sc = (m[0] * m[3] - m[1] * m[2]).abs().sqrt();
        let sc = if sc == 0.0 || sc.is_nan() { 1.0 } else { sc };
        let w = self.lw * sc;
        let fill_only = op == "f" || op == "F" || op == "f*";
        if fill_only
            && self.path_curves.is_empty()
            && !self.path_polys.is_empty()
            && self
                .path_polys
                .iter()
                .all(|pl| pl.len() == 6 || (pl.len() == 8 && pl[0] == pl[6] && pl[1] == pl[7]))
        {
            let polys = std::mem::take(&mut self.path_polys);
            for pl in &polys {
                let t = [
                    ap(&m, pl[0], pl[1]),
                    ap(&m, pl[2], pl[3]),
                    ap(&m, pl[4], pl[5]),
                ];
                for j in 0..3 {
                    let (p, q) = (t[j], t[(j + 1) % 3]);
                    let kp = format!(
                        "{},{}",
                        round(p[0] * 50.0) as i64,
                        round(p[1] * 50.0) as i64
                    );
                    let kq = format!(
                        "{},{}",
                        round(q[0] * 50.0) as i64,
                        round(q[1] * 50.0) as i64
                    );
                    let key = if kp < kq {
                        format!("{}|{}", kp, kq)
                    } else {
                        format!("{}|{}", kq, kp)
                    };
                    match self.tri.get(&key) {
                        Some(&ix) => self.tri_list[ix].n += 1,
                        None => {
                            self.tri.insert(key, self.tri_list.len());
                            self.tri_list.push(TriEdge { p, q, n: 1, lay, w });
                        }
                    }
                }
            }
            return;
        }
        for s in &path {
            let p = ap(&m, s[0], s[1]);
            let q = ap(&m, s[2], s[3]);
            if !self.clips.is_empty() {
                for c in clip_seg(p, q, &self.clips) {
                    self.segs.extend_from_slice(&[
                        c[0] as f32,
                        c[1] as f32,
                        c[2] as f32,
                        c[3] as f32,
                    ]);
                    self.seg_layer.push(lay);
                    self.seg_lw.push(w as f32);
                }
            } else {
                self.segs
                    .extend_from_slice(&[p[0] as f32, p[1] as f32, q[0] as f32, q[1] as f32]);
                self.seg_layer.push(lay);
                self.seg_lw.push(w as f32);
            }
        }
        for b in &self.path_curves {
            for j in (0..8).step_by(2) {
                let q = ap(&m, b[j], b[j + 1]);
                self.curves.push(q[0]);
                self.curves.push(q[1]);
            }
            self.curve_l.push(lay);
        }
        for pl in &self.path_polys {
            if pl.len() >= 10 {
                self.poly_o.push(self.poly_p.len());
                for j in (0..pl.len()).step_by(2) {
                    let q = ap(&m, pl[j], pl[j + 1]);
                    self.poly_p.push(q[0] as f32);
                    self.poly_p.push(q[1] as f32);
                }
                self.poly_l.push(lay);
            }
        }
    }
    fn font_for(&mut self, res: Option<&'d Dictionary>, name: &str) -> Option<std::rc::Rc<Font>> {
        let fonts = as_dict(dict_get(self.doc, res?, b"Font")?)?;
        let fo = fonts.get(name.as_bytes()).ok()?;
        let key = if let Object::Reference(r) = fo {
            *r
        } else {
            (0, 0)
        };
        if key.0 != 0 {
            if let Some(f) = self.fonts.get(&key) {
                return Some(f.clone());
            }
        }
        let fd = as_dict(deref(self.doc, fo))?;
        let two_byte = fd.get(b"Subtype").ok().and_then(|t| t.as_name().ok()) == Some(b"Type0");
        let mut map = HashMap::new();
        if let Some(Object::Stream(s)) = dict_get(self.doc, fd, b"ToUnicode") {
            if let Ok(data) = s
                .decompressed_content()
                .or_else(|_| Ok::<Vec<u8>, ()>(s.content.clone()))
            {
                map = parse_cmap(&data);
            }
        }
        let f = std::rc::Rc::new(Font { two_byte, map });
        if key.0 != 0 {
            self.fonts.insert(key, f.clone());
        }
        Some(f)
    }
    fn decode(&self, s: &[u8]) -> String {
        match &self.font {
            Some(f) => {
                let mut out = String::new();
                if f.two_byte {
                    for p in s.chunks(2) {
                        let c = if p.len() == 2 {
                            ((p[0] as u32) << 8) | p[1] as u32
                        } else {
                            p[0] as u32
                        };
                        match f.map.get(&c) {
                            Some(t) => out.push_str(t),
                            None => out.push(char::from_u32(c).unwrap_or('?')),
                        }
                    }
                } else {
                    for &b in s {
                        match f.map.get(&(b as u32)) {
                            Some(t) => out.push_str(t),
                            None => out.push(b as char),
                        }
                    }
                }
                out
            }
            None => s.iter().map(|&b| b as char).collect(),
        }
    }

    fn run(&mut self, content: &[u8], res: Option<&'d Dictionary>) {
        let mut lx = Lex { b: content, i: 0 };
        let mut args: Vec<Tok> = Vec::new();
        loop {
            let it = lx.next();
            let op = match it {
                Item::Eof => break,
                Item::Operand(t) => {
                    args.push(t);
                    continue;
                }
                Item::ArrEnd | Item::DictEnd => continue,
                Item::Op(o) => o,
            };
            self.ops += 1;
            let nums = |args: &[Tok], n: usize| -> Option<Vec<f64>> {
                if args.len() < n {
                    return None;
                }
                Some(
                    args[args.len() - n..]
                        .iter()
                        .map(|t| if let Tok::Num(v) = t { *v } else { f64::NAN })
                        .collect(),
                )
            };
            match op.as_str() {
                "q" => self.stack.push((self.ctm, self.lw, self.clips.clone())),
                "Q" => {
                    if let Some((c, l, k)) = self.stack.pop() {
                        self.ctm = c;
                        self.lw = l;
                        self.clips = k;
                    }
                }
                "cm" => {
                    if let Some(a) = nums(&args, 6) {
                        self.ctm = mul(&self.ctm, &[a[0], a[1], a[2], a[3], a[4], a[5]]);
                    }
                }
                "w" => {
                    if let Some(a) = nums(&args, 1) {
                        self.lw = a[0];
                    }
                }
                "BMC" => {
                    if !args.is_empty() {
                        self.oc_stack.push(None);
                    }
                }
                "BDC" => {
                    if args.len() >= 2 {
                        let tag = &args[args.len() - 2];
                        let props = &args[args.len() - 1];
                        let mut id = None;
                        if let Tok::Name(t) = tag {
                            if t == "OC" {
                                if let Tok::Name(pn) = props {
                                    if let Some(p) = res
                                        .and_then(|r| dict_get(self.doc, r, b"Properties"))
                                        .and_then(as_dict)
                                        .and_then(|pd| pd.get(pn.as_bytes()).ok())
                                    {
                                        id = self.oc_id(p);
                                    }
                                }
                            }
                        }
                        let v = id.map(|i| self.layer(&i));
                        self.oc_stack.push(v);
                    }
                }
                "EMC" => {
                    self.oc_stack.pop();
                }
                "m" => {
                    if let Some(a) = nums(&args, 2) {
                        self.ensure_path();
                        self.cx = a[0];
                        self.cy = a[1];
                        self.sx = self.cx;
                        self.sy = self.cy;
                        self.path_polys.push(vec![self.cx, self.cy]);
                        self.poly_open = true;
                    }
                }
                "l" => {
                    if let Some(a) = nums(&args, 2) {
                        self.ensure_path();
                        let (x, y) = (a[0], a[1]);
                        self.path.as_mut().unwrap().push([self.cx, self.cy, x, y]);
                        if self.poly_open {
                            if let Some(p) = self.path_polys.last_mut() {
                                p.push(x);
                                p.push(y);
                            }
                        }
                        self.cx = x;
                        self.cy = y;
                    }
                }
                "c" | "v" | "y" => {
                    let n = if op == "c" { 6 } else { 4 };
                    if let Some(a) = nums(&args, n) {
                        self.ensure_path();
                        let (cx, cy) = (self.cx, self.cy);
                        let (x1, y1, x2, y2, x3, y3) = match op.as_str() {
                            "c" => (a[0], a[1], a[2], a[3], a[4], a[5]),
                            "v" => (cx, cy, a[0], a[1], a[2], a[3]),
                            _ => (a[0], a[1], a[2], a[3], a[2], a[3]),
                        };
                        self.path_curves.push([cx, cy, x1, y1, x2, y2, x3, y3]);
                        let (mut px, mut py) = (cx, cy);
                        let path = self.path.as_mut().unwrap();
                        for t in 1..=6 {
                            let s = t as f64 / 6.0;
                            let u = 1.0 - s;
                            let x = u * u * u * cx
                                + 3.0 * u * u * s * x1
                                + 3.0 * u * s * s * x2
                                + s * s * s * x3;
                            let y = u * u * u * cy
                                + 3.0 * u * u * s * y1
                                + 3.0 * u * s * s * y2
                                + s * s * s * y3;
                            path.push([px, py, x, y]);
                            px = x;
                            py = y;
                        }
                        self.cx = x3;
                        self.cy = y3;
                    }
                }
                "h" => {
                    self.ensure_path();
                    if self.cx != self.sx || self.cy != self.sy {
                        let (a, b, c, d) = (self.cx, self.cy, self.sx, self.sy);
                        self.path.as_mut().unwrap().push([a, b, c, d]);
                    }
                    self.cx = self.sx;
                    self.cy = self.sy;
                }
                "re" => {
                    if let Some(a) = nums(&args, 4) {
                        self.ensure_path();
                        let (x, y, w, h) = (a[0], a[1], a[2], a[3]);
                        let p = self.path.as_mut().unwrap();
                        p.push([x, y, x + w, y]);
                        p.push([x + w, y, x + w, y + h]);
                        p.push([x + w, y + h, x, y + h]);
                        p.push([x, y + h, x, y]);
                        self.cx = x;
                        self.cy = y;
                    }
                }
                "S" | "s" | "f" | "F" | "f*" | "B" | "B*" | "b" | "b*" => self.paint(&op),
                "W" | "W*" => {
                    if let Some(path) = self.path.take() {
                        if path.len() >= 3 {
                            let m = self.ctm;
                            let e: Vec<[f64; 4]> = path
                                .iter()
                                .map(|s| {
                                    let p = ap(&m, s[0], s[1]);
                                    let q = ap(&m, s[2], s[3]);
                                    [p[0], p[1], q[0], q[1]]
                                })
                                .collect();
                            let (mut x0, mut y0, mut x1, mut y1) = (
                                f64::INFINITY,
                                f64::INFINITY,
                                f64::NEG_INFINITY,
                                f64::NEG_INFINITY,
                            );
                            for s in &e {
                                x0 = x0.min(s[0]).min(s[2]);
                                x1 = x1.max(s[0]).max(s[2]);
                                y0 = y0.min(s[1]).min(s[3]);
                                y1 = y1.max(s[1]).max(s[3]);
                            }
                            let rect = e.len() == 4
                                && e.iter().all(|s| {
                                    (s[0] - s[2]).abs() < 1e-6 || (s[1] - s[3]).abs() < 1e-6
                                });
                            self.clips.push(Clip {
                                e,
                                bb: [x0, y0, x1, y1],
                                rect,
                            });
                        }
                    }
                }
                "n" => self.path = None,
                "BT" => {}
                "Tf" => {
                    if args.len() >= 2 {
                        if let Tok::Name(n) = &args[args.len() - 2] {
                            let n = n.clone();
                            self.font = self.font_for(res, &n);
                        }
                    }
                }
                "Tj" | "'" => {
                    if let Some(Tok::Str(s)) = args.last() {
                        let t = self.decode(s);
                        self.text.push(t);
                    }
                }
                "\"" => {
                    if let Some(Tok::Str(s)) = args.last() {
                        let t = self.decode(s);
                        self.text.push(t);
                    }
                }
                "TJ" => {
                    if let Some(Tok::Arr(a)) = args.last() {
                        let mut t = String::new();
                        for x in a {
                            match x {
                                Tok::Str(s) => t.push_str(&self.decode(s)),
                                Tok::Num(v) if *v < -250.0 => t.push(' '),
                                _ => {}
                            }
                        }
                        self.text.push(t);
                    }
                }
                "Do" => {
                    if let Some(Tok::Name(n)) = args.last() {
                        let n = n.clone();
                        self.do_xobject(res, &n);
                    }
                }
                "BI" => {
                    // inline image: dictionary up to ID, then binary data up to EI
                    loop {
                        match lx.next() {
                            Item::Op(o) if o == "ID" => {
                                lx.skip_inline_image();
                                break;
                            }
                            Item::Eof => break,
                            _ => {}
                        }
                    }
                }
                _ => {}
            }
            args.clear();
        }
    }

    fn do_xobject(&mut self, res: Option<&'d Dictionary>, name: &str) {
        if self.depth > 12 {
            return;
        }
        let doc = self.doc;
        let xo = match res
            .and_then(|r| dict_get(doc, r, b"XObject"))
            .and_then(as_dict)
            .and_then(|x| x.get(name.as_bytes()).ok())
        {
            Some(o) => o,
            None => return,
        };
        let s = match deref(doc, xo) {
            Object::Stream(s) => s,
            _ => return,
        };
        if s.dict.get(b"Subtype").ok().and_then(|t| t.as_name().ok()) != Some(b"Form") {
            return;
        }
        let data = match s.decompressed_content() {
            Ok(d) => d,
            Err(_) => s.content.clone(),
        };
        // pdf.js wraps a form with /OC in beginMarkedContentProps("OC")
        let oc = s.dict.get(b"OC").ok().map(|o| self.oc_id(o));
        if let Some(id) = &oc {
            let v = id.as_ref().map(|i| self.layer(i));
            self.oc_stack.push(v);
        }
        self.stack.push((self.ctm, self.lw, self.clips.clone()));
        if let Some(Object::Array(a)) = s.dict.get(b"Matrix").ok().map(|o| deref(doc, o)) {
            let v: Vec<f64> = a.iter().filter_map(|x| num(deref(doc, x))).collect();
            if v.len() == 6 {
                self.ctm = mul(&self.ctm, &[v[0], v[1], v[2], v[3], v[4], v[5]]);
            }
        }
        let fres = s
            .dict
            .get(b"Resources")
            .ok()
            .map(|o| deref(doc, o))
            .and_then(as_dict)
            .or(res);
        self.depth += 1;
        self.run(&data, fres);
        self.depth -= 1;
        if let Some((c, l, k)) = self.stack.pop() {
            self.ctm = c;
            self.lw = l;
            self.clips = k;
        }
        if oc.is_some() {
            self.oc_stack.pop();
        }
    }
}

pub fn load(buf: &[u8]) -> Result<Document, String> {
    Document::load_mem(buf).map_err(|e| format!("Could not read this PDF ({}).", e))
}

pub fn page_count(doc: &Document) -> usize {
    doc.get_pages().len()
}

/// Read one page (1-based) of a vector PDF into the flattened drawing, in PDF points.
pub fn read_page(doc: &Document, page: usize) -> Result<(Ext, PdfInfo), String> {
    let pages = doc.get_pages();
    let page_id = *pages
        .get(&(page as u32))
        .ok_or_else(|| format!("This PDF has no page {}.", page))?;
    // optional-content group names (pdf.js getOptionalContentConfig().getGroups())
    let mut oc_names = HashMap::new();
    if let Ok(cat) = doc.catalog() {
        if let Some(ocp) = dict_get(doc, cat, b"OCProperties").and_then(as_dict) {
            if let Some(Object::Array(a)) = dict_get(doc, ocp, b"OCGs") {
                for g in a {
                    if let Object::Reference(r) = g {
                        if let Some(d) = as_dict(deref(doc, g)) {
                            let name = match dict_get(doc, d, b"Name") {
                                Some(Object::String(s, _)) => pdf_string(s),
                                _ => String::new(),
                            };
                            oc_names.insert(ref_id(*r), name);
                        }
                    }
                }
            }
        }
    }
    let (rd, rids) = doc.get_page_resources(page_id).map_err(|e| e.to_string())?;
    let res: Option<&Dictionary> =
        rd.or_else(|| rids.first().and_then(|id| doc.get_dictionary(*id).ok()));
    let mut content = Vec::new();
    for cid in doc.get_page_contents(page_id) {
        if let Ok(Object::Stream(s)) = doc.get_object(cid) {
            match s.decompressed_content() {
                Ok(d) => content.extend_from_slice(&d),
                Err(_) => content.extend_from_slice(&s.content),
            }
            content.push(b'\n');
        }
    }
    let mut st = St {
        doc,
        ctm: [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        lw: 1.0,
        clips: Vec::new(),
        stack: Vec::new(),
        oc_stack: Vec::new(),
        path: None,
        path_curves: Vec::new(),
        path_polys: Vec::new(),
        poly_open: false,
        cx: 0.0,
        cy: 0.0,
        sx: 0.0,
        sy: 0.0,
        layer_idx: HashMap::new(),
        layers: vec![ExtLayer {
            id: None,
            name: "(no layer)".into(),
        }],
        oc_names,
        segs: Vec::new(),
        seg_layer: Vec::new(),
        seg_lw: Vec::new(),
        curves: Vec::new(),
        curve_l: Vec::new(),
        poly_p: Vec::new(),
        poly_o: Vec::new(),
        poly_l: Vec::new(),
        tri: HashMap::new(),
        tri_list: Vec::new(),
        text: Vec::new(),
        font: None,
        fonts: HashMap::new(),
        depth: 0,
        ops: 0,
    };
    st.run(&content, res);
    let mut tri_out = 0;
    for e in &st.tri_list {
        if e.n == 1 {
            st.segs.extend_from_slice(&[
                e.p[0] as f32,
                e.p[1] as f32,
                e.q[0] as f32,
                e.q[1] as f32,
            ]);
            st.seg_layer.push(e.lay);
            st.seg_lw.push(e.w as f32);
            tri_out += 1;
        }
    }
    let scale = scale_from_text(&st.text.join(" "));
    let mut poly_o = st.poly_o;
    poly_o.push(st.poly_p.len());
    let n_curves = st.curve_l.len();
    let info = PdfInfo {
        pages: pages.len(),
        page,
        scale,
        triangle_edges: st.tri_list.len(),
        triangle_outline: tri_out,
        ops: st.ops,
    };
    let ext = Ext {
        segs: st.segs,
        seg_layer: st.seg_layer,
        seg_lw: st.seg_lw,
        curve_p: st.curves,
        curve_l: st.curve_l,
        curve_s: vec![-1; n_curves],
        poly_p: st.poly_p,
        poly_s: vec![-1; poly_o.len() - 1],
        poly_o,
        poly_l: st.poly_l,
        layers: st.layers,
        origin: [0.0, 0.0],
        unit_m: None,
        insunits: None,
        hidden_layers: 0,
        ent_start: Vec::new(),
        ent_type: Vec::new(),
        ent_layer: Vec::new(),
        ent_block: Vec::new(),
        block_names: Vec::new(),
        truncated_at: None,
    };
    Ok((ext, info))
}

/// The drawing scale written on the sheet: "1:N" with N a standard scale, "SCALE 1:N" counted four times.
pub fn scale_from_text(txt: &str) -> Option<f64> {
    let re = regex::Regex::new(r"1\s*:\s*([0-9]{2,4})(?-u:\b)").unwrap();
    let std_ = [20, 25, 50, 75, 100, 125, 150, 200, 250, 300, 400, 500, 1000];
    let mut cnt: HashMap<i64, i64> = HashMap::new();
    let scale_re = regex::Regex::new(r"(?i)scale").unwrap();
    for c in re.captures_iter(txt) {
        let v: i64 = c[1].parse().unwrap_or(0);
        if std_.contains(&v) {
            let start = c.get(0).unwrap().start();
            let before: String = txt[..start]
                .chars()
                .rev()
                .take(20)
                .collect::<Vec<_>>()
                .into_iter()
                .rev()
                .collect();
            *cnt.entry(v).or_insert(0) += 1 + if scale_re.is_match(&before) { 3 } else { 0 };
        }
    }
    let mut best: Option<(i64, i64)> = None;
    for &v in &std_ {
        if let Some(&c) = cnt.get(&v) {
            if best.map_or(true, |b| c > b.1) {
                best = Some((v, c));
            }
        }
    }
    best.map(|b| b.0 as f64)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn scale_text() {
        assert_eq!(
            scale_from_text("GROUND FLOOR LAYOUT  SCALE 1:150  Collins  July 1:100 @ A1"),
            Some(150.0)
        );
        assert_eq!(scale_from_text("1 : 200 and 1:200 and 1:100"), Some(200.0));
        assert_eq!(scale_from_text("1:37 nothing standard"), None);
    }
    #[test]
    fn clip_keeps_inside_part() {
        let sq = Clip {
            e: vec![
                [0.0, 0.0, 10.0, 0.0],
                [10.0, 0.0, 10.0, 10.0],
                [10.0, 10.0, 0.0, 10.0],
                [0.0, 10.0, 0.0, 0.0],
            ],
            bb: [0.0, 0.0, 10.0, 10.0],
            rect: true,
        };
        let p = clip_seg([-5.0, 5.0], [5.0, 5.0], &[sq]);
        assert_eq!(p, vec![[0.0, 5.0, 5.0, 5.0]]);
    }
}
