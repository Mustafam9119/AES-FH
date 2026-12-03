//! AES DWG reader (port of dwgreader.js). Written from the publicly available Open Design Alliance
//! "Open Design Specification for .dwg files" (v5.4.1); no third-party DWG library code is used.
//! Scope: AutoCAD 2013–2018+ files (AC1027, AC1032), the 2D geometry needed for plan analysis.

use crate::jsmath::{cos, sin, PI};
use crate::model::{Block, Ent, Geom, Model, OrdMap, ReadInfo, RotUnit};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

const MAX_HANDLES: usize = 16_000_000;
const MAX_SECTION: f64 = 4_000_000_000.0;
const MAX_PAGE: u64 = 1 << 28;

fn damaged(what: &str) -> String {
    format!("This DWG looks damaged ({}).", what)
}

#[inline]
fn byte(b: &[u8], i: i64) -> u8 {
    if i < 0 || i as usize >= b.len() {
        0
    } else {
        b[i as usize]
    }
}
#[inline]
fn u32le(b: &[u8], o: usize) -> u32 {
    let g = |i: usize| *b.get(i).unwrap_or(&0) as u32;
    g(o) | (g(o + 1) << 8) | (g(o + 2) << 16) | (g(o + 3) << 24)
}
#[inline]
fn u64le(b: &[u8], o: usize) -> u64 {
    u32le(b, o) as u64 + (u32le(b, o + 4) as u64) * 4294967296
}

// ---------- spec 4.1: the 0x6C-byte encrypted R2004 file header ----------
struct FileHeader {
    page_map_addr: u64,
    section_map_id: u32,
}
fn decrypt_header(buf: &[u8]) -> Result<FileHeader, String> {
    if buf.len() < 0x200 {
        return Err(damaged(&format!(
            "the file is only {} bytes long",
            buf.len()
        )));
    }
    let mut out = [0u8; 0x6c];
    let mut seed: u32 = 1;
    for (i, o) in out.iter_mut().enumerate() {
        seed = seed.wrapping_mul(0x343fd).wrapping_add(0x269ec3);
        *o = buf[0x80 + i] ^ ((seed >> 16) & 0xff) as u8;
    }
    if &out[0..11] != b"AcFssFcAJMB" {
        return Err("Not a valid R2004+ DWG file header".into());
    }
    let h = FileHeader {
        page_map_addr: u64le(&out, 0x54) + 0x100,
        section_map_id: u32le(&out, 0x5c),
    };
    if h.page_map_addr + 20 >= buf.len() as u64 {
        return Err(damaged("the page map lies beyond the end of the file"));
    }
    Ok(h)
}

// ---------- spec 4.7: R2004 compression (LZ77 variant) ----------
pub fn decompress(
    src: &[u8],
    start: usize,
    src_len: usize,
    dst_size: u64,
) -> Result<Vec<u8>, String> {
    if dst_size > MAX_PAGE {
        return Err(damaged(&format!("a data page claims {} bytes", dst_size)));
    }
    if start + src_len > src.len() {
        return Err(damaged("a compressed page runs past the end of the file"));
    }
    let dst_size = dst_size as usize;
    let mut dst = vec![0u8; dst_size];
    let mut si = start;
    let mut di = 0usize;
    let end = start + src_len;
    let bad = || damaged("compressed data runs past the end of the file");
    macro_rules! next {
        () => {{
            if si >= src.len() {
                return Err(bad());
            }
            let v = src[si] as u32;
            si += 1;
            v
        }};
    }
    macro_rules! lit_len {
        ($op:expr) => {{
            let mut n = $op & 0x0f;
            if n == 0 {
                n = 0x0f;
                let mut b;
                loop {
                    b = next!();
                    if b != 0 {
                        break;
                    }
                    n += 0xff;
                }
                n += b;
            }
            n + 3
        }};
    }
    macro_rules! long_count {
        () => {{
            let mut n = 0u32;
            let mut b;
            loop {
                b = next!();
                if b != 0 {
                    break;
                }
                n += 0xff;
            }
            n + b
        }};
    }
    macro_rules! copy_lit {
        ($n:expr) => {{
            let n = $n;
            let mut i = 0;
            while i < n && di < dst_size {
                if si >= src.len() {
                    return Err(bad());
                }
                dst[di] = src[si];
                di += 1;
                si += 1;
                i += 1;
            }
        }};
    }
    let mut op = next!();
    if op & 0xf0 == 0 {
        copy_lit!(lit_len!(op));
        op = next!();
    }
    while si <= end && di < dst_size {
        if op == 0x11 {
            break;
        }
        let (count, offset, lit);
        if op >= 0x40 {
            count = (op >> 4) - 1;
            let op2 = next!();
            offset = ((op2 << 2) | ((op & 0x0c) >> 2)) + 1;
            lit = op & 3;
        } else if op >= 0x21 {
            count = op - 0x1e;
            let a = next!();
            let b = next!();
            offset = ((a >> 2) | (b << 6)) + 1;
            lit = a & 3;
        } else if op == 0x20 {
            count = long_count!() + 0x21;
            let a = next!();
            let b = next!();
            offset = ((a >> 2) | (b << 6)) + 1;
            lit = a & 3;
        } else if op >= 0x10 {
            let c = op & 7;
            count = if c == 0 { long_count!() + 9 } else { c + 2 };
            let a = next!();
            let b = next!();
            offset = ((op & 8) << 11) + ((a >> 2) | (b << 6)) + 0x4000;
            lit = a & 3;
        } else {
            return Err(damaged(&format!(
                "compressed data has a bad opcode 0x{:x} at byte {}",
                op, si
            )));
        }
        let mut i = 0;
        while i < count && di < dst_size {
            dst[di] = if di >= offset as usize {
                dst[di - offset as usize]
            } else {
                0
            };
            di += 1;
            i += 1;
        }
        if lit == 0 {
            op = next!();
            if op & 0xf0 == 0 {
                copy_lit!(lit_len!(op));
                op = next!();
            }
        } else {
            copy_lit!(lit);
            op = next!();
        }
    }
    Ok(dst)
}

// ---------- spec 4.3–4.6: page map, section map, data pages ----------
fn read_system_page(buf: &[u8], addr: u64, typ: u32) -> Result<Vec<u8>, String> {
    if addr + 20 > buf.len() as u64 {
        return Err(damaged("a system page lies beyond the end of the file"));
    }
    let a = addr as usize;
    if u32le(buf, a) != typ {
        return Err(damaged(&format!("system page type mismatch at {}", addr)));
    }
    let dsize = u32le(buf, a + 4) as u64;
    let csize = u32le(buf, a + 8) as u64;
    let comp = u32le(buf, a + 12);
    if dsize > MAX_PAGE || addr + 20 + (if comp == 2 { csize } else { dsize }) > buf.len() as u64 {
        return Err(damaged(&format!("a system page claims {} bytes", dsize)));
    }
    if comp == 2 {
        decompress(buf, a + 20, csize as usize, dsize)
    } else {
        Ok(buf[a + 20..a + 20 + dsize as usize].to_vec())
    }
}

struct PageRef {
    id: u32,
}
struct Section {
    size: u64,
    max_size: u64,
    compressed: u32,
    pages: Vec<(PageRef, u64)>,
}
struct Container<'a> {
    ver: String,
    release: u32,
    pages: HashMap<i32, u64>,
    sections: HashMap<String, Section>,
    buf: &'a [u8],
}

fn read_container(buf: &[u8]) -> Result<Container<'_>, String> {
    let ver: String = buf.iter().take(6).map(|&c| c as char).collect();
    let is_ac =
        ver.len() == 6 && ver.starts_with("AC10") && ver[4..].chars().all(|c| c.is_ascii_digit());
    if !is_ac {
        return Err("This does not look like a DWG file (it should start with AC10xx).".into());
    }
    let release = match ver.as_str() {
        "AC1027" => 2013,
        "AC1032" => 2018,
        _ => {
            let known = match ver.as_str() {
                "AC1012" => " (R13)",
                "AC1014" => " (R14)",
                "AC1015" => " (AutoCAD 2000)",
                "AC1018" => " (AutoCAD 2004)",
                "AC1021" => " (AutoCAD 2007)",
                "AC1024" => " (AutoCAD 2010)",
                _ => "",
            };
            return Err(format!(
                "DWG version {}{} is not supported yet — save as AutoCAD 2013 or 2018 DWG, or as DXF.",
                ver, known
            ));
        }
    };
    let h = decrypt_header(buf)?;
    let pm = read_system_page(buf, h.page_map_addr, 0x41630e3b)?;
    let mut pages = HashMap::new();
    let mut addr: u64 = 0x100;
    let mut o = 0usize;
    while o + 8 <= pm.len() {
        let num = u32le(&pm, o) as i32;
        let size = u32le(&pm, o + 4) as u64;
        o += 8;
        if num < 0 {
            o += 16;
        } else {
            pages.insert(num, addr);
        }
        addr += size;
    }
    let sm_addr = *pages
        .get(&(h.section_map_id as i32))
        .ok_or_else(|| damaged("the section map page is missing"))?;
    let sm = read_system_page(buf, sm_addr, 0x4163003b)?;
    let n_desc = u32le(&sm, 0) as usize;
    if sm.len() < 20 || n_desc > 1000 || n_desc * 96 > sm.len() {
        return Err(damaged(&format!(
            "the section map lists {} sections",
            n_desc
        )));
    }
    let mut sections = HashMap::new();
    let mut o = 20usize;
    for _ in 0..n_desc {
        let size = u64le(&sm, o);
        let page_count = u32le(&sm, o + 8) as usize;
        let max_size = u32le(&sm, o + 12) as u64;
        let compressed = u32le(&sm, o + 20);
        if size as f64 > MAX_SECTION || max_size > MAX_PAGE || o + 96 + page_count * 16 > sm.len() {
            return Err(damaged(&format!(
                "a section claims {} bytes in {} pages",
                size, page_count
            )));
        }
        let mut name = String::new();
        for i in 0..64 {
            let c = sm[o + 32 + i];
            if c == 0 {
                break;
            }
            name.push(c as char);
        }
        o += 96;
        let mut pl = Vec::new();
        for _ in 0..page_count {
            pl.push((PageRef { id: u32le(&sm, o) }, u64le(&sm, o + 8)));
            o += 16;
        }
        if !name.is_empty() {
            sections.insert(
                name,
                Section {
                    size,
                    max_size,
                    compressed,
                    pages: pl,
                },
            );
        }
    }
    Ok(Container {
        ver,
        release,
        pages,
        sections,
        buf,
    })
}

fn read_section(c: &Container, name: &str) -> Result<Option<Vec<u8>>, String> {
    let s = match c.sections.get(name) {
        Some(s) => s,
        None => return Ok(None),
    };
    let buf = c.buf;
    let mut want = s.size;
    for (_, start) in &s.pages {
        want = want.max(start + s.max_size);
    }
    if want as f64 > MAX_SECTION {
        return Err(damaged(&format!("section {} claims {} bytes", name, want)));
    }
    let mut out = vec![0u8; want as usize];
    for (p, _) in &s.pages {
        let a = match c.pages.get(&(p.id as i32)) {
            Some(&a) => a,
            None => continue,
        };
        if a + 32 > buf.len() as u64 {
            return Err(damaged(&format!(
                "a data page of {} lies beyond the end of the file",
                name
            )));
        }
        let a = a as usize;
        // 32-byte data page header, XOR-masked with 0x4164536b ^ file offset
        let mask = 0x4164536bu32 ^ (a as u32);
        let mut h = [0u8; 32];
        for i in (0..32).step_by(4) {
            let v = u32le(buf, a + i) ^ mask;
            h[i..i + 4].copy_from_slice(&v.to_le_bytes());
        }
        let csize = u32le(&h, 8) as usize;
        let start = u32le(&h, 16) as usize;
        if start > out.len() || a + 32 + csize > buf.len() {
            return Err(damaged(&format!("a data page of {} is out of range", name)));
        }
        let data: Vec<u8>;
        let d: &[u8] = if s.compressed == 2 {
            data = decompress(buf, a + 32, csize, s.max_size)?;
            &data
        } else {
            &buf[a + 32..a + 32 + csize]
        };
        let n = d.len().min(out.len() - start);
        out[start..start + n].copy_from_slice(&d[..n]);
    }
    out.truncate(s.size as usize);
    Ok(Some(out))
}

// ---------- spec 2: bit codes ----------
#[derive(Clone)]
pub struct Bits<'a> {
    pub b: &'a [u8],
    pub p: i64,
    pub end: i64,
}
impl<'a> Bits<'a> {
    pub fn new(b: &'a [u8], bit: i64, end: i64) -> Self {
        Bits { b, p: bit, end }
    }
    #[inline]
    pub fn bit(&mut self) -> u32 {
        let p = self.p;
        self.p = p + 1;
        let i = p.div_euclid(8);
        let s = p.rem_euclid(8);
        ((byte(self.b, i) >> (7 - s)) & 1) as u32
    }
    #[inline]
    pub fn bb(&mut self) -> u32 {
        let a = self.bit();
        (a << 1) | self.bit()
    }
    #[inline]
    pub fn rc(&mut self) -> u32 {
        let p = self.p;
        let i = p.div_euclid(8);
        let s = p.rem_euclid(8) as u32;
        self.p = p + 8;
        if s == 0 {
            byte(self.b, i) as u32
        } else {
            (((byte(self.b, i) as u32) << s) | ((byte(self.b, i + 1) as u32) >> (8 - s))) & 255
        }
    }
    pub fn rs(&mut self) -> u32 {
        let a = self.rc();
        let b = self.rc();
        a | (b << 8)
    }
    pub fn rl(&mut self) -> u32 {
        let a = self.rs();
        let b = self.rs();
        a | (b << 16)
    }
    pub fn rls(&mut self) -> i32 {
        self.rl() as i32
    }
    pub fn rd(&mut self) -> f64 {
        let mut by = [0u8; 8];
        for x in by.iter_mut() {
            *x = self.rc() as u8;
        }
        f64::from_le_bytes(by)
    }
    pub fn bs(&mut self) -> u32 {
        match self.bb() {
            0 => self.rs(),
            1 => self.rc(),
            2 => 0,
            _ => 256,
        }
    }
    pub fn bss(&mut self) -> i32 {
        let v = self.bs() as i32;
        if v > 32767 {
            v - 65536
        } else {
            v
        }
    }
    pub fn bl(&mut self) -> i64 {
        match self.bb() {
            0 => self.rls() as i64,
            1 => self.rc() as i64,
            _ => 0,
        }
    }
    pub fn bll(&mut self) -> f64 {
        let n = (self.bit() << 2) | self.bb();
        let mut v = 0.0;
        let mut m = 1.0;
        for _ in 0..n {
            v += self.rc() as f64 * m;
            m *= 256.0;
        }
        v
    }
    pub fn bd(&mut self) -> f64 {
        match self.bb() {
            0 => self.rd(),
            1 => 1.0,
            _ => 0.0,
        }
    }
    pub fn dd(&mut self, def: f64) -> f64 {
        let c = self.bb();
        if c == 0 {
            return def;
        }
        if c == 3 {
            return self.rd();
        }
        let mut by = def.to_le_bytes();
        if c == 1 {
            for x in by.iter_mut().take(4) {
                *x = self.rc() as u8;
            }
        } else {
            by[4] = self.rc() as u8;
            by[5] = self.rc() as u8;
            for x in by.iter_mut().take(4) {
                *x = self.rc() as u8;
            }
        }
        f64::from_le_bytes(by)
    }
    pub fn bt(&mut self) -> f64 {
        if self.bit() != 0 {
            0.0
        } else {
            self.bd()
        }
    }
    pub fn be(&mut self) -> [f64; 3] {
        if self.bit() != 0 {
            return [0.0, 0.0, 1.0];
        }
        [self.bd(), self.bd(), self.bd()]
    }
    pub fn p3(&mut self) -> [f64; 3] {
        [self.bd(), self.bd(), self.bd()]
    }
    pub fn p2r(&mut self) -> [f64; 2] {
        [self.rd(), self.rd()]
    }
    /// handle reference: code (4 bits), counter (4 bits), value bytes big-endian
    pub fn h(&mut self, r: i64) -> i64 {
        let cc = self.rc();
        let code = cc >> 4;
        let n = cc & 15;
        let mut v: i64 = 0;
        for _ in 0..n {
            v = v.wrapping_mul(256).wrapping_add(self.rc() as i64);
        }
        match code {
            6 => r.wrapping_add(1),
            8 => r.wrapping_sub(1),
            0xa => r.wrapping_add(v),
            0xc => r.wrapping_sub(v),
            _ => v,
        }
    }
    pub fn tu(&mut self) -> String {
        let n = self.bs();
        let mut u = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let c = self.rs();
            if c != 0 {
                u.push(c as u16);
            }
        }
        String::from_utf16_lossy(&u)
    }
}

// modular char / short at byte level
pub fn mcu(b: &[u8], o: i64) -> (f64, i64) {
    let mut v = 0.0;
    let mut sh = 0i32;
    let mut i = o;
    loop {
        let c = byte(b, i);
        i += 1;
        v += (c & 0x7f) as f64 * 2f64.powi(sh);
        sh += 7;
        if c & 0x80 == 0 {
            break;
        }
    }
    (v, i - o)
}
pub fn mcs(b: &[u8], o: i64) -> (f64, i64) {
    let mut v = 0.0;
    let mut sh = 0i32;
    let mut i = o;
    let neg;
    loop {
        let c = byte(b, i);
        i += 1;
        if c & 0x80 != 0 {
            v += (c & 0x7f) as f64 * 2f64.powi(sh);
            sh += 7;
        } else {
            neg = c & 0x40 != 0;
            v += (c & 0x3f) as f64 * 2f64.powi(sh);
            break;
        }
    }
    (if neg { -v } else { v }, i - o)
}
pub fn ms(b: &[u8], o: i64) -> (f64, i64) {
    let mut v = 0.0;
    let mut sh = 0i32;
    let mut i = o;
    loop {
        let w = byte(b, i) as u32 | ((byte(b, i + 1) as u32) << 8);
        i += 2;
        v += (w & 0x7fff) as f64 * 2f64.powi(sh);
        sh += 15;
        if w & 0x8000 == 0 {
            break;
        }
    }
    (v, i - o)
}

// ---------- spec 23: AcDb:Handles (object map) ----------
pub fn read_handles(h: &[u8]) -> Result<OrdMap<i64, i64>, String> {
    let mut map = OrdMap::new();
    let mut o = 0usize;
    while o + 2 <= h.len() {
        let size = ((h[o] as usize) << 8) | h[o + 1] as usize;
        if size <= 2 {
            break;
        }
        let end = o + size;
        o += 2;
        let mut hd = 0f64;
        let mut loc = 0f64;
        while o < end {
            let (dh, n1) = mcu(h, o as i64);
            o += n1 as usize;
            let (dl, n2) = mcs(h, o as i64);
            o += n2 as usize;
            hd += dh;
            loc += dl;
            map.set(hd as i64, loc as i64);
            if map.len() > MAX_HANDLES {
                return Err("This DWG has more than 16 million objects, which is beyond what can be held. Export only the levels you need.".into());
            }
        }
        o = end + 2; // CRC
    }
    Ok(map)
}

// ---------- spec 20: object framing ----------
struct Frame<'a> {
    r: Bits<'a>,
    typ: u32,
    base: i64,
    total: i64,
    main_end: i64,
}
fn frame(objs: &[u8], loc: i64, rel: u32) -> Frame<'_> {
    let (size, n1) = ms(objs, loc);
    let mut o = loc + n1;
    let mut hbits = 0i64;
    if rel >= 2010 {
        let (hb, n2) = mcu(objs, o);
        hbits = hb as i64;
        o += n2;
    }
    let base = o * 8;
    let total = (size as i64) * 8;
    let mut r = Bits::new(objs, base, base + total);
    let typ = if rel >= 2010 {
        match r.bb() {
            0 => r.rc(),
            1 => r.rc() + 0x1f0,
            _ => r.rs(),
        }
    } else {
        r.bs()
    };
    let main_end = if rel >= 2010 {
        base + total - hbits
    } else {
        base + r.rl() as i64
    };
    Frame {
        r,
        typ,
        base,
        total,
        main_end,
    }
}

const T_INSERT: u32 = 7;
const T_MINSERT: u32 = 8;
const T_VERTEX_2D: u32 = 10;
const T_VERTEX_3D: u32 = 11;
const T_POLYLINE_2D: u32 = 15;
const T_POLYLINE_3D: u32 = 16;
const T_ARC: u32 = 17;
const T_CIRCLE: u32 = 18;
const T_LINE: u32 = 19;
const T_SOLID: u32 = 31;
const T_ELLIPSE: u32 = 35;
const T_SPLINE: u32 = 36;
const T_BLOCK_HEADER: u32 = 49;
const T_LAYER: u32 = 51;
const T_LWPOLYLINE: u32 = 77;

struct Obj<'a> {
    rel: u32,
    r: Bits<'a>,
    handle: i64,
    eed: Vec<(i64, u32)>,
    s: Option<Bits<'a>>,
    hs: Bits<'a>,
    entmode: u32,
    nreact: i64,
    xdic_missing: u32,
}
impl<'a> Obj<'a> {
    fn new(f: Frame<'a>, rel: u32, objs: &'a [u8]) -> Self {
        let mut r = f.r;
        let handle = r.h(0);
        let mut eed = Vec::new();
        loop {
            let n = r.bs();
            if n == 0 {
                break;
            }
            r.h(0);
            eed.push((r.p, n));
            r.p += n as i64 * 8;
        }
        let mut s = None;
        if rel >= 2010 {
            let mut p = f.main_end - 1;
            let mut t = Bits::new(objs, p, f.main_end);
            if t.bit() != 0 {
                p -= 16;
                t.p = p;
                let mut n = t.rs() as i64;
                if n & 0x8000 != 0 {
                    p -= 16;
                    t.p = p;
                    let hi = t.rs() as i64;
                    n = (n & 0x7fff) | (hi << 15);
                }
                s = Some(Bits::new(objs, p - n, p));
            }
        }
        let hs = Bits::new(objs, f.main_end, f.base + f.total);
        Obj {
            rel,
            r,
            handle,
            eed,
            s,
            hs,
            entmode: 0,
            nreact: 0,
            xdic_missing: 0,
        }
    }
    /// code-5 (entity handle) items in the extended data, e.g. AcDbBlockRepBTag -> dynamic block definition
    fn eed_handles(&self) -> Vec<i64> {
        let mut out = Vec::new();
        for &(p, n) in &self.eed {
            let end = p + n as i64 * 8;
            let mut t = Bits::new(self.r.b, p, end);
            while t.p + 8 <= end {
                let c = t.rc();
                if c == 0 {
                    let k = t.rs() as i64;
                    t.p += k * 16;
                } else if c == 2 {
                    t.p += 8;
                } else if c == 3 || c == 5 {
                    let mut v: i64 = 0;
                    for _ in 0..8 {
                        v = v.wrapping_mul(256).wrapping_add(t.rc() as i64);
                    }
                    if c == 5 {
                        out.push(v);
                    }
                } else if c == 4 {
                    let k = t.rc() as i64;
                    t.p += k * 8;
                } else if (10..=13).contains(&c) {
                    t.p += 192;
                } else if (40..=42).contains(&c) {
                    t.p += 64;
                } else if c == 70 {
                    t.p += 16;
                } else if c == 71 {
                    t.p += 32;
                } else {
                    break;
                }
            }
        }
        out
    }
    fn text(&mut self) -> String {
        if self.rel >= 2010 {
            return match self.s.as_mut() {
                Some(s) => s.tu(),
                None => String::new(),
            };
        }
        let n = self.r.bs();
        let mut s = String::new();
        for _ in 0..n {
            let c = self.r.rc();
            if c != 0 {
                s.push(char::from_u32(c).unwrap_or('?'));
            }
        }
        s
    }
    fn hnd(&mut self) -> i64 {
        let h = self.handle;
        self.hs.h(h)
    }
    fn h_left(&self) -> f64 {
        (self.hs.end - self.hs.p) as f64 / 8.0
    }
    fn entity_common(&mut self) {
        let rel = self.rel;
        let r = &mut self.r;
        if r.bit() != 0 {
            let n = if rel >= 2010 { r.bll() } else { r.rl() as f64 };
            r.p += (n * 8.0) as i64;
        }
        self.entmode = r.bb();
        self.nreact = r.bl();
        self.xdic_missing = r.bit();
        if rel >= 2013 {
            r.bit();
        }
        let raw = r.bs();
        let fl = raw >> 8;
        if fl & 0x80 != 0 {
            r.bl();
        }
        if fl & 0x20 != 0 {
            r.bl();
        }
        r.bd();
        r.bb();
        r.bb();
        r.bb();
        r.rc();
        if rel >= 2010 {
            r.bit();
            r.bit();
            r.bit();
        }
        r.bs();
        r.rc();
    }
    fn object_common(&mut self) {
        self.nreact = self.r.bl();
        self.xdic_missing = self.r.bit();
        if self.rel >= 2013 {
            self.r.bit();
        }
    }
    fn common_handles(&mut self, is_ent: bool) -> Result<(), String> {
        if !is_ent || self.entmode == 0 {
            self.hnd();
        }
        if !(self.nreact >= 0 && self.nreact <= 4096 && (self.nreact as f64) <= self.h_left()) {
            return Err("bad reactor count".into());
        }
        for _ in 0..self.nreact {
            self.hnd();
        }
        if self.xdic_missing == 0 {
            self.hnd();
        }
        Ok(())
    }
}

// ---------- spec 9: header variables (AutoCAD 2013+): only INSUNITS is needed ----------
fn read_header_insunits(data: &[u8]) -> Option<i64> {
    if data.len() < 28 {
        return None;
    }
    let bitsize = u32le(data, 24) as i64;
    let o = 28i64;
    let mut r = Bits::new(data, o * 8, o * 8 + bitsize);
    let cmc = |r: &mut Bits| {
        r.bs();
        r.bl();
        r.rc();
    };
    r.bll();
    for _ in 0..4 {
        r.bd();
    }
    r.bl();
    r.bl();
    for _ in 0..21 {
        r.bit();
    }
    for _ in 0..8 {
        r.bs();
    }
    r.bl();
    r.bl();
    r.bl();
    for _ in 0..5 {
        r.bs();
    }
    for _ in 0..14 {
        r.bs();
    }
    for _ in 0..21 {
        r.bd();
    }
    for _ in 0..11 {
        r.bl();
    }
    cmc(&mut r);
    r.h(0);
    r.bd(); // PSVPSCALE
    let space = |r: &mut Bits| {
        r.p3();
        r.p3();
        r.p3();
        r.p2r();
        r.p2r();
        r.bd();
        r.p3();
        r.p3();
        r.p3();
        r.bs();
        for _ in 0..6 {
            r.p3();
        }
    };
    space(&mut r);
    space(&mut r);
    for _ in 0..11 {
        r.bd();
    }
    r.bs();
    cmc(&mut r);
    for _ in 0..6 {
        r.bit();
    }
    for _ in 0..4 {
        r.bs();
    }
    r.bd();
    for _ in 0..8 {
        r.bd();
    }
    r.bit();
    r.bs();
    for _ in 0..4 {
        r.bit();
    }
    cmc(&mut r);
    cmc(&mut r);
    cmc(&mut r);
    for _ in 0..11 {
        r.bs();
    }
    r.bit();
    r.bit();
    for _ in 0..4 {
        r.bs();
    }
    r.bit();
    r.bs();
    r.bit();
    r.bit();
    r.bd();
    r.bd();
    r.bs();
    r.bs();
    r.bs();
    r.bs();
    r.bl(); // FLAGS
    Some(r.bs() as i64)
}

struct BlockRec {
    name: String,
    anon: bool,
    rep: Vec<i64>,
    base: [f64; 2],
    units: Option<u32>,
    xref: bool,
    ent_h: Vec<i64>,
}

#[derive(Clone)]
struct RawEnt {
    ent: Ent,
    block_h: Option<i64>,
    cols: u32,
    rows: u32,
    cs: f64,
    rs: f64,
}

struct Reader<'a> {
    objs: &'a [u8],
    rel: u32,
    typ: OrdMap<i64, u32>,
    frames: HashMap<i64, i64>,
    layer_name: HashMap<i64, Arc<str>>,
    blocks_by_handle: OrdMap<i64, BlockRec>,
    cache: HashMap<i64, Option<RawEnt>>,
    errors: usize,
    entities: usize,
    skipped: usize,
    mirrored: usize,
    layer0: Arc<str>,
}

impl<'a> Reader<'a> {
    fn open(&self, h: i64) -> Option<Obj<'a>> {
        let loc = *self.frames.get(&h)?;
        let f = frame(self.objs, loc, self.rel);
        Some(Obj::new(f, self.rel, self.objs))
    }
    fn entity(&mut self, h: i64) -> Option<RawEnt> {
        if let Some(c) = self.cache.get(&h) {
            return c.clone();
        }
        let t = self.typ.get(&h).copied();
        let mut out = None;
        match t {
            Some(t)
                if matches!(
                    t,
                    T_LINE
                        | T_ARC
                        | T_CIRCLE
                        | T_LWPOLYLINE
                        | T_ELLIPSE
                        | T_SOLID
                        | T_INSERT
                        | T_MINSERT
                        | T_POLYLINE_2D
                        | T_POLYLINE_3D
                        | T_SPLINE
                ) =>
            {
                match self.open(h) {
                    Some(o) => match self.parse_entity(o, t) {
                        Ok(e) => out = e,
                        Err(_) => self.errors += 1,
                    },
                    None => self.errors += 1,
                }
            }
            Some(_) => self.skipped += 1,
            None => {}
        }
        self.cache.insert(h, out.clone());
        out
    }
    fn resolve_layer(&self, o: &mut Obj) -> Arc<str> {
        for _ in 0..4 {
            let h = o.hnd();
            if let Some(n) = self.layer_name.get(&h) {
                return n.clone();
            }
        }
        self.layer0.clone()
    }
    fn vertex(&self, h: i64, t: u32) -> Option<[f64; 3]> {
        let mut o = self.open(h)?;
        o.entity_common();
        let r = &mut o.r;
        r.rc();
        let p = r.p3();
        if t == T_VERTEX_3D {
            return Some([p[0], p[1], 0.0]);
        }
        let sw = r.bd();
        if sw >= 0.0 {
            r.bd();
        }
        let bu = r.bd();
        Some([p[0], p[1], bu])
    }
    fn parse_entity(&mut self, mut o: Obj<'a>, t: u32) -> Result<Option<RawEnt>, String> {
        o.entity_common();
        let rel = self.rel;
        let mut ez = 1.0f64;
        let mut ins = (None::<i64>, 1u32, 1u32, 0.0f64, 0.0f64);
        let mut vcount: Option<(i64, bool)> = None;
        let g: Option<Geom> = {
            let r = &mut o.r;
            match t {
                T_LINE => {
                    let z = r.bit();
                    let x1 = r.rd();
                    let x2 = r.dd(x1);
                    let y1 = r.rd();
                    let y2 = r.dd(y1);
                    if z == 0 {
                        let z1 = r.rd();
                        r.dd(z1);
                    }
                    Some(Geom::Line {
                        a: [x1, y1],
                        b: [x2, y2],
                    })
                }
                T_CIRCLE => {
                    let c = r.p3();
                    let rad = r.bd();
                    r.bt();
                    ez = r.be()[2];
                    Some(Geom::Circle {
                        c: [c[0], c[1]],
                        r: rad,
                    })
                }
                T_ARC => {
                    let c = r.p3();
                    let rad = r.bd();
                    r.bt();
                    ez = r.be()[2];
                    let a0 = r.bd();
                    let a1 = r.bd();
                    Some(Geom::Arc {
                        c: [c[0], c[1]],
                        r: rad,
                        a0,
                        a1,
                    })
                }
                T_ELLIPSE => {
                    let c = r.p3();
                    let m = r.p3();
                    let x = r.p3();
                    let ratio = r.bd();
                    let mut a0 = r.bd();
                    let mut a1 = r.bd();
                    if x[2] < 0.0 {
                        let b0 = -a1;
                        let b1 = -a0;
                        a0 = b0;
                        a1 = b1;
                    }
                    Some(Geom::Ellipse {
                        c: [c[0], c[1]],
                        maj: [m[0], m[1]],
                        ratio,
                        a0,
                        a1,
                    })
                }
                T_SOLID => {
                    r.bt();
                    r.bd();
                    let p = [r.p2r(), r.p2r(), r.p2r(), r.p2r()];
                    ez = r.be()[2];
                    let v = [p[0], p[1], p[3], p[2]]
                        .iter()
                        .map(|q| [q[0], q[1], 0.0])
                        .collect();
                    Some(Geom::Poly { v, closed: true })
                }
                T_LWPOLYLINE => {
                    let fl = r.bs();
                    if fl & 4 != 0 {
                        r.bd();
                    }
                    if fl & 8 != 0 {
                        r.bd();
                    }
                    if fl & 2 != 0 {
                        r.bd();
                    }
                    if fl & 1 != 0 {
                        ez = r.p3()[2];
                    }
                    let n = r.bl();
                    let nb = if fl & 16 != 0 { r.bl() } else { 0 };
                    let nid = if rel >= 2010 && fl & 1024 != 0 {
                        r.bl()
                    } else {
                        0
                    };
                    let nw = if fl & 32 != 0 { r.bl() } else { 0 };
                    let okc = |x: i64| (0..=1_000_000).contains(&x);
                    if !(okc(n) && okc(nb) && okc(nid) && okc(nw)) {
                        return Err("bad vertex count".into());
                    }
                    let mut v: Vec<[f64; 3]> = Vec::with_capacity(n as usize);
                    let (mut px, mut py) = (0.0, 0.0);
                    for i in 0..n {
                        if i == 0 {
                            px = r.rd();
                            py = r.rd();
                        } else {
                            px = r.dd(px);
                            py = r.dd(py);
                        }
                        v.push([px, py, 0.0]);
                    }
                    for i in 0..nb as usize {
                        let bu = r.bd();
                        if let Some(q) = v.get_mut(i) {
                            q[2] = bu;
                        }
                    }
                    Some(Geom::Poly {
                        v,
                        closed: fl & 512 != 0,
                    })
                }
                T_INSERT | T_MINSERT => {
                    let p = r.p3();
                    let df = r.bb();
                    let (sx, sy);
                    if df == 3 {
                        sx = 1.0;
                        sy = 1.0;
                    } else if df == 1 {
                        sx = 1.0;
                        sy = r.dd(1.0);
                        r.dd(1.0);
                    } else if df == 2 {
                        sx = r.rd();
                        sy = sx;
                    } else {
                        sx = r.rd();
                        sy = r.dd(sx);
                        r.dd(sx);
                    }
                    let rot = r.bd();
                    ez = r.p3()[2];
                    let ha = r.bit();
                    if ha != 0 {
                        r.bl();
                    }
                    if t == T_MINSERT {
                        ins.1 = r.bs();
                        ins.2 = r.bs();
                        ins.3 = r.bd();
                        ins.4 = r.bd();
                    }
                    Some(Geom::Insert {
                        name: None,
                        p: [p[0], p[1]],
                        sx,
                        sy,
                        rot,
                    })
                }
                T_POLYLINE_2D => {
                    let fl = r.bs();
                    r.bs();
                    r.bd();
                    r.bd();
                    r.bt();
                    r.bd();
                    ez = r.be()[2];
                    let cnt = r.bl();
                    vcount = Some((cnt, false));
                    Some(Geom::Poly {
                        v: Vec::new(),
                        closed: fl & 1 != 0,
                    })
                }
                T_POLYLINE_3D => {
                    r.rc();
                    let fl = r.rc();
                    let cnt = r.bl();
                    vcount = Some((cnt, true));
                    Some(Geom::Poly {
                        v: Vec::new(),
                        closed: fl & 1 != 0,
                    })
                }
                T_SPLINE => {
                    let mut scen = r.bl();
                    if rel >= 2013 {
                        let f1 = r.bl();
                        r.bl();
                        if f1 & 1 != 0 {
                            scen = 2;
                        }
                    }
                    r.bl();
                    let mut pts = Vec::new();
                    if scen == 2 {
                        r.bd();
                        r.p3();
                        r.p3();
                        let nf = r.bl();
                        for _ in 0..nf.max(0) {
                            let q = r.p3();
                            pts.push([q[0], q[1], 0.0]);
                        }
                    } else {
                        r.bit();
                        r.bit();
                        r.bit();
                        r.bd();
                        r.bd();
                        let nk = r.bl();
                        let nc = r.bl();
                        let w = r.bit();
                        if nk > 1_000_000 || nc > 1_000_000 {
                            return Err("bad spline".into());
                        }
                        for _ in 0..nk.max(0) {
                            r.bd();
                        }
                        for _ in 0..nc.max(0) {
                            let q = r.p3();
                            if w != 0 {
                                r.bd();
                            }
                            pts.push([q[0], q[1], 0.0]);
                        }
                    }
                    if pts.len() > 1 {
                        Some(Geom::Poly {
                            v: pts,
                            closed: false,
                        })
                    } else {
                        None
                    }
                }
                _ => None,
            }
        };
        let mut g = match g {
            Some(g) => g,
            None => return Ok(None),
        };
        o.common_handles(true)?;
        let layer = self.resolve_layer(&mut o);
        if t == T_INSERT || t == T_MINSERT {
            for _ in 0..6 {
                let h = o.hnd();
                if self.blocks_by_handle.has(&h) {
                    ins.0 = Some(h);
                    break;
                }
            }
        }
        if let Some((cnt, v3)) = vcount {
            let want = if v3 { T_VERTEX_3D } else { T_VERTEX_2D };
            if let Geom::Poly { v, .. } = &mut g {
                let mut tries: i64 = 0;
                while (v.len() as i64) < cnt
                    && {
                        let c = tries < cnt + 8;
                        tries += 1;
                        c
                    }
                    && o.hs.p < o.hs.end
                {
                    let h = o.hnd();
                    if self.typ.get(&h) == Some(&want) {
                        if let Some(vx) = self.vertex(h, want) {
                            v.push(vx);
                        }
                    }
                }
                if v.len() < 2 {
                    return Ok(None);
                }
            }
        }
        self.entities += 1;
        // OCS fix: extrusion (0,0,-1) means the OCS x axis is world -x
        if ez < 0.0 {
            self.mirrored += 1;
            match &mut g {
                Geom::Arc { c, a0, a1, .. } => {
                    *c = [-c[0], c[1]];
                    let n0 = PI - *a1;
                    let n1 = PI - *a0;
                    *a0 = n0;
                    *a1 = n1;
                }
                Geom::Circle { c, .. } => *c = [-c[0], c[1]],
                Geom::Poly { v, .. } => {
                    for p in v.iter_mut() {
                        *p = [-p[0], p[1], -p[2]];
                    }
                }
                Geom::Insert { p, rot, sx, .. } => {
                    *p = [-p[0], p[1]];
                    *rot = -*rot;
                    *sx = -*sx;
                }
                _ => {}
            }
        }
        Ok(Some(RawEnt {
            ent: Ent { g, layer },
            block_h: ins.0,
            cols: ins.1,
            rows: ins.2,
            cs: ins.3,
            rs: ins.4,
        }))
    }
}

fn is_anon_name(name: &str) -> bool {
    let b = name.as_bytes();
    b.len() == 2 && b[0] == b'*' && b[1].is_ascii_alphabetic()
}

/// MINSERT arrays expand to plain inserts (capped at a million cells, as the DXF reader does).
fn expand(list: Vec<RawEnt>, names: &HashMap<i64, Arc<str>>) -> Vec<Ent> {
    let mut out = Vec::with_capacity(list.len());
    for re in list {
        let mut e = re.ent;
        if let Geom::Insert { name, .. } = &mut e.g {
            *name = re.block_h.and_then(|h| names.get(&h).cloned());
        }
        if let Geom::Insert { p, rot, .. } = &e.g {
            if (re.cols > 1 || re.rows > 1) && (re.cols as u64) * (re.rows as u64) <= 1_000_000 {
                let (c, s) = (cos(*rot), sin(*rot));
                let p0 = *p;
                for i in 0..re.rows {
                    for j in 0..re.cols {
                        let dx = j as f64 * re.cs;
                        let dy = i as f64 * re.rs;
                        let mut e2 = e.clone();
                        if let Geom::Insert { p, .. } = &mut e2.g {
                            *p = [p0[0] + dx * c - dy * s, p0[1] + dx * s + dy * c];
                        }
                        out.push(e2);
                    }
                }
                continue;
            }
        }
        out.push(e);
    }
    out
}

/// Read a DWG file (AutoCAD 2013–2018+) into the normalised model.
pub fn read_model(buf: &[u8]) -> Result<Model, String> {
    let t0 = std::time::Instant::now();
    let c = read_container(buf)?;
    let rel = c.release;
    let objs = read_section(&c, "AcDb:AcDbObjects")?;
    let hs = read_section(&c, "AcDb:Handles")?;
    let (objs, hs) = match (objs, hs) {
        (Some(o), Some(h)) => (o, h),
        (None, _) => return Err(damaged("the objects section is missing")),
        _ => return Err(damaged("the handles section is missing")),
    };
    let hmap = read_handles(&hs)?;
    drop(hs);
    let mut typ = OrdMap::new();
    let mut frames = HashMap::new();
    for (&h, &loc) in hmap.iter() {
        let f = frame(&objs, loc, rel);
        typ.set(h, f.typ);
        frames.insert(h, loc);
    }
    let n_objects = hmap.len();
    drop(hmap);
    let mut rd = Reader {
        objs: &objs,
        rel,
        typ,
        frames,
        layer_name: HashMap::new(),
        blocks_by_handle: OrdMap::new(),
        cache: HashMap::new(),
        errors: 0,
        entities: 0,
        skipped: 0,
        mirrored: 0,
        layer0: Arc::from("0"),
    };
    // layers
    let mut hidden = HashSet::new();
    let mut layers = Vec::new();
    let handles: Vec<(i64, u32)> = rd.typ.iter().map(|(&h, &t)| (h, t)).collect();
    for &(h, t) in &handles {
        if t != T_LAYER {
            continue;
        }
        if let Some(mut o) = rd.open(h) {
            o.object_common();
            let name = o.text();
            let r = &mut o.r;
            r.bs();
            let fl = r.bs();
            let ci = r.bss();
            rd.layer_name.insert(h, Arc::from(name.as_str()));
            if fl & 1 != 0 || fl & 2 != 0 || ci < 0 {
                hidden.insert(name.clone());
            }
            layers.push(name);
        } else {
            rd.errors += 1;
        }
    }
    // block records
    for &(h, t) in &handles {
        if t != T_BLOCK_HEADER {
            continue;
        }
        let res: Result<BlockRec, String> = (|| {
            let mut o = rd.open(h).ok_or("no frame")?;
            o.object_common();
            let name = o.text();
            let (anon, xref, overlaid, owned, base) = {
                let r = &mut o.r;
                r.bs();
                let anon = r.bit();
                r.bit();
                let xref = r.bit();
                let overlaid = r.bit();
                r.bit();
                let owned = if xref == 0 && overlaid == 0 {
                    r.bl()
                } else {
                    0
                };
                let base = r.p3();
                (anon, xref, overlaid, owned, base)
            };
            let _ = overlaid;
            o.text();
            while o.r.rc() != 0 {}
            o.text();
            let pv = o.r.bl();
            o.r.p += pv * 8;
            let units = if rel >= 2010 { Some(o.r.bs()) } else { None };
            o.common_handles(false)?;
            o.hnd();
            o.hnd();
            if owned < 0 || owned as f64 > o.h_left() {
                return Err("bad entity count".into());
            }
            let mut ents = Vec::with_capacity(owned as usize);
            for _ in 0..owned {
                ents.push(o.hnd());
            }
            let is_anon = anon != 0 || is_anon_name(&name);
            let uname = if is_anon {
                format!("{}{:X}", name, h)
            } else {
                name
            };
            let rep = if is_anon { o.eed_handles() } else { Vec::new() };
            Ok(BlockRec {
                name: uname,
                anon: is_anon,
                rep,
                base: [base[0], base[1]],
                units,
                xref: xref != 0,
                ent_h: ents,
            })
        })();
        match res {
            Ok(b) => rd.blocks_by_handle.set(h, b),
            Err(_) => rd.errors += 1,
        }
    }
    // dynamic blocks: an anonymous *U copy points back to its definition (AcDbBlockRepBTag)
    let mut dyn_n = 0;
    let n_blocks = rd.blocks_by_handle.len();
    for bi in 0..n_blocks {
        if !rd.blocks_by_handle.vals[bi].anon {
            continue;
        }
        let rep = rd.blocks_by_handle.vals[bi].rep.clone();
        for r in rep {
            if let Some(d) = rd.blocks_by_handle.get(&r) {
                if !d.anon {
                    let nn = format!("{} {{{}}}", d.name, rd.blocks_by_handle.vals[bi].name);
                    rd.blocks_by_handle.vals[bi].name = nn;
                    dyn_n += 1;
                    break;
                }
            }
        }
    }
    let names: HashMap<i64, Arc<str>> = rd
        .blocks_by_handle
        .iter()
        .map(|(&h, b)| (h, Arc::from(b.name.as_str())))
        .collect();
    // assemble
    let mut blocks: HashMap<Arc<str>, Block> = HashMap::new();
    let mut ms_idx = None;
    for bi in 0..n_blocks {
        let (name, xref) = {
            let b = &rd.blocks_by_handle.vals[bi];
            (b.name.clone(), b.xref)
        };
        let lname = name.to_ascii_lowercase();
        if lname == "*model_space" {
            ms_idx = Some(bi);
            continue;
        }
        if lname.starts_with("*paper_space") || xref {
            continue;
        }
        let ent_h = rd.blocks_by_handle.vals[bi].ent_h.clone();
        let list: Vec<RawEnt> = ent_h.iter().filter_map(|&h| rd.entity(h)).collect();
        let base = rd.blocks_by_handle.vals[bi].base;
        blocks.insert(
            Arc::from(name.as_str()),
            Block {
                base,
                ents: expand(list, &names),
            },
        );
    }
    let ents = match ms_idx {
        Some(bi) => {
            let ent_h = rd.blocks_by_handle.vals[bi].ent_h.clone();
            let list: Vec<RawEnt> = ent_h.iter().filter_map(|&h| rd.entity(h)).collect();
            expand(list, &names)
        }
        None => Vec::new(),
    };
    let hdr = read_section(&c, "AcDb:Header")
        .ok()
        .flatten()
        .and_then(|d| read_header_insunits(&d));
    let ms_units = ms_idx
        .and_then(|bi| rd.blocks_by_handle.vals[bi].units)
        .filter(|&u| u != 0);
    let insunits = match hdr {
        Some(u) if (1..=24).contains(&u) => Some(u as i32),
        _ => ms_units.map(|u| u as i32),
    };
    let info = ReadInfo {
        format: "DWG".into(),
        version: c.ver.clone(),
        release: c.release,
        entities: rd.entities,
        errors: rd.errors,
        skipped: rd.skipped,
        polyface_skipped: 0,
        dynamic_blocks: dyn_n,
        mirrored: rd.mirrored,
        xrefs: rd
            .blocks_by_handle
            .vals
            .iter()
            .filter(|b| b.xref)
            .map(|b| b.name.clone())
            .collect(),
        bytes: buf.len(),
        ms: t0.elapsed().as_secs_f64() * 1000.0,
    };
    let _ = n_objects;
    Ok(Model {
        ents,
        blocks,
        layers,
        hidden,
        insunits,
        rot_unit: RotUnit::Rad,
        info,
    })
}
