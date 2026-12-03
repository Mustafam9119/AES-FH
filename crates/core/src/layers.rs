//! Layer classification by name (port of stripPrefixes / classifyBase / parseLayer).
//! Layer names survive Revit -> DWG/DXF -> PDF -> AutoCAD PDFIMPORT and pick up prefixes on the way: bound xref "File$0$Layer",
//! attached xref "File|Layer", PDF import "PDF_Layer". The base name then follows one of AIA/US NCS, IFC class, Revit category,
//! Uniclass 2015, ISO 13567 / BS 1192 (CI/SfB or Uniclass 1.4 table G), Archicad pen layers, or plain office words.
//! Roles: wall, door, window, opening, stair, ignore (and, set by the user or Detect furniture: obstruction, loose).

use regex::Regex;
use std::sync::OnceLock;

#[derive(Clone, Debug, PartialEq)]
pub struct LayerInfo {
    pub name: String,
    pub base: String,
    pub via: Vec<String>,
    pub role: &'static str,
    pub std: &'static str,
    pub why: String,
    /// A-WALL-PATT / HTCH: only lines with a parallel partner at wall thickness count as wall
    pub pairs_only: bool,
}

struct Res {
    pdf: Regex,
    xref: Regex,
    ifc: Regex,
    aia: Regex,
    aia_ignore_minor: Regex,
    revit_split: Regex,
    revit: Vec<(Regex, &'static str)>,
    revit_sub_ignore: Regex,
    uniclass: Regex,
    pen: Regex,
    words: Vec<(&'static str, Regex)>,
    stair_core: Regex,
}

fn res() -> &'static Res {
    static R: OnceLock<Res> = OnceLock::new();
    R.get_or_init(|| {
        let re = |s: &str| Regex::new(s).unwrap();
        Res {
            pdf: re(r"(?i)^PDF_"),
            xref: re(r"^(.+?)(\$[0-9]+\$|\|)(.+)$"),
            ifc: re(r"^Ifc([A-Za-z]+)"),
            aia: re(r"^([A-Z]{1,2})[-_]([A-Z0-9]{4})(?:[-_]([A-Z0-9]{3,4}))?(?:[-_]([A-Z0-9]{3,4}))?(?:[-_]([A-Z0-9]{1,4}))?$"),
            aia_ignore_minor: re(r"^(PATT|HTCH|IDEN|TEXT|NPLT|DIMS|ANNO|ELEV|SECT|DETL|CNTR|SYMB|TAGS?|NOTE|OTLN|DEMO|ABOV|HIDD)$"),
            revit_split: re(r"\s*(?:/|:|\s-\s|>)\s*"),
            revit: vec![
                (re(r"^walls?$"), "wall"),
                (re(r"^doors?$"), "door"),
                (re(r"^windows?$"), "window"),
                (re(r"^curtain (panels?|systems?)$"), "window"),
                (re(r"^curtain wall mullions?$"), "wall"),
                (re(r"^(structural )?columns?$"), "wall"),
                (re(r"^(stairs?|railings?|ramps?|stair runs?|landings?)$"), "stair"),
                (re(r"^(floors?|ceilings?|roofs?|furniture( systems)?|casework|plumbing fixtures|rooms?|areas?|generic models?|detail items?|lines?|dimensions?|text notes?|.* tags?|grids?|levels?|specialty equipment|mechanical equipment|lighting fixtures|electrical (fixtures|equipment)|sprinklers?|pipes?|ducts?|topography|site|parking|planting|entourage|structural framing|structural foundations)$"), "ignore"),
            ],
            revit_sub_ignore: re(r"^(cut pattern|surface pattern|hidden lines|elevation swing|opening elevation|.*tags?|text)$"),
            uniclass: re(r"(?i)(?-u:\b)(EF|Ss)[_ -]?([0-9]{2})[_ -]?([0-9]{2})(?:[_ -]?([0-9]{2}))?"),
            pen: re(r"(?i)^pen[_ -]?[0-9]+$"),
            words: vec![
                ("ignore", re(r"(?i)(patt|hatch|insul|dimension|(?-u:\b)dims?(?-u:\b)|anno|text|(?-u:\b)tags?(?-u:\b)|title|border|sheet|furn|sanit|kitchen|bathroom|appliance|grid|origin|elev|section|detail|symbol|north|radon|dpc|dpm|groundwork|hardcore|kerb|grass|landscape|planting|tree|shrub|light|shade|hidden|trench|slab ?edge|(?-u:\b)notes?(?-u:\b)|legend|logo|viewport|defpoints|people|peop|damper|flashing|capping|boundary|setout|^0$|^[0-9]+$)")),
                ("opening", re(r"(?i)(windows? ?(&|and|\+) ?doors?|doors? ?(&|and|\+) ?windows?|openings?)")),
                ("door", re(r"(?i)(door|(?-u:\b)dr(?-u:\b)|^fd ?[0-9]|(?-u:\b)fd ?[0-9]|swing|(?-u:\b)leaf(?-u:\b)|(?-u:\b)gate)")),
                ("window", re(r"(?i)(window|glaz|glass|curtain ?wall)")),
                // "stair(?!core)": the negative lookahead is applied by hand in office_words()
                ("stair", re(r"(?i)(stair|ramp|handrail|balustrade|railing|(?-u:\b)steps?(?-u:\b))")),
                ("wall", re(r"(?i)(wall|stud|partition|concrete|conc(?-u:\b)|column|(?-u:\b)cols?(?-u:\b)|structure|block ?work|brick|masonry|compartment|fire ?resist|[0-9]+ ?min|fsc|core|shaft|lift|plaster|fence|bearing|precast|tilt|(?-u:\b)icf(?-u:\b))")),
            ],
            stair_core: re(r"(?i)^core"),
        }
    })
}

pub fn strip_prefixes(name: &str) -> (String, Vec<String>) {
    let r = res();
    let mut n = name.trim().to_string();
    let mut via = Vec::new();
    for _ in 0..6 {
        if r.pdf.is_match(&n) {
            via.push("AutoCAD PDF import".to_string());
            n = n.chars().skip(4).collect();
            continue;
        }
        if let Some(m) = r.xref.captures(&n) {
            let sep = m.get(2).unwrap().as_str();
            via.push(format!(
                "{}{}",
                if sep == "|" { "xref " } else { "bound xref " },
                m.get(1).unwrap().as_str().trim()
            ));
            n = m.get(3).unwrap().as_str().to_string();
            continue;
        }
        break;
    }
    (n.trim().to_string(), via)
}

fn aia_major(k: &str) -> Option<&'static str> {
    Some(match k {
        "WALL" => "wall",
        "DOOR" => "door",
        "GLAZ" => "window",
        "COLS" => "wall",
        "STRS" | "HRAL" | "RAIL" => "stair",
        "FLOR" | "FURN" | "EQPM" | "CLNG" | "ROOF" | "AREA" | "ANNO" | "DETL" | "ELEV" | "SECT"
        | "GRID" | "SYMB" | "PFIX" | "CASE" | "BEAM" | "SLAB" | "FNDN" | "TITL" | "SHBD"
        | "PROP" | "SITE" | "BLDG" => "ignore",
        _ => return None,
    })
}

/// ISO 13567 element code: `^([A-Z])[-_ ]?(G)?(\d{2,4})(?=[-_ A-Z]|$)` (case-insensitive), with the backtracking order of a JS regex.
fn iso_match(b: &str) -> Option<(bool, String)> {
    let c: Vec<char> = b.chars().collect();
    if c.is_empty() || !c[0].is_ascii_alphabetic() {
        return None;
    }
    let look_ok =
        |i: usize| i >= c.len() || matches!(c[i], '-' | '_' | ' ') || c[i].is_ascii_alphabetic();
    let seps: Vec<usize> = if c.len() > 1 && matches!(c[1], '-' | '_' | ' ') {
        vec![2, 1]
    } else {
        vec![1]
    };
    for s in seps {
        let gs: Vec<(usize, bool)> = if s < c.len() && (c[s] == 'G' || c[s] == 'g') {
            vec![(s + 1, true), (s, false)]
        } else {
            vec![(s, false)]
        };
        for (d, g) in gs {
            let mut nd = 0;
            while d + nd < c.len() && nd < 4 && c[d + nd].is_ascii_digit() {
                nd += 1;
            }
            let mut k = nd;
            while k >= 2 {
                if look_ok(d + k) {
                    return Some((g, c[d..d + k].iter().collect()));
                }
                k -= 1;
            }
        }
    }
    None
}

/// leftmost match of the office-word pattern for `role`, honouring `stair(?!core)`
fn office_word(role: &str, re: &Regex, b: &str) -> Option<String> {
    if role != "stair" {
        return re.find(b).map(|m| m.as_str().to_string());
    }
    let mut at = 0;
    while at <= b.len() {
        let m = re.find_at(b, at)?;
        let s = m.as_str();
        if s.eq_ignore_ascii_case("stair") && res().stair_core.is_match(&b[m.end()..]) {
            // the stair alternative fails here; no other alternative starts with "stair": search from the next character
            at = m.start()
                + b[m.start()..]
                    .chars()
                    .next()
                    .map(|c| c.len_utf8())
                    .unwrap_or(1);
            continue;
        }
        return Some(s.to_string());
    }
    None
}

pub struct Class {
    pub role: &'static str,
    pub std: &'static str,
    pub why: String,
    pub pairs_only: bool,
}

pub fn classify_base(b: &str) -> Class {
    let r = res();
    let cl = |role, std, why: String| Class {
        role,
        std,
        why,
        pairs_only: false,
    };
    let t = b.to_lowercase();
    let t = t.trim();
    // IFC class names
    if let Some(m) = r.ifc.captures(b) {
        let cname = m.get(1).unwrap().as_str();
        let c = cname.to_lowercase();
        let role = match c.as_str() {
            "wall" | "wallstandardcase" | "curtainwall" | "column" => "wall",
            "plate" => "ignore",
            "door" => "door",
            "window" => "window",
            "stair" | "stairflight" | "railing" | "ramp" | "rampflight" => "stair",
            _ => "ignore",
        };
        return cl(role, "IFC class", format!("Ifc{}", cname));
    }
    // AIA / US National CAD Standard: D-MAJR[-MINR][-MINR][-S]
    let up = b.to_uppercase();
    if let Some(m) = r.aia.captures(&up) {
        let major = m.get(2).unwrap().as_str();
        if let Some(mut role) = aia_major(major) {
            let minors: Vec<&str> = [3, 4, 5]
                .iter()
                .filter_map(|&i| m.get(i).map(|x| x.as_str()))
                .filter(|s| !s.is_empty())
                .collect();
            let is_patt = |x: &str| x == "PATT" || x == "HTCH";
            if major == "FLOR"
                && minors
                    .iter()
                    .any(|x| matches!(*x, "STRS" | "HRAL" | "RAIL"))
            {
                role = "stair";
            }
            if major == "GLAZ" && minors.contains(&"CWMG") {
                role = "wall";
            }
            let mut parts = vec![m.get(1).unwrap().as_str(), major];
            parts.extend(minors.iter());
            let joined = parts.join("-");
            if major == "WALL"
                && !minors.is_empty()
                && minors
                    .iter()
                    .all(|x| is_patt(x) || !r.aia_ignore_minor.is_match(x))
                && minors.iter().any(|x| is_patt(x))
            {
                return Class {
                    role: "wall",
                    std: "AIA / US NCS",
                    why: format!("{}: paired lines only", joined),
                    pairs_only: true,
                };
            }
            if minors.iter().any(|x| r.aia_ignore_minor.is_match(x)) {
                role = "ignore";
            }
            return cl(role, "AIA / US NCS", joined);
        }
    }
    // Revit category / subcategory names
    let parts: Vec<&str> = r.revit_split.split(t).collect();
    for (re, role) in &r.revit {
        if re.is_match(parts[0]) {
            let sub = parts[1..].join(" ");
            let role = if !sub.is_empty() && r.revit_sub_ignore.is_match(&sub) {
                "ignore"
            } else {
                role
            };
            return cl(role, "Revit category", b.to_string());
        }
    }
    // Uniclass 2015 (EF / Ss tables)
    if let Some(m) = r.uniclass.captures(b) {
        let tb = m.get(1).unwrap().as_str().to_uppercase();
        let g = m.get(2).unwrap().as_str();
        let s = m.get(3).unwrap().as_str();
        let o = m.get(4).map(|x| x.as_str());
        let mut role = None;
        if g == "25" && matches!(s, "10" | "11" | "12") {
            role = Some("wall");
        } else if g == "25" && s == "30" {
            role = Some(if tb == "EF" {
                match o {
                    Some("25") | Some("33") => "door",
                    Some("97") => "window",
                    Some(_) => "ignore",
                    None => "opening",
                }
            } else {
                match o {
                    Some("20") => "door",
                    Some("95") => "window",
                    Some("29") => "ignore",
                    _ => "opening",
                }
            });
        } else if g == "35" {
            role = Some("stair");
        }
        if let Some(role) = role {
            return cl(
                role,
                "Uniclass 2015",
                format!(
                    "{}_{}_{}{}",
                    tb,
                    g,
                    s,
                    o.map(|x| format!("_{}", x)).unwrap_or_default()
                ),
            );
        }
    }
    // ISO 13567 / BS 1192 with CI/SfB or Uniclass 1.4 table G
    if let Some((g, c)) = iso_match(b) {
        let sw = |p: &str| c.starts_with(p);
        let role = if g {
            if sw("251") || sw("252") || sw("26") {
                Some("wall")
            } else if sw("321") {
                Some("window")
            } else if sw("322") {
                Some("door")
            } else if sw("32") {
                Some("opening")
            } else {
                None
            }
        } else if sw("21") || sw("22") || sw("28") {
            Some("wall")
        } else if sw("31") {
            Some("opening")
        } else if sw("32") {
            Some("door")
        } else if sw("24") {
            Some("stair")
        } else {
            Some("ignore")
        };
        if let Some(role) = role {
            return cl(
                role,
                if g {
                    "ISO 13567 (Uniclass 1.4 G)"
                } else {
                    "ISO 13567 / BS 1192 (CI/SfB)"
                },
                format!("{}{}", if g { "G" } else { "" }, c),
            );
        }
    }
    if r.pen.is_match(b) {
        return cl(
            "ignore",
            "Archicad pen layer",
            "no meaning: use geometry".into(),
        );
    }
    for (role, re) in &r.words {
        if let Some(w) = office_word(role, re, b) {
            return cl(role, "office words", w);
        }
    }
    cl("ignore", "unknown", "no rule matched".into())
}

pub fn parse_layer(name: &str) -> LayerInfo {
    if let Some(rest) = name.strip_prefix("BLOCK: ") {
        return LayerInfo {
            name: name.into(),
            base: rest.into(),
            via: vec!["door block".into()],
            role: "door",
            std: "block name",
            why: rest.into(),
            pairs_only: false,
        };
    }
    let (base, via) = strip_prefixes(name);
    let c = classify_base(&base);
    LayerInfo {
        name: name.into(),
        base,
        via,
        role: c.role,
        std: c.std,
        why: c.why,
        pairs_only: c.pairs_only,
    }
}

pub fn layer_role(name: &str) -> &'static str {
    parse_layer(name).role
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn standards() {
        assert_eq!(layer_role("A-WALL"), "wall");
        assert_eq!(layer_role("A-DOOR"), "door");
        assert_eq!(layer_role("A-WALL-PATT"), "wall");
        assert!(parse_layer("A-WALL-PATT").pairs_only);
        assert_eq!(layer_role("A-WALL-IDEN"), "ignore");
        assert_eq!(layer_role("Xref$0$A-WALL"), "wall");
        assert_eq!(layer_role("Walls"), "wall");
        assert_eq!(layer_role("Doors/Plan Swing"), "door");
        assert_eq!(layer_role("Doors/Elevation Swing"), "ignore");
        assert_eq!(layer_role("IfcWallStandardCase"), "wall");
        assert_eq!(layer_role("EF_25_30_25"), "door");
        assert_eq!(layer_role("A-G251--E-"), "wall");
        assert_eq!(layer_role("A210_M_ExtWall"), "wall");
        assert_eq!(layer_role("pen 12"), "ignore");
        assert_eq!(layer_role("Staircore walls"), "wall");
        assert_eq!(layer_role("Stair core walls"), "stair");
        assert_eq!(layer_role("Stairs new"), "stair");
        assert_eq!(layer_role("BLOCK: Door 900"), "door");
        assert_eq!(layer_role("0"), "ignore");
    }
}
