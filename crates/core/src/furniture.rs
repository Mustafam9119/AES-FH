//! Detect furniture (port of detectFurniture in the web app): layers and blocks whose names say fixed joinery become
//! obstructions (the hose goes around them); loose furniture is marked loose (the hose may be laid through it, AS 2419.1:2017 Fig. E19).

use regex::Regex;
use std::sync::OnceLock;

pub struct FurnRes {
    pub fixed_layer: Regex,
    pub loose_layer: Regex,
    pub fixed_block: Regex,
    pub loose_block: Regex,
    pub not_furn: Regex,
}

pub fn furn_res() -> &'static FurnRes {
    static R: OnceLock<FurnRes> = OnceLock::new();
    R.get_or_init(|| {
        let b = "(?-u:\\b)";
        let re = |s: String| Regex::new(&s).unwrap();
        FurnRes {
            fixed_layer: re(format!(r"(?i)casework|joinery|kitchen|fitments?{b}|cabinet|wardrobe|{b}robes?{b}|vanity|counter|shelv|racking|fixed\s*seat|(^|[_\s-])Ft(Low|Tall|Fixed|Fittings?){b}")),
            loose_layer: re(format!(r"(?i)furn|ff\s*&?\s*e{b}|{b}ffe{b}|ifcfurni|furnishing|loose|^Pr_40|\(82\)|(^|[_\s-])FtLoose{b}")),
            fixed_block: re(format!(r"(?i)wardrobe|{b}robe{b}|cabinet|cupboard|shel(f|ves)|bookcase|locker|racking|sideboard|credenza|dresser|drawers|vanity|bench\s*top|kitchen|joinery|fixed\s*seat|pew")),
            loose_block: re(format!(r"(?i)furn|sofa|couch|settee|arm\s*chair|chair|stool|ottoman|{b}bed{b}|beds?[\s_-]|bunk|{b}cot{b}|table|desk|piano|planter|bench")),
            not_furn: re(format!(r"(?i)door|window|wall|wc{b}|toilet|pan{b}|basin|sink|shower|bath|urinal|hydrant|fhr|hose|valve|pump|tank")),
        }
    })
}

/// Role a layer gets from its base name: Some("obstruction"), Some("loose") or None.
pub fn layer_furniture_role(base: &str) -> Option<&'static str> {
    let r = furn_res();
    if r.not_furn.is_match(base) {
        return None;
    }
    if r.fixed_layer.is_match(base) {
        Some("obstruction")
    } else if r.loose_layer.is_match(base) {
        Some("loose")
    } else {
        None
    }
}

/// 0 = not furniture, 1 = fixed, 2 = loose (block name without the dynamic-copy suffix)
pub fn block_kind(name: &str) -> u8 {
    let r = furn_res();
    if r.not_furn.is_match(name) {
        0
    } else if r.fixed_block.is_match(name) {
        1
    } else if r.loose_block.is_match(name) {
        2
    } else {
        0
    }
}
