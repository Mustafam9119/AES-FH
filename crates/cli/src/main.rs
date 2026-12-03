//! aes-hydrant-cli: run the AES Hydrant Coverage engine on DWG/DXF files without the window.
//!   aes-hydrant-cli ref [--furn] FILE...   detection + coverage with one appliance at the crop's bottom centre + 3 m,
//!                                          printed as one JSON line per file (same fields as ref/appref.mjs in the web app source)
use hydcore::jsmath::round;
use hydcore::session::{Mark, Session, SrcType};
use std::time::Instant;

fn jnum(v: f64) -> String {
    if v.is_finite() {
        if v == v.trunc() && v.abs() < 1e15 {
            format!("{}", v as i64)
        } else {
            format!("{}", v)
        }
    } else {
        "null".into()
    }
}
fn r3(v: f64) -> f64 {
    round(v * 1000.0) / 1000.0
}
fn r4(v: f64) -> f64 {
    let s = format!("{:.4}", v);
    s.parse().unwrap()
}

fn reference(path: &str, furn: bool, shift: bool) -> Result<String, String> {
    let t0 = Instant::now();
    let buf = std::fs::read(path).map_err(|e| e.to_string())?;
    let is_pdf = buf.starts_with(b"%PDF") || path.to_lowercase().ends_with(".pdf");
    if is_pdf {
        let doc = hydcore::pdf::load(&buf)?;
        let (ext, info) = hydcore::pdf::read_page(&doc, 1)?;
        let scale = std::env::var("PDF_SCALE")
            .ok()
            .and_then(|v| v.parse().ok())
            .or(info.scale)
            .unwrap_or(100.0);
        let s = Session::from_pdf(ext, scale);
        return finish(path, s, furn, t0);
    }
    let model = hydcore::read_cad(&buf)?;
    let s = if shift {
        Session::from_ext(hydcore::ext::cad_to_ext(
            &model,
            &hydcore::ext::ExtOptions {
                always: true,
                ..Default::default()
            },
        ))
    } else {
        Session::from_model(&model)
    };
    drop(model);
    finish(path, s, furn, t0)
}

fn finish(path: &str, mut s: Session, furn: bool, t0: Instant) -> Result<String, String> {
    let t_read = t0.elapsed().as_millis();
    s.detect();
    let t_detect = t0.elapsed().as_millis() - t_read;
    let m = s.unit_m;
    let e = &s.ext;
    let mut hinges: Vec<[f64; 2]> = s
        .doors
        .iter()
        .map(|d| [r3(d.hx * m), r3(d.hy * m)])
        .collect();
    hinges.sort_by(|a, b| hydcore::jsmath::cmp(a[0], b[0]).then(hydcore::jsmath::cmp(a[1], b[1])));
    let mut o = String::new();
    let name = std::path::Path::new(path).file_name().and_then(|n| n.to_str()).unwrap_or(path);
    o += &format!("{{\"file\":{:?},\"segs\":{},\"layers\":{},\"curves\":{},\"polys\":{},\"ents\":{},\"blocks\":{},\"origin\":[{},{}],\"unit\":{},\"geo\":{},\"wallSegs\":{},\"doors\":{}",
        name, e.n_segs(), e.layers.len(), e.n_curves(), e.n_polys(), e.ent_type.len(), e.block_names.len(), jnum(e.origin[0]), jnum(e.origin[1]), jnum(m), s.geo_mode, s.wall_count(), s.doors.len());
    o += ",\"hinges\":[";
    o += &hinges
        .iter()
        .map(|h| format!("[{},{}]", jnum(h[0]), jnum(h[1])))
        .collect::<Vec<_>>()
        .join(",");
    o += "]";
    o += &match &s.patt {
        Some(p) => format!(
            ",\"patt\":{{\"layers\":{},\"kept\":{},\"dropped\":{}}}",
            p.layers, p.kept, p.dropped
        ),
        None => ",\"patt\":null".into(),
    };
    o += &match s.crop {
        Some(c) => format!(
            ",\"crop\":[{}]",
            c.iter().map(|v| jnum(r3(*v))).collect::<Vec<_>>().join(",")
        ),
        None => ",\"crop\":null".into(),
    };
    if furn {
        s.detect_furniture();
    }
    let n_obs: usize = s
        .is_obs
        .as_ref()
        .map_or(0, |v| v.iter().map(|&x| x as usize).sum());
    o += &format!(",\"obsSegs\":{}", n_obs);
    if let Some(c) = s.crop {
        s.src.push(Mark {
            typ: SrcType::Appliance,
            x: (c[0] + c[2]) / 2.0,
            y: c[1] + 3.0 / m,
            n: 1,
        });
        let t1 = Instant::now();
        s.run()?;
        let r = s.result.as_ref().unwrap();
        let g = &r.grid;
        let mut ck: u64 = 0;
        let mut n_in = 0;
        for k in 0..g.w * g.h {
            if r.inside[k] != 0 {
                n_in += 1;
                ck = (ck * 31 + (k as u64) * (r.eval.cov[k] as u64 + 1)) % 1000000007;
            }
        }
        let fails = r.eval.rooms.iter().filter(|o| !o.pass).count();
        let walk = hydcore::grid::hose_distance(
            g,
            &[hydcore::grid::Source {
                x: s.src[0].x,
                y: s.src[0].y,
                len: 400.0,
                offset: 0.0,
            }],
            400.0,
        );
        let reach = walk.iter().filter(|v| v.is_finite()).count();
        let pct = if r.eval.inside_area != 0.0 {
            round(100.0 * r.eval.covered_area / r.eval.inside_area)
        } else {
            0.0
        };
        o += &format!(",\"cov\":{{\"W\":{},\"H\":{},\"cell\":{},\"insideArea\":{},\"coveredArea\":{},\"pct\":{},\"rooms\":{},\"fails\":{},\"insideCells\":{},\"checksum\":{}",
            g.w, g.h, jnum(r.cell_used), jnum(r4(r.eval.inside_area)), jnum(r4(r.eval.covered_area)), jnum(pct), r.eval.rooms.len(), fails, n_in, ck);
        o += &match &r.obs_info {
            Some(i) => format!(
                ",\"obs\":{{\"segs\":{},\"cells\":{},\"droppedM2\":{}}}",
                i.segs,
                i.cells,
                jnum(r4(i.dropped_m2))
            ),
            None => ",\"obs\":null".into(),
        };
        let p = &r.pocket;
        o += &format!(",\"pocket\":{{\"tinyN\":{},\"furnN\":{},\"tinyM2\":{},\"furnM2\":{}}},\"walkReach\":{},\"ms\":{}}}", p.tiny_n, p.furn_n, jnum(r4(p.tiny_m2)), jnum(r4(p.furn_m2)), reach, t1.elapsed().as_millis());
        if s.crop_note
            .as_deref()
            .map_or(false, |n| n.starts_with("The crop area held"))
        {
            o += ",\"recropped\":true";
        }
        let c = s.crop.unwrap();
        o += &format!(
            ",\"cropUsed\":[{}]",
            c.iter().map(|v| jnum(r3(*v))).collect::<Vec<_>>().join(",")
        );
    }
    o += &format!(",\"ms\":{{\"read\":{},\"detect\":{}}}}}", t_read, t_detect);
    Ok(o)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(|s| s.as_str()) == Some("fuzz") {
        fuzz(
            &args[1],
            args.get(2).and_then(|n| n.parse().ok()).unwrap_or(200),
        );
        return;
    }
    if args.first().map(|s| s.as_str()) != Some("ref") {
        eprintln!("usage: aes-hydrant-cli ref [--furn] FILE...");
        std::process::exit(2);
    }
    let furn = args.iter().any(|a| a == "--furn");
    let mut bad = 0;
    for f in args.iter().skip(1).filter(|a| !a.starts_with("--")) {
        match reference(f, furn, args.iter().any(|a| a == "--shift")) {
            Ok(line) => println!("{}", line),
            Err(e) => {
                bad += 1;
                println!("{{\"file\":{:?},\"error\":{:?}}}", f, e);
            }
        }
    }
    std::process::exit(if bad > 0 { 1 } else { 0 });
}

fn load_any(b: &[u8]) -> Result<Session, String> {
    if b.starts_with(b"%PDF") {
        let doc = hydcore::pdf::load(b)?;
        let (ext, info) = hydcore::pdf::read_page(&doc, 1)?;
        Ok(Session::from_pdf(ext, info.scale.unwrap_or(100.0)))
    } else {
        Ok(Session::from_model(&hydcore::read_cad(b)?))
    }
}

/// Damaged-file test: flip bytes and truncate, read and detect each copy; any panic is a failure (errors are fine).
fn fuzz(path: &str, n: usize) {
    let buf = std::fs::read(path).expect("read");
    let mut seed: u64 = 0x9E3779B97F4A7C15;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    let (mut ok, mut err, mut panics) = (0, 0, 0);
    let is_pdf = buf.starts_with(b"%PDF");
    if std::env::var("FUZZ_SHOW").is_err() {
        std::panic::set_hook(Box::new(|_| {}));
    }
    for k in 0..n {
        let mut b = buf.clone();
        match k % 3 {
            0 => {
                let cut = (rnd() as usize) % b.len();
                b.truncate(cut.max(if is_pdf { 5 } else { 1 }));
            }
            1 => {
                for _ in 0..1 + (rnd() % 8) {
                    let i = if is_pdf { 5 } else { 0 }
                        + (rnd() as usize) % (b.len() - if is_pdf { 5 } else { 0 });
                    b[i] = rnd() as u8;
                }
            }
            _ => {
                let i = if is_pdf { 5 } else { 0 }
                    + (rnd() as usize) % (b.len() - if is_pdf { 5 } else { 0 });
                let l = ((rnd() as usize) % 4096).min(b.len() - i);
                for x in &mut b[i..i + l] {
                    *x = rnd() as u8;
                }
            }
        }
        let r = std::panic::catch_unwind(|| match load_any(&b) {
            Ok(mut s) => {
                s.detect();
                if let Some(c) = s.crop {
                    s.src.push(Mark {
                        typ: SrcType::Appliance,
                        x: (c[0] + c[2]) / 2.0,
                        y: c[1] + 3.0 / s.unit_m,
                        n: 1,
                    });
                    let _ = s.run();
                }
                true
            }
            Err(_) => false,
        });
        match r {
            Ok(true) => ok += 1,
            Ok(false) => err += 1,
            Err(_) => {
                panics += 1;
                eprintln!("panic on case {}", k);
            }
        }
    }
    println!(
        "fuzz {}: {} read, {} refused with a message, {} panics",
        path.rsplit('/').next().unwrap_or(path),
        ok,
        err,
        panics
    );
    if panics > 0 {
        std::process::exit(1);
    }
}
