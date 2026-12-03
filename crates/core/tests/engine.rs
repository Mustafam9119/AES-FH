//! End-to-end checks on a small drawing written here (no sample files needed): a 12 x 8 m room in millimetres,
//! walls on A-WALL, a 900 mm door (leaf + swing) on A-DOOR in the south wall.
use hydcore::session::{Mark, Session, SrcType};

fn room_dxf() -> String {
    let mut s = String::from("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n0\nLAYER\n2\nA-WALL\n70\n0\n62\n7\n0\nLAYER\n2\nA-DOOR\n70\n0\n62\n7\n0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");
    let line = |s: &mut String, l: &str, a: (f64, f64), b: (f64, f64)| {
        s.push_str(&format!(
            "0\nLINE\n8\n{}\n10\n{}\n20\n{}\n11\n{}\n21\n{}\n",
            l, a.0, a.1, b.0, b.1
        ));
    };
    // walls: south wall with a 900 mm gap at x 5000..5900
    line(&mut s, "A-WALL", (0.0, 0.0), (5000.0, 0.0));
    line(&mut s, "A-WALL", (5900.0, 0.0), (12000.0, 0.0));
    line(&mut s, "A-WALL", (12000.0, 0.0), (12000.0, 8000.0));
    line(&mut s, "A-WALL", (12000.0, 8000.0), (0.0, 8000.0));
    line(&mut s, "A-WALL", (0.0, 8000.0), (0.0, 0.0));
    // door: leaf from the hinge (5000,0) up to (5000,900), swing arc from (5900,0) to (5000,900)
    line(&mut s, "A-DOOR", (5000.0, 0.0), (5000.0, 900.0));
    s.push_str("0\nARC\n8\nA-DOOR\n10\n5000\n20\n0\n40\n900\n50\n0\n51\n90\n");
    s.push_str("0\nENDSEC\n0\nEOF\n");
    s
}

fn session() -> Session {
    let m = hydcore::read_cad(room_dxf().as_bytes()).expect("read");
    let mut s = Session::from_model(&m);
    s.detect();
    s
}

#[test]
fn reads_and_classifies() {
    let s = session();
    assert_eq!(s.unit_m, 0.001);
    assert!(!s.geo_mode);
    assert_eq!(s.wall_count(), 5);
    assert_eq!(s.doors.len(), 1, "the door swing is found");
    // the crop is the largest cluster of wall start points (2 m cells), plus 15 m
    let c = s.crop.expect("crop");
    assert_eq!(c, [-15000.0, -15000.0, 21000.0, 17000.0]);
}

#[test]
fn hydrant_inside_covers_the_room() {
    let mut s = session();
    s.src.push(Mark {
        typ: SrcType::Internal,
        x: 6000.0,
        y: 4000.0,
        n: 1,
    });
    s.run().unwrap();
    let r = s.result.as_ref().unwrap();
    assert!(
        r.eval.inside_area > 85.0 && r.eval.inside_area < 97.0,
        "inside {}",
        r.eval.inside_area
    );
    assert_eq!(r.eval.covered_area, r.eval.inside_area);
    assert_eq!(r.eval.rooms.len(), 1);
    assert!(r.eval.rooms[0].pass);
}

#[test]
fn short_hose_outside_fails() {
    let mut s = session();
    s.settings.hose_ext = 5.0;
    s.settings.stream = 2.0;
    s.src.push(Mark {
        typ: SrcType::Appliance,
        x: 5450.0,
        y: -3000.0,
        n: 1,
    });
    s.run().unwrap();
    let r = s.result.as_ref().unwrap();
    assert!(r.eval.covered_area < r.eval.inside_area * 0.5);
    assert!(!r.eval.rooms[0].pass);
    // the hose route from outside goes through the door: about 3 m to the opening
    let d = s.walk_m((5450.0, -3000.0), (5450.0, 500.0));
    assert!(d > 3.0 && d < 4.5, "walk {}", d);
}

#[test]
fn furniture_blocks() {
    // a wardrobe block (fixed) is an obstruction; a bed (loose) is not
    let dxf = room_dxf().replace(
        "0\nENDSEC\n0\nSECTION\n2\nENTITIES\n",
        "0\nENDSEC\n0\nSECTION\n2\nBLOCKS\n0\nBLOCK\n2\nWardrobe 1800\n10\n0\n20\n0\n0\nLWPOLYLINE\n8\n0\n70\n1\n10\n0\n20\n0\n10\n1800\n20\n0\n10\n1800\n20\n600\n10\n0\n20\n600\n0\nENDBLK\n0\nBLOCK\n2\nBed double\n10\n0\n20\n0\n0\nLWPOLYLINE\n8\n0\n70\n1\n10\n0\n20\n0\n10\n1500\n20\n0\n10\n1500\n20\n2000\n10\n0\n20\n2000\n0\nENDBLK\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nINSERT\n8\nMISC\n2\nWardrobe 1800\n10\n9000\n20\n7000\n0\nINSERT\n8\nMISC\n2\nBed double\n10\n2000\n20\n4000\n",
    );
    let m = hydcore::read_cad(dxf.as_bytes()).unwrap();
    let mut s = Session::from_model(&m);
    s.detect();
    let (_fl, _ll, nf, nl, _names) = s.detect_furniture();
    assert_eq!((nf, nl), (1, 1));
    assert_eq!(
        s.is_obs
            .as_ref()
            .unwrap()
            .iter()
            .filter(|&&v| v != 0)
            .count(),
        4,
        "wardrobe outline blocks the hose"
    );
    assert_eq!(
        s.is_loose
            .as_ref()
            .unwrap()
            .iter()
            .filter(|&&v| v != 0)
            .count(),
        4,
        "bed outline is loose"
    );
}
