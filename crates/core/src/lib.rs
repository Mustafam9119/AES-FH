//! AES Hydrant Coverage engine (Rust port of the web app's hydcore.js and dwgreader.js, v1.0).
//! Coverage to AS 2419.1-2005 (+A1); hose route per AS 2419.1:2017 Cl. 3.11 as guidance.

pub mod detect;
pub mod dwg;
pub mod dxf;
pub mod ext;
pub mod furniture;
pub mod grid;
pub mod jsmath;
pub mod layers;
pub mod model;
pub mod pdf;
pub mod session;

/// Read a DWG or DXF file by content (a DWG starts with "AC10").
pub fn read_cad(buf: &[u8]) -> Result<model::Model, String> {
    if buf.len() >= 4 && &buf[0..4] == b"AC10" {
        dwg::read_model(buf)
    } else {
        dxf::read_dxf(buf)
    }
}
