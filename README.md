# AES Hydrant Coverage — Rust edition

Desktop port of the AES Hydrant Coverage web app (v1.0). Coverage is checked to AS 2419.1-2005 (+A1); the hose route follows
AS 2419.1:2017 Cl. 3.11 as guidance.

**Step 1 (this version): the engine and a command-line tool.** The Windows window (layers table, selection, remove items,
right-click similar, 3D view) is step 2.

## What the engine does
| Part | Rust module | Web app source it replaces |
|---|---|---|
| DWG reader (AutoCAD 2013–2018+, AES's own, from the ODA specification) | `crates/core/src/dwg.rs` | `dwgreader.js` readModel |
| DXF reader (streaming, ASCII) | `dxf.rs` | `dwgreader.js` readDxf |
| Vector PDF page (paths, OCG layers, clips, GDI triangle fills, scale from the sheet text) | `pdf.rs` | `hydcore.js` extract + pdf.js |
| Flatten blocks to segments, door blocks, origin shift | `ext.rs` | cadToExt, pickOrigin |
| Layer names → roles (AIA/NCS, IFC, Revit, Uniclass, ISO 13567, office words; A-WALL-PATT pairs) | `layers.rs` | parseLayer |
| Units from door swings, doors (arcs, polylines, line chains, door-layer clusters), wall pairs, auto crop | `detect.rs` | sniffUnits … autoCrop |
| Grid, footprint, obstructions, furniture pockets, 16-direction hose route, 10 m stream, rooms, report | `grid.rs` | buildGrid … evaluate |
| Detect furniture (fixed = obstruction, loose = passable, Fig. E19) | `furniture.rs` | detectFurniture |
| The app workflow: load → detect → furniture → calculate, crop auto-fix | `session.rs` | detect(), run() |

Every number follows the web app exactly: JavaScript rounding, V8's `Math.hypot`, fdlibm trigonometry (via the `libm`
crate, so Windows and Linux give the same bits), Float32 segment storage and the same iteration orders.

## Command line
```
aes-hydrant-cli ref [--furn] FILE...     detection + coverage, one JSON line per drawing
aes-hydrant-cli fuzz FILE [N]            damaged-file test: N corrupted copies must never crash
```
`ref` places one appliance at the bottom centre of the crop + 3 m (as the web app's browser test does). For a PDF the scale
comes from the sheet text, else 1:100, or from the `PDF_SCALE` environment variable.

## Checking against the web app
`tools/appref.mjs` (copy it into a `ref` folder inside the web app source; it needs `hydcore.js`, `dwgreader.js` and `pdfjs-dist`) runs the web app's own `hydcore.js` / `dwgreader.js` / pdf.js headless with the same steps;
`tools/compare.py REF.jsonl [--furn] FILE...` runs the Rust tool on the same files and diffs every field.
Results on 3 December 2026: 87 runs over 19 project DWGs, 7 test DWG/DXF (incl. a 125 MB DXF) and 18 PDFs, with and without
Detect furniture and with the origin shift forced — **all identical** (segments, walls, doors, every hinge to 1 mm, crop,
inside and covered area, room pass/fail and a checksum of the whole coverage grid). Rust is 3–10 times faster.

## Build
```
cargo test --release --workspace
cargo build --release
```
GitHub Actions (`.github/workflows/build.yml`) builds and tests on Windows and uploads `AES-Hydrant-Rust-windows`.
