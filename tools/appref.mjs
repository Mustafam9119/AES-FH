// Reference for the Rust port: the web app's load -> detect -> (Detect furniture) -> run pipeline, run headless on hydcore.js /
// dwgreader.js exactly as app_body.html v1.0 does it (no removed items, default inputs). One appliance at the crop's bottom centre
// + 3 m, as t/test.py places it. Prints one JSON line per drawing.  node appref.mjs [--furn] file...
import fs from 'fs'; import { createRequire } from 'module'; const require = createRequire(import.meta.url);
const H = require('../hydcore.js'), A = require('../dwgreader.js');
const FIXED_LAYER = /casework|joinery|kitchen|fitments?\b|cabinet|wardrobe|\brobes?\b|vanity|counter|shelv|racking|fixed\s*seat|(^|[_\s-])Ft(Low|Tall|Fixed|Fittings?)\b/i;
const LOOSE_LAYER = /furn|ff\s*&?\s*e\b|\bffe\b|ifcfurni|furnishing|loose|^Pr_40|\(82\)|(^|[_\s-])FtLoose\b/i;
const FIXED_BLOCK = /wardrobe|\brobe\b|cabinet|cupboard|shel(f|ves)|bookcase|locker|racking|sideboard|credenza|dresser|drawers|vanity|bench\s*top|kitchen|joinery|fixed\s*seat|pew/i;
const LOOSE_BLOCK = /furn|sofa|couch|settee|arm\s*chair|chair|stool|ottoman|\bbed\b|beds?[\s_-]|bunk|\bcot\b|table|desk|piano|planter|bench/i;
const NOT_FURN = /door|window|wall|wc\b|toilet|pan\b|basin|sink|shower|bath|urinal|hydrant|fhr|hose|valve|pump|tank/i;
const furn = process.argv.includes('--furn');
for (const f of process.argv.slice(2).filter(a => !a.startsWith('--'))) {
  const t0 = Date.now(), buf = new Uint8Array(fs.readFileSync(f));
  let E, m, scale = null;
  if (/\.pdf$/i.test(f)) { const pdfjs = require('/home/claude/hyd4/node_modules/pdfjs-dist/legacy/build/pdf.js');
    const d = await pdfjs.getDocument({ data: buf, verbosity: 0 }).promise; const pg = await d.getPage(1);
    scale = 100; try { const tc = await pg.getTextContent(); const txt = tc.items.map(i => i.str).join(' '); const cnt = {}; let mm; const re = /1\s*:\s*(\d{2,4})\b/g;
      while ((mm = re.exec(txt))) { const v = +mm[1]; if ([20,25,50,75,100,125,150,200,250,300,400,500,1000].includes(v)) cnt[v] = (cnt[v] || 0) + 1 + (/scale/i.test(txt.slice(Math.max(0, mm.index - 20), mm.index)) ? 3 : 0); }
      const best = Object.entries(cnt).sort((a, b) => b[1] - a[1])[0]; if (best) scale = +best[0]; } catch (e) {}
    if (process.env.PDF_SCALE) scale = +process.env.PDF_SCALE;
    const ol = await pg.getOperatorList(); let groups = {}; try { const oc = await d.getOptionalContentConfig(); const g = oc.getGroups ? oc.getGroups() : null; if (g) for (const [id, v] of Object.entries(g)) groups[id] = { name: v.name }; } catch (e) {}
    E = H.extract(ol, pdfjs.OPS, groups); m = 25.4 / 72 * scale / 1000;
    E.entType = []; E.blockNames = []; E.origin = [0, 0]; E.entStart = null; }
  else { const model = /\.dxf$/i.test(f) ? A.readDxf(buf) : A.readModel(buf); E = H.cadToExt(model, process.argv.includes('--shift') ? { origin: 'always' } : undefined);
    const roles0 = E.layers.map(l => l.id == null ? 'ignore' : H.parseLayer(l.name).role);
    const sn = H.sniffUnits(E, i => roles0[i]), fix = sn && sn.check(E.unitM); let um = E.unitM; if (fix) um = fix.unitM; m = um || 0.001; }
  const tRead = Date.now() - t0;
  const layerInfo = E.layers.map(l => l.id == null ? { role: 'ignore', std: '', why: '', via: [] } : H.parseLayer(l.name)); const roles = layerInfo.map(p => p.role);
  const geo = E.layers.length <= 1 || !roles.some(r => r === 'wall' || r === 'opening'); const roleOf = (i) => roles[i];
  // detect()
  let isWall, softSeg = null, patt = null;
  if (geo) { isWall = H.detectWallsGeometry(E, m, { roleOf: E.layers.length > 1 ? roleOf : null }); for (let i = 0; i < isWall.length; i++) if (roles[E.segLayer[i]] === 'obstruction') isWall[i] = 0; }
  else isWall = Uint8Array.from(E.segLayer, l => roles[l] === 'wall' || roles[l] === 'window' || roles[l] === 'opening' ? 1 : 0);
  if (!geo) { const pl = new Set(); layerInfo.forEach((p, i) => { if (p && p.pairsOnly && roles[i] === 'wall') pl.add(i); });
    if (pl.size) { const pairs = H.detectWallsGeometry(E, m, { roleOf: (l) => pl.has(l) ? 'wall' : 'ignore', thick: 1e9, minT: 0.085, maxT: 0.3 }); const L = E.segLayer;
      let kept = 0, dropped = 0; softSeg = new Uint8Array(isWall.length); for (let i = 0; i < isWall.length; i++) if (pl.has(L[i])) { if (pairs[i]) { kept++; softSeg[i] = 1; } else { isWall[i] = 0; dropped++; } }
      patt = { layers: pl.size, kept, dropped }; } }
  const doors = H.detectDoors(E, m, roleOf, geo);
  if (!geo) for (const d of H.detectDoorClusters(E, m, roleOf)) if (!doors.some(e => Math.hypot(e.hx - d.hx, e.hy - d.hy) * m < 0.15)) doors.push(d);
  let crop = H.autoCrop(E, isWall, m, 15); const tDetect = Date.now() - t0 - tRead;
  let nw = 0; for (const v of isWall) nw += v;
  const r3 = (v) => Math.round(v * 1000) / 1000;
  const hinges = doors.map(d => [r3(d.hx * m), r3(d.hy * m)]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const out = { file: f.split('/').pop(), segs: E.segs.length / 4, layers: E.layers.length, curves: (E.curveL || E.curves).length, polys: (E.polyL || E.polys).length, ents: E.entType.length, blocks: E.blockNames.length, origin: E.origin, unit: m, geo, wallSegs: nw, doors: doors.length, hinges, patt, crop: crop && crop.map(v => r3(v)) };
  // Detect furniture (optional) and updateObs() with the "loose also blocks" box unticked
  let obsSeg = null, looseSeg = null;
  if (furn) { E.layers.forEach((l, i) => { if (!i) return; const base = (layerInfo[i] && layerInfo[i].base) || l.name;
      if (NOT_FURN.test(base) || ['wall', 'door', 'window', 'opening'].includes(roles[i])) return;
      const role = FIXED_LAYER.test(base) ? 'obstruction' : LOOSE_LAYER.test(base) ? 'loose' : null; if (!role || roles[i] === role) return; roles[i] = role; });
    if (E.entStart) { const es = E.entStart, eb = E.entBlock, bn = E.blockNames.map(n => n.replace(/ \{\*U[0-9A-F]+\}$/, ''));
    const kind = bn.map(n => NOT_FURN.test(n) ? 0 : FIXED_BLOCK.test(n) ? 1 : LOOSE_BLOCK.test(n) ? 2 : 0);
    for (let e = 0; e + 1 < es.length; e++) { const b = eb[e]; if (b < 0 || !kind[b] || es[e] === es[e + 1]) continue;
      const arr = kind[b] === 1 ? (obsSeg || (obsSeg = new Uint8Array(E.segLayer.length))) : (looseSeg || (looseSeg = new Uint8Array(E.segLayer.length)));
      for (let i = es[e]; i < es[e + 1]; i++) arr[i] = 1; } } }
  const L = E.segLayer, hard = (l) => roles[l] === 'wall' || roles[l] === 'door' || roles[l] === 'window' || roles[l] === 'opening';
  let anyO = !!obsSeg; for (let i = 0; i < roles.length; i++) if (roles[i] === 'obstruction') anyO = true;
  const isObs = anyO ? Uint8Array.from(L, (l, i) => (roles[l] === 'obstruction' || (!hard(l) && (obsSeg && obsSeg[i]))) ? 1 : 0) : null;
  let nObs = 0; if (isObs) for (const v of isObs) nObs += v; out.obsSegs = nObs;
  // run() with one appliance (60 m hose, 10 m stream, 0.2 m grid asked)
  if (crop) {
    const src = [{ type: 'appliance', x: (crop[0] + crop[2]) / 2, y: crop[1] + 3 / m }];
    const inCrop = (c, x, y) => (x >= c[0] && x <= c[2] && y >= c[1] && y <= c[3]);
    const cropAroundSources = () => { const reach = (60 + 15) / m, r2 = reach * reach, S = E.segs;
      const near = Uint8Array.from(isWall, (w, i) => { if (!w) return 0; const x = (S[4*i] + S[4*i+2]) / 2, y = (S[4*i+1] + S[4*i+3]) / 2; for (const s of src) if ((s.x - x) ** 2 + (s.y - y) ** 2 < r2) return 1; return 0; });
      let c = H.autoCrop(E, near, m, 15); if (!c) return null; const mg = 15 / m;
      for (const s of src) c = [Math.min(c[0], s.x - mg), Math.min(c[1], s.y - mg), Math.max(c[2], s.x + mg), Math.max(c[3], s.y + mg)]; return c; };
    const run = (retried) => { const t1 = Date.now();
      let cell = 0.2; const c = crop, area = (c[2]-c[0]) * (c[3]-c[1]) * m * m; while (area / (cell * cell) > 2.5e6) cell = Math.round((cell + 0.1) * 10) / 10;
      const g = H.buildGrid(c, m, cell), S = E.segs;
      const sel = Uint8Array.from(isWall, (w, i) => w && (inCrop(c, S[4*i], S[4*i+1]) || inCrop(c, S[4*i+2], S[4*i+3])) ? 1 : 0);
      H.rasterise(g, E, sel, doors, { walls: [], openings: [] });
      const inside = H.insideMask(g, 1.0); let obsInfo = null;
      if (isObs) { const selO = Uint8Array.from(isObs, (w, i) => w && (inCrop(c, S[4*i], S[4*i+1]) || inCrop(c, S[4*i+2], S[4*i+3])) ? 1 : 0); obsInfo = H.addObstructions(g, E, selO, inside); }
      const soft = new Uint8Array(g.W * g.H); if (softSeg) for (let i = 0; i < softSeg.length; i++) if (softSeg[i] && sel[i]) H.rasterLine(g, soft, S[4*i], S[4*i+1], S[4*i+2], S[4*i+3], 1);
      const pocket = H.dropSoftPockets(g, inside, soft);
      const res = H.evaluate(g, src.map(s => ({ x: s.x, y: s.y, len: 60 })), 10, inside);
      if (res.insideArea < 1 && !retried) { const c2 = cropAroundSources();
        if (c2 && (Math.abs(c2[0] - crop[0]) + Math.abs(c2[2] - crop[2]) + Math.abs(c2[1] - crop[1]) + Math.abs(c2[3] - crop[3])) * m > 1) { crop = c2; out.recropped = true; return run(true); } }
      let ck = 0, nIn = 0; for (let k = 0; k < g.W * g.H; k++) { if (inside[k]) { nIn++; ck = (ck * 31 + k * (res.cov[k] + 1)) % 1000000007; } }
      const fails = res.rooms.filter(o => !o.pass).length;
      const walk = H.hoseDistance(g, [{ x: src[0].x, y: src[0].y }], 400); let reach = 0; for (const v of walk) if (isFinite(v)) reach++;
      out.cov = { W: g.W, H: g.H, cell, insideArea: +res.insideArea.toFixed(4), coveredArea: +res.coveredArea.toFixed(4), pct: res.insideArea ? Math.round(100 * res.coveredArea / res.insideArea) : 0, rooms: res.rooms.length, fails, insideCells: nIn, checksum: ck, obs: obsInfo && { segs: obsInfo.segs, cells: obsInfo.cells, droppedM2: +obsInfo.droppedM2.toFixed(4) }, pocket: { tinyN: pocket.tinyN, furnN: pocket.furnN, tinyM2: +pocket.tinyM2.toFixed(4), furnM2: +pocket.furnM2.toFixed(4) }, walkReach: reach, ms: Date.now() - t1 };
    };
    run(false); out.cropUsed = crop.map(v => r3(v)); }
  out.ms = { read: tRead, detect: tDetect };
  console.log(JSON.stringify(out));
}
