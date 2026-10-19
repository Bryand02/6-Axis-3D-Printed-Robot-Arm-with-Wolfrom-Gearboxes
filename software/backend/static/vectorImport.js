// Importar dibujos vectoriales (SVG y DXF) al pizarron. Logica pura, sin DOM (se prueba con node): lee el archivo, lo
// convierte en polilineas [[x, y], ...] y las ajusta al pizarron como trazos normalizados (0..1, y hacia abajo), que es
// lo que ya entiende el resto del dibujo (strokesToTargets, vista previa naranja, trazo verde).
//
// SVG: path (M L H V C S Q T A Z, absolutos y relativos), rect (con esquinas redondeadas), circle, ellipse, line, polyline,
//      polygon, g/use con transform. Los textos no se importan (hay que convertirlos a trazados).
// DXF (ASCII): LINE, LWPOLYLINE y POLYLINE (con bulge = arcos), CIRCLE, ARC, ELLIPSE, SPLINE, INSERT (bloques).
//      Se ignora todo lo que no sea geometria de lineas (TEXT, HATCH, DIMENSION...), y se avisa.
import { simplify } from "./drawingPath.js?v=4";

// ---------------------------------------------------------------- matrices 2D afines [a, b, c, d, e, f]
const IDENT = [1, 0, 0, 1, 0, 0];
function mul(m, n) { // m * n (se aplica primero n)
  return [
    m[0] * n[0] + m[2] * n[1], m[1] * n[0] + m[3] * n[1],
    m[0] * n[2] + m[2] * n[3], m[1] * n[2] + m[3] * n[3],
    m[0] * n[4] + m[2] * n[5] + m[4], m[1] * n[4] + m[3] * n[5] + m[5],
  ];
}
const apply = (m, p) => [m[0] * p[0] + m[2] * p[1] + m[4], m[1] * p[0] + m[3] * p[1] + m[5]];

// ---------------------------------------------------------------- SVG
// Mini lector de XML (suficiente para SVG): elementos, atributos, texto ignorado, comentarios/CDATA/doctype saltados.
function parseXml(text) {
  const root = { name: "#root", attrs: {}, children: [] };
  const stack = [root];
  const re = /<!--[\s\S]*?-->|<!\[CDATA\[[\s\S]*?\]\]>|<\?[\s\S]*?\?>|<!DOCTYPE[^[>]*(\[[\s\S]*?\])?\s*>|<\/([^\s>]+)\s*>|<([^\s/>!?]+)((?:\s+[^\s=/>]+\s*=\s*(?:"[^"]*"|'[^']*'))*)\s*(\/?)>/g;
  let m;
  while ((m = re.exec(text))) {
    if (m[2]) { // cierre
      if (stack.length > 1) stack.pop();
    } else if (m[3]) { // apertura (o autocierre)
      const attrs = {};
      const ar = /([^\s=/>]+)\s*=\s*(?:"([^"]*)"|'([^']*)')/g;
      let a;
      while ((a = ar.exec(m[4] || ""))) attrs[a[1]] = a[2] !== undefined ? a[2] : a[3];
      const el = { name: m[3].replace(/^.*:/, ""), attrs, children: [] };
      stack[stack.length - 1].children.push(el);
      if (!m[5]) stack.push(el);
    }
  }
  return root;
}

function parseTransform(str) {
  let m = IDENT;
  if (!str) return m;
  const re = /(matrix|translate|scale|rotate|skewX|skewY)\s*\(([^)]*)\)/g;
  let t;
  while ((t = re.exec(str))) {
    const v = t[2].split(/[\s,]+/).filter(Boolean).map(Number);
    let n = IDENT;
    if (t[1] === "matrix" && v.length >= 6) n = v.slice(0, 6);
    else if (t[1] === "translate") n = [1, 0, 0, 1, v[0] || 0, v[1] || 0];
    else if (t[1] === "scale") n = [v[0] ?? 1, 0, 0, v[1] ?? v[0] ?? 1, 0, 0];
    else if (t[1] === "rotate") {
      const a = ((v[0] || 0) * Math.PI) / 180, c = Math.cos(a), s = Math.sin(a);
      const r = [c, s, -s, c, 0, 0];
      n = v.length >= 3 ? mul(mul([1, 0, 0, 1, v[1], v[2]], r), [1, 0, 0, 1, -v[1], -v[2]]) : r;
    } else if (t[1] === "skewX") n = [1, 0, Math.tan(((v[0] || 0) * Math.PI) / 180), 1, 0, 0];
    else if (t[1] === "skewY") n = [1, Math.tan(((v[0] || 0) * Math.PI) / 180), 0, 1, 0, 0];
    m = mul(m, n);
  }
  return m;
}

// Arco SVG (parametrizacion por extremos) -> puntos. Devuelve los puntos DESPUES del inicio.
function svgArc(x1, y1, rx, ry, phiDeg, fa, fs, x2, y2) {
  if (rx === 0 || ry === 0 || (x1 === x2 && y1 === y2)) return [[x2, y2]];
  rx = Math.abs(rx); ry = Math.abs(ry);
  const phi = (phiDeg * Math.PI) / 180, cp = Math.cos(phi), sp = Math.sin(phi);
  const dx = (x1 - x2) / 2, dy = (y1 - y2) / 2;
  const x1p = cp * dx + sp * dy, y1p = -sp * dx + cp * dy;
  const lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
  if (lam > 1) { const s = Math.sqrt(lam); rx *= s; ry *= s; }
  const num = rx * rx * ry * ry - rx * rx * y1p * y1p - ry * ry * x1p * x1p;
  const den = rx * rx * y1p * y1p + ry * ry * x1p * x1p;
  const co = (fa === fs ? -1 : 1) * Math.sqrt(Math.max(0, num / den));
  const cxp = (co * rx * y1p) / ry, cyp = (-co * ry * x1p) / rx;
  const cx = cp * cxp - sp * cyp + (x1 + x2) / 2, cy = sp * cxp + cp * cyp + (y1 + y2) / 2;
  const ang = (ux, uy, vx, vy) => Math.atan2(ux * vy - uy * vx, ux * vx + uy * vy);
  const th1 = ang(1, 0, (x1p - cxp) / rx, (y1p - cyp) / ry);
  let dth = ang((x1p - cxp) / rx, (y1p - cyp) / ry, (-x1p - cxp) / rx, (-y1p - cyp) / ry);
  if (!fs && dth > 0) dth -= 2 * Math.PI;
  else if (fs && dth < 0) dth += 2 * Math.PI;
  const n = Math.max(4, Math.ceil(Math.abs(dth) / (Math.PI / 36)));
  const pts = [];
  for (let k = 1; k <= n; k++) {
    const t = th1 + (dth * k) / n;
    pts.push([cx + rx * Math.cos(t) * cp - ry * Math.sin(t) * sp, cy + rx * Math.cos(t) * sp + ry * Math.sin(t) * cp]);
  }
  pts[pts.length - 1] = [x2, y2];
  return pts;
}

const BEZ_STEPS = 24;
function cubic(p0, p1, p2, p3) {
  const out = [];
  for (let k = 1; k <= BEZ_STEPS; k++) {
    const t = k / BEZ_STEPS, u = 1 - t;
    out.push([
      u * u * u * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t * t * t * p3[0],
      u * u * u * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t * t * t * p3[1],
    ]);
  }
  return out;
}
function quad(p0, p1, p2) {
  const out = [];
  for (let k = 1; k <= BEZ_STEPS; k++) {
    const t = k / BEZ_STEPS, u = 1 - t;
    out.push([u * u * p0[0] + 2 * u * t * p1[0] + t * t * p2[0], u * u * p0[1] + 2 * u * t * p1[1] + t * t * p2[1]]);
  }
  return out;
}

// "d" de un <path> -> lista de subtrazados (cada uno lista de puntos, sin transformar)
export function pathToPolylines(d) {
  const tokens = (d || "").match(/[MmLlHhVvCcSsQqTtAaZz]|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?/g) || [];
  const subs = [];
  let cur = null, cx = 0, cy = 0, sx = 0, sy = 0, cmd = "", lastC = null, lastQ = null, i = 0;
  const num = () => Number(tokens[i++]);
  const flag = () => { // los flags de arco pueden venir pegados ("a1 1 0 01.5 2")
    const t = tokens[i];
    if (t.length > 1 && /^[01]/.test(t)) { tokens[i] = t.slice(1); return Number(t[0]); }
    i++; return Number(t);
  };
  const isNum = (t) => t !== undefined && !/^[A-Za-z]$/.test(t);
  const start = (x, y) => { cur = [[x, y]]; subs.push(cur); cx = sx = x; cy = sy = y; };
  while (i < tokens.length) {
    if (!isNum(tokens[i])) cmd = tokens[i++];
    else if (cmd === "M") cmd = "L"; else if (cmd === "m") cmd = "l";
    else if (!cmd) { i++; continue; }
    const rel = cmd === cmd.toLowerCase();
    const C = cmd.toUpperCase();
    if (C === "Z") {
      if (cur) { cur.push([sx, sy]); cx = sx; cy = sy; cur = null; }
      lastC = lastQ = null;
      continue;
    }
    if (C === "M") {
      const x = num() + (rel ? cx : 0), y = num() + (rel ? cy : 0);
      start(x, y);
      lastC = lastQ = null;
      continue;
    }
    if (!cur) start(cx, cy); // comando de dibujo despues de Z sin M
    if (C === "L") { const x = num() + (rel ? cx : 0), y = num() + (rel ? cy : 0); cur.push([x, y]); cx = x; cy = y; lastC = lastQ = null; }
    else if (C === "H") { const x = num() + (rel ? cx : 0); cur.push([x, cy]); cx = x; lastC = lastQ = null; }
    else if (C === "V") { const y = num() + (rel ? cy : 0); cur.push([cx, y]); cy = y; lastC = lastQ = null; }
    else if (C === "C" || C === "S") {
      let x1, y1;
      if (C === "C") { x1 = num() + (rel ? cx : 0); y1 = num() + (rel ? cy : 0); }
      else if (lastC) { x1 = 2 * cx - lastC[0]; y1 = 2 * cy - lastC[1]; } else { x1 = cx; y1 = cy; }
      const x2 = num() + (rel ? cx : 0), y2 = num() + (rel ? cy : 0);
      const x = num() + (rel ? cx : 0), y = num() + (rel ? cy : 0);
      cur.push(...cubic([cx, cy], [x1, y1], [x2, y2], [x, y]));
      lastC = [x2, y2]; lastQ = null; cx = x; cy = y;
    } else if (C === "Q" || C === "T") {
      let x1, y1;
      if (C === "Q") { x1 = num() + (rel ? cx : 0); y1 = num() + (rel ? cy : 0); }
      else if (lastQ) { x1 = 2 * cx - lastQ[0]; y1 = 2 * cy - lastQ[1]; } else { x1 = cx; y1 = cy; }
      const x = num() + (rel ? cx : 0), y = num() + (rel ? cy : 0);
      cur.push(...quad([cx, cy], [x1, y1], [x, y]));
      lastQ = [x1, y1]; lastC = null; cx = x; cy = y;
    } else if (C === "A") {
      const rx = num(), ry = num(), rot = num(), fa = flag(), fs = flag();
      const x = num() + (rel ? cx : 0), y = num() + (rel ? cy : 0);
      cur.push(...svgArc(cx, cy, rx, ry, rot, fa, fs, x, y));
      cx = x; cy = y; lastC = lastQ = null;
    } else { i++; }
  }
  return subs.filter((s) => s.length >= 2);
}

const SKIP = new Set(["defs", "clipPath", "mask", "symbol", "pattern", "marker", "style", "title", "desc", "metadata", "script", "linearGradient", "radialGradient", "filter"]);

export function parseSvg(text) {
  const root = parseXml(text);
  const polylines = [];
  const notes = [];
  const ids = new Map();
  const collect = (el) => { if (el.attrs.id) ids.set(el.attrs.id, el); el.children.forEach(collect); };
  collect(root);
  let texts = 0;
  const num = (v, d = 0) => { const n = parseFloat(v); return Number.isFinite(n) ? n : d; };
  const emit = (pts, m) => { if (pts.length >= 2) polylines.push(pts.map((p) => apply(m, p))); };
  const hidden = (el) => /display\s*:\s*none/.test(el.attrs.style || "") || el.attrs.display === "none";

  const walk = (el, m, depth) => {
    if (depth > 40 || hidden(el)) return;
    const name = el.name;
    if (SKIP.has(name)) return;
    const mm = mul(m, parseTransform(el.attrs.transform));
    const a = el.attrs;
    if (name === "path") pathToPolylines(a.d).forEach((s) => emit(s, mm));
    else if (name === "line") emit([[num(a.x1), num(a.y1)], [num(a.x2), num(a.y2)]], mm);
    else if (name === "polyline" || name === "polygon") {
      const v = (a.points || "").split(/[\s,]+/).filter(Boolean).map(Number);
      const pts = [];
      for (let k = 0; k + 1 < v.length; k += 2) pts.push([v[k], v[k + 1]]);
      if (name === "polygon" && pts.length) pts.push(pts[0]);
      emit(pts, mm);
    } else if (name === "rect") {
      const x = num(a.x), y = num(a.y), w = num(a.width), h = num(a.height);
      let rx = num(a.rx, NaN), ry = num(a.ry, NaN);
      if (Number.isNaN(rx) && Number.isNaN(ry)) { rx = ry = 0; } else if (Number.isNaN(rx)) rx = ry; else if (Number.isNaN(ry)) ry = rx;
      rx = Math.min(rx, w / 2); ry = Math.min(ry, h / 2);
      if (w > 0 && h > 0) {
        const d = rx > 0 && ry > 0
          ? `M${x + rx},${y} H${x + w - rx} A${rx},${ry} 0 0 1 ${x + w},${y + ry} V${y + h - ry} A${rx},${ry} 0 0 1 ${x + w - rx},${y + h} H${x + rx} A${rx},${ry} 0 0 1 ${x},${y + h - ry} V${y + ry} A${rx},${ry} 0 0 1 ${x + rx},${y} Z`
          : `M${x},${y} H${x + w} V${y + h} H${x} Z`;
        pathToPolylines(d).forEach((s) => emit(s, mm));
      }
    } else if (name === "circle" || name === "ellipse") {
      const cx = num(a.cx), cy = num(a.cy);
      const rx = name === "circle" ? num(a.r) : num(a.rx), ry = name === "circle" ? num(a.r) : num(a.ry);
      if (rx > 0 && ry > 0) {
        const pts = [];
        for (let k = 0; k <= 72; k++) { const t = (k / 72) * 2 * Math.PI; pts.push([cx + rx * Math.cos(t), cy + ry * Math.sin(t)]); }
        emit(pts, mm);
      }
    } else if (name === "text" || name === "tspan") {
      texts++;
      return;
    } else if (name === "use") {
      const ref = (a.href || a["xlink:href"] || "").replace(/^#/, "");
      const target = ids.get(ref);
      if (target) walk(target, mul(mm, [1, 0, 0, 1, num(a.x), num(a.y)]), depth + 1);
      return;
    }
    if (name === "svg" || name === "g" || name === "a" || name === "switch" || name === "#root") el.children.forEach((c) => walk(c, mm, depth + 1));
  };
  walk(root, IDENT, 0);
  if (texts) notes.push(`${texts} texto(s) SVG no se importan: convertilos a trazados`);
  return { polylines, notes, yUp: false };
}

// ---------------------------------------------------------------- DXF
function readDxfPairs(text) {
  const lines = text.split(/\r\n|\n|\r/);
  const pairs = [];
  for (let i = 0; i + 1 < lines.length; i += 2) {
    const code = parseInt(lines[i].trim(), 10);
    if (Number.isNaN(code)) continue;
    pairs.push([code, lines[i + 1].trim()]);
  }
  return pairs;
}

// Agrupa los pares en entidades: {type, p: [[code, value], ...]}, por seccion.
function dxfSections(pairs) {
  const sections = {};
  let sec = null, ent = null;
  for (let i = 0; i < pairs.length; i++) {
    const [c, v] = pairs[i];
    if (c === 0 && v === "SECTION") { const n = pairs[i + 1]; sec = n && n[0] === 2 ? n[1] : "?"; sections[sec] = []; ent = null; i++; continue; }
    if (c === 0 && v === "ENDSEC") { sec = null; ent = null; continue; }
    if (!sec) continue;
    if (c === 0) { ent = { type: v, p: [] }; sections[sec].push(ent); } else if (ent) ent.p.push([c, v]);
  }
  return sections;
}

const first = (e, code, d = 0) => { const f = e.p.find((q) => q[0] === code); return f ? parseFloat(f[1]) : d; };
const all = (e, code) => e.p.filter((q) => q[0] === code).map((q) => parseFloat(q[1]));

function arcPoints(cx, cy, r, a0, a1, ccw = true) {
  let sweep = ccw ? a1 - a0 : a0 - a1;
  while (sweep <= 0) sweep += 2 * Math.PI;
  if (sweep > 2 * Math.PI) sweep = 2 * Math.PI;
  const n = Math.max(6, Math.ceil(sweep / (Math.PI / 36)));
  const pts = [];
  for (let k = 0; k <= n; k++) { const t = a0 + (ccw ? 1 : -1) * (sweep * k) / n; pts.push([cx + r * Math.cos(t), cy + r * Math.sin(t)]); }
  return pts;
}

// tramo p1 -> p2 con bulge b (DXF): puntos DESPUES de p1
function bulgeSegment(p1, p2, b) {
  if (!b) return [p2];
  const theta = 4 * Math.atan(b);
  const dx = p2[0] - p1[0], dy = p2[1] - p1[1], c = Math.hypot(dx, dy);
  if (c < 1e-12) return [p2];
  const ux = dx / c, uy = dy / c, nx = -uy, ny = ux;
  const off = c / 2 / Math.tan(theta / 2);
  const mx = (p1[0] + p2[0]) / 2 + nx * off, my = (p1[1] + p2[1]) / 2 + ny * off;
  const r = Math.hypot(p1[0] - mx, p1[1] - my);
  const a0 = Math.atan2(p1[1] - my, p1[0] - mx);
  const n = Math.max(2, Math.ceil(Math.abs(theta) / (Math.PI / 36)));
  const pts = [];
  for (let k = 1; k <= n; k++) { const t = a0 + (theta * k) / n; pts.push([mx + r * Math.cos(t), my + r * Math.sin(t)]); }
  pts[pts.length - 1] = p2;
  return pts;
}

function bulgePolyline(verts, closed) {
  const out = [verts[0].slice(0, 2)];
  const n = verts.length;
  const last = closed ? n : n - 1;
  for (let i = 0; i < last; i++) {
    const a = verts[i], b = verts[(i + 1) % n];
    out.push(...bulgeSegment([a[0], a[1]], [b[0], b[1]], a[2] || 0));
  }
  return out;
}

// B-spline (De Boor) no racional
function splinePoints(deg, knots, ctrl) {
  const n = ctrl.length - 1;
  if (n < deg || knots.length < n + deg + 2) return ctrl.map((c) => [c[0], c[1]]);
  const t0 = knots[deg], t1 = knots[n + 1];
  const samples = Math.max(24, ctrl.length * 12);
  const pts = [];
  for (let s = 0; s <= samples; s++) {
    const t = Math.min(t0 + ((t1 - t0) * s) / samples, t1 - 1e-12 * (t1 - t0 || 1));
    let k = deg;
    while (k < n && t >= knots[k + 1]) k++;
    const d = [];
    for (let j = 0; j <= deg; j++) d.push([ctrl[j + k - deg][0], ctrl[j + k - deg][1]]);
    for (let r = 1; r <= deg; r++) {
      for (let j = deg; j >= r; j--) {
        const den = knots[j + 1 + k - r] - knots[j + k - deg];
        const al = den === 0 ? 0 : (t - knots[j + k - deg]) / den;
        d[j] = [(1 - al) * d[j - 1][0] + al * d[j][0], (1 - al) * d[j - 1][1] + al * d[j][1]];
      }
    }
    pts.push(d[deg]);
  }
  return pts;
}

export function parseDxf(text) {
  if (/^AutoCAD Binary DXF/.test(text)) throw new Error("DXF binario: guardalo como DXF ASCII");
  const sections = dxfSections(readDxfPairs(text));
  const ents = sections.ENTITIES;
  if (!ents) throw new Error("El DXF no tiene sección ENTITIES (¿es un DXF válido?)");
  // bloques
  const blocks = {};
  let cur = null;
  for (const e of sections.BLOCKS || []) {
    if (e.type === "BLOCK") { cur = { name: e.p.find((q) => q[0] === 2)?.[1], base: [first(e, 10), first(e, 20)], ents: [] }; if (cur.name) blocks[cur.name] = cur; }
    else if (e.type === "ENDBLK") cur = null;
    else if (cur) cur.ents.push(e);
  }
  const polylines = [];
  const unsupported = new Map();
  const emit = (pts, m) => { if (pts.length >= 2) polylines.push(pts.map((p) => apply(m, p))); };

  const handle = (list, m, depth) => {
    for (let i = 0; i < list.length; i++) {
      const e = list[i];
      const flipX = first(e, 230, 1) < 0; // extrusion -Z: el sistema del objeto esta espejado en X
      const fx = (pts) => (flipX ? pts.map((p) => [-p[0], p[1]]) : pts);
      switch (e.type) {
        case "LINE": emit([[first(e, 10), first(e, 20)], [first(e, 11), first(e, 21)]], m); break;
        case "LWPOLYLINE": {
          const xs = all(e, 10), ys = all(e, 20);
          // los bulge (42) vienen despues de cada vertice: se recorren los pares en orden
          const verts = [];
          let v = -1;
          for (const [c, val] of e.p) {
            if (c === 10) { v++; verts.push([parseFloat(val), 0, 0]); }
            else if (c === 20 && v >= 0) verts[v][1] = parseFloat(val);
            else if (c === 42 && v >= 0) verts[v][2] = parseFloat(val);
          }
          if (verts.length >= 2 && xs.length === ys.length) emit(fx(bulgePolyline(verts, (first(e, 70) & 1) === 1)), m);
          break;
        }
        case "POLYLINE": {
          const verts = [];
          const closed = (first(e, 70) & 1) === 1;
          const is3dMesh = (first(e, 70) & 16) || (first(e, 70) & 64);
          let j = i + 1;
          while (j < list.length && list[j].type === "VERTEX") {
            const ve = list[j];
            if (!(first(ve, 70) & 16)) verts.push([first(ve, 10), first(ve, 20), first(ve, 42)]);
            j++;
          }
          if (j < list.length && list[j].type === "SEQEND") j++;
          i = j - 1;
          if (!is3dMesh && verts.length >= 2) emit(bulgePolyline(verts, closed), m);
          break;
        }
        case "CIRCLE": {
          const r = first(e, 40);
          if (r > 0) emit(fx(arcPoints(first(e, 10), first(e, 20), r, 0, 2 * Math.PI)), m);
          break;
        }
        case "ARC": {
          const r = first(e, 40);
          if (r > 0) emit(fx(arcPoints(first(e, 10), first(e, 20), r, (first(e, 50) * Math.PI) / 180, (first(e, 51) * Math.PI) / 180)), m);
          break;
        }
        case "ELLIPSE": {
          const cx = first(e, 10), cy = first(e, 20), mx = first(e, 11), my = first(e, 21), ratio = first(e, 40, 1);
          const t0 = first(e, 41, 0), t1 = first(e, 42, 2 * Math.PI);
          let sweep = t1 - t0;
          while (sweep <= 0) sweep += 2 * Math.PI;
          const n = Math.max(12, Math.ceil(sweep / (Math.PI / 36)));
          const pts = [];
          for (let k = 0; k <= n; k++) {
            const t = t0 + (sweep * k) / n;
            pts.push([cx + mx * Math.cos(t) - my * ratio * Math.sin(t), cy + my * Math.cos(t) + mx * ratio * Math.sin(t)]);
          }
          emit(pts, m);
          break;
        }
        case "SPLINE": {
          const deg = first(e, 71, 3);
          const knots = all(e, 40);
          const cx = all(e, 10), cy = all(e, 20);
          const ctrl = cx.map((x, k) => [x, cy[k] ?? 0]);
          if (ctrl.length >= 2) emit(splinePoints(deg, knots, ctrl), m);
          else {
            const fxs = all(e, 11), fys = all(e, 21);
            emit(fxs.map((x, k) => [x, fys[k] ?? 0]), m);
          }
          break;
        }
        case "INSERT": {
          const b = blocks[e.p.find((q) => q[0] === 2)?.[1]];
          if (!b || depth > 6) break;
          const sx = first(e, 41, 1), sy = first(e, 42, 1), rot = (first(e, 50, 0) * Math.PI) / 180;
          const c = Math.cos(rot), s = Math.sin(rot);
          const ins = [sx * c, sx * s, -sy * s, sy * c, first(e, 10), first(e, 20)];
          const bm = mul(mul(m, ins), [1, 0, 0, 1, -b.base[0], -b.base[1]]);
          handle(b.ents, bm, depth + 1);
          break;
        }
        case "VERTEX": case "SEQEND": break;
        default: unsupported.set(e.type, (unsupported.get(e.type) || 0) + 1);
      }
    }
  };
  handle(ents, IDENT, 0);
  const notes = [];
  if (unsupported.size) notes.push(`No se importan: ${[...unsupported].map(([t, n]) => `${t}×${n}`).join(", ")}`);
  return { polylines, notes, yUp: true };
}

// ---------------------------------------------------------------- comun
// Une trazos que se tocan por los extremos, descarta los vacios y ordena para viajar poco entre trazos.
export function optimizePolylines(polylines, { tol, simplifyTol } = {}) {
  const pts = polylines.flat();
  if (!pts.length) return [];
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  const diag = Math.hypot(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)) || 1;
  const eps = tol ?? diag * 1e-5;
  let strokes = polylines.map((s) => s.map((p) => [p[0], p[1]]));
  const key = (p) => `${Math.round(p[0] / eps)},${Math.round(p[1] / eps)}`;
  // union por extremos coincidentes
  let merged = true;
  while (merged) {
    merged = false;
    const ends = new Map();
    strokes.forEach((s, idx) => {
      for (const which of [0, 1]) {
        const k = key(which === 0 ? s[0] : s[s.length - 1]);
        if (!ends.has(k)) ends.set(k, []);
        ends.get(k).push([idx, which]);
      }
    });
    const used = new Set();
    const next = [];
    for (let idx = 0; idx < strokes.length; idx++) {
      if (used.has(idx)) continue;
      let s = strokes[idx];
      used.add(idx);
      // extiende por el final mientras haya otro trazo que empiece/termine ahi
      for (;;) {
        const cands = (ends.get(key(s[s.length - 1])) || []).filter(([j]) => !used.has(j));
        if (!cands.length) break;
        const [j, which] = cands[0];
        used.add(j);
        const t = which === 0 ? strokes[j] : strokes[j].slice().reverse();
        s = s.concat(t.slice(1));
        merged = true;
      }
      next.push(s);
    }
    strokes = next;
  }
  strokes = strokes.filter((s) => {
    let len = 0;
    for (let i = 1; i < s.length; i++) len += Math.hypot(s[i][0] - s[i - 1][0], s[i][1] - s[i - 1][1]);
    return s.length >= 2 && len > eps * 2;
  });
  if (simplifyTol) {
    strokes = strokes.map((s) => simplify(s.map((p) => ({ x: p[0], y: p[1] })), simplifyTol).map((p) => [p.x, p.y])).filter((s) => s.length >= 2);
  }
  // orden: vecino mas cercano (puede invertir un trazo si empieza mas cerca por el final)
  const remaining = strokes.slice();
  const ordered = [];
  let pos = [Math.min(...xs), Math.min(...ys)];
  while (remaining.length) {
    let best = 0, bd = Infinity, rev = false;
    for (let i = 0; i < remaining.length; i++) {
      const s = remaining[i];
      const d0 = Math.hypot(s[0][0] - pos[0], s[0][1] - pos[1]);
      const d1 = Math.hypot(s[s.length - 1][0] - pos[0], s[s.length - 1][1] - pos[1]);
      if (d0 < bd) { bd = d0; best = i; rev = false; }
      if (d1 < bd) { bd = d1; best = i; rev = true; }
    }
    let s = remaining.splice(best, 1)[0];
    if (rev) s = s.slice().reverse();
    ordered.push(s);
    pos = s[s.length - 1];
  }
  return ordered;
}

/**
 * polylines: [[ [x,y], ... ], ...] en unidades del archivo. yUp: true si la y del archivo crece hacia arriba (DXF).
 * board: { w, h } en mm (el pizarron). widthMm: ancho del dibujo (mm); si es 0/null se ajusta al pizarron (95 %).
 * Devuelve { strokes: [[{x, y}, ...]] normalizados 0..1 (y hacia abajo), sizeMm: {w, h}, points, fits }.
 */
export function fitToBoard(polylines, { yUp, board, widthMm, margin = 0.95 }) {
  const strokesIn = polylines.filter((s) => s.length >= 2);
  if (!strokesIn.length) throw new Error("El archivo no tiene líneas para dibujar");
  const flat = strokesIn.flat().map((p) => [p[0], yUp ? -p[1] : p[1]]);
  const minX = Math.min(...flat.map((p) => p[0])), maxX = Math.max(...flat.map((p) => p[0]));
  const minY = Math.min(...flat.map((p) => p[1])), maxY = Math.max(...flat.map((p) => p[1]));
  const bw = Math.max(maxX - minX, 1e-9), bh = Math.max(maxY - minY, 1e-9);
  let s;
  if (widthMm && widthMm > 0) s = widthMm / bw;
  else s = Math.min((board.w * margin) / bw, (board.h * margin) / bh);
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  const strokes = strokesIn.map((st) => st.map((p) => ({
    x: 0.5 + ((p[0] - cx) * s) / board.w,
    y: 0.5 + (((yUp ? -p[1] : p[1]) - cy) * s) / board.h,
  })));
  const sizeMm = { w: bw * s, h: bh * s };
  return { strokes, sizeMm, scale: s, points: strokes.reduce((a, st) => a + st.length, 0), fits: sizeMm.w <= board.w + 1e-6 && sizeMm.h <= board.h + 1e-6 };
}

// Punto de entrada: texto del archivo + nombre -> trazos listos para el pizarron.
export function importVector(text, name, { board, widthMm } = {}) {
  const isSvg = /\.svg$/i.test(name || "") || /^\s*(<\?xml|<svg|<!DOCTYPE svg)/i.test(text);
  const parsed = isSvg ? parseSvg(text) : parseDxf(text);
  if (!parsed.polylines.length) throw new Error(`No se encontraron líneas para dibujar${parsed.notes.length ? ` (${parsed.notes.join("; ")})` : ""}`);
  // ajuste primero (en mm) para conocer los mm por unidad del archivo y poder simplificar con una tolerancia en mm
  const fit0 = fitToBoard(parsed.polylines, { yUp: parsed.yUp, board, widthMm });
  const opt = optimizePolylines(parsed.polylines, { simplifyTol: 0.25 / fit0.scale });
  const fit = fitToBoard(opt, { yUp: parsed.yUp, board, widthMm });
  return { ...fit, notes: parsed.notes, kind: isSvg ? "SVG" : "DXF", strokeCount: fit.strokes.length };
}
