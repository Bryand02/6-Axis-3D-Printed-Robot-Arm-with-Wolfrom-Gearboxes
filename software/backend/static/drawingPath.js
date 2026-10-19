// Del pizarron al brazo: convierte trazos dibujados (coordenadas 0..1 del pizarron) en una lista de
// posiciones {x, y, z} en mm para el lapiz. Logica pura (sin DOM) para poder probarla sin mover nada.
//
// El pizarron es un rectangulo de w x h mm centrado en (cx, cy); derecha = +X y arriba = +Y: asi el
// texto se lee derecho mirando el brazo de frente (desde el lado de la pinza hacia la base). El lapiz baja a z0 (la superficie, fijada por el usuario) solo
// mientras dibuja; entre trazos sube `lift` mm y viaja en el aire.

const DRAW_STEP_MM = 3;     // separacion maxima entre posiciones consecutivas al dibujar (que la linea salga recta)
const TRAVEL_STEP_MM = 8;   // idem al viajar en el aire
const LIFT_STEP_MM = 5;     // idem al subir/bajar el lapiz
const SIMPLIFY_TOL_MM = 0.4;

function dist(a, b) {
  return Math.hypot(a.x - b.x, a.y - b.y, (a.z ?? 0) - (b.z ?? 0));
}

// Ramer-Douglas-Peucker: quita puntos que no cambian el dibujo (el trackpad manda muchisimos).
export function simplify(pts, tol) {
  if (pts.length < 3) return pts.slice();
  const keep = new Array(pts.length).fill(false);
  keep[0] = keep[pts.length - 1] = true;
  const stack = [[0, pts.length - 1]];
  while (stack.length) {
    const [a, b] = stack.pop();
    let maxD = 0, idx = -1;
    const dx = pts[b].x - pts[a].x, dy = pts[b].y - pts[a].y;
    const len = Math.hypot(dx, dy);
    for (let i = a + 1; i < b; i++) {
      const d = len < 1e-9
        ? Math.hypot(pts[i].x - pts[a].x, pts[i].y - pts[a].y)
        : Math.abs(dx * (pts[a].y - pts[i].y) - (pts[a].x - pts[i].x) * dy) / len;
      if (d > maxD) { maxD = d; idx = i; }
    }
    if (maxD > tol && idx > 0) {
      keep[idx] = true;
      stack.push([a, idx], [idx, b]);
    }
  }
  return pts.filter((_, i) => keep[i]);
}

// Agrega puntos intermedios para que ningun tramo pase de `step` mm.
function densify(pts, step) {
  const out = [pts[0]];
  for (let i = 1; i < pts.length; i++) {
    const a = pts[i - 1], b = pts[i];
    const n = Math.max(1, Math.ceil(dist(a, b) / step));
    for (let k = 1; k <= n; k++) {
      const t = k / n;
      out.push({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t, z: (a.z ?? 0) + ((b.z ?? 0) - (a.z ?? 0)) * t });
    }
  }
  return out;
}

/**
 * strokes: [[{x, y}, ...], ...] con x, y en 0..1 (y hacia abajo, como el trackpad y el canvas).
 * cfg: { cx, cy, w, h, z0, lift }. Devuelve [{x, y, z, pen}] (pen = true mientras dibuja).
 * El primer punto es el aire sobre el inicio del primer trazo (el brazo llega ahi desde donde este).
 */
export function strokesToTargets(strokes, cfg) {
  const { cx, cy, w, h, z0, lift, rot = 0 } = cfg;
  // Derecha del pizarron = +X y arriba = +Y (se lee derecho con la camara de frente al brazo), rotado `rot`
  // radianes sobre el centro: el mismo brazo puede quedar montado mirando hacia distintos lados de la mesa,
  // asi que en vez de asumir una unica orientacion se deja que el usuario gire el pizarron hasta que calce con
  // como ve la hoja de verdad (ver el control "Girar" en la pestaña Dibujo).
  const cosr = Math.cos(rot), sinr = Math.sin(rot);
  const toMm = (p) => {
    const dx = (p.x - 0.5) * w, dy = -(p.y - 0.5) * h;
    return { x: cx + dx * cosr - dy * sinr, y: cy + dx * sinr + dy * cosr };
  };
  const out = [];
  const push = (pts, pen) => pts.forEach((p) => out.push({ x: p.x, y: p.y, z: p.z, pen }));
  let air = null; // ultimo punto en el aire (sobre el final del trazo anterior)

  for (const stroke of strokes) {
    if (!stroke || stroke.length < 2) continue;
    const mm = simplify(stroke.map(toMm), SIMPLIFY_TOL_MM);
    if (mm.length < 2) continue;
    const start = mm[0], end = mm[mm.length - 1];
    const above = (p) => ({ x: p.x, y: p.y, z: z0 + lift });
    if (air) push(densify([air, above(start)], TRAVEL_STEP_MM).slice(1), false);
    else push([above(start)], false);
    // bajar el lapiz
    push(densify([above(start), { x: start.x, y: start.y, z: z0 }], LIFT_STEP_MM).slice(1), true);
    // trazo
    push(densify(mm.map((p) => ({ x: p.x, y: p.y, z: z0 })), DRAW_STEP_MM).slice(1), true);
    // subir el lapiz
    push(densify([{ x: end.x, y: end.y, z: z0 }, above(end)], LIFT_STEP_MM).slice(1), false);
    air = above(end);
  }
  return out;
}

/**
 * Recorrido del borde del area (como el "frame" de una CNC): las 4 esquinas y de vuelta a la primera,
 * con el lapiz levantado `lift` mm sobre la superficie, sin marcar. Mismo formato que strokesToTargets.
 */
export function frameTargets(cfg) {
  const { cx, cy, w, h, z0, lift, rot = 0 } = cfg;
  const cosr = Math.cos(rot), sinr = Math.sin(rot);
  const at = (u, v) => {
    const dx = (u - 0.5) * w, dy = -(v - 0.5) * h;
    return { x: cx + dx * cosr - dy * sinr, y: cy + dx * sinr + dy * cosr, z: z0 + lift };
  };
  const corners = [at(0, 0), at(1, 0), at(1, 1), at(0, 1), at(0, 0)];
  const out = [{ ...corners[0], pen: false }];
  densify(corners, TRAVEL_STEP_MM).slice(1).forEach((p) => out.push({ x: p.x, y: p.y, z: p.z, pen: false }));
  return out;
}
