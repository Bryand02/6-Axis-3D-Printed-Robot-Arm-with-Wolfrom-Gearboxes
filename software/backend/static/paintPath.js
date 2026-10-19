// Recorrido de cobertura para Rodillo y Aerógrafo (pestaña Pintura): franjas paralelas en zigzag que cubren un área
// rectangular w×h, en vez de trazos dibujados a mano. Mismo formato de salida que drawingPath.js (strokesToTargets):
// [{x, y, z, pen}] en coordenadas LOCALES del pizarrón/plano (x a la derecha, y hacia arriba, z = altura sobre la
// superficie), para que runDrawingTargets (app.js) los use igual que un dibujo.
const TRAVEL_STEP_MM = 8; // separacion maxima entre posiciones consecutivas al viajar en el aire
const LIFT_STEP_MM = 5;   // idem al subir/bajar la herramienta

function dist(a, b) {
  return Math.hypot(a.x - b.x, a.y - b.y, (a.z ?? 0) - (b.z ?? 0));
}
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
 * cfg: { w, h (mm, tamaño del área), stripe (mm, ancho de cada pasada: rodillo real * (1 - traslape), o el ancho de
 * salida de la boquilla), z0 (altura de contacto/trabajo: 0 = tocando, o la distancia de la boquilla), lift (mm, cuanto
 * se levanta entre pasadas), axis: "v" (franjas verticales, recorre el ancho) | "h" (franjas horizontales, recorre el
 * alto), corner: "tl"|"tr"|"bl"|"br" (esquina donde arranca = donde está la recarga), margin (mm, borde sin pintar) }.
 * Devuelve { targets: [{x,y,z,pen}], stripes: numero de franjas, coverageMm: cuanto ancho/alto cubren en total }.
 */
export function rasterFill(cfg) {
  const { w, h, z0 = 0, lift = 25, axis = "v", corner = "tl", margin = 0 } = cfg;
  const stripe = Math.max(1, cfg.stripe || 50);
  const hw = w / 2 - margin, hh = h / 2 - margin;
  const signX = corner === "tr" || corner === "br" ? -1 : 1; // arranca del lado derecho si la recarga esta a la derecha
  const signY = corner === "bl" || corner === "br" ? -1 : 1; // arranca de abajo si la recarga esta abajo
  // Franjas verticales: cada franja va de arriba a abajo (o al reves, alternando), separadas en X; horizontales: al reves.
  const span = axis === "v" ? 2 * hh : 2 * hw;
  const perp = axis === "v" ? 2 * hw : 2 * hh;
  const n = Math.max(1, Math.ceil(perp / stripe) + 1);
  const step = n > 1 ? perp / (n - 1) : 0;
  const targets = [];
  const push = (pts, pen) => pts.forEach((p) => targets.push({ x: p.x, y: p.y, z: p.z, pen }));
  const above = (p) => ({ x: p.x, y: p.y, z: z0 + lift });
  let air = null;
  for (let i = 0; i < n; i++) {
    const p = -perp / 2 + i * step; // posicion de esta franja a lo largo del eje perpendicular, desde el centro
    const goingForward = i % 2 === 0; // zigzag: alterna el sentido para no viajar de vuelta al inicio en cada franja
    const s0 = goingForward ? -span / 2 : span / 2;
    const s1 = goingForward ? span / 2 : -span / 2;
    const at = (perpVal, spanVal) => {
      const x = axis === "v" ? perpVal * signX : spanVal * signX;
      const y = axis === "v" ? spanVal * signY : perpVal * signY;
      return { x, y, z: z0 };
    };
    const start = at(p, s0), end = at(p, s1);
    if (air) push(densify([air, above(start)], TRAVEL_STEP_MM).slice(1), false);
    else push([above(start)], false);
    push(densify([above(start), start], LIFT_STEP_MM).slice(1), true);
    push(densify([start, end], 6).slice(1), true);
    push(densify([end, above(end)], LIFT_STEP_MM).slice(1), false);
    air = above(end);
  }
  return { targets, stripes: n, coverageMm: (n - 1) * step + stripe };
}

// Repite la cobertura completa `passes` veces (para el aerografo: varias capas de distribución de pintura). Entre una
// pasada y la siguiente viaja en el aire, en pasos chicos (como cualquier otro tramo sin pintar) — concatenar los
// targets de las pasadas directo, sin esto, daba un salto ENORME de un solo paso entre el final de una pasada y el
// arranque de la otra (misma esquina): eso disparaba el aviso de "salto brusco de articulación" y no se movia.
export function rasterFillPasses(cfg, passes = 1) {
  const one = rasterFill(cfg);
  const lift = Math.max(cfg.lift ?? 25, cfg.z0 ?? 0);
  const targets = [...one.targets];
  for (let k = 1; k < Math.max(1, passes); k++) {
    const last = targets[targets.length - 1];
    const first = one.targets[0]; // rasterFill(cfg) siempre arranca igual, en la misma esquina
    const from = { x: last.x, y: last.y, z: Math.max(last.z, lift) };
    const to = { x: first.x, y: first.y, z: Math.max(first.z, lift) };
    if (from.z > last.z + 0.01) targets.push({ x: last.x, y: last.y, z: from.z, pen: false });
    const dist = Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z);
    const hops = Math.max(1, Math.ceil(dist / TRAVEL_STEP_MM));
    for (let h = 1; h <= hops; h++) {
      const u = h / hops;
      targets.push({ x: from.x + (to.x - from.x) * u, y: from.y + (to.y - from.y) * u, z: from.z + (to.z - from.z) * u, pen: false });
    }
    targets.push(...one.targets);
  }
  return { ...one, targets };
}
