// Colision del brazo: cada pieza real (base, hombro, brazo, antebrazo, codo1, codo2, gripper) se aproxima con esferas
// que cubren su malla (models/collision.json, generado con tools/build_collision.py), mas la herramienta (dedos/lapiz)
// como esferas a lo largo del eje de J6. Logica pura, sin DOM: se puede probar con node sin mover nada.
//
// clearance(angles) devuelve la separacion minima en mm entre piezas NO consecutivas del brazo: positivo = hay aire,
// negativo = las esferas se interpenetran (choque). Las piezas consecutivas comparten un joint y siempre se tocan ahi,
// asi que no se comparan entre si. La mesa y la superficie de dibujo NO se tratan como obstaculo (ver clearance()).
import { linkTransformsOf } from "./kinematics.js?v=13";

export const BODY_NAMES = ["base_link", "hombro", "brazo", "antebrazo", "codo1", "codo2", "union_gripper"];
const TOOL_SPHERE_R = 24;               // radio de los dedos/lapiz (mm)
const UNION_END_FROM_PIVOT_MM = 70.1;   // el gripper (union_gripper) termina 70.1 mm despues del pivote de J6, hacia -X
const J6_PIVOT = [-17.4, 0, 781.2];     // ver REAL_JOINTS en kinematics.js

// data = models/collision.json: { coarse: {pieza: [[x,y,z,r],...]}, fine: {...} }. El nivel grueso (esferas de ~38 mm)
// descarta rapido los pares lejanos; cada esfera gruesa lleva sus esferas finas (~10 mm) "hijas", que dan la separacion
// real solo cuando dos esferas gruesas se acercan. Asi un chequeo de pose cuesta ~1 ms en vez de comparar miles de esferas.
//
// CHOQUE REAL: los "puntos finos" de cada pieza son los centros de las esferas finas, que caen sobre la superficie de la malla
// (su radio solo dice cada cuanto se muestreo, ~5 mm): la distancia entre dos piezas es la distancia entre esos puntos, sin
// engordar las piezas. Hay choque cuando las superficies estan a menos de CONTACT_MM (tocandose, o metidas una en otra). Solo la
// herramienta (dedos / marcador) se trata como un volumen con su radio, porque no es parte de las mallas.
const FINE_TRIGGER_MM = 45; // pares de esferas gruesas con mas aire que esto no se refinan
const CONTACT_MM = 4;       // separacion entre puntos de superficie a partir de la cual se considera contacto (muestreo ~5 mm)

// La herramienta como esferas a lo largo de su recorrido fisico. tool = un numero (pinza recta, mm desde el pivote de J6) o
// { path: [[x,y,z], ...], radius } con puntos en ejes locales del pivote de J6 (desde donde termina el gripper hasta la
// punta; un marcador tomado de costado dobla en el agarre). Como en la pose cero los ejes locales coinciden con los del
// mundo, se suman directo al pivote. La ultima esfera llega justo a la punta.
function toolSpheres(tool) {
  let path = [], r = TOOL_SPHERE_R;
  if (typeof tool === "number") {
    if (tool > UNION_END_FROM_PIVOT_MM + TOOL_SPHERE_R) path = [[-UNION_END_FROM_PIVOT_MM, 0, 0], [-tool, 0, 0]];
  } else if (tool && tool.path) {
    path = tool.path;
    r = tool.radius ?? TOOL_SPHERE_R;
  }
  const out = [];
  const add = (q) => out.push({ c: [J6_PIVOT[0] + q[0], J6_PIVOT[1] + q[1], J6_PIVOT[2] + q[2]], r, tool: true });
  let carry = r * 0.5; // distancia hasta la proxima esfera
  for (let k = 1; k < path.length; k++) {
    const a = path[k - 1], b = path[k];
    const len = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    if (len < 1e-6) continue;
    const last = k === path.length - 1;
    const end = last ? Math.max(0, len - r) : len; // la ultima esfera queda r antes de la punta: asi llega a ella
    for (let d = carry; d <= end; d += r) add([a[0] + ((b[0] - a[0]) * d) / len, a[1] + ((b[1] - a[1]) * d) / len, a[2] + ((b[2] - a[2]) * d) / len]);
    carry = Math.max(0.01, carry + Math.floor((end - carry) / r + 1) * r - len);
    if (last) add([a[0] + ((b[0] - a[0]) * end) / len, a[1] + ((b[1] - a[1]) * end) / len, a[2] + ((b[2] - a[2]) * end) / len]);
  }
  return out;
}

export function buildCollisionModel(data, { tool = 120, toolLength } = {}) {
  const toolSpec = toolLength ?? tool;
  const level = (set) => {
    const bodies = BODY_NAMES.map((name) => (set[name] || []).map((s) => ({ c: [s[0], s[1], s[2]], r: s[3], tool: false })));
    bodies[6] = bodies[6].concat(toolSpheres(toolSpec)); // herramienta (dedos/lapiz) como parte de la ultima pieza
    return bodies;
  };
  const coarse = level(data.coarse);
  const fine = level(data.fine);
  // Todo en arreglos planos (Float64Array) y sin objetos por esfera: el chequeo corre varias veces por tick.
  const bodies = coarse.map((cs, b) => {
    // cada esfera fina se cuelga de la esfera gruesa (de su misma pieza) cuyo centro le queda mas cerca
    const kids = cs.map(() => []);
    for (const f of fine[b]) {
      if (!f.tool) f.r = 0; // pieza de la malla: punto de superficie (el radio del muestreo no engorda la pieza)
      let best = 0, bd = Infinity;
      cs.forEach((c, k) => {
        const d = Math.hypot(c.c[0] - f.c[0], c.c[1] - f.c[1], c.c[2] - f.c[2]);
        if (d < bd) { bd = d; best = k; }
      });
      kids[best].push(f);
    }
    const n = cs.length;
    const c = new Float64Array(n * 5); // x, y, z, r, esHerramienta  (r = cuanto se extienden sus hijas: cota exacta para descartar)
    cs.forEach((s, k) => {
      let ext = 0;
      for (const f of kids[k]) ext = Math.max(ext, Math.hypot(f.c[0] - s.c[0], f.c[1] - s.c[1], f.c[2] - s.c[2]) + f.r);
      s.r = ext;
      c.set([s.c[0], s.c[1], s.c[2], ext, s.tool ? 1 : 0], k * 5);
    });
    const kidStart = new Int32Array(n + 1);
    const flat = [];
    kids.forEach((list, k) => {
      kidStart[k] = flat.length / 5;
      for (const f of list) flat.push(f.c[0], f.c[1], f.c[2], f.r, f.tool ? 1 : 0);
    });
    kidStart[n] = flat.length / 5;
    // esfera que envuelve la pieza (descarte rapido de pares lejanos)
    let bc = [0, 0, 0], br = 0;
    if (n) {
      bc = [0, 1, 2].map((a) => cs.reduce((acc, s) => acc + s.c[a], 0) / n);
      br = Math.max(...cs.map((s) => Math.hypot(s.c[0] - bc[0], s.c[1] - bc[1], s.c[2] - bc[2]) + s.r));
    }
    return { n, c, kidStart, kids: Float64Array.from(flat), bc, br };
  });
  return { bodies };
}

const IDENT = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const ZERO = [0, 0, 0];

// buffers de trabajo reutilizados entre llamadas (sin asignaciones por chequeo)
let _scratch = null;
function scratch(model) {
  if (_scratch && _scratch.model === model) return _scratch;
  const bodies = model.bodies;
  const maxCoarse = Math.max(...bodies.map((b) => b.n));
  _scratch = {
    model,
    W: bodies.map((b) => new Float64Array(b.n * 5)),          // esferas gruesas colocadas
    env: new Float64Array(bodies.length * 4),                  // envolventes colocadas
    candA: new Int32Array(1 << 16), candDc: new Float64Array(1 << 16), // pares de esferas gruesas cercanos
    fa: new Float64Array(0), // (no se usa; las hijas se colocan al vuelo)
    maxCoarse,
  };
  return _scratch;
}

// Devuelve { min, pair, floor }: separacion minima (mm), el par de piezas [i, j] que la da (o null) y si fue contra la mesa.
// Las esferas finas van centradas en la superficie y sobresalen ~10 mm de ella: dos piezas se marcan a menos de ~20 mm
// entre si, que sirve de margen de seguridad. Negativo = las esferas se interpenetran.
export function clearance(model, anglesDeg) {
  const links = linkTransformsOf(anglesDeg); // links[k] mueve la pieza k+1 (la base, pieza 0, no se mueve)
  const B = model.bodies;
  const n = B.length;
  const sc = scratch(model);
  const W = sc.W, env = sc.env;
  for (let b = 0; b < n; b++) {
    const R = b === 0 ? IDENT : links[b - 1].R;
    const T = b === 0 ? ZERO : links[b - 1].T;
    const r00 = R[0][0], r01 = R[0][1], r02 = R[0][2], r10 = R[1][0], r11 = R[1][1], r12 = R[1][2], r20 = R[2][0], r21 = R[2][1], r22 = R[2][2];
    const t0 = T[0], t1 = T[1], t2 = T[2];
    const src = B[b].c, dst = W[b];
    for (let k = 0; k < src.length; k += 5) {
      const x = src[k], y = src[k + 1], z = src[k + 2];
      dst[k] = r00 * x + r01 * y + r02 * z + t0;
      dst[k + 1] = r10 * x + r11 * y + r12 * z + t1;
      dst[k + 2] = r20 * x + r21 * y + r22 * z + t2;
      dst[k + 3] = src[k + 3];
      dst[k + 4] = src[k + 4];
    }
    const bx = B[b].bc[0], by = B[b].bc[1], bz = B[b].bc[2];
    env[b * 4] = r00 * bx + r01 * by + r02 * bz + t0;
    env[b * 4 + 1] = r10 * bx + r11 * by + r12 * bz + t1;
    env[b * 4 + 2] = r20 * bx + r21 * by + r22 * bz + t2;
    env[b * 4 + 3] = B[b].br;
  }
  // hija finas de la esfera gruesa k de la pieza b, colocada en el mundo (se calcula al vuelo)
  const kidWorld = (b, k, out) => {
    const R = b === 0 ? IDENT : links[b - 1].R;
    const T = b === 0 ? ZERO : links[b - 1].T;
    const kd = B[b].kids, s0 = B[b].kidStart[k], s1 = B[b].kidStart[k + 1];
    let m = 0;
    for (let q = s0; q < s1; q++, m += 5) {
      const x = kd[q * 5], y = kd[q * 5 + 1], z = kd[q * 5 + 2];
      out[m] = R[0][0] * x + R[0][1] * y + R[0][2] * z + T[0];
      out[m + 1] = R[1][0] * x + R[1][1] * y + R[1][2] * z + T[1];
      out[m + 2] = R[2][0] * x + R[2][1] * y + R[2][2] * z + T[2];
      out[m + 3] = kd[q * 5 + 3];
      out[m + 4] = kd[q * 5 + 4];
    }
    return m;
  };
  const KA = sc.KA || (sc.KA = new Float64Array(5 * 3000));
  const KB = sc.KB || (sc.KB = new Float64Array(5 * 3000));

  let min = Infinity;
  let pair = null;
  let floor = false;

  // 1) pares de piezas no consecutivas: pares de esferas gruesas cercanos (guardados) y el mas cercano de todos
  let nc = 0;
  let bestIdx = -1, bestDc = Infinity;
  const candA = sc.candA, candDc = sc.candDc;
  for (let i = 0; i < n; i++) {
    for (let j = i + 2; j < n; j++) {
      const ex = env[i * 4] - env[j * 4], ey = env[i * 4 + 1] - env[j * 4 + 1], ez = env[i * 4 + 2] - env[j * 4 + 2];
      if (Math.sqrt(ex * ex + ey * ey + ez * ez) - env[i * 4 + 3] - env[j * 4 + 3] > FINE_TRIGGER_MM) continue;
      const Wi = W[i], Wj = W[j];
      for (let a = 0; a < Wi.length; a += 5) {
        const ax = Wi[a], ay = Wi[a + 1], az = Wi[a + 2], ar = Wi[a + 3];
        for (let b = 0; b < Wj.length; b += 5) {
          const dx = ax - Wj[b], dy = ay - Wj[b + 1], dz = az - Wj[b + 2];
          const dc = Math.sqrt(dx * dx + dy * dy + dz * dz) - ar - Wj[b + 3];
          if (dc <= FINE_TRIGGER_MM && nc < candDc.length) {
            candDc[nc] = dc;
            candA[nc] = (i << 24) | (j << 16) | ((a / 5) << 8) | (b / 5); // piezas <= 7, esferas gruesas < 256
            if (dc < bestDc) { bestDc = dc; bestIdx = nc; }
            nc++;
          }
        }
      }
    }
  }
  const evalCand = (idx) => {
    const code = candA[idx];
    const i = code >>> 24, j = (code >>> 16) & 255, a = (code >>> 8) & 255, b = code & 255;
    const ma = kidWorld(i, a, KA), mb = kidWorld(j, b, KB);
    for (let p = 0; p < ma; p += 5) {
      for (let q = 0; q < mb; q += 5) {
        const dx = KA[p] - KB[q], dy = KA[p + 1] - KB[q + 1], dz = KA[p + 2] - KB[q + 2];
        const d = Math.sqrt(dx * dx + dy * dy + dz * dz) - KA[p + 3] - KB[q + 3] - CONTACT_MM;
        if (d < min) { min = d; pair = [i, j]; floor = false; }
      }
    }
  };
  if (bestIdx >= 0) {
    evalCand(bestIdx); // el mas cercano primero: da una cota para descartar el resto
    for (let idx = 0; idx < nc; idx++) {
      if (idx === bestIdx || candDc[idx] - CONTACT_MM >= min) continue;
      evalCand(idx);
    }
  }
  // La mesa y la superficie de dibujo (techo/pared) YA NO cuentan como choque: el usuario confirmo que el brazo real
  // puede pasar por debajo/detras de esos planos sin tocar nada de verdad (no son un obstaculo fisico solido en su
  // instalacion). Solo importa el choque REAL entre piezas del brazo (arriba) y contra la propia herramienta.
  if (min === Infinity) min = 1e3; // nada cerca
  return { min, pair, floor };
}

// Separacion minima a lo largo de una trayectoria en el espacio de joints (interpolacion lineal entre dos poses).
export function pathClearance(model, from, to, samples = 12) {
  let worst = { min: Infinity, pair: null, floor: false, t: 0 };
  for (let k = 0; k <= samples; k++) {
    const t = k / samples;
    const q = from.map((a, i) => a + (to[i] - a) * t);
    const c = clearance(model, q);
    if (c.min < worst.min) worst = { ...c, t };
  }
  return worst;
}

export function pairLabel(pair) {
  if (!pair) return "";
  const [i, j] = pair;
  return `${BODY_NAMES[i]} contra ${BODY_NAMES[j]}`;
}
