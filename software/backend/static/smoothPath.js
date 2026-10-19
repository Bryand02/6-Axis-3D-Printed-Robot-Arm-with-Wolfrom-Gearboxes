// Trayectoria continua por varios puntos: en vez de ir punto a punto frenando en cada uno, se arma
// una curva suave (spline monotono por joint: pasa EXACTAMENTE por cada punto, sin rebasarlo ni
// hacer bucles) y se recorre de corrido: arranca suave, frena solo al final. Logica pura (sin DOM)
// para poder probarla sin mover nada.
//
// El "tiempo" de la curva se mide en costo: costo = tiempo que tardaria el joint mas lento yendo a
// su velocidad maxima. Asi ningun joint pasa de su limite: la velocidad de avance se limita en
// costo por segundo (<= factor de velocidad) y se acelera/frena con una rampa suave.

const DT = 0.005;
const MARGIN = 0.9;      // se usa 90 % del limite de velocidad (la curva puede tener picos leves)
const RAMP_S = 0.6;      // tiempo de rampa de aceleracion/frenado al arrancar y terminar
const ENGINE_RAMP_S = 0.2; // el jog del backend tarda esto en ir de 0 a la velocidad maxima de un joint (jog_stream.RAMP_S)
const ACCEL_MARGIN = 0.5;  // se usa la mitad de esa aceleracion: asi el motor puede seguir el camino y no lo redondea

// Pendiente en cada nodo que no genera sobreimpulso (PCHIP / Fritsch-Carlson): 0 si el joint
// invierte el sentido en ese punto.
function nodeSlopes(c, q) {
  const n = q.length;
  const m = new Array(n).fill(0);
  if (n < 2) return m;
  const h = [], s = [];
  for (let k = 0; k < n - 1; k++) {
    h.push(c[k + 1] - c[k]);
    s.push((q[k + 1] - q[k]) / h[k]);
  }
  for (let k = 1; k < n - 1; k++) {
    if (s[k - 1] * s[k] <= 0) { m[k] = 0; continue; }
    const w1 = 2 * h[k] + h[k - 1];
    const w2 = h[k] + 2 * h[k - 1];
    m[k] = (w1 + w2) / (w1 / s[k - 1] + w2 / s[k]);
  }
  // extremos: pendiente de la primera/ultima recta (el arranque y frenado los da la rampa de tiempo)
  m[0] = s[0];
  m[n - 1] = s[n - 2];
  return m;
}

function hermite(c0, c1, q0, q1, m0, m1, c) {
  const h = c1 - c0;
  const u = (c - c0) / h;
  const u2 = u * u, u3 = u2 * u;
  return (2 * u3 - 3 * u2 + 1) * q0 + (u3 - 2 * u2 + u) * h * m0 + (-2 * u3 + 3 * u2) * q1 + (u3 - u2) * h * m1;
}

/**
 * start: pose actual (6 angulos). points: [{angles, gripperOpen}] en orden.
 * maxVel: [6] grados/s maximos de cada joint. speed: factor de velocidad (0.08..1).
 * Devuelve { duration, sample(t) -> {q, v}, events: [{t, index}] } o null si no hay movimiento.
 * events: instante (s) en que el brazo sale hacia el punto `index` (para cambiar la pinza ahi).
 */
export function planSmoothRun(start, points, maxVel, speed, opts = {}) {
  // La curva puede tener picos por encima del limite: se mide el pico real y se baja el avance.
  let eff = speed;
  let run = planOnce(start, points, maxVel, eff, opts);
  for (let it = 0; it < 3 && run.duration > 0; it++) {
    let peak = 0;
    for (let t = 0; t <= run.duration; t += 0.02) {
      const { v } = run.sample(t);
      for (let j = 0; j < 6; j++) peak = Math.max(peak, Math.abs(v[j]) / (maxVel[j] * speed));
    }
    if (peak <= 1.02) break;
    eff /= peak;
    run = planOnce(start, points, maxVel, eff, opts);
  }
  return run;
}

function planOnce(start, points, maxVel, speed, opts = {}) {
  const knots = [{ q: start.slice(), c: 0, index: -1 }];
  const pending = []; // puntos sin movimiento propio: comparten el instante del nodo anterior
  let cost = 0;
  points.forEach((p, index) => {
    const prev = knots[knots.length - 1].q;
    let d = 0;
    for (let j = 0; j < 6; j++) d = Math.max(d, Math.abs(p.angles[j] - prev[j]) / (maxVel[j] * MARGIN));
    if (d < 1e-6) { pending.push({ index, knot: knots.length - 1 }); return; }
    cost += d;
    knots.push({ q: p.angles.slice(), c: cost, index });
  });
  const events = [];
  const C = cost;
  if (knots.length < 2) return { duration: 0, sample: () => ({ q: start.slice(), v: [0, 0, 0, 0, 0, 0] }), events: pending.map((p) => ({ t: 0, index: p.index })), C: 0 };

  const cs = knots.map((k) => k.c);
  const slopes = [0, 1, 2, 3, 4, 5].map((j) => {
    const m = nodeSlopes(cs, knots.map((k) => k.q[j]));
    return m;
  });
  const qAt = (c) => {
    let k = 0;
    while (k < knots.length - 2 && c > cs[k + 1]) k++;
    const cc = Math.min(Math.max(c, cs[k]), cs[k + 1]);
    const q = new Array(6);
    for (let j = 0; j < 6; j++) {
      q[j] = hermite(cs[k], cs[k + 1], knots[k].q[j], knots[k + 1].q[j], slopes[j][k], slopes[j][k + 1], cc);
    }
    return q;
  };

  // Avance en costo (0..C): velocidad limitada por (1) el factor de velocidad, (2) rampa suave al arrancar y
  // frenar y (3) las ESQUINAS: en cada nodo la velocidad de cada joint cambia de golpe (dv, grados por unidad
  // de costo); el motor solo puede acelerar maxVel/ENGINE_RAMP_S, asi que ahi hay que ir mas despacio o el camino
  // real se redondea y se aparta del pedido: a_j = |dv_j| * v^2 / h  <=  A_j  ->  v <= sqrt(A_j * h / |dv_j|).
  const vmax = Math.max(speed, 0.02);
  const a = vmax / RAMP_S;
  const accelFactor = opts.accelFactor ?? ACCEL_MARGIN;
  const N = Math.max(300, Math.ceil(C / 0.002));
  const dc = C / N;
  const vlim = new Float64Array(N + 1).fill(vmax);
  for (let k = 1; k < knots.length - 1; k++) {
    const hPrev = cs[k] - cs[k - 1], hNext = cs[k + 1] - cs[k];
    const hbar = (hPrev + hNext) / 2;
    let vk = vmax;
    for (let j = 0; j < 6; j++) {
      const dv = Math.abs((knots[k + 1].q[j] - knots[k].q[j]) / hNext - (knots[k].q[j] - knots[k - 1].q[j]) / hPrev);
      if (dv < 1e-9) continue;
      const A = (maxVel[j] / ENGINE_RAMP_S) * accelFactor;
      vk = Math.min(vk, Math.sqrt((A * hbar) / dv));
    }
    const idx = Math.min(N, Math.max(0, Math.round(cs[k] / dc)));
    vlim[idx] = Math.min(vlim[idx], Math.max(vk, 0.03 * vmax));
  }
  const floorV = 0.03 * vmax;
  vlim[0] = floorV;
  vlim[N] = floorV;
  for (let i = 1; i <= N; i++) vlim[i] = Math.min(vlim[i], Math.sqrt(vlim[i - 1] * vlim[i - 1] + 2 * a * dc));
  for (let i = N - 1; i >= 0; i--) vlim[i] = Math.min(vlim[i], Math.sqrt(vlim[i + 1] * vlim[i + 1] + 2 * a * dc));
  // tiempo acumulado en cada punto de la grilla, y de ahi c(t) muestreado cada DT
  const tAt = new Float64Array(N + 1);
  for (let i = 1; i <= N; i++) tAt[i] = tAt[i - 1] + dc / Math.max(floorV, (vlim[i - 1] + vlim[i]) / 2);
  const cOfT = [0];
  let gi = 0;
  for (let tt = DT; tt < tAt[N]; tt += DT) {
    while (gi < N - 1 && tAt[gi + 1] < tt) gi++;
    const span = tAt[gi + 1] - tAt[gi];
    cOfT.push((gi + (span > 0 ? (tt - tAt[gi]) / span : 0)) * dc);
  }
  cOfT.push(C);
  const duration = (cOfT.length - 1) * DT;

  const cAtTime = (t) => {
    if (t <= 0) return 0;
    if (t >= duration) return C;
    const f = t / DT;
    const k = Math.floor(f);
    return cOfT[k] + (cOfT[k + 1] - cOfT[k]) * (f - k);
  };
  const sample = (t) => {
    const q = qAt(cAtTime(t));
    const v = [0, 0, 0, 0, 0, 0];
    if (t > 0 && t < duration) {
      const e = 0.01;
      const qa = qAt(cAtTime(Math.max(0, t - e)));
      const qb = qAt(cAtTime(Math.min(duration, t + e)));
      const span = Math.min(duration, t + e) - Math.max(0, t - e);
      for (let j = 0; j < 6; j++) v[j] = (qb[j] - qa[j]) / span;
    }
    return { q, v };
  };

  // instante en que se llega a cada nodo (en costo -> tiempo)
  const timeOfCost = (cc) => {
    let lo = 0, hi = cOfT.length - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (cOfT[mid] < cc) lo = mid + 1; else hi = mid;
    }
    return lo * DT;
  };
  const tNode = knots.map((k) => timeOfCost(k.c));
  // la pinza cambia cuando el brazo SALE hacia el punto (nodo anterior)
  for (let k = 1; k < knots.length; k++) events.push({ t: tNode[k - 1], index: knots[k].index });
  pending.forEach((p) => events.push({ t: tNode[p.knot], index: p.index }));
  events.sort((x, y) => x.t - y.t || x.index - y.index);
  return { duration, sample, events, C };
}
