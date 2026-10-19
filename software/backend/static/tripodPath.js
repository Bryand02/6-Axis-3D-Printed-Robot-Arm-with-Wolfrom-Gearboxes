// Trayectorias de "cámara" (pestaña Trípode): el brazo sostiene un teléfono/cámara y la mueve SIEMPRE mirando a un
// punto objetivo fijo (target), en coordenadas ESFÉRICAS relativas a ese punto: radio (distancia), azimut (ángulo
// horizontal alrededor del objetivo) y elevación (ángulo por encima/debajo del plano horizontal del objetivo).
// Lógica pura (sin DOM) para poder probarla sin mover nada, igual que drawingPath.js/paintPath.js.
//
//   azimut 0° = +X del mundo, 90° = +Y, gira sobre el plano horizontal (como mirar un reloj desde arriba).
//   elevación 0° = a la misma altura que el objetivo, 90° = derecho arriba, -90° = derecho abajo.

const DEG = Math.PI / 180;
const STEP_DEG = 2;  // separacion maxima (en angulo) entre posiciones consecutivas del recorrido
const STEP_MM = 5;   // separacion maxima (en radio) entre posiciones consecutivas

// Posición de la cámara en el mundo para un estado esférico dado.
export function sphericalPos(target, radius, azimuthDeg, elevationDeg) {
  const az = azimuthDeg * DEG, el = elevationDeg * DEG;
  const r = radius * Math.cos(el);
  return {
    x: target.x + r * Math.cos(az),
    y: target.y + r * Math.sin(az),
    z: target.z + radius * Math.sin(el),
  };
}

// Dirección (normalizada) de la cámara hacia el objetivo, desde una posición.
export function lookDir(target, pos) {
  const dx = target.x - pos.x, dy = target.y - pos.y, dz = target.z - pos.z;
  const n = Math.hypot(dx, dy, dz) || 1;
  return { x: dx / n, y: dy / n, z: dz / n };
}

const lerp = (a, b, t) => a + (b - a) * t;

// Interpola (radio, azimut, elevación) de `from` a `to` en pasos chicos (derecho, sin aceleración: eso lo hace
// planSmoothRun al reproducir) y arma la lista de {pos, dir} en el mundo. La cantidad de pasos se ajusta sola según
// cuánto cambia cada componente, para que ningún tramo sea un salto grande.
function buildSweep(target, from, to) {
  const dAz = Math.abs(to.azimuthDeg - from.azimuthDeg);
  const dEl = Math.abs(to.elevationDeg - from.elevationDeg);
  const dR = Math.abs(to.radius - from.radius);
  const n = Math.max(2, Math.ceil(Math.max(dAz / STEP_DEG, dEl / STEP_DEG, dR / STEP_MM)) + 1);
  const targets = [];
  for (let k = 0; k < n; k++) {
    const t = k / (n - 1);
    const radius = lerp(from.radius, to.radius, t);
    const azimuthDeg = lerp(from.azimuthDeg, to.azimuthDeg, t);
    const elevationDeg = lerp(from.elevationDeg, to.elevationDeg, t);
    const pos = sphericalPos(target, radius, azimuthDeg, elevationDeg);
    targets.push({ pos, dir: lookDir(target, pos) });
  }
  return targets;
}

// Órbita: la cámara se mueve alrededor del objetivo (radio y elevación del punto de partida se mantienen), barriendo
// el azimut hasta el ángulo final.
export function orbitPath(target, from, azimuthToDeg) {
  return buildSweep(target, from, { ...from, azimuthDeg: azimuthToDeg });
}

// Acercamiento/alejamiento (dolly): la cámara viaja en línea recta hacia o desde el objetivo (azimut y elevación
// fijos), cambiando el radio.
export function dollyPath(target, from, radiusTo) {
  return buildSweep(target, from, { ...from, radius: radiusTo });
}

// Paneo: viaja en LINEA RECTA del punto de partida al de llegada (la CUERDA del arco, no el arco) — a diferencia de
// la Órbita, que sigue la curva a radio constante. Mismos parámetros (mismo radio/altura, mismo ángulo inicial y
// final): la diferencia es solo la forma del camino entre esos dos puntos, recto en vez de curvo. Sigue mirando al
// objetivo en todo momento, igual que los demás movimientos.
export function panPath(target, from, azimuthToDeg) {
  const to = { ...from, azimuthDeg: azimuthToDeg };
  const p0 = sphericalPos(target, from.radius, from.azimuthDeg, from.elevationDeg);
  const p1 = sphericalPos(target, to.radius, to.azimuthDeg, to.elevationDeg);
  const dist = Math.hypot(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
  const n = Math.max(2, Math.ceil(dist / STEP_MM) + 1);
  const targets = [];
  for (let k = 0; k < n; k++) {
    const t = k / (n - 1);
    const pos = { x: lerp(p0.x, p1.x, t), y: lerp(p0.y, p1.y, t), z: lerp(p0.z, p1.z, t) };
    targets.push({ pos, dir: lookDir(target, pos) });
  }
  return targets;
}
