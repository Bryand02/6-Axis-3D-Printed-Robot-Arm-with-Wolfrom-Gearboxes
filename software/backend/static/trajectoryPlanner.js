// Planificador de trayectoria multi-joint: en vez de mover los 6 joints a
// velocidad constante y parar en seco (como hacia animateTo antes), calcula
// para cada joint una rampa de aceleracion/velocidad crucero/desaceleracion
// (perfil trapezoidal), y sincroniza los 6 para que TODOS empiecen y
// terminen exactamente al mismo tiempo — el joint que necesita mas tiempo
// (el "cuello de botella") marca la duracion total, y los demas se
// re-escalan para llegar justo a tiempo, en vez de llegar antes y esperar.
//
// Esta es la misma logica que se usaria del lado del backend/Klipper una
// vez haya hardware real conectado (ver trajectory_planner.py en backend/)
// — aca se usa para que la animacion en pantalla ya se vea/comporte como
// se va a mover el brazo real.

// Limites por joint (grados/seg y grados/seg^2) — valores de partida
// razonables, no vienen de una hoja de datos del motor real todavia.
// J1-J3 (reduccion 50.3:1) mueven mas masa/inercia => mas lentos. J4-J6
// (35.6:1) son los de muñeca, menos carga => pueden ir mas rapido. Ajustar
// esto cuando tengas los motores conectados y sepas la velocidad segura
// real de cada uno.
export const JOINT_LIMITS = [
  { maxVel: 60, maxAccel: 90 },   // J1 - base
  { maxVel: 55, maxAccel: 80 },   // J2 - hombro (mueve todo el brazo)
  { maxVel: 65, maxAccel: 100 },  // J3 - codo
  { maxVel: 90, maxAccel: 150 },  // J4 - muñeca 1
  { maxVel: 90, maxAccel: 150 },  // J5 - muñeca 2
  { maxVel: 120, maxAccel: 200 }, // J6 - giro pinza
];

// Tiempo minimo (seg) para recorrer "distance" grados respetando maxVel y
// maxAccel: triangular si nunca llega a maxVel, trapezoidal si si.
function trapTime(distance, maxVel, maxAccel) {
  if (distance <= 1e-9) return 0;
  const accelDistFull = (maxVel * maxVel) / maxAccel;
  if (accelDistFull >= distance) {
    const ta = Math.sqrt(distance / maxAccel);
    return 2 * ta;
  }
  const ta = maxVel / maxAccel;
  const cruiseDist = distance - accelDistFull;
  const tc = cruiseDist / maxVel;
  return 2 * ta + tc;
}

// Arma un movimiento sincronizado entre fromAngles y toAngles (arrays de 6
// grados). Devuelve { duration (seg), sample(tSeconds) -> angles[6] }.
// blend: fraccion de la duracion total dedicada a acelerar (y otro tanto a
// desacelerar) — 0.25 es un valor tipico (25% acelera, 50% crucero, 25%
// desacelera).
export function planSyncMove(fromAngles, toAngles, jointLimits = JOINT_LIMITS, opts = {}) {
  const blend = opts.blend ?? 0.25;
  const minDuration = opts.minDuration ?? 0.25;
  const n = fromAngles.length;

  const deltas = toAngles.map((t, i) => t - fromAngles[i]);
  const dists = deltas.map((d) => Math.abs(d));

  let duration = minDuration;
  for (let i = 0; i < n; i++) {
    const limits = jointLimits[i] || jointLimits[jointLimits.length - 1];
    const t = trapTime(dists[i], limits.maxVel, limits.maxAccel);
    if (t > duration) duration = t;
  }

  if (duration < 1e-6) {
    return { duration: 0, sample: () => toAngles.slice() };
  }

  const ta = blend * duration;
  const perJoint = deltas.map((delta, i) => {
    const dist = dists[i];
    if (dist < 1e-9) return { sign: 0, dist: 0, vp: 0, accel: 0 };
    const sign = Math.sign(delta);
    const vp = dist / (duration - ta);
    const accel = vp / ta;
    return { sign, dist, vp, accel };
  });

  function sample(t) {
    const tt = Math.min(Math.max(t, 0), duration);
    return fromAngles.map((start, i) => {
      const { sign, dist, vp, accel } = perJoint[i];
      if (dist === 0) return start;
      let travelled;
      if (tt < ta) {
        travelled = 0.5 * accel * tt * tt;
      } else if (tt < duration - ta) {
        travelled = 0.5 * accel * ta * ta + vp * (tt - ta);
      } else {
        const td = duration - tt;
        travelled = dist - 0.5 * accel * td * td;
      }
      return start + sign * travelled;
    });
  }

  return { duration, sample };
}
