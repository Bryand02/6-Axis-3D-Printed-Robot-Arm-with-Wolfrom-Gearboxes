// Planos de dibujo. El pizarron vive en un plano cualquiera del espacio: su origen O (el punto de la superficie donde se fijo
// el lapiz), y una base (U, V, N): U = derecha de la hoja, V = arriba de la hoja, N = normal hacia el lado del brazo (hacia afuera de
// la superficie). Es una base derecha (U x V = N): con la hoja vista de frente (desde el lado de N), U va a la derecha y V arriba. El
// lapiz siempre apunta contra la superficie: direccion -N. Las coordenadas locales de un punto son (x a lo largo de U, y a lo largo de V,
// z = altura sobre la superficie a lo largo de N), en mm.
//
//   mesa   (XY, papel horizontal, lapiz hacia abajo):  U = +X, V = +Y, N = +Z
//   techo  (XY invertido, lapiz hacia arriba):         U = -X, V = +Y, N = -Z   (visto desde abajo, con +Y como "arriba" de la hoja)
//   pared  (XZ, pared frente al brazo, lapiz horizontal): V = +Z, N = hacia el brazo en Y (+Y si la pared esta en Y negativo, que es
//          donde trabaja el brazo; -Y si esta en Y positivo), U = V x N: la hoja se lee derecha mirando la pared desde el brazo.
//   pinza  (perpendicular a la pinza, apunte hacia donde apunte en ese momento — no fijo a la mesa/techo/pared, el
//          recuadro rojo queda flotando en el espacio con la inclinacion que tenia el brazo al fijar): U = derecha
//          de la pinza, V = arriba de la pinza, N = a lo largo del eje de la pinza (hacia atras). Necesita `orient`
//          (la orientacion capturada en drawing.orient al fijar, no alcanza con el origen como pared/techo) — sin
//          eso cae al mismo default que mesa, para no romper si todavia no se fijo nada.
//   inclinado (un plano cualquiera en el espacio, ej. un tablero sobre un caballete): a diferencia de "pinza" (que
//          copia la orientacion de la pinza en el instante de fijar, a ojo), ac la inclinacion sale de nivelar 3 o
//          4 puntos tocados sobre la superficie real (ver addTiltPoint/fitPlaneGeneral en app.js) — mas preciso que
//          apuntar la pinza a mano. Necesita `normal` (la normal ya ajustada y orientada "hacia afuera", calculada
//          a partir de esos puntos) — sin eso cae al mismo default que mesa, para no romper si todavia no se nivelo
//          nada. N = la normal nivelada; V = la proyeccion de "arriba" del mundo (eje Z, o X si N es casi vertical)
//          sobre el plano, para que el dibujo no quede girado sobre su propio eje; U = V x N.
export const PLANE_NAMES = ["mesa", "techo", "pared", "pinza", "inclinado"];
export const PLANE_LABELS = { mesa: "Mesa", techo: "Techo", pared: "Pared frente", pinza: "Perpendicular a la pinza", inclinado: "Plano inclinado" };

const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm3 = (a) => { const l = Math.hypot(a[0], a[1], a[2]); return l > 1e-9 ? [a[0] / l, a[1] / l, a[2] / l] : a; };

// origin: {x, y, z} (solo hace falta y para decidir de que lado del origen esta el brazo en la pared)
// orient: {xAxis, yAxis, zAxis} (solo hace falta para "pinza") — la orientacion de la muñeca capturada al fijar.
// normal: {x, y, z} (solo hace falta para "inclinado") — la normal del plano nivelado por puntos.
export function planeFrame(name, origin, orient, normal) {
  if (name === "techo") return { U: [-1, 0, 0], V: [0, 1, 0], N: [0, 0, -1] };
  if (name === "pared") {
    const N = [0, origin && origin.y > 0 ? -1 : 1, 0];
    const V = [0, 0, 1];
    return { U: cross(V, N), V, N };
  }
  if (name === "pinza" && orient) {
    return {
      U: [orient.yAxis.x, orient.yAxis.y, orient.yAxis.z],
      V: [orient.zAxis.x, orient.zAxis.y, orient.zAxis.z],
      N: [orient.xAxis.x, orient.xAxis.y, orient.xAxis.z],
    };
  }
  if (name === "inclinado" && normal) {
    const N = norm3([normal.x, normal.y, normal.z]);
    const upRef = Math.abs(N[2]) < 0.98 ? [0, 0, 1] : [1, 0, 0]; // respaldo si el plano fuera casi horizontal
    const V = norm3([upRef[0] - N[0] * dot3(upRef, N), upRef[1] - N[1] * dot3(upRef, N), upRef[2] - N[2] * dot3(upRef, N)]);
    return { U: cross(V, N), V, N };
  }
  return { U: [1, 0, 0], V: [0, 1, 0], N: [0, 0, 1] };
}

// local {x, y, z} -> mundo
export function localToWorld(frame, origin, p) {
  const { U, V, N } = frame;
  return {
    x: origin.x + U[0] * p.x + V[0] * p.y + N[0] * p.z,
    y: origin.y + U[1] * p.x + V[1] * p.y + N[1] * p.z,
    z: origin.z + U[2] * p.x + V[2] * p.y + N[2] * p.z,
  };
}

// mundo -> local
export function worldToLocal(frame, origin, w) {
  const { U, V, N } = frame;
  const d = [w.x - origin.x, w.y - origin.y, w.z - origin.z];
  const dot = (a) => a[0] * d[0] + a[1] * d[1] + a[2] * d[2];
  return { x: dot(U), y: dot(V), z: dot(N) };
}

// vector local (sin traslacion) -> mundo
export function vecToWorld(frame, x, y, z) {
  const { U, V, N } = frame;
  return { x: U[0] * x + V[0] * y + N[0] * z, y: U[1] * x + V[1] * y + N[1] * z, z: U[2] * x + V[2] * y + N[2] * z };
}
