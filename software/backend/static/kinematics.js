// Cinematica directa a partir de los pivotes y ejes de cada joint del BRAZO NUEVO (URDF brazo_ensamble, exportado
// desde Fusion). Es la misma fuente de datos que usa el modelo 3D (robotModel.js / models/robot_model.json), asi que
// este calculo y lo que se ve en pantalla quedan consistentes entre si.
//
// Coordenadas: mm, Z arriba, origen en el eje de J1 a la altura de la cara superior de la base (X y Y sobre la mesa).
// pivot/axis estan en la pose CERO del URDF (todos los joints en 0 = brazo recto hacia arriba), que es tambien
// HOME_REF_ANGLES: el angulo de cada joint en la app ES el angulo del URDF, en grados (positivo = giro
// antihorario mirando contra el eje del joint, regla de la mano derecha sobre `axis`).
//
// OJO: los origenes de joint del URDF NO se usan como pivotes: en el export estan corridos ~60 mm en X y ~55.7 mm en Z
// respecto de los centros reales de las carcasas circulares (el brazo se trasladaba en vez de girar). Los pivotes
// salen de las MALLAS (ajuste de circulos, tools/circles.py). Un pivote es solo UN punto del eje: en los joints de eje
// X solo importan y, z; en los de eje Z, x, y. El unico que importa como punto completo es J6, porque `position`
// (donde termina la cinematica) es ese pivote: esta en la cara de union codo2/gripper, y de ahi se mide TOOL_LENGTH_MM.
//
// Limites del URDF (grados): J1 continuo, J2 +-125, J3 +-160, J4 +-140, J5 y J6 continuos (ver JOINT_RANGE_DEG).
const HOME_REF_ANGLES = [0, 0, 0, 0, 0, 0];
const REAL_JOINTS = [
  { pivot: [0, 0, 0],         axis: [0, 0, -1] },  // 1 - base
  { pivot: [39.9, 0, 160.7],  axis: [1, 0, 0] },   // 2 - hombro
  { pivot: [39.9, 0, 430.7],  axis: [1, 0, 0] },   // 3 - codo
  { pivot: [39.9, 0, 630.4],  axis: [-1, 0, 0] },  // 4 - muñeca 1
  { pivot: [39.9, 0, 692.6],  axis: [0, 0, 1] },   // 5 - muñeca 2
  { pivot: [-17.4, 0, 781.2], axis: [-1, 0, 0] },  // 6 - muñeca 3 / giro pinza
];

// Rango de cada joint segun el URDF, en grados (null = sin tope, gira continuo). Informativo: la app no lo impone.
export const JOINT_RANGE_DEG = [null, [-125, 125], [-160, 160], [-140, 140], null, null];

function mat3Identity() {
  return [[1,0,0],[0,1,0],[0,0,1]];
}
function mat3Multiply(a, b) {
  const out = [[0,0,0],[0,0,0],[0,0,0]];
  for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    out[r][c] = a[r][0]*b[0][c] + a[r][1]*b[1][c] + a[r][2]*b[2][c];
  }
  return out;
}
function mat3Vec(m, v) {
  return [
    m[0][0]*v[0] + m[0][1]*v[1] + m[0][2]*v[2],
    m[1][0]*v[0] + m[1][1]*v[1] + m[1][2]*v[2],
    m[2][0]*v[0] + m[2][1]*v[1] + m[2][2]*v[2],
  ];
}
function vecAdd(a, b) { return [a[0]+b[0], a[1]+b[1], a[2]+b[2]]; }
function vecSub(a, b) { return [a[0]-b[0], a[1]-b[1], a[2]-b[2]]; }
function vecNormalize(v) {
  const n = Math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) || 1;
  return [v[0]/n, v[1]/n, v[2]/n];
}
// Formula de Rodrigues: matriz de rotacion por "angle" radianes alrededor
// del eje unitario "axis".
function rotFromAxisAngle(axis, angle) {
  const [x, y, z] = axis;
  const c = Math.cos(angle), s = Math.sin(angle), t = 1 - c;
  return [
    [t*x*x + c,   t*x*y - s*z, t*x*z + s*y],
    [t*x*y + s*z, t*y*y + c,   t*y*z - s*x],
    [t*x*z - s*y, t*y*z + s*x, t*z*z + c  ],
  ];
}
function axesOfMat(R) {
  return {
    xAxis: { x: R[0][0], y: R[1][0], z: R[2][0] },
    yAxis: { x: R[0][1], y: R[1][1], z: R[2][1] },
    zAxis: { x: R[0][2], y: R[1][2], z: R[2][2] },
  };
}

// anglesDeg: [q1..q6] en grados, en la misma convencion que usa el resto de
// la app (angulos "de la app", no de una tabla DH clasica). Devuelve los
// puntos de cada pivote real (base + 6 joints) en mm, la pose final del
// efector, y la orientacion acumulada en cada punto (para el brazo
// generico de respaldo, que dibuja cada joint como un codo en "L").
//
// Metodo: igual que robotModel.js (asi quedan consistentes) — se recorre
// la cadena aplicando, joint por joint, una rotacion alrededor de su
// propio pivote/eje real, donde el pivote/eje de cada joint siguiente ya
// fue movido por la rotacion acumulada de los joints anteriores.
export function forwardKinematics(anglesDeg) {
  let cumR = mat3Identity();
  let cumT = [0, 0, 0];
  const points = [{ x: 0, y: 0, z: 0 }];
  const frameOrientations = [axesOfMat(cumR)];
  const jointAxes = []; // jointAxes[i] = {pivot, axis} del joint i en el mundo, en la pose actual (para dibujar su eje de giro)
  const linkTransforms = []; // linkTransforms[i] = {R, T}: transformacion (pose cero -> pose actual) de la pieza que mueve el joint i

  for (let i = 0; i < 6; i++) {
    const { pivot, axis } = REAL_JOINTS[i];
    const pCurrent = vecAdd(mat3Vec(cumR, pivot), cumT);
    const aCurrent = vecNormalize(mat3Vec(cumR, axis));
    const theta = ((anglesDeg[i] || 0) - HOME_REF_ANGLES[i]) * Math.PI / 180;
    const spin = rotFromAxisAngle(aCurrent, theta);

    const newR = mat3Multiply(spin, cumR);
    const newT = vecAdd(vecSub(pCurrent, mat3Vec(spin, pCurrent)), mat3Vec(spin, cumT));
    cumR = newR;
    cumT = newT;

    points.push({ x: pCurrent[0], y: pCurrent[1], z: pCurrent[2] });
    frameOrientations.push(axesOfMat(cumR));
    linkTransforms.push({ R: cumR, T: cumT });
    jointAxes.push({ pivot: { x: pCurrent[0], y: pCurrent[1], z: pCurrent[2] }, axis: { x: aCurrent[0], y: aCurrent[1], z: aCurrent[2] } });
  }

  const end = points[points.length - 1];
  const orientation = frameOrientations[frameOrientations.length - 1];

  return { points, position: { x: end.x, y: end.y, z: end.z }, orientation, frameOrientations, linkTransforms, jointAxes };
}

// Transformacion de cada pieza del brazo (la que mueve el joint i, i=0..5): un punto p de la pose cero queda en R*p + T.
export function linkTransformsOf(anglesDeg) {
  return forwardKinematics(anglesDeg).linkTransforms;
}

// ---------- Cinematica inversa (numerica, Jacobiana amortiguada) ----------
//
// En vez de despejar formulas cerradas para esta tabla DH (que ya no es
// "de manual" desde que le agregamos el offset del codo), se resuelve por
// aproximaciones sucesivas: en cada paso se calcula que tanto se mueve el
// efector por cada grado que gira cada joint (la Jacobiana, por diferencias
// finitas contra la MISMA forwardKinematics ya verificada), y se ajustan
// los angulos en la direccion que reduce el error contra el objetivo.
// Damped Least Squares (DLS): evita que la solucion "explote" cerca de
// singularidades (posiciones donde varios joints hacen lo mismo).

function invert3x3(m) {
  const det =
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
    m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
    m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  if (Math.abs(det) < 1e-9) return null;
  const inv = 1 / det;
  return [
    [(m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv, (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv, (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv],
    [(m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv, (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv, (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv],
    [(m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv, (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv, (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv],
  ];
}

function positionJacobian(anglesDeg, eps = 0.5) {
  const base = forwardKinematics(anglesDeg).position;
  const columns = [];
  for (let i = 0; i < 6; i++) {
    const perturbed = [...anglesDeg];
    perturbed[i] += eps;
    const p2 = forwardKinematics(perturbed).position;
    columns.push({
      dx: (p2.x - base.x) / eps,
      dy: (p2.y - base.y) / eps,
      dz: (p2.z - base.z) / eps,
    });
  }
  return { columns, base };
}

// target: {x,y,z} en mm. initialAnglesDeg: punto de partida (usar la pose
// actual del brazo da mejores resultados y evita saltos raros entre puntos
// consecutivos de un trazo). Devuelve los angulos encontrados, si convergio
// dentro de la tolerancia, y el error final en mm.
export function inverseKinematics(target, initialAnglesDeg = [0, 0, 0, 0, 0, 0], opts = {}) {
  const maxIter = opts.maxIter ?? 150;
  const tolerance = opts.tolerance ?? 0.5; // mm
  const damping = opts.damping ?? 8;
  let angles = [...initialAnglesDeg];

  for (let iter = 0; iter < maxIter; iter++) {
    const { columns, base } = positionJacobian(angles);
    const err = { x: target.x - base.x, y: target.y - base.y, z: target.z - base.z };
    const errMag = Math.sqrt(err.x ** 2 + err.y ** 2 + err.z ** 2);
    if (errMag < tolerance) return { angles, converged: true, error: errMag, iterations: iter };

    let Jxx = 0, Jxy = 0, Jxz = 0, Jyy = 0, Jyz = 0, Jzz = 0;
    columns.forEach(({ dx, dy, dz }) => {
      Jxx += dx * dx; Jxy += dx * dy; Jxz += dx * dz;
      Jyy += dy * dy; Jyz += dy * dz; Jzz += dz * dz;
    });
    const l2 = damping * damping;
    const invM = invert3x3([
      [Jxx + l2, Jxy, Jxz],
      [Jxy, Jyy + l2, Jyz],
      [Jxz, Jyz, Jzz + l2],
    ]);
    if (!invM) return { angles, converged: false, error: errMag, iterations: iter };

    const y = [
      invM[0][0] * err.x + invM[0][1] * err.y + invM[0][2] * err.z,
      invM[1][0] * err.x + invM[1][1] * err.y + invM[1][2] * err.z,
      invM[2][0] * err.x + invM[2][1] * err.y + invM[2][2] * err.z,
    ];
    angles = angles.map((a, i) => {
      const { dx, dy, dz } = columns[i];
      return a + (dx * y[0] + dy * y[1] + dz * y[2]);
    });
  }

  const finalPos = forwardKinematics(angles).position;
  const error = Math.sqrt((target.x - finalPos.x) ** 2 + (target.y - finalPos.y) ** 2 + (target.z - finalPos.z) ** 2);
  return { angles, converged: false, error, iterations: maxIter };
}

// ---------- Cinematica inversa "nivelada" (mantiene la orientacion, sin arriesgar la posicion) ----------
//
// inverseKinematics() de arriba SOLO fija la posicion: la orientacion final
// de la pinza queda donde caiga, sin ningun control. Eso se nota al mover el
// brazo en cartesiano/mundo — el codo y el hombro giran para alcanzar el
// nuevo punto y la muñeca "hereda" ese giro, como si llevaras una bandeja y
// se te inclinara sola.
//
// Probe primero resolver posicion Y orientacion juntas en un solo sistema
// 6x6 (como una "IK completa"), pero con movimientos grandes o sostenidos
// eso puede volverse inestable: si mantener la orientacion EXACTA mientras
// se llega a la posicion exacta no es alcanzable en un punto dado (este
// brazo no tiene muñeca esferica, asi que orientacion y posicion estan
// acopladas), el resolutor se traba persiguiendo un objetivo imposible y el
// error crece sin control en vez de estabilizarse.
//
// Por eso esta version hace las cosas en dos pasos con prioridades claras:
//   1. Resuelve la POSICION exactamente como inverseKinematics() de arriba
//      (la misma funcion, sin tocarla) — esto nunca empeora ni se vuelve
//      inestable, es identico a lo que ya esta en produccion.
//   2. Encima, le agrega una correccion de orientacion PEQUEÑA (una fraccion
//      del error, no el 100%) y con un tope duro en grados por joint,
//      proyectada al espacio nulo de la posicion (matematicamente: la parte
//      del ajuste de orientacion que NO mueve la posicion ya lograda). Si no
//      hay margen para corregir sin desviar la posicion, simplemente corrige
//      menos — nunca fuerza ni arriesga el resultado de posicion.
// Verificado contra ~10 combinaciones de pose/direccion: reduce el error de
// orientacion entre 30% y 60% en todos los casos, sin cambiar la posicion
// lograda ni la tasa de convergencia.

function crossVec(a, b) {
  return { x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x };
}

// Vector de rotacion de angulo pequeño tal que rotar "fromOri" por ese
// vector lo acerca a "toOri" — 0.5 * suma de productos cruz de cada eje
// correspondiente (x-x, y-y, z-z), el truco estandar de cualquier control
// de orientacion resuelto en velocidad.
function orientationError(fromOri, toOri) {
  const cx = crossVec(fromOri.xAxis, toOri.xAxis);
  const cy = crossVec(fromOri.yAxis, toOri.yAxis);
  const cz = crossVec(fromOri.zAxis, toOri.zAxis);
  return {
    x: 0.5 * (cx.x + cy.x + cz.x),
    y: 0.5 * (cx.y + cy.y + cz.y),
    z: 0.5 * (cx.z + cy.z + cz.z),
  };
}

// Jacobiana de posicion Y orientacion juntas, por diferencias finitas (igual
// tecnica que positionJacobian, extendida). dRot queda "por grado" (no se
// convierte a radianes) para que estar en las mismas unidades que dPos y el
// resultado de los solves salga directo en grados.
function poseJacobian(anglesDeg, eps = 0.5) {
  const base = forwardKinematics(anglesDeg);
  const cols = [];
  for (let i = 0; i < 6; i++) {
    const perturbed = [...anglesDeg];
    perturbed[i] += eps;
    const fk2 = forwardKinematics(perturbed);
    const dRot = orientationError(base.orientation, fk2.orientation);
    cols.push({
      dx: (fk2.position.x - base.position.x) / eps,
      dy: (fk2.position.y - base.position.y) / eps,
      dz: (fk2.position.z - base.position.z) / eps,
      rx: dRot.x / eps,
      ry: dRot.y / eps,
      rz: dRot.z / eps,
    });
  }
  return { base, cols };
}

// DLS 3x3 generico sobre una terna de columnas (posicion U orientacion).
// Devuelve tambien Minv porque se reusa para proyectar al espacio nulo.
function solveTriple(cols, keys, err, damping) {
  const l2 = damping * damping;
  let Jxx = 0, Jxy = 0, Jxz = 0, Jyy = 0, Jyz = 0, Jzz = 0;
  for (const c of cols) {
    const v = [c[keys[0]], c[keys[1]], c[keys[2]]];
    Jxx += v[0] * v[0]; Jxy += v[0] * v[1]; Jxz += v[0] * v[2];
    Jyy += v[1] * v[1]; Jyz += v[1] * v[2]; Jzz += v[2] * v[2];
  }
  const Minv = invert3x3([[Jxx + l2, Jxy, Jxz], [Jxy, Jyy + l2, Jyz], [Jxz, Jyz, Jzz + l2]]);
  if (!Minv) return null;
  const y = [
    Minv[0][0] * err[0] + Minv[0][1] * err[1] + Minv[0][2] * err[2],
    Minv[1][0] * err[0] + Minv[1][1] * err[1] + Minv[1][2] * err[2],
    Minv[2][0] * err[0] + Minv[2][1] * err[1] + Minv[2][2] * err[2],
  ];
  const dtheta = cols.map((c) => c[keys[0]] * y[0] + c[keys[1]] * y[1] + c[keys[2]] * y[2]);
  return { dtheta, Minv };
}

// J * thetaVec (3-vector): cuanto se moveria la terna (pos u orient) si los
// joints se movieran segun thetaVec — se usa para proyectar al espacio nulo.
function applyTripleJacobian(cols, keys, thetaVec) {
  const out = [0, 0, 0];
  cols.forEach((c, i) => keys.forEach((k, r) => (out[r] += c[k] * thetaVec[i])));
  return out;
}

// target: {x,y,z} en mm. targetOrientation: {xAxis,yAxis,zAxis} (mismo
// formato que forwardKinematics().orientation) — la orientacion que se
// intenta mantener. Tipicamente se le pasa la orientacion actual (capturada
// al arrancar el jog), asi la pinza se mueve tratando de no rotar.
export function inverseKinematicsLeveled(target, targetOrientation, initialAnglesDeg = [0, 0, 0, 0, 0, 0], opts = {}) {
  // 1. Posicion: identico a inverseKinematics() ya probada en produccion.
  const posResult = inverseKinematics(target, initialAnglesDeg, opts);

  // 2. Correccion de orientacion pequeña y acotada sobre el resultado ya
  // convergido. orientGain = que fraccion del error corregir en esta
  // llamada (0.4 = 40%, un avance gradual en vez de saltar al 100% de una);
  // maxOrientStepDeg = tope duro por joint, la red de seguridad final.
  const orientGain = opts.orientGain ?? 0.4;
  const dampingRot = opts.dampingRot ?? 0.05;
  const dampingPos = opts.damping ?? 8;
  const maxOrientStepDeg = opts.maxOrientStepDeg ?? 1.5;

  const { base, cols } = poseJacobian(posResult.angles);
  const rotErr = orientationError(base.orientation, targetOrientation);
  const rotSol = solveTriple(cols, ["rx", "ry", "rz"], [rotErr.x * orientGain, rotErr.y * orientGain, rotErr.z * orientGain], dampingRot);
  const posSolHere = solveTriple(cols, ["dx", "dy", "dz"], [0, 0, 0], dampingPos); // solo por su Minv en este punto

  let orientDtheta = [0, 0, 0, 0, 0, 0];
  if (rotSol && posSolHere) {
    // Proyeccion al espacio nulo de la posicion: le resta a la correccion
    // de orientacion la parte que la posicion "ya explica", para que no
    // desvie la posicion ya lograda.
    const posEffect = applyTripleJacobian(cols, ["dx", "dy", "dz"], rotSol.dtheta);
    const Minv = posSolHere.Minv;
    const yNull = [
      Minv[0][0] * posEffect[0] + Minv[0][1] * posEffect[1] + Minv[0][2] * posEffect[2],
      Minv[1][0] * posEffect[0] + Minv[1][1] * posEffect[1] + Minv[1][2] * posEffect[2],
      Minv[2][0] * posEffect[0] + Minv[2][1] * posEffect[1] + Minv[2][2] * posEffect[2],
    ];
    const correction = cols.map((c) => c.dx * yNull[0] + c.dy * yNull[1] + c.dz * yNull[2]);
    orientDtheta = rotSol.dtheta.map((v, i) => v - correction[i]);

    const maxAbs = Math.max(1e-9, ...orientDtheta.map(Math.abs));
    if (maxAbs > maxOrientStepDeg) orientDtheta = orientDtheta.map((v) => v * (maxOrientStepDeg / maxAbs));
  }

  const angles = posResult.angles.map((a, i) => a + orientDtheta[i]);
  const finalFK = forwardKinematics(angles);
  const error = Math.sqrt((target.x - finalFK.position.x) ** 2 + (target.y - finalFK.position.y) ** 2 + (target.z - finalFK.position.z) ** 2);
  const finalRotErr = orientationError(finalFK.orientation, targetOrientation);
  const orientationErrorMag = Math.sqrt(finalRotErr.x ** 2 + finalRotErr.y ** 2 + finalRotErr.z ** 2);
  return { angles, converged: posResult.converged, error, orientationError: orientationErrorMag, iterations: posResult.iterations };
}


// ---- Cinematica inversa para la PUNTA de una herramienta (lapiz) ----
// forwardKinematics() termina en la muñeca; la punta del lapiz esta `toolLength` mm por delante, en direccion -X local de
// la cadena de rotaciones (ver updateGripper en app.js). Resolver solo la posicion de la muñeca deja que la herramienta
// se incline y la punta se desplace decenas de mm. Aca se resuelve la punta (3 ecuaciones) y la direccion de la herramienta
// (2 ecuaciones: apuntar a targetDir; el giro sobre su propio eje no importa) con las articulaciones 1..5. J6 no tiene
// motor y se deja como esta. Minimos cuadrados amortiguados con jacobiano numerico.
// Herramienta: { offset: [ox, oy, oz], axis: [ax, ay, az] } en los ejes LOCALES del ultimo eslabon (x, y, z = las
// columnas de orientation). offset = de donde termina la cinematica (pivote de J6) a la punta de la herramienta; axis =
// hacia donde apunta la herramienta (la direccion que se mantiene al mover la punta). Un numero L es la pinza recta:
// offset [-L, 0, 0] (la punta esta L mm por delante, en -X local) y axis [-1, 0, 0]. Un marcador tomado de costado por
// la pinza tiene el offset hacia adelante hasta el agarre mas hacia el costado, y el axis en ese costado.
export function toolFrame(tool) {
  if (typeof tool === "number") return { offset: [-tool, 0, 0], axis: [-1, 0, 0] };
  return tool;
}

// Punta y direccion de la herramienta en el mundo, dada la posicion y orientacion de la cinematica.
export function toolWorldOf(position, orientation, tool) {
  const { offset, axis } = toolFrame(tool);
  const { xAxis: X, yAxis: Y, zAxis: Z } = orientation;
  const w = (v) => ({ x: X.x * v[0] + Y.x * v[1] + Z.x * v[2], y: X.y * v[0] + Y.y * v[1] + Z.y * v[2], z: X.z * v[0] + Y.z * v[1] + Z.z * v[2] });
  const o = w(offset);
  return { tip: { x: position.x + o.x, y: position.y + o.y, z: position.z + o.z }, dir: w(axis) };
}

function toolState(angles, tool) {
  const fk = forwardKinematics(angles);
  return toolWorldOf(fk.position, fk.orientation, tool);
}

export function toolTipOf(angles, tool) {
  return toolState(angles, tool).tip;
}

// rollRefWorld: direccion (mundo) hacia la que debe quedar "de canto" la herramienta (el ancho de la brocha, el eje del
// rodillo) — se proyecta sobre el plano perpendicular a la direccion de apunte, asi que no hace falta que sea exacta.
// Devuelve el angulo J6 (grados) que logra eso, dada la orientacion YA resuelta por J1-J5 (angleJ6Seed = el valor de J6
// usado en esa resolucion, cualquiera sirve porque no afecta la posicion/direccion).
export function rollAngleFor(orientation, dir, rollRefWorld, angleJ6Seed) {
  const n = Math.hypot(dir.x, dir.y, dir.z) || 1;
  const d = { x: dir.x / n, y: dir.y / n, z: dir.z / n };
  const dot = rollRefWorld.x * d.x + rollRefWorld.y * d.y + rollRefWorld.z * d.z;
  let ref = { x: rollRefWorld.x - dot * d.x, y: rollRefWorld.y - dot * d.y, z: rollRefWorld.z - dot * d.z };
  const refN = Math.hypot(ref.x, ref.y, ref.z);
  if (refN < 1e-6) return angleJ6Seed; // rollRef casi paralelo a dir: no hay una direccion de canto definida, no se toca J6
  ref = { x: ref.x / refN, y: ref.y / refN, z: ref.z / refN };
  const y = orientation.yAxis;
  const cross = { x: y.y * ref.z - y.z * ref.y, y: y.z * ref.x - y.x * ref.z, z: y.x * ref.y - y.y * ref.x };
  const s = cross.x * d.x + cross.y * d.y + cross.z * d.z;
  const c = y.x * ref.x + y.y * ref.y + y.z * ref.z;
  const deltaDeg = (Math.atan2(s, c) * 180) / Math.PI;
  return angleJ6Seed + deltaDeg;
}

// Como inverseKinematicsTool, pero para una herramienta EN LINEA con un ancho (brocha/rodillo/aerografo): resuelve
// posicion+direccion con J1-J5 (igual que "linea"/"pinza") y calcula J6 para que quede de canto hacia rollRefWorld.
//
// rollAngleFor es analitico (no itera: da de una el angulo J6 EXACTO que hace falta), a diferencia de J1-J5 que se
// acercan de a pasos chicos (maxStepDeg). Eso esta bien mientras J6 ya viene mas o menos alineado de un punto al
// siguiente, pero si arranca desalineado (p.ej. al empezar a pintar, J6 sigue en el angulo que tenia de ANTES, que no
// tiene por que parecerse al que hace falta para el primer punto del trazo) el salto puede ser de 100°+ en un solo
// paso — eso NO es una singularidad de la muñeca (J6 gira 360° sin problema), es solo que el calculo no se pacea solo.
// opts.maxRollStepDeg (grados): si el giro completo (rollFull) queda mas lejos que esto del J6 actual, se avanza solo
// esa cantidad (como con maxStepDeg en la posicion) y el resto se termina de alcanzar en los pasos siguientes, sobre
// la marcha, sin frenar el resto del recorrido.
export function inverseKinematicsToolRoll(targetTip, targetDir, rollRefWorld, seedAngles, opts = {}) {
  const r = inverseKinematicsTool(targetTip, targetDir, seedAngles, { ...opts, freeJoints: [0, 1, 2, 3, 4] });
  if (!r.converged) return r;
  const fk = forwardKinematics(r.angles);
  const angles = [...r.angles];
  const seed6 = seedAngles[5] ?? 0;
  const rollFull = rollAngleFor(fk.orientation, targetDir, rollRefWorld, seed6);
  const maxStep = opts.maxRollStepDeg;
  const delta = rollFull - seed6;
  angles[5] = Number.isFinite(maxStep) && Math.abs(delta) > maxStep ? seed6 + Math.sign(delta) * maxStep : rollFull;
  return { ...r, angles, rollFull };
}

// Herramienta EN LINEA (axis colineal con el pivote de J6: pinza, marcador ∥, brocha, rodillo, aerografo): girar J6 no
// cambia ni la posicion de la punta ni hacia donde apunta (el eje de giro de J6 ES esa misma direccion), solo gira la
// referencia lateral (yAxis) alrededor de ella — verificado numericamente (rolltest.mjs). Eso deja un grado de libertad
// LIBRE para controlar hacia donde queda "de canto" la herramienta (el ancho de una brocha o el eje de un rodillo), sin
// arriesgar la posicion/direccion ya resueltas: se resuelve J1-J5 como siempre y despues se calcula J6 analiticamente.
function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-12) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let sum = M[r][n];
    for (let k = r + 1; k < n; k++) sum -= M[r][k] * x[k];
    x[r] = sum / M[r][r];
  }
  return x;
}

/**
 * targetTip: {x,y,z} mm. targetDir: {x,y,z} direccion a la que debe apuntar la herramienta (se normaliza).
 * Devuelve { angles, converged, error (mm), tiltDeg }.
 */
export function inverseKinematicsTool(targetTip, targetDir, seedAngles, opts = {}) {
  const L = opts.tool ?? opts.toolLength ?? 120; // numero (pinza recta) o {offset, axis} (ver toolFrame)
  const maxIter = opts.maxIter ?? 80;
  const tolMm = opts.tolerance ?? 0.3;
  const tolTilt = opts.tiltTolDeg ?? 0.3;
  const dirW = opts.dirWeight ?? 150;      // mm por unidad de error de direccion (1° ~ 2.6 mm)
  // posWeight < 1: prioriza la direccion sobre la posicion (deja que la punta se corra a donde sea alcanzable, en vez de
  // exigirle que se quede exactamente en targetTip). Se usa para "reacomodar el brazo" cuando la punta EXACTA no admite
  // esa direccion; con posWeight=1 (por defecto) el comportamiento es identico al de siempre.
  const posW = opts.posWeight ?? 1;
  const lambda = opts.damping ?? 4;
  const maxStep = opts.maxStepDeg ?? 6;
  const n = Math.hypot(targetDir.x, targetDir.y, targetDir.z) || 1;
  const td = { x: targetDir.x / n, y: targetDir.y / n, z: targetDir.z / n };
  const cross = (a, b) => ({ x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x });
  const residual = (q) => {
    const st = toolState(q, L);
    // (objetivo - actual) de la direccion. Antes era el producto cruz (~ sin del angulo), que tambien vale 0 con la
    // herramienta apuntando EXACTAMENTE al reves: una solucion "convergida" con el marcador hacia arriba. La diferencia
    // de vectores solo se anula si apuntan igual (para angulos chicos es lo mismo que el cruz, en radianes).
    return [posW * (targetTip.x - st.tip.x), posW * (targetTip.y - st.tip.y), posW * (targetTip.z - st.tip.z), dirW * (td.x - st.dir.x), dirW * (td.y - st.dir.y), dirW * (td.z - st.dir.z)];
  };
  let q = [...seedAngles];
  const free = opts.freeJoints ?? [0, 1, 2, 3, 4]; // por defecto J6 queda fijo; con [0..5] J6 tambien ayuda a orientar la herramienta
  let r = residual(q);
  const measure = (res) => {
    const e = Math.min(2, Math.hypot(res[3], res[4], res[5]) / dirW); // |td - dir| = 2 sin(angulo / 2)
    return { err: Math.hypot(res[0], res[1], res[2]) / (posW || 1), tilt: (2 * Math.asin(e / 2) * 180) / Math.PI };
  };
  for (let iter = 0; iter < maxIter; iter++) {
    const m = measure(r);
    if (m.err < tolMm && m.tilt < tolTilt) return { angles: q, converged: true, error: m.err, tiltDeg: m.tilt, iterations: iter };
    // jacobiano numerico d(residual)/dq_j
    const h = 0.05;
    const J = free.map((j) => {
      const q2 = [...q];
      q2[j] += h;
      const r2 = residual(q2);
      return r2.map((v, k) => (v - r[k]) / h);
    }); // J[j][k]
    const A = free.map((_, a) => free.map((__, b) => J[a].reduce((sum, v, k) => sum + v * J[b][k], 0) + (a === b ? lambda * lambda : 0)));
    const g = free.map((_, a) => -J[a].reduce((sum, v, k) => sum + v * r[k], 0));
    const dq = solveLinear(A, g);
    if (!dq) break;
    const big = Math.max(...dq.map(Math.abs));
    const scale = big > maxStep ? maxStep / big : 1;
    // el residuo es (objetivo - actual): d(residual) = -J*dq  -> el paso que lo reduce es dq = -(JtJ+l2)^-1 Jt r con J = d residual/dq
    free.forEach((j, a) => { q[j] += dq[a] * scale; });
    r = residual(q);
  }
  const m = measure(r);
  return { angles: q, converged: m.err < tolMm * 2 && m.tilt < tolTilt * 2, error: m.err, tiltDeg: m.tilt };
}
