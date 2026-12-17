import * as THREE from "https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js";
import { OrbitControls } from "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/controls/OrbitControls.js";
import { STLLoader } from "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/loaders/STLLoader.js";
import { forwardKinematics, inverseKinematics, inverseKinematicsLeveled, inverseKinematicsTool, inverseKinematicsToolRoll, toolWorldOf, JOINT_RANGE_DEG } from "./kinematics.js?v=14";
import { loadRobotModel, setJointAngles, JOINT_LINK_ORDER, MESH_LIFT_MM } from "./robotModel.js?v=7";
import { planSyncMove, JOINT_LIMITS } from "./trajectoryPlanner.js?v=1";
import { planSmoothRun } from "./smoothPath.js?v=2";
import { strokesToTargets, frameTargets } from "./drawingPath.js?v=4";
import { layoutText } from "./strokeFont.js?v=2";
import { importVector } from "./vectorImport.js?v=1";
import { planeFrame, localToWorld, worldToLocal, vecToWorld, PLANE_NAMES, PLANE_LABELS } from "./drawingPlane.js?v=3";
import { buildCollisionModel, clearance, pathClearance, pairLabel } from "./collision.js?v=3";
import { rasterFill, rasterFillPasses } from "./paintPath.js?v=1";
import { sphericalPos, lookDir, orbitPath, dollyPath, panPath } from "./tripodPath.js?v=1";

// Sin finales de carrera fisicos (homing por StallGuard): la app NO impone limites de angulo. El URDF del brazo
// nuevo declara J2 +-125, J3 +-160 y J4 +-140 grados (J1, J5 y J6 giran continuo): estan en JOINT_RANGE_DEG
// (kinematics.js) por si se quieren usar como tope.
const JOINTS = [
  { id: "j1", label: "J1" },
  { id: "j2", label: "J2" },
  { id: "j3", label: "J3" },
  { id: "j4", label: "J4" },
  { id: "j5", label: "J5" },
  { id: "j6", label: "J6" },
];

// BRAZO NUEVO (URDF brazo_ensamble): el angulo de cada joint en la app es el angulo del URDF, y la pose cero del
// URDF (todos en 0) es el brazo recto hacia arriba, que es tambien la pose "de pie"/Home. Ojo: el homing es
// sensorless (StallGuard), asi que "0" de cada motor es donde se sincronizo, no un tope fisico conocido — antes de
// mover motores reales con esta convencion nueva hay que dejar el brazo fisico en esta pose (o sincronizar la pose
// real con el boton Sincronizar).
const HOME_ANGLES = [0, 0, 0, 0, 0, 0];

// Herramienta (efector final). La cinematica termina en la cara de union codo2/gripper (pivote de J6). Modos:
//   - "pinza": la punta son los dedos, GRIPPER_TOOL_MM (120, valor del brazo anterior: re-medir en el nuevo) hacia adelante;
//   - "marcador": un marcador/esfero tomado por la pinza DE COSTADO, como lo haria una mano: perpendicular al eje de la
//     pinza, agarrado a `gripMm` del pivote y sobresaliendo `markerMm` (70 por defecto) hacia el lado `side` de la pinza
//     ("down" = -Z local de la pinza, el lado de "abajo" con la pinza en su pose cero; la J6 gira la pinza sobre su eje);
//   - "linea": el marcador va en linea con la pinza, sobresaliendo `markerMm` mas alla de los dedos;
//   - "ejes": la punta es la de la pinza (120 mm) y en ella se dibuja un eje XYZ (rojo/verde/azul) fijo a la pinza, para
//     guiar el movimiento relativo a la pinza o al mundo (ver updateAxesGizmo).
// Todo el cartesiano, el dibujo (recuadro, trazo verde, cinematica inversa), la colision y el dibujo 3D usan esa punta y
// la direccion en que apunta el marcador (toolSpec). (Arriba del todo para que updateArmVisual y el jog cartesiano puedan
// usarla desde el arranque.)
const GRIPPER_TOOL_MM = 120;
const UNION_END_MM = 70.1; // el gripper (union) termina a 70.1 mm del pivote de J6
const TOOL_KEY = "cobot_tool_v2";
const TOOL_SIDES = { down: [0, 0, -1], up: [0, 0, 1], left: [0, 1, 0], right: [0, -1, 0] }; // ejes locales de la pinza
const tool = { mode: "pinza", markerMm: 70, gripMm: 100, side: "down", lastDibujo: "marcador", lastPintura: "brocha" };
try {
  const t = JSON.parse(localStorage.getItem(TOOL_KEY) || "null");
  if (t && ["pinza", "marcador", "linea", "ejes", "brocha", "rodillo", "aerografo", "camara"].includes(t.mode)) tool.mode = t.mode;
  if (t && Number.isFinite(t.markerMm) && t.markerMm >= 0 && t.markerMm <= 400) tool.markerMm = t.markerMm;
  if (t && Number.isFinite(t.gripMm) && t.gripMm >= 0 && t.gripMm <= 300) tool.gripMm = t.gripMm;
  if (t && TOOL_SIDES[t.side]) tool.side = t.side;
  if (t && ["marcador", "linea", "pinza", "ejes"].includes(t.lastDibujo)) tool.lastDibujo = t.lastDibujo;
  if (t && ["brocha", "rodillo", "aerografo"].includes(t.lastPintura)) tool.lastPintura = t.lastPintura;
} catch {}

// Configuracion de las 3 herramientas de Pintura (pestaña Pintura). Todo en mm salvo overlap (%) y passes (unidades).
const PAINT_KEY = "cobot_paint_v1";
const paintCfg = {
  brochaWidth: 25, brochaLen: 80, brochaColor: "#e8590c",
  rodilloWidth: 180, rodilloRadius: 22, rodilloLen: 120, overlap: 20, rodilloColor: "#1971c2",
  boquillaWidth: 60, standoffMm: 50, nozzleLen: 40, passes: 2, aerografoColor: "#2f9e44",
  axis: "v", corner: "tl", aeroMode: "area", // aeroMode: "area" (cubre todo el recuadro) | "trazo" (sigue el pizarrón, como la Brocha: sirve para escribir)
};
try { Object.assign(paintCfg, JSON.parse(localStorage.getItem(PAINT_KEY) || "{}")); } catch {}
// Los colores eran texto libre (podian quedar vacios); ahora son un selector de color y necesitan un valor valido siempre.
if (!paintCfg.brochaColor) paintCfg.brochaColor = "#e8590c";
if (paintCfg.aeroMode !== "trazo") paintCfg.aeroMode = "area";
if (!paintCfg.rodilloColor) paintCfg.rodilloColor = "#1971c2";
if (!paintCfg.aerografoColor) paintCfg.aerografoColor = "#2f9e44";
function persistPaintCfg() {
  try { localStorage.setItem(PAINT_KEY, JSON.stringify(paintCfg)); } catch {}
}

// ---------- Pestaña Trípode: el brazo sostiene un telefono/camara y la mueve SIEMPRE mirando a un punto objetivo
// fijo (tripod.target), en coordenadas ESFERICAS relativas a ese punto (radio, azimut, elevacion) — ver
// tripodPath.js. camLen: cuanto sobresale la camara desde la pinza (offset del toolSpec, ajustable hasta tener el
// soporte fisico real armado, igual que se hizo con el marcador).
const TRIPOD_KEY = "cobot_tripod_v1";
// Todo el recorrido se arma con numeros EXPLICITOS (nada se calcula solo de "donde este el brazo ahora" — eso
// confundia: el usuario pidio poder ver y fijar el angulo/radio inicial y final el mismo, con una vista previa antes
// de moverse). radius/azimuthDeg/elevationDeg: encuadre fijo para Órbita/Paneo (radio y altura) y para Acercamiento/
// Alejamiento (radio y altura fijos ahi tambien). orbitFromDeg/orbitToDeg: angulo inicial/final de Órbita y Paneo.
// dollyFromMm/dollyToMm: distancia inicial/final de Acercamiento/Alejamiento.
const tripod = {
  target: null, camLen: 60, aimDistance: 500, moveType: "orbita",
  radius: 300, azimuthDeg: 0, elevationDeg: 20,
  orbitFromDeg: 0, orbitToDeg: 90,
  dollyFromMm: 300, dollyToMm: 150, dollyDirection: "acercar", // "acercar" | "alejar" — solo para que el boton de Direccion arranque marcando el que corresponde a Distancia 1/2
  // Orientacion del VIDEO (vertical=retrato, horizontal=paisaje) — independiente del angulo con el que la pinza
  // llega al objetivo (eso depende de donde este el brazo, no se puede elegir): esto es un giro de mas alrededor del
  // propio eje de la camara (roll), para que el video salga parado o acostado sea cual sea el angulo real de la toma.
  videoOrientation: "vertical",
  // Duracion deseada del recorrido, en segundos (0 = lo mas rapido y seguro posible, igual que dibujo/pintura). Un
  // numero mayor lo estira (nunca lo acorta mas alla de lo normal) bajando la velocidad — para timelapses, paneos u
  // orbitas bien lentas.
  durationSec: 0,
};
try {
  const t = JSON.parse(localStorage.getItem(TRIPOD_KEY) || "null");
  if (t && t.target && [t.target.x, t.target.y, t.target.z].every(Number.isFinite)) tripod.target = t.target;
  for (const k of ["camLen", "aimDistance", "radius", "azimuthDeg", "elevationDeg", "orbitFromDeg", "orbitToDeg", "dollyFromMm", "dollyToMm", "durationSec"]) {
    if (Number.isFinite(t?.[k])) tripod[k] = t[k];
  }
  if (["orbita", "dolly", "paneo"].includes(t?.moveType)) tripod.moveType = t.moveType;
  if (["vertical", "horizontal"].includes(t?.videoOrientation)) tripod.videoOrientation = t.videoOrientation;
  if (["acercar", "alejar"].includes(t?.dollyDirection)) tripod.dollyDirection = t.dollyDirection;
} catch {}
function persistTripod() {
  try { localStorage.setItem(TRIPOD_KEY, JSON.stringify(tripod)); } catch {}
}
// "🎮 Mover objetivo con el mando": mientras está prendido, el stick izq/gatillos mueven tripod.target en vez del
// brazo (ver pollGamepad). No se guarda entre sesiones a propósito: arranca siempre apagado, para no mover el
// objetivo por accidente sin querer.
let tripodTargetJogOn = false;
const TRIPOD_JOG_SPEED_MM_S = 150;
function setTripodJogBtn() {
  const btn = document.getElementById("tripodJogBtn");
  if (!btn) return;
  btn.classList.toggle("active", tripodTargetJogOn);
  btn.textContent = tripodTargetJogOn ? "🎮 Mando: moviendo el OBJETIVO (tocar para volver al brazo)" : "🎮 Mover objetivo con el mando";
}

let toolSpecCache = null;
function toolSpec() {
  if (toolSpecCache) return toolSpecCache;
  if (tool.mode === "marcador") {
    const d = TOOL_SIDES[tool.side], f = tool.gripMm, p = tool.markerMm;
    const tip = [-f + d[0] * p, d[1] * p, d[2] * p];
    const path = f > UNION_END_MM ? [[-UNION_END_MM, 0, 0], [-f, 0, 0], tip] : [[-f, 0, 0], tip];
    toolSpecCache = { offset: tip, axis: d, path, radius: 8 }; // el marcador es delgado (~9 mm): su volumen para la colision
  } else if (tool.mode === "linea") {
    const L = GRIPPER_TOOL_MM + tool.markerMm;
    toolSpecCache = { offset: [-L, 0, 0], axis: [-1, 0, 0], path: [[-UNION_END_MM, 0, 0], [-L, 0, 0]], radius: 14 };
  } else if (tool.mode === "brocha") {
    const L = UNION_END_MM + paintCfg.brochaLen;
    toolSpecCache = { offset: [-L, 0, 0], axis: [-1, 0, 0], path: [[-UNION_END_MM, 0, 0], [-L, 0, 0]], radius: Math.max(6, paintCfg.brochaWidth / 2) };
  } else if (tool.mode === "rodillo") {
    const L = UNION_END_MM + paintCfg.rodilloLen;
    toolSpecCache = { offset: [-L, 0, 0], axis: [-1, 0, 0], path: [[-UNION_END_MM, 0, 0], [-L, 0, 0]], radius: Math.max(10, paintCfg.rodilloRadius) };
  } else if (tool.mode === "aerografo") {
    const L = UNION_END_MM + paintCfg.nozzleLen + paintCfg.standoffMm;
    toolSpecCache = { offset: [-L, 0, 0], axis: [-1, 0, 0], path: [[-UNION_END_MM, 0, 0], [-L, 0, 0]], radius: 12 };
  } else if (tool.mode === "camara") {
    const L = UNION_END_MM + tripod.camLen;
    toolSpecCache = { offset: [-L, 0, 0], axis: [-1, 0, 0], path: [[-UNION_END_MM, 0, 0], [-L, 0, 0]], radius: 35 }; // volumen generico tipo telefono, ajustable cuando este el soporte real
  } else {
    toolSpecCache = { offset: [-GRIPPER_TOOL_MM, 0, 0], axis: [-1, 0, 0], path: [[-UNION_END_MM, 0, 0], [-GRIPPER_TOOL_MM, 0, 0]], radius: 20 }; // dedos de la pinza
  }
  return toolSpecCache;
}
function toolDistanceMm() {
  const o = toolSpec().offset;
  return Math.hypot(o[0], o[1], o[2]);
}
// Direccion (en el mundo) en que apunta la herramienta para una orientacion dada del ultimo eslabon.
function toolDirFrom(orient) {
  return toolWorldOf({ x: 0, y: 0, z: 0 }, orient, toolSpec()).dir;
}
// Marco de la PINZA (el que dibuja el gizmo de ejes y el que usa el modo "pinza" del mando): X (rojo) = a la derecha de
// la pinza mirando hacia donde apunta, Y (verde) = adelante (hacia donde apunta la pinza, el eje de agarre), Z (azul) = arriba
// respecto de la pinza. Sistema derecho, y coincide con el mundo (X derecha, Y adelante, Z arriba) cuando la pinza mira "adelante".
// En terminos de la cinematica: X = yAxis, Y = -xAxis (la pinza apunta hacia -X local), Z = zAxis.
function gripperFrameAxes(orient) {
  return { X: orient.yAxis, Y: { x: -orient.xAxis.x, y: -orient.xAxis.y, z: -orient.xAxis.z }, Z: orient.zAxis };
}
// Mueve (derecha, adelante, arriba) en el marco de la pinza -> vector del mundo
function gripperToWorld(orient, right, fwd, up) {
  const { X, Y, Z } = gripperFrameAxes(orient);
  return { x: X.x * right + Y.x * fwd + Z.x * up, y: X.y * right + Y.y * fwd + Z.y * up, z: X.z * right + Y.z * fwd + Z.z * up };
}
// Marcador de costado (modo "marcador"): SIEMPRE vertical, paralelo al eje Z del mundo apuntando al papel; la J6 (giro de la
// pinza) es la que lo mantiene asi, por eso entra a la cinematica inversa. En los demas modos la herramienta conserva la
// direccion que tenia (la de la pose al arrancar el gesto o la guardada al fijar Z=0) y J6 queda fija.
const isVerticalMarker = () => tool.mode === "marcador";
// Herramientas EN LINEA de Pintura (brocha/rodillo/aerografo): igual que el marcador, siempre deben apuntar contra la
// superficie de dibujo — pero a diferencia del marcador, J6 no se deja libre en la resolucion (ikJoints se lo salta:
// ver mas abajo), porque el giro que necesitan (de canto hacia el trazo/la franja) se calcula aparte con
// inverseKinematicsToolRoll (ver runDrawingTargets y kinematics.js).
const PAINT_TOOLS = new Set(["brocha", "rodillo", "aerografo"]);
// Rodillo siempre cubre todo el recuadro (no puede "escribir": es demasiado ancho); el aerógrafo puede hacer las dos
// cosas segun paintCfg.aeroMode. Esto decide que campos de franjas/esquina mostrar y que boton de Pintar ejecutar.
const paintUsesAreaFill = () => tool.mode === "rodillo" || (tool.mode === "aerografo" && paintCfg.aeroMode !== "trazo");
// El pizarrón hace falta con la Brocha, o con el Aerógrafo en modo "trazo" (escribir).
const paintUsesWhiteboard = () => tool.mode === "brocha" || (tool.mode === "aerografo" && paintCfg.aeroMode === "trazo");
const toolNeedsSurfaceDir = () => isVerticalMarker() || PAINT_TOOLS.has(tool.mode);
const markerDir = () => surfaceToolDir(); // el marcador apunta contra la superficie del plano de dibujo (mesa: hacia abajo)
function wantedToolDir(orient) {
  return toolNeedsSurfaceDir() ? markerDir() : toolDirFrom(orient);
}
function ikJoints() {
  return isVerticalMarker() ? [0, 1, 2, 3, 4, 5] : [0, 1, 2, 3, 4];
}
const MARKER_TILT_TOL_DEG = 3;
function markerTiltDeg(angles) {
  const fk = forwardKinematics(angles);
  const d = toolDirFrom(fk.orientation);
  const m = markerDir();
  const dot = Math.max(-1, Math.min(1, d.x * m.x + d.y * m.y + d.z * m.z));
  return (Math.acos(dot) * 180) / Math.PI;
}
let lastTiltWarnAt = 0;
// true si se puede mover en cartesiano/dibujar: en modo marcador exige que ya este vertical (si no, el primer paso
// saltaria a la pose de golpe); avisa (sin repetir) y pide usar el boton "⊥ Perpendicular".
function markerReady(angles) {
  if (!usesSurfaceDir()) return true;
  if (markerTiltDeg(angles) <= MARKER_TILT_TOL_DEG) return true;
  const now = performance.now();
  if (now - lastTiltWarnAt > 2500) {
    lastTiltWarnAt = now;
    log("La herramienta no está perpendicular a la superficie de dibujo: usa el botón «⊥ Perpendicular» (mueve la muñeca y el brazo con suavidad) antes de mover en cartesiano o dibujar", true);
  }
  return false;
}
// Lleva la herramienta a apuntar en `dir` dejando la punta donde esta (J6 y el resto se acomodan), con un movimiento suave.
async function alignToolTo(dir, what) {
  if (state.estopped) { log("Bloqueado: hay un paro de emergencia activo", true); return false; }
  const fk = forwardKinematics(state.displayAngles);
  const tip = toolTipFrom(fk.position, fk.orientation);
  const ikOpts = { tool: toolSpec(), freeJoints: ikJoints(), maxIter: 600 };
  let r = inverseKinematicsTool(tip, dir, [...state.displayAngles], ikOpts);
  let moved = false;
  if (!r.converged) {
    // Desde ESTA posicion exacta de la punta no hay forma de apuntar en esa direccion (pose incomoda, cerca del limite
    // del alcance). En vez de rendirse, se relaja la posicion (posWeight bajo) y se deja que TODO el brazo se reacomode:
    // la punta se corre a donde sea alcanzable, priorizando quedar perpendicular por sobre quedarse en el mismo lugar.
    r = inverseKinematicsTool(tip, dir, [...state.displayAngles], { ...ikOpts, posWeight: 0.05, tolerance: 1e6 });
    moved = true;
  }
  if (!r.converged) {
    log(`No se puede ${what}: ninguna pose del brazo llega a esa dirección desde aquí. Prueba desde otra posición`, true);
    return false;
  }
  log(moved
    ? `⤓ Alineando la herramienta: ${what} (la punta se reacomoda, no queda en el mismo lugar)...`
    : `⤓ Alineando la herramienta: ${what}...`);
  const ok = await animateTo(r.angles);
  if (!ok) {
    // animateTo no hizo nada (la proteccion anticolision bloqueo el camino hasta la pose alineada): sin este chequeo
    // quedaba "colgado" pareciendo que alineo, y el aviso de "no perpendicular" volvia a salir en el proximo movimiento.
    log(`No se pudo ${what}: el camino hasta esa pose se cruza con el propio brazo`, true);
    return false;
  }
  return true;
}
// "⊥ Perpendicular" (boton): el marcador apunta contra la superficie del plano de dibujo (en la mesa: hacia abajo, paralelo a Z).
// El boton "⊥ Perpendicular" aparece cuando hace falta (marcador ⟂, o cualquier herramienta en Techo/Pared): ahi la
// herramienta debe apuntar siempre contra la superficie de dibujo, y este boton la lleva a esa direccion a mano.
function refreshAlignButton() {
  // Mismo boton en Dibujo (toolAlignBtn) y Pintura (pntAlignBtn): brocha/rodillo/aerografo tambien lo necesitan
  // (toolNeedsSurfaceDir incluye PAINT_TOOLS), y antes solo existia en Dibujo — el aviso de "no perpendicular" salia
  // en Pintura sin que hubiera ningun boton ahi para resolverlo.
  const title = drawing.plane === "mesa"
    ? "Lleva el marcador a la vertical (paralelo a Z) dejando la punta donde está"
    : `Lleva la herramienta a apuntar contra ${PLANE_LABELS[drawing.plane].toLowerCase()} dejando la punta donde está`;
  document.querySelectorAll(".align-btn").forEach((btn) => {
    btn.hidden = !usesSurfaceDir();
    btn.title = title;
  });
}

async function alignMarker() {
  if (!usesSurfaceDir()) return log("Esto aplica al modo «Marcador ⟂», o a cualquier herramienta cuando el plano de dibujo no es la Mesa", true);
  if (sequencePlaying) return;
  if (await alignToolTo(markerDir(), "dejar la herramienta perpendicular a la superficie de dibujo")) log("Herramienta alineada con el plano");
}

const DEFAULT_TRAJECTORIES = [
  { id: "home", name: "Home", icon: "🏠", angles: HOME_ANGLES, builtin: true },
  // Convertidos de la convencion del brazo anterior (J2 +90, J3 -20, J5 -(x+10) y J4/J6 invertidos): mismas poses.
  { id: "pick", name: "Pick", icon: "🤏", angles: [30, 70, 20, 0, -40, 0], builtin: true },
  { id: "place", name: "Place", icon: "📦", angles: [-30, 70, 20, 0, -40, 0], builtin: true },
  { id: "wave", name: "Wave", icon: "👋", angles: [0, 50, 0, 0, 10, -90], builtin: true },
];

// v2: los angulos guardados con el brazo anterior (v1) estan en otra convencion y NO sirven con el brazo nuevo.
// Siguen en el navegador bajo la clave v1, solo que ya no se cargan.
const STORAGE_KEY = "cobot_trajectories_v2";

let state = {
  angles: [...HOME_ANGLES],       // objetivo (target) del movimiento actual
  displayAngles: [...HOME_ANGLES], // lo que realmente se está dibujando/animando
  speed: 40,
  stepDeg: 1,
  estopped: false,
  gripperOpen: true,   // estado objetivo (abierta/cerrada)
  gripperT: 1,         // 0 = cerrada, 1 = abierta, animado
};

// La pose sobrevive a recargar la pagina: se guarda en el navegador cada vez que cambia y se restaura al
// arrancar (si no, el brazo volvia a Home y quedaba desfasado de donde estaba de verdad).
const LAST_POSE_KEY = "cobot_last_pose_v2";
(function restoreLastPose() {
  try {
    const p = JSON.parse(localStorage.getItem(LAST_POSE_KEY) || "null");
    if (!p || !Array.isArray(p.angles) || p.angles.length !== 6 || !p.angles.every(Number.isFinite)) return;
    state.angles = [...p.angles];
    state.displayAngles = [...p.angles];
    if (typeof p.gripperOpen === "boolean") {
      state.gripperOpen = p.gripperOpen;
      state.gripperT = p.gripperOpen ? 1 : 0;
    }
  } catch {}
})();

let lastSavedPose = "";
function saveLastPose() {
  try {
    if (!state.displayAngles.every(Number.isFinite)) return;
    const json = JSON.stringify({ angles: state.displayAngles.map((a) => Math.round(a * 1000) / 1000), gripperOpen: state.gripperOpen });
    if (json === lastSavedPose) return;
    localStorage.setItem(LAST_POSE_KEY, json);
    lastSavedPose = json;
  } catch {}
}
setInterval(saveLastPose, 400);
window.addEventListener("pagehide", saveLastPose);
document.addEventListener("visibilitychange", () => { if (document.visibilityState === "hidden") saveLastPose(); });

let animFrame = null;
let pendingAnimResolve = null;
let gripperAnimFrame = null;

function cancelGripperAnimation() {
  if (gripperAnimFrame) cancelAnimationFrame(gripperAnimFrame);
  gripperAnimFrame = null;
}

function setGripper(open) {
  if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
  cancelGripperAnimation();
  state.gripperOpen = open;
  const target = open ? 1 : 0;
  const from = state.gripperT;
  const duration = 350;
  const start = performance.now();
  function step(now) {
    const t = Math.min(1, (now - start) / duration);
    state.gripperT = from + (target - from) * t;
    updateArmVisual();
    if (t < 1) gripperAnimFrame = requestAnimationFrame(step);
    else gripperAnimFrame = null;
  }
  gripperAnimFrame = requestAnimationFrame(step);
  log(open ? "Pinza: abriendo" : "Pinza: cerrando");
  if (real.enabled) sendGripperReal(open);
}

// Pinza real: servo por GPIO de la Pi (no pasa por la Octopus). Si falla no corta nada mas — la pinza
// en pantalla ya se movio, esto solo intenta reflejarlo en el servo real.
async function sendGripperReal(open) {
  if (!real.token) return;
  try {
    await realPost("/api/gripper", { open });
  } catch (e) {
    log(`Pinza real: ${e.message}`, true);
  }
}

function setupGripperToggle() {
  const toggle = document.getElementById("gripperToggle");
  toggle.querySelectorAll(".gripper-btn").forEach((b) => b.classList.toggle("active", (b.dataset.open === "1") === state.gripperOpen)); // refleja la pose restaurada
  toggle.querySelectorAll(".gripper-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      const open = btn.dataset.open === "1";
      toggle.querySelectorAll(".gripper-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      setGripper(open);
    });
  });
}

function cancelAnimation() {
  if (animFrame) cancelAnimationFrame(animFrame);
  animFrame = null;
  // Si alguien esta esperando (await) a que termine el movimiento anterior
  // y este se cancela a mitad de camino (otro animateTo, o un paro de
  // emergencia), hay que destrabar esa espera igual — si no, un "await
  // animateTo(...)" dentro de una secuencia se queda colgado para siempre.
  if (pendingAnimResolve) {
    const resolve = pendingAnimResolve;
    pendingAnimResolve = null;
    resolve();
  }
}

// ---------- Motores reales (app -> backend -> Klipper) ----------
// La app sigue siendo la fuente de verdad de la pose: cada animateTo manda el
// objetivo al backend, que lo ejecuta en los motores. Si llegan objetivos mas
// rapido de lo que los motores alcanzan (jog repetido), se descartan los
// intermedios y se manda solo el ultimo, asi la cola nunca crece.
const REAL_KEY = "cobot_real_enabled";
const TOKEN_KEY = "cobot_api_token";
const JOINT_NAMES = { joint1: "base", joint2: "hombro", joint3: "codo", joint4: "muñeca1", joint5: "muñeca2", joint6: "pinza" };

const real = {
  enabled: false,
  token: "",
  inFlight: false,
  pending: null, // { from, target, speedFactor, rampS, resolvers }
};

async function realPost(path, body) {
  const res = await fetch(path, {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-API-Key": real.token },
    body: JSON.stringify(body ?? {}),
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.detail || `HTTP ${res.status}`);
  return data;
}

function realMove(from, target, speedFactor, rampS) {
  if (!real.enabled) return Promise.resolve();
  return new Promise((resolve) => {
    if (real.pending) {
      real.pending.target = target;
      real.pending.speedFactor = speedFactor;
      real.pending.rampS = rampS;
      real.pending.resolvers.push(resolve);
    } else {
      real.pending = { from, target, speedFactor, rampS, resolvers: [resolve] };
    }
    pumpRealQueue();
  });
}

async function pumpRealQueue() {
  if (real.inFlight || !real.pending) return;
  const job = real.pending;
  real.pending = null;
  real.inFlight = true;
  try {
    const r = await realPost("/api/move_real", {
      from_angles: job.from,
      to_angles: job.target,
      speed_factor: job.speedFactor,
      ramp_s: job.rampS,
    });
    if (r.moved.length) log(`Motores: ${r.moved.map((j) => JOINT_NAMES[j]).join(", ")} en ${r.duration.toFixed(1)}s`);
  } catch (e) {
    log(`Motores reales: ${e.message}`, true);
  } finally {
    real.inFlight = false;
    job.resolvers.forEach((r) => r());
    pumpRealQueue();
  }
}

function dropPendingRealMoves() {
  if (!real.pending) return;
  real.pending.resolvers.forEach((r) => r());
  real.pending = null;
}

function updateRealHint(s) {
  const act = (s.active_joints || []).map((j) => JOINT_NAMES[j] || j).join(", ");
  document.getElementById("realHint").textContent = !real.enabled
    ? `Simulación: los motores no se mueven (activos al encender: ${act})`
    : s.reference_known
      ? `Moviendo motores reales: ${act}`
      : `Moviendo motores reales: ${act} · sin referencia: el primer movimiento asume que los motores están en la pose que ves`;
}

// ---------- Jog en vivo por velocidad (motores reales) ----------
// El mando manda la velocidad deseada de cada joint (grados/s) ~30 veces por segundo
// por /ws/jog y el backend genera el movimiento continuo (ver jog_stream.py). Al
// soltar, o si se corta la comunicacion, el backend frena solo (hombre muerto).
const jog = {
  socket: null, ready: false, lastSend: 0, lastNonZero: false, zerosLeft: 0, warnedAt: 0, retry: null,
  // Posicion fisica estimada que manda el backend, para interpolar a 60 fps entre mensajes.
  target: null, vel: null, tMsg: 0, active: false,
  planCtl: null, // reproduccion de un plan en el backend (ver playRunPlan)
};

function connectJogSocket() {
  clearTimeout(jog.retry);
  if (!real.enabled || !real.token) return;
  if (jog.socket && jog.socket.readyState <= WebSocket.OPEN) return;
  jog.ready = false;
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const sock = new WebSocket(`${proto}//${location.host}/ws/jog`);
  jog.socket = sock;
  sock.onopen = () => sock.send(JSON.stringify({ token: real.token }));
  sock.onmessage = (ev) => {
    let m;
    try { m = JSON.parse(ev.data); } catch { return; }
    if (m.type === "ready") { jog.ready = true; return; }
    if (m.type === "plan_started") { if (jog.planCtl) jog.planCtl.onStarted(); return; }
    if (m.type === "error") {
      log(`Jog en vivo: ${m.detail}`, true);
      if (jog.planCtl) jog.planCtl.onEnd(false);
      return;
    }
    if (m.type === "pos" || m.type === "idle") applyJogPosition(m.angles, m.type === "idle" ? null : m.vel);
    if (m.type === "idle" && m.plan_done && jog.planCtl) jog.planCtl.onEnd(!!m.completed);
  };
  sock.onclose = () => {
    jog.ready = false;
    if (jog.planCtl) jog.planCtl.onEnd(false);
    if (real.enabled) jog.retry = setTimeout(connectJogSocket, 1500);
  };
  sock.onerror = () => sock.close();
}

function disconnectJogSocket() {
  clearTimeout(jog.retry);
  jog.ready = false;
  if (jog.socket) { jog.socket.onclose = null; jog.socket.close(); jog.socket = null; }
}

// La pantalla sigue la posicion FISICA estimada, no un objetivo: solo se pisan los joints con
// motor real (los demas siguen siendo solo de pantalla). Los mensajes llegan ~40 veces por
// segundo pero la pantalla se dibuja a 60: entre mensajes se avanza con la velocidad que manda
// el backend (extrapolacion corta, tope 100 ms), asi el modelo 3D no avanza a escalones.
function applyJogPosition(angles, vel) {
  if (!realJointMaxVel || !Array.isArray(angles)) return;
  jog.target = angles;
  jog.tMsg = performance.now();
  jog.vel = vel || null;
  jog.active = true;
  if (!vel) stepJogDisplay(jog.tMsg, true); // mensaje final (idle): dibujar la pose exacta una vez
}

function stepJogDisplay(now, final) {
  if (!jog.active) return;
  const age = now - jog.tMsg;
  if (!final && age > 300) { jog.active = false; return; } // se cortaron los mensajes: no seguir extrapolando
  const ahead = final ? 0 : Math.min(age, 100) / 1000;
  cancelAnimation();
  for (const i of Object.keys(realJointMaxVel)) {
    const a = jog.target[i] + (jog.vel ? jog.vel[i] * ahead : 0);
    state.angles[i] = a;
    state.displayAngles[i] = a;
  }
  updateAngleLabels();
  updateArmVisual();
  if (final) jog.active = false;
}

const JOG_HOLD_S = 0.6;

function sendJogIntent(vel) {
  const nonZero = vel.some((v) => v !== 0);
  const now = performance.now();
  const open = jog.socket && jog.socket.readyState === WebSocket.OPEN && jog.ready;
  if (!open) {
    // Sin conexion de jog NO se mueve el motor real (seguridad): se avisa cada 2 s.
    if (nonZero && now - jog.warnedAt > 2000) {
      jog.warnedAt = now;
      log("Jog en vivo desconectado: reconectando (los motores no se mueven hasta que vuelva)", true);
    }
    return;
  }
  if (nonZero) {
    if (now - jog.lastSend < 30) return;
    jog.zerosLeft = 3;
  } else if (jog.zerosLeft <= 0) {
    jog.lastNonZero = false;
    return; // ya se mando el cero
  } else {
    jog.zerosLeft -= 1; // varios ceros seguidos por si alguno se pierde
  }
  // hold: si un mensaje se atrasa (red del tunel) el motor sigue con esta velocidad hasta 0.6 s en vez de frenar y
  // arrancar de nuevo; soltar el control manda ceros y frena de inmediato.
  jog.socket.send(JSON.stringify(nonZero ? { v: vel, hold: JOG_HOLD_S } : { v: vel }));
  jog.lastSend = now;
  jog.lastNonZero = nonZero;
}

function setupReal() {
  const toggle = document.getElementById("realToggle");
  const token = document.getElementById("realToken");
  real.enabled = localStorage.getItem(REAL_KEY) === "1";
  real.token = localStorage.getItem(TOKEN_KEY) || "";
  toggle.checked = real.enabled;
  token.value = real.token;

  token.addEventListener("change", () => {
    real.token = token.value.trim();
    localStorage.setItem(TOKEN_KEY, real.token);
    if (real.enabled) { disconnectJogSocket(); connectJogSocket(); }
  });
  toggle.addEventListener("change", () => {
    real.token = token.value.trim();
    if (toggle.checked && !real.token) {
      toggle.checked = false;
      return log("Escribe el token antes de activar los motores reales", true);
    }
    real.enabled = toggle.checked;
    localStorage.setItem(REAL_KEY, real.enabled ? "1" : "0");
    if (!real.enabled) dropPendingRealMoves();
    if (real.enabled) connectJogSocket();
    else disconnectJogSocket();
    log(real.enabled ? "Motores reales ACTIVADOS: la app mueve el hardware" : "Motores reales desactivados (solo simulación)", real.enabled);
    checkBackendHealth();
  });
  document.getElementById("realSyncBtn").addEventListener("click", async () => {
    real.token = token.value.trim();
    if (!real.token) return log("Falta el token", true);
    try {
      await realPost("/api/sync", { angles: [...state.displayAngles] });
      log("Referencia sincronizada: los motores se toman como si estuvieran en la pose que ves");
      checkBackendHealth();
    } catch (e) {
      log(`No se pudo sincronizar: ${e.message}`, true);
    }
  });
}

function fmtAngle(v) {
  return (Math.round(v * 10) / 10).toFixed(1);
}

// Anima displayAngles desde su valor actual hasta target, en un tiempo que
// depende de la velocidad (mas lento = mas rapido se ve mover el modelo).
// Limites de velocidad/aceleracion de cada joint para la animacion. Con motores reales activados son los MISMOS
// que usa el backend en /api/move_real (tope de RPM del motor / reduccion, y rampa de 0.8 s), asi la animacion en
// pantalla dura lo que tardan los motores y no se adelanta. Sin motores reales: los de simulacion (rapidos).
const BACKEND_RAMP_S = 0.8; // COBOT_RAMP_S del backend
function realScaledLimits(speedFactor) {
  const live = real.enabled && realJointMaxVel;
  return JOINT_LIMITS.map((l, i) => {
    const cap = live ? realJointMaxVel[i] : undefined;
    if (cap === undefined) return { maxVel: l.maxVel * speedFactor, maxAccel: l.maxAccel * speedFactor };
    const maxVel = Math.min(l.maxVel, cap);
    return { maxVel: maxVel * speedFactor, maxAccel: Math.min(l.maxAccel, maxVel / BACKEND_RAMP_S) * speedFactor };
  });
}

// ---------- Proteccion anticolision (modelo de esferas del brazo, ver collision.js) ----------
// Con motores reales NINGUN movimiento entra a una pose de choque REAL entre piezas del brazo (la mesa y la superficie de
// dibujo NO cuentan: el usuario confirmo que el brazo real puede pasar por debajo/detras sin tocar nada fisico ahi):
//  - movimientos de destino (botones, Home, trayectorias, mando cartesiano): se revisa la trayectoria entera ANTES de
//    mandarla y, si se mete en un choque peor que como esta ahora, no se manda;
//  - reproduccion de planes (secuencias, dibujo): igual, se revisa el plan completo antes de arrancar;
//  - jog en vivo: se predice donde quedaria el brazo dentro de (cola + rampa) y, si chocaria, se frena; lo que ya esta en
//    la cola del motor sigue un instante, por eso el horizonte incluye la cola;
//  - red de seguridad: si el brazo real ya esta en choque, se corta todo movimiento en curso.
// Estar ya en choque no traba: se permiten los movimientos que no lo empeoran (para poder salir).
// Sin el modelo cargado no se mueve el motor real (falla cerrado).
const COLLISION_MARGIN_MM = 0; // separacion del modelo por debajo de la cual hay choque (ver collision.js)
let collisionModel = null;
let collisionData = null; // models/collision.json tal cual (para reconstruir el modelo al cambiar de herramienta)
fetch("models/collision.json?v=2")
  .then((r) => { if (!r.ok) throw new Error(`HTTP ${r.status}`); return r.json(); })
  .then((d) => {
    collisionData = d;
    collisionModel = buildCollisionModel(d, { tool: toolSpec() });
    log("Protección anticolisión lista");
    updateArmVisual();
  })
  .catch((e) => log(`⚠️ Protección anticolisión no disponible (${e.message}): los motores reales no se moverán`, true));

let jogFeelSeen = { ramp: 0.3, look: 0.5 }; // rampa y cola actuales del jog (se lee del backend en renderJogFeel)
let lastBlockedAt = 0;
function collisionBlocked(res, what) {
  const now = performance.now();
  if (now - lastBlockedAt < 1500) return;
  lastBlockedAt = now;
  const where = res ? `${pairLabel(res.pair)} (${res.min.toFixed(0)} mm)` : "protección anticolisión sin cargar";
  log(`⛔ ${what} bloqueado: ${where}`, true, { toast: !res }); // con choque ya sale el aviso "Choque evitado" (abajo)
  if (res) showToast({ title: "Choque evitado", text: `${what}: ${pairLabel(res.pair)}`, icon: "⛔", ms: 1800 });
  rumbleGamepad("alerta");
}

// Peor separacion de una lista de poses (cada una de 6 angulos). ok=false si alguna esta en choque y es peor que la primera.
// Se aplica SIEMPRE, con o sin motores reales conectados (antes se salteaba en simulacion — "if (!real.enabled) return
// true" — bajo la idea de que sin motor real no hay riesgo fisico; pero eso dejaba que el MODELO en pantalla se
// metiera en una pose donde el brazo se toca a si mismo, sin ningun aviso que lo frenara de verdad: el usuario probaba
// en simulacion antes de mover el brazo real, así que la simulacion tiene que ser fiel a lo que va a pasar despues).
function posesAreSafe(poses, what) {
  if (!collisionModel) { collisionBlocked(null, what); return false; }
  const start = clearance(collisionModel, poses[0]);
  let worst = start;
  for (const q of poses) {
    const c = clearance(collisionModel, q);
    if (c.min < worst.min) worst = c;
  }
  if (worst.min < COLLISION_MARGIN_MM && worst.min < start.min - 1) { collisionBlocked(worst, what); return false; }
  return true;
}

// Ir de `from` a `to` en linea recta en el espacio de joints (asi se mueven los movimientos sincronizados). Igual que
// posesAreSafe: se aplica siempre, con o sin motores reales.
function pathIsSafe(from, to, what = "Movimiento") {
  if (!collisionModel) { collisionBlocked(null, what); return false; }
  const start = clearance(collisionModel, from);
  const worst = pathClearance(collisionModel, from, to, 16);
  if (worst.min < COLLISION_MARGIN_MM && worst.min < start.min - 1) { collisionBlocked(worst, what); return false; }
  return true;
}

// Velocidades de jog (grados/s por joint): devuelve las que se pueden mandar sin chocar en el horizonte de frenado.
// (solo se llama con motores reales activos — real.enabled — pero sin ese chequeo aca adentro, por si se reutiliza
// para guardar el jog en simulacion mas adelante).
function guardJogVelocity(vel) {
  if (!vel.some((v) => v !== 0)) return vel;
  if (!collisionModel) { collisionBlocked(null, "Jog"); return vel.map(() => 0); }
  const H = jogFeelSeen.look + jogFeelSeen.ramp / 2 + 0.2; // lo ya encolado + lo que tarda en frenar + margen
  const q0 = state.displayAngles;
  const start = clearance(collisionModel, q0);
  const bad = (v) => {
    for (const f of [0.34, 0.67, 1]) {
      const c = clearance(collisionModel, q0.map((a, i) => a + v[i] * H * f));
      if (c.min < COLLISION_MARGIN_MM && c.min < start.min - 0.5) return c;
    }
    return null;
  };
  const hit = bad(vel);
  if (!hit) return vel;
  // dejar pasar solo los joints cuyo movimiento, solo, no empeora el choque (asi se puede salir moviendo otro)
  let out = vel.map((v, i) => (v && !bad(vel.map((_, k) => (k === i ? v : 0))) ? v : 0));
  if (out.some((v) => v !== 0) && bad(out)) out = out.map(() => 0);
  collisionBlocked(hit, "Jog");
  return out;
}

// Corta todo movimiento en curso (jog, plan, animacion). No es el paro de emergencia: el driver sigue habilitado.
function haltMotion(reason) {
  cancelAnimation();
  sequenceStop = true;
  gamepadTargetAngles = null;
  gamepadTargetPos = null;
  gamepadTargetOrientation = null;
  gamepadTargetJ6 = null;
  if (jog.socket && jog.socket.readyState === WebSocket.OPEN && jog.ready) {
    for (let k = 0; k < 4; k++) sendJogIntent([0, 0, 0, 0, 0, 0]);
    try { jog.socket.send(JSON.stringify({ type: "cancel" })); } catch {}
  }
  log(`⛔ Movimiento detenido: ${reason}`, true);
}

// Devuelve una promesa que resuelve a true si se movio, false si la proteccion anticolision lo bloqueo (y no hizo nada).
function animateTo(target, { displayOnly = false } = {}) {
  if (!displayOnly && !pathIsSafe(state.displayAngles, target, "Movimiento")) return Promise.resolve(false);
  cancelAnimation();
  state.angles = target;
  const from = [...state.displayAngles];

  // El slider de Velocidad escala los limites de vel/aceleracion de cada
  // joint (no solo estira/encoge un tiempo fijo) — con esto el movimiento
  // sigue siendo un perfil trapezoidal de verdad a cualquier velocidad, no
  // una interpolacion lineal con arranque/parada en seco.
  const speedFactor = Math.max(state.speed / 100, 0.08);
  // displayOnly: solo el modelo de la pantalla (limites rapidos de simulacion), los motores no se tocan.
  const scaledLimits = displayOnly ? JOINT_LIMITS.map((l) => ({ maxVel: l.maxVel * speedFactor, maxAccel: l.maxAccel * speedFactor })) : realScaledLimits(speedFactor);
  const traj = planSyncMove(from, target, scaledLimits);
  const start = performance.now();
  const physical = displayOnly ? Promise.resolve() : realMove(from, target.slice(), speedFactor);

  // Devuelve una promesa que resuelve justo cuando el movimiento termina de
  // verdad (duracion real del perfil trapezoidal), para que quien encadena
  // varios movimientos (trayectorias, modo libre, G-code) espere lo
  // correcto en vez de un tiempo fijo adivinado que no consideraba la
  // distancia real de cada movimiento. Con motores reales espera tambien a
  // los motores, que van limitados por RPM y suelen tardar mas que la animacion.
  const visual = new Promise((resolve) => {
    pendingAnimResolve = resolve;
    function step(now) {
      const elapsed = (now - start) / 1000;
      state.displayAngles = traj.sample(elapsed);
      updateAngleLabels();
      updateArmVisual();
      if (elapsed < traj.duration) {
        animFrame = requestAnimationFrame(step);
      } else {
        state.displayAngles = target.slice();
        updateAngleLabels();
        updateArmVisual();
        animFrame = null;
        pendingAnimResolve = null;
        resolve();
      }
    }
    animFrame = requestAnimationFrame(step);
  });
  return Promise.all([visual, physical]).then(() => true);
}

function updateAngleLabels() {
  JOINTS.forEach((j, i) => {
    const el = document.getElementById(`angle-${i}`);
    if (el) el.textContent = `${fmtAngle(state.displayAngles[i])}°`;
  });
}

// Las predefinidas (Home, Pick, Place, Wave) viven en el codigo: "borrarlas" es ocultarlas. Los ids
// ocultos se guardan en el navegador y "Restaurar predefinidas" los vuelve a mostrar.
const HIDDEN_DEFAULTS_KEY = "cobot_trajectories_hidden_v2";

function loadHiddenDefaults() {
  try {
    const ids = JSON.parse(localStorage.getItem(HIDDEN_DEFAULTS_KEY) || "[]");
    return Array.isArray(ids) ? ids : [];
  } catch {
    return [];
  }
}

function saveHiddenDefaults(ids) {
  try { localStorage.setItem(HIDDEN_DEFAULTS_KEY, JSON.stringify(ids)); } catch {}
}

function visibleDefaults() {
  const hidden = loadHiddenDefaults();
  return DEFAULT_TRAJECTORIES.filter((t) => !hidden.includes(t.id));
}

function loadTrajectories() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return visibleDefaults();
    const custom = JSON.parse(raw);
    const validPose = (a) => Array.isArray(a) && a.length === 6;
    const valid = (Array.isArray(custom) ? custom : []).filter(
      (t) => t && t.id && t.name && (Array.isArray(t.points) ? t.points.length > 0 && t.points.every((p) => p && (validPose(p.angles) || isPause(p))) : validPose(t.angles))
    );
    return [...visibleDefaults(), ...valid];
  } catch {
    return visibleDefaults();
  }
}

function saveCustomTrajectories(list) {
  const custom = list.filter((t) => !t.builtin);
  localStorage.setItem(STORAGE_KEY, JSON.stringify(custom));
}

// Los errores/avisos (log con warn) tambien salen como notificacion, ademas de quedar en la consola. Un mismo mensaje no
// se apila: se actualiza el que ya esta en pantalla. opts.toast === false si quien llama ya muestra su propio aviso.
function errorToast(msg) {
  let h = 0;
  for (let i = 0; i < msg.length; i++) h = (h * 31 + msg.charCodeAt(i)) | 0;
  showToast({
    title: msg.length > 180 ? `${msg.slice(0, 177)}…` : msg,
    icon: "⚠️",
    kind: "error",
    ms: Math.min(9000, 3500 + msg.length * 35),
    key: `err${h}`,
  });
}

function log(msg, warn, opts = {}) {
  if (warn && opts.toast !== false) errorToast(msg);
  const el = document.getElementById("log");
  const line = document.createElement("div");
  const time = new Date().toLocaleTimeString();
  line.textContent = `[${time}] ${msg}`;
  if (warn) line.classList.add("warn");
  el.prepend(line);
  while (el.children.length > 60) el.removeChild(el.lastChild);
}

// Notificacion en el panel "Notificaciones" (columna fija de la derecha, visible en cualquier pestaña): tarjeta con
// icono, titulo, detalle y hora. Antes era una superposicion flotante que se desvanecia sola a los pocos segundos
// (`ms` ya no se usa para eso: queda solo por compatibilidad con los llamados existentes) — ahora se van ACUMULANDO
// en la lista (mas nueva arriba) hasta que se limpian a mano ("Limpiar") o se pasa el maximo, para aprovechar el
// espacio de la pantalla en vez de dejarlo vacio. Para confirmaciones rapidas ("Trayectoria guardada"); lo
// importante y mas tecnico sigue yendo a la consola (log()).
const TOAST_MAX = 200;
function showToast({ title, text = "", icon = "✓", key = "", kind = "" }) {
  let host = document.getElementById("toastHost");
  if (!host) {
    // Si el navegador tiene un index.html viejo sin el contenedor, se crea aca para que igual se vea.
    host = document.createElement("div");
    host.id = "toastHost";
    host.className = "toast-host";
    document.body.appendChild(host);
  }
  // Con `key`, un aviso que ya esta en la lista se ACTUALIZA en su lugar en vez de apilar otro (ej. velocidad al
  // deslizar el trackpad, que dispararia decenas de avisos por segundo si cada uno fuera nuevo).
  let el = key ? host.querySelector(`.toast[data-key="${key}"]`) : null;
  const time = new Date().toLocaleTimeString([], { hour: "2-digit", minute: "2-digit", second: "2-digit" });
  if (el) {
    el.querySelector(".toast-title").textContent = title;
    const textEl = el.querySelector(".toast-text");
    if (text && textEl) textEl.textContent = text;
    el.querySelector(".toast-time").textContent = time;
    el.classList.add("show");
  } else {
    el = document.createElement("div");
    el.className = kind ? `toast ${kind}` : "toast";
    if (key) el.dataset.key = key;
    const ic = document.createElement("span");
    ic.className = "toast-icon";
    ic.textContent = icon;
    const body = document.createElement("div");
    body.className = "toast-body";
    const t = document.createElement("div");
    t.className = "toast-title";
    t.textContent = title;
    body.appendChild(t);
    if (text) {
      const d = document.createElement("div");
      d.className = "toast-text";
      d.textContent = text;
      body.appendChild(d);
    }
    const tm = document.createElement("span");
    tm.className = "toast-time";
    tm.textContent = time;
    el.append(ic, body, tm);
    host.prepend(el); // mas nueva arriba, igual que la Consola
    while (host.children.length > TOAST_MAX) host.lastElementChild.remove();
    requestAnimationFrame(() => el.classList.add("show"));
  }
}

// ---------- Visor 3D (Three.js, geometria real via cinematica DH) ----------

const container = document.getElementById("armCanvas");
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(45, container.clientWidth / container.clientHeight, 1, 5000);
camera.position.set(880, 720, 880);

const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
renderer.setPixelRatio(window.devicePixelRatio || 1);
renderer.setSize(container.clientWidth, container.clientHeight);
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(75, 280, 60);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.update();

// Camara libre: autoFrame() (mas abajo) va recentrando y acercando/alejando la camara para que el brazo
// siempre quepa en pantalla mientras se mueve — util para el jog normal, pero si el usuario ya esta
// manejando la camara a mano (zoom con la rueda, arrastre con el mouse, o el stick derecho del mando) eso
// peleaba contra cualquier zoom/paneo manual y la camara "volvia sola" al encuadre automatico en cada paso
// del movimiento. Con esta bandera, en cuanto el usuario toca la camara se suspende el auto-encuadre por
// completo (no solo se atenua) hasta que el mismo usuario pide volver con el boton "🎥 Centrar".
let cameraFollowSuspended = false;
const camRecenterBtn = document.createElement("button");
camRecenterBtn.type = "button";
camRecenterBtn.className = "cam-recenter-btn";
camRecenterBtn.title = "Volver a seguir el brazo automaticamente con la camara";
camRecenterBtn.textContent = "🎥 Centrar";
container.appendChild(camRecenterBtn);
function setCameraFollowSuspended(v) {
  cameraFollowSuspended = v;
  camRecenterBtn.classList.toggle("active", v);
}
camRecenterBtn.addEventListener("click", () => {
  setCameraFollowSuspended(false);
  snapFrameNext = true;
  updateArmVisual();
});
controls.addEventListener("start", () => setCameraFollowSuspended(true));

scene.add(new THREE.AmbientLight(0xffffff, 0.75));
const dirLight = new THREE.DirectionalLight(0xffffff, 1.1);
dirLight.position.set(300, 600, 400);
scene.add(dirLight);
// Luz de relleno desde el lado opuesto: sin esto, el lado que no mira a dirLight se veía chato/opaco.
const fillLight = new THREE.DirectionalLight(0xffffff, 0.45);
fillLight.position.set(-400, 300, -300);
scene.add(fillLight);

// Tema claro/oscuro: el CSS cambia con <html data-theme> (variables en style.css); aca solo hay que recolorear la
// grilla de la escena 3D (el fondo del visor es un degradado CSS). Se guarda en el navegador (cobot_theme).
const THEME_KEY = "cobot_theme";
const GRID_COLORS = { dark: [0x2a3346, 0x1a2130], light: [0x8f9bb3, 0xc4ccdb] };
let grid = null;
const GRID_SIZE_MM = 1300;
const GRID_CELL_MM = 50; // 26 cuadros de 50 mm
function buildGrid(theme) {
  if (grid) {
    scene.remove(grid);
    grid.geometry.dispose();
    grid.material.dispose();
  }
  const [center, lines] = GRID_COLORS[theme] || GRID_COLORS.dark;
  grid = new THREE.GridHelper(GRID_SIZE_MM, GRID_SIZE_MM / GRID_CELL_MM, center, lines);
  scene.add(grid);
  buildGridLabels(theme);
  buildWalls(theme);
}

// Dos paredes malladas (mismo estilo que el piso) que arman, junto con el piso, una esquina de cubo abierta —
// igual que el indicador de "suelo/fondo/lateral" de Fusion 360 o SolidWorks. Cada una se reubica SOLA en cada
// cuadro (updateWallSides, mas abajo) al lado del eje que esta MAS LEJOS de la camara: asi nunca quedan
// "de frente" tapando el brazo, y al orbitar la que quedaria adelante salta sola para atras.
// El ANCHO usa el mismo tamaño que el piso (GRID_SIZE_MM), pero la ALTURA es mas baja: J6 en la pose "brazo
// recto hacia arriba" (la mas alta posible) llega a Z=781 + la herramienta puesta, asi que una pared de
// 1300 mm de alto (igual al piso) quedaba bastante mas alta que el brazo. 900 mm alcanza para el brazo con
// cualquier herramienta puesta y deja ver que la pared tiene un limite, en vez de perderse en el aire.
let wallBack = null, wallSide = null; // wallBack: plano XY (perpendicular al eje Z de la escena) · wallSide: plano YZ (perpendicular al eje X)
const WALL_HALF_MM = GRID_SIZE_MM / 2;
const WALL_HEIGHT_MM = 900;
// depthAxis "z" (pared de atras): grid en el plano XY, el ancho recorre X. depthAxis "x" (pared lateral): grid
// en el plano ZY, el ancho recorre Z. La altura (Y) es comun a las dos. Se arma a mano (no GridHelper, que
// solo hace grillas cuadradas) para poder tener un ancho distinto de la altura sin deformar los cuadros.
function buildWallGrid(depthAxis, widthMm, heightMm, cellMm, colorCenter, colorLines) {
  const halfW = widthMm / 2;
  const divW = Math.round(widthMm / cellMm);
  const divH = Math.round(heightMm / cellMm);
  const point = (w, h) => (depthAxis === "x" ? [0, h, w] : [w, h, 0]);
  const vertices = [], colors = [];
  const cCenter = new THREE.Color(colorCenter), cLines = new THREE.Color(colorLines);
  const pushLine = (a, b, c) => { vertices.push(...a, ...b); colors.push(c.r, c.g, c.b, c.r, c.g, c.b); };
  for (let i = 0; i <= divW; i++) {
    const w = -halfW + i * cellMm;
    pushLine(point(w, 0), point(w, heightMm), i === divW / 2 ? cCenter : cLines);
  }
  for (let j = 0; j <= divH; j++) {
    const h = j * cellMm;
    pushLine(point(-halfW, h), point(halfW, h), cLines);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(vertices, 3));
  geometry.setAttribute("color", new THREE.Float32BufferAttribute(colors, 3));
  const material = new THREE.LineBasicMaterial({ vertexColors: true, toneMapped: false });
  return new THREE.LineSegments(geometry, material);
}
function buildWalls(theme) {
  if (wallBack) { scene.remove(wallBack); wallBack.geometry.dispose(); wallBack.material.dispose(); }
  if (wallSide) { scene.remove(wallSide); wallSide.geometry.dispose(); wallSide.material.dispose(); }
  const [center, lines] = GRID_COLORS[theme] || GRID_COLORS.dark;

  wallBack = buildWallGrid("z", GRID_SIZE_MM, WALL_HEIGHT_MM, GRID_CELL_MM, center, lines);
  scene.add(wallBack);

  wallSide = buildWallGrid("x", GRID_SIZE_MM, WALL_HEIGHT_MM, GRID_CELL_MM, center, lines);
  scene.add(wallSide);

  updateWallSides();
}
function updateWallSides() {
  if (!wallBack || !wallSide) return;
  wallBack.position.z = (camera.position.z >= controls.target.z ? -1 : 1) * WALL_HALF_MM;
  wallSide.position.x = (camera.position.x >= controls.target.x ? -1 : 1) * WALL_HALF_MM;
}

// Rotulos de la grilla: cotas en mm cada 100 mm en dos bordes y un indicador de ejes X/Y/Z en una esquina. Las
// coordenadas son las del brazo (mm, la punta del lapiz): X a la derecha, Y hacia el fondo, Z arriba; el suelo de la
// grilla es la mesa (z = -56). En la escena Three.js eso es (x, z, -y).
let gridLabels = null;
function makeLabelSprite(text, color, outline, heightMm) {
  const cv = document.createElement("canvas");
  cv.width = 256; cv.height = 96;
  const g = cv.getContext("2d");
  g.font = "bold 58px -apple-system, Segoe UI, Roboto, sans-serif";
  g.textAlign = "center"; g.textBaseline = "middle";
  g.lineWidth = 10; g.lineJoin = "round";
  g.strokeStyle = outline; g.strokeText(text, 128, 50);
  g.fillStyle = color; g.fillText(text, 128, 50);
  const tex = new THREE.CanvasTexture(cv);
  tex.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, transparent: true, depthWrite: false }));
  sprite.scale.set(heightMm * (256 / 96), heightMm, 1);
  return sprite;
}
function buildGridLabels(theme) {
  if (gridLabels) {
    scene.remove(gridLabels);
    gridLabels.traverse((o) => { if (o.material) { o.material.map?.dispose(); o.material.dispose(); } if (o.geometry) o.geometry.dispose(); });
  }
  const light = theme === "light";
  const txt = light ? "#33405a" : "#b6c0d4";
  const outline = light ? "rgba(255,255,255,0.9)" : "rgba(11,14,20,0.9)";
  gridLabels = new THREE.Group();
  const half = GRID_SIZE_MM / 2;
  const tickStep = 100;
  for (let v = -600; v <= 600; v += tickStep) {
    // eje X (mundo) a lo largo del borde delantero; eje Y (mundo) a lo largo del borde izquierdo
    const lx = makeLabelSprite(String(v), txt, outline, 26);
    lx.position.set(v, 1, half + 34);
    gridLabels.add(lx);
    const ly = makeLabelSprite(String(v), txt, outline, 26);
    ly.position.set(-half - 40, 1, -v); // Y del mundo = -z de la escena
    gridLabels.add(ly);
  }
  const unitX = makeLabelSprite("X (mm)", "#e5484d", outline, 30);
  unitX.position.set(half - 60, 1, half + 78);
  const unitY = makeLabelSprite("Y (mm)", "#30a46c", outline, 30);
  unitY.position.set(-half - 40, 1, -half - 40);
  gridLabels.add(unitX, unitY);

  // indicador de ejes en la esquina delantera izquierda de la grilla (X rojo, Y verde, Z azul)
  const o = new THREE.Vector3(-half + 20, 0, half - 20);
  const axes = [
    { dir: new THREE.Vector3(1, 0, 0), color: 0xe5484d, css: "#e5484d", label: "X" },
    { dir: new THREE.Vector3(0, 0, -1), color: 0x30a46c, css: "#30a46c", label: "Y" },
    { dir: new THREE.Vector3(0, 1, 0), color: 0x3e63dd, css: "#3e63dd", label: "Z" },
  ];
  for (const a of axes) {
    const arrow = new THREE.ArrowHelper(a.dir, o, 130, a.color, 26, 14);
    gridLabels.add(arrow);
    const lab = makeLabelSprite(a.label, a.css, outline, 40);
    lab.position.copy(o).add(a.dir.clone().multiplyScalar(165));
    gridLabels.add(lab);
  }
  scene.add(gridLabels);
}
function applyTheme(theme, persist) {
  const light = theme === "light";
  document.documentElement.dataset.theme = light ? "light" : "dark";
  const btn = document.getElementById("themeBtn");
  if (btn) {
    btn.textContent = light ? "☀️" : "🌙";
    btn.title = light ? "Cambiar a tema oscuro" : "Cambiar a tema claro";
  }
  buildGrid(light ? "light" : "dark");
  if (persist) { try { localStorage.setItem(THEME_KEY, light ? "light" : "dark"); } catch {} }
}
{
  const legend = document.createElement("div");
  legend.className = "grid-legend";
  legend.textContent = `Cuadrícula: 1 cuadro = ${GRID_CELL_MM} mm · cotas cada 100 mm`;
  container.appendChild(legend);
}
applyTheme(document.documentElement.dataset.theme === "light" ? "light" : "dark", false);
document.getElementById("themeBtn")?.addEventListener("click", () => {
  applyTheme(document.documentElement.dataset.theme === "light" ? "dark" : "light", true);
});

const armGroup = new THREE.Group();
scene.add(armGroup);

// Modelo 3D real (piezas STL exportadas de Fusion 360). Se carga aparte
// porque tarda (13 mallas) — mientras carga se ve un "Cargando..." (no el
// modelo de cilindros genericos); ese generico solo aparece si la carga
// real llega a fallar, como respaldo.
let realRobot = null;
let realRobotFailed = false;
loadRobotModel()
  .then((robot) => {
    realRobot = robot;
    armGroup.add(robot.meshRoot);
    document.getElementById("modelLoading").hidden = true;
    log("Modelo 3D real del brazo cargado");
    snapFrameNext = true;
    updateArmVisual();
  })
  .catch((err) => {
    realRobotFailed = true;
    document.getElementById("modelLoading").hidden = true;
    log(`No se pudo cargar el modelo 3D real, se usa el generico de respaldo (${err.message})`, true);
    updateArmVisual();
  });

// angleDeg: angulo J_i tal como lo maneja el resto de la app (convencion de
// la tabla DH). El CAD se exporto en una pose especifica (no en q=0 de la
// tabla DH, que ademas ni es una pose real alcanzable), asi que el angulo
// que se le pasa al modelo real es la DIFERENCIA contra esa pose. Si algun
// eje se ve invertido o parte de una pose rara cuando lo pruebes, este es
// el lugar para ajustar signo/offset de ese eje puntual.
function updateRealRobotPose(anglesDeg) {
  if (!realRobot) return;
  const deltaRad = JOINT_LINK_ORDER.map((_, i) =>
    THREE.MathUtils.degToRad((anglesDeg[i] ?? 0) - HOME_ANGLES[i])
  );
  setJointAngles(realRobot, deltaRad);
}

const linkMaterial = new THREE.MeshStandardMaterial({ color: 0x6b7690, metalness: 0.3, roughness: 0.5 });
const jointMaterial = new THREE.MeshStandardMaterial({ color: 0xff8a3d, metalness: 0.2, roughness: 0.4 });
const endEffectorMaterial = new THREE.MeshStandardMaterial({ color: 0x3d9bff, metalness: 0.2, roughness: 0.4 });
const gripperMaterial = new THREE.MeshStandardMaterial({ color: 0xe8ecf3, metalness: 0.4, roughness: 0.3 });
const collisionMaterial = new THREE.MeshStandardMaterial({ color: 0xff2244, emissive: 0x550011, metalness: 0.2, roughness: 0.4 });

// Los 6 joints usan el mismo NEMA17 + reductor planetario (mismo motor en
// toda la cadena), asi que la carcasa debe verse igual de grande en los 6,
// no escalada por la longitud del tramo. Radio basado en el tamaño real de
// un NEMA17 (cara de montaje 42.3x42.3mm). Los tubos que conectan las
// carcasas tambien son uniformes entre si, solo mas delgados que la carcasa.
const LINK_RADIUS = [15, 15, 15, 15, 15, 15];
const JOINT_RADIUS = [26, 26, 26, 26, 26, 26];

const FINGER_LENGTH = 40;
const FINGER_TIP_PUSH = 65; // cuanto sacarlos hacia adelante para que no queden metidos en la malla real del gripper
const FINGER_TWIST = Math.PI / 2; // giro extra sobre su propio eje largo, a ojo
const FINGER_TWIST2 = Math.PI / 2; // segundo giro (vertical -> horizontal), a ojo
const FINGER_CLOSED_GAP = 8;   // separacion del centro cuando esta cerrada (mm)
const FINGER_OPEN_GAP = 30;    // separacion del centro cuando esta abierta (mm)

// Coordenadas del brazo (mm, Z arriba, las del CAD y la cinematica) -> escena Three.js (Y arriba). El modelo 3D real
// (robotModel.js) rota el CAD -90 grados sobre X: (x, y, z) -> (x, z, -y). Esta funcion tiene que usar la MISMA
// conversion o lo que se dibuje con ella (recuadro, encuadre) queda espejado respecto al brazo que se ve.
// MESH_LIFT_MM (robotModel.js) sube el modelo el espesor de la base para que apoye sobre la grilla.
function vecToThree(v) {
  return new THREE.Vector3(v.x, v.z, -v.y);
}

// Un punto del mundo (mm) tal como se ve en pantalla: mismo lugar que el modelo real.
function worldPointToScene(p) {
  const v = vecToThree(p);
  v.y += MESH_LIFT_MM;
  return v;
}

// Las piezas se crean UNA sola vez aca y de ahi en adelante solo se
// reposicionan/reescalan/reorientan cada frame — antes se creaba geometria
// nueva (new THREE.CylinderGeometry(...) etc.) en cada frame de cada
// animacion (hasta 60/seg) y nunca se liberaba de la GPU, lo que iba
// acumulando memoria hasta que el navegador se ponia lento o se trababa.
const UP = new THREE.Vector3(0, 1, 0);

const linkMeshes = LINK_RADIUS.map((r) => {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 1, 16), linkMaterial);
  armGroup.add(mesh);
  return mesh;
});

const jointMeshes = JOINT_RADIUS.map((jr, i) => {
  const isEnd = i === JOINT_RADIUS.length - 1;
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(jr, jr, jr * 1.7, 20), isEnd ? endEffectorMaterial : jointMaterial);
  armGroup.add(mesh);
  return mesh;
});

const tipMesh = new THREE.Mesh(new THREE.SphereGeometry(JOINT_RADIUS[JOINT_RADIUS.length - 1], 16, 16), endEffectorMaterial);
armGroup.add(tipMesh);

const fingerMeshes = [-1, 1].map(() => {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(7, FINGER_LENGTH, 10), gripperMaterial);
  armGroup.add(mesh);
  return mesh;
});

// Marcador/esfero sujeto por la pinza (herramientas "marcador" y "linea"): un cilindro con punta que llega hasta la punta de
// la herramienta (toolSpec), para que se vea donde marca de verdad. En "marcador" va de costado, cruzado entre los dedos.
const markerGroup = new THREE.Group();
const markerBody = new THREE.Mesh(new THREE.CylinderGeometry(4.5, 4.5, 1, 14), new THREE.MeshStandardMaterial({ color: 0xd6336c, metalness: 0.1, roughness: 0.5 }));
const markerNib = new THREE.Mesh(new THREE.ConeGeometry(4.5, 12, 14), new THREE.MeshStandardMaterial({ color: 0x1b1f2a, metalness: 0.1, roughness: 0.6 }));
markerGroup.add(markerBody, markerNib);
markerGroup.visible = false;
armGroup.add(markerGroup);

// pivotPos: pivote de J6 en la escena; quat: orientacion del ultimo eslabon (vectores locales del CAD -> escena).
const MARKER_BASE_RADIUS = 4.5; // radio con el que se crearon markerBody/markerNib (ver mas abajo): el resto se escala contra esto
const PAINT_COLORS = { marcador: 0xd6336c, linea: 0xd6336c, brocha: 0xe8590c, rodillo: 0x1971c2, aerografo: 0x2f9e44 };

// ---------- Formas 3D de Brocha/Rodillo/Aerógrafo: cada una con una silueta reconocible (no el mismo lápiz genérico), y
// orientadas con la orientacion REAL de la muñeca (incluido el giro de J6 que resuelve inverseKinematicsToolRoll), no solo
// "apuntando hacia dir" — asi la brocha se ve de canto en la direccion real del trazo, y el rodillo con su eje real. ----------
function orientAlongLocalY(mesh, axisWorld, center, length) {
  mesh.position.copy(center);
  mesh.quaternion.setFromUnitVectors(UP, axisWorld);
  mesh.scale.y = length;
}
// mesh: geometria "unitaria" (1x1x1). ejes = base ortonormal (mundo) que se mapea a (X, Y, Z) LOCALES de la geometria.
function orientBasis(mesh, ex, ey, ez, center, sx, sy, sz) {
  mesh.position.copy(center);
  mesh.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(ex, ey, ez));
  mesh.scale.set(sx, sy, sz);
}
const paintMat = (color) => new THREE.MeshStandardMaterial({ color, metalness: 0.15, roughness: 0.55 });

// Brocha/pincel: mango + virola metalica + cerdas (una placa plana, no redonda: se ve de canto en la direccion del trazo).
const brochaGroup = new THREE.Group();
const brochaHandle = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 12), paintMat(0x8a5a2b));
const brochaFerrule = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 12), paintMat(0xadb5bd));
const brochaBristles = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), paintMat(0xe8590c));
[brochaHandle, brochaFerrule, brochaBristles].forEach((m) => { m.visible = true; brochaGroup.add(m); });
brochaGroup.visible = false;
armGroup.add(brochaGroup);

// Rodillo: mango + eje metalico + el cilindro que pinta, CRUZADO (su eje va en la direccion "de canto", perpendicular a
// por donde avanza), como un rodillo de pintar de verdad.
const rodilloGroup = new THREE.Group();
const rodilloHandle = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 10), paintMat(0x495057));
const rodilloAxle = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 8), paintMat(0x868e96));
const rodilloCore = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 18), paintMat(0x1971c2));
[rodilloHandle, rodilloAxle, rodilloCore].forEach((m) => rodilloGroup.add(m));
rodilloGroup.visible = false;
armGroup.add(rodilloGroup);

// Aerografo: cuerpo (deposito) + boquilla + un cono translucido que muestra hasta donde llega el rociado (standoffMm).
const aeroGroup = new THREE.Group();
const aeroBody = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 14), paintMat(0x343a40));
const aeroNozzle = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 14), paintMat(0x868e96));
const aeroSpray = new THREE.Mesh(
  new THREE.CylinderGeometry(1, 0.08, 1, 20, 1, true),
  new THREE.MeshBasicMaterial({ color: 0x2f9e44, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false })
);
[aeroBody, aeroNozzle, aeroSpray].forEach((m) => aeroGroup.add(m));
aeroGroup.visible = false;
armGroup.add(aeroGroup);

// Cámara/teléfono (pestaña Trípode): soporte + cuerpo chato tipo celular + lente — placeholder genérico hasta tener
// el soporte físico real armado (tripod.camLen ajusta cuánto sobresale, ver toolSpec()).
const camGroup = new THREE.Group();
const camMount = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 10), paintMat(0x495057));
const camBody = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), paintMat(0x1b1f2a));
const camLens = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 20), paintMat(0x0a0d12));
[camMount, camBody, camLens].forEach((m) => camGroup.add(m));
camGroup.visible = false;
armGroup.add(camGroup);

// Marcador del objetivo (pestaña Trípode): una esfera chica en tripod.target, para ver dónde quedó fijado.
const tripodTargetMarker = new THREE.Mesh(
  new THREE.SphereGeometry(12, 16, 16),
  new THREE.MeshBasicMaterial({ color: 0xff4d4f, transparent: true, opacity: 0.85 })
);
tripodTargetMarker.visible = false;
scene.add(tripodTargetMarker);
function updateTripodMarker() {
  tripodTargetMarker.visible = isTripodTab() && !!tripod.target;
  if (tripod.target) tripodTargetMarker.position.copy(worldPointToScene(tripod.target));
  updateTripodDimension();
  updateTripodPreview();
}

// Cota en XY (pestaña Trípode): línea punteada + etiqueta con la distancia horizontal entre la base del brazo (X=0,
// Y=0) y el objetivo, proyectada al piso (sin contar la altura) — para ver de un vistazo si el objetivo queda a una
// distancia razonable del brazo, como una cota de plano.
let tripodDimGroup = null;
function updateTripodDimension() {
  if (tripodDimGroup) {
    scene.remove(tripodDimGroup);
    tripodDimGroup.traverse((o) => {
      if (o.material) { o.material.map?.dispose(); o.material.dispose(); }
      if (o.geometry) o.geometry.dispose();
    });
    tripodDimGroup = null;
  }
  if (!isTripodTab() || !tripod.target) return;
  const base = { x: 0, y: 0, z: 0 };
  const flatTarget = { x: tripod.target.x, y: tripod.target.y, z: 0 };
  const dist = Math.hypot(flatTarget.x - base.x, flatTarget.y - base.y);
  const p0 = worldPointToScene(base), p1 = worldPointToScene(flatTarget);
  tripodDimGroup = new THREE.Group();
  const line = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([p0, p1]),
    new THREE.LineDashedMaterial({ color: 0xffd166, dashSize: 14, gapSize: 8, transparent: true, opacity: 0.85 })
  );
  line.computeLineDistances();
  tripodDimGroup.add(line);
  const label = makeLabelSprite(`${dist.toFixed(0)} mm`, "#ffd166", "rgba(11,14,20,0.85)", 26);
  label.position.copy(p0).lerp(p1, 0.5);
  label.position.y += 10; // que no quede tapada por la linea/la grilla
  tripodDimGroup.add(label);
  scene.add(tripodDimGroup);
}

// Vista previa naranja punteada (mismo lenguaje visual que Dibujo/Pintura) del recorrido configurado en Órbita/
// Paneo/Acercamiento-Alejamiento, ANTES de grabarlo — se recalcula con los mismos numeros exactos que después
// ejecuta "Grabar movimiento" (tripodMovePath), así lo que se ve es lo que va a pasar.
let tripodPreviewGroup = null;
function updateTripodPreview() {
  if (tripodPreviewGroup) {
    scene.remove(tripodPreviewGroup);
    tripodPreviewGroup.traverse((o) => {
      if (o.material) { o.material.map?.dispose(); o.material.dispose(); }
      if (o.geometry) o.geometry.dispose();
    });
    tripodPreviewGroup = null;
  }
  if (!isTripodTab() || !tripod.target) return;
  const path = tripodMovePath();
  if (!path || path.length < 2) return;
  const pts = path.map((t) => worldPointToScene(t.pos));
  const line = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints(pts),
    new THREE.LineDashedMaterial({ color: 0xff8a3d, dashSize: 14, gapSize: 8, transparent: true, opacity: 0.9 })
  );
  line.computeLineDistances();
  tripodPreviewGroup = new THREE.Group();
  tripodPreviewGroup.add(line);
  // Un punto marca el ARRANQUE (distinto del final) para que se vea el sentido del recorrido, no solo la forma.
  const startDot = new THREE.Mesh(new THREE.SphereGeometry(7, 12, 12), new THREE.MeshBasicMaterial({ color: 0xff8a3d }));
  startDot.position.copy(pts[0]);
  tripodPreviewGroup.add(startDot);
  scene.add(tripodPreviewGroup);
}

function updateMarker(pivotPos, quat) {
  const mode = tool.mode;
  markerGroup.visible = (mode === "marcador" || mode === "linea") && !!quat;
  brochaGroup.visible = mode === "brocha" && !!quat;
  rodilloGroup.visible = mode === "rodillo" && !!quat;
  aeroGroup.visible = mode === "aerografo" && !!quat;
  camGroup.visible = mode === "camara" && !!quat;
  if (!quat) return;
  const local = (v) => new THREE.Vector3(v[0], v[1], v[2]).applyQuaternion(quat);

  if (markerGroup.visible) {
    let start, dir, len, radius = MARKER_BASE_RADIUS;
    if (mode === "marcador") {
      const d = TOOL_SIDES[tool.side];
      dir = local(d).normalize();
      const grip = pivotPos.clone().add(local([-tool.gripMm, 0, 0]));
      start = grip.clone().addScaledVector(dir, -25); // sobresale un poco del lado contrario al agarre
      len = tool.markerMm + 25;
    } else {
      dir = local([-1, 0, 0]).normalize();
      start = pivotPos.clone().addScaledVector(dir, 80); // por donde lo agarran los dedos
      len = Math.max(30, GRIPPER_TOOL_MM + tool.markerMm - 80);
    }
    const bodyLen = Math.max(1, len - 12);
    const rs = radius / MARKER_BASE_RADIUS;
    markerGroup.position.copy(start);
    markerGroup.quaternion.setFromUnitVectors(UP, dir);
    markerBody.scale.set(rs, bodyLen, rs);
    markerBody.position.set(0, bodyLen / 2, 0);
    markerNib.position.set(0, bodyLen + 6, 0);
    markerNib.scale.set(rs, 1, rs);
    const color = PAINT_COLORS[mode] ?? 0xd6336c;
    markerBody.material.color.setHex(color);
    markerNib.material.color.setHex(0x1b1f2a);
    return;
  }

  // F = hacia donde apunta (sale de la pinza); S = "de canto" (la referencia que orienta J6, ver rollAngleFor); U = el
  // tercer eje. Con esta base la brocha/rodillo se ven realmente de canto en la direccion resuelta, no solo apuntando.
  const F = local([-1, 0, 0]).normalize();
  const S = local([0, 1, 0]).normalize();
  const U = new THREE.Vector3().crossVectors(F, S).normalize();
  const tip = pivotPos.clone().addScaledVector(F, UNION_END_MM);

  if (mode === "brocha") {
    const w = Math.max(6, paintCfg.brochaWidth);
    const bristleLen = Math.min(paintCfg.brochaLen * 0.4, 22);
    const handleLen = Math.max(4, paintCfg.brochaLen - bristleLen - 6);
    orientAlongLocalY(brochaHandle, F, tip.clone().addScaledVector(F, handleLen / 2), handleLen);
    brochaHandle.scale.x = brochaHandle.scale.z = 3.2;
    const ferruleLen = 7;
    orientAlongLocalY(brochaFerrule, F, tip.clone().addScaledVector(F, handleLen + ferruleLen / 2), ferruleLen);
    brochaFerrule.scale.x = brochaFerrule.scale.z = 4.2;
    const tipCenter = tip.clone().addScaledVector(F, handleLen + ferruleLen + bristleLen / 2);
    const T = new THREE.Vector3().crossVectors(S, F).normalize(); // S x F (no F x S = U): que la base (S,F,T) quede derecha
    orientBasis(brochaBristles, S, F, T, tipCenter, w, bristleLen, 3.5);
  } else if (mode === "rodillo") {
    // El borde LEJANO del cilindro (el que toca la pared) tiene que quedar EXACTO en tip+F*rodilloLen: ahi es donde
    // toolSpec() pone la punta real (offset = UNION_END_MM+rodilloLen), que es donde va el recuadro rojo — antes el
    // centro del rodillo quedaba ahi, y el recuadro cruzaba por el medio del cilindro en vez de tocar su superficie.
    const radius = Math.max(6, paintCfg.rodilloRadius);
    const rollerCenter = tip.clone().addScaledVector(F, paintCfg.rodilloLen - radius);
    const handleLen = Math.max(4, paintCfg.rodilloLen - radius * 2); // el mango llega hasta el borde CERCANO del cilindro
    orientAlongLocalY(rodilloHandle, F, tip.clone().addScaledVector(F, handleLen / 2), handleLen);
    rodilloHandle.scale.x = rodilloHandle.scale.z = 2.2;
    const axleLen = paintCfg.rodilloWidth + 10;
    orientAlongLocalY(rodilloAxle, S, rollerCenter, axleLen);
    rodilloAxle.scale.x = rodilloAxle.scale.z = 1.4;
    orientAlongLocalY(rodilloCore, S, rollerCenter, paintCfg.rodilloWidth);
    rodilloCore.scale.x = rodilloCore.scale.z = radius;
  } else if (mode === "aerografo") {
    // El cuerpo+boquilla suman EXACTO paintCfg.nozzleLen (igual que toolSpec(): offset = UNION_END_MM + nozzleLen +
    // standoffMm) para que el cono de rociado termine EXACTO donde toolTipFrom() ubica la punta real — ahi es donde
    // va el recuadro rojo, no en la boquilla: antes el cuerpo/boquilla "visuales" eran mas largos que los reales y el
    // cono quedaba 40 mm mas lejos que la punta de verdad.
    const nozzleLenVisual = Math.max(4, paintCfg.nozzleLen * 0.25);
    const bodyLen = Math.max(10, paintCfg.nozzleLen - nozzleLenVisual);
    orientAlongLocalY(aeroBody, F, tip.clone().addScaledVector(F, bodyLen / 2), bodyLen);
    aeroBody.scale.x = aeroBody.scale.z = 9;
    orientAlongLocalY(aeroNozzle, F, tip.clone().addScaledVector(F, bodyLen + nozzleLenVisual / 2), nozzleLenVisual);
    aeroNozzle.scale.x = aeroNozzle.scale.z = 4;
    const nozzleTip = tip.clone().addScaledVector(F, paintCfg.nozzleLen);
    orientAlongLocalY(aeroSpray, F, nozzleTip.clone().addScaledVector(F, paintCfg.standoffMm / 2), paintCfg.standoffMm);
    aeroSpray.scale.x = aeroSpray.scale.z = Math.max(4, paintCfg.boquillaWidth / 2);
  } else if (mode === "camara") {
    // camTip coincide con el offset real de toolSpec() (UNION_END_MM + camLen desde el pivote): ahi es donde apunta
    // el lente, que es el punto que usa toda la cinematica de Tripode (runCameraTargets).
    const camTip = tip.clone().addScaledVector(F, tripod.camLen);
    const phoneThickness = 9, phoneW = 70, phoneH = 145;
    const mountLen = Math.max(4, tripod.camLen - phoneThickness);
    orientAlongLocalY(camMount, F, tip.clone().addScaledVector(F, mountLen / 2), mountLen);
    camMount.scale.x = camMount.scale.z = 5;
    const bodyCenter = camTip.clone().addScaledVector(F, -phoneThickness / 2);
    // S es el eje que rollAngleFor alinea con "arriba" del mundo (TRIPOD_UP) en cada punto del recorrido — para que
    // el celular quede SIEMPRE derecho (vertical) tiene que ser el lado LARGO (alto) el que va sobre S, no el ancho:
    // por eso phoneH va en la posicion de S y phoneW en la de U (el agarre en si no cambia, S/U siguen siendo los
    // mismos ejes fisicos de la pinza — esto solo cambia CUAL lado del rectangulo es el largo).
    orientBasis(camBody, S, U, F, bodyCenter, phoneH, phoneW, phoneThickness);
    orientAlongLocalY(camLens, F, camTip.clone().addScaledVector(F, -2), 4);
    camLens.scale.x = camLens.scale.z = 9;
  }
  const brochaColor = paintCfg.brochaColor || "#e8590c";
  const rodilloColor = paintCfg.rodilloColor || "#1971c2";
  const aerografoColor = paintCfg.aerografoColor || "#2f9e44";
  brochaBristles.material.color.set(brochaColor);
  rodilloCore.material.color.set(rodilloColor);
  aeroSpray.material.color.set(aerografoColor);
}

// ---------- Herramienta "Ejes": eje XYZ en la punta ----------
// Con la herramienta "Ejes" se dibuja en la punta un gizmo XYZ (X rojo, Y verde, Z azul) FIJO A LA PINZA: gira con la pinza y
// muestra hacia donde se mueve el brazo en el modo "pinza" del mando (X = derecha de la pinza, Y = adelante, Z = arriba
// de la pinza; ver gripperFrameAxes). En modo "mundo" se muestra UN SOLO sistema: los ejes del mundo (X derecha, Y adelante,
// Z arriba, fijos, sin girar con la pinza) en la misma punta; dos sistemas a la vez confundian.
const AXIS_COLORS = { X: 0xe5484d, Y: 0x30a46c, Z: 0x3e63dd };
const AXIS_CSS = { X: "#e5484d", Y: "#30a46c", Z: "#3e63dd" };
const GIZMO_LEN = 70;

function gizmoMaterial(color, opacity) {
  return new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthTest: false, depthWrite: false, toneMapped: false });
}
// flecha que apunta a +Y local (se orienta despues con un quaternion); length en mm
function makeAxisArrow(name, opacity, radius, length) {
  const g = new THREE.Group();
  const mat = gizmoMaterial(AXIS_COLORS[name], opacity);
  const head = length * 0.22;
  const shaft = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length - head, 12), mat);
  shaft.position.y = (length - head) / 2;
  const tip = new THREE.Mesh(new THREE.ConeGeometry(radius * 2.6, head, 14), mat);
  tip.position.y = length - head / 2;
  const label = makeLabelSprite(name, AXIS_CSS[name], "rgba(11,14,20,0.9)", 20);
  label.material.depthTest = false;
  label.position.y = length + 14;
  label.material.opacity = Math.min(1, opacity + 0.2);
  [shaft, tip, label].forEach((o) => { o.renderOrder = 20; g.add(o); });
  return g;
}
const tcpGizmo = new THREE.Group();
const tcpArrows = { X: makeAxisArrow("X", 1, 2.2, GIZMO_LEN), Y: makeAxisArrow("Y", 1, 2.2, GIZMO_LEN), Z: makeAxisArrow("Z", 1, 2.2, GIZMO_LEN) };
Object.values(tcpArrows).forEach((a) => tcpGizmo.add(a));
const worldGizmo = new THREE.Group();
const worldArrows = { X: makeAxisArrow("X", 1, 2.2, GIZMO_LEN), Y: makeAxisArrow("Y", 1, 2.2, GIZMO_LEN), Z: makeAxisArrow("Z", 1, 2.2, GIZMO_LEN) };
Object.values(worldArrows).forEach((a) => worldGizmo.add(a));
[tcpGizmo, worldGizmo].forEach((g) => { g.visible = false; armGroup.add(g); });

const _axisDir = new THREE.Vector3();
function orientArrow(arrow, origin, dirWorld) {
  _axisDir.copy(vecToThree(dirWorld)).normalize();
  arrow.position.copy(origin);
  arrow.quaternion.setFromUnitVectors(UP, _axisDir);
}

function updateAxesGizmo(position, orientation) {
  const on = tool.mode === "ejes";
  const world = gamepadMode === "cartesian";
  tcpGizmo.visible = on && !world;
  worldGizmo.visible = on && world;
  if (!on) return;
  const origin = worldPointToScene(toolTipFrom(position, orientation));
  const f = gripperFrameAxes(orientation);
  if (tcpGizmo.visible) {
    orientArrow(tcpArrows.X, origin, f.X);
    orientArrow(tcpArrows.Y, origin, f.Y);
    orientArrow(tcpArrows.Z, origin, f.Z);
  }
  if (worldGizmo.visible) {
    orientArrow(worldArrows.X, origin, { x: 1, y: 0, z: 0 });
    orientArrow(worldArrows.Y, origin, { x: 0, y: 1, z: 0 });
    orientArrow(worldArrows.Z, origin, { x: 0, y: 0, z: 1 });
  }
}

function updateGripper(tipWorld, yAxis, zAxis, gripperT) {
  if (!yAxis || !zAxis) return;
  const gap = FINGER_CLOSED_GAP + (FINGER_OPEN_GAP - FINGER_CLOSED_GAP) * gripperT;
  // Base rigida completa a partir SOLO de los ejes de la pinza (zAxis,
  // yAxis ya vienen rotados por el quaternion acumulado de los 6 joints) —
  // nada de "arriba del mundo" aca, para que las pinzas queden pegadas al
  // gripper y roten UNICAMENTE cuando el gripper rota, sin bamboleo al
  // mover otros joints.
  const sideAxis = new THREE.Vector3().crossVectors(zAxis, yAxis).normalize();
  const fingerUp = new THREE.Vector3().crossVectors(sideAxis, zAxis).normalize();
  const baseQuat = new THREE.Quaternion().setFromRotationMatrix(
    new THREE.Matrix4().makeBasis(sideAxis, zAxis, fingerUp)
  );
  const twist = new THREE.Quaternion().setFromAxisAngle(zAxis, FINGER_TWIST);

  [-1, 1].forEach((side, idx) => {
    const finger = fingerMeshes[idx];
    const sideOffset = sideAxis.clone().multiplyScalar(side * gap);
    const forwardOffset = zAxis.clone().multiplyScalar(FINGER_LENGTH / 2 + FINGER_TIP_PUSH);
    finger.position.copy(tipWorld).add(sideOffset).add(forwardOffset);
    finger.quaternion.copy(twist).multiply(baseQuat);
  });
}

// Distancia minima entre dos segmentos 3D (p1-q1 y p2-q2). Se usa para
// detectar si dos tramos NO adyacentes del brazo se acercan lo suficiente
// como para chocar entre si (tramos adyacentes comparten un joint y
// siempre se "tocan" ahi, por eso se excluyen en findCollisions).
function segmentDistance(p1, q1, p2, q2) {
  const d1 = q1.clone().sub(p1);
  const d2 = q2.clone().sub(p2);
  const r = p1.clone().sub(p2);
  const a = d1.dot(d1);
  const e = d2.dot(d2);
  const f = d2.dot(r);
  const EPS = 1e-8;
  let s, t;
  if (a <= EPS && e <= EPS) {
    return p1.distanceTo(p2);
  }
  if (a <= EPS) {
    s = 0;
    t = THREE.MathUtils.clamp(f / e, 0, 1);
  } else {
    const c = d1.dot(r);
    if (e <= EPS) {
      t = 0;
      s = THREE.MathUtils.clamp(-c / a, 0, 1);
    } else {
      const b = d1.dot(d2);
      const denom = a * e - b * b;
      s = denom !== 0 ? THREE.MathUtils.clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = THREE.MathUtils.clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = THREE.MathUtils.clamp((b - c) / a, 0, 1);
      }
    }
  }
  const c1 = p1.clone().add(d1.multiplyScalar(s));
  const c2 = p2.clone().add(d2.multiplyScalar(t));
  return c1.distanceTo(c2);
}

// Marca que segmentos (indice 0..5) participan en un posible choque,
// tratando cada tramo como una capsula (segmento + radio del joint, que es
// la parte mas ancha del brazo, para ser conservador con el margen).
function findCollisions(p) {
  const flags = new Array(p.length - 1).fill(false);
  for (let i = 0; i < p.length - 1; i++) {
    for (let j = i + 2; j < p.length - 1; j++) {
      const dist = segmentDistance(p[i], p[i + 1], p[j], p[j + 1]);
      const threshold = (JOINT_RADIUS[i] ?? 16) + (JOINT_RADIUS[j] ?? 16);
      if (dist < threshold) {
        flags[i] = true;
        flags[j] = true;
      }
    }
  }
  return flags;
}

// Ajusta distancia y centro de la camara para que el brazo siempre quepa en
// la ventana, sin importar la pose. Mantiene el angulo desde el que el
// usuario esta viendo (no resetea la rotacion manual), solo mueve la camara
// a lo largo de esa misma direccion y recentra el punto que mira.
let snapFrameNext = true; // la proxima vez, saltar directo al encuadre en vez de acercarse de a poco
function autoFrame(points) {
  if (cameraFollowSuspended) return; // el usuario ya esta manejando la camara a mano (ver "🎥 Centrar")
  const p = points.map(vecToThree);
  const box = new THREE.Box3();
  p.forEach((pt) => box.expandByPoint(pt));
  // Con el modelo 3D real cargado, el tamaño/forma visible ya no coincide
  // exactamente con el esqueleto DH (grosor real de las piezas, la pinza,
  // etc.) — se une la caja real de las mallas para que el encuadre nunca
  // deje partes del brazo real fuera de la vista.
  if (realRobot) {
    realRobot.meshRoot.updateMatrixWorld(true);
    const meshBox = new THREE.Box3().setFromObject(realRobot.meshRoot);
    if (!meshBox.isEmpty()) box.union(meshBox);
  }
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3());
  const radius = Math.max(size.length() / 2, 80); // margen minimo para poses muy plegadas

  const dir = camera.position.clone().sub(controls.target);
  const safeDir = dir.length() > 1 ? dir.normalize() : new THREE.Vector3(1, 0.8, 1).normalize();

  const vFov = (camera.fov * Math.PI) / 180;
  const hFov = 2 * Math.atan(Math.tan(vFov / 2) * camera.aspect);
  const fovRad = Math.min(vFov, hFov); // en un panel angosto manda el ancho: asi la pinza no se sale por los lados
  const distance = (radius / Math.sin(fovRad / 2)) * 1.08; // el radio sale de la caja que envuelve todo el brazo; 8% de margen

  const desiredPos = center.clone().add(safeDir.multiplyScalar(distance));
  // Al arrancar (o al cambiar el tamaño del visor) se encuadra de una vez: con el 8% por cuadro de abajo, un brazo alto
  // que no cabia en la camara inicial quedaba cortado hasta que se movia algo.
  const k = snapFrameNext ? 1 : 0.08;
  snapFrameNext = false;
  controls.target.lerp(center, k);
  camera.position.lerp(desiredPos, k);
}

function rebuildArmMesh(points, frameOrientations, orientation, gripperT, anglesDeg) {
  // El eje "arriba" del panel Three.js es Y; la cinematica DH que calculamos
  // usa Z como vertical (convencion robotica), asi que se remapea Z->Y aqui.
  const p = points.map(vecToThree);
  const colliding = findCollisions(p);

  const showPrimitive = !realRobot && realRobotFailed;
  for (let i = 0; i < p.length - 1; i++) {
    const start = p[i];
    const end = p[i + 1];
    const dist = start.distanceTo(end);

    const link = linkMeshes[i];
    if (showPrimitive && dist > 0.5) {
      link.visible = true;
      link.scale.set(1, dist, 1);
      link.position.copy(start).lerp(end, 0.5);
      link.quaternion.setFromUnitVectors(UP, end.clone().sub(start).normalize());
      link.material = colliding[i] ? collisionMaterial : linkMaterial;
    } else {
      link.visible = false;
    }

    // La carcasa del motor es un cilindro corto orientado segun su propio
    // eje de giro real (columna Z del frame DH en ese punto), no una bola.
    // Como los alpha de la tabla son +-90 entre joints consecutivos, estos
    // ejes quedan perpendiculares entre si y eso es lo que dibuja el codo
    // en "L" que se ve en el brazo real, en vez de una curva suave.
    const rotAxis = frameOrientations && frameOrientations[i]
      ? vecToThree(frameOrientations[i].zAxis).normalize()
      : UP;
    const joint = jointMeshes[i];
    joint.visible = showPrimitive;
    if (showPrimitive) {
      joint.position.copy(start);
      joint.quaternion.setFromUnitVectors(UP, rotAxis);
      joint.material = colliding[i] ? collisionMaterial : (i === p.length - 2 ? endEffectorMaterial : jointMaterial);
    }
  }

  const dhTip = p[p.length - 1];
  tipMesh.visible = showPrimitive;
  if (showPrimitive) tipMesh.position.copy(dhTip);

  if (realRobot && anglesDeg) updateRealRobotPose(anglesDeg);

  // La pinza (dedos abrir/cerrar) sigue la posicion REAL de la pieza
  // gripper-1 una vez que el modelo 3D real esta cargado; antes de eso,
  // o si por algo no cargo, sigue el esqueleto DH como antes.
  let gripTip = dhTip;
  let yAxis = orientation ? vecToThree(orientation.yAxis).normalize() : null;
  let zAxis = orientation ? vecToThree(orientation.zAxis).normalize() : null;
  if (realRobot && realRobot.tipWorld) {
    gripTip = realRobot.tipWorld.pos;
    // "Adelante" de la pinza real resulto ser el eje X local (no Z) de la
    // cadena acumulada de rotaciones — ajustado a ojo tras ver que con Z
    // los dedos quedaban verticales con la mano horizontal.
    yAxis = new THREE.Vector3(0, 0, 1).applyQuaternion(realRobot.tipWorld.quat);
    zAxis = new THREE.Vector3(-1, 0, 0).applyQuaternion(realRobot.tipWorld.quat);
  }
  updateGripper(gripTip, yAxis, zAxis, gripperT);
  updateMarker(gripTip, realRobot && realRobot.tipWorld ? realRobot.tipWorld.quat : null);

  return colliding.some(Boolean);
}

// Declaradas ACA (antes de animate()) a proposito: animate() se invoca de
// forma sincrona un par de lineas mas abajo, y llama a pollGamepad() en cada
// frame desde el primer momento. Si estas "let" quedaran declaradas mas
// abajo en el archivo (donde esta el resto de la logica del gamepad), esa
// primera llamada sincrona explotaria con "Cannot access before
// initialization" (temporal dead zone) y frenaria TODO el script, incluido
// el render loop — asi paso la primera vez.
let gamepadMode = "joint"; // "joint" | "cartesian"
let gamepadPrevButtons = [];
let gamepadTargetAngles = null; // pose objetivo acumulada en modo articulacion
let gamepadTargetPos = null;    // {x,y,z} de la PUNTA acumulado en modo cartesiano
let gamepadTargetDir = null;    // direccion de la herramienta que se mantiene durante el jog cartesiano (apunta de la muñeca a la punta)
let gamepadTargetOrientation = null; // orientacion a mantener durante el jog cartesiano/pinza (ver inverseKinematicsLeveled)
let gamepadTargetJ6 = null;     // grados de J6 acumulados con los gatillos en Pintura (cartesiano/pinza): ver jog de J6 mas abajo
let gamepadLastPoll = 0;
let wsGamepadState = null; // ultimo snapshot recibido por WebSocket: {connected, name, axes, buttons}
let wasGamepadConnected = false;
// Por Bluetooth el mando puede "rebotar" un boton (varias transiciones
// presionado/soltado en menos de un segundo por un solo apretón real —
// interferencia Wi-Fi/Bluetooth del propio chip de la Raspberry). Sin este
// cooldown, un numero par de rebotes cancela el cambio y parece que el
// boton no hizo nada. 350ms es mas que suficiente para que pase un rebote
// completo y sigue siendo instantaneo para quien lo aprieta.
const GAMEPAD_BTN_COOLDOWN_MS = 350;
let lastModeToggleAt = 0;
let lastGripperToggleAt = 0;
let lastHomeToggleAt = 0;
let lastSaveAt = 0;
let lastPauseAt = 0;
let lastSetZAt = 0;
let lastOrbitAt = 0;
const ORBIT_RATE = 1.8; // rad/s a fondo de stick
let prevTouchClick = false;
let lastCollisionRumbleAt = 0;
let lastGamepadInputAt = 0; // ultima vez que el mando empujo un joint o un eje cartesiano
let collisionRumbleOn = (() => {
  try { return localStorage.getItem("cobot_collision_rumble") !== "0"; } catch { return true; }
})();
let rumbleNoTokenWarned = false;
const COLLISION_RUMBLE_REPEAT_MS = 1200; // mientras se sigue empujando dentro de la colision

// Recuadro rojo del area de dibujo (se arma en la seccion Dibujo). Se declara aca porque animate() corre
// antes de que se evalue esa seccion.
const drawArea = new THREE.Group();
drawArea.visible = false;
scene.add(drawArea);
let drawAreaTick = null;

function animate(now) {
  requestAnimationFrame(animate);
  stepJogDisplay(now || performance.now(), false);
  pollGamepad(now || performance.now());
  if (drawAreaTick) drawAreaTick();
  controls.update();
  updateWallSides();
  renderer.render(scene, camera);
}
animate();

window.addEventListener("resize", () => {
  camera.aspect = container.clientWidth / container.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(container.clientWidth, container.clientHeight);
  snapFrameNext = true;
  updateArmVisual();
});

// ---------- Backend (demo): envia la pose calculada a /api/pose ----------

let sendTimer = null;
function sendPoseToBackend(position) {
  clearTimeout(sendTimer);
  sendTimer = setTimeout(async () => {
    try {
      const res = await fetch("/api/pose", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ angles: state.angles, position, gripper_open: state.gripperOpen }),
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
    } catch (e) {
      log(`No se pudo enviar la pose al backend (${e.message})`, true);
    }
  }, 150);
}

function setBackendBadge(text, cls) {
  const badge = document.getElementById("backendBadge");
  badge.textContent = text;
  badge.className = `backend-badge ${cls}`;
}

// El paro de emergencia manda sobre el badge de estado: si esta activo no lo
// pisamos con el estado de conexion.
function setArmBadge(connected, detail) {
  if (state.estopped) return;
  const badge = document.getElementById("statusBadge");
  badge.textContent = connected
    ? "🟢 Brazo físico conectado — BTT Octopus Pro"
    : `🟡 Simulación — ${detail || "sin brazo físico conectado"}`;
  badge.classList.toggle("ok", connected);
  badge.classList.toggle("sim", !connected);
}

// "Conectado" = Klipper listo + las 6 articulaciones en printer.cfg + los 6
// TMC2209 contestando por UART. Lo ultimo es lo que distingue "la config
// carga" de "la placa esta realmente cableada y encendida".
let lastConnected = null;

// Velocidad maxima REAL de cada articulacion con motor (grados/s), segun la
// reduccion que Klipper tiene configurada y el tope de RPM del motor. Sin esto
// el jog del gamepad integraba mas rapido de lo que el motor podia seguir: el
// objetivo se le iba adelante y el brazo seguia moviendose segundos despues de
// soltar el stick (y el jog se sentia lento y desfasado).
let realJointMaxVel = null; // { index(0-5): deg/s } solo para joints activos

function updateRealLimits(s) {
  if (!s.gear_ratios || !s.max_motor_rpm) return;
  const caps = {};
  (s.active_joints || []).forEach((name) => {
    const i = Number(name.replace("joint", "")) - 1;
    const ratio = s.gear_ratios[name];
    const rpm = (s.joint_max_rpm && s.joint_max_rpm[name]) || s.max_motor_rpm;
    if (i >= 0 && i < 6 && ratio) caps[i] = (rpm * 6) / ratio;
  });
  realJointMaxVel = caps;
  renderJointSpeeds(s);
  renderJogFeel(s);
}

// ---------- Velocidad por motor: sliders que ajustan el tope de RPM de cada motor en el backend ----------
const jspeed = { rows: {}, dragging: false, timer: null, status: null };

function jointSpeedLabel(name, rpm, s) {
  const ratio = s.gear_ratios && s.gear_ratios[name];
  return `${Math.round(rpm)} RPM${ratio ? ` · ${((rpm * 6) / ratio).toFixed(1)}°/s` : ""}`;
}

function renderJointSpeeds(s) {
  const box = document.getElementById("jspeedRows");
  if (!box || !s.joint_max_rpm || !s.max_motor_rpm) return;
  jspeed.status = s;
  const min = s.min_joint_rpm || 5, max = s.max_motor_rpm;
  (s.active_joints || []).forEach((name) => {
    let row = jspeed.rows[name];
    if (!row) {
      const el = document.createElement("div");
      el.className = "jspeed-row";
      const label = document.createElement("span");
      label.className = "jspeed-name";
      label.textContent = `J${name.replace("joint", "")} ${JOINT_NAMES[name] || ""}`;
      const slider = document.createElement("input");
      slider.type = "range";
      slider.step = "1";
      const val = document.createElement("span");
      val.className = "jspeed-val";
      el.append(label, slider, val);
      box.appendChild(el);
      row = jspeed.rows[name] = { el, slider, val };
      slider.addEventListener("input", () => {
        jspeed.dragging = true;
        val.textContent = jointSpeedLabel(name, Number(slider.value), jspeed.status);
      });
      slider.addEventListener("change", () => {
        jspeed.dragging = false;
        sendJointSpeed(name, Number(slider.value));
      });
    }
    row.slider.min = String(min);
    row.slider.max = String(max);
    if (!jspeed.dragging) {
      row.slider.value = String(s.joint_max_rpm[name]);
      row.val.textContent = jointSpeedLabel(name, s.joint_max_rpm[name], s);
      const def = s.joint_default_rpm && s.joint_default_rpm[name];
      row.el.classList.toggle("changed", def !== undefined && Math.abs(def - s.joint_max_rpm[name]) > 0.5);
    }
  });
  const info = document.getElementById("jspeedInfo");
  if (info) {
    info.textContent = (s.active_joints || []).map((n) => `J${n.replace("joint", "")}=${Math.round(s.joint_max_rpm[n])}`).join("  ") + `  (máx ${max} RPM)`;
  }
}

async function sendJointSpeed(name, rpm) {
  if (!real.token) return log("Escribí el token (Motores reales) para cambiar la velocidad de los motores", true);
  try {
    await realPost("/api/joint_speeds", { rpm: { [name]: rpm } });
    log(`⚙️ ${name}: tope de ${Math.round(rpm)} RPM guardado`);
    checkBackendHealth();
  } catch (e) {
    log(`No se pudo cambiar la velocidad: ${e.message}`, true);
    checkBackendHealth();
  }
}

function setupSyncTools() {
  // Home solo animacion: el modelo va a Home y los motores ni se enteran.
  document.getElementById("homeViewBtn").addEventListener("click", () => {
    if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
    if (sequencePlaying) return log("Detené la reproducción antes", true);
    gamepadTargetAngles = null;
    gamepadTargetPos = null;
    gamepadTargetOrientation = null;
    gamepadTargetJ6 = null;
    animateTo([...HOME_ANGLES], { displayOnly: true });
    log("🏠 Modelo llevado a Home SIN mover los motores. Si los motores están físicamente en Home, tocá Sincronizar.");
  });
  document.getElementById("realUnsyncBtn").addEventListener("click", async () => {
    real.token = document.getElementById("realToken").value.trim();
    if (!real.token) return log("Falta el token", true);
    try {
      await realPost("/api/unsync", {});
      log("⛔ Desincronizado: el backend ya no asume en qué pose están los motores. Llevá el modelo a la pose real y tocá Sincronizar.");
      checkBackendHealth();
    } catch (e) {
      log(`No se pudo desincronizar: ${e.message}`, true);
    }
  });
}

// ---------- Respuesta del mando: rampa y cola del jog ----------
const jfeel = { dragging: false, current: null };

function renderJogFeel(s) {
  const f = s.jog_feel;
  if (!f || jfeel.dragging) return;
  jfeel.current = f;
  jogFeelSeen = { ramp: f.ramp_s, look: f.lookahead_s };
  const ramp = document.getElementById("jfeelRamp"), look = document.getElementById("jfeelLook");
  if (!ramp || !look) return;
  ramp.value = String(f.ramp_s);
  look.value = String(f.lookahead_s);
  document.getElementById("jfeelRampVal").textContent = `${f.ramp_s.toFixed(2)} s`;
  document.getElementById("jfeelLookVal").textContent = `${f.lookahead_s.toFixed(2)} s`;
  document.querySelectorAll("#jfeelPresets button").forEach((b) => {
    b.classList.toggle("active", Math.abs(Number(b.dataset.ramp) - f.ramp_s) < 0.005 && Math.abs(Number(b.dataset.look) - f.lookahead_s) < 0.005);
  });
}

async function sendJogFeel(body) {
  if (!real.token) return log("Escribí el token (Motores reales) para cambiar la respuesta del mando", true);
  try {
    const r = await realPost("/api/jog_feel", body);
    log(`🎮 Respuesta del mando: rampa ${r.ramp_s.toFixed(2)} s, cola ${r.lookahead_s.toFixed(2)} s`);
  } catch (e) {
    log(`No se pudo cambiar la respuesta del mando: ${e.message}`, true);
  }
  checkBackendHealth();
}

function setupJogFeel() {
  const ramp = document.getElementById("jfeelRamp"), look = document.getElementById("jfeelLook");
  const show = () => {
    document.getElementById("jfeelRampVal").textContent = `${Number(ramp.value).toFixed(2)} s`;
    document.getElementById("jfeelLookVal").textContent = `${Number(look.value).toFixed(2)} s`;
  };
  [ramp, look].forEach((el) => {
    el.addEventListener("input", () => { jfeel.dragging = true; show(); });
    el.addEventListener("change", () => {
      jfeel.dragging = false;
      sendJogFeel({ ramp_s: Number(ramp.value), lookahead_s: Number(look.value) });
    });
  });
  document.querySelectorAll("#jfeelPresets button").forEach((b) => {
    b.addEventListener("click", () => sendJogFeel({ ramp_s: Number(b.dataset.ramp), lookahead_s: Number(b.dataset.look) }));
  });
}

function setupJointSpeeds() {
  document.getElementById("jspeedResetBtn").addEventListener("click", async () => {
    if (!real.token) return log("Escribí el token (Motores reales) primero", true);
    try {
      await realPost("/api/joint_speeds", { reset: true });
      log("⚙️ Velocidades restablecidas a los valores del archivo de configuración");
      checkBackendHealth();
    } catch (e) {
      log(`No se pudo restablecer: ${e.message}`, true);
    }
  });
}

// Con motores reales, la pose que el backend tiene registrada (la ultima a la que llevo los motores) es la
// verdad: al abrir/recargar la pagina, si la conoce, se toma esa en vez de la guardada en el navegador.
let backendPoseAdopted = false;
function adoptBackendPose(s) {
  // Solo al abrir/recargar la pagina (la primera respuesta del backend). Si se hiciera cada vez que se activan los
  // motores, el modelo saltaria a la pose vieja del backend justo despues de haberlo llevado a Home a mano.
  if (backendPoseAdopted) return;
  backendPoseAdopted = true;
  if (!real.enabled || !Array.isArray(s.robot_angles) || s.robot_angles.length !== 6) return;
  if (!s.robot_angles.every(Number.isFinite) || sequencePlaying || jog.active) return;
  const diff = Math.max(...s.robot_angles.map((a, i) => Math.abs(a - state.displayAngles[i])));
  if (diff < 0.05) return;
  state.angles = [...s.robot_angles];
  state.displayAngles = [...s.robot_angles];
  updateAngleLabels();
  updateArmVisual();
  log(`Pose tomada del backend (los motores estaban ahí; diferencia con la guardada: ${diff.toFixed(1)}°)`);
}

async function checkBackendHealth() {
  try {
    const res = await fetch("/api/status");
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const s = await res.json();
    updateRealLimits(s);
    adoptBackendPose(s);
    if (s.connected) {
      setBackendBadge(
        `🟢 brazo conectado — ${s.joints_configured.length} articulaciones, ${s.drivers_responding.length} drivers`,
        "ok"
      );
    } else {
      setBackendBadge(`🟡 backend ok · ${s.detail}`, "warn");
    }
    setArmBadge(s.connected, s.detail);
    updateRealHint(s);
    // Solo se registra al cambiar, para no llenar el log cada 5 segundos.
    if (lastConnected !== s.connected) {
      log(s.connected ? `Brazo detectado: ${s.detail}` : `Brazo no disponible: ${s.detail}`);
      lastConnected = s.connected;
    }
  } catch (e) {
    setBackendBadge("🔴 backend: sin respuesta", "err");
    setArmBadge(false, "backend sin respuesta");
    lastConnected = null;
  }
}

// ---------- Estado del brazo: cinematica + render + envio ----------

let wasColliding = false;

// Hace vibrar el mando (endpoint del backend, mismo token que Motores reales). No bloquea ni molesta
// si falla: la vibracion es solo una ayuda.
function rumbleGamepad(preset) {
  if (!wsGamepadState || !wsGamepadState.connected) return;
  let token = real.token;
  if (!token) { try { token = localStorage.getItem(TOKEN_KEY) || ""; } catch { token = ""; } }
  if (!token) {
    if (!rumbleNoTokenWarned) {
      rumbleNoTokenWarned = true;
      log("Para que el control vibre, escribi el token en el campo de Motores reales", true);
    }
    return;
  }
  fetch("/api/gamepad/rumble", {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-API-Key": token },
    body: JSON.stringify({ preset }),
  }).catch(() => {});
}

// Vibra al ENTRAR en colision y, mientras se siga empujando el mando dentro de la colision, cada
// COLLISION_RUMBLE_REPEAT_MS. Si el brazo queda quieto en una pose que colisiona no vibra sin parar.
function rumbleForCollision(entered) {
  if (!collisionRumbleOn) return;
  const now = performance.now();
  const pushing = now - lastGamepadInputAt < 300;
  if (entered ? now - lastCollisionRumbleAt < 300 : !(pushing && now - lastCollisionRumbleAt > COLLISION_RUMBLE_REPEAT_MS)) return;
  lastCollisionRumbleAt = now;
  rumbleGamepad("alerta");
}

function updateArmVisual() {
  const { points, position, orientation, frameOrientations } = forwardKinematics(state.displayAngles);
  updateAxesGizmo(position, orientation);
  const skeletonHit = rebuildArmMesh(points, frameOrientations, orientation, state.gripperT, state.displayAngles);
  // El aviso usa el modelo de esferas (piezas reales); el esqueleto solo si ese modelo no cargo.
  const col = collisionModel ? clearance(collisionModel, state.displayAngles) : null;
  const isColliding = col ? col.min < COLLISION_MARGIN_MM : skeletonHit;
  autoFrame(points);

  const readout = document.getElementById("poseReadout");
  const tipPos = toolTipFrom(position, orientation); // lo que se ve/mueve en el cartesiano es la PUNTA, no la muñeca
  readout.textContent = `Punta  X: ${tipPos.x.toFixed(0)}mm   Y: ${tipPos.y.toFixed(0)}mm   Z: ${tipPos.z.toFixed(0)}mm`;

  const collisionBadge = document.getElementById("collisionBadge");
  collisionBadge.hidden = !isColliding;
  if (isColliding) rumbleForCollision(!wasColliding);
  if (isColliding && !wasColliding) {
    log(`⚠️ Riesgo de colisión: ${col ? pairLabel(col.pair) : "dos tramos del brazo se estan tocando"}`, true);
    if (real.enabled) haltMotion("choque detectado en el modelo");
  }
  if (!isColliding && wasColliding) log("Ya no hay riesgo de colisión");
  wasColliding = isColliding;

  sendPoseToBackend(position);
}

function renderJogGrid() {
  const grid = document.getElementById("jogGrid");
  grid.innerHTML = JOINTS.map(
    (j, i) => `
    <div class="jog-row">
      <span class="jog-label">${j.label}</span>
      <button class="jog-btn" data-i="${i}" data-dir="-1">−</button>
      <span class="jog-angle" id="angle-${i}">0°</span>
      <button class="jog-btn" data-i="${i}" data-dir="1">+</button>
    </div>`
  ).join("");

  grid.querySelectorAll(".jog-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
      const i = Number(btn.dataset.i);
      const dir = Number(btn.dataset.dir);
      const j = JOINTS[i];
      const next = state.angles[i] + dir * state.stepDeg;
      const target = [...state.angles];
      target[i] = Math.round(next * 10) / 10;
      animateTo(target);
      log(`${j.label} → ${fmtAngle(target[i])}° (paso ${state.stepDeg}°)`);
    });
  });
}

function setStepDeg(value, { fromPreset = false } = {}) {
  const v = Math.max(0.1, Math.min(1000, Math.round(value * 10) / 10));
  state.stepDeg = v;
  if (preciseMode) document.getElementById("preciseLabel").textContent = `encendido (cada toque = ${preciseStep()})`;
  document.getElementById("stepSlider").value = Math.min(90, v);
  document.getElementById("stepInput").value = v;
  const toggle = document.getElementById("stepToggle");
  toggle.querySelectorAll(".step-btn").forEach((b) => {
    b.classList.toggle("active", fromPreset && Number(b.dataset.deg) === v);
  });
}

function setupStepToggle() {
  const toggle = document.getElementById("stepToggle");
  toggle.querySelectorAll(".step-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      setStepDeg(Number(btn.dataset.deg), { fromPreset: true });
      log(`Paso de jog: ${state.stepDeg}°`);
    });
  });

  const slider = document.getElementById("stepSlider");
  const input = document.getElementById("stepInput");

  slider.addEventListener("input", () => setStepDeg(Number(slider.value)));
  slider.addEventListener("change", () => log(`Paso de jog: ${state.stepDeg}°`));

  input.addEventListener("input", () => {
    if (input.value === "") return;
    setStepDeg(Number(input.value));
  });
  input.addEventListener("change", () => log(`Paso de jog: ${state.stepDeg}°`));
}

function renderTrajectories() {
  const list = loadTrajectories();
  const grid = document.getElementById("trajGrid");
  grid.replaceChildren();
  document.getElementById("trajRestoreBtn").hidden = loadHiddenDefaults().length === 0;
  if (list.length === 0) {
    const empty = document.createElement("div");
    empty.className = "waypoint-empty";
    empty.textContent = "Sin trayectorias. Grabá puntos en la pestaña Libre y guardalos con un nombre, o usá + Pose actual.";
    grid.appendChild(empty);
  }
  list.forEach((t) => {
    const card = document.createElement("div");
    card.className = "traj-btn";
    const icon = document.createElement("span");
    icon.className = "traj-icon";
    icon.textContent = t.icon || "🎬";
    const name = document.createElement("span");
    name.textContent = t.name;
    card.append(icon, name);
    const isSequence = Array.isArray(t.points);
    if (isSequence) {
      const count = document.createElement("span");
      count.className = "traj-count";
      count.textContent = `${t.points.filter((p) => !isPause(p)).length} puntos`;
      card.appendChild(count);
    }
    card.addEventListener("click", () => {
      if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
      playTrajectory(t);
    });
    if (isSequence && !t.builtin) {
      const load = document.createElement("span");
      load.className = "traj-load";
      load.textContent = "editar";
      load.title = "Carga los puntos en la tabla de la pestaña Libre para modificarlos";
      load.addEventListener("click", (e) => {
        e.stopPropagation();
        loadTrajectoryIntoTable(t);
      });
      card.appendChild(load);
    }
    const del = document.createElement("span");
    del.className = "traj-del";
    del.textContent = "borrar";
    del.addEventListener("click", (e) => {
      e.stopPropagation();
      if (!confirm(`¿Borrar la trayectoria "${t.name}"?`)) return;
      if (t.builtin) saveHiddenDefaults([...new Set([...loadHiddenDefaults(), t.id])]);
      else saveCustomTrajectories(loadTrajectories().filter((x) => x.id !== t.id));
      renderTrajectories();
      log(`Trayectoria "${t.name}" eliminada`);
    });
    card.appendChild(del);
    grid.appendChild(card);
  });
}

async function playTrajectory(t) {
  // Secuencia de puntos (guardada desde la tabla de puntos): se recorre con el mismo reproductor.
  if (Array.isArray(t.points) && t.points.length) return runSequence(t.points, { label: t.name });
  log(`Reproduciendo trayectoria "${t.name}"...`);
  await animateTo([...t.angles]);
  log(`Trayectoria "${t.name}" completada`);
}

// Guarda TODOS los puntos de la tabla como una trayectoria con nombre, para siempre.
function saveTrajectoryFromPoints() {
  const input = document.getElementById("ptNameInput");
  const name = input.value.trim();
  if (waypoints.length === 0) return log("No hay puntos guardados: guardá puntos con Cuadrado (□) primero", true);
  if (!name) {
    input.focus();
    return log("Escribí un nombre para la trayectoria (ej. Abrir grifo)", true);
  }
  const list = loadTrajectories();
  const same = (t) => t.name.toLowerCase() === name.toLowerCase();
  if (list.some((t) => t.builtin && same(t))) return log(`"${name}" es una trayectoria predefinida: elegí otro nombre`, true);
  const existing = list.find((t) => !t.builtin && same(t));
  if (existing && !confirm(`Ya existe la trayectoria "${name}". ¿Reemplazarla?`)) return;
  const entry = {
    id: existing ? existing.id : name.toLowerCase().replace(/[^a-z0-9]+/g, "-") + "-" + Date.now().toString(36),
    name,
    icon: "🎬",
    points: waypoints.map(copyWaypoint),
    builtin: false,
  };
  saveCustomTrajectories(existing ? list.map((t) => (t.id === existing.id ? entry : t)) : [...list, entry]);
  renderTrajectories();
  input.value = "";
  const n = waypoints.filter((w) => !isPause(w)).length;
  waypoints = [];
  persistWaypoints();
  renderWaypoints();
  showToast({ title: "Trayectoria guardada", text: `${name} · ${n} puntos` });
  log(`🎬 Trayectoria "${name}" guardada con ${n} puntos (está en la pestaña Trayectorias). La tabla quedó vacía para grabar otra.`);
}

function loadTrajectoryIntoTable(t) {
  if (sequencePlaying) return log("Detené la reproducción antes de editar", true);
  if (waypoints.length && !confirm("La tabla de puntos tiene puntos sin guardar. ¿Reemplazarlos por los de esta trayectoria?")) return;
  waypoints = t.points.map(copyWaypoint);
  persistWaypoints();
  renderWaypoints();
  document.getElementById("ptNameInput").value = t.name; // guardar de nuevo con el mismo nombre la reemplaza
  log(`Trayectoria "${t.name}" cargada en la tabla (${waypoints.length} puntos): modificá y volvé a guardarla con el mismo nombre`);
}

function setupTrajectoryManagement() {
  document.getElementById("trajClearAllBtn").addEventListener("click", () => {
    const n = loadTrajectories().length;
    if (n === 0) return log("No hay trayectorias para borrar", true);
    if (!confirm(`¿Borrar TODAS las trayectorias (${n})? Las tuyas no se pueden recuperar; las predefinidas sí, con "Restaurar predefinidas".`)) return;
    saveHiddenDefaults(DEFAULT_TRAJECTORIES.map((t) => t.id));
    saveCustomTrajectories([]);
    renderTrajectories();
    log(`Se borraron ${n} trayectorias`);
  });
  document.getElementById("trajRestoreBtn").addEventListener("click", () => {
    saveHiddenDefaults([]);
    renderTrajectories();
    log("Trayectorias predefinidas restauradas");
  });
}

function setupAddTrajectory() {
  document.getElementById("addTrajBtn").addEventListener("click", () => {
    const name = prompt("Nombre de la nueva trayectoria (posición actual del brazo):");
    if (!name) return;
    const list = loadTrajectories();
    const id = name.toLowerCase().replace(/[^a-z0-9]+/g, "-") + "-" + Date.now().toString(36);
    list.push({ id, name, icon: "📍", angles: [...state.angles], builtin: false });
    saveCustomTrajectories(list);
    renderTrajectories();
    log(`Trayectoria "${name}" guardada en la posición actual`);
  });
}

function setupHome() {
  document.getElementById("homeBtn").addEventListener("click", () => {
    if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
    playTrajectory(DEFAULT_TRAJECTORIES[0]);
  });
}

function setupSpeed() {
  const speed = document.getElementById("speed");
  const val = document.getElementById("speedVal");
  const globalVal = document.getElementById("globalSpeedLabel");
  speed.addEventListener("input", () => {
    state.speed = Number(speed.value);
    val.textContent = `${state.speed}%`;
    if (globalVal) globalVal.textContent = `${state.speed}%`;
  });
}

function setupEstop() {
  document.getElementById("estopBtn").addEventListener("click", () => {
    state.estopped = !state.estopped;
    const badge = document.getElementById("statusBadge");
    if (state.estopped) {
      cancelAnimation();
      cancelGripperAnimation();
      state.angles = [...state.displayAngles]; // se congela donde quedo, no termina de llegar al objetivo
      badge.textContent = real.enabled ? "🔴 PARO DE EMERGENCIA ACTIVO" : "🔴 PARO DE EMERGENCIA ACTIVO (simulado)";
      badge.classList.remove("ok", "sim");
      log("PARO DE EMERGENCIA activado — movimiento detenido en seco", true);
      if (real.enabled) {
        dropPendingRealMoves();
        realPost("/api/estop")
          .then(() => log("Klipper detenido (M112): los motores se cortaron", true))
          .catch((e) => log(`No se pudo detener Klipper: ${e.message}`, true));
      }
    } else {
      badge.classList.add("sim");
      log("Paro de emergencia liberado");
      if (real.enabled) {
        log("Reiniciando Klipper tras el paro...");
        realPost("/api/estop/release")
          .then((d) => log(d.detail, true))
          .catch((e) => log(`Klipper no se recuperó: ${e.message}`, true))
          .finally(checkBackendHealth);
      } else {
        checkBackendHealth(); // vuelve a reflejar el estado real de conexion
      }
    }
  });
}

// ---------- Pestañas ----------

// Pone la herramienta que corresponde a la pestaña `tabName` (Dibujo: el marcador; Pintura: brocha/rodillo/aerografo;
// Trípode: la cámara; el resto: solo pinza) y hace los ajustes propios de esa pestaña. Se llama al hacer clic en una
// pestaña Y UNA VEZ al arrancar la pagina (ver el final de este archivo): sin eso, si la ULTIMA vez que se uso la
// app quedo elegida (por ejemplo) la cámara de Trípode, esa herramienta quedaba pegada visualmente aunque la pestaña
// que se ve al abrir la pagina de nuevo sea Control — tool.mode se guarda solo, no "sabe" en que pestaña esta.
function activateTab(tabName) {
  updateDrawingArea();
  updateTripodMarker();
  if (tabName !== "tripode" && tripodTargetJogOn) { tripodTargetJogOn = false; setTripodJogBtn(); } // seguridad: no dejar el mando "enganchado" al objetivo fuera de esta pestaña
  if (tabName === "dibujo") {
    // En el pizarron los gatillos mueven Z: eso es el modo cartesiano. "orbit" (TCP fijo) tampoco aplica aca (mueve
    // alrededor de un punto objetivo aparte, no del plano de dibujo): se sale de los dos hacia cartesiano.
    if (gamepadMode === "joint" || gamepadMode === "orbit") setGamepadMode("cartesian");
    renderDrawing();
    applyTool({ mode: tool.lastDibujo }); // sin announce: solo cambia la herramienta, no mueve el brazo por si solo
  } else if (tabName === "pintura") {
    if (gamepadMode === "joint" || gamepadMode === "orbit") setGamepadMode("cartesian");
    // El indicador de Pintura es nuevo en el DOM: si el modo no acaba de cambiar (arriba), sincronizarlo igual.
    const pntLabel = document.getElementById("pntGamepadModeLabel");
    if (pntLabel) pntLabel.textContent = GAMEPAD_MODE_LABELS[gamepadMode];
    applyTool({ mode: tool.lastPintura });
    refreshPaintInfo();
  } else if (tabName === "tripode") {
    if (gamepadMode === "joint" || gamepadMode === "orbit") setGamepadMode("cartesian");
    applyTool({ mode: "camara" });
    ensureTripodTarget();
    updateTripodFields();
  } else if (tool.mode !== "pinza") {
    applyTool({ mode: "pinza" }); // Control (y el resto de las pestañas): solo pinza
  }
}

function setupTabs() {
  const tabs = document.getElementById("controlTabs");
  tabs.querySelectorAll(".tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      tabs.querySelectorAll(".tab-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      document.querySelectorAll(".tab-panel").forEach((panel) => {
        panel.hidden = panel.dataset.panel !== btn.dataset.tab;
      });
      // Que la pestaña elegida quede completa a la vista (no cortada en el
      // borde) en vez de solo hacer scroll implicito del navegador.
      btn.scrollIntoView({ behavior: "smooth", inline: "center", block: "nearest" });
      activateTab(btn.dataset.tab);
    });
  });
  // Sincroniza la herramienta con la pestaña que YA está activa al cargar la página (ver el comentario de activateTab).
  const active = tabs.querySelector(".tab-btn.active");
  if (active) activateTab(active.dataset.tab);
}

// ---------- Modo libre: grabar puntos y reproducir la secuencia ----------

const WAYPOINTS_KEY = "cobot_waypoints_v2"; // v1 = brazo anterior (otra convencion de angulos)

// Un elemento de la lista es un punto {angles, gripperOpen} o una pausa {pause: segundos}.
const PAUSE_DEFAULT_S = 1;
const PAUSE_MAX_S = 60;
function isPause(w) {
  return !!w && typeof w.pause === "number" && Number.isFinite(w.pause);
}
function copyWaypoint(w) {
  return isPause(w)
    ? { pause: Math.min(PAUSE_MAX_S, Math.max(0.1, w.pause)) }
    : { angles: [...w.angles], gripperOpen: w.gripperOpen };
}

function loadWaypoints() {
  try {
    const list = JSON.parse(localStorage.getItem(WAYPOINTS_KEY) || "[]");
    return Array.isArray(list) ? list.filter((w) => w && ((Array.isArray(w.angles) && w.angles.length === 6) || isPause(w))).map(copyWaypoint) : [];
  } catch {
    return [];
  }
}

function persistWaypoints() {
  try {
    localStorage.setItem(WAYPOINTS_KEY, JSON.stringify(waypoints));
  } catch {}
}

// Lista de puntos de la pestaña Libre; sobrevive a refrescar la pagina.
let waypoints = loadWaypoints();
// Mientras se reproduce una secuencia (Dibujar/Pintar/Recorrer área/Trayectorias/Libre) se bloquea toda la interfaz
// salvo los botones "Detener" (data-stop-btn), el paro de emergencia y el tema claro/oscuro (los dos ultimos viven en
// el header, fuera de <main>, asi que ya quedan afuera del bloqueo sin hacer nada mas).
function setUiLocked(locked) {
  document.body.classList.toggle("busy-lock", locked);
}
let sequencePlaying = false;
let sequenceStop = false;
let sequenceIndex = -1;
let gcodePoints = [];
let traceStopRequested = false;

function saveWaypoint() {
  waypoints.push({ angles: [...state.displayAngles], gripperOpen: state.gripperOpen });
  persistWaypoints();
  renderWaypoints();
  log(`📍 Punto ${waypoints.length} guardado`);
  showToast({ title: "Punto guardado", text: `Punto ${waypoints.length}` });
}

// Pausa en la secuencia: al reproducir, el brazo se detiene ahi (frena suave) y sigue despues.
function addPause() {
  waypoints.push({ pause: PAUSE_DEFAULT_S });
  persistWaypoints();
  renderWaypoints();
  log(`⏸ Pausa de ${PAUSE_DEFAULT_S} s agregada (posición ${waypoints.length})`);
  showToast({ title: "Pausa agregada", text: `${PAUSE_DEFAULT_S} s · editable en la tabla` });
}

function deleteWaypoint(i) {
  if (sequencePlaying) return log("No se puede borrar mientras se reproduce la secuencia", true);
  waypoints.splice(i, 1);
  persistWaypoints();
  renderWaypoints();
}

function clearWaypoints() {
  if (sequencePlaying) return log("No se puede limpiar mientras se reproduce la secuencia", true);
  waypoints = [];
  persistWaypoints();
  renderWaypoints();
  log("Puntos guardados borrados");
}

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const PLAY_LAG_S = 0.3;      // retraso fisico del motor real respecto a lo ordenado (arranque de Klipper + cola)
const PLAY_TICK_MS = 16;

// Recorre de corrido un tramo de puntos (curva suave que pasa por todos, sin frenar en cada uno).
// Con motores reales manda la VELOCIDAD por el jog en vivo (mismo canal continuo del mando) con una
// correccion suave contra la posicion fisica; sin motores solo mueve el modelo. Devuelve true si
// termino, false si se interrumpio.
// Con motores reales el plan completo se manda UNA vez al backend, que lo recorre con su propio reloj: un corte de
// red ya no deja al brazo atrasado ni deforma lo que se dibuja. Aca solo se inicia, se detiene y se muestra.
function playRunPlan(run, points) {
  return new Promise((resolve) => {
    const caps = realJointMaxVel;
    const DT = 0.05;
    const n = Math.max(2, Math.ceil(run.duration / DT) + 1);
    const q = [];
    for (let k = 0; k < n; k++) q.push(run.sample(Math.min(run.duration, k * DT)).q);
    // El chequeo anticolision de todo el plan ya lo hace playRun() (planIsSafe) ANTES de llamar aca, para real y
    // simulacion por igual — no hace falta repetirlo (q se sigue armando igual: hace falta para mandarselo al backend).
    let started = false, ended = false, cancelSent = false, ev = 0, tStart = 0;
    let timer = null, hb = null;
    const finish = (ok) => {
      if (ended) return;
      ended = true;
      clearInterval(timer);
      clearInterval(hb);
      jog.planCtl = null;
      resolve(ok);
    };
    jog.planCtl = {
      onStarted: () => { started = true; tStart = performance.now() + 300; }, // Klipper arranca ~0.3 s despues
      onEnd: (ok) => finish(ok),
    };
    const send = (msg) => { try { jog.socket.send(JSON.stringify(msg)); } catch {} };
    send({ type: "plan", dt: DT, q });
    const startedBy = performance.now();
    hb = setInterval(() => send({ type: "hb" }), 300);
    timer = setInterval(() => {
      if (ended) return;
      if (!started && performance.now() - startedBy > 4000) {
        log("El backend no respondió al plan (¿versión vieja?): no se movió nada", true);
        return finish(false);
      }
      if ((sequenceStop || state.estopped) && !cancelSent) {
        cancelSent = true;
        send({ type: "cancel" });
        log(state.estopped ? "Secuencia interrumpida por paro de emergencia" : "Secuencia detenida (frena suave)", state.estopped);
      }
      if (!started) return;
      const t = Math.max(0, (performance.now() - tStart) / 1000);
      // gripper / resaltado por tiempo (aproximado), y los joints sin motor solo en pantalla
      while (ev < run.events.length && run.events[ev].t <= t) {
        const p = points[run.events[ev].index];
        if (p && p.gripperOpen !== state.gripperOpen) setGripper(p.gripperOpen);
        if (highlightRun && p) { sequenceIndex = run.events[ev].index + run.offset; renderWaypoints(); }
        ev++;
      }
      let changed = false;
      const ref = run.sample(Math.min(t, run.duration)).q;
      for (let i = 0; i < 6; i++) {
        if (caps[i] === undefined) { state.angles[i] = ref[i]; state.displayAngles[i] = ref[i]; changed = true; }
      }
      if (changed) { updateAngleLabels(); updateArmVisual(); }
    }, PLAY_TICK_MS);
  });
}

// Revisa TODO el recorrido antes de arrancar (cada 0.05s de la curva ya suavizada), en simulacion o con motores
// reales por igual: antes esto solo se chequeaba del lado de motores reales (playRunPlan) — en simulacion el modelo
// se podia meter derecho en una pose donde el brazo se toca a si mismo, sin nada que lo frenara (el aviso rojo de
// "riesgo de colision" es solo informativo, no frena nada por si solo). Como la simulacion es lo que se usa para
// previsualizar antes de mover el brazo real, tiene que fallar cerrado igual que el modo real.
function planIsSafe(run, what) {
  const DT = 0.05;
  const n = Math.max(2, Math.ceil(run.duration / DT) + 1);
  const q = [];
  for (let k = 0; k < n; k++) q.push(run.sample(Math.min(run.duration, k * DT)).q);
  return posesAreSafe(q, what);
}

function playRun(run, points) {
  const live = real.enabled && !!realJointMaxVel;
  if (!planIsSafe(run, "Secuencia")) return Promise.resolve(false);
  if (live) return playRunPlan(run, points);
  return new Promise((resolve) => {
    const caps = live ? realJointMaxVel : {};
    const t0 = performance.now();
    const T = run.duration;
    let ev = 0;
    let timer = null;
    const finish = (ok) => {
      clearInterval(timer);
      if (live) for (let k = 0; k < 4; k++) sendJogIntent([0, 0, 0, 0, 0, 0]);
      resolve(ok);
    };
    const tick = () => {
      const t = (performance.now() - t0) / 1000;
      if (state.estopped) { log("Secuencia interrumpida por paro de emergencia", true); return finish(false); }
      if (sequenceStop) { log("Secuencia detenida"); return finish(false); }
      if (live && !(jog.socket && jog.socket.readyState === WebSocket.OPEN && jog.ready)) {
        log("Secuencia detenida: se perdió la conexión de jog en vivo", true);
        return finish(false);
      }
      while (ev < run.events.length && run.events[ev].t <= t) {
        const p = points[run.events[ev].index];
        if (p && p.gripperOpen !== state.gripperOpen) setGripper(p.gripperOpen);
        if (highlightRun && p) { sequenceIndex = run.events[ev].index + run.offset; renderWaypoints(); }
        ev++;
      }
      const ref = run.sample(Math.min(t, T));
      if (live) {
        const refLag = run.sample(Math.min(Math.max(t - PLAY_LAG_S, 0), T)).q;
        const vel = [0, 0, 0, 0, 0, 0];
        let maxErr = 0;
        for (const key of Object.keys(caps)) {
          const i = Number(key);
          const err = refLag[i] - state.displayAngles[i];
          maxErr = Math.max(maxErr, Math.abs(err));
          // Mientras avanza va SOLO con la velocidad planificada: corregir cada joint por su lado cambia la forma
          // del trazo (cada uno tiene una dinamica distinta). La correccion entra al terminar, para llegar exacto.
          const corr = t < T ? 0 : Math.max(-0.15 * caps[i], Math.min(0.15 * caps[i], 1.5 * err));
          vel[i] = Math.max(-caps[i], Math.min(caps[i], (t < T ? ref.v[i] : 0) + corr));
        }
        // joints sin motor real: solo pantalla
        let changed = false;
        for (let i = 0; i < 6; i++) {
          if (caps[i] === undefined) { state.angles[i] = ref.q[i]; state.displayAngles[i] = ref.q[i]; changed = true; }
        }
        if (changed) { updateAngleLabels(); updateArmVisual(); }
        sendJogIntent(vel);
        if (t >= T + PLAY_LAG_S && (maxErr < 0.3 || t >= T + PLAY_LAG_S + 2.5)) return finish(true);
      } else {
        cancelAnimation();
        for (let i = 0; i < 6; i++) { state.angles[i] = ref.q[i]; state.displayAngles[i] = ref.q[i]; }
        updateAngleLabels();
        updateArmVisual();
        if (t >= T) return finish(true);
      }
    };
    timer = setInterval(tick, PLAY_TICK_MS);
    tick();
  });
}
let highlightRun = false;

// Reproduce una lista de puntos (la tabla, o los de una trayectoria guardada). Los puntos seguidos se
// recorren SIN frenar entre uno y otro; el brazo solo se detiene en las pausas {pause: s} y al final.
async function runSequence(points, { label = "", start = 0, single = false, highlight = false, maxSpeed = 1, accelFactor } = {}) {
  if (state.estopped) { log("Bloqueado: hay un paro de emergencia activo", true); return false; }
  if (points.length === 0) { log("No hay puntos guardados para reproducir", true); return false; }
  if (sequencePlaying) { log("Ya se esta reproduciendo una secuencia", true); return false; }
  if (real.enabled && !realJointMaxVel) { log("Motores reales: todavía no se leyeron los límites del backend", true); return false; }
  if (real.enabled && !(jog.socket && jog.socket.readyState === WebSocket.OPEN && jog.ready)) {
    log("Jog en vivo desconectado: reconectando (los motores no se mueven hasta que vuelva)", true);
    return false;
  }
  sequencePlaying = true;
  setUiLocked(true);
  sequenceStop = false;
  highlightRun = highlight;
  renderWaypoints();
  const nPts = points.filter((p) => !isPause(p)).length;
  log(single ? `Yendo al punto ${start + 1}...` : `Reproduciendo${label ? ` "${label}"` : ""}: ${nPts} puntos...`);
  try {
    if (single) {
      const wp = points[start];
      if (!wp || isPause(wp)) return false;
      if (highlight) { sequenceIndex = start; renderWaypoints(); }
      if (wp.gripperOpen !== state.gripperOpen) setGripper(wp.gripperOpen);
      await animateTo([...wp.angles]);
      log("Listo");
      return true;
    }
    const speed = Math.min(Math.max(state.speed / 100, 0.08), maxSpeed);
    const maxVel = JOINT_LIMITS.map((l, i) => {
      const cap = real.enabled && realJointMaxVel ? realJointMaxVel[i] : undefined;
      return cap !== undefined ? Math.min(l.maxVel, cap) : l.maxVel;
    });
    let i = 0;
    while (i < points.length) {
      if (isPause(points[i])) {
        const secs = points[i].pause;
        if (highlight) { sequenceIndex = i; renderWaypoints(); }
        log(`⏸ Pausa de ${secs} s`);
        const until = performance.now() + secs * 1000;
        while (performance.now() < until && !sequenceStop && !state.estopped) await sleep(50);
        if (sequenceStop) { log("Secuencia detenida"); return false; }
        if (state.estopped) return false;
        i++;
        continue;
      }
      let j = i;
      while (j < points.length && !isPause(points[j])) j++;
      const chunk = points.slice(i, j);
      const run = planSmoothRun([...state.displayAngles], chunk, maxVel, speed, { accelFactor });
      run.offset = i;
      if (!(await playRun(run, chunk))) return false;
      i = j;
    }
    log(`Secuencia${label ? ` "${label}"` : ""} completa`);
    return true;
  } finally {
    sequencePlaying = false;
    setUiLocked(false);
    sequenceIndex = -1;
    renderWaypoints();
  }
}

function playWaypoints(start = 0, single = false) {
  return runSequence(waypoints, { start, single, highlight: true });
}

function renderWaypoints() {
  renderWaypointTable();
}

function renderWaypointTable() {
  const body = document.getElementById("ptBody");
  if (!body) return;
  body.replaceChildren();
  document.getElementById("ptPlayBtn").disabled = sequencePlaying;
  document.getElementById("ptStopBtn").disabled = !sequencePlaying;
  document.getElementById("trajStopBtn").disabled = !sequencePlaying;
  if (waypoints.length === 0) {
    const tr = document.createElement("tr");
    const td = document.createElement("td");
    td.colSpan = 9;
    td.className = "pt-empty";
    td.textContent = "Sin puntos. Presioná Cuadrado (□) en el mando o el botón Guardar.";
    tr.appendChild(td);
    body.appendChild(tr);
    return;
  }
  waypoints.forEach((wp, i) => {
    const tr = document.createElement("tr");
    if (i === sequenceIndex) tr.className = "playing";
    const cell = (text, cls) => {
      const td = document.createElement("td");
      td.textContent = text;
      if (cls) td.className = cls;
      tr.appendChild(td);
      return td;
    };
    cell(String(i + 1), "pt-n");
    if (isPause(wp)) {
      const td = cell("", "pt-pause");
      td.colSpan = 7;
      td.append("⏸ Pausa  ");
      const input = document.createElement("input");
      input.type = "number";
      input.className = "pt-pause-input";
      input.min = "0.1";
      input.max = String(PAUSE_MAX_S);
      input.step = "0.5";
      input.value = String(wp.pause);
      input.addEventListener("change", () => {
        const v = parseFloat(input.value);
        wp.pause = Number.isFinite(v) ? Math.min(PAUSE_MAX_S, Math.max(0.1, v)) : PAUSE_DEFAULT_S;
        input.value = String(wp.pause);
        persistWaypoints();
      });
      td.append(input, " s");
      const acts = document.createElement("td");
      acts.className = "pt-actions";
      const delP = document.createElement("button");
      delP.className = "btn-add";
      delP.textContent = "🗑";
      delP.title = `Borrar la pausa ${i + 1}`;
      delP.addEventListener("click", () => deleteWaypoint(i));
      acts.appendChild(delP);
      tr.appendChild(acts);
      body.appendChild(tr);
      return;
    }
    wp.angles.forEach((a) => cell(`${fmtAngle(a)}°`, "pt-num"));
    cell(wp.gripperOpen ? "Abierta" : "Cerrada", "pt-grip");
    const actions = document.createElement("td");
    actions.className = "pt-actions";
    const go = document.createElement("button");
    go.className = "btn-add";
    go.textContent = "▶";
    go.title = `Ir al punto ${i + 1}`;
    go.addEventListener("click", () => playWaypoints(i, true));
    const del = document.createElement("button");
    del.className = "btn-add";
    del.textContent = "🗑";
    del.title = `Borrar el punto ${i + 1}`;
    del.addEventListener("click", () => deleteWaypoint(i));
    actions.append(go, del);
    tr.appendChild(actions);
    body.appendChild(tr);
  });
}

function setupFreeMode() {
  document.getElementById("ptSaveBtn").addEventListener("click", saveWaypoint);
  document.getElementById("ptPauseBtn").addEventListener("click", addPause);
  document.getElementById("ptPlayBtn").addEventListener("click", () => playWaypoints());
  document.getElementById("ptClearBtn").addEventListener("click", clearWaypoints);
  const stopSequence = () => {
    sequenceStop = true;
    log("Deteniendo la secuencia (frena suave)");
  };
  document.getElementById("ptStopBtn").addEventListener("click", stopSequence);
  document.getElementById("trajStopBtn").addEventListener("click", stopSequence);
  document.getElementById("ptSaveTrajBtn").addEventListener("click", saveTrajectoryFromPoints);
  document.getElementById("ptNameInput").addEventListener("keydown", (e) => {
    if (e.key === "Enter") saveTrajectoryFromPoints();
  });
  renderWaypoints();
}

// ---------- Dibujo: pizarron con el trackpad, el brazo lo dibuja en X/Y a Z = 0 ----------
//
// Los trazos se guardan en coordenadas 0..1 del pizarron. Z = 0 y el centro del dibujo los fija el
// usuario con Triangulo (o el boton): la altura del lapiz en ese momento es la superficie. Al dibujar,
// el brazo baja a esa altura solo en los trazos y sube `lift` mm entre ellos; se reproduce con el mismo
// reproductor continuo de la pestaña Libre (runSequence).

const DRAWING_KEY = "cobot_drawing_v1";
// Este tope NO es sobre lo que el brazo puede recorrer (Klipper no tiene problema con una trayectoria larga): es sobre
// cuanto tarda ESTE NAVEGADOR en resolver la cinematica inversa de cada posicion, una por una, ANTES de empezar a
// mover el brazo (ver runDrawingTargets). Medido en esta Raspberry: ~1-2 ms por posicion, asi que 20000 son unos
// 20-40 segundos de calculo — largo, pero ese resolver ya cede el hilo cada tanto (no se congela la pagina) y se
// puede cancelar con "Detener" en cualquier momento, asi que ya no hace falta un tope bajo "para no trabarse".
const DRAWING_MAX_TARGETS = 20000;
const DRAWING_MAX_SPEED = 0.4;      // fraccion de la velocidad maxima al dibujar (mas rapido se redondean las letras)
const DRAWING_ACCEL_FACTOR = 0.25;  // fraccion de la aceleracion de los motores que se usa en las esquinas
const DRAWING_MAX_JUMP_DEG = 30; // salto entre posiciones consecutivas: mas que esto es una singularidad/cambio de rama de la IK

const DRAWING_DEFAULT_W = 455; // mm: el brazo escribe grande
const drawing = { strokes: [], current: null, cursor: null, source: null, cx: 0, cy: 0, w: DRAWING_DEFAULT_W, h: DRAWING_DEFAULT_W / 2, lift: 15, z0: null, orient: null, rot: 0, levelPoints: [], levelPlane: null, tiltPoints: [], tiltPlane: null, plane: "mesa", originAnchor: { ax: 1, ay: 1 } };
let dibFingerId = null;

// Recuadro rojo en la escena 3D (solo en la pestaña Dibujo): el area donde va a dibujar el brazo.
// Mientras Z=0 no este fijado sigue a la punta de la pinza (asi se ve cuanto marcaria desde donde esta el lapiz);
// al fijar Z=0 (Triangulo) queda en ese punto, a esa altura, y Triangulo lo vuelve a fijar donde estes.
// La punta del lapiz/dedos esta toolLengthMm() por delante de la muñeca (donde termina la cinematica), en la
// direccion del eje de la pinza. El recuadro va a esa punta, que es lo que toca la superficie.
// (la herramienta y su longitud estan definidas arriba, junto a HOME_ANGLES)
// "Adelante" de la pinza real = -X local de la cadena de rotaciones (ver updateGripper / el modelo 3D): con la
// pinza apuntando al suelo eso es -Z del mundo. Ojo: NO es el eje Z de la cinematica.
function toolTipFrom(position, orient) {
  return toolWorldOf(position, orient, toolSpec()).tip;
}

function drawingCenter() {
  const fk = forwardKinematics(state.displayAngles);
  if (drawing.z0 !== null) return { x: drawing.cx, y: drawing.cy, z: drawing.z0 }; // ya son coordenadas de la punta
  return toolTipFrom(fk.position, fk.orientation);
}

// ---------- Plano de dibujo (mesa / techo / pared frente; ver drawingPlane.js) ----------
// El origen del plano es el punto de la superficie fijado con el lapiz (cx, cy, z0). Coordenadas LOCALES de la hoja: x a lo
// largo de U (derecha), y a lo largo de V (arriba), z = altura sobre la superficie (a lo largo de N, hacia el brazo).
function drawingOrigin() {
  const c = drawingCenter();
  return { x: c.x, y: c.y, z: c.z };
}
function drawingFrame() {
  // Antes de fijar (z0 === null) la POSICION ya sigue en vivo a la punta (ver drawingCenter): la ORIENTACION tiene
  // que hacer lo mismo para "pinza" (el unico plano que depende de drawing.orient) — si no, el recuadro se veia con
  // una orientacion cualquiera (el default de planeFrame sin orient) en vez de perpendicular a la pinza de verdad,
  // hasta el momento de fijar.
  const orient = drawing.z0 !== null ? drawing.orient : forwardKinematics(state.displayAngles).orientation;
  const normal = drawing.plane === "inclinado" ? drawing.tiltPlane?.normal : undefined;
  return planeFrame(drawing.plane, drawingOrigin(), orient, normal);
}
// local -> mundo. En la mesa con nivelacion la altura sigue el plano medido.
function planeToWorld(p) {
  const w = localToWorld(drawingFrame(), drawingOrigin(), p);
  if (drawing.plane === "mesa" && drawing.levelPlane) w.z += zAt(w.x, w.y) - drawing.z0;
  return w;
}
function worldToPlane(w) {
  const l = worldToLocal(drawingFrame(), drawingOrigin(), w);
  if (drawing.plane === "mesa" && drawing.levelPlane) l.z = w.z - zAt(w.x, w.y);
  return l;
}
// punto de la superficie "plana" (sin nivelacion, como el recuadro rojo) bajo el punto local (x, y)
function planePointFlat(x, y) {
  return localToWorld(drawingFrame(), drawingOrigin(), { x, y, z: 0 });
}
// direccion en que apunta el lapiz al dibujar: contra la superficie (-N)
function surfaceToolDir() {
  const N = drawingFrame().N;
  return { x: -N[0], y: -N[1], z: -N[2] };
}
// Configuracion en coordenadas LOCALES (centro en el origen, altura 0): strokesToTargets da {x, y, z: altura, pen} locales.
function localDrawingCfg() {
  return { ...drawingCfg(), cx: 0, cy: 0, z0: 0 };
}

// Trazo verde: lo que el brazo va marcando mientras dibuja (la punta del lapiz con el lapiz abajo, segun la pose
// que se ve/estima del brazo), en el mismo lugar del recuadro rojo. Queda visible hasta el siguiente dibujo.
const TRAIL_MAX_SEGS = 30000;
// Orden de dibujado de lo que va sobre el recuadro rojo (todo sin prueba de profundidad, asi que manda renderOrder y NO la
// distancia a la camara: con el mismo orden, verde y naranja se tapaban uno al otro segun desde donde se mirara).
const RO_AREA = 10, RO_PREVIEW = 11, RO_FRAME_PREVIEW = 12, RO_TRAIL = 14;
// Boton "Preview": muestra u oculta TODO lo naranja (recorrido del area, trazos guardados y texto por agregar).
const PREVIEW_KEY = "cobot_drawing_preview_v1";
let previewOn = true;
let importUndo = null; // { endLen, count }: la ultima importacion de DXF/SVG, para que "Deshacer trazo" la quite entera

// Mueve (en mm, sobre el plano del pizarron) solo la ultima importacion de DXF/SVG, la misma que rastrea importUndo.
// Igual que "Deshacer trazo": solo funciona si no se agrego nada despues de esa importacion (el largo de drawing.strokes
// tiene que coincidir con importUndo.endLen), si no, se desconoce que parte del arreglo es la importacion.
function nudgeImport(dxMm, dyMm) {
  if (!importUndo || drawing.strokes.length !== importUndo.endLen) {
    return log("Para moverlo, importá el archivo de nuevo (se puede mover justo despues de importar)", true);
  }
  const dx = dxMm / drawing.w, dy = dyMm / drawing.h;
  for (let i = importUndo.endLen - importUndo.count; i < importUndo.endLen; i++) {
    for (const pt of drawing.strokes[i]) { pt.x += dx; pt.y += dy; }
  }
  persistDrawing();
  renderDrawing();
  updateDrawingArea();
}
try { previewOn = localStorage.getItem(PREVIEW_KEY) !== "0"; } catch {}
const drawTrail = { line: null, pos: null, n: 0, last: null, on: false, down: false };

function initDrawTrail() {
  const geo = new THREE.BufferGeometry();
  drawTrail.pos = new Float32Array(TRAIL_MAX_SEGS * 6);
  geo.setAttribute("position", new THREE.BufferAttribute(drawTrail.pos, 3));
  geo.setDrawRange(0, 0);
  const mat = new THREE.LineBasicMaterial({ color: 0x2bd36b, depthTest: false, depthWrite: false, transparent: true, toneMapped: false });
  const line = new THREE.LineSegments(geo, mat);
  line.renderOrder = RO_TRAIL;
  line.frustumCulled = false;
  line.visible = false;
  scene.add(line);
  drawTrail.line = line;
}

function resetDrawTrail() {
  drawTrail.n = 0;
  drawTrail.last = null;
  drawTrail.down = false;
  if (!drawTrail.line) return;
  drawTrail.line.geometry.setDrawRange(0, 0);
  drawTrail.line.visible = false;
}

function sampleDrawTrail() {
  if (!drawTrail.on || !drawTrail.line || drawing.z0 === null) return;
  const fk = forwardKinematics(state.displayAngles);
  // Solo se dibuja lo que se escribe sobre el papel: lapiz "abajo" = la punta esta cerca de Z=0. Con histeresis (baja
  // a menos de zDown, sigue abajo hasta pasar zUp) para que pequeñas variaciones de altura no corten el trazo, y el punto se
  // proyecta al plano del papel: las subidas y bajadas en Z no se ven.
  const tip = toolTipFrom(fk.position, fk.orientation);
  const tipL = worldToPlane(tip); // altura sobre la superficie (nivelada en la mesa si hay 3+ puntos capturados) y posicion en la hoja
  // Margen chico a propósito: el movimiento entre trazos/franjas no es "primero sube derecho, despues viaja" tal cual
  // — el planificador (planSmoothRun) SUAVIZA la esquina completa, así que al final de cada línea la punta ya viene
  // curvando hacia la siguiente ANTES de terminar de subir. Con el margen viejo (hasta 7mm) ese tramo curvo todavía se
  // contaba como "apoyado" y quedaba en el trazo verde, como un ángulo/desvío al final de cada línea.
  const zDown = Math.min(1.2, drawing.lift * 0.1);
  const zUp = Math.min(2, drawing.lift * 0.15);
  if (drawTrail.down ? tipL.z > zUp : tipL.z > zDown) { drawTrail.down = false; drawTrail.last = null; return; }
  drawTrail.down = true;
  const P = worldPointToScene(planePointFlat(tipL.x, tipL.y)); // proyectado a la superficie: las subidas y bajadas no se ven
  const last = drawTrail.last;
  const d = last ? P.distanceTo(last) : 0;
  if (!last || d > 30) { drawTrail.last = P; return; } // arranque de trazo (o un salto raro: no unir)
  if (d < 0.4 || drawTrail.n >= TRAIL_MAX_SEGS) return;
  const i = drawTrail.n * 6;
  drawTrail.pos.set([last.x, last.y, last.z, P.x, P.y, P.z], i);
  drawTrail.n++;
  drawTrail.line.geometry.attributes.position.needsUpdate = true;
  drawTrail.line.geometry.setDrawRange(0, drawTrail.n * 2);
  drawTrail.line.visible = true;
  drawTrail.last = P;
}

function positionDrawingArea() {
  if (!drawArea.visible) return;
  drawArea.position.copy(worldPointToScene(drawingCenter()));
}

function updateDrawingArea() {
  drawArea.children.slice().forEach((c) => {
    c.geometry.dispose();
    c.material.dispose();
    drawArea.remove(c);
  });
  if (drawTrail.line) drawTrail.line.visible = isDrawOrPaintTab() && drawTrail.n > 0;
  if (!isDrawOrPaintTab()) { drawArea.visible = false; drawAreaTick = null; return; }
  const { w, h } = drawing;
  const planeF = drawingFrame(); // base (U, V, N) del plano de dibujo
  // esquinas relativas al centro; mismas que strokesToTargets: derecha del pizarron = +X, arriba = +Y, giradas
  // por drawing.rot (el brazo puede quedar montado mirando hacia cualquier lado de la mesa).
  const corner = (u, v) => {
    const r = rotatedOffset((u - 0.5) * w, -(v - 0.5) * h);
    return vecToThree(vecToWorld(planeF, r.x, r.y, 0));
  };
  const c = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)];
  const mat = (m) => Object.assign(m, { depthTest: false, depthWrite: false, transparent: true, toneMapped: false });
  const outline = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(c), mat(new THREE.LineBasicMaterial({ color: 0xff2d2d })));
  // La cruz marca el PUNTO DE REFERENCIA elegido (drawing.originAnchor), no siempre el centro geometrico del
  // recuadro: con el anclaje por defecto (centro, au=av=0.5) da lo mismo que antes.
  const au = drawing.originAnchor.ax / 2, av = drawing.originAnchor.ay / 2;
  const cross = new THREE.LineSegments(
    new THREE.BufferGeometry().setFromPoints([corner(au - 0.03, av), corner(au + 0.03, av), corner(au, av - 0.06), corner(au, av + 0.06)]),
    mat(new THREE.LineBasicMaterial({ color: 0xff2d2d }))
  );
  const fillGeo = new THREE.BufferGeometry().setFromPoints([c[0], c[1], c[2], c[0], c[2], c[3]]);
  const fill = new THREE.Mesh(fillGeo, mat(new THREE.MeshBasicMaterial({ color: 0xff2d2d, opacity: 0.16, side: THREE.DoubleSide })));
  [fill, outline, cross].forEach((o) => { o.renderOrder = RO_AREA; drawArea.add(o); });

  // Vista previa NARANJA del recorrido de "Recorrer area": el borde del recuadro sobre el papel (Z=0), punteado, encima del
  // borde rojo. Siempre visible en la pestaña Dibujo (boton Preview para quitarla).
  if (previewOn) {
    const up = (u, v) => {
      const r = rotatedOffset((u - 0.5) * w, -(v - 0.5) * h);
      return vecToThree(vecToWorld(planeF, r.x, r.y, 0));
    };
    const frameGeo = new THREE.BufferGeometry().setFromPoints([up(0, 0), up(1, 0), up(1, 1), up(0, 1)]);
    const frameLine = new THREE.LineLoop(frameGeo, mat(new THREE.LineDashedMaterial({ color: 0xff8a3d, dashSize: 14, gapSize: 8 })));
    frameLine.computeLineDistances();
    frameLine.renderOrder = RO_FRAME_PREVIEW;
    drawArea.add(frameLine);
  }

  // Vista previa NARANJA de lo que se va a escribir (trazos ya guardados + el texto que se este escribiendo
  // todavia sin agregar), en el mismo lugar y con la misma rotacion que el recuadro — sin mover el brazo.
  const previewSegs = [];
  const addStroke = (pts) => {
    const scenePts = pts.map((p) => corner(p.x, p.y));
    for (let i = 1; i < scenePts.length; i++) previewSegs.push(scenePts[i - 1], scenePts[i]);
  };
  if (previewOn) {
    drawing.strokes.forEach(addStroke);
    if (textState.preview) textState.preview.strokes.forEach(addStroke);
  }
  if (previewSegs.length) {
    const preview = new THREE.LineSegments(
      new THREE.BufferGeometry().setFromPoints(previewSegs),
      mat(new THREE.LineBasicMaterial({ color: 0xff8a3d }))
    );
    preview.renderOrder = RO_PREVIEW;
    drawArea.add(preview);
  }

  drawArea.visible = true;
  drawAreaTick = () => { positionDrawingArea(); sampleDrawTrail(); };
  positionDrawingArea();
}

function loadDrawing() {
  try {
    const d = JSON.parse(localStorage.getItem(DRAWING_KEY) || "null");
    if (!d) return;
    if (Array.isArray(d.strokes)) drawing.strokes = d.strokes.filter((s) => Array.isArray(s) && s.length >= 2);
    for (const k of ["cx", "cy", "w", "lift"]) if (Number.isFinite(d[k])) drawing[k] = d[k];
    if (drawing.w === 200 || drawing.w === 350) drawing.w = DRAWING_DEFAULT_W; // valores por defecto anteriores, mas chicos
    // Alto independiente del ancho (antes SIEMPRE era la mitad del ancho): si el guardado es de antes de eso, se
    // mantiene ese mismo alto (ancho/2) en vez de saltar a otro porque ahora son campos separados.
    drawing.h = Number.isFinite(d.h) ? d.h : drawing.w / 2;
    if (Number.isFinite(d.rot)) drawing.rot = ((d.rot % 360) + 360) % 360;
    if (PLANE_NAMES.includes(d.plane)) drawing.plane = d.plane;
    if (d.originAnchor && [0, 1, 2].includes(d.originAnchor.ax) && [0, 1, 2].includes(d.originAnchor.ay)) drawing.originAnchor = d.originAnchor;
    // Z=0, orientacion de la punta y puntos de nivelacion se midieron con el brazo anterior (o con otra longitud de
    // herramienta): con el brazo nuevo (arm: 2) hay que volver a fijarlos. Los trazos, el centro y el tamaño se conservan.
    if (d.arm !== 2) return;
    // Antes Z=0 y el centro eran los de la muñeca; ahora son los de la punta: un Z=0 viejo hay que volver a fijarlo.
    if (Number.isFinite(d.z0) && d.tcp === 1) drawing.z0 = d.z0;
    if (d.orient && d.orient.xAxis && d.orient.yAxis && d.orient.zAxis) drawing.orient = d.orient;
    if (Array.isArray(d.levelPoints)) {
      drawing.levelPoints = d.levelPoints.filter((p) => p && [p.x, p.y, p.z].every(Number.isFinite));
      // BUG real: antes se restauraban los PUNTOS pero nunca se recalculaba el plano ajustado (levelPlane) a partir
      // de ellos — drawingFrame usa levelPlane, no levelPoints, asi que al recargar la pagina la nivelacion dejaba
      // de aplicarse en silencio (se veian los puntos pero "no hacian nada"/la info de nivelacion mostraba el
      // mensaje de "no alcanza para definir un plano" aunque los puntos fueran validos).
      drawing.levelPlane = fitPlane(drawing.levelPoints);
    }
    if (Array.isArray(d.tiltPoints)) {
      drawing.tiltPoints = d.tiltPoints.filter((p) => p && [p.x, p.y, p.z].every(Number.isFinite));
      // A diferencia de levelPlane (una funcion de altura, sin ambiguedad de signo), el plano inclinado SI tiene un
      // lado/signo (hacia donde "mira" la normal) que se resuelve con la orientacion de la pinza en el momento de
      // cada captura (ver addTiltPoint) — datos que no estan disponibles al recargar la pagina. Por eso se guarda
      // el plano YA resuelto (tiltPlane) y se restaura directo en vez de recalcularlo; solo si faltara (guardado
      // viejo o corrupto) se recalcula sin esa info, pudiendo quedar con el signo invertido.
      const tp = d.tiltPlane;
      drawing.tiltPlane = tp && tp.normal && tp.origin
        && [tp.normal.x, tp.normal.y, tp.normal.z].every(Number.isFinite)
        && [tp.origin.x, tp.origin.y, tp.origin.z].every(Number.isFinite)
        ? tp
        : fitPlaneGeneral(drawing.tiltPoints);
    }
  } catch {}
}

function persistDrawing() {
  try {
    const { strokes, cx, cy, w, h, lift, z0, orient, rot, levelPoints, tiltPoints, tiltPlane, originAnchor } = drawing;
    localStorage.setItem(DRAWING_KEY, JSON.stringify({ strokes, cx, cy, w, h, lift, z0, orient, rot, levelPoints, tiltPoints, tiltPlane, originAnchor, tcp: 1, arm: 2, plane: drawing.plane }));
  } catch {}
}

function isDrawingTab() {
  const panel = document.querySelector('[data-panel="dibujo"]');
  return !!panel && !panel.hidden;
}
function isPaintTab() {
  const panel = document.querySelector('[data-panel="pintura"]');
  return !!panel && !panel.hidden;
}
// El recuadro rojo del área y "Fijar superficie" (Triángulo) valen en Dibujo Y en Pintura: comparten el mismo plano.
const isDrawOrPaintTab = () => isDrawingTab() || isPaintTab();
function isTripodTab() {
  const panel = document.querySelector('[data-panel="tripode"]');
  return !!panel && !panel.hidden;
}

function renderDrawing() {
  const cv = document.getElementById("dibCanvas");
  if (!cv) return;
  const g = cv.getContext("2d");
  const W = cv.width, H = cv.height;
  g.fillStyle = "#f4f1ea";
  g.fillRect(0, 0, W, H);
  g.strokeStyle = "rgba(0,0,0,0.07)";
  g.lineWidth = 1;
  for (let x = 50; x < W; x += 50) { g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke(); }
  for (let y = 50; y < H; y += 50) { g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke(); }
  g.strokeStyle = "rgba(0,0,0,0.22)";
  g.beginPath(); g.moveTo(W / 2, 0); g.lineTo(W / 2, H); g.moveTo(0, H / 2); g.lineTo(W, H / 2); g.stroke();
  g.lineCap = "round";
  g.lineJoin = "round";
  g.lineWidth = 4;
  const path = (pts) => {
    g.beginPath();
    pts.forEach((p, i) => (i ? g.lineTo(p.x * W, p.y * H) : g.moveTo(p.x * W, p.y * H)));
    g.stroke();
  };
  g.strokeStyle = "#1d2433";
  drawing.strokes.forEach(path);
  if (drawing.current && drawing.current.length > 1) { g.strokeStyle = "#ff8a3d"; path(drawing.current); }
  if (textState.preview) {
    g.setLineDash([8, 5]);
    g.lineWidth = 3;
    g.strokeStyle = textState.preview.fits ? "#e8590c" : "#d62828";
    textState.preview.strokes.forEach(path);
    g.setLineDash([]);
  }
  if (drawing.cursor) {
    g.fillStyle = "rgba(255,138,61,0.85)";
    g.beginPath(); g.arc(drawing.cursor.x * W, drawing.cursor.y * H, 8, 0, Math.PI * 2); g.fill();
  }
  const info = document.getElementById("dibInfo");
  if (info) {
    const pts = drawing.strokes.reduce((n, s) => n + s.length, 0);
    info.textContent = `${drawing.strokes.length} trazos · ${pts} puntos · pizarrón de ${drawing.w} × ${drawing.h.toFixed(0)} mm`;
  }
}

function updateDrawingFields() {
  const set = (id, v) => { const el = document.getElementById(id); if (el) el.value = String(v); };
  // Centro X/Y muestran el punto de anclaje elegido (drawing.originAnchor), no siempre el punto real (ver
  // anchorPointWorld): con el anclaje por defecto (centro) da exactamente drawing.cx/cy, igual que siempre.
  const anchorPt = anchorPointWorld();
  set("dibCx", Math.round(anchorPt.x * 10) / 10);
  set("dibCy", Math.round(anchorPt.y * 10) / 10);
  set("dibWidth", drawing.w);
  set("dibHeight", drawing.h);
  set("dibLift", drawing.lift);
  set("dibRot", drawing.rot);
  document.querySelectorAll("#dibOriginAnchor button, #pntOriginAnchor button").forEach((b) => {
    b.classList.toggle("active", Number(b.dataset.ax) === drawing.originAnchor.ax && Number(b.dataset.ay) === drawing.originAnchor.ay);
  });
  set("pntCx", Math.round(anchorPt.x * 10) / 10);
  set("pntCy", Math.round(anchorPt.y * 10) / 10);
  set("pntWidth", drawing.w);
  set("pntHeight", drawing.h);
  set("pntLift", drawing.lift);
  set("pntRot", drawing.rot);
  const zText = drawing.z0 === null
    ? `${drawing.plane === "mesa" ? "Z=0" : "Superficie"} sin fijar`
    : drawing.plane === "mesa"
      ? `Z=0 fijado a ${drawing.z0.toFixed(1)} mm de altura`
      : `${PLANE_LABELS[drawing.plane]} fijada en (${anchorPt.x.toFixed(1)}, ${anchorPt.y.toFixed(1)}, ${anchorPt.z.toFixed(1)}) mm`;
  // Dibujo y Pintura comparten plano/superficie (drawing.*): se reflejan en los dos juegos de botones/leyendas.
  for (const id of ["dibZInfo", "pntZInfo"]) { const z = document.getElementById(id); if (z) z.textContent = zText; }
  document.querySelectorAll("#dibPlaneToggle .step-btn, #pntPlaneToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.plane === drawing.plane));
  refreshAlignButton(); // el plano puede venir de localStorage (loadDrawing corre despues que applyTool en el arranque)
  updateLevelInfo();
  updateDrawingArea();
  refreshPaintInfo();
}

// ---- Rotacion del pizarron: el mismo brazo puede quedar montado mirando hacia cualquier lado de la mesa, asi
// que en vez de asumir una unica correspondencia "derecha del pizarron = +X" se deja girar el pizarron (en
// grados, sobre su propio centro) hasta que calce con la hoja real. Mismo signo/convencion que drawingPath.js.
function rotatedOffset(dx, dy) {
  const rad = ((drawing.rot || 0) * Math.PI) / 180;
  const cosr = Math.cos(rad), sinr = Math.sin(rad);
  return { x: dx * cosr - dy * sinr, y: dx * sinr + dy * cosr };
}

// ---- Punto de referencia de "Centro X/Y" (drawing.originAnchor): por defecto describen el CENTRO del recuadro
// (ax=1,ay=1, igual convencion 0/1/2 = izq-med-der, arriba-medio-abajo que el anclaje de Texto), pero puede
// describir una esquina o un borde si es mas practico (p.ej. si conoces la esquina de una hoja, no su centro).
// drawing.cx/cy/z0 siguen siendo SIEMPRE el punto real que se fijo con el lapiz (lo que usa todo el resto del
// codigo, sin tocar nada de eso): esto solo convierte entre ESE punto y "el punto de anclaje elegido".
//
// OJO: drawing.cx/cy/z0 son coordenadas del MUNDO (x,y,z), no locales U/V del plano — por eso el offset del anclaje
// (que SI esta en U/V, igual que el ancho/alto del recuadro) hay que pasarlo por la base real del plano (planeFrame +
// vecToWorld, igual que corner() en updateDrawingArea) antes de sumarlo. Sumarlo directo a cx/cy (como si U=X y V=Y
// siempre) esta bien en la Mesa por coincidencia, pero en la Pared V es el eje Z del mundo (la altura), no Y: sumar
// ahi el offset del anclaje a "cy" corria la PROFUNDIDAD (la distancia a la pared) en vez de la altura — ese era el
// bug real ("el marcador queda muy lejos del plano").
function anchorOffsetWorld(refOrigin) {
  const { ax, ay } = drawing.originAnchor;
  const du0 = (ax / 2 - 0.5) * drawing.w, dv0 = -(ay / 2 - 0.5) * drawing.h;
  const rad = ((drawing.rot || 0) * Math.PI) / 180;
  const cosr = Math.cos(rad), sinr = Math.sin(rad);
  const u = du0 * cosr - dv0 * sinr, v = du0 * sinr + dv0 * cosr; // el giro es DENTRO del plano U/V, igual que corner()
  // BUG real ("el marcador queda muy lejos del plano", con un anclaje que no es el centro, en el plano "inclinado"):
  // a esta llamada a planeFrame le faltaba la `normal` (ver drawingFrame, que si la pasa) — sin ella, "inclinado"
  // caia al frame por defecto (horizontal, U=X, V=Y, N=Z, igual que una mesa plana), asi que el offset del anclaje
  // se calculaba como si el tablero estuviera acostado en la mesa en vez de inclinado: cx/cy quedaban corridos en la
  // direccion equivocada Y encima el offset en Z (la altura real que cambia al moverse por un tablero inclinado)
  // quedaba siempre en 0, como si mover por el tablero nunca cambiara la altura.
  const normal = drawing.plane === "inclinado" ? drawing.tiltPlane?.normal : undefined;
  const frame = planeFrame(drawing.plane, refOrigin ?? { x: drawing.cx, y: drawing.cy, z: drawing.z0 ?? 0 }, drawing.orient, normal);
  return vecToWorld(frame, u, v, 0); // offset en MUNDO (x, y, z)
}
function anchorPointWorld() {
  const o = anchorOffsetWorld();
  return { x: drawing.cx + o.x, y: drawing.cy + o.y, z: (drawing.z0 ?? 0) + o.z };
}
// refOrigin: solo para "Fijar superficie aqui" (drawing.z0 puede venir de null y "pared" necesita un origen para
// decidir el signo de N — ahi se usa el punto recien tocado en vez del origen viejo, ver setDrawingOrigin).
function setOriginFromAnchorPoint(px, py, pz, refOrigin) {
  const o = anchorOffsetWorld(refOrigin);
  const r1 = (n) => Math.round(n * 10) / 10; // 1 decimal, igual que siempre se guardaron cx/cy/z0
  drawing.cx = r1(px - o.x);
  drawing.cy = r1(py - o.y);
  if (drawing.z0 !== null) drawing.z0 = r1(pz - o.z);
}

// Aplica un cambio de campo (Centro X/Y, Ancho, Alto o cualquier otro) compartido entre Dibujo y Pintura. cx/cy se
// escriben como el punto de anclaje elegido, no el punto real (ver arriba). Al cambiar Ancho/Alto, el punto de
// anclaje elegido queda FIJO: si elegiste por ejemplo la esquina superior izquierda, agrandar/achicar el recuadro
// crece desde esa esquina en vez de mover la hoja entera — igual que una hoja de papel real.
function applyDrawingField(key, v) {
  if (key === "cx" || key === "cy") {
    const pt = anchorPointWorld();
    if (key === "cx") pt.x = v; else pt.y = v;
    setOriginFromAnchorPoint(pt.x, pt.y, pt.z);
    return;
  }
  if (key === "w" || key === "h") {
    const old = drawing[key];
    const anchorBefore = anchorPointWorld();
    drawing[key] = v;
    setOriginFromAnchorPoint(anchorBefore.x, anchorBefore.y, anchorBefore.z);
    // Los trazos se guardan normalizados (0..1 del pizarron): al cambiar el ancho/alto hay que reescalarlos para que
    // el texto/dibujo conserve su tamaño en mm y solo cambie el recuadro rojo.
    if (v !== old && old > 0) {
      const k = old / v;
      const axis = key === "w" ? "x" : "y";
      drawing.strokes = drawing.strokes.map((st) => st.map((pt) => ({ ...pt, [axis]: 0.5 + (pt[axis] - 0.5) * k })));
    }
    return;
  }
  drawing[key] = v;
}

// ---- Nivelacion de la superficie: si la hoja/mesa no queda perfectamente pareja, el lapiz aprieta mas de un
// lado que del otro. Con 3 o mas puntos capturados sobre la superficie real se ajusta un PLANO (minimos
// cuadrados) que reemplaza la altura fija Z=0 por la altura real en cada (x, y) del dibujo. ----

// Resuelve un sistema 3x3 por eliminacion gaussiana con pivoteo parcial. Devuelve null si es singular
// (los puntos capturados estan alineados y no alcanza para definir un plano).
function solve3(A, b) {
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < 3; c++) {
    let p = c;
    for (let r = c + 1; r < 3; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    if (Math.abs(M[p][c]) < 1e-9) return null;
    [M[c], M[p]] = [M[p], M[c]];
    for (let r = c + 1; r < 3; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= 3; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = [0, 0, 0];
  for (let r = 2; r >= 0; r--) {
    let sum = M[r][3];
    for (let k = r + 1; k < 3; k++) sum -= M[r][k] * x[k];
    x[r] = sum / M[r][r];
  }
  return x;
}

// Ajusta z = a*x + b*y + c por minimos cuadrados (funciona con 3 puntos exactos o mas, promediando el ruido).
function fitPlane(pts) {
  if (pts.length < 3) return null;
  let Sxx = 0, Sxy = 0, Sx = 0, Syy = 0, Sy = 0, Sxz = 0, Syz = 0, Sz = 0;
  const n = pts.length;
  for (const p of pts) {
    Sxx += p.x * p.x; Sxy += p.x * p.y; Sx += p.x;
    Syy += p.y * p.y; Sy += p.y;
    Sxz += p.x * p.z; Syz += p.y * p.z; Sz += p.z;
  }
  const sol = solve3([[Sxx, Sxy, Sx], [Sxy, Syy, Sy], [Sx, Sy, n]], [Sxz, Syz, Sz]);
  if (!sol) return null;
  // zMin/zMax: el rango de altura que REALMENTE se midio (entre los puntos capturados). zAt() lo usa para no
  // extrapolar sin limite lejos de esos puntos (ver el comentario ahi).
  const zs = pts.map((p) => p.z);
  return { a: sol[0], b: sol[1], c: sol[2], zMin: Math.min(...zs), zMax: Math.max(...zs) };
}

// Ajuste de un plano CUALQUIERA en el espacio (a diferencia de fitPlane, que asume una superficie "casi
// horizontal" expresable como altura z = a*x + b*y + c — eso se rompe o se vuelve inestable cerca de vertical).
// Se usa para el plano "inclinado" (ej. un tablero sobre un caballete). Promedia la normal de CADA terna de puntos
// (producto cruzado), en vez de asumir que se tocaron en un orden particular alrededor del tablero: con solo 3-4
// puntos tocados a mano no hay garantia de en que orden se tocaron las esquinas, pero el producto cruzado de
// cualquier terna no colineal ya da una normal valida — promediarlas (alineando el signo con la primera terna no
// degenerada, para no cancelarse entre si) amortigua el error de tocar cada punto un poco distinto y es estable
// para cualquier inclinacion, incluso casi vertical. El signo final (de que lado "mira" la normal) se resuelve
// despues, en addTiltPoint, con la orientacion de la pinza en ese momento.
function fitPlaneGeneral(pts) {
  if (pts.length < 3) return null;
  const n = pts.length;
  const cx = pts.reduce((s, p) => s + p.x, 0) / n;
  const cy = pts.reduce((s, p) => s + p.y, 0) / n;
  const cz = pts.reduce((s, p) => s + p.z, 0) / n;
  let nx = 0, ny = 0, nz = 0, ref = null;
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      for (let k = j + 1; k < n; k++) {
        const ax = pts[j].x - pts[i].x, ay = pts[j].y - pts[i].y, az = pts[j].z - pts[i].z;
        const bx = pts[k].x - pts[i].x, by = pts[k].y - pts[i].y, bz = pts[k].z - pts[i].z;
        let cxp = ay * bz - az * by, cyp = az * bx - ax * bz, czp = ax * by - ay * bx;
        const len = Math.hypot(cxp, cyp, czp);
        if (len < 1e-9) continue; // terna casi colineal: no aporta una direccion confiable
        cxp /= len; cyp /= len; czp /= len;
        if (!ref) ref = [cxp, cyp, czp];
        else if (cxp * ref[0] + cyp * ref[1] + czp * ref[2] < 0) { cxp = -cxp; cyp = -cyp; czp = -czp; }
        nx += cxp; ny += cyp; nz += czp;
      }
    }
  }
  const len = Math.hypot(nx, ny, nz);
  if (len < 1e-9) return null; // puntos casi todos colineales: no alcanza para definir un plano
  return { normal: { x: nx / len, y: ny / len, z: nz / len }, origin: { x: cx, y: cy, z: cz } };
}

// Altura real de la superficie en (x, y): la del plano nivelado si hay uno, si no la de Z=0 (plano parejo). El plano
// ajustado es una recta/grados por mm constante: lejos de los puntos que se capturaron (ej. las esquinas de un
// dibujo mas grande que el area que se nivelo) la correccion puede crecer sin limite y empujar un punto del
// recorrido fuera del alcance real del brazo, aunque la superficie real NO este tan inclinada ahi — se recorta al
// rango de altura ya medido (zMin/zMax de fitPlane): adentro de ese rango corrige igual que antes, afuera deja de
// extrapolar y se queda en el valor mas parecido que SI se midio.
function zAt(x, y) {
  const p = drawing.levelPlane;
  if (!p) return drawing.z0;
  const raw = p.a * x + p.b * y + p.c;
  return Math.min(p.zMax, Math.max(p.zMin, raw));
}

// La nivelación es del PLANO de dibujo (drawing.levelPoints/levelPlane), compartida entre Dibujo y Pintura con
// cualquier herramienta puesta (toolTipFrom ya usa la punta de la herramienta activa): se refleja en los DOS lugares
// donde aparece el texto (".level-info", uno por pestaña) a la vez.
function updateLevelInfo() {
  const infos = document.querySelectorAll(".level-info");
  if (!infos.length) return;
  let text;
  if (drawing.plane === "inclinado") {
    const n = drawing.tiltPoints.length;
    if (n === 0) text = "Plano inclinado sin nivelar: tocá 3 o 4 puntos bien separados del tablero (ej. las esquinas) y capturá cada uno.";
    else if (n < 3) text = `${n} punto${n > 1 ? "s" : ""} capturado${n > 1 ? "s" : ""}: hacen falta al menos 3, bien separados (ej. las esquinas), para calcular el plano.`;
    else if (!drawing.tiltPlane) text = `${n} puntos capturados, pero están casi en línea recta y no alcanza para definir un plano: capturá puntos mejor repartidos por el tablero.`;
    else {
      const nz = Math.min(1, Math.max(-1, Math.abs(drawing.tiltPlane.normal.z)));
      const tiltDeg = (Math.acos(nz) * 180) / Math.PI;
      text = `${n} puntos · plano calculado (inclinado ~${tiltDeg.toFixed(0)}° respecto a la horizontal). Ahora apoyá el lápiz en el tablero y presioná "Fijar superficie aquí".`;
    }
  } else {
    const n = drawing.levelPoints.length;
    if (n === 0) text = "Sin nivelar: se usa Z=0 como plano parejo en toda la superficie.";
    else if (n < 3) text = `${n} punto${n > 1 ? "s" : ""} capturado${n > 1 ? "s" : ""}: hacen falta al menos 3, bien separados (ej. las esquinas), para calcular la inclinación.`;
    else if (!drawing.levelPlane) text = `${n} puntos capturados, pero están casi en línea recta y no alcanza para definir un plano: capturá puntos mejor repartidos por la superficie.`;
    else {
      const hw = drawing.w / 2, hh = drawing.h / 2;
      const corners = [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]].map(([dx, dy]) => {
        const r = rotatedOffset(dx, dy);
        return zAt(drawing.cx + r.x, drawing.cy + r.y) - drawing.z0;
      });
      const range = Math.max(...corners) - Math.min(...corners);
      text = `${n} puntos · superficie nivelada: se compensa hasta ${range.toFixed(1)} mm de desnivel dentro del área.`;
    }
  }
  infos.forEach((info) => { info.textContent = text; });
}

function addLevelPoint() {
  if (drawing.plane === "inclinado") return addTiltPoint();
  if (drawing.plane !== "mesa") return log("La nivelación solo aplica a la Mesa o al Plano inclinado (en techo y pared se dibuja sobre un plano parejo)", true);
  if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
  if (drawing.z0 === null) return log("Primero fijá Z=0 (Triángulo o el botón de arriba): la nivelación se mide respecto a esa altura", true);
  const fk = forwardKinematics(state.displayAngles);
  const tip = toolTipFrom(fk.position, fk.orientation);
  drawing.levelPoints.push({ x: tip.x, y: tip.y, z: tip.z });
  if (drawing.levelPoints.length > 12) drawing.levelPoints.shift(); // no crecer sin limite; los ultimos 12 alcanzan de sobra
  persistDrawing();
  drawing.levelPlane = fitPlane(drawing.levelPoints);
  updateLevelInfo();
  const n = drawing.levelPoints.length;
  log(`🧭 Punto de nivel ${n} capturado (${tip.x.toFixed(0)}, ${tip.y.toFixed(0)} mm) a ${tip.z.toFixed(1)} mm de altura`);
  showToast({ title: "Punto de nivel capturado", text: n < 3 ? `${n} de 3 como mínimo` : "Plano recalculado", icon: "🧭" });
}

function clearLevelPoints() {
  if (drawing.plane === "inclinado") return clearTiltPoints();
  drawing.levelPoints = [];
  drawing.levelPlane = null;
  persistDrawing();
  updateLevelInfo();
  log("🧭 Nivelación borrada: la superficie vuelve a tratarse como un plano parejo en Z=0");
}

// Captura de puntos para el plano "inclinado" (caballete): a diferencia de addLevelPoint (Mesa), NO hace falta
// fijar la superficie antes — al reves, lo natural es tocar 3-4 esquinas del tablero PRIMERO (para que el brazo
// calcule el angulo real) y recien despues fijar la superficie con "Fijar superficie aquí" en una de ellas.
function addTiltPoint() {
  if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
  const fk = forwardKinematics(state.displayAngles);
  const tip = toolTipFrom(fk.position, fk.orientation);
  drawing.tiltPoints.push({ x: tip.x, y: tip.y, z: tip.z });
  if (drawing.tiltPoints.length > 12) drawing.tiltPoints.shift(); // no crecer sin limite; los ultimos 12 alcanzan de sobra
  const fit = fitPlaneGeneral(drawing.tiltPoints);
  if (fit) {
    // Orienta la normal "hacia afuera" de la superficie (del lado del brazo, ver drawingPlane.js): el producto
    // cruzado promedio puede dar cualquiera de los dos sentidos opuestos, asi que se alinea con el eje "de vuelta"
    // de la pinza en este toque (orient.xAxis), igual criterio que usa el plano "pinza" para su propia normal.
    const back = fk.orientation.xAxis;
    if (fit.normal.x * back.x + fit.normal.y * back.y + fit.normal.z * back.z < 0) {
      fit.normal.x *= -1; fit.normal.y *= -1; fit.normal.z *= -1;
    }
  }
  drawing.tiltPlane = fit;
  persistDrawing();
  updateLevelInfo();
  refreshAlignButton(); // apenas hay 3+ puntos, usesSurfaceDir() pasa a exigir direccion: el boton ⊥ aparece recien ahora
  const n = drawing.tiltPoints.length;
  log(`🧭 Punto del plano inclinado ${n} capturado (${tip.x.toFixed(0)}, ${tip.y.toFixed(0)}, ${tip.z.toFixed(0)} mm)`);
  showToast({ title: "Punto capturado", text: n < 3 ? `${n} de 3 como mínimo` : "Plano recalculado", icon: "🧭" });
}

function clearTiltPoints() {
  drawing.tiltPoints = [];
  drawing.tiltPlane = null;
  persistDrawing();
  updateLevelInfo();
  refreshAlignButton(); // vuelve a no exigir direccion (ver el comentario en usesSurfaceDir) hasta nivelar de nuevo
  log("🧭 Nivelación del plano inclinado borrada");
}

function setDrawingPlane(name) {
  if (!PLANE_NAMES.includes(name) || name === drawing.plane) return;
  if (sequencePlaying) return log("No se puede cambiar de plano mientras se dibuja", true);
  drawing.plane = name;
  // El origen (Z=0) y la orientacion eran de la superficie anterior: hay que volver a fijarlos tocando la nueva con
  // el lapiz. La nivelacion NO se borra: son puntos en coordenadas ABSOLUTAS del mundo (ver addLevelPoint/addTiltPoint),
  // asi que siguen siendo validos si se vuelve a esta misma Mesa/Plano inclinado mas tarde — y mientras tanto no se
  // usan para nada (levelPoints solo aplica con plane==="mesa", tiltPoints solo con plane==="inclinado", cada uno
  // en su propio campo para no mezclar puntos de dos superficies distintas), asi que no molestan en los otros
  // planos. Antes se borraba siempre ademas, lo que obligaba a re-nivelar cada vez que se tocaba el selector.
  drawing.z0 = null;
  drawing.orient = null;
  resetDrawTrail();
  persistDrawing();
  updateDrawingFields();
  refreshAlignButton();
  // El brazo NO se mueve solo por elegir un plano (podria chocar desde una pose cualquiera): solo cambia a que superficie
  // apunta el recuadro rojo. Movete vos con el mando hasta la superficie nueva y usa Triángulo/"Fijar" o "⊥ Perpendicular".
  const where = name === "techo" ? "el techo (el lápiz apunta hacia arriba)"
    : name === "pared" ? "la pared del frente (el lápiz apunta horizontal, hacia la pared)"
    : name === "pinza" ? "donde quieras apuntar la pinza: el recuadro queda flotando en el espacio, perpendicular a hacia donde esté apuntando en ese momento"
    : name === "inclinado" ? "el tablero: primero tocá 3 o 4 esquinas y capturá cada una en «🧭 Nivelar superficie» para calcular el ángulo real, después apoyá el lápiz en una esquina y fijá la superficie"
    : "la mesa (el lápiz apunta hacia abajo)";
  log(`📐 Plano: ${PLANE_LABELS[name]}. Lleva el lápiz a ${where} con el mando y presioná Triángulo (△) o «Fijar» para fijar la superficie (o «⊥ Perpendicular» primero, si hace falta)`);
}

function setDrawingOrigin() {
  if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
  // Todo el dibujo se calcula para la PUNTA del lapiz (no la muñeca): Z=0 y el punto de referencia son los de la
  // punta. El punto donde se fija NO siempre es el centro del recuadro: es el que se eligió con el selector "El punto
  // donde fijes queda en" (drawing.originAnchor) — con el centro (por defecto) es igual que antes; con una esquina,
  // el recuadro queda armado hacia el lado que corresponda desde ahí, en vez de siempre crecer parejo para los dos
  // lados como si fuera el centro.
  const fk = forwardKinematics(state.displayAngles);
  const tip = toolTipFrom(fk.position, fk.orientation);
  // drawing.orient se captura ANTES de setOriginFromAnchorPoint: en el plano "pinza" el anclaje se calcula con la
  // base U/V/N de la pinza (planeFrame usa drawing.orient), asi que tiene que ser ya la orientacion NUEVA de este
  // fijado, no la vieja que hubiera quedado de antes.
  drawing.orient = JSON.parse(JSON.stringify(fk.orientation));
  // drawing.z0 tiene que quedar en algo no-null ANTES de setOriginFromAnchorPoint (si no, no toca z0 — ver esa
  // funcion): se pisa mas abajo con el valor final de todas formas.
  drawing.z0 = tip.z;
  // refOrigin = tip (el punto recien tocado), no el origen viejo: en "pared" decide de que lado esta el brazo, y el
  // offset del anclaje es chico comparado a la escala del cuarto, asi que da lo mismo cual de los dos se use.
  setOriginFromAnchorPoint(tip.x, tip.y, tip.z, tip);
  // La nivelacion (levelPoints/levelPlane) YA NO se borra aca: esos puntos estan en coordenadas ABSOLUTAS del mundo
  // (ver addLevelPoint), no relativas al Z=0 — la correccion que aplican (ver su uso en drawingFrame) se recalcula
  // sola contra el Z=0 que sea en cada momento, asi que vuelver a fijar la superficie (por ej. para ajustar el punto
  // de referencia) no invalida la nivelacion ya hecha. Antes se borraba siempre, obligando a re-nivelar cada vez que
  // se tocaba "Fijar superficie" — eso era lo que reportó el usuario como "pierdo la nivelacion al darle play".
  persistDrawing();
  updateDrawingFields();
  const pt = anchorPointWorld();
  log(`📍 ${drawing.plane === "mesa" ? "Z=0" : `Superficie (${PLANE_LABELS[drawing.plane].toLowerCase()})`} fijado: altura ${drawing.z0.toFixed(1)} mm, punto de referencia (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}) mm`);
  showToast({ title: drawing.plane === "mesa" ? "Z = 0 fijado" : "Superficie fijada", text: `Punto de referencia (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}) mm`, icon: "📍" });
}

// Al reves de setDrawingOrigin: en vez de fijar la superficie donde esta la punta, mueve la punta (con un
// movimiento suave, igual que alignToolTo/retreatToRead) hasta el punto de referencia YA fijado, con la misma
// orientacion que usa el dibujo en esa superficie — util para volver exactamente a ese punto fisico despues de
// haber movido el brazo a otro lado (p.ej. para revisar el dibujo o sacar el pizarron y volver a ponerlo).
async function goToDrawingOrigin() {
  if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
  if (sequencePlaying) return log("Ya se esta reproduciendo una secuencia", true);
  if (drawing.z0 === null) return log(`Primero fijá ${drawing.plane === "mesa" ? "Z=0" : "la superficie"} con «Fijar superficie aquí»`, true);
  const target = anchorPointWorld();
  const orient = drawing.orient || forwardKinematics(state.displayAngles).orientation;
  const toolDir = drawingToolDir(orient);
  const res = inverseKinematicsTool(target, toolDir, [...state.displayAngles], { tool: toolSpec(), freeJoints: ikJoints(), maxIter: 1500 });
  if (!res.converged) return log(`No se pudo llevar la herramienta a ese punto (${target.x.toFixed(0)}, ${target.y.toFixed(0)}, ${target.z.toFixed(0)} mm): queda fuera del alcance del brazo desde la pose actual`, true);
  log(`↩ Llevando la herramienta al punto fijado (${target.x.toFixed(1)}, ${target.y.toFixed(1)}, ${target.z.toFixed(1)}) mm...`);
  await runSequence([{ angles: res.angles, gripperOpen: state.gripperOpen }], { label: "Traer brazo al origen", maxSpeed: DRAWING_MAX_SPEED, accelFactor: DRAWING_ACCEL_FACTOR });
}

function endDrawingStroke() {
  if (drawing.current && drawing.current.length >= 2) {
    drawing.strokes.push(drawing.current);
    persistDrawing();
    updateDrawingArea(); // refresca la vista previa naranja del 3D con el trazo recien terminado
  }
  drawing.current = null;
  drawing.source = null;
  dibFingerId = null;
}

const clamp01 = (v) => Math.min(1, Math.max(0, v));

// touch: {fingers: [{id, x, y}], click} con x/y en 0..1 (todo el trackpad = todo el pizarron).
function drawingHandleTouch(touch) {
  if (drawing.source === "mouse") return; // un trazo con el mouse en curso: el trackpad no lo corta
  if (!isDrawingTab() || sequencePlaying) {
    if (drawing.current) endDrawingStroke();
    return;
  }
  const f = (touch.fingers || [])[0];
  if (!f) {
    if (drawing.current || drawing.cursor) {
      endDrawingStroke();
      drawing.cursor = null;
      renderDrawing();
    }
    return;
  }
  const p = { x: clamp01(f.x), y: clamp01(f.y) };
  drawing.cursor = p;
  if (!drawing.current || f.id !== dibFingerId) {
    endDrawingStroke();
    drawing.current = [p];
    drawing.source = "touch";
    dibFingerId = f.id;
  } else {
    const last = drawing.current[drawing.current.length - 1];
    if (Math.hypot((p.x - last.x) * 2, p.y - last.y) > 0.002) drawing.current.push(p);
  }
  renderDrawing();
}

// Direccion en que apunta la herramienta al dibujar. En un plano que no es la mesa (o con el marcador perpendicular) SIEMPRE es
// contra la superficie (-N); en la mesa con pinza/ejes/marcador en linea se conserva la orientacion guardada al fijar Z=0.
// Caso especial "inclinado" SIN nivelar todavia (menos de 3 puntos capturados): drawingFrame() no tiene de donde sacar
// la normal real todavia, asi que cae al default (horizontal, igual que la mesa) — exigir que la herramienta apunte
// "perpendicular a esa superficie" en ese momento seria exigirle que apunte derecho hacia abajo, lo cual bloquea
// justamente el movimiento libre que hace falta para ALCANZAR los 3-4 puntos del tablero real (que puede estar en
// cualquier angulo). Mientras tanto se trata como si no hubiera ninguna direccion fija que exigir; en cuanto hay plano
// nivelado (drawing.tiltPlane) vuelve a comportarse como cualquier otro plano no-mesa.
const usesSurfaceDir = () => {
  if (drawing.plane === "inclinado" && !drawing.tiltPlane) return false;
  return drawing.plane !== "mesa" || toolNeedsSurfaceDir();
};
function drawingToolDir(orient) {
  return usesSurfaceDir() ? surfaceToolDir() : toolDirFrom(orient);
}
const angleBetween = (a, b) => (Math.acos(Math.max(-1, Math.min(1, a.x * b.x + a.y * b.y + a.z * b.z))) * 180) / Math.PI;

// Resuelve TODA la cinematica antes de mover nada (si algo no se alcanza, el brazo no se mueve) y reproduce.
// targets: puntos LOCALES del plano de dibujo (x a lo largo de U, y a lo largo de V, z = altura sobre la superficie).
// rollRefFor(i, targets): opcional, solo para Pintura con brocha/rodillo — devuelve {x,y} (direccion LOCAL del plano, sin
// Z) hacia la que debe quedar "de canto" la herramienta en el punto i (ver inverseKinematicsToolRoll en kinematics.js).
// Sin esto (Dibujo, aerografo) J6 no se toca aparte: se resuelve como siempre (ikJoints incluye J6 solo con el marcador).
async function runDrawingTargets(targets, label, rollRefFor) {
  // Los objetivos son posiciones de la PUNTA. Se resuelve la cinematica para la punta manteniendo la herramienta apuntando
  // siempre igual (si no, al recorrer la hoja se inclina y la punta se desvia).
  if (usesSurfaceDir()) {
    // la herramienta debe quedar perpendicular a la superficie antes de planear: se alinea primero (movimiento suave)
    const cur = toolDirFrom(forwardKinematics(state.displayAngles).orientation);
    if (angleBetween(cur, surfaceToolDir()) > MARKER_TILT_TOL_DEG) {
      if (!(await alignToolTo(surfaceToolDir(), `apuntar la herramienta contra ${PLANE_LABELS[drawing.plane].toLowerCase()}`))) return false;
      if (angleBetween(toolDirFrom(forwardKinematics(state.displayAngles).orientation), surfaceToolDir()) > MARKER_TILT_TOL_DEG) return false;
    }
  }
  const fk0 = forwardKinematics(state.displayAngles);
  const orient = drawing.orient || fk0.orientation;
  const toolDir = drawingToolDir(orient);
  let seed = [...state.displayAngles];
  // Antes de ir al primer trazo la punta se aleja de la superficie en linea recta (a lo largo de N): si estaba apoyada,
  // ir directo arrastraria una raya...
  const hereL = worldToPlane(toolTipFrom(fk0.position, fk0.orientation));
  const safeH = drawing.lift;
  const lead = [];
  const top = { x: hereL.x, y: hereL.y, z: Math.max(hereL.z, safeH) };
  if (hereL.z < safeH - 0.5) {
    const n = Math.ceil((safeH - hereL.z) / 5);
    for (let k = 1; k <= n; k++) lead.push({ x: hereL.x, y: hereL.y, z: hereL.z + ((safeH - hereL.z) * k) / n });
  }
  // ...y de ahi viaja en el aire hasta el primer punto en pasos chicos (de un solo salto, el cambio de articulacion
  // es enorme y se confunde con una singularidad).
  const first = targets[0];
  const gap = Math.hypot(first.x - top.x, first.y - top.y, first.z - top.z);
  const hops = Math.ceil(gap / 8);
  for (let k = 1; k < hops; k++) {
    const u = k / hops;
    lead.push({ x: top.x + (first.x - top.x) * u, y: top.y + (first.y - top.y) * u, z: top.z + (first.z - top.z) * u });
  }
  targets = [...lead, ...targets];
  const points = [];
  // Resolver la cinematica de CADA posicion, una por una, puede tardar varios segundos en dibujos grandes (medido en
  // esta Raspberry: ~1-2 ms por posicion, ver DRAWING_MAX_TARGETS) — y HASTA ACA abajo era un for sincrono sin ningun
  // `await`, asi que la pagina quedaba congelada ese rato entero (sin repintar, sin poder tocar "Detener") antes de
  // que el brazo arrancara a moverse siquiera. Por eso: se bloquea la interfaz (como durante la reproduccion) para
  // que no se puedan disparar dos resoluciones a la vez, se cede el hilo cada tantas posiciones (manteniendo la
  // pagina viva y a "Detener" funcionando ya desde esta etapa, no solo durante el movimiento) y se avisa el progreso.
  // sequencePlaying tambien se marca aca (no solo adentro de runSequence, mas abajo): al ceder el hilo cada tantas
  // posiciones (ver YIELD_EVERY) se abre una ventana real para que el mando mueva el brazo en jog mientras todavia se
  // esta resolviendo — todos los jog ya chequean sequencePlaying para no pisarse con una reproduccion en curso, asi
  // que marcarlo desde ahora los bloquea tambien durante la resolucion. Se despeja en el finally (no en runSequence)
  // para que runSequence pueda volver a marcarlo el solo, como si esta etapa no hubiera pasado.
  sequencePlaying = true;
  setUiLocked(true);
  sequenceStop = false;
  const YIELD_EVERY = 40;
  // Punto a punto se busca la solucion MAS CERCANA a la anterior, no cualquiera que converja: por defecto (rapido) el
  // resolutor puede terminar en una configuracion bien distinta aunque el objetivo se movio poquito, si esa zona esta
  // mal condicionada — eso es el "salto brusco" de J1-J5. Si el primer intento salta, se reintenta con pasos mas chicos
  // (mas iteraciones, mas lento) para que camine hacia la solucion cercana en vez de otra lejana; recien si ni asi se
  // puede, se avisa y no se mueve.
  const ATTEMPTS = [{ maxIter: 1500 }, { maxIter: 4000, maxStepDeg: 2 }, { maxIter: 6000, maxStepDeg: 0.8 }];
  // El giro de J6 forzado (brocha/rodillo) se calcula analiticamente, no de a pasos: si J6 arranca lejos del angulo que
  // hace falta (p.ej. al primer punto del trazo, viene de donde haya quedado ANTES de pintar, sin relacion con el
  // trazo) el calculo pide todo el giro de un solo saque, y eso SI puede superar DRAWING_MAX_JUMP_DEG sin que haya
  // ningun problema real (la muñeca gira 360° sin limite: no es una singularidad). Por eso el giro tambien se pacea,
  // igual que la posicion (maxRollStepDeg): si falta mucho, avanza solo esto por paso y termina de alcanzarlo en los
  // pasos siguientes, sobre la marcha — no hace falta ver el trazo completo entero para saber cuanto girar.
  const MAX_ROLL_STEP_DEG = 20;
  const solveStep = (targetXYZ, rollWorld, skipJumpCheck) => {
    let best = null;
    for (const extra of ATTEMPTS) {
      const opts = { tool: toolSpec(), maxRollStepDeg: MAX_ROLL_STEP_DEG, ...extra };
      const r = rollWorld
        ? inverseKinematicsToolRoll(targetXYZ, toolDir, rollWorld, seed, opts)
        : inverseKinematicsTool(targetXYZ, toolDir, seed, { ...opts, freeJoints: ikJoints() });
      if (!r.converged) continue;
      const jump = Math.max(...r.angles.map((a, j) => Math.abs(a - seed[j])));
      if (jump <= DRAWING_MAX_JUMP_DEG || skipJumpCheck) return { r, jump, ok: true };
      if (!best || jump < best.jump) best = { r, jump, ok: false };
    }
    // Ultimo recurso, muy raro con el paceo de arriba ya puesto: si ni asi hay una solucion cercana (la posicion misma
    // esta mal condicionada ahi, no el giro), se prueba sin forzar giro — sigue el trazo, pierde el "de canto" en ese
    // punto puntual, en vez de frenar toda la pintura.
    if (rollWorld) {
      for (const extra of ATTEMPTS) {
        const opts = { tool: toolSpec(), ...extra };
        const r = inverseKinematicsTool(targetXYZ, toolDir, seed, { ...opts, freeJoints: ikJoints() });
        if (!r.converged) continue;
        const jump = Math.max(...r.angles.map((a, j) => Math.abs(a - seed[j])));
        if (jump <= DRAWING_MAX_JUMP_DEG || skipJumpCheck) return { r, jump, ok: true, rollSkipped: true };
        if (!best || jump < best.jump) best = { r, jump, ok: false };
      }
    }
    return best;
  };

  try {
    let rollSkippedWarned = false;
    for (let i = 0; i < targets.length; i++) {
      if (i > 0 && i % YIELD_EVERY === 0) {
        await sleep(0); // cede el hilo: la pagina sigue viva y "Detener" alcanza a registrarse
        if (sequenceStop) { log(`Resolución cancelada en la posición ${i} de ${targets.length}`, true); return false; }
        if (targets.length > 1000 && i % (YIELD_EVERY * 10) === 0) log(`Resolviendo posición ${i} de ${targets.length}...`);
      }
      const t = planeToWorld(targets[i]);
      const rr = rollRefFor ? rollRefFor(i, targets) : null; // null = sin giro que forzar aca (viaje, o trazo degenerado): J6 se queda como esta
      const rollWorld = rr ? vecToWorld(drawingFrame(), rr.x, rr.y, 0) : null;
      const found = solveStep({ x: t.x, y: t.y, z: t.z }, rollWorld, i === 0); // el primer punto (desde la pose actual) no se exige
      if (!found) {
        log(`El recorrido se sale del alcance del brazo (posición ${i + 1} de ${targets.length}: X ${t.x.toFixed(0)}, Y ${t.y.toFixed(0)}, Z ${t.z.toFixed(0)} mm de la punta). Achicá el ancho o mové el centro`, true);
        return false;
      }
      if (!found.ok) {
        log(`Salto brusco de articulación en la posición ${i + 1} de ${targets.length} (esa posición está mal condicionada, ni buscando despacio se evita): mové el centro o achicá el área`, true);
        return false;
      }
      if (found.rollSkipped && !rollSkippedWarned) {
        rollSkippedWarned = true;
        log(`En la posición ${i + 1} de ${targets.length} no se pudo calcular el giro "de canto" (dirección degenerada en ese punto): por ese tramo la herramienta sigue el trazo igual, solo sin girar ahí`, true);
      }
      seed = found.r.angles;
      points.push({ angles: seed, gripperOpen: state.gripperOpen });
    }
  } finally {
    sequencePlaying = false; // runSequence (abajo) lo vuelve a marcar el solo si se llega a reproducir
    setUiLocked(false); // idem: runSequence vuelve a bloquear la interfaz por su cuenta
  }
  // Dibujar exige precision: velocidad tope y curvas mas suaves en las esquinas para que los motores puedan seguirlas.
  return await runSequence(points, { label, maxSpeed: DRAWING_MAX_SPEED, accelFactor: DRAWING_ACCEL_FACTOR });
}

function drawingReady() {
  if (state.estopped) { log("Bloqueado: hay un paro de emergencia activo", true); return false; }
  if (sequencePlaying) { log("Ya se esta reproduciendo una secuencia", true); return false; }
  if (drawing.z0 === null) { log(`Primero fijá ${drawing.plane === "mesa" ? "Z=0" : "la superficie"}: llevá el lápiz a ${drawing.plane === "mesa" ? "la mesa" : drawing.plane === "techo" ? "el techo" : drawing.plane === "inclinado" ? "el tablero" : "la pared"} y presioná Triángulo (△) o el botón Fijar`, true); return false; }
  return true;
}

// Al terminar de escribir, el lapiz se corre hacia la esquina superior-izquierda de lo que se dibujo (con un
// margen para no taparlo) para poder leerlo sin que la pinza quede encima. No sale del recuadro de dibujo: ahi
// podria quedar fuera del alcance del brazo o chocar contra algo.
const RETREAT_MARGIN_MM = 30; // unos 3 cm: alcanza para ver la letra sin alejarse de mas

async function retreatToRead(strokes, cfg) {
  const { w, h, lift } = cfg;
  let dxMin = Infinity, dyMax = -Infinity;
  for (const s of strokes) {
    for (const p of s) {
      const dx = (p.x - 0.5) * w, dy = -(p.y - 0.5) * h; // mismo mapeo LOCAL (sin rotar/trasladar) que strokesToTargets
      if (dx < dxMin) dxMin = dx;
      if (dy > dyMax) dyMax = dy;
    }
  }
  if (!Number.isFinite(dxMin)) return; // no debería pasar (ya se filtraron trazos vacíos), por las dudas
  const hw = w / 2, hh = h / 2;
  // esquina superior-izquierda de lo dibujado + margen, sin salirse nunca del recuadro de dibujo
  const localX = Math.max(-hw, Math.min(hw, dxMin - RETREAT_MARGIN_MM));
  const localY = Math.max(-hh, Math.min(hh, dyMax + RETREAT_MARGIN_MM));
  const r = rotatedOffset(localX, localY);
  const target = planeToWorld({ x: r.x, y: r.y, z: lift });
  const orient = drawing.orient || forwardKinematics(state.displayAngles).orientation;
  const toolDir = drawingToolDir(orient);
  const res = inverseKinematicsTool(target, toolDir, [...state.displayAngles], { tool: toolSpec(), freeJoints: ikJoints(), maxIter: 1500 });
  if (!res.converged) { log("No se pudo alejar el lápiz para leer (esa posición queda fuera de alcance): se queda donde terminó", true); return; }
  await runSequence([{ angles: res.angles, gripperOpen: state.gripperOpen }], { label: "Alejarse para leer", maxSpeed: DRAWING_MAX_SPEED, accelFactor: DRAWING_ACCEL_FACTOR });
}

async function playDrawing() {
  if (!drawingReady()) return;
  const strokes = drawing.strokes.filter((s) => s.length >= 2);
  if (strokes.length === 0) return log("El pizarrón está vacío: dibujá algo con el trackpad", true);
  const cfg = drawingCfg();
  const targets = strokesToTargets(strokes, localDrawingCfg());
  if (targets.length > DRAWING_MAX_TARGETS) return log(`El dibujo tiene demasiado detalle (${targets.length} posiciones, máximo ${DRAWING_MAX_TARGETS}): hacelo más simple o achicá el ancho`, true);
  log(`✏️ Dibujando: ${strokes.length} trazos, ${targets.length} posiciones`);
  resetDrawTrail();
  drawTrail.on = true;
  let ok = false;
  try {
    ok = await runDrawingTargets(targets, "Dibujo");
  } finally {
    drawTrail.on = false;
  }
  if (ok) await retreatToRead(strokes, cfg);
}

// Recorrer area: marca el borde del recuadro como un trazo cerrado (sube y baja en Z como cualquier trazo): el lapiz llega
// al primer vertice, baja al papel, recorre el rectangulo y sube. El trazo verde queda solo sobre el recuadro.
const FRAME_STROKE = [{ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 1, y: 1 }, { x: 0, y: 1 }, { x: 0, y: 0 }];
async function frameDrawingArea() {
  if (!drawingReady()) return;
  log("⬜ Marcando el borde del área de dibujo...");
  resetDrawTrail();
  drawTrail.on = true;
  try {
    await runDrawingTargets(strokesToTargets([FRAME_STROKE], localDrawingCfg()), "Recorrido del área");
  } finally {
    drawTrail.on = false;
  }
}

// ---------- Pintura: brocha (reusa el pizarrón de Dibujo, con la brocha "de canto" siguiendo cada trazo), rodillo y
// aerógrafo (franjas paralelas que cubren toda el área, ver paintPath.js). Comparten con Dibujo el plano/superficie
// (drawing.plane/z0/cx/cy/rot/w/lift: fijar la superficie es la misma accion sea para dibujar o para pintar) pero cada
// herramienta tiene su propia configuracion en paintCfg (pestaña Pintura). ----------

// Brocha: mismos trazos del pizarrón de Dibujo (letras, líneas, lo que se importó de DXF/SVG), pero ejecutados con la
// brocha de canto siguiendo la direccion de cada trazo (J6 calculado aparte, ver runDrawingTargets/rollRefFor).
async function playPaintBrush() {
  if (!drawingReady()) return;
  const strokes = drawing.strokes.filter((s) => s.length >= 2);
  if (strokes.length === 0) return log("El pizarrón está vacío: dibujá el trazo (con el trackpad del mando, el mouse o el dedo, ahí arriba) y volvé a tocar Pintar con el brazo", true);
  const targets = strokesToTargets(strokes, localDrawingCfg());
  if (targets.length > DRAWING_MAX_TARGETS) return log(`El trazo tiene demasiado detalle (${targets.length} posiciones, máximo ${DRAWING_MAX_TARGETS}): simplificalo en la pestaña Dibujo`, true);
  log(`🖌️ Pintando con la brocha: ${strokes.length} trazos, ${targets.length} posiciones`);
  const rollRefFor = (i, tgts) => {
    if (!tgts[i].pen) return null; // en el aire (subiendo/viajando) no importa el giro: se mantiene el que tenia
    // vecino anterior y siguiente DENTRO DEL MISMO TRAZO (mismo "pen"): en el borde entre dos trazos el vecino de al
    // lado pertenece a otro trazo (o es un viaje), y mezclar esas direcciones daba una tangente sin sentido — eso era
    // el "salto brusco" real: J6 tenia que girar ~180° de golpe porque el objetivo de giro era practicamente al azar.
    let a = i, b = i;
    while (a > 0 && tgts[a - 1].pen) a--;
    while (b < tgts.length - 1 && tgts[b + 1].pen) b++;
    const p0 = tgts[Math.max(a, i - 1)], p1 = tgts[Math.min(b, i + 1)];
    const dx = p1.x - p0.x, dy = p1.y - p0.y;
    const n = Math.hypot(dx, dy);
    if (n < 1e-6) return null; // un solo punto (o un tramo de largo cero): no hay tangente que calcular, se mantiene la anterior
    // Perpendicular a la tangente del trazo (rotada 90°), no la tangente misma: el ANCHO de la brocha (el lado "de
    // canto") tiene que quedar CRUZADO al trazo para pintar un trazo grueso parejo, como un marcador de punta plana —
    // con la tangente derecha, la brocha iba de filo (angosta) en vez de plana.
    return { x: -dy / n, y: dx / n };
  };
  resetDrawTrail();
  drawTrail.on = true;
  let ok = false;
  try {
    ok = await runDrawingTargets(targets, "Pintura (brocha)", rollRefFor);
  } finally {
    drawTrail.on = false;
  }
  if (ok) await retreatToRead(strokes, drawingCfg());
}

// Rodillo: franjas paralelas (zigzag) que cubren TODO el recuadro rojo, con el rodillo siempre de canto en la
// direccion de la franja (el eje real del rodillo queda perpendicular al recorrido, como al pintar de verdad).
async function playPaintRoller() {
  if (!drawingReady()) return;
  const stripe = Math.max(15, paintCfg.rodilloWidth * (1 - paintCfg.overlap / 100));
  const { targets, stripes, coverageMm } = rasterFill({
    w: drawing.w, h: drawing.h, stripe, z0: 0, lift: drawing.lift, axis: paintCfg.axis, corner: paintCfg.corner,
  });
  if (targets.length > DRAWING_MAX_TARGETS) return log(`El área es demasiado grande para el ancho del rodillo (${targets.length} posiciones, máximo ${DRAWING_MAX_TARGETS}): achicá el recuadro (pestaña Dibujo) o usá un rodillo más ancho`, true);
  log(`🖌️ Pintando con el rodillo: ${stripes} pasadas de ${paintCfg.rodilloWidth} mm (cubre ${coverageMm.toFixed(0)} mm)`);
  const rollRef = paintCfg.axis === "v" ? { x: 1, y: 0 } : { x: 0, y: 1 }; // eje del rodillo perpendicular a la franja
  resetDrawTrail();
  drawTrail.on = true;
  try {
    await runDrawingTargets(targets, "Pintura (rodillo)", () => rollRef);
  } finally {
    drawTrail.on = false;
  }
}

// Aerógrafo: igual que el rodillo pero sin tocar la superficie (queda a standoffMm) y sin importarle el giro (el spray
// es simetrico), con `passes` pasadas completas para distribuir mejor la pintura.
async function playPaintSpray() {
  if (!drawingReady()) return;
  const stripe = Math.max(5, paintCfg.boquillaWidth);
  // z0: 0 (no paintCfg.standoffMm) — el standoff YA está sumado dentro de toolSpec() (la "punta virtual" que resuelve
  // la cinemática es, para el aerógrafo, el punto donde el rociado llega a la superficie); sumarlo también acá hacía
  // que la boquilla quedara a standoffMm*2 de la superficie real: un hueco visible con el recuadro rojo y una altura
  // que nunca bajaba lo suficiente como para que sampleDrawTrail() dibujara el rastro verde (igual que rodillo/brocha).
  // lift: drawing.lift (NO standoffMm+15) — el aerógrafo YA flota a standoffMm sin tocar nunca la superficie, no
  // necesita un colchón extra al viajar entre franjas como sí hace falta con brocha/rodillo (que SI tocan y podrían
  // arrastrar pintura fresca). Ese "+15" era otro resto de la epoca del standoff duplicado: con Distancia en 90mm
  // hacia que cada viaje entre franjas se fuera 105mm de la pared en vez de los pocos mm de Levantar.
  const { targets, stripes, coverageMm } = rasterFillPasses(
    { w: drawing.w, h: drawing.h, stripe, z0: 0, lift: drawing.lift, axis: paintCfg.axis, corner: paintCfg.corner },
    paintCfg.passes
  );
  if (targets.length > DRAWING_MAX_TARGETS) return log(`El área/las pasadas son demasiadas (${targets.length} posiciones, máximo ${DRAWING_MAX_TARGETS}): achicá el recuadro, usá una boquilla más ancha o menos pasadas`, true);
  log(`🖌️ Pintando con el aerógrafo: ${stripes} franjas × ${paintCfg.passes} pasada(s) a ${paintCfg.standoffMm} mm (cubre ${coverageMm.toFixed(0)} mm)`);
  resetDrawTrail();
  drawTrail.on = true;
  try {
    await runDrawingTargets(targets, "Pintura (aerógrafo)");
  } finally {
    drawTrail.on = false;
  }
}

// Aerógrafo "trazo" (aeroMode === "trazo"): igual que la Brocha, sigue el mismo pizarrón de Dibujo, pero sin tocar la
// superficie (el standoffMm ya está incluido en toolSpec) y SIN forzar el giro de J6 — a diferencia de la brocha/el
// rodillo, el rociado del aerógrafo es simétrico, no hace falta orientarlo "de canto" contra el trazo. Sirve para
// escribir con el aerógrafo en vez de cubrir todo el recuadro.
async function playPaintSprayStroke() {
  if (!drawingReady()) return;
  const strokes = drawing.strokes.filter((s) => s.length >= 2);
  if (strokes.length === 0) return log("El pizarrón está vacío: dibujá el trazo (con el trackpad del mando, el mouse o el dedo, ahí arriba) y volvé a tocar Pintar con el brazo", true);
  const targets = strokesToTargets(strokes, localDrawingCfg());
  if (targets.length > DRAWING_MAX_TARGETS) return log(`El trazo tiene demasiado detalle (${targets.length} posiciones, máximo ${DRAWING_MAX_TARGETS}): simplificalo`, true);
  log(`🖌️ Escribiendo con el aerógrafo: ${strokes.length} trazos, ${targets.length} posiciones, a ${paintCfg.standoffMm} mm de la superficie`);
  resetDrawTrail();
  drawTrail.on = true;
  let ok = false;
  try {
    ok = await runDrawingTargets(targets, "Pintura (aerógrafo, trazo)");
  } finally {
    drawTrail.on = false;
  }
  if (ok) await retreatToRead(strokes, drawingCfg());
}

function playPaint() {
  if (tool.mode === "brocha") return playPaintBrush();
  if (tool.mode === "rodillo") return playPaintRoller();
  if (tool.mode === "aerografo") return paintCfg.aeroMode === "trazo" ? playPaintSprayStroke() : playPaintSpray();
  return log("Elegí una herramienta de pintura (Brocha, Rodillo o Aerógrafo)", true);
}

// ---------- Trípode: el brazo sostiene un teléfono/cámara y filma un punto objetivo fijo (tripod.target), con
// movimientos de órbita/acercamiento-alejamiento/paneo alrededor de él — ver tripodPath.js (la matemática esférica,
// pura) y runCameraTargets (abajo: mismo patrón que runDrawingTargets, pero en coordenadas del MUNDO en vez de las
// de un plano — la cámara puede apuntar para cualquier lado, no solo contra una superficie). ----------

const TRIPOD_UP = { x: 0, y: 0, z: 1 }; // referencia de "arriba" del mundo: la cámara/teléfono queda derecha salvo que se pida otra cosa
const TRIPOD_MAX_JUMP_DEG = 30;

// Resuelve TODA la cinemática antes de mover nada (si algo no se alcanza, o si hay riesgo de choque —
// runSequence/playRun ya lo revisan siempre, con o sin motores reales— no se mueve nada) y reproduce.
// targets: [{pos:{x,y,z}, dir:{x,y,z}}] en coordenadas del MUNDO.
// Cuánto durar el recorrido: por defecto DRAWING_MAX_SPEED (rápido, como dibujo/pintura). Si el usuario pidió una
// Duración (s) mayor a 0, se prueba UNA VEZ a velocidad máxima (planSmoothRun con speed=1, sin mover nada de verdad)
// para ver cuánto tardaría, y de ahí se saca qué fracción de velocidad hace falta para estirarlo a lo pedido — nunca
// para ir MÁS rápido que lo normal (útil para timelapses: paneos/órbitas bien lentos), sólo más lento.
function speedForDuration(points) {
  if (!(tripod.durationSec > 0) || points.length < 2) return DRAWING_MAX_SPEED;
  const maxVel = JOINT_LIMITS.map((l, i) => {
    const cap = real.enabled && realJointMaxVel ? realJointMaxVel[i] : undefined;
    return cap !== undefined ? Math.min(l.maxVel, cap) : l.maxVel;
  });
  const probe = planSmoothRun([...state.displayAngles], points, maxVel, 1, { accelFactor: DRAWING_ACCEL_FACTOR });
  if (!probe.duration) return DRAWING_MAX_SPEED;
  const needed = probe.duration / tripod.durationSec;
  return Math.min(DRAWING_MAX_SPEED, Math.max(0.005, needed));
}

async function runCameraTargets(targets, label, runOpts = {}) {
  const { useDuration = true } = runOpts;
  let seed = [...state.displayAngles];
  const points = [];
  const ATTEMPTS = [{ maxIter: 1500 }, { maxIter: 4000, maxStepDeg: 2 }, { maxIter: 6000, maxStepDeg: 0.8 }];
  const solveStep = (pos, dir, skipJumpCheck) => {
    let best = null;
    // maxRollStepDeg pacea el giro de J6 para que un RECORRIDO de varios puntos no de un salto brusco de uno al
    // siguiente — pero en el PRIMER punto (o en un llamado de un solo punto, como "Ir al arranque") no hay "punto
    // anterior" que cuidar: si se limita igual, el giro a vertical queda A MEDIO CAMINO y sumarle despues el +90 de
    // Video Horizontal no da el horizontal correcto, da cualquier angulo intermedio (y cada vez que se vuelve a tocar
    // algo que reubique el brazo, el giro se recalcula desde ese intermedio y se va "perdiendo" mas). Sin pacear en
    // el primer punto, el giro resuelve siempre COMPLETO y de una sola vez (correcto sea cual sea el angulo previo).
    const maxRollStepDeg = skipJumpCheck ? Infinity : 20;
    for (const extra of ATTEMPTS) {
      const opts = { tool: toolSpec(), maxRollStepDeg, ...extra };
      const r = inverseKinematicsToolRoll(pos, dir, TRIPOD_UP, seed, opts);
      if (!r.converged) continue;
      const jump = Math.max(...r.angles.map((a, j) => Math.abs(a - seed[j])));
      if (jump <= TRIPOD_MAX_JUMP_DEG || skipJumpCheck) return { r, jump, ok: true };
      if (!best || jump < best.jump) best = { r, jump, ok: false };
    }
    return best;
  };
  for (let i = 0; i < targets.length; i++) {
    const { pos, dir } = targets[i];
    const found = solveStep(pos, dir, i === 0);
    if (!found) {
      log(`El recorrido se sale del alcance del brazo en la posición ${i + 1} de ${targets.length}. Achicá el radio o el rango del movimiento`, true);
      return false;
    }
    if (!found.ok) {
      log(`Salto brusco de articulación en la posición ${i + 1} de ${targets.length}: probá un rango más chico o un radio distinto`, true);
      return false;
    }
    seed = found.r.angles;
    points.push({ angles: seed, gripperOpen: state.gripperOpen });
  }
  // Orientacion del VIDEO: todo lo de arriba resuelve SIEMPRE el celular "vertical" (S alineado con TRIPOD_UP), para
  // que el paso a paso (maxRollStepDeg) no tenga sorpresas. Si el usuario pidio horizontal, se gira J6 90° de mas
  // ACA, en un solo paso final sobre todo el recorrido ya resuelto — no adentro del solve, para no ir arrastrando el
  // +90 de un punto al siguiente (eso lo iria sumando de nuevo en cada paso y terminaria en cualquier angulo). J6 es
  // continuo (sin tope), asi que sumar 90° es siempre seguro.
  if (tripod.videoOrientation === "horizontal") {
    for (const p of points) p.angles = p.angles.map((a, j) => (j === 5 ? a + 90 : a));
  }
  const maxSpeed = useDuration ? speedForDuration(points) : DRAWING_MAX_SPEED;
  return await runSequence(points, { label, maxSpeed, accelFactor: DRAWING_ACCEL_FACTOR });
}

function tripodReady() {
  if (state.estopped) { log("Bloqueado: hay un paro de emergencia activo", true); return false; }
  if (sequencePlaying) { log("Ya se está reproduciendo una secuencia", true); return false; }
  if (!tripod.target) { log("Primero fijá el objetivo: apuntá la cámara al objeto y presioná «Fijar objetivo aquí»", true); return false; }
  return true;
}

// "Fijar objetivo aquí": el objetivo es LITERALMENTE donde está la punta de la herramienta en este momento (como
// tocar el objeto para marcarlo, igual que "Fijar superficie" en Dibujo/Pintura) — después se configura a mano el
// Radio (qué tan atrás poner la cámara) para filmarlo desde una distancia real, sin acercarse a chocarlo.
// OJO: el objetivo NO es la punta de la cámara (eso pondría el objeto pegado a la cámara, radio≈0 — el bug real que
// encontró el usuario). Es un punto ADELANTE de la cámara, a la distancia aproximada donde está el objeto de
// verdad (tripod.aimDistance, un numero a ojo — no hace falta tocar el objeto ni medirlo exacto): apuntá la cámara
// hacia el objeto desde donde esté el brazo, sin acercarte, y fijá.
// Ubica el objetivo SOLO, la primera vez que se entra a Trípode (nunca si ya hay uno puesto: no lo mueve de donde el
// usuario lo haya dejado). Antes había un botón "Fijar objetivo aquí" para esto, pero no cumplía ninguna función que
// no cumplieran ya "Ajustar objetivo" y el mando (que mueven el punto en vivo y en directo) — se sacó el botón y esto
// se llama solo al abrir la pestaña.
function ensureTripodTarget() {
  if (tripod.target || state.estopped) return;
  const fk = forwardKinematics(state.displayAngles);
  const tip = toolTipFrom(fk.position, fk.orientation);
  const dir = toolDirFrom(fk.orientation);
  const d = tripod.aimDistance;
  const target = { x: tip.x + dir.x * d, y: tip.y + dir.y * d, z: tip.z + dir.z * d };
  tripod.target = { x: Math.round(target.x * 10) / 10, y: Math.round(target.y * 10) / 10, z: Math.round(target.z * 10) / 10 };
  persistTripod();
  log(`🎯 Objetivo ubicado en (${tripod.target.x}, ${tripod.target.y}, ${tripod.target.z}) mm (a ${d} mm de la cámara, hacia donde estaba apuntando). Corregilo con "Ajustar objetivo" o el mando hasta que quede sobre el objeto real`);
}

// Dónde está la cámara AHORA, descripto respecto al objetivo (radio/ángulo/altura) — se recalcula de la pose real
// del brazo cada vez, nunca de un numero guardado: asi "Grabar movimiento" siempre arranca de donde el brazo
// REALMENTE está (aunque lo hayas movido a mano con el mando, o nunca hayas tocado "Ir a esta posición"), en vez de
// exigir que primero coincida exacto con unos campos — eso era lo que fallaba y tiraba error.
// Dónde está la cámara AHORA, descripto respecto al objetivo (radio/ángulo/altura) — solo para los botones "usar
// posición actual" (rellenan un campo con esto); el recorrido en sí ya NO depende de esto para nada, se arma
// siempre con los numeros explícitos de los campos (ver tripodMovePath).
function currentSpherical() {
  const fk = forwardKinematics(state.displayAngles);
  const tip = toolTipFrom(fk.position, fk.orientation);
  const t = tripod.target;
  const dx = tip.x - t.x, dy = tip.y - t.y, dz = tip.z - t.z;
  const radius = Math.hypot(dx, dy, dz);
  const azimuthDeg = (Math.atan2(dy, dx) * 180) / Math.PI;
  const elevationDeg = (Math.asin(Math.max(-1, Math.min(1, dz / (radius || 1)))) * 180) / Math.PI;
  return { radius, azimuthDeg, elevationDeg };
}

// El recorrido completo de la Órbita/Paneo/Acercamiento-Alejamiento, con los limites EXPLICITOS de los campos (nada
// se adivina de "donde este el brazo ahora"): sirve tanto para la vista previa naranja como para grabar de verdad,
// así lo que se ve ANTES de moverse es EXACTO a lo que va a pasar.
function tripodMovePath() {
  if (!tripod.target) return null;
  if (tripod.moveType === "dolly") {
    const from = { radius: tripod.dollyFromMm, azimuthDeg: tripod.azimuthDeg, elevationDeg: tripod.elevationDeg };
    return dollyPath(tripod.target, from, tripod.dollyToMm);
  }
  const from = { radius: tripod.radius, azimuthDeg: tripod.orbitFromDeg, elevationDeg: tripod.elevationDeg };
  return (tripod.moveType === "paneo" ? panPath : orbitPath)(tripod.target, from, tripod.orbitToDeg);
}

// Mueve el brazo a la posición esférica escrita en los campos Radio/Ángulo/Altura, mirando siempre al objetivo — para
// ubicar la cámara a mano en un encuadre preciso, sin grabar ningún movimiento todavía.
async function goToTripodPose() {
  if (!tripodReady()) return;
  // Va al ARRANQUE configurado del movimiento elegido (Órbita/Paneo: Distancia+Ángulo inicial; Acercamiento/
  // Alejamiento: Distancia inicial+Ángulo), sin grabar nada — para encuadrar antes de "Grabar movimiento".
  const radius = tripod.moveType === "dolly" ? tripod.dollyFromMm : tripod.radius;
  const azimuthDeg = tripod.moveType === "dolly" ? tripod.azimuthDeg : tripod.orbitFromDeg;
  const pos = sphericalPos(tripod.target, radius, azimuthDeg, tripod.elevationDeg);
  const dir = lookDir(tripod.target, pos);
  return await runCameraTargets([{ pos, dir }], "Ir a posición", { useDuration: false });
}

async function playTripodMove() {
  if (!tripodReady()) return;
  const targets = tripodMovePath();
  const what = tripod.moveType === "dolly" ? `de ${tripod.dollyFromMm} a ${tripod.dollyToMm} mm del objetivo`
    : tripod.moveType === "paneo" ? `paneo de ${tripod.orbitFromDeg}° a ${tripod.orbitToDeg}°`
    : `órbita de ${tripod.orbitFromDeg}° a ${tripod.orbitToDeg}°`;
  log(`🎥 Grabando ${what}: ${targets.length} posiciones...`);
  const ok = await runCameraTargets(targets, "Trípode");
  if (ok) updateTripodFields();
}

// "Usar posición actual": rellena el campo de ARRANQUE del movimiento elegido (u opcionalmente Radio/Ángulo/Altura)
// con donde esté la cámara AHORA — para no tener que calcularlo a mano, sin que sea obligatorio (los campos son
// numeros comunes, se pueden escribir directo).
function tripodUseCurrent() {
  if (!tripodReady()) return;
  const cur = currentSpherical();
  if (tripod.moveType === "dolly") tripod.dollyFromMm = Math.round(cur.radius);
  else tripod.orbitFromDeg = Math.round(cur.azimuthDeg * 10) / 10;
  tripod.radius = Math.round(cur.radius);
  tripod.azimuthDeg = Math.round(cur.azimuthDeg * 10) / 10;
  tripod.elevationDeg = Math.round(cur.elevationDeg * 10) / 10;
  persistTripod();
  updateTripodFields();
}

function updateTripodFields() {
  const set = (id, v) => { const el = document.getElementById(id); if (el) el.value = String(Math.round(v * 10) / 10); };
  set("tripodRadius", tripod.radius);
  set("tripodAzimuth", tripod.azimuthDeg);
  set("tripodElevation", tripod.elevationDeg);
  set("tripodOrbitFrom", tripod.orbitFromDeg);
  set("tripodOrbitTo", tripod.orbitToDeg);
  set("tripodDollyFrom", tripod.dollyFromMm);
  set("tripodDollyTo", tripod.dollyToMm);
  set("tripodCamLen", tripod.camLen);
  set("tripodAimDistance", tripod.aimDistance);
  set("tripodDuration", tripod.durationSec);
  const info = document.getElementById("tripodTargetInfo");
  if (info) info.textContent = tripod.target ? `Objetivo en (${tripod.target.x}, ${tripod.target.y}, ${tripod.target.z}) mm` : "Objetivo sin fijar";
  setTripodJogBtn();
  updateTripodMarker();
  document.querySelectorAll("#tripodMoveToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.move === tripod.moveType));
  document.querySelectorAll("#tripodOrientToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.orient === tripod.videoOrientation));
  document.querySelectorAll("#tripodDollyDirToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.dir === tripod.dollyDirection));
  const showOrbit = tripod.moveType !== "dolly";
  const show = (id, on) => { const el = document.getElementById(id); if (el) el.hidden = !on; };
  show("tripodOrbitWrap", showOrbit);
  show("tripodDollyWrap", !showOrbit);
  // Distancia (radio) es el de la Órbita/Paneo (radio fijo del arco/cuerda); Ángulo es el fijo del Acercamiento/
  // Alejamiento — cada Movimiento usa uno de los dos, nunca los dos a la vez, asi que se ocultan segun corresponda.
  show("tripodRadiusWrap", showOrbit);
  show("tripodAzimuthWrap", !showOrbit);
}

function setupTripod() {
  document.getElementById("tripodGoBtn").addEventListener("click", goToTripodPose);
  document.getElementById("tripodPlayBtn").addEventListener("click", playTripodMove);
  document.getElementById("tripodStopBtn").addEventListener("click", () => {
    sequenceStop = true;
    log("Deteniendo el movimiento de cámara (frena suave)");
  });
  const numField = (id, key, min, max) => {
    document.getElementById(id).addEventListener("change", (e) => {
      const v = parseFloat(e.target.value);
      if (Number.isFinite(v)) {
        tripod[key] = Math.min(max, Math.max(min, v));
        persistTripod();
        if (key === "camLen") { toolSpecCache = null; applyTool(); }
        if (key === "dollyFromMm" || key === "dollyToMm") {
          // Si el usuario escribe los numeros a mano, el boton Acercarse/Alejarse tiene que seguir reflejando lo que
          // esos numeros dicen de verdad (Distancia 1 > 2 = se acerca), no quedar pegado en lo ultimo que se toco.
          tripod.dollyDirection = tripod.dollyFromMm > tripod.dollyToMm ? "acercar" : "alejar";
          updateTripodFields();
        } else {
          updateTripodPreview();
        }
      } else e.target.value = String(tripod[key]);
    });
  };
  numField("tripodRadius", "radius", 50, 2000);
  numField("tripodAzimuth", "azimuthDeg", -360, 360);
  numField("tripodElevation", "elevationDeg", -80, 80);
  numField("tripodOrbitFrom", "orbitFromDeg", -720, 720);
  numField("tripodOrbitTo", "orbitToDeg", -720, 720);
  numField("tripodDollyFrom", "dollyFromMm", 50, 2000);
  numField("tripodDollyTo", "dollyToMm", 50, 2000);
  numField("tripodCamLen", "camLen", 0, 300);
  numField("tripodAimDistance", "aimDistance", 50, 3000);
  numField("tripodDuration", "durationSec", 0, 7200);
  document.getElementById("tripodUseCurrentBtn").addEventListener("click", tripodUseCurrent);
  document.getElementById("tripodJogBtn")?.addEventListener("click", () => {
    if (!tripod.target) return log("Primero fijá el objetivo", true);
    tripodTargetJogOn = !tripodTargetJogOn;
    setTripodJogBtn();
    log(tripodTargetJogOn
      ? "🎮 Mando: mueve el OBJETIVO (stick izq. = X/Y, gatillos = Z). Volvé a tocar el botón para que el mando vuelva a mover el brazo"
      : "🎮 Mando: vuelve a mover el brazo, como siempre");
  });
  document.querySelectorAll("#tripodNudge button[data-axis]").forEach((b) => {
    b.addEventListener("click", () => {
      if (!tripod.target) return log("Primero fijá el objetivo", true);
      const step = parseFloat(document.getElementById("tripodNudgeStep").value) || 20;
      const axis = b.dataset.axis;
      tripod.target[axis] = Math.round((tripod.target[axis] + Number(b.dataset.dir) * step) * 10) / 10;
      persistTripod();
      updateTripodFields();
      log(`🎯 Objetivo movido en ${axis.toUpperCase()}: ahora en (${tripod.target.x}, ${tripod.target.y}, ${tripod.target.z}) mm`);
    });
  });
  document.querySelectorAll("#tripodMoveToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => {
      tripod.moveType = b.dataset.move;
      persistTripod();
      updateTripodFields();
    });
  });
  document.querySelectorAll("#tripodOrientToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => {
      tripod.videoOrientation = b.dataset.orient;
      persistTripod();
      updateTripodFields();
    });
  });
  document.querySelectorAll("#tripodDollyDirToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => {
      tripod.dollyDirection = b.dataset.dir;
      // Reordena Distancia 1/2 para que coincidan con la direccion elegida, sin que el usuario tenga que pensar
      // cual numero tiene que ser mas grande: "Acercarse" = termina MAS CERCA (1 > 2), "Alejarse" = termina MAS
      // LEJOS (1 < 2). Si ya estaban en el orden correcto no hace nada.
      const wantCloser = tripod.dollyDirection === "acercar";
      const isCloser = tripod.dollyFromMm > tripod.dollyToMm;
      if (wantCloser !== isCloser) [tripod.dollyFromMm, tripod.dollyToMm] = [tripod.dollyToMm, tripod.dollyFromMm];
      persistTripod();
      updateTripodFields();
      updateTripodPreview();
    });
  });
  updateTripodFields();
}

// Vista previa numerica (franjas/cobertura) para rodillo y aerografo, se actualiza al tocar cualquier campo de Pintura.
function refreshPaintInfo() {
  const el = document.getElementById("pntInfo");
  if (!el) return;
  if (tool.mode === "rodillo") {
    const stripe = Math.max(15, paintCfg.rodilloWidth * (1 - paintCfg.overlap / 100));
    const n = Math.max(1, Math.ceil((drawing.w) / stripe) + 1); // aprox (el eje real depende de axis, ver rasterFill)
    el.textContent = `Con estos valores: unas ${n} pasadas para cubrir el recuadro de ${drawing.w} × ${drawing.h.toFixed(0)} mm.`;
  } else if (tool.mode === "aerografo" && paintCfg.aeroMode === "trazo") {
    const n = drawing.strokes.filter((s) => s.length >= 2).length;
    el.textContent = n
      ? `Con estos valores: escribe ${n} trazo(s) del pizarrón, a ${paintCfg.standoffMm} mm de la superficie.`
      : "Dibujá un trazo en el pizarrón de arriba para escribir con el aerógrafo.";
  } else if (tool.mode === "aerografo") {
    const n = Math.max(1, Math.ceil((drawing.w) / Math.max(5, paintCfg.boquillaWidth)) + 1);
    el.textContent = `Con estos valores: unas ${n} franjas × ${paintCfg.passes} pasada(s) para cubrir el recuadro de ${drawing.w} × ${drawing.h.toFixed(0)} mm.`;
  } else {
    el.textContent = "";
  }
}

function renderPaintFields() {
  const set = (id, v) => { const el = document.getElementById(id); if (el) el.value = String(v); };
  set("pntBrochaWidth", paintCfg.brochaWidth);
  set("pntBrochaLen", paintCfg.brochaLen);
  set("pntBrochaColor", paintCfg.brochaColor);
  set("pntRodilloWidth", paintCfg.rodilloWidth);
  set("pntRodilloRadius", paintCfg.rodilloRadius);
  set("pntRodilloLen", paintCfg.rodilloLen);
  set("pntOverlap", paintCfg.overlap);
  set("pntRodilloColor", paintCfg.rodilloColor);
  set("pntBoquillaWidth", paintCfg.boquillaWidth);
  set("pntStandoff", paintCfg.standoffMm);
  set("pntPasses", paintCfg.passes);
  set("pntAerografoColor", paintCfg.aerografoColor);
  document.querySelectorAll("#pntAxisToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.axis === paintCfg.axis));
  document.querySelectorAll("#pntCornerToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.corner === paintCfg.corner));
  refreshPaintInfo();
}

function setupPaint() {
  document.querySelectorAll("#pntToolToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => {
      if (sequencePlaying) return log("No se puede cambiar de herramienta mientras se reproduce una secuencia", true);
      applyTool({ mode: b.dataset.tool }, { announce: true });
    });
  });
  // El plano/superficie es el MISMO que en Dibujo (drawing.plane/z0): estos botones llaman a las mismas funciones.
  document.querySelectorAll("#pntPlaneToggle .step-btn").forEach((b) => b.addEventListener("click", () => setDrawingPlane(b.dataset.plane)));
  document.getElementById("pntSetZBtn").addEventListener("click", setDrawingOrigin);
  document.getElementById("pntGoOriginBtn").addEventListener("click", goToDrawingOrigin);
  document.getElementById("pntFrameBtn").addEventListener("click", frameDrawingArea);
  document.getElementById("pntLevelAddBtn").addEventListener("click", addLevelPoint);
  document.getElementById("pntLevelClearBtn").addEventListener("click", clearLevelPoints);
  document.getElementById("pntPlayBtn").addEventListener("click", playPaint);
  document.getElementById("pntStopBtn").addEventListener("click", () => {
    sequenceStop = true;
    log("Deteniendo la pintura (frena suave)");
  });
  // Centro/ancho/levantar del recuadro: mismos campos que en Dibujo (drawing.cx/cy/w/lift), duplicados acá para no
  // tener que cambiar de pestaña. Misma logica (applyDrawingField) que el patron "field" de setupDrawing.
  const pntField = (id, key, min, max) => {
    document.getElementById(id).addEventListener("change", (e) => {
      const v = parseFloat(e.target.value);
      if (Number.isFinite(v)) applyDrawingField(key, Math.min(max, Math.max(min, v)));
      persistDrawing();
      updateDrawingFields();
      updateTextPreview();
    });
  };
  pntField("pntCx", "cx", -2000, 2000);
  pntField("pntCy", "cy", -2000, 2000);
  pntField("pntWidth", "w", 20, 800);
  pntField("pntHeight", "h", 20, 800);
  pntField("pntLift", "lift", 3, 80);

  const numField = (id, min, max, apply) => {
    document.getElementById(id).addEventListener("change", (e) => {
      const v = parseFloat(e.target.value);
      if (Number.isFinite(v)) apply(Math.min(max, Math.max(min, v)));
      persistPaintCfg();
      renderPaintFields();
    });
  };
  numField("pntBrochaWidth", 5, 120, (v) => { paintCfg.brochaWidth = v; toolSpecCache = null; applyTool(); });
  numField("pntBrochaLen", 20, 300, (v) => { paintCfg.brochaLen = v; toolSpecCache = null; applyTool(); });
  document.getElementById("pntBrochaColor").addEventListener("input", (e) => { paintCfg.brochaColor = e.target.value; persistPaintCfg(); updateArmVisual(); });

  numField("pntRodilloWidth", 20, 600, (v) => { paintCfg.rodilloWidth = v; updateArmVisual(); }); // el 3D (el largo del rodillo) usa este valor, aunque no cambie la colision
  numField("pntRodilloRadius", 5, 80, (v) => { paintCfg.rodilloRadius = v; toolSpecCache = null; applyTool(); });
  numField("pntRodilloLen", 20, 400, (v) => { paintCfg.rodilloLen = v; toolSpecCache = null; applyTool(); });
  numField("pntOverlap", 0, 80, (v) => { paintCfg.overlap = v; });
  document.getElementById("pntRodilloColor").addEventListener("input", (e) => { paintCfg.rodilloColor = e.target.value; persistPaintCfg(); updateArmVisual(); });

  numField("pntBoquillaWidth", 5, 300, (v) => { paintCfg.boquillaWidth = v; updateArmVisual(); }); // el 3D (el ancho del cono) usa este valor, aunque no cambie la colision
  numField("pntStandoff", 10, 400, (v) => { paintCfg.standoffMm = v; toolSpecCache = null; applyTool(); });
  numField("pntPasses", 1, 10, (v) => { paintCfg.passes = Math.round(v); });
  document.getElementById("pntAerografoColor").addEventListener("input", (e) => { paintCfg.aerografoColor = e.target.value; persistPaintCfg(); updateArmVisual(); });

  document.querySelectorAll("#pntAxisToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => { paintCfg.axis = b.dataset.axis; persistPaintCfg(); renderPaintFields(); });
  });
  document.querySelectorAll("#pntCornerToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => { paintCfg.corner = b.dataset.corner; persistPaintCfg(); renderPaintFields(); });
  });

  renderPaintFields();
}

function drawingCfg() {
  return { cx: drawing.cx, cy: drawing.cy, w: drawing.w, h: drawing.h, z0: drawing.z0, lift: drawing.lift, rot: (drawing.rot * Math.PI) / 180 };
}

// ---- Texto: se escribe, se elige letra/tamaño y se ubica en el area; "Agregar" lo convierte en trazos del pizarron ----
const TEXT_MARGIN_MM = 10;
const TEXT_KEY = "cobot_drawing_text_v1";
const textState = { text: "", family: "palitos", font: "normal", size: 40, ax: 1, ay: 1, dx: 0, dy: 0, preview: null };

function loadTextSettings() {
  try {
    const t = JSON.parse(localStorage.getItem(TEXT_KEY) || "null");
    if (!t) return;
    if (typeof t.font === "string") textState.font = t.font;
    if (typeof t.family === "string") textState.family = t.family;
    if (Number.isFinite(t.size)) textState.size = t.size;
    if ([0, 1, 2].includes(t.ax)) textState.ax = t.ax;
    if ([0, 1, 2].includes(t.ay)) textState.ay = t.ay;
  } catch {}
}

function persistTextSettings() {
  try { localStorage.setItem(TEXT_KEY, JSON.stringify({ family: textState.family, font: textState.font, size: textState.size, ax: textState.ax, ay: textState.ay })); } catch {}
}

// Trazos del texto ya ubicados en el pizarron (coordenadas 0..1) y si caben en el area.
function computeTextPlacement() {
  const lay = layoutText(textState.text, { size: textState.size, style: textState.font, family: textState.family });
  if (!lay) return null;
  const W = drawing.w, H = drawing.h;
  const pos = (a, avail, len, margin) => (a === 0 ? margin : a === 1 ? (avail - len) / 2 : avail - margin - len);
  const left = pos(textState.ax, W, lay.width, TEXT_MARGIN_MM) + textState.dx;
  const top = pos(textState.ay, H, lay.height, TEXT_MARGIN_MM) + textState.dy;
  const fits = left >= -0.01 && top >= -0.01 && left + lay.width <= W + 0.01 && top + lay.height <= H + 0.01;
  const strokes = lay.strokes.map((s) => s.map((p) => ({ x: (left + p.x) / W, y: (top + p.y) / H })));
  return { strokes, fits, width: lay.width, height: lay.height, left, top };
}

function updateTextPreview() {
  const info = document.getElementById("dibTextInfo");
  const place = computeTextPlacement();
  textState.preview = place;
  if (info) {
    info.classList.toggle("warn", !!place && !place.fits);
    info.textContent = !place
      ? "Escribí un texto para verlo en el pizarrón (línea punteada) antes de agregarlo."
      : place.fits
        ? `El texto mide ${place.width.toFixed(0)} × ${place.height.toFixed(0)} mm; el área es de ${drawing.w} × ${drawing.h.toFixed(0)} mm.`
        : `No cabe: el texto mide ${place.width.toFixed(0)} × ${place.height.toFixed(0)} mm y el área es de ${drawing.w} × ${drawing.h.toFixed(0)} mm. Bajá el tamaño, usá "Condensada" o ajustá la posición.`;
  }
  renderDrawing();
  updateDrawingArea(); // refresca la vista previa naranja del 3D con el texto que se esta por agregar
}

function addTextToBoard() {
  const place = computeTextPlacement();
  if (!place) return log("Escribí un texto primero", true);
  if (!place.fits) return log("El texto no cabe en el área: bajá el tamaño, usá otra letra o ajustá la posición", true);
  const added = place.strokes.filter((s) => s.length >= 2);
  drawing.strokes.push(...added);
  persistDrawing();
  textState.text = "";
  textState.dx = 0;
  textState.dy = 0;
  const input = document.getElementById("dibText");
  if (input) input.value = "";
  log(`🔤 Texto agregado al pizarrón (${added.length} trazos)`);
  showToast({ title: "Texto agregado", text: "Ya podés dibujarlo con el brazo", icon: "🔤" });
  updateTextPreview();
}

function setupDrawingText() {
  loadTextSettings();
  const input = document.getElementById("dibText");
  const family = document.getElementById("dibFamily");
  const font = document.getElementById("dibFont");
  const size = document.getElementById("dibTextSize");
  family.value = textState.family;
  font.value = textState.font;
  size.value = String(textState.size);
  const syncAnchor = () => document.querySelectorAll("#dibAnchor button").forEach((b) => {
    b.classList.toggle("active", Number(b.dataset.ax) === textState.ax && Number(b.dataset.ay) === textState.ay);
  });
  syncAnchor();
  input.addEventListener("input", () => { textState.text = input.value; updateTextPreview(); });
  input.addEventListener("keydown", (e) => { if (e.key === "Enter") addTextToBoard(); });
  family.addEventListener("change", () => { textState.family = family.value; persistTextSettings(); updateTextPreview(); });
  font.addEventListener("change", () => { textState.font = font.value; persistTextSettings(); updateTextPreview(); });
  const setSize = (v) => {
    if (!Number.isFinite(v)) return;
    textState.size = Math.min(250, Math.max(8, v));
    size.value = String(textState.size);
    persistTextSettings();
    updateTextPreview();
  };
  size.addEventListener("change", () => setSize(parseFloat(size.value)));
  document.querySelectorAll("#dibSizes button").forEach((b) => b.addEventListener("click", () => setSize(Number(b.dataset.size))));
  document.querySelectorAll("#dibAnchor button").forEach((b) => b.addEventListener("click", () => {
    textState.ax = Number(b.dataset.ax);
    textState.ay = Number(b.dataset.ay);
    textState.dx = 0;
    textState.dy = 0;
    syncAnchor();
    persistTextSettings();
    updateTextPreview();
  }));
  document.querySelectorAll("#dibNudge button").forEach((b) => b.addEventListener("click", () => {
    textState.dx += Number(b.dataset.dx);
    textState.dy += Number(b.dataset.dy);
    updateTextPreview();
  }));
  document.getElementById("dibTextAddBtn").addEventListener("click", addTextToBoard);
  updateTextPreview();
}

function setupDrawing() {
  initDrawTrail();
  loadDrawing();
  updateDrawingFields();
  setupDrawingText();
  renderDrawing();
  const cv = document.getElementById("dibCanvas");
  const pointOf = (e) => {
    const r = cv.getBoundingClientRect();
    return { x: clamp01((e.clientX - r.left) / r.width), y: clamp01((e.clientY - r.top) / r.height) };
  };
  cv.addEventListener("pointerdown", (e) => {
    if (sequencePlaying) return;
    cv.setPointerCapture(e.pointerId);
    e.preventDefault();
    endDrawingStroke();
    drawing.current = [pointOf(e)];
    drawing.source = "mouse";
    renderDrawing();
  });
  cv.addEventListener("pointermove", (e) => {
    if (drawing.source !== "mouse" || !drawing.current) return;
    if (e.buttons === 0) { endDrawingStroke(); renderDrawing(); return; } // se soltó fuera del pizarrón
    const evs = e.getCoalescedEvents ? e.getCoalescedEvents() : [];
    (evs.length ? evs : [e]).forEach((ev) => drawing.current.push(pointOf(ev)));
    renderDrawing();
  });
  const up = () => { if (drawing.source === "mouse") { endDrawingStroke(); renderDrawing(); } };
  cv.addEventListener("pointerup", up);
  cv.addEventListener("pointercancel", up);

  const field = (id, key, min, max) => {
    document.getElementById(id).addEventListener("change", (e) => {
      const v = parseFloat(e.target.value);
      if (Number.isFinite(v)) applyDrawingField(key, Math.min(max, Math.max(min, v)));
      persistDrawing();
      updateDrawingFields();
      updateTextPreview();
    });
  };
  document.querySelectorAll("#dibOriginAnchor button, #pntOriginAnchor button").forEach((b) => {
    b.addEventListener("click", () => {
      drawing.originAnchor = { ax: Number(b.dataset.ax), ay: Number(b.dataset.ay) };
      persistDrawing();
      updateDrawingFields(); // no mueve el recuadro: solo cambia que numero muestran los campos Centro X/Y
    });
  });
  field("dibCx", "cx", -2000, 2000);
  field("dibCy", "cy", -2000, 2000);
  field("dibWidth", "w", 20, 800);
  field("dibHeight", "h", 20, 800);
  field("dibLift", "lift", 3, 80);

  document.getElementById("dibSetZBtn").addEventListener("click", setDrawingOrigin);
  document.getElementById("dibGoOriginBtn").addEventListener("click", goToDrawingOrigin);
  document.querySelectorAll("#dibPlaneToggle .step-btn").forEach((b) => b.addEventListener("click", () => setDrawingPlane(b.dataset.plane)));
  document.getElementById("dibPlayBtn").addEventListener("click", playDrawing);
  document.getElementById("dibFrameBtn").addEventListener("click", frameDrawingArea);
  document.getElementById("dibStopBtn").addEventListener("click", () => {
    sequenceStop = true;
    log("Deteniendo el dibujo (frena suave)");
  });
  document.getElementById("dibUndoBtn").addEventListener("click", () => {
    if (importUndo && drawing.strokes.length === importUndo.endLen) {
      drawing.strokes.splice(-importUndo.count); // quita la importacion completa (si no se agrego nada despues)
      importUndo = null;
      log("Importación deshecha");
    } else {
      drawing.strokes.pop();
    }
    persistDrawing();
    renderDrawing();
    updateDrawingArea();
  });
  document.getElementById("dibClearBtn").addEventListener("click", () => {
    drawing.strokes = [];
    persistDrawing();
    resetDrawTrail();
    renderDrawing();
    updateDrawingArea();
  });

  // Importar DXF / SVG: el archivo se lee aca en el navegador (no se sube a ningun servidor) y se agrega al pizarron.
  const importFile = document.getElementById("dibImportFile");
  const importInfo = document.getElementById("dibImportInfo");
  document.getElementById("dibImportBtn").addEventListener("click", () => importFile.click());
  importFile.addEventListener("change", async () => {
    const file = importFile.files[0];
    importFile.value = ""; // permite volver a elegir el mismo archivo
    if (!file) return;
    if (file.size > 20 * 1024 * 1024) return log(`${file.name} es demasiado grande (máximo 20 MB)`, true);
    try {
      const res = importVector(await file.text(), file.name, {
        board: { w: drawing.w, h: drawing.h },
        widthMm: parseFloat(document.getElementById("dibImportWidth").value) || 0,
      });
      if (document.getElementById("dibImportReplace").checked) drawing.strokes = [];
      drawing.strokes.push(...res.strokes);
      importUndo = { endLen: drawing.strokes.length, count: res.strokes.length };
      persistDrawing();
      renderDrawing();
      updateDrawingArea();
      updateDrawingFields();
      const positions = strokesToTargets(res.strokes, localDrawingCfg()).length;
      let msg = `${res.kind} importado: ${res.strokeCount} trazos, ${res.points} puntos, ${res.sizeMm.w.toFixed(0)} × ${res.sizeMm.h.toFixed(0)} mm`;
      if (!res.fits) msg += " (más grande que el pizarrón: sale del recuadro)";
      importInfo.textContent = `${file.name}: ${msg}${res.notes.length ? ` · ${res.notes.join("; ")}` : ""}`;
      log(`📂 ${file.name}: ${msg}`);
      showToast({ title: "Archivo importado", text: `${res.strokeCount} trazos · ${res.sizeMm.w.toFixed(0)} × ${res.sizeMm.h.toFixed(0)} mm`, icon: "📂", ms: 2500 });
      if (res.notes.length) log(`ℹ️ ${res.notes.join("; ")}`);
      if (positions > DRAWING_MAX_TARGETS) log(`El dibujo importado necesita ${positions} posiciones (máximo ${DRAWING_MAX_TARGETS}): achicá el ancho o usá un archivo más simple para poder dibujarlo`, true);
    } catch (e) {
      importInfo.textContent = `No se pudo importar ${file.name}: ${e.message}`;
      log(`No se pudo importar ${file.name}: ${e.message}`, true);
    }
  });

  // Limpiar: borra solo los trazos verdes (lo que el brazo ya marco), sin tocar lo que hay en el pizarron.
  document.getElementById("dibCleanTrailBtn").addEventListener("click", () => {
    resetDrawTrail();
    updateDrawingArea();
    log("🧹 Trazos verdes borrados");
  });
  // Preview: pone o quita lo naranja del 3D (recorrido del area, trazos guardados y texto por agregar).
  const previewBtn = document.getElementById("dibPreviewBtn");
  const paintPreviewBtn = () => previewBtn.classList.toggle("active", previewOn);
  paintPreviewBtn();
  previewBtn.addEventListener("click", () => {
    previewOn = !previewOn;
    try { localStorage.setItem(PREVIEW_KEY, previewOn ? "1" : "0"); } catch {}
    paintPreviewBtn();
    updateDrawingArea();
  });

  document.getElementById("dibImportNudgeButtons").querySelectorAll("button").forEach((b) => {
    b.addEventListener("click", () => {
      const step = parseFloat(document.getElementById("dibImportNudgeStep").value) || 5;
      nudgeImport(Number(b.dataset.dx) * step, Number(b.dataset.dy) * step);
    });
  });

  document.getElementById("dibLevelAddBtn").addEventListener("click", addLevelPoint);
  document.getElementById("dibLevelClearBtn").addEventListener("click", clearLevelPoints);

  // Girar (drawing.rot) esta duplicado en Dibujo y Pintura (mismo recuadro rojo, ver updateLevelInfo/.level-info para
  // el mismo patron): setRot actualiza el estado UNA vez y updateDrawingFields sincroniza los DOS inputs (#dibRot y
  // #pntRot) a la vez, en vez de tener que tocar cada uno por separado.
  const setRot = (deg) => {
    drawing.rot = ((Math.round(deg) % 360) + 360) % 360;
    persistDrawing();
    updateDrawingFields();
    updateDrawingArea();
    updateLevelInfo();
  };
  [["dibRot", "dibRotButtons"], ["pntRot", "pntRotButtons"]].forEach(([inputId, buttonsId]) => {
    const rotInput = document.getElementById(inputId);
    rotInput.addEventListener("change", () => setRot(parseFloat(rotInput.value) || 0));
    document.querySelectorAll(`#${buttonsId} button`).forEach((b) => {
      b.addEventListener("click", () => setRot(drawing.rot + Number(b.dataset.rot)));
    });
  });
}

// ---------- Velocidad global con el trackpad ----------
// Un dedo deslizando a la derecha sube la velocidad, a la izquierda la baja (todo el ancho del
// trackpad = 100 %). Es el mismo valor del slider de la pestaña Control. En Dibujo el trackpad
// dibuja, asi que ahi no cambia la velocidad.
const SWIPE_SPEED_PER_WIDTH = 100;
let swipePrev = null;
let swipeSpeed = 0;

function setSpeedPercent(v) {
  const slider = document.getElementById("speed");
  const min = Number(slider.min) || 10, max = Number(slider.max) || 100;
  const pct = Math.round(Math.min(max, Math.max(min, v)));
  if (pct === state.speed) return;
  slider.value = String(pct);
  state.speed = pct;
  document.getElementById("speedVal").textContent = `${pct}%`;
  const globalVal = document.getElementById("globalSpeedLabel");
  if (globalVal) globalVal.textContent = `${pct}%`;
  showToast({ title: `Velocidad ${pct}%`, icon: "⚡", key: "speed", ms: 900 });
}

function speedSwipe(touch) {
  const fs = touch.fingers || [];
  if (isDrawingTab() || fs.length !== 1 || touch.click) { swipePrev = null; return; }
  const f = fs[0];
  if (swipePrev && swipePrev.id === f.id) {
    const dx = f.x - swipePrev.x;
    if (Math.abs(dx) > 0.002) {
      swipeSpeed += dx * SWIPE_SPEED_PER_WIDTH;
      setSpeedPercent(swipeSpeed);
    }
  } else {
    swipeSpeed = state.speed;
  }
  swipePrev = { id: f.id, x: f.x };
}

// ---------- G-code: trazar con lapiz (modo plotter, no imprime de verdad) ----------

function parseGcode(text) {
  const lines = text.split(/\r?\n/);
  const points = [];
  let last = { x: 0, y: 0, z: 0 };
  let absolute = true;
  for (const raw of lines) {
    const line = raw.split(";")[0].trim();
    if (!line) continue;
    const tokens = line.split(/\s+/);
    const cmd = tokens[0].toUpperCase();
    if (cmd === "G90") { absolute = true; continue; }
    if (cmd === "G91") { absolute = false; continue; }
    if (!["G0", "G00", "G1", "G01"].includes(cmd)) continue;
    const next = { ...last };
    let moved = false;
    for (const tok of tokens.slice(1)) {
      const axis = tok[0].toUpperCase();
      const value = parseFloat(tok.slice(1));
      if (Number.isNaN(value)) continue;
      if (axis === "X") { next.x = absolute ? value : last.x + value; moved = true; }
      if (axis === "Y") { next.y = absolute ? value : last.y + value; moved = true; }
      if (axis === "Z") { next.z = absolute ? value : last.z + value; moved = true; }
    }
    if (moved) { points.push(next); last = next; }
  }
  return points;
}

// Un G-code real puede traer miles de movimientos; resolver IK para cada
// uno seria lento y poco practico para una demo, asi que se reduce a un
// maximo manejable de puntos repartidos a lo largo de todo el trazo.
function subsample(points, maxPoints) {
  if (points.length <= maxPoints) return points;
  const step = points.length / maxPoints;
  const out = [];
  for (let i = 0; i < maxPoints; i++) out.push(points[Math.floor(i * step)]);
  return out;
}

function setupGcode() {
  const fileInput = document.getElementById("gcodeFile");
  const info = document.getElementById("gcodeInfo");

  fileInput.addEventListener("change", async () => {
    const file = fileInput.files[0];
    if (!file) return;
    const text = await file.text();
    let parsed = parseGcode(text);
    if (parsed.length === 0) {
      info.textContent = "No se encontraron movimientos X/Y/Z (G0/G1) en el archivo.";
      gcodePoints = [];
      return;
    }
    const original = parsed.length;
    parsed = subsample(parsed, 300);
    gcodePoints = parsed;

    const xs = parsed.map((p) => p.x), ys = parsed.map((p) => p.y), zs = parsed.map((p) => p.z);
    const rango = (arr) => `${Math.min(...arr).toFixed(0)}..${Math.max(...arr).toFixed(0)}`;
    info.innerHTML =
      `${original} movimientos leídos${original > 300 ? ` (reducidos a ${parsed.length} para que sea fluido)` : ""}.<br>` +
      `Rango del archivo: X ${rango(xs)}mm, Y ${rango(ys)}mm, Z ${rango(zs)}mm — ajusta el offset para ubicarlo dentro del alcance del brazo.`;
    log(`G-code cargado: ${original} movimientos (${parsed.length} tras reducir)`);
  });

  document.getElementById("traceStopBtn").addEventListener("click", () => {
    traceStopRequested = true;
  });

  document.getElementById("tracePlayBtn").addEventListener("click", async () => {
    if (state.estopped) return log("Bloqueado: hay un paro de emergencia activo", true);
    if (gcodePoints.length === 0) return log("Carga un archivo G-code primero", true);

    const offsetX = Number(document.getElementById("gcodeOffsetX").value) || 0;
    const offsetY = Number(document.getElementById("gcodeOffsetY").value) || 0;
    const offsetZ = Number(document.getElementById("gcodeOffsetZ").value) || 0;
    const scale = (Number(document.getElementById("gcodeScale").value) || 100) / 100;

    traceStopRequested = false;
    log(`Trazando ${gcodePoints.length} puntos (IK resuelta en vivo)...`);
    let seed = [...state.angles];
    let skipped = 0;

    for (let i = 0; i < gcodePoints.length; i++) {
      if (state.estopped) { log("Trazo interrumpido por paro de emergencia", true); return; }
      if (traceStopRequested) { log("Trazo detenido"); return; }

      const gp = gcodePoints[i];
      const target = { x: gp.x * scale + offsetX, y: gp.y * scale + offsetY, z: gp.z * scale + offsetZ };
      const result = inverseKinematics(target, seed);
      if (!result.converged) {
        skipped++;
        continue; // fuera de alcance del brazo, se salta ese punto sin frenar todo el trazo
      }
      seed = result.angles;
      await animateTo(result.angles);
    }
    log(skipped > 0 ? `Trazo completo (${skipped} puntos fuera de alcance, saltados)` : "Trazo completo");
  });
}

// ---------- Control por gamepad (USB o Bluetooth, leido en la Raspberry, no en el navegador) ----------
//
// El mando esta conectado a la Raspberry, no en el dispositivo desde el que
// se mira esta pagina (puede ser el celular, por el tunel de Cloudflare,
// etc.) — por eso NO se usa navigator.getGamepads() aca. El backend
// (gamepad_reader.py) lee el mando con evdev y transmite su estado por
// WebSocket en /ws/gamepad, con la misma forma que la Gamepad API del
// navegador (axes: numeros -1..1, buttons: {pressed, value}), asi el resto
// de esta logica de mapeo es identica a un mando local. Mapeo pedido (modo
// articulacion):
//   - Boton X/Cruz (buttons[0])         -> abre/cierra la pinza
//   - Stick izquierdo: horizontal       -> J1 (base), vertical -> J2 (hombro)
//   - Stick derecho:   vertical         -> J3 (codo), horizontal -> J5 (muñeca2)
//   - Gatillos L2/R2 (buttons[6]/[7], analogicos, diferencia RT-LT) -> J4
//   - L1/R1 (buttons[4]/[5], digitales, diferencia RB-LB)           -> J6
//   - Options (buttons[9])              -> cicla articulacion/cartesiano/pinza (Triangulo queda libre)
//   - Clic del trackpad                 -> agrega una pausa a la lista de puntos
// En modo cartesiano y "relativo a la pinza" el stick izquierdo (o el D-pad)
// mueve en X/Y y L2/R2 (diferencia RT-LT) mueve en Z; L1/R1 no hacen nada
// ahi (solo se usan en modo articulacion).
//
// No depende de la placa Octopus: si "motores reales" esta apagado, esto
// solo mueve el modelo 3D (igual que jog manual o las trayectorias).
const GAMEPAD_DEADZONE = 0.15;
const GAMEPAD_POLL_MS = 16; // ~60Hz: con applyGamepadPose() (sin rampa) no hace falta frenar mas que al refresco de pantalla
const GAMEPAD_BTN = {
  GRIPPER: 0, HOME: 1, SAVE: 2, MODE: 9, TRI: 3, LB: 4, RB: 5, LT: 6, RT: 7, // HOME = Circulo, SAVE = Cuadrado
  // El D-pad llega como 4 botones extra (no como un stick analogico) — ver
  // gamepad_reader.py. Sirve de alternativa al stick izquierdo para X/Y en
  // modo cartesiano/pinza.
  DPAD_UP: 13, DPAD_DOWN: 14, DPAD_LEFT: 15, DPAD_RIGHT: 16,
};
const CART_JOG_SPEED = 120; // mm/s a fondo de stick en modo cartesiano/pinza

// Ciclo de modos del mando: articulacion -> cartesiano (ejes del mundo) ->
// pinza (ejes de la propia pinza: "adelante" es hacia donde apunta,
// independiente de como este rotado el brazo) -> TCP fijo/orbita -> de
// nuevo articulacion.
const GAMEPAD_MODES = ["joint", "cartesian", "gripper", "orbit"];
const GAMEPAD_MODE_LABELS = {
  joint: "Articulación",
  cartesian: "Cartesiano (mundo)",
  gripper: "Relativo a la pinza",
  orbit: "TCP fijo (órbita)",
};

// Stick izq X -> J1 (base), stick izq Y -> J2 (hombro), stick der Y -> J3
// (codo), stick der X -> J5 (muñeca2). J4 y J6 van por los gatillos L2/R2
// (ver mas abajo en pollGamepad, no son un stick). Si al probar con el
// mando real algun eje se mueve al reves de lo esperado, invertir el
// "invert" de esa fila.
const JOINT_MODE_STICK_AXES = [
  { axis: 0, joint: 0, invert: false }, // stick izq X -> J1 (base)
  { axis: 1, joint: 1, invert: false }, // stick izq Y -> J2 (hombro) — invertido a pedido del usuario
  { axis: 3, joint: 2, invert: false }, // stick der Y -> J3 (codo) — invertido a pedido del usuario
  { axis: 2, joint: 4, invert: false }, // stick der X -> J5 (muñeca2) — vuelto a invertir a pedido del usuario
];

function applyDeadzone(v) {
  if (Math.abs(v) < GAMEPAD_DEADZONE) return 0;
  return Math.sign(v) * (Math.abs(v) - GAMEPAD_DEADZONE) / (1 - GAMEPAD_DEADZONE);
}

// Cada stick controla DOS joints distintos en modo articulacion (der: J3 vertical,
// J5 horizontal). El pulgar nunca empuja un stick en un eje perfecto: al subir
// el stick siempre se cuela algo de horizontal por encima de la zona muerta, y
// eso movia el otro joint a baja velocidad (J3 arrastraba a J5). Si un eje
// domina claramente (2x), el otro se ignora; en diagonal real se mueven ambos.
const STICK_AXIS_DOMINANCE = 2;
function filterStick(x, y) {
  const ax = applyDeadzone(x ?? 0);
  const ay = applyDeadzone(y ?? 0);
  if (Math.abs(ay) > STICK_AXIS_DOMINANCE * Math.abs(ax)) return [0, ay];
  if (Math.abs(ax) > STICK_AXIS_DOMINANCE * Math.abs(ay)) return [ax, 0];
  return [ax, ay];
}

// Los gatillos L2/R2 son analogicos y no vuelven a 0 exacto si hay un dedo
// apoyado: sin zona muerta, J4 (RT-LT) se movia despacio mientras se movia otro
// joint con los sticks. Se ignora el primer 15% del recorrido y se reescala.
const TRIGGER_DEADZONE = 0.15;
const triggerOn = {};
function triggerValue(gp, index) {
  const btn = gp.buttons[index];
  if (!btn) return 0;
  const v = btn.value ?? (btn.pressed ? 1 : 0);
  // histeresis: se activa al pasar 15 % y se desactiva recien por debajo de 9 %, asi un valor que vibra justo en el
  // umbral no corta y reanuda el movimiento
  const on = triggerOn[index] ? v >= TRIGGER_DEADZONE * 0.6 : v >= TRIGGER_DEADZONE;
  triggerOn[index] = on;
  return on ? Math.max(0, (v - TRIGGER_DEADZONE) / (1 - TRIGGER_DEADZONE)) : 0;
}

function setGamepadMode(mode) {
  gamepadMode = mode;
  gamepadTargetAngles = null;
  gamepadTargetPos = null;
  gamepadTargetOrientation = null;
  gamepadTargetJ6 = null;
  orbitState = null;
  if (mode === "orbit") captureOrbitState();
  // Mismo indicador en Control, Pintura y la barra global (abajo de la columna derecha, visible en cualquier pestaña).
  for (const id of ["gamepadModeLabel", "pntGamepadModeLabel", "globalModeLabel"]) {
    const label = document.getElementById(id);
    if (label) label.textContent = GAMEPAD_MODE_LABELS[mode];
  }
  log(`🎮 Control: modo ${GAMEPAD_MODE_LABELS[mode]}`);
  updateArmVisual(); // el gizmo de la herramienta "Ejes" cambia con el modo (pinza/articulacion: ejes de la pinza; mundo: ejes del mundo)
  updateOrbitInfo();
}

function cycleGamepadMode() {
  const next = GAMEPAD_MODES[(GAMEPAD_MODES.indexOf(gamepadMode) + 1) % GAMEPAD_MODES.length];
  setGamepadMode(next);
}

// Mueve el brazo DIRECTO a la pose (sin la rampa de aceleracion/frenado de
// animateTo, que tiene una duracion minima de 0.25s). El jog del gamepad ya
// integra su propia velocidad suave cuadro a cuadro (maxVel * dt en
// pollGamepad), asi que sumarle otra capa de suavizado encima solo agrega
// atraso: soltas el boton y el brazo sigue "terminando" la animacion vieja
// un rato mas, sin que se vea donde realmente se detuvo.
function applyGamepadPose(targetAngles) {
  cancelAnimation(); // corta cualquier animacion de otro origen (trayectoria, etc.) que estuviera en curso
  const from = [...state.displayAngles];
  state.angles = targetAngles;
  state.displayAngles = targetAngles.slice();
  updateAngleLabels();
  updateArmVisual();
  return realMove(from, targetAngles.slice(), Math.max(state.speed / 100, 0.08), JOG_RAMP_S);
}

// Rampa de aceleracion de los tramos del jog cartesiano/pinza con motores reales
// (el backend usa 0.8 s para movimientos normales). El jog por articulacion NO pasa
// por aca: usa la velocidad en vivo (ver "Jog en vivo" mas arriba).
const JOG_RAMP_S = 0.25;

// ---------- Herramienta: pinza / marcador ----------
function applyTool(opts = {}, { announce = false } = {}) {
  const prevMode = tool.mode;
  if (opts.mode) tool.mode = opts.mode;
  if (Number.isFinite(opts.markerMm)) tool.markerMm = Math.min(400, Math.max(0, opts.markerMm));
  if (Number.isFinite(opts.gripMm)) tool.gripMm = Math.min(300, Math.max(0, opts.gripMm));
  if (opts.side && TOOL_SIDES[opts.side]) tool.side = opts.side;
  // Recuerda el ultimo submodo usado en Dibujo y en Pintura, para que al volver a esa pestaña se retome donde quedo
  // (ver setupTabs): cambiar de pestaña NO mueve el brazo por si solo, solo cuando el usuario elige una herramienta.
  if (["marcador", "linea", "pinza", "ejes"].includes(tool.mode) && isDrawingTab()) tool.lastDibujo = tool.mode;
  if (PAINT_TOOLS.has(tool.mode)) tool.lastPintura = tool.mode;
  toolSpecCache = null;
  try { localStorage.setItem(TOOL_KEY, JSON.stringify(tool)); } catch {}
  document.querySelectorAll("#toolToggle .step-btn, #pntToolToggle .step-btn").forEach((b) => b.classList.toggle("active", b.dataset.tool === tool.mode));
  const set = (id, v) => { const el = document.getElementById(id); if (el && el.value !== String(v)) el.value = String(v); };
  set("toolMarkerMm", tool.markerMm);
  set("toolGripMm", tool.gripMm);
  set("toolSide", tool.side);
  const show = (id, on) => { const el = document.getElementById(id); if (el) el.hidden = !on; };
  show("toolLenWrap", tool.mode === "marcador" || tool.mode === "linea");
  show("toolGripWrap", tool.mode === "marcador");
  show("toolSideWrap", tool.mode === "marcador");
  show("pntBrochaFields", tool.mode === "brocha");
  show("pntRodilloFields", tool.mode === "rodillo");
  show("pntAerografoFields", tool.mode === "aerografo");
  show("pntAeroModeWrap", tool.mode === "aerografo");
  show("pntAxisWrap", paintUsesAreaFill());
  show("pntCornerWrap", paintUsesAreaFill());
  refreshAlignButton();
  refreshPaintInfo();
  const total = document.getElementById("toolTotal");
  if (total) total.textContent = `punta a ${toolDistanceMm().toFixed(0)} mm del pivote de J6`;

  // la colision incluye la herramienta: se reconstruye con la geometria nueva
  if (collisionData) {
    collisionModel = buildCollisionModel(collisionData, { tool: toolSpec() });
  }
  if (announce) {
    // La orientacion guardada al fijar Z=0 era la de la herramienta anterior (otra direccion de la punta): se descarta y se
    // vuelve a tomar del brazo la proxima vez que se fije Z=0 (o al dibujar, de la pose actual).
    if (opts.mode && opts.mode !== prevMode && drawing.orient) {
      drawing.orient = null;
      persistDrawing();
    }
    const what = tool.mode === "marcador"
      ? `marcador de costado (agarre a ${tool.gripMm} mm, sobresale ${tool.markerMm} mm hacia ${{ down: "abajo", up: "arriba", left: "un lado", right: "el otro lado" }[tool.side]} de la pinza)`
      : tool.mode === "linea" ? `marcador en línea (sobresale ${tool.markerMm} mm de los dedos)`
      : tool.mode === "ejes" ? "ejes (eje XYZ en la punta: X rojo = derecha de la pinza, Y verde = adelante, Z azul = arriba; en modo mundo se muestran los ejes del mundo en su lugar)"
      : tool.mode === "brocha" ? `brocha (${paintCfg.brochaWidth} mm de ancho, sobresale ${paintCfg.brochaLen} mm)`
      : tool.mode === "rodillo" ? `rodillo (${paintCfg.rodilloWidth} mm de ancho, sobresale ${paintCfg.rodilloLen} mm)`
      : tool.mode === "aerografo" ? `aerógrafo (a ${paintCfg.standoffMm} mm de la superficie, sin tocarla)`
      : tool.mode === "camara" ? `cámara (sobresale ${tripod.camLen} mm, mira siempre al objetivo fijado)` : "pinza";
    log(`🖊 Herramienta: ${what} → punta a ${toolDistanceMm().toFixed(0)} mm del pivote`);
    if (tool.mode === "marcador") log("El marcador debe quedar SIEMPRE perpendicular a la superficie de dibujo: la muñeca J6 lo mantiene");
    else if (PAINT_TOOLS.has(tool.mode)) log("Esta herramienta debe quedar SIEMPRE perpendicular a la superficie: la muñeca J6 la mantiene (y, en brocha/rodillo, también la orienta de canto)");
    else if (drawing.z0 !== null && !usesSurfaceDir()) log("Z=0 del dibujo sigue siendo la altura del papel; apunta la herramienta al papel y vuelve a fijar Z=0 (Triángulo) para tomar su orientación");
  }
  updateDrawingArea();
  updateArmVisual();
  updateWhiteboardPlacement();
  // El brazo NO se mueve solo por elegir una herramienta (podria chocar desde una pose cualquiera): si esta hace falta
  // perpendicular y no lo esta, usa "⊥ Perpendicular" a mano (o Dibujar/Pintar, que ya se alinean solos con proteccion
  // anticolision antes de arrancar).
}

// El pizarrón (canvas + deshacer/borrar) es UN SOLO elemento del DOM: la Brocha (Pintura) necesita poder dibujar su
// propio trazo SIN pasar por la pestaña Dibujo (los efectores finales no son "globales" de una pestaña a otra: cambiar
// de pestaña no debería obligar a cambiar de herramienta ni de flujo), así que el bloque se MUEVE de contenedor según
// haga falta, en vez de duplicar el canvas y toda su lógica de dibujo (touch/mouse, undo, importar DXF/SVG, etc).
let dibWhiteboardHomeParent = null, dibWhiteboardHomeNext = null;
function updateWhiteboardPlacement() {
  const board = document.getElementById("dibWhiteboardMovable");
  const slot = document.getElementById("pntWhiteboardSlot");
  if (!board || !slot) return;
  if (!dibWhiteboardHomeParent) { dibWhiteboardHomeParent = board.parentNode; dibWhiteboardHomeNext = board.nextSibling; }
  const activeTab = document.querySelector(".tab-btn.active")?.dataset.tab;
  const wantPintura = activeTab === "pintura" && paintUsesWhiteboard();
  if (wantPintura) {
    if (board.parentNode !== slot) slot.appendChild(board);
  } else if (board.parentNode !== dibWhiteboardHomeParent) {
    dibWhiteboardHomeParent.insertBefore(board, dibWhiteboardHomeNext);
  }
  // Dibujar/Recorrer área/Detener con MARCADOR no aplican en Pintura (ahí ya están pntPlayBtn/pntFrameBtn/pntStopBtn,
  // que ejecutan con la herramienta de pintura activa): se ocultan en vez de duplicarse, para que quede una sola fila.
  board.querySelectorAll("[data-dib-only]").forEach((b) => { b.hidden = wantPintura; });
  renderDrawing();
}

// ---------- Cámara web (webcam.py en el backend, no tiene nada que ver con el brazo/Klipper) ----------
// El <img id="webcamImg"> ya muestra el stream MJPEG solo con el src puesto (multipart/x-mixed-replace, sin JS ni
// WebSocket del lado del cliente); esto prende/apaga el aviso "Sin cámara" chequeando /api/webcam/status cada tanto,
// reconecta el <img> si la cámara vuelve a estar disponible despues de haber estado caida, y deja apagarla a mano
// (el <img> se queda sin src: no pide el stream nada mientras esta apagada, ni al backend ni por la red).
const WEBCAM_POLL_MS = 4000;
const WEBCAM_ON_KEY = "cobot_webcam_on";
let webcamWasAvailable = null;
let webcamOn = true;
try { webcamOn = localStorage.getItem(WEBCAM_ON_KEY) !== "0"; } catch {}

function applyWebcamOn() {
  const img = document.getElementById("webcamImg");
  const overlay = document.getElementById("webcamOffline");
  const btn = document.getElementById("webcamToggleBtn");
  if (btn) { btn.textContent = `📷 Cámara: ${webcamOn ? "encendida" : "apagada"}`; btn.classList.toggle("active", webcamOn); }
  if (!img || !overlay) return;
  if (webcamOn) {
    img.hidden = false;
    webcamWasAvailable = null; // fuerza a pollWebcamStatus a reconectar el <img> con la primera respuesta
    pollWebcamStatus();
  } else {
    img.removeAttribute("src"); // no pide el stream mientras esta apagada
    img.hidden = true; // sin esto, el navegador dibuja el icono de "imagen rota" (no hay src pero si alt)
    overlay.hidden = false;
    overlay.textContent = "📷 Cámara apagada";
  }
}

async function pollWebcamStatus() {
  if (!webcamOn) return;
  const overlay = document.getElementById("webcamOffline");
  const img = document.getElementById("webcamImg");
  if (!overlay || !img) return;
  overlay.textContent = "📷 Sin cámara";
  try {
    const res = await fetch("/api/webcam/status");
    const data = await res.json();
    overlay.hidden = !!data.available;
    if (data.available && webcamWasAvailable !== true) img.src = `/api/webcam/stream?_=${Date.now()}`;
    webcamWasAvailable = !!data.available;
  } catch {
    overlay.hidden = false;
    webcamWasAvailable = false;
  }
}
function setupWebcam() {
  document.getElementById("webcamImg")?.addEventListener("error", () => {
    if (!webcamOn) return; // ya se saco el src a mano: no es una falla real de la camara
    const overlay = document.getElementById("webcamOffline");
    if (overlay) overlay.hidden = false;
  });
  document.getElementById("webcamToggleBtn")?.addEventListener("click", () => {
    webcamOn = !webcamOn;
    try { localStorage.setItem(WEBCAM_ON_KEY, webcamOn ? "1" : "0"); } catch {}
    applyWebcamOn();
  });
  applyWebcamOn();
  setInterval(pollWebcamStatus, WEBCAM_POLL_MS);
}

// Botón "ℹ️ Info" de cada sección: el texto explicativo arranca oculto (para no ocupar lugar todo el tiempo) y se
// muestra/oculta con el botón, en vez de estar siempre visible como antes.
function setupInfoButtons() {
  [["dibInfoBtn", "dibInfoText"], ["pntInfoBtn", "pntInfoText"], ["tripodInfoBtn", "tripodInfoText"]].forEach(([btnId, textId]) => {
    const btn = document.getElementById(btnId), text = document.getElementById(textId);
    if (!btn || !text) return;
    btn.addEventListener("click", () => { text.hidden = !text.hidden; });
  });
}

function setupTool() {
  document.querySelectorAll("#toolToggle .step-btn").forEach((b) => {
    b.addEventListener("click", () => {
      if (sequencePlaying) return log("No se puede cambiar de herramienta mientras se reproduce una secuencia", true);
      applyTool({ mode: b.dataset.tool }, { announce: true });
    });
  });
  for (const [id, key] of [["toolMarkerMm", "markerMm"], ["toolGripMm", "gripMm"]]) {
    document.getElementById(id).addEventListener("change", (e) => {
      const v = parseFloat(e.target.value);
      if (Number.isFinite(v)) applyTool({ [key]: v }, { announce: true });
      else e.target.value = String(tool[key]);
    });
  }
  document.querySelectorAll(".align-btn").forEach((btn) => btn.addEventListener("click", alignMarker));
  document.getElementById("toolSide").addEventListener("change", (e) => applyTool({ side: e.target.value }, { announce: true }));
  applyTool();
}

function setupGamepadModeButton() {
  document.getElementById("gamepadModeBtn").addEventListener("click", cycleGamepadMode);
  document.getElementById("preciseBtn").addEventListener("click", () => setPreciseMode(!preciseMode));
  document.getElementById("pntGamepadModeBtn")?.addEventListener("click", cycleGamepadMode);
}

function orbitCameraFromGamepad(gp, now) {
  const dt = Math.min((now - lastOrbitAt) / 1000, 0.1);
  lastOrbitAt = now;
  let ox = 0, oy = 0;
  if (gamepadMode === "joint") {
    ox = (gp.buttons[GAMEPAD_BTN.DPAD_RIGHT]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.DPAD_LEFT]?.pressed ? 1 : 0);
    oy = (gp.buttons[GAMEPAD_BTN.DPAD_DOWN]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.DPAD_UP]?.pressed ? 1 : 0);
  } else {
    ox = applyDeadzone(gp.axes[2] ?? 0);
    oy = applyDeadzone(gp.axes[3] ?? 0);
  }
  if ((ox === 0 && oy === 0) || dt <= 0) return;
  setCameraFollowSuspended(true); // el mando tambien es "camara a mano": no pelear con el auto-encuadre
  // Igual que arrastrar con el mouse: derecha gira la vista hacia la derecha, arriba la sube.
  const offset = camera.position.clone().sub(controls.target);
  const sph = new THREE.Spherical().setFromVector3(offset);
  sph.theta -= ox * ORBIT_RATE * dt;
  sph.phi = Math.min(Math.PI - 0.05, Math.max(0.05, sph.phi - oy * ORBIT_RATE * dt));
  offset.setFromSpherical(sph);
  camera.position.copy(controls.target).add(offset);
  camera.lookAt(controls.target);
}

// ---------- Modo preciso del mando (Triangulo, o el boton de la pestaña Control) ----------
// Apagado: el mando funciona como siempre (mantener el stick mueve a la velocidad configurada, soltar detiene).
// Encendido: CADA PULSACION del stick, gatillo o L1/R1 mueve exactamente UN paso, sea cual sea el tiempo que se mantenga:
// el paso es el Paso elegido en la web (Ultrafino 0.1, Fino 1, Medio 10, Grueso 40; grados en articulacion, mm en
// cartesiano/pinza), a la velocidad configurada. Para otro paso hay que soltar el stick y volver a empujar; los pasos se
// acumulan (tres toques de 0.1 = 0.3). No hay movimiento continuo en este modo.
const PRECISE_MIN_GAP_MS = 120; // entre dos pasos del mismo eje (evita dobles pasos por un stick que vibra en el umbral)
let preciseMode = false;
const preciseTaps = new Map(); // clave del eje -> { dir (0 = suelto), at }
let lastPreciseToggleAt = 0;

function preciseStep() {
  return state.stepDeg;
}

function setPreciseMode(on) {
  preciseMode = on;
  preciseTaps.clear();
  const label = document.getElementById("preciseLabel");
  if (label) label.textContent = on ? `encendido (cada toque = ${preciseStep()})` : "apagado";
  document.getElementById("preciseBtn")?.classList.toggle("active", on);
  const globalLabel = document.getElementById("globalPreciseLabel");
  if (globalLabel) globalLabel.textContent = on ? `ON (${preciseStep()})` : "apagado";
  log(on ? `🎯 Modo preciso: cada toque mueve ${preciseStep()} (° o mm, segun el Paso)` : "🎯 Modo preciso apagado: el mando mueve mientras lo mantienes");
}

// Detecta la pulsacion de un eje (paso de "suelto" a "empujado", o de un sentido al contrario) y llama onTap(direccion).
// Devuelve siempre 0: en modo preciso el mando nunca mueve en continuo.
function preciseGate(key, v, now, onTap) {
  let t = preciseTaps.get(key);
  if (!t) { t = { dir: 0, at: 0 }; preciseTaps.set(key, t); }
  const dir = Math.abs(v) > 1e-6 ? Math.sign(v) : 0;
  if (dir !== 0 && dir !== t.dir && now - t.at >= PRECISE_MIN_GAP_MS) {
    t.at = now;
    t.dir = dir;
    onTap(dir);
  } else if (dir === 0) {
    t.dir = 0;
  }
  return 0;
}

function nudgeJoint(i, dir) {
  if (state.estopped || sequencePlaying) return;
  const step = preciseStep();
  const target = [...state.angles];
  target[i] = Math.round((state.angles[i] + dir * step) * 100) / 100;
  lastGamepadInputAt = performance.now();
  animateTo(target);
  log(`${JOINTS[i].label} → ${fmtAngle(target[i])}° (toque ${step}°)`);
}

// Toque en cartesiano/pinza: mueve la PUNTA `step` mm en el eje (mundo o de la pinza), con la direccion de la herramienta fija.
function nudgeCartesian(ax, ay, az, dir) {
  if (state.estopped || sequencePlaying) return;
  if (!markerReady(state.displayAngles)) return;
  const step = preciseStep();
  const fk = forwardKinematics(state.displayAngles);
  let dx = ax * dir * step, dy = ay * dir * step, dz = az * dir * step;
  if (gamepadMode === "gripper") {
    const w = gripperToWorld(fk.orientation, dx, dy, dz);
    dx = w.x; dy = w.y; dz = w.z;
  }
  const tip = toolTipFrom(fk.position, fk.orientation);
  const goal = { x: tip.x + dx, y: tip.y + dy, z: tip.z + dz };
  const toolDir = wantedToolDir(fk.orientation);
  const ikOpts = { tool: toolSpec(), freeJoints: ikJoints(), maxIter: 200 };
  let r = inverseKinematicsTool(goal, toolDir, [...state.angles], ikOpts);
  // el marcador vertical no se inclina nunca: sin la relajacion de direccion del fallback
  if (!r.converged && !isVerticalMarker()) r = inverseKinematicsTool(goal, toolDir, [...state.angles], { ...ikOpts, dirWeight: 25, tiltTolDeg: 20 });
  if (!r.converged) return log("Fuera de alcance: no se puede mover ese paso", true);
  lastGamepadInputAt = performance.now();
  animateTo(r.angles);
  log(`Punta ${dx.toFixed(1)}, ${dy.toFixed(1)}, ${dz.toFixed(1)} mm (toque ${step})`);
}

// ---------- Modo "TCP fijo" / órbita del mando ----------
// El usuario fija un punto P (la punta del efector, capturada al ACTIVAR el modo — nunca se recalcula sola mientras
// el modo sigue activo, solo al volver a activarlo). Desde ahi el mando ya no mueve la punta: gira la APROXIMACION
// con la que se llega a P, en coordenadas esfericas centradas en P (mismo "target" que ya usa Tripode, reusando
// sphericalPos/lookDir de tripodPath.js en vez de reinventar la formula):
//   theta (azimut, 0-360°) = gira la aproximacion alrededor de P en el plano horizontal.
//   phi (elevacion, -90..90°) = sube/baja la aproximacion sobre una esfera centrada en P (limite de software; el
//     limite REAL depende de la geometria del brazo, ver withinJointRange y el resumen que se le dio al usuario).
//   psi (roll) = gira la herramienta sobre su propio eje de aproximacion, sin mover P (como J6 en una herramienta en
//     linea: no cambia ni la posicion ni la direccion, ver rollAngleFor en kinematics.js).
// Cada CAMBIO de theta/phi/psi resuelve una POSE COMPLETA nueva desde (P, theta, phi, psi) con warm-start en la
// ULTIMA solucion valida (nunca desde una pose neutra) — el error de un paso no se arrastra al siguiente porque el
// estado (P, theta, phi, psi) es exacto, nunca una integracion tipo jacobiano sobre la pose anterior. Con "Modo
// preciso" (boton de siempre, tambien vale aca) prendido, el mando se mueve a TOQUES (un toque = un Paso elegido);
// apagado, mantener el stick mueve continuo (igual sensacion que cartesiano/pinza) pero CADA CUADRO sigue resolviendo
// esa pose completa de cero con el mismo warm-start — lo unico que se integra en el tiempo es theta/phi/psi (numeros
// puros, sin error posible), nunca la pose del brazo en si.
let orbitState = null; // { P:{x,y,z}, theta, phi, psi, seed:[...] } o null si el modo nunca se activo
const ORBIT_ROLL_REF = { x: 0, y: 0, z: 1 }; // referencia fija arbitraria (mismo truco que TRIPOD_UP): da lo mismo
// cual sea mientras sea constante, porque psi se suma ENCIMA de ese "roll base" y es relativo, no un angulo absoluto
const ORBIT_ATTEMPTS = [{ maxIter: 600 }, { maxIter: 1500, maxStepDeg: 2 }, { maxIter: 3000, maxStepDeg: 0.8 }];
const ORBIT_AXIS_LABEL = { theta: "ángulo (θ)", phi: "altura (φ)", psi: "giro (ψ)" };
const ORBIT_ANGLE_RATE = 60; // °/s a fondo de stick/gatillo, en modo continuo (preciso apagado) — mismo orden de magnitud que J6 en cartesiano

// Limites de junta REALES del URDF (J2/J3/J4 — J1/J5/J6 giran continuo, ver JOINT_RANGE_DEG en kinematics.js). Es el
// UNICO lugar de este modo nuevo que los mira: no se duplican numeros, y el resto de la app sigue sin imponerlos
// (ver el comentario grande al principio de este archivo) — los demas modos no se tocan.
function withinJointRange(angles) {
  return JOINT_RANGE_DEG.every((range, i) => !range || (angles[i] >= range[0] && angles[i] <= range[1]));
}

// ---------- Control "tipo trackball" (relativo a la CAMARA del visor, no a ejes fijos del mundo) ----------
// El pedido: "es como si fuera una esfera, controlar derecha/izquierda arriba/abajo y la combinacion te mueve por el
// punto" — eso es exactamente arrastrar un trackball, y para que se sienta asi de verdad, "derecha" en el stick tiene
// que mover el punto hacia la derecha TAL COMO SE VE en el visor 3D ahora mismo, no hacia +theta del mundo (que podia
// verse como "para atras" o al reves segun para donde hubieras orbitado la camara con el stick derecho o el mouse).
//
// vecToThree() (mas arriba) convierte mundo del brazo -> escena Three.js: (x,y,z) -> (x,z,-y). threeDirToWorld() es
// su inversa, para poder usar la camara (que vive en la escena) en calculos del mundo del brazo (mm).
function threeDirToWorld(v) {
  return { x: v.x, y: -v.z, z: v.y };
}
function normalize3(v) {
  const n = Math.hypot(v.x, v.y, v.z) || 1;
  return { x: v.x / n, y: v.y / n, z: v.z / n };
}
// "Derecha" y "arriba" de la camara del visor, ahora mismo, en ejes del mundo del brazo.
function cameraScreenAxes() {
  return {
    right: threeDirToWorld(new THREE.Vector3(1, 0, 0).applyQuaternion(camera.quaternion)),
    up: threeDirToWorld(new THREE.Vector3(0, 1, 0).applyQuaternion(camera.quaternion)),
  };
}
// Las dos direcciones (unitarias) en las que se puede caminar sobre la esfera centrada en P desde (theta,phi):
// eTheta = a lo largo del paralelo (rodear P), ePhi = a lo largo del meridiano (subir/bajar) — derivadas parciales
// de sphericalPos.
function orbitTangents(theta, phi) {
  const t = (theta * Math.PI) / 180, p = (phi * Math.PI) / 180;
  return {
    eTheta: normalize3({ x: -Math.sin(t), y: Math.cos(t), z: 0 }),
    ePhi: normalize3({ x: -Math.sin(p) * Math.cos(t), y: -Math.sin(p) * Math.sin(t), z: Math.cos(p) }),
  };
}
// Convierte "empuje el stick hacia la derecha/arriba de la PANTALLA" en (dTheta, dPhi): arma el vector que ESO
// significa en el mundo (combinando derecha/arriba de la camara) y lo proyecta sobre las dos tangentes de la esfera
// en el punto actual — el resultado es cuanto de "rodear" y cuanto de "subir/bajar" hace falta para que el punto se
// mueva en esa direccion tal como se ve en pantalla.
function orbitScreenDelta(theta, phi, inputRight, inputUp) {
  const { right, up } = cameraScreenAxes();
  const drag = { x: right.x * inputRight + up.x * inputUp, y: right.y * inputRight + up.y * inputUp, z: right.z * inputRight + up.z * inputUp };
  const { eTheta, ePhi } = orbitTangents(theta, phi);
  const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
  return { dTheta: dot(drag, eTheta), dPhi: dot(drag, ePhi) };
}

// Punto de partida (P) + angulo de aproximacion actual, al activar el modo: P es la punta AHORA, y theta/phi se
// despejan de la direccion ACTUAL de la herramienta (al reves de sphericalPos/lookDir) para que activar el modo no
// pegue un salto — psi arranca en 0 (el "roll base" para ese theta/phi ya deberia quedar muy cerca del roll actual).
function captureOrbitState() {
  const fk = forwardKinematics(state.displayAngles);
  const P = toolTipFrom(fk.position, fk.orientation);
  const dir = toolDirFrom(fk.orientation);
  const out = { x: -dir.x, y: -dir.y, z: Math.max(-1, Math.min(1, -dir.z)) }; // outward = -dir (ver sphericalPos/lookDir)
  const phi = (Math.asin(out.z) * 180) / Math.PI;
  const theta = (Math.atan2(out.y, out.x) * 180) / Math.PI;
  orbitState = { P, theta: (theta + 360) % 360, phi, psi: 0, seed: [...state.displayAngles] };
}

// Resuelve la pose completa (J1-J6) para (P, theta, phi, psi), con warm-start en `seed`. Reusa inverseKinematicsToolRoll
// (el mismo solver que ya usa Tripode/Pintura: J1-J5 numerico + J6 analitico) y le suma psi encima del roll base.
function solveOrbitPose(P, theta, phi, psi, seed) {
  const dir = lookDir(P, sphericalPos(P, 1, theta, phi));
  for (const extra of ORBIT_ATTEMPTS) {
    const r = inverseKinematicsToolRoll(P, dir, ORBIT_ROLL_REF, seed, { tool: toolSpec(), ...extra });
    if (r.converged) return { converged: true, angles: r.angles.map((a, j) => (j === 5 ? a + psi : a)) };
  }
  return { converged: false };
}

// Intenta ir a (next.theta, next.phi, next.psi): resuelve, y si converge Y cumple JOINT_RANGE_DEG, aplica con
// `applyFn` (animateTo para un toque con rampa corta, applyGamepadPose para el jog continuo cuadro a cuadro, igual
// que ya hacen joint/cartesiano/pinza) y deja el resultado como warm-start del proximo paso. Si no, no toca nada
// (ni orbitState ni el brazo) — el incremento se descarta entero, nunca se acumula a medias.
function tryOrbitMove(next, applyFn) {
  if (state.estopped || sequencePlaying || !orbitState) return false;
  next.phi = Math.max(-90, Math.min(90, next.phi));
  next.theta = ((next.theta % 360) + 360) % 360;
  const result = solveOrbitPose(orbitState.P, next.theta, next.phi, next.psi, orbitState.seed);
  if (!result.converged || !withinJointRange(result.angles)) return false;
  orbitState.theta = next.theta;
  orbitState.phi = next.phi;
  orbitState.psi = next.psi;
  orbitState.seed = result.angles; // warm-start del proximo paso: la ULTIMA solucion valida, nunca una pose neutra
  lastGamepadInputAt = performance.now();
  applyFn(result.angles);
  updateOrbitInfo();
  return true;
}

// Un "toque" de theta/phi/psi en modo preciso (ver preciseGate mas abajo): un paso fijo (el Paso elegido), con
// aviso si no se puede (paso 5 del algoritmo pedido: se ignora entero, no se acumula).
function nudgeOrbit(axis, dir) {
  if (!orbitState) return;
  const step = preciseStep();
  const next = { theta: orbitState.theta, phi: orbitState.phi, psi: orbitState.psi };
  next[axis] += dir * step;
  if (!tryOrbitMove(next, animateTo)) {
    return log(`TCP fijo: paso de ${ORBIT_AXIS_LABEL[axis]} fuera de alcance, ignorado`, true);
  }
  log(`TCP fijo: θ=${fmtAngle(orbitState.theta)}° φ=${fmtAngle(orbitState.phi)}° ψ=${fmtAngle(orbitState.psi)}° (paso ${step}°)`);
}

// Indicador de texto (Control): P fijo + theta/phi/psi actuales, solo visible en este modo.
function updateOrbitInfo() {
  const el = document.getElementById("orbitModeInfo");
  if (!el) return;
  if (gamepadMode !== "orbit" || !orbitState) { el.hidden = true; return; }
  el.hidden = false;
  const { P, theta, phi, psi } = orbitState;
  el.textContent = `🎯 P fijo en (${P.x.toFixed(0)}, ${P.y.toFixed(0)}, ${P.z.toFixed(0)}) mm — θ=${theta.toFixed(1)}° φ=${phi.toFixed(1)}° ψ=${psi.toFixed(1)}°. Stick izq. (o D-pad) mueve el punto como se VE en el visor (derecha/arriba de la cámara, no ejes fijos), gatillos = giro (ψ): continuo con "Modo preciso" apagado, a pasos (el Paso elegido arriba) con "Modo preciso" prendido.`;
}

function pollGamepad(now) {
  const gp = wsGamepadState;
  if (!gp || !gp.connected) return;

  const prevMode = gamepadPrevButtons[GAMEPAD_BTN.MODE];
  const curMode = gp.buttons[GAMEPAD_BTN.MODE]?.pressed;
  if (curMode && !prevMode && now - lastModeToggleAt > GAMEPAD_BTN_COOLDOWN_MS) {
    lastModeToggleAt = now;
    cycleGamepadMode();
  }

  const prevGrip = gamepadPrevButtons[GAMEPAD_BTN.GRIPPER];
  const curGrip = gp.buttons[GAMEPAD_BTN.GRIPPER]?.pressed;
  if (curGrip && !prevGrip && !state.estopped && !sequencePlaying && now - lastGripperToggleAt > GAMEPAD_BTN_COOLDOWN_MS) {
    lastGripperToggleAt = now;
    setGripper(!state.gripperOpen);
  }

  const prevHome = gamepadPrevButtons[GAMEPAD_BTN.HOME];
  const curHome = gp.buttons[GAMEPAD_BTN.HOME]?.pressed;
  if (curHome && !prevHome && sequencePlaying && now - lastHomeToggleAt > GAMEPAD_BTN_COOLDOWN_MS) {
    // durante una secuencia Circulo la detiene (frena suave) en vez de ir a Home
    lastHomeToggleAt = now;
    sequenceStop = true;
    log("Secuencia detenida con Círculo del mando");
  } else if (curHome && !prevHome && !state.estopped && now - lastHomeToggleAt > GAMEPAD_BTN_COOLDOWN_MS) {
    lastHomeToggleAt = now;
    gamepadTargetAngles = null; // que el jog no "tire" de vuelta apenas se suelte el boton
    gamepadTargetPos = null;
    gamepadTargetOrientation = null;
    gamepadTargetJ6 = null;
    playTrajectory(DEFAULT_TRAJECTORIES[0]);
  }

  // Triangulo: solo en la pestaña Dibujo, fija Z=0 (y el centro del dibujo) donde esta el lapiz.
  const curTri = gp.buttons[GAMEPAD_BTN.TRI]?.pressed;
  if (curTri && !gamepadPrevButtons[GAMEPAD_BTN.TRI] && isDrawOrPaintTab() && !sequencePlaying && now - lastSetZAt > GAMEPAD_BTN_COOLDOWN_MS) {
    lastSetZAt = now;
    setDrawingOrigin();
  } else if (curTri && !gamepadPrevButtons[GAMEPAD_BTN.TRI] && !isDrawOrPaintTab() && now - lastPreciseToggleAt > GAMEPAD_BTN_COOLDOWN_MS) {
    // fuera de Dibujo (ahi Triangulo fija Z=0): activa/desactiva el modo preciso
    lastPreciseToggleAt = now;
    setPreciseMode(!preciseMode);
  }

  const prevSave = gamepadPrevButtons[GAMEPAD_BTN.SAVE];
  const curSave = gp.buttons[GAMEPAD_BTN.SAVE]?.pressed;
  if (curSave && !prevSave && now - lastSaveAt > GAMEPAD_BTN_COOLDOWN_MS) {
    lastSaveAt = now;
    saveWaypoint();
  }

  // Clic del trackpad: agrega una pausa a la lista de puntos (no mientras se reproduce).
  const curClick = !!(gp.touch && gp.touch.click);
  if (curClick && !prevTouchClick && !sequencePlaying && !isDrawingTab() && now - lastPauseAt > GAMEPAD_BTN_COOLDOWN_MS) {
    lastPauseAt = now;
    addPause();
  }
  prevTouchClick = curClick;

  gamepadPrevButtons = gp.buttons.map((b) => b.pressed);

  // Orbita de la camara (solo mira, no mueve el brazo): stick derecho en cartesiano/pinza (ahi esta libre),
  // flechas del D-pad en articulacion (ahi el D-pad esta libre).
  orbitCameraFromGamepad(gp, now);

  // Mientras se reproduce una secuencia (dibujo, trayectoria) el mando NO mueve los motores: sticks, D-pad y gatillos
  // quedan libres para orbitar la camara (arriba) sin afectar el movimiento. Para frenar: Circulo, el boton Detener o
  // el paro de emergencia.
  if (sequencePlaying) return;

  if (state.estopped) return; // sin jog mientras hay paro de emergencia
  if (now - gamepadLastPoll < GAMEPAD_POLL_MS) return;
  const dt = (now - gamepadLastPoll) / 1000;
  gamepadLastPoll = now;

  const speedFactor = Math.max(state.speed / 100, 0.08);

  // Trípode: mover el PUNTO OBJETIVO con el mando en vez del brazo (botón "🎮 Mover objetivo con el mando") — mismo
  // stick izq (X/Y) y gatillos (Z) que el jog cartesiano de siempre, pero corrigiendo tripod.target en vez de mover
  // motores. Se sale de acá antes de tocar nada del brazo.
  if (tripodTargetJogOn && isTripodTab() && tripod.target) {
    const rawX = applyDeadzone(gp.axes[0] ?? 0);
    const rawY = applyDeadzone(gp.axes[1] ?? 0);
    const rawZ = triggerValue(gp, GAMEPAD_BTN.RT) - triggerValue(gp, GAMEPAD_BTN.LT);
    if (rawX || rawY || rawZ) {
      const step = TRIPOD_JOG_SPEED_MM_S * dt * speedFactor;
      tripod.target.x = Math.round((tripod.target.x + rawX * step) * 10) / 10;
      tripod.target.y = Math.round((tripod.target.y - rawY * step) * 10) / 10; // -rawY: stick hacia arriba aleja, igual criterio que el jog cartesiano
      tripod.target.z = Math.round((tripod.target.z + rawZ * step) * 10) / 10;
      persistTripod();
      updateTripodFields();
    }
    return;
  }

  if (gamepadMode === "joint") {
    if (!gamepadTargetAngles) gamepadTargetAngles = [...state.angles];
    let moved = false;
    // Joints con motor real (motores reales activados): la web solo manda la VELOCIDAD
    // deseada por el WebSocket de jog y el backend genera el movimiento continuo; la
    // pantalla sigue la posicion que devuelve. Los joints sin motor (ej. J6) se siguen
    // integrando localmente, solo en pantalla.
    if (real.enabled && !realJointMaxVel) return; // limites del backend todavia sin leer: no mover
    const live = real.enabled && realJointMaxVel;
    const liveVel = [0, 0, 0, 0, 0, 0];
    const changedLocal = new Set();
    const applyJointMotion = (jointIdx, velSign) => {
      if (Math.abs(velSign) < 1e-6) return;
      lastGamepadInputAt = now;
      const maxVel = JOINT_LIMITS[jointIdx].maxVel;
      const realCap = live ? realJointMaxVel[jointIdx] : undefined;
      if (realCap) {
        liveVel[jointIdx] += velSign * Math.min(maxVel, realCap) * speedFactor;
        return;
      }
      const next = gamepadTargetAngles[jointIdx] + velSign * maxVel * speedFactor * dt;
      gamepadTargetAngles[jointIdx] = next; // sin limite de angulo: los joints giran libres
      changedLocal.add(jointIdx);
      moved = true;
    };

    // Cada joint recibe la suma de sus entradas (stick, gatillos, L1/R1); en modo preciso el gesto se filtra por joint
    // (toque = un paso, mantener = continuo) antes de convertirlo en movimiento.
    const jointRaw = [0, 0, 0, 0, 0, 0];
    const applyJoint = (jointIdx, velSign) => { jointRaw[jointIdx] += velSign; };
    const [lx, ly] = filterStick(gp.axes[0], gp.axes[1]);
    const [rx, ry] = filterStick(gp.axes[2], gp.axes[3]);
    const stickAxes = [lx, ly, rx, ry];
    JOINT_MODE_STICK_AXES.forEach(({ axis, joint, invert }) => {
      const raw = stickAxes[axis] ?? 0;
      applyJoint(joint, invert ? -raw : raw);
    });
    // L2/R2 (analogicos, bidireccional por diferencia) -> J4.
    applyJoint(3, triggerValue(gp, GAMEPAD_BTN.RT) - triggerValue(gp, GAMEPAD_BTN.LT));
    // L1/R1 (digitales, bidireccional por diferencia) -> J6.
    const rb1 = gp.buttons[GAMEPAD_BTN.RB]?.pressed ? 1 : 0;
    const lb1 = gp.buttons[GAMEPAD_BTN.LB]?.pressed ? 1 : 0;
    applyJoint(5, rb1 - lb1);
    for (let i = 0; i < 6; i++) {
      const v = preciseMode ? preciseGate(`j${i}`, jointRaw[i], now, (dir) => nudgeJoint(i, dir)) : jointRaw[i];
      applyJointMotion(i, v);
    }

    if (live) sendJogIntent(guardJogVelocity(liveVel));
    if (moved) {
      if (live) {
        // Solo joints sin motor real: se actualiza la pantalla SIN pedir movimiento al backend.
        for (const i of changedLocal) {
          state.angles[i] = gamepadTargetAngles[i];
          state.displayAngles[i] = gamepadTargetAngles[i];
        }
        updateAngleLabels();
        updateArmVisual();
      } else if (gamepadTargetAngles.some((v, i) => Math.abs(v - state.angles[i]) > 1e-6)) {
        applyGamepadPose([...gamepadTargetAngles]);
      }
    } else if (!live) {
      gamepadTargetAngles = [...state.angles]; // seguir si otra cosa movio el brazo mientras tanto
    } else {
      gamepadTargetAngles = [...state.angles];
    }
  } else if (gamepadMode === "orbit") {
    // Stick izq. (o D-pad, igual que cartesiano/pinza) -> theta/phi; gatillos LT/RT -> psi. El stick DERECHO queda
    // libre para orbitar la CAMARA del visor 3D (orbitCameraFromGamepad ya lo hace asi para cualquier modo que no
    // sea "joint", sin que haga falta tocar esa funcion).
    if (!orbitState) return; // no deberia pasar (setGamepadMode ya lo captura), pero por las dudas no mover nada
    const dpadX = (gp.buttons[GAMEPAD_BTN.DPAD_RIGHT]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.DPAD_LEFT]?.pressed ? 1 : 0);
    const dpadY = (gp.buttons[GAMEPAD_BTN.DPAD_DOWN]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.DPAD_UP]?.pressed ? 1 : 0);
    const rawTheta = Math.max(-1, Math.min(1, applyDeadzone(gp.axes[0] ?? 0) + dpadX));
    const rawPhi = Math.max(-1, Math.min(1, applyDeadzone(gp.axes[1] ?? 0) + dpadY));
    const rawPsi = triggerValue(gp, GAMEPAD_BTN.RT) - triggerValue(gp, GAMEPAD_BTN.LT);
    if (preciseMode) {
      // Modo preciso ON: igual que articulacion/cartesiano, cada toque mueve exactamente un Paso (ver nudgeOrbit) —
      // resuelve una pose completa desde cero por toque, sin nada de continuo.
      preciseGate("orb-theta", rawTheta, now, (dir) => nudgeOrbit("theta", dir));
      preciseGate("orb-phi", -rawPhi, now, (dir) => nudgeOrbit("phi", dir)); // -rawPhi: stick hacia ARRIBA sube phi, igual criterio que cartesiano (-rawY)
      preciseGate("orb-psi", rawPsi, now, (dir) => nudgeOrbit("psi", dir));
    } else if (rawTheta || rawPhi || rawPsi) {
      // Modo preciso OFF: mantener el stick mueve continuo, como cartesiano/pinza — pero cada CUADRO sigue resolviendo
      // una pose COMPLETA nueva desde (P, theta, phi, psi) con warm-start en la ultima solucion valida (tryOrbitMove),
      // nunca una integracion tipo jacobiano sobre la pose anterior: theta/phi/psi son el unico estado que avanza, la
      // pose siempre sale de resolver esos numeros de cero. Si un cuadro no converge o se sale de rango, se ignora
      // ese cuadro sin mas (igual que cartesiano cuando se queda sin alcance) y se sigue intentando en el siguiente.
      // "Tipo trackball": theta/phi se combinan segun DERECHA/ARRIBA de la camara del visor ahora mismo (orbitScreenDelta),
      // no ejes fijos del mundo — asi el stick mueve el punto como se VE en pantalla, se este mirando el brazo desde
      // donde se lo este mirando. psi (el giro sobre el propio eje) no depende de la camara, se deja como estaba.
      const rate = ORBIT_ANGLE_RATE * dt * speedFactor;
      const { dTheta, dPhi } = orbitScreenDelta(orbitState.theta, orbitState.phi, rawTheta, -rawPhi); // -rawPhi: stick hacia ARRIBA = "arriba" en pantalla
      tryOrbitMove({
        theta: orbitState.theta + dTheta * rate,
        phi: orbitState.phi + dPhi * rate,
        psi: orbitState.psi + rawPsi * rate,
      }, applyGamepadPose);
    }
  } else {
    // "cartesian": ejes del mundo. "gripper": mismos sticks/gatillos, pero
    // dx/dy/dz se interpretan en el sistema de ejes de la PROPIA pinza
    // (orientation.xAxis/yAxis/zAxis de forwardKinematics, ya en
    // coordenadas del mundo) — asi "adelante" en el stick siempre avanza
    // hacia donde apunta la pinza, sin importar como este rotado el brazo.
    if (!gamepadTargetPos) {
      const fk = forwardKinematics(state.displayAngles);
      gamepadTargetPos = toolTipFrom(fk.position, fk.orientation); // se mueve la PUNTA, no la muñeca
      gamepadTargetOrientation = fk.orientation; // se captura UNA vez al arrancar el gesto y se mantiene fija durante todo el jog
      gamepadTargetDir = wantedToolDir(fk.orientation);
      gamepadTargetJ6 = state.angles[5];
    }

    // D-pad como alternativa al stick para X/Y (se suman y se recortan a
    // -1..1 por si se usan los dos a la vez).
    const dpadX = (gp.buttons[GAMEPAD_BTN.DPAD_RIGHT]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.DPAD_LEFT]?.pressed ? 1 : 0);
    const dpadY = (gp.buttons[GAMEPAD_BTN.DPAD_DOWN]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.DPAD_UP]?.pressed ? 1 : 0);
    const rawX = Math.max(-1, Math.min(1, applyDeadzone(gp.axes[0] ?? 0) + dpadX));
    const rawY = Math.max(-1, Math.min(1, applyDeadzone(gp.axes[1] ?? 0) + dpadY));
    const rawZ = triggerValue(gp, GAMEPAD_BTN.RT) - triggerValue(gp, GAMEPAD_BTN.LT);
    // En Pintura, L1/R1 (los mismos que giran J6 en modo Articulación) giran J6 a mano tambien acá, para orientar el
    // rodillo/la brocha sin tener que cambiar de modo. Los gatillos (L2/R2) siguen moviendo Z, sin cambios.
    const rawJ6 = isPaintTab() ? (gp.buttons[GAMEPAD_BTN.RB]?.pressed ? 1 : 0) - (gp.buttons[GAMEPAD_BTN.LB]?.pressed ? 1 : 0) : 0;

    // Modo mundo: ejes FIJOS del mundo (los de la grilla): stick a la derecha = +X, stick hacia arriba/adelante = +Y,
    // gatillos = Z. No depende de donde este la camara ni de como se este mirando el brazo. Modo pinza: lo mismo, pero
    // luego se reinterpreta en los ejes de la propia pinza (mas abajo). En modo preciso cada eje se filtra: un toque
    // mueve un paso y mantener sigue siendo continuo.
    const vx = preciseMode ? preciseGate("cx", rawX, now, (d) => nudgeCartesian(1, 0, 0, d)) : rawX;
    const vy = preciseMode ? preciseGate("cy", -rawY, now, (d) => nudgeCartesian(0, 1, 0, d)) : -rawY;
    const vz = preciseMode ? preciseGate("cz", rawZ, now, (d) => nudgeCartesian(0, 0, 1, d)) : rawZ;
    const dxLocal = vx * CART_JOG_SPEED * dt * speedFactor;
    const dyLocal = vy * CART_JOG_SPEED * dt * speedFactor;
    const dzLocal = vz * CART_JOG_SPEED * dt * speedFactor;
    // J6 gira solo: no depende del modo mundo/pinza (girar la muñeca sobre su propio eje no cambia con eso) y, al ser
    // una herramienta en linea, no mueve la punta ni la inclina (ver rollAngleFor en kinematics.js) — no hace falta
    // "modo preciso" para esto, un giro de mas se corrige solo con el boton (L1/R1) contrario.
    const j6Delta = rawJ6 * JOINT_LIMITS[5].maxVel * dt * speedFactor;

    let dx = dxLocal, dy = dyLocal, dz = dzLocal;
    if (gamepadMode === "gripper" && (dxLocal || dyLocal || dzLocal)) {
      const w = gripperToWorld(forwardKinematics(state.displayAngles).orientation, dxLocal, dyLocal, dzLocal);
      dx = w.x; dy = w.y; dz = w.z;
    }

    if (dx || dy || dz || j6Delta) {
      if (!markerReady(state.displayAngles)) return; // marcador ⟂ sin verticalizar: no se mueve (ver alignMarker)
      lastGamepadInputAt = now;
      gamepadTargetPos.x += dx;
      gamepadTargetPos.y += dy;
      gamepadTargetPos.z += dz;
      gamepadTargetJ6 += j6Delta;
      // IK por la PUNTA con la direccion de la herramienta fija (inverseKinematicsTool, la misma del dibujo): la punta
      // avanza en linea recta y la pinza no rota sola. Antes se movia la muñeca y se corregia la orientacion "a medias":
      // la muñeca iba recta pero la pinza se inclinaba (hasta 40°) y la punta trazaba curvas de decenas de mm.
      // Si con la direccion fija no llega (borde del alcance), se relaja un poco la inclinacion en vez de frenar; el
      // objetivo de direccion no se toca, asi vuelve a la original apenas se pueda.
      const ikOpts = { tool: toolSpec(), freeJoints: ikJoints(), maxIter: 200 };
      let result = inverseKinematicsTool(gamepadTargetPos, gamepadTargetDir, state.angles, ikOpts);
      if (!result.converged && !isVerticalMarker()) {
        result = inverseKinematicsTool(gamepadTargetPos, gamepadTargetDir, state.angles, { ...ikOpts, dirWeight: 25, tiltTolDeg: 20 });
      }
      if (result.converged) result.angles[5] = gamepadTargetJ6; // J6 no participa del solve (ikJoints no lo incluye salvo marcador ⟂): se pone a mano
      if (result.converged && pathIsSafe(state.displayAngles, result.angles, "Movimiento")) {
        applyGamepadPose(result.angles);
      } else {
        // Fuera de alcance: no seguir acumulando en esa direccion.
        gamepadTargetPos.x -= dx;
        gamepadTargetPos.y -= dy;
        gamepadTargetPos.z -= dz;
        gamepadTargetJ6 -= j6Delta;
      }
    } else {
      const fk = forwardKinematics(state.displayAngles);
      gamepadTargetPos = toolTipFrom(fk.position, fk.orientation);
      gamepadTargetOrientation = fk.orientation;
      gamepadTargetDir = wantedToolDir(fk.orientation);
      gamepadTargetJ6 = state.angles[5];
    }
  }
}

// ---------- WebSocket hacia /ws/gamepad (estado del mando leido en la Raspberry) ----------

let gamepadSocket = null;
let gamepadReconnectTimer = null;

function setGamepadBadge(text, cls) {
  const badge = document.getElementById("gamepadBadge");
  if (!badge) return;
  badge.textContent = text;
  badge.className = `backend-badge ${cls}`;
}

function connectGamepadSocket() {
  clearTimeout(gamepadReconnectTimer);
  setGamepadBadge("⏳ Control: conectando con la Raspberry...", "warn");
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  gamepadSocket = new WebSocket(`${proto}//${location.host}/ws/gamepad`);

  gamepadSocket.onmessage = (event) => {
    let data;
    try {
      data = JSON.parse(event.data);
    } catch {
      return;
    }
    wsGamepadState = data;
    if (data.touch) {
      renderTouchpadTest(data.touch);
      drawingHandleTouch(data.touch);
      speedSwipe(data.touch);
    }
    if (data.connected && !wasGamepadConnected) {
      log(`🎮 Control conectado en la Raspberry: ${data.name || "mando"}`);
      gamepadPrevButtons = [];
      gamepadTargetAngles = null;
      gamepadTargetPos = null;
      gamepadTargetOrientation = null;
      gamepadTargetJ6 = null;
    } else if (!data.connected && wasGamepadConnected) {
      log("🎮 Control desconectado de la Raspberry", true);
    }
    wasGamepadConnected = data.connected;
    setGamepadBadge(
      data.connected ? `🟢 Control: ${data.name || "conectado"}` : "🟡 Control: no hay mando conectado a la Raspberry (USB o Bluetooth)",
      data.connected ? "ok" : "warn"
    );
  };

  gamepadSocket.onclose = () => {
    setGamepadBadge("🔴 Control: sin conexión con la Raspberry", "err");
    // El backend puede reiniciarse o la red puede cortarse un instante:
    // reintenta solo, sin que haya que recargar la pagina.
    gamepadReconnectTimer = setTimeout(connectGamepadSocket, 2000);
  };

  gamepadSocket.onerror = () => gamepadSocket.close();
}

// ---------- Bluetooth: buscar/emparejar/conectar desde la web ----------
// Todo pasa por /api/bluetooth/* en el backend (bluetoothctl en la Raspberry)
// y exige el mismo token que los motores reales.

async function btRequest(method, path, body) {
  const token = document.getElementById("realToken").value.trim() || real.token;
  if (!token) throw new Error("Escribi el token (el mismo de Motores reales) antes de usar Bluetooth");
  const res = await fetch(path, {
    method,
    headers: { "Content-Type": "application/json", "X-API-Key": token },
    body: body ? JSON.stringify(body) : undefined,
  });
  const data = await res.json().catch(() => ({}));
  if (!res.ok) throw new Error(data.detail || `HTTP ${res.status}`);
  return data;
}

let btDevices = [];
let btBusy = false;

function setBtStatus(text, warn) {
  const el = document.getElementById("btStatus");
  el.textContent = text;
  el.style.color = warn ? "var(--danger)" : "";
}

function renderBtDevices() {
  const list = document.getElementById("btList");
  const showUnnamed = document.getElementById("btShowUnnamed").checked;
  list.replaceChildren();
  const visible = btDevices.filter((d) => showUnnamed || d.named || d.paired || d.connected);
  if (visible.length === 0) {
    const empty = document.createElement("div");
    empty.className = "waypoint-empty";
    empty.textContent = "Sin dispositivos. Poné el mando en modo emparejamiento y toca Buscar.";
    list.appendChild(empty);
    return;
  }
  for (const d of visible) {
    const row = document.createElement("div");
    row.className = "bt-item" + (d.connected ? " connected" : "");

    const info = document.createElement("div");
    info.className = "bt-info";
    const name = document.createElement("div");
    name.className = "bt-name";
    name.textContent = d.name;
    if (d.connected || d.paired) {
      const tag = document.createElement("span");
      tag.className = "bt-tag";
      tag.textContent = d.connected ? "● conectado" : "emparejado";
      name.appendChild(tag);
    }
    const mac = document.createElement("div");
    mac.className = "bt-mac";
    mac.textContent = d.mac;
    info.append(name, mac);

    const actions = document.createElement("div");
    actions.className = "bt-actions";
    const add = (label, path, cls = "btn-add") => {
      const b = document.createElement("button");
      b.className = cls;
      b.textContent = label;
      b.addEventListener("click", () => btAction(label, path, d));
      actions.appendChild(b);
    };
    if (d.connected) {
      add("Desconectar", "/api/bluetooth/disconnect");
      add("Olvidar", "/api/bluetooth/forget");
    } else if (d.paired) {
      add("Conectar", "/api/bluetooth/connect", "btn-secondary");
      add("Olvidar", "/api/bluetooth/forget");
    } else {
      add("Emparejar", "/api/bluetooth/pair", "btn-secondary");
    }
    row.append(info, actions);
    list.appendChild(row);
  }
}

async function btRun(label, fn) {
  if (btBusy) return;
  btBusy = true;
  setBtStatus(`${label}...`);
  try {
    await fn();
  } catch (e) {
    setBtStatus(e.message, true);
    log(`Bluetooth: ${e.message}`, true);
  } finally {
    btBusy = false;
  }
}

async function btLoadList() {
  const r = await btRequest("GET", "/api/bluetooth/devices");
  btDevices = r.devices;
  renderBtDevices();
}

function btAction(label, path, device) {
  return btRun(`${label} ${device.name}`, async () => {
    const r = await btRequest("POST", path, { mac: device.mac });
    const ok = r.connected ?? r.disconnected ?? r.removed ?? r.paired;
    log(`Bluetooth: ${label} ${device.name} → ${ok ? "ok" : "no se pudo"}`, !ok);
    await btLoadList();
    setBtStatus(ok ? `${label}: ok` : `${label}: no se pudo. Si es el mando, ponelo en modo emparejamiento (PS + Share) y reintenta.`, !ok);
    if (path.endsWith("/pair") || path.endsWith("/connect")) connectGamepadSocket();
  });
}

function setupBluetoothPanel() {
  document.getElementById("btScanBtn").addEventListener("click", () =>
    btRun("Buscando dispositivos (10s)", async () => {
      const r = await btRequest("POST", "/api/bluetooth/scan?seconds=10");
      btDevices = r.devices;
      renderBtDevices();
      setBtStatus(`${btDevices.filter((d) => d.named).length} dispositivos con nombre encontrados`);
    })
  );
  document.getElementById("btRefreshBtn").addEventListener("click", () =>
    btRun("Actualizando lista", async () => {
      await btLoadList();
      setBtStatus("Lista actualizada");
    })
  );
  document.getElementById("btShowUnnamed").addEventListener("change", renderBtDevices);
  renderBtDevices();
}

// ---------- Prueba del control: trackpad en vivo y vibracion ----------
// El backend lee el trackpad del DualShock (dispositivo evdev aparte) y lo manda en
// data.touch por el mismo WebSocket del mando: {fingers: [{id, x, y}], click}, x/y en 0..1.
const TP_W = 1919, TP_H = 941;

function renderTouchpadTest(touch) {
  const pad = document.getElementById("tpPad");
  if (!pad || pad.offsetParent === null) return; // pestaña oculta: no gastar
  const fingers = touch.fingers || [];
  for (let i = 0; i < 2; i++) {
    const dot = document.getElementById(`tpDot${i}`);
    const f = fingers[i];
    dot.hidden = !f;
    if (f) {
      dot.style.left = `${f.x * 100}%`;
      dot.style.top = `${f.y * 100}%`;
    }
  }
  pad.classList.toggle("click", !!touch.click);
  document.getElementById("tpLabel").hidden = fingers.length > 0;
  document.getElementById("tpReadout").textContent = fingers.length
    ? fingers.map((f, i) => `dedo ${i + 1}: x ${Math.round(f.x * TP_W)}  y ${Math.round(f.y * TP_H)}`).join("   |   ") + (touch.click ? "   ● CLIC" : "")
    : touch.click ? "● CLIC (sin dedos)" : "Sin dedos";
}

function setupCollisionRumble() {
  const toggle = document.getElementById("collisionRumbleToggle");
  toggle.checked = collisionRumbleOn;
  toggle.addEventListener("change", () => {
    collisionRumbleOn = toggle.checked;
    try { localStorage.setItem("cobot_collision_rumble", collisionRumbleOn ? "1" : "0"); } catch {}
    log(collisionRumbleOn ? "El control vibrará en colisión" : "Vibración en colisión desactivada");
  });
  document.getElementById("collisionTestBtn").addEventListener("click", () => rumbleGamepad("alerta"));
}

function setupControllerTest() {
  document.querySelectorAll(".rumble-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      try {
        await btRequest("POST", "/api/gamepad/rumble", { preset: btn.dataset.preset });
      } catch (e) {
        log(`Vibracion: ${e.message}`, true);
        setBtStatus(`Vibración: ${e.message}`, true);
      }
    });
  });
}

function setupGamepadConnectButton() {
  document.getElementById("gamepadConnectBtn").addEventListener("click", () => {
    // El mando se conecta solo (ver connectGamepadSocket()); esto solo sirve
    // para forzar un reintento inmediato en vez de esperar los 2s del timer,
    // por si alguien quiere confirmar ya mismo que quedo conectado.
    if (gamepadSocket && gamepadSocket.readyState === WebSocket.OPEN) {
      log("🎮 El control ya esta conectado a la Raspberry.");
      return;
    }
    log("🎮 Reintentando conexion con el control...");
    connectGamepadSocket();
  });
}

connectGamepadSocket();

renderJogGrid();
renderTrajectories();
setupAddTrajectory();
setupTrajectoryManagement();
setupHome();
setupSpeed();
setupStepToggle();
setupTool();
setStepDeg(1, { fromPreset: true });
setupEstop();
setupGripperToggle();
setupTabs();
setupFreeMode();
setupDrawing();
setupPaint();
setupInfoButtons();
setupWebcam();
setupTripod();
document.getElementById("notifClearBtn")?.addEventListener("click", () => {
  const host = document.getElementById("toastHost");
  if (host) host.innerHTML = "";
});
setupJointSpeeds();
setupJogFeel();
setupSyncTools();
setupGcode();
setupReal();
setupGamepadModeButton();
setupGamepadConnectButton();
setupBluetoothPanel();
setupControllerTest();
setupCollisionRumble();
updateAngleLabels();
updateArmVisual();
connectJogSocket();
checkBackendHealth();
// Re-consulta periodica: si conectas/desconectas la placa por USB o reinicias
// Klipper, el badge se actualiza solo sin recargar la pagina.
setInterval(checkBackendHealth, 5000);
log("Panel cargado. Cinemática real activa. Verificando conexión con el brazo...");
