// Carga el modelo 3D real del brazo (piezas exportadas desde Fusion 360 vía URDF, convertidas a STL) y
// calcula, para cada pieza, su posición y animación.
//
// BRAZO NUEVO (URDF brazo_ensamble): models/robot_model.json y models/meshes/ se generan a partir del URDF con
// el script de conversion (mallas .dae de cada link -> STL en coordenadas del ENSAMBLE, en mm, en la pose cero
// del URDF = brazo recto hacia arriba; origen en el eje de J1 y la cara superior de la base). El modelo
// anterior quedo en models/legacy_v1/.
//
// Estructura de los datos: robot_model.json trae, por cada eslabón, su
// "parent" (para saber que piezas cuelgan de cual), y para los 6 joints que
// realmente giran, un punto de pivote + eje ("origin_xyz_mm"/"axis").
//
// IMPORTANTE — por qué NO se anida nada (nada de THREE.Group padre/hijo
// acumulando transformaciones, ni "visual origin"): las mallas STL que
// exportó Fusion ya traen los vértices de cada pieza colocados en las
// coordenadas del ENSAMBLE COMPLETO, en la pose con la que se exportó (se
// confirmó numéricamente: la malla de cada pieza, sin tocarla, ya encaja
// con las piezas vecinas). Y el punto de pivote de cada joint (donde hay
// que rotar) también viene dado directamente en esas mismas coordenadas
// del ensamble, no relativo a la pieza anterior. Por eso: la pose de
// referencia (angulos = HOME_ANGLES) se dibuja usando cada malla TAL CUAL,
// sin transformar nada; y para animar un joint se gira, alrededor de su
// pivote real, esa pieza y todas las que cuelgan de ella más adelante en
// la cadena — a mano en setJointAngles(), no delegado a una jerarquía.
import * as THREE from "three";
import { STLLoader } from "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/loaders/STLLoader.js";

const MODEL_JSON_URL = "models/robot_model.json?v=7"; // brazo nuevo (URDF brazo_ensamble)
const MESH_BASE_URL = "models/meshes/";
export const MESH_LIFT_MM = 56; // espesor de la base del brazo nuevo (z=-56..0 en coordenadas del brazo)

// Orden real de la cadena (de la base al gripper) = asignación J1..J6.
export const JOINT_LINK_ORDER = [
  "hombro", // J1 - giro de base (eje vertical)
  "brazo", // J2 - hombro
  "antebrazo", // J3 - codo
  "codo1", // J4 - muñeca 1
  "codo2", // J5 - muñeca 2
  "union_gripper", // J6 - muñeca 3 / giro de pinza
];

function jointDepthsFromTree(data) {
  const jointDepth = {};
  function compute(name) {
    if (name in jointDepth) return jointDepth[name];
    const entry = data[name];
    if (!entry.parent) {
      jointDepth[name] = -1;
      return -1;
    }
    const ownIndex = JOINT_LINK_ORDER.indexOf(name);
    jointDepth[name] = ownIndex >= 0 ? ownIndex : compute(entry.parent);
    return jointDepth[name];
  }
  for (const name of Object.keys(data)) compute(name);
  return jointDepth;
}

export async function loadRobotModel() {
  const resp = await fetch(MODEL_JSON_URL);
  if (!resp.ok) throw new Error(`No se pudo cargar ${MODEL_JSON_URL}: HTTP ${resp.status}`);
  const data = await resp.json();

  const jointDepth = jointDepthsFromTree(data);

  const jointPivot = {};
  for (const jointName of JOINT_LINK_ORDER) {
    const entry = data[jointName];
    if (!entry || !entry.axis) continue;
    jointPivot[jointName] = {
      pos: new THREE.Vector3(...entry.origin_xyz_mm),
      axisWorldZero: new THREE.Vector3(...entry.axis).normalize(),
    };
  }

  // Root visual: el CAD usa Z como vertical, esta escena usa Y. Una unica
  // rotacion aca (no tocar mallas individualmente) reorienta el conjunto
  // ya correctamente armado.
  const meshRoot = new THREE.Group();
  meshRoot.name = "robot-mesh-root";
  meshRoot.rotation.x = -Math.PI / 2;
  // La base (pieza fija) mide 56mm de espesor y su cara de arriba queda en
  // Y=0 tras la rotacion de arriba — la sube para que quede APOYADA sobre
  // la grilla en vez de enterrada en ella.
  meshRoot.position.y = MESH_LIFT_MM;

  // Paleta por eslabón (misma que la del video 3D de despiece / reels, pedida para que la interfaz combine con
  // el material de marketing): un color por articulación J1-J6, más la base fija agrupada con el color de J1.
  const LINK_COLORS = {
    base_link: 0x2f3237, // base y torre (J1)
    hombro: 0x2f3237, // J1 - giro de base
    brazo: 0xa8dfcc, // J2 - hombro
    antebrazo: 0x3a3d42, // J3 - codo
    codo1: 0x6b8456, // J4 - muñeca 1
    codo2: 0x9b91e3, // J5 - muñeca 2
    union_gripper: 0x5157d8, // J6 - pinza / efector
  };
  const DEFAULT_COLOR = 0x8a93a8;
  const meshes = {};
  const meshZero = {};

  await Promise.all(
    Object.keys(data).map(
      (name) =>
        new Promise((resolve, reject) => {
          const entry = data[name];
          if (!entry.mesh) return resolve();
          const fname = entry.mesh.split("/").pop();
          const loader = new STLLoader();
          loader.load(
            MESH_BASE_URL + fname,
            (geometry) => {
              geometry.computeVertexNormals();
              const color = LINK_COLORS[name] ?? DEFAULT_COLOR;
              const mesh = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color, metalness: 0.35, roughness: 0.55 }));
              // Sin offset: la malla ya viene bien colocada tal cual.
              meshZero[name] = { pos: new THREE.Vector3(0, 0, 0), quat: new THREE.Quaternion() };
              meshRoot.add(mesh);
              meshes[name] = mesh;
              resolve();
            },
            undefined,
            (err) => reject(new Error(`Error cargando ${fname}: ${err.message || err}`))
          );
        })
    )
  );

  const model = { meshRoot, meshes, meshZero, jointPivot, jointDepth };
  setJointAngles(model, JOINT_LINK_ORDER.map(() => 0));
  return model;
}

const _tmpVec = new THREE.Vector3();
const _tmpQuat = new THREE.Quaternion();

// anglesRad: 6 rotaciones (radianes) ADICIONALES sobre cada joint respecto
// a la pose "cero" con la que se exporto el CAD (no respecto a q=0 de la
// tabla DH). Recalcula y aplica la posicion final de las 13 piezas.
export function setJointAngles(model, anglesRad) {
  const { meshes, meshZero, jointPivot, jointDepth } = model;

  // snapshot[i] = transform acumulado (mundo) despues de aplicar los
  // joints 0..i, cada uno como rotacion alrededor de su propio pivote real
  // (que a su vez ya fue movido por los joints anteriores).
  const snapshots = [{ pos: new THREE.Vector3(0, 0, 0), quat: new THREE.Quaternion() }];
  for (let i = 0; i < JOINT_LINK_ORDER.length; i++) {
    const jointName = JOINT_LINK_ORDER[i];
    const prev = snapshots[i];
    const pivot = jointPivot[jointName];
    if (!pivot) {
      snapshots.push(prev);
      continue;
    }
    const pCurrent = pivot.pos.clone().applyQuaternion(prev.quat).add(prev.pos);
    const aCurrent = pivot.axisWorldZero.clone().applyQuaternion(prev.quat).normalize();
    const theta = anglesRad[i] || 0;
    const spin = new THREE.Quaternion().setFromAxisAngle(aCurrent, theta);

    const newQuat = spin.clone().multiply(prev.quat);
    const newPos = prev.pos.clone().applyQuaternion(spin).add(pCurrent).sub(pCurrent.clone().applyQuaternion(spin));
    snapshots.push({ pos: newPos, quat: newQuat });
  }

  for (const name of Object.keys(meshes)) {
    const mesh = meshes[name];
    const mz = meshZero[name];
    const snap = snapshots[jointDepth[name] + 1];
    _tmpVec.copy(mz.pos).applyQuaternion(snap.quat).add(snap.pos);
    _tmpQuat.copy(snap.quat).multiply(mz.quat);
    mesh.position.copy(_tmpVec);
    mesh.quaternion.copy(_tmpQuat);
  }

  // Posicion/orientacion real (en coordenadas del mundo, no locales a
  // meshRoot) de la punta, para que el overlay de dedos abrir/cerrar la
  // siga. OJO: no se puede usar mesh.getWorldPosition() del gripper aca —
  // esa mide donde termino el ORIGEN LOCAL (0,0,0) de esa malla, que en
  // estos STL (vertices ya en coordenadas del ensamble completo) es un
  // punto cualquiera sin relacion con la forma visible de la pieza. En
  // cambio se usa el pivote CONOCIDO del joint 6 (unión-gripper), que si
  // es un punto real sobre la pinza, y se le aplica la MISMA cadena de
  // rotaciones acumuladas.
  const tipPivot = jointPivot["union_gripper"];
  const lastSnap = snapshots[snapshots.length - 1];
  if (tipPivot) {
    const tipLocal = tipPivot.pos.clone().applyQuaternion(lastSnap.quat).add(lastSnap.pos);
    model.meshRoot.updateMatrixWorld(true);
    const tipWorldPos = model.meshRoot.localToWorld(tipLocal.clone());
    const rootQuat = new THREE.Quaternion();
    model.meshRoot.getWorldQuaternion(rootQuat);
    const tipWorldQuat = rootQuat.clone().multiply(lastSnap.quat);
    model.tipWorld = { pos: tipWorldPos, quat: tipWorldQuat };
  }
}
