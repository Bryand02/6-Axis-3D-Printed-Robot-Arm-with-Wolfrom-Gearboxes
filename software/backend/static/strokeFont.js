// Letras de un solo trazo (de "palitos") para que el brazo escriba con lapiz. Tres familias:
//   - palitos:  mayusculas tecnicas (las minusculas salen como mayusculas)
//   - imprenta: mayusculas y minusculas de molde, separadas
//   - cursiva:  minusculas LIGADAS (cada letra pegada a la siguiente, sin levantar el lapiz) y mayusculas sueltas
// Cada letra es una lista de trazos [[x, y], ...] en una cuadricula (y hacia arriba, base en y = 0): mayusculas
// de 6 de alto; minusculas de 4 (x-height), con palos hasta 6 y colas hasta -2.5. Numeros y signos son comunes a
// las tres familias. Las tildes y la ñ se dibujan encima. Logica pura (sin DOM).

// ---- Mayusculas, numeros y signos (4 de ancho) ----
const G = {
  A: [[[0, 0], [2, 6], [4, 0]], [[0.8, 2], [3.2, 2]]],
  B: [[[0, 0], [0, 6], [2.6, 6], [3.6, 5.4], [3.6, 4.3], [2.6, 3.3], [0, 3.3], [2.6, 3.3], [3.9, 2.6], [3.9, 0.8], [2.8, 0], [0, 0]]],
  C: [[[4, 5], [3, 6], [1, 6], [0, 5], [0, 1], [1, 0], [3, 0], [4, 1]]],
  D: [[[0, 0], [0, 6], [2.5, 6], [4, 4.8], [4, 1.2], [2.5, 0], [0, 0]]],
  E: [[[4, 6], [0, 6], [0, 0], [4, 0]], [[0, 3], [3, 3]]],
  F: [[[4, 6], [0, 6], [0, 0]], [[0, 3], [3, 3]]],
  G: [[[4, 5], [3, 6], [1, 6], [0, 5], [0, 1], [1, 0], [3, 0], [4, 1], [4, 3], [2.2, 3]]],
  H: [[[0, 0], [0, 6]], [[4, 0], [4, 6]], [[0, 3], [4, 3]]],
  I: [[[1, 6], [3, 6]], [[2, 6], [2, 0]], [[1, 0], [3, 0]]],
  J: [[[4, 6], [4, 1], [3, 0], [1, 0], [0, 1]]],
  K: [[[0, 0], [0, 6]], [[4, 6], [0, 2.5]], [[1.3, 3.6], [4, 0]]],
  L: [[[0, 6], [0, 0], [4, 0]]],
  M: [[[0, 0], [0, 6], [2, 2.5], [4, 6], [4, 0]]],
  N: [[[0, 0], [0, 6], [4, 0], [4, 6]]],
  O: [[[1, 0], [0, 1], [0, 5], [1, 6], [3, 6], [4, 5], [4, 1], [3, 0], [1, 0]]],
  P: [[[0, 0], [0, 6], [3, 6], [4, 5], [4, 3.8], [3, 2.8], [0, 2.8]]],
  Q: [[[1, 0], [0, 1], [0, 5], [1, 6], [3, 6], [4, 5], [4, 1], [3, 0], [1, 0]], [[2.4, 2], [4.2, -0.6]]],
  R: [[[0, 0], [0, 6], [3, 6], [4, 5], [4, 3.8], [3, 2.8], [0, 2.8]], [[2, 2.8], [4, 0]]],
  S: [[[4, 5], [3, 6], [1, 6], [0, 5], [0, 4], [1, 3], [3, 3], [4, 2], [4, 1], [3, 0], [1, 0], [0, 1]]],
  T: [[[0, 6], [4, 6]], [[2, 6], [2, 0]]],
  U: [[[0, 6], [0, 1], [1, 0], [3, 0], [4, 1], [4, 6]]],
  V: [[[0, 6], [2, 0], [4, 6]]],
  W: [[[0, 6], [1, 0], [2, 3.5], [3, 0], [4, 6]]],
  X: [[[0, 6], [4, 0]], [[4, 6], [0, 0]]],
  Y: [[[0, 6], [2, 3], [4, 6]], [[2, 3], [2, 0]]],
  Z: [[[0, 6], [4, 6], [0, 0], [4, 0]]],
  0: [[[1, 0], [0, 1], [0, 5], [1, 6], [3, 6], [4, 5], [4, 1], [3, 0], [1, 0]], [[0.7, 0.7], [3.3, 5.3]]],
  1: [[[1, 5], [2, 6], [2, 0]], [[1, 0], [3, 0]]],
  2: [[[0, 5], [1, 6], [3, 6], [4, 5], [4, 4], [0, 0], [4, 0]]],
  3: [[[0, 5], [1, 6], [3, 6], [4, 5], [4, 4], [3, 3.2], [1.5, 3.2], [3, 3.2], [4, 2.4], [4, 1], [3, 0], [1, 0], [0, 1]]],
  4: [[[3, 0], [3, 6], [0, 2], [4, 2]]],
  5: [[[4, 6], [0, 6], [0, 3.2], [3, 3.6], [4, 2.6], [4, 1], [3, 0], [1, 0], [0, 1]]],
  6: [[[4, 5], [3, 6], [1, 6], [0, 5], [0, 1], [1, 0], [3, 0], [4, 1], [4, 2.4], [3, 3.2], [0, 3.2]]],
  7: [[[0, 6], [4, 6], [1.5, 0]]],
  8: [[[1, 3.2], [0, 4.2], [0, 5], [1, 6], [3, 6], [4, 5], [4, 4.2], [3, 3.2], [1, 3.2], [0, 2.2], [0, 1], [1, 0], [3, 0], [4, 1], [4, 2.2], [3, 3.2]]],
  9: [[[0, 1], [1, 0], [3, 0], [4, 1], [4, 5], [3, 6], [1, 6], [0, 5], [0, 3.8], [1, 2.8], [4, 2.8]]],
  ".": [[[1.8, 0], [2.2, 0], [2.2, 0.4], [1.8, 0.4], [1.8, 0]]],
  ",": [[[2.2, 0.5], [1.6, -0.9]]],
  "-": [[[0.5, 3], [3.5, 3]]],
  "_": [[[0, -0.6], [4, -0.6]]],
  "!": [[[2, 6], [2, 2]], [[2, 0.5], [2, 0]]],
  "?": [[[0, 5], [1, 6], [3, 6], [4, 5], [4, 4], [2, 3], [2, 2]], [[2, 0.5], [2, 0]]],
  ":": [[[2, 4], [2, 3.5]], [[2, 1], [2, 0.5]]],
  "+": [[[2, 1.5], [2, 4.5]], [[0.5, 3], [3.5, 3]]],
  "=": [[[0.5, 2], [3.5, 2]], [[0.5, 4], [3.5, 4]]],
  "/": [[[0, 0], [4, 6]]],
  "*": [[[2, 5], [2, 1]], [[0.4, 4.2], [3.6, 1.8]], [[0.4, 1.8], [3.6, 4.2]]],
  "'": [[[2, 6], [2, 4.6]]],
};

// ---- Minusculas de imprenta (separadas). Ancho = el mayor x del glifo ----
const P = {
  a: [[[3, 3.4], [2.2, 4], [1, 4], [0.2, 3], [0.2, 1], [1, 0], [2.2, 0], [3, 0.8]], [[3, 4], [3, 0]]],
  b: [[[0, 6], [0, 0]], [[0, 3], [1, 4], [2.2, 4], [3, 3], [3, 1], [2.2, 0], [1, 0], [0, 1]]],
  c: [[[3, 3.2], [2.2, 4], [1, 4], [0.2, 3], [0.2, 1], [1, 0], [2.2, 0], [3, 0.8]]],
  d: [[[3, 6], [3, 0]], [[3, 3], [2, 4], [0.8, 4], [0, 3], [0, 1], [0.8, 0], [2, 0], [3, 1]]],
  e: [[[0.2, 2], [3, 2], [3, 3], [2.2, 4], [1, 4], [0.2, 3], [0.2, 1], [1, 0], [2.2, 0], [3, 0.8]]],
  f: [[[3, 5.4], [2.4, 6], [1.6, 6], [1, 5.4], [1, 0]], [[0, 4], [2.6, 4]]],
  g: [[[3, 4], [3, -1], [2.2, -2], [1, -2], [0.3, -1.4]], [[3, 3.2], [2.2, 4], [1, 4], [0.2, 3], [0.2, 1], [1, 0], [2.2, 0], [3, 0.8]]],
  h: [[[0, 6], [0, 0]], [[0, 2.6], [1, 4], [2.2, 4], [3, 3], [3, 0]]],
  i: [[[1, 4], [1, 0]], [[1, 5.4], [1, 5.6]]],
  j: [[[1.6, 4], [1.6, -1], [0.9, -2], [0.2, -1.8]], [[1.6, 5.4], [1.6, 5.6]]],
  k: [[[0, 6], [0, 0]], [[2.8, 4], [0, 1.8]], [[0.9, 2.6], [2.8, 0]]],
  l: [[[1, 6], [1, 0]]],
  m: [[[0, 4], [0, 0]], [[0, 3], [0.8, 4], [1.6, 4], [2.2, 3], [2.2, 0]], [[2.2, 3], [3, 4], [3.8, 4], [4.4, 3], [4.4, 0]]],
  n: [[[0, 4], [0, 0]], [[0, 2.8], [1, 4], [2.2, 4], [3, 3], [3, 0]]],
  o: [[[1, 0], [0.2, 1], [0.2, 3], [1, 4], [2.2, 4], [3, 3], [3, 1], [2.2, 0], [1, 0]]],
  p: [[[0, 4], [0, -2]], [[0, 3], [1, 4], [2.2, 4], [3, 3], [3, 1], [2.2, 0], [1, 0], [0, 1]]],
  q: [[[3, 4], [3, -2]], [[3, 3], [2, 4], [0.8, 4], [0, 3], [0, 1], [0.8, 0], [2, 0], [3, 1]]],
  r: [[[0, 4], [0, 0]], [[0, 2.6], [1, 4], [2.2, 4], [2.8, 3.6]]],
  s: [[[3, 3.2], [2.4, 4], [0.8, 4], [0.2, 3.2], [0.5, 2.4], [2.5, 1.6], [2.9, 0.8], [2.4, 0], [0.8, 0], [0.1, 0.8]]],
  t: [[[1, 5.5], [1, 0.6], [1.6, 0], [2.4, 0]], [[0, 4], [2.4, 4]]],
  u: [[[0, 4], [0, 1], [0.8, 0], [2, 0], [3, 1]], [[3, 4], [3, 0]]],
  v: [[[0, 4], [1.5, 0], [3, 4]]],
  w: [[[0, 4], [1.1, 0], [2.2, 3.2], [3.3, 0], [4.4, 4]]],
  x: [[[0, 4], [3, 0]], [[3, 4], [0, 0]]],
  y: [[[0, 4], [1.5, 0.2]], [[3, 4], [1.2, -1.4], [0.5, -2.2], [0, -2]]],
  z: [[[0, 4], [3, 4], [0, 0], [3, 0]]],
};

// ---- Minusculas cursivas ligadas: cada una es UN trazo que empieza en (0, 0) y termina en (w, 0), asi la
// siguiente letra arranca justo donde termina la anterior (letra pegada). `extras` = puntos de i/j, barras de t/f. ----
const S = {
  a: { w: 3.4, main: [[0, 0], [1.2, 2.6], [2.4, 3.9], [1.3, 4.1], [0.4, 3.2], [0.2, 1.5], [0.9, 0.2], [1.9, 0.6], [2.6, 2.2], [2.7, 4], [2.7, 0.4], [3.4, 0]] },
  b: { w: 3.4, main: [[0, 0], [0.4, 3], [0.7, 6.2], [0.2, 6], [0.3, 3], [0.5, 2], [1.2, 3.6], [2.1, 3.9], [2.9, 3], [3, 1.6], [2.3, 0.3], [1.2, 0.1], [0.5, 0.7], [1.5, 0.1], [3.4, 0]] },
  c: { w: 3.2, main: [[0, 0], [1.2, 2.6], [2.5, 3.6], [1.2, 4.1], [0.3, 3.1], [0.2, 1.4], [0.9, 0.2], [1.9, 0.2], [2.6, 0.8], [3.2, 0]] },
  d: { w: 3.5, main: [[0, 0], [1.2, 2.6], [2.4, 3.9], [1.3, 4.1], [0.4, 3.2], [0.2, 1.5], [0.9, 0.2], [1.9, 0.6], [2.6, 2.2], [2.9, 6.3], [2.8, 0.4], [3.5, 0]] },
  e: { w: 3.2, main: [[0, 0], [1, 1.6], [2.6, 2.4], [2.4, 3.7], [1.4, 4.1], [0.5, 3.3], [0.2, 1.6], [0.8, 0.3], [1.8, 0.1], [2.7, 0.8], [3.2, 0]] },
  f: { w: 2.6, main: [[0, 0], [1.2, 3], [1.8, 5.5], [2.5, 6.3], [3, 5.7], [2.4, 5], [1.8, 4], [1.4, 2], [1.4, 0.3], [2.6, 0]], extras: [[[0.6, 4], [2.6, 4]]] },
  g: { w: 3.4, main: [[0, 0], [1.2, 2.6], [2.4, 3.9], [1.3, 4.1], [0.4, 3.2], [0.2, 1.5], [0.9, 0.2], [1.9, 0.6], [2.6, 2.2], [2.7, 4], [2.7, -1.4], [2.2, -2.4], [1.2, -2.6], [0.4, -1.9], [1.2, -1.5], [3.4, 0]] },
  h: { w: 3.4, main: [[0, 0], [0.3, 3], [0.6, 6.3], [0.1, 6.1], [0.2, 3], [0.4, 2], [1, 3.6], [2, 3.9], [2.7, 3], [2.7, 0.5], [3.4, 0]] },
  i: { w: 1.6, main: [[0, 0], [0.8, 1.5], [0.8, 4], [0.8, 0.4], [1.6, 0]], extras: [[[0.8, 5.2], [0.8, 5.4]]] },
  j: { w: 1.9, main: [[0, 0], [0.9, 1.5], [0.9, 4], [0.9, -1.8], [0.4, -2.5], [0, -2.2], [0.5, -1.5], [1.9, 0]], extras: [[[0.9, 5.2], [0.9, 5.4]]] },
  k: { w: 2.9, main: [[0, 0], [0.3, 3], [0.6, 6.3], [0.1, 6.1], [0.2, 3], [0.2, 1.8], [2.3, 3.9], [0.7, 2.1], [2.9, 0]] },
  l: { w: 1.8, main: [[0, 0], [0.8, 3], [1.2, 6.2], [0.4, 6], [0.6, 3], [0.9, 0.4], [1.8, 0]] },
  m: { w: 3.9, main: [[0, 0], [0.1, 3.9], [0.1, 2.6], [0.7, 3.8], [1.4, 3.6], [1.5, 0.3], [1.5, 2.6], [2.1, 3.8], [2.9, 3.6], [3, 0.3], [3.9, 0]] },
  n: { w: 2.9, main: [[0, 0], [0.1, 3.9], [0.1, 2.5], [0.7, 3.8], [1.5, 3.7], [2.1, 3], [2.1, 0.3], [2.9, 0]] },
  o: { w: 3.4, main: [[0, 0], [0.5, 1.6], [0.3, 3], [1.2, 3.9], [2.1, 3.7], [2.6, 2.6], [2.4, 1.2], [1.6, 0.2], [0.8, 0.5], [0.5, 1.6], [0.7, 3.2], [1.5, 4], [2.6, 4.1], [3.2, 3.6], [3.4, 0]] },
  p: { w: 3.4, main: [[0, 0], [0.1, 3.9], [0.1, -2.5], [0.1, 3], [0.9, 3.9], [2, 3.9], [2.8, 3], [2.8, 1.2], [2, 0.1], [0.9, 0.3], [0.1, 1.4], [0.7, 0.1], [3.4, 0]] },
  q: { w: 3.6, main: [[0, 0], [1.2, 2.6], [2.4, 3.9], [1.3, 4.1], [0.4, 3.2], [0.2, 1.5], [0.9, 0.2], [1.9, 0.6], [2.6, 2.2], [2.7, 4], [2.7, -2.5], [3.3, -2.2], [3.6, 0]] },
  r: { w: 2.8, main: [[0, 0], [0.1, 3.9], [0.1, 2.4], [0.7, 3.7], [1.6, 3.9], [2.3, 3.5], [2.3, 0.3], [2.8, 0]] },
  s: { w: 2.8, main: [[0, 0], [1.2, 1.4], [2.3, 3], [1.4, 4], [0.5, 3.2], [1.3, 2.2], [2.4, 1.3], [1.5, 0.1], [0.5, 0.6], [2.8, 0]] },
  t: { w: 2.6, main: [[0, 0], [0.9, 1.5], [0.9, 5.3], [0.9, 0.4], [1.5, 0.1], [2.6, 0]], extras: [[[0.2, 3.8], [2, 3.8]]] },
  u: { w: 3.4, main: [[0, 0], [0.1, 3.9], [0.1, 0.9], [0.8, 0.1], [1.8, 0.2], [2.6, 1.2], [2.7, 3.9], [2.7, 0.5], [3.4, 0]] },
  v: { w: 3.4, main: [[0, 0], [0.2, 3.9], [1.4, 0.2], [2.8, 3.9], [2.8, 0.4], [3.4, 0]] },
  w: { w: 5, main: [[0, 0], [0.2, 3.9], [1.2, 0.2], [2.3, 3.4], [3.4, 0.2], [4.4, 3.9], [4.4, 0.4], [5, 0]] },
  x: { w: 2.8, main: [[0, 0], [1.4, 1.95], [0, 3.9], [1.4, 1.95], [2.8, 3.9], [1.4, 1.95], [2.8, 0]] },
  y: { w: 3.4, main: [[0, 0], [0.2, 3.9], [1.3, 0.2], [2.7, 3.9], [2.7, -1.6], [2.2, -2.5], [1.2, -2.6], [0.5, -2], [1.4, -1.6], [3.4, 0]] },
  z: { w: 2.8, main: [[0, 0], [0.3, 3.9], [2.6, 3.9], [0.2, 0.1], [2.8, 0]] },
};

const ACCENTS = {
  "́": [[[1.2, 6.8], [2.8, 7.9]]],
  "̀": [[[1.2, 7.9], [2.8, 6.8]]],
  "̃": [[[0.5, 7], [1.5, 7.9], [2.5, 7], [3.5, 7.9]]],
  "̈": [[[1.1, 7.2], [1.1, 7.6]], [[2.9, 7.2], [2.9, 7.6]]],
};

const SPACING = 1.4;        // separacion entre letras de palitos / mayusculas
const SPACING_PRINT = 1.2;  // idem en minusculas de imprenta
const SPACE_W = 3;          // ancho del espacio
const LINE_H = 11;          // alto de renglon (en unidades de la cuadricula; deja sitio a colas y tildes)
const SCRIPT_SLANT = 0.28;  // inclinacion propia de la cursiva ligada

export const FONT_FAMILIES = {
  palitos: { label: "Palitos (MAYÚSCULAS)" },
  imprenta: { label: "Imprenta (minúsculas)" },
  cursiva: { label: "Cursiva ligada" },
};

export const FONT_STYLES = {
  normal: { wf: 1, shear: 0, bold: false, label: "Normal" },
  cursiva: { wf: 1, shear: 0.25, bold: false, label: "Inclinada" },
  ancha: { wf: 1.5, shear: 0, bold: false, label: "Ancha" },
  condensada: { wf: 0.7, shear: 0, bold: false, label: "Condensada" },
  negrita: { wf: 1, shear: 0, bold: true, label: "Negrita" },
};

const maxX = (strokes) => Math.max(...strokes.flat().map((p) => p[0]));
const isLower = (ch) => ch >= "a" && ch <= "z";

/**
 * Convierte `text` en trazos en mm, con el origen en la esquina superior izquierda del texto (y hacia abajo).
 * opts: { size: alto de las mayusculas en mm, family: clave de FONT_FAMILIES, style: clave de FONT_STYLES }.
 * Devuelve { strokes: [[{x, y}, ...], ...], width, height } (mm) o null si no hay nada que dibujar.
 */
export function layoutText(text, opts = {}) {
  const size = opts.size > 0 ? opts.size : 40;
  const st = FONT_STYLES[opts.style] || FONT_STYLES.normal;
  const family = FONT_FAMILIES[opts.family] ? opts.family : "palitos";
  const src = family === "palitos" ? String(text || "").toUpperCase() : String(text || "");
  const lines = src.normalize("NFD").split(/\r?\n/);
  const shear = st.shear + (family === "cursiva" ? SCRIPT_SLANT : 0);
  const raw = []; // trazos en unidades de la cuadricula, y hacia abajo

  lines.forEach((line, li) => {
    const base = li * LINE_H;
    let penX = 0;
    let lastStart = 0;      // donde empezo la ultima letra (para las tildes)
    let lastLower = false;
    let chain = null;       // trazo ligado en curso (cursiva)
    let extras = [];        // puntos de i/j y barras de t/f, se dibujan al terminar la palabra
    const map = (stroke, x0) => stroke.map(([gx, gy]) => ({ x: x0 + gx * st.wf + gy * shear, y: base - gy }));
    const emit = (stroke) => {
      raw.push(stroke);
      if (st.bold) raw.push(stroke.map((p) => ({ x: p.x + 0.45, y: p.y })));
    };
    const flush = () => {
      if (chain && chain.length > 1) emit(chain);
      chain = null;
      extras.forEach(emit);
      extras = [];
    };

    for (const ch of line) {
      if (ACCENTS[ch]) {
        const dy = lastLower ? 2.1 : 0; // sobre minuscula la tilde va mas baja
        ACCENTS[ch].forEach((s) => emit(map(s.map(([gx, gy]) => [gx, gy - dy]), lastStart)));
        continue;
      }
      if (ch === " ") { flush(); penX += SPACE_W; lastLower = false; continue; }

      if (family === "cursiva" && S[ch]) {
        const g = S[ch];
        const pts = map(g.main, penX);
        chain = chain ? chain.concat(pts) : pts; // el final de la letra anterior es el inicio de esta: queda pegada
        (g.extras || []).forEach((s) => extras.push(map(s, penX)));
        lastStart = penX;
        lastLower = true;
        penX += g.w * st.wf;
        continue;
      }
      flush();
      if (family === "imprenta" && P[ch]) {
        P[ch].forEach((s) => emit(map(s, penX)));
        lastStart = penX;
        lastLower = true;
        penX += maxX(P[ch]) * st.wf + SPACING_PRINT;
        continue;
      }
      const glyph = G[ch] || G[ch.toUpperCase()];
      lastLower = false;
      if (!glyph) { penX += 4 * st.wf + SPACING; continue; } // caracter que no se sabe dibujar: queda el hueco
      glyph.forEach((s) => emit(map(s, penX)));
      lastStart = penX;
      penX += 4 * st.wf + SPACING;
    }
    flush();
  });

  if (raw.length === 0) return null;
  let minX = Infinity, minY = Infinity, mxX = -Infinity, mxY = -Infinity;
  raw.forEach((s) => s.forEach((p) => {
    minX = Math.min(minX, p.x); minY = Math.min(minY, p.y);
    mxX = Math.max(mxX, p.x); mxY = Math.max(mxY, p.y);
  }));
  const k = size / 6;
  const strokes = raw.map((s) => s.map((p) => ({ x: (p.x - minX) * k, y: (p.y - minY) * k })));
  return { strokes, width: (mxX - minX) * k, height: (mxY - minY) * k };
}
