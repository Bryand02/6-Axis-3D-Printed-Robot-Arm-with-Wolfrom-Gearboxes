"""Modelo de colision del brazo: cada pieza (STL en coordenadas del ensamble, pose cero) se aproxima con un conjunto de
esferas que la cubren (division recursiva tipo k-means de puntos de la superficie, hasta que ninguna pasa de R_MAX).
Salida: static/models/collision.json  {pieza: [[x, y, z, r], ...]} en mm, en la pose cero.

Uso: python3 build_collision.py <carpeta con robot_model.json y meshes/> <salida collision.json>
"""
import json, math, random, struct, sys

MODEL_DIR, OUT = sys.argv[1], sys.argv[2]
# Dos niveles: "coarse" (esferas grandes, descarte rapido) y "fine" (puntos de la superficie: solo se usa el CENTRO de cada esfera,
# que cae sobre la superficie; su radio solo garantiza que la superficie esta muestreada cada ~R_MAX mm). collision.js mide la
# distancia entre esos puntos, asi que "choque" = las superficies reales se tocan (a menos de CONTACT_MM), sin margen extra.
LEVELS = {"coarse": 38.0, "fine": float(sys.argv[3]) if len(sys.argv) > 3 else 10.0}
N_SAMPLES = 30000                                            # puntos de superficie por pieza
MAX_SPHERES = 8000
R_MAX = 38.0
random.seed(7)


def load_tris(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    tris = []
    for i in range(n):
        v = struct.unpack("<9f", d[84 + i * 50 + 12: 84 + i * 50 + 48])
        tris.append(((v[0], v[1], v[2]), (v[3], v[4], v[5]), (v[6], v[7], v[8])))
    return tris


def area(t):
    a, b, c = t
    u = (b[0] - a[0], b[1] - a[1], b[2] - a[2]); w = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
    x, y, z = u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]
    return 0.5 * math.sqrt(x * x + y * y + z * z)


def sample_surface(tris, n):
    areas = [area(t) for t in tris]
    tot = sum(areas)
    cum = []
    s = 0.0
    for a in areas:
        s += a
        cum.append(s)
    import bisect
    pts = []
    for _ in range(n):
        r = random.random() * tot
        t = tris[min(bisect.bisect_left(cum, r), len(tris) - 1)]
        u, v = random.random(), random.random()
        if u + v > 1:
            u, v = 1 - u, 1 - v
        a, b, c = t
        pts.append(tuple(a[k] + u * (b[k] - a[k]) + v * (c[k] - a[k]) for k in range(3)))
    # los vertices tambien (bordes y esquinas)
    for t in tris:
        pts.extend(t)
    return pts


def bounding(pts):
    c = tuple(sum(p[k] for p in pts) / len(pts) for k in range(3))
    r = max(math.dist(c, p) for p in pts)
    return c, r


def split(pts):
    """Divide en 2 con k-means (k=2) inicializado con los dos puntos mas lejanos (aprox)."""
    a = max(pts, key=lambda p: math.dist(p, pts[0]))
    b = max(pts, key=lambda p: math.dist(p, a))
    ca, cb = a, b
    ga, gb = pts, []
    for _ in range(8):
        ga = [p for p in pts if math.dist(p, ca) <= math.dist(p, cb)]
        gb = [p for p in pts if math.dist(p, ca) > math.dist(p, cb)]
        if not ga or not gb:
            break
        ca = tuple(sum(p[k] for p in ga) / len(ga) for k in range(3))
        cb = tuple(sum(p[k] for p in gb) / len(gb) for k in range(3))
    return ga, gb


def cover(pts):
    work = [pts]
    done = []
    while work:
        g = work.pop()
        c, r = bounding(g)
        if r <= R_MAX or len(g) < 6 or len(done) + len(work) >= MAX_SPHERES:
            done.append([round(c[0], 1), round(c[1], 1), round(c[2], 1), round(r + 1.0, 1)])
            continue
        a, b = split(g)
        if not a or not b:
            done.append([round(c[0], 1), round(c[1], 1), round(c[2], 1), round(r + 1.0, 1)])
            continue
        work.extend([a, b])
    return done


model = json.load(open(MODEL_DIR + "/robot_model.json"))
out = {lvl: {} for lvl in LEVELS}
for name, entry in model.items():
    tris = load_tris(MODEL_DIR + "/" + entry["mesh"])
    pts = sample_surface(tris, N_SAMPLES)
    for lvl, rmax in LEVELS.items():
        R_MAX = rmax
        out[lvl][name] = cover(pts)
        print(f"{name:14s} {lvl:6s} esferas={len(out[lvl][name]):4d} r_max={max(s[3] for s in out[lvl][name]):.1f}")
json.dump(out, open(OUT, "w"), separators=(",", ":"))
print("escrito", OUT)
