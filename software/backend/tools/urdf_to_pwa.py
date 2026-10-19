"""URDF (Fusion) -> formato de la PWA: mallas STL en coordenadas del ENSAMBLE (mm) en la pose cero del URDF,
mas robot_model.json con pivote/eje de cada joint en esas mismas coordenadas."""
import json, math, os, re, struct, sys
import xml.etree.ElementTree as ET

# Uso: python3 urdf_to_pwa.py <carpeta brazo_ensamble_description> <carpeta de salida (models/)>
SRC = sys.argv[1]
OUT = sys.argv[2]
os.makedirs(OUT + "/meshes", exist_ok=True)


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    # URDF: R = Rz(y) * Ry(p) * Rx(r)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def T(xyz, rpy):
    R = rpy_mat(*rpy)
    return [R[0] + [xyz[0]], R[1] + [xyz[1]], R[2] + [xyz[2]], [0, 0, 0, 1]]


def apply(Tm, v):
    return [Tm[i][0] * v[0] + Tm[i][1] * v[1] + Tm[i][2] * v[2] + Tm[i][3] for i in range(3)]


def rot_apply(Tm, v):
    return [Tm[i][0] * v[0] + Tm[i][1] * v[1] + Tm[i][2] * v[2] for i in range(3)]


def floats(s):
    return [float(x) for x in s.split()]


root = ET.parse(SRC + "/urdf/brazo_ensamble.urdf").getroot()
links = {}
for l in root.findall("link"):
    vis = l.find("visual")
    if vis is None:
        continue
    o = vis.find("origin")
    mesh = vis.find("geometry/mesh").attrib["filename"].split("/")[-1]
    links[l.attrib["name"]] = {
        "T": T(floats(o.attrib["xyz"]), floats(o.attrib["rpy"])),
        "mesh": mesh,
    }

joints = []
for j in root.findall("joint"):
    o = j.find("origin")
    lim = j.find("limit")
    joints.append({
        "name": j.attrib["name"],
        "type": j.attrib["type"],
        "parent": j.find("parent").attrib["link"],
        "child": j.find("child").attrib["link"],
        "T": T(floats(o.attrib["xyz"]), floats(o.attrib["rpy"])),
        "axis": floats(j.find("axis").attrib["xyz"]),
        "lower": float(lim.attrib["lower"]) if lim is not None and "lower" in lim.attrib else None,
        "upper": float(lim.attrib["upper"]) if lim is not None and "upper" in lim.attrib else None,
    })

SHIFT = [0.0, 0.0, 162.1]  # mm: cara superior de la base (z=-162.1 en el URDF) a z=0; el eje de J1 (centro del disco de la base) ya queda en x=y=0
world = {"base_link": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]}
for j in joints:  # el URDF ya viene en orden de la cadena
    world[j["child"]] = mat_mul(world[j["parent"]], j["T"])


def read_dae(path):
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    r = ET.parse(path).getroot()
    tris = []
    for geo in r.findall(".//c:geometry", ns):
        mesh = geo.find("c:mesh", ns)
        srcs = {s.attrib["id"]: floats(s.find("c:float_array", ns).text) for s in mesh.findall("c:source", ns)}
        vert = mesh.find("c:vertices", ns)
        vpos_id = None
        for inp in vert.findall("c:input", ns):
            if inp.attrib["semantic"] == "POSITION":
                vpos_id = inp.attrib["source"][1:]
        for tri in mesh.findall("c:triangles", ns):
            inputs = tri.findall("c:input", ns)
            stride = max(int(i.attrib["offset"]) for i in inputs) + 1
            voff = [int(i.attrib["offset"]) for i in inputs if i.attrib["semantic"] == "VERTEX"][0]
            idx = [int(x) for x in tri.find("c:p", ns).text.split()]
            pos = srcs[vpos_id]
            vs = [idx[k] for k in range(voff, len(idx), stride)]
            for t in range(0, len(vs) - 2, 3):
                tris.append([pos[3 * vs[t + q]: 3 * vs[t + q] + 3] for q in range(3)])
    return tris


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"brazo_ensamble (mm, ensamble)".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            n = [uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx]
            m = math.sqrt(sum(x * x for x in n)) or 1
            f.write(struct.pack("<12fH", n[0] / m, n[1] / m, n[2] / m, *a, *b, *c, 0))


model = {}
report = {}
for name, info in links.items():
    full = mat_mul(world[name], info["T"])
    tris = read_dae(SRC + "/meshes/brazo_ensamble/" + info["mesh"])
    wt = [[[c * 1000 + SHIFT[k] for k, c in enumerate(apply(full, v))] for v in tri] for tri in tris]
    write_stl(f"{OUT}/meshes/{name}.stl", wt)
    xs = [v[0] for t in wt for v in t]; ys = [v[1] for t in wt for v in t]; zs = [v[2] for t in wt for v in t]
    report[name] = {"tris": len(wt), "x": [min(xs), max(xs)], "y": [min(ys), max(ys)], "z": [min(zs), max(zs)]}

by_child = {j["child"]: j for j in joints}
for name in links:
    j = by_child.get(name)
    if j is None:
        model[name] = {"parent": None, "jointType": "fixed", "origin_xyz_mm": [0, 0, 0], "axis": None, "mesh": f"meshes/{name}.stl"}
        continue
    Tw = world[name]
    pivot = [Tw[i][3] * 1000 + SHIFT[i] for i in range(3)]
    # LOS ORIGENES DE JOINT DEL URDF NO SIRVEN COMO PIVOTES: en el export estan corridos ~+60 mm en X y ~-55.7 mm en Z
    # respecto de los centros reales de las circunferencias de las carcasas (el brazo "se trasladaba" en vez de girar).
    # Los pivotes se toman de las MALLAS: se ajusta un circulo (RANSAC) a los cilindros de cada carcasa, en el plano
    # perpendicular al eje de cada joint (ver circles.py), y se verifico que el circulo de la pieza anterior y el de la
    # siguiente coinciden. Un pivote es solo UN punto del eje: en los joints de eje X (J2, J3, J4, J6) solo importan
    # y, z; en los de eje Z (J1, J5) solo x, y. La coordenada libre se eligio para dejar el esqueleto ordenado y, en
    # J6, la cara de union codo2/gripper (de ahi se mide TOOL_LENGTH_MM).
    MESH_PIVOTS = {
        "hombro": [0.0, 0.0, 0.0],          # J1: centro del disco de la base
        "brazo": [39.9, 0.0, 160.7],        # J2
        "antebrazo": [39.9, 0.0, 430.7],    # J3 (J2 + 270)
        "codo1": [39.9, 0.0, 630.4],        # J4 (J3 + 200)
        "codo2": [39.9, 0.0, 692.6],        # J5: centro (x=39.9, y=0); z = cara de union codo1/codo2
        "union_gripper": [-17.4, 0.0, 781.2],  # J6: centro (y=0, z=781.2); x = cara de union codo2/gripper
    }
    pivot = list(MESH_PIVOTS[name])
    pivot = [0.0 if abs(v) < 0.01 else v for v in pivot]
    axis = rot_apply(Tw, j["axis"])
    model[name] = {
        "parent": j["parent"], "jointType": j["type"], "jointName": j["name"],
        "origin_xyz_mm": [round(v, 3) + 0.0 for v in pivot], "axis": [round(v, 4) + 0.0 if abs(v) > 1e-3 else 0.0 for v in axis],
        "lower_deg": None if j["lower"] is None else round(math.degrees(j["lower"]), 3),
        "upper_deg": None if j["upper"] is None else round(math.degrees(j["upper"]), 3),
        "mesh": f"meshes/{name}.stl",
    }
json.dump(model, open(OUT + "/robot_model.json", "w"), indent=1)
json.dump(report, open(OUT + "/bbox_report.json", "w"), indent=1)
for n, r in report.items():
    print(f"{n:14s} tris={r['tris']:6d} x[{r['x'][0]:8.1f},{r['x'][1]:8.1f}] y[{r['y'][0]:8.1f},{r['y'][1]:8.1f}] z[{r['z'][0]:8.1f},{r['z'][1]:8.1f}]")
print()
for n, m in model.items():
    print(n, m["jointType"], m.get("jointName"), "pivot", m["origin_xyz_mm"], "axis", m["axis"], m.get("lower_deg"), m.get("upper_deg"))
