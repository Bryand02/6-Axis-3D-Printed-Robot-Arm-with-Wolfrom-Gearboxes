"""Convierte un OBJ (triangulos, formato f v/vt/vn) a STL binario, en las MISMAS coordenadas del OBJ (sin transformar
nada: solo cambia el contenedor de archivo). Uso: python3 obj_to_stl.py entrada.obj salida.stl [escala]"""
import math, struct, sys

src, dst = sys.argv[1], sys.argv[2]
scale = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0

verts = []
tris = []
with open(src) as f:
    for line in f:
        if line.startswith("v "):
            x, y, z = (float(v) * scale for v in line.split()[1:4])
            verts.append((x, y, z))
        elif line.startswith("f "):
            idx = [int(p.split("/")[0]) for p in line.split()[1:4]]
            idx = [i - 1 if i > 0 else len(verts) + i for i in idx]  # OBJ es 1-based (o negativo = relativo)
            tris.append(tuple(verts[i] for i in idx))

with open(dst, "wb") as out:
    out.write(b"convertido de OBJ (obj_to_stl.py)".ljust(80, b"\0"))
    out.write(struct.pack("<I", len(tris)))
    for a, b, c in tris:
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        n = [uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx]
        m = math.sqrt(sum(x * x for x in n)) or 1
        out.write(struct.pack("<12fH", n[0] / m, n[1] / m, n[2] / m, *a, *b, *c, 0))

print(f"{len(verts)} vertices, {len(tris)} triangulos -> {dst}")
