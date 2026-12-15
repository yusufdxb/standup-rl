#!/usr/bin/env python3
"""Export all four printed parts from the Bambu Studio print project into one binary STL (millimeters, print
orientation, laid out as on the print plate).

    python3 tools/export_print_stl.py Standup_C3_R3d_X2D_Black_PLA.3mf hardware/print/standup_c3_r3d_all_parts.stl

Standard library only. Reads the 3MF production-extension layout written by Bambu Studio: 3D/3dmodel.model holds one
assembly object per part whose component points to 3D/Objects/object_N.model, and one build item per part whose
transform places it on the plate. The plate transforms are pure translations (identity rotation), so the parts keep
their print orientation and do not overlap. Mesh data are otherwise unchanged (vertices and triangles).
"""
import struct
import sys
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
      "p": "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"}
src, out = Path(sys.argv[1]), Path(sys.argv[2])
z = zipfile.ZipFile(src)
root = ET.fromstring(z.read("3D/3dmodel.model"))
objs = {o.get("id"): o for o in root.find("m:resources", NS).findall("m:object", NS)}


def mat(s):
    t = [float(x) for x in s.split()]
    return [t[0:3], t[3:6], t[6:9], t[9:12]]  # 3MF: rows of a 4x3 matrix, p' = p @ R + T


def apply(m, p):
    return tuple(p[0] * m[0][i] + p[1] * m[1][i] + p[2] * m[2][i] + m[3][i] for i in range(3))


tris_all = []
for item in root.find("m:build", NS).findall("m:item", NS):
    it = mat(item.get("transform", "1 0 0 0 1 0 0 0 1 0 0 0"))
    comp = objs[item.get("objectid")].find("m:components/m:component", NS)
    ct = mat(comp.get("transform", "1 0 0 0 1 0 0 0 1 0 0 0"))
    mesh = ET.fromstring(z.read(comp.get(f"{{{NS['p']}}}path").lstrip("/"))).find("m:resources/m:object/m:mesh", NS)
    v = [apply(it, apply(ct, (float(e.get("x")), float(e.get("y")), float(e.get("z")))))
         for e in mesh.find("m:vertices", NS)]
    tris = [(v[int(e.get("v1"))], v[int(e.get("v2"))], v[int(e.get("v3"))]) for e in mesh.find("m:triangles", NS)]
    lo = [min(p[i] for p in v) for i in range(3)]
    hi = [max(p[i] for p in v) for i in range(3)]
    print(f"part {item.get('objectid')}: {len(tris)} triangles, x {lo[0]:.1f}..{hi[0]:.1f} y {lo[1]:.1f}..{hi[1]:.1f} "
          f"z {lo[2]:.2f}..{hi[2]:.2f} mm")
    tris_all += tris
out.parent.mkdir(parents=True, exist_ok=True)
with open(out, "wb") as f:
    f.write(f"standup-rl C3 R3d, all four parts, from {src.name}, mm".encode()[:80].ljust(80, b"\0"))
    f.write(struct.pack("<I", len(tris_all)))
    for p, q, r in tris_all:
        u = [q[i] - p[i] for i in range(3)]
        w = [r[i] - p[i] for i in range(3)]
        n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
        ln = sum(x * x for x in n) ** 0.5 or 1.0
        f.write(struct.pack("<12fH", *(x / ln for x in n), *p, *q, *r, 0))
print(f"{out}: {len(tris_all)} triangles")
