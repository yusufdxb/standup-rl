#!/usr/bin/env python3
"""Export the four printed parts from the Bambu Studio print project to binary STL (millimeters, print orientation).

    python3 tools/export_print_stl.py hardware/print/Standup_C3_R3d_X2D_Black_PLA.3mf hardware/print/stl

Standard library only. Reads the 3MF production-extension layout written by Bambu Studio: 3D/3dmodel.model holds one
assembly object per part whose component points to 3D/Objects/object_N.model; part names come from
Metadata/model_settings.config. Each part is written in its own object coordinates (the plate items use identity
rotations, so this is the print orientation). Mesh data are copied unchanged (vertices and triangles); only the
container format changes.
"""
import re
import struct
import sys
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

NS = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02",
      "p": "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"}
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
dst.mkdir(parents=True, exist_ok=True)
z = zipfile.ZipFile(src)
root = ET.fromstring(z.read("3D/3dmodel.model"))
settings = z.read("Metadata/model_settings.config").decode()
names = {}
for m in re.finditer(r'<object id="(\d+)">(.*?)</object>', settings, re.S):
    n = re.search(r'key="name" value="([^"]+)"', m.group(2))
    if n:
        names[m.group(1)] = n.group(1)
for obj in root.find("m:resources", NS).findall("m:object", NS):
    comp = obj.find("m:components/m:component", NS)
    if comp is None:
        continue
    path = comp.get(f"{{{NS['p']}}}path").lstrip("/")
    mesh = ET.fromstring(z.read(path)).find("m:resources/m:object/m:mesh", NS)
    v = [(float(e.get("x")), float(e.get("y")), float(e.get("z"))) for e in mesh.find("m:vertices", NS)]
    tris = [(int(e.get("v1")), int(e.get("v2")), int(e.get("v3"))) for e in mesh.find("m:triangles", NS)]
    name = names.get(obj.get("id"), f"object_{obj.get('id')}")
    out = dst / f"{name}.stl"
    with open(out, "wb") as f:
        f.write(f"{name} from {src.name}, mm".encode()[:80].ljust(80, b"\0"))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            p, q, r = v[a], v[b], v[c]
            u = [q[i] - p[i] for i in range(3)]
            w = [r[i] - p[i] for i in range(3)]
            nrm = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
            ln = sum(x * x for x in nrm) ** 0.5 or 1.0
            f.write(struct.pack("<12fH", *(x / ln for x in nrm), *p, *q, *r, 0))
    lo = [min(x[i] for x in v) for i in range(3)]
    hi = [max(x[i] for x in v) for i in range(3)]
    print(f"{out}: {len(tris)} triangles, size {hi[0]-lo[0]:.1f} x {hi[1]-lo[1]:.1f} x {hi[2]-lo[2]:.1f} mm")
