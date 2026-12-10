"""Geometry probe: mesh volumes, bounding boxes and hardware shell components.

All mesh coordinates are in metres in their owning body frame (see source README).
"""
import sys, json
import numpy as np
import trimesh

root = sys.argv[1]
meshes = ["body_r3", "lid_r3", "chassis_hardware", "mid_link_r3d", "mid_link_hardware", "arm_r3", "arm_hardware"]
out = {}
for name in meshes:
    m = trimesh.load(f"{root}/meshes/{name}.stl", force="mesh")
    rec = dict(n_faces=len(m.faces), watertight=bool(m.is_watertight),
               bbox_min_mm=(m.bounds[0] * 1e3).round(2).tolist(), bbox_max_mm=(m.bounds[1] * 1e3).round(2).tolist())
    if m.is_watertight:
        rec["volume_cm3"] = round(m.volume * 1e6, 3)
        rec["centroid_mm"] = (m.center_mass * 1e3).round(2).tolist()
    comps = m.split(only_watertight=False)
    if len(comps) > 1:
        rec["components"] = []
        for c in comps:
            ext = (c.bounds[1] - c.bounds[0]) * 1e3
            rec["components"].append(dict(
                faces=len(c.faces), wt=bool(c.is_watertight),
                vol_cm3=round(abs(c.volume) * 1e6, 3) if c.is_watertight else None,
                center_mm=(c.bounds.mean(0) * 1e3).round(1).tolist(), extent_mm=ext.round(1).tolist()))
        rec["components"].sort(key=lambda d: -(d["vol_cm3"] or 0))
    out[name] = rec
print(json.dumps(out, indent=1))
