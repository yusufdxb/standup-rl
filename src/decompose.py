"""Convex decomposition of printed parts (CoACD) for self-collision.

Writes model/collision/<part>_<i>.stl (metres, body frame). Deterministic seed.
"""
import sys, os, json
import numpy as np, trimesh, coacd

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(dst, exist_ok=True)
cfg = dict(threshold=0.04, max_convex_hull=10, preprocess_mode="auto", resolution=2000,
           mcts_iterations=150, seed=7, max_ch_vertex=48)
coacd.set_log_level("error")
summary = {}
for part in ["body_r3", "lid_r3", "mid_link_r3d", "arm_r3"]:
    m = trimesh.load(f"{src}/{part}.stl", force="mesh")
    if not m.is_watertight:  # drop degenerate zero-area slivers
        m = max(m.split(only_watertight=False), key=lambda c: len(c.faces))
    mm = trimesh.Trimesh(m.vertices * 1000.0, m.faces)  # CoACD prefers ~unit-scale coordinates
    parts = coacd.run_coacd(coacd.Mesh(mm.vertices, mm.faces), **cfg)
    vols = []
    for i, (v, f) in enumerate(parts):
        h = trimesh.Trimesh(np.asarray(v) / 1000.0, np.asarray(f)).convex_hull
        h.export(f"{dst}/{part}_{i}.stl")
        vols.append(round(h.volume * 1e6, 3))
    summary[part] = dict(n=len(parts), hull_vol_cm3=vols, part_vol_cm3=round(m.volume * 1e6, 3),
                         hull_sum_cm3=round(sum(vols), 3))
    print(part, summary[part], flush=True)
json.dump(dict(cfg=cfg, parts=summary), open(f"{dst}/decomposition.json", "w"), indent=1)
