"""Self-collision and joint-range sweep on the all-hull analysis model (filterparent disabled).

Reports: hull pairs touching at the CAD reference pose, 1-D sweeps per joint, 2-D grid summary.
"""
import sys, json, collections
import numpy as np, mujoco

xml, out = sys.argv[1], sys.argv[2]
m = mujoco.MjModel.from_xml_path(xml)
d = mujoco.MjData(m)
m.geom_margin[:] = 0.0015  # report near-contacts within 1.5 mm
floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
jl, ju = m.joint("j_lower").qposadr[0], m.joint("j_upper").qposadr[0]
gname = lambda g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
bname = lambda g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])


def contacts(q1, q2):
    d.qpos[:] = 0
    d.qpos[2] = 1.0  # lift chassis away from the floor
    d.qpos[3] = 1.0
    d.qpos[jl], d.qpos[ju] = q1, q2
    mujoco.mj_kinematics(m, d)
    mujoco.mj_collision(m, d)
    res = []
    for c in d.contact[: d.ncon]:
        if floor in (c.geom1, c.geom2):
            continue
        res.append((gname(c.geom1), gname(c.geom2), bname(c.geom1), bname(c.geom2), float(c.dist)))
    return res


ref = contacts(0.0, 0.0)
ref_pairs = {(a, b) for a, b, *_ in ref if _[2] < 0}
report = dict(reference_pose=[dict(g1=a, g2=b, b1=c, b2=e, dist_mm=round(x * 1e3, 3)) for a, b, c, e, x in ref])


def sweep(axis):
    rows = []
    for deg in range(-180, 181, 2):
        q = np.deg2rad(deg)
        cs = contacts(q, 0.0) if axis == 0 else contacts(0.0, q)
        worst = collections.defaultdict(lambda: 1.0)
        for a, b, ba, bb, x in cs:
            if (a, b) in ref_pairs:
                continue
            key = "-".join(sorted([ba, bb]))
            worst[key] = min(worst[key], x)
        rows.append(dict(deg=deg, worst_mm={k: round(v * 1e3, 2) for k, v in worst.items()}))
    return rows


def free_range(rows, tol=-0.0002):
    ok = {r["deg"]: all(v > tol * 1e3 for v in r["worst_mm"].values()) for r in rows}
    lo = hi = 0
    while ok.get(lo - 2, False):
        lo -= 2
    while ok.get(hi + 2, False):
        hi += 2
    return lo, hi


s0, s1 = sweep(0), sweep(1)
report["sweep_lower"], report["sweep_upper"] = s0, s1
report["free_range_lower_deg"], report["free_range_upper_deg"] = free_range(s0), free_range(s1)
grid = []
for a in range(-180, 181, 10):
    for b in range(-180, 181, 10):
        cs = [c for c in contacts(np.deg2rad(a), np.deg2rad(b)) if (c[0], c[1]) not in ref_pairs and c[4] < -0.0002]
        grid.append(dict(lower=a, upper=b, n=len(cs), pairs=sorted({f"{c[2]}-{c[3]}" for c in cs})))
report["grid"] = grid
json.dump(report, open(out, "w"), indent=0)
print("reference-pose near/penetrating pairs:")
for r in report["reference_pose"]:
    print("  ", r)
print("free lower (upper=0):", report["free_range_lower_deg"], " free upper (lower=0):", report["free_range_upper_deg"])
for name, rows in [("lower", s0), ("upper", s1)]:
    print(name, "sweep, every 10 deg, worst dist mm by body pair:")
    for r in rows:
        if r["deg"] % 10 == 0 and r["worst_mm"]:
            print("   ", r["deg"], r["worst_mm"])
print("grid 10 deg, lower x upper in [-90,90]: '.' free, digit = penetrating contacts")
for a in range(-90, 91, 10):
    print(f"{a:5d} " + "".join("." if g["n"] == 0 else str(min(g["n"], 9)) for g in grid
                               if g["lower"] == a and -90 <= g["upper"] <= 90))
