"""Validate the servo fitter on synthetic units with known parameters (simulated data only).

    python src/sysid/validate_fitter.py --out results/exploratory/fitter_validation.json

Cases: the protocol; a noisy 10-bit angle sensor; no added loads and a negligible lever (must refuse torque, inertia and
friction); and two model errors the fitter does not know about (0.5 deg gear play; a pulse map with a low-gain centre).
"""
import argparse
import json
import multiprocessing as mp

import numpy as np

from bench import HI, LO, NAMES, measure, simulate, test_segments
from fit_servo import fit


def case(job):
    kind, seed = job
    rng = np.random.default_rng(seed)
    th = LO + rng.uniform(0.12, 0.6, len(LO)) * (HI - LO)
    if kind == "no_load":
        seg = test_segments(rng, masses=(0.0,), repeats=4); seg.lever_inertia = seg.lever_mgl = 0.0
    else:
        seg = test_segments(rng)
    true_cmd = seg.cmd_us
    if kind == "nonlinear_map":        # recorded map: slope about 30% lower within 120 us of neutral
        d = seg.cmd_us - th[1]; seg.cmd_us = th[1] + d - 0.3 * np.clip(d, -120, 120)
    q = simulate(th, seg)[0]
    seg.cmd_us = true_cmd
    if kind == "gear_play":            # backlash on the output, closed by gravity in the loaded segments
        h, out = np.radians(0.25), q.copy()
        for t in range(1, q.shape[1]):
            out[:, t] = np.clip(out[:, t - 1], q[:, t] - h, q[:, t] + h)
        q = np.where(seg.mass_kg[:, None] > 0, q, out)
    ang = measure(q, rng, noise_deg=0.3, bits=10, repeat_deg=0.2) if kind == "poor_sensor" else measure(q, rng, repeat_deg=0.2)
    r = fit(seg, ang, seed=seed)
    return dict(kind=kind, truth=th.tolist(), fit={k: [v.get("value"), v.get("ci95")] for k, v in r["parameters"].items()}, rms=r["rms_residual_deg"])


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--units", type=int, default=100)
    ap.add_argument("--workers", type=int, default=3); a = ap.parse_args()
    kinds = ("protocol", "poor_sensor", "no_load", "gear_play", "nonlinear_map")
    jobs = [(k, 100_000 + 1000 * i + s) for i, k in enumerate(kinds) for s in range(a.units if i < 3 else a.units // 2)]
    with mp.Pool(a.workers) as pool:
        recs = pool.map(case, jobs, chunksize=4)
    out = {}
    for k in kinds:
        rs = [r for r in recs if r["kind"] == k]
        out[k] = dict(units=len(rs), median_rms_residual_deg=float(np.median([r["rms"] for r in rs])), parameters={})
        print(k, f"units {len(rs)}, median rms residual {out[k]['median_rms_residual_deg']:.2f} deg")
        for j, n in enumerate(NAMES):
            got = [(r["fit"][n][0] - r["truth"][j], r["fit"][n][1], r["truth"][j]) for r in rs if r["fit"][n][0] is not None]
            d = dict(refused=1 - len(got) / len(rs))
            if got:
                e = np.array([g[0] for g in got])
                d |= dict(median_error=float(np.median(e)), rms_error=float(np.sqrt((e ** 2).mean())), median_halfwidth=float(np.median([(g[1][1] - g[1][0]) / 2 for g in got])),
                          coverage95=float(np.mean([g[1][0] <= g[2] <= g[1][1] for g in got])), n_reported=len(got))
            out[k]["parameters"][n] = d
            print(f"   {n:18s}", {a: (round(b, 7) if b < 0.01 else round(b, 3)) for a, b in d.items()})
    json.dump(dict(kind="simulated", command="python src/sysid/validate_fitter.py", cases=out), open(a.out, "w"), indent=1)
