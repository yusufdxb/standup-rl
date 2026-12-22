"""Fit the simulator's servo parameters to bench logs, with 95% intervals, and refuse what the data cannot identify.

    python src/sysid/fit_servo.py LOG.csv [LOG2.csv ...] --out fit.json      # log format: docs/SERVO_SYSID.md

Nonlinear least squares on the horn angle of all segments together (Levenberg-Marquardt, several starts). Intervals use
the larger of the residual-variance covariance and a segment-clustered sandwich covariance: samples within a segment are
not independent, so treating them as such would give intervals that are far too narrow. A parameter is REFUSED, and no
value is reported, when its 95% half-width exceeds 15% of its plausible range (6 ms for latency) or when the interval
reaches a limit of that range. The half-width includes the spread between equally good fits from different starting points.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from bench import HI, LO, NAMES, PARAMS, Segments, simulate

REFUSE = 0.15
REFUSE_ABS = {"latency_ms": 6.0}   # tighter: a shift of about 6 ms already matters (docs/SERVO_SYSID.md)
# The first validation (results/exploratory/fitter_validation_first.json) showed intervals that were too narrow: 70% real
# coverage for latency and about 81% for armature. The fit is not smooth in these (1 ms samples, 20 ms frames), so the
# half-widths are widened by a factor and get a floor. Re-validated on new synthetic units.
WIDEN, FLOOR = 1.3, {"latency_ms": 1.0, "armature": 1.0e-5}
STRIDE = 4            # use every 4th sample (4 ms) in the residuals


def fit(seg, angle, starts=4, iters=40, seed=0):
    rng, P, S = np.random.default_rng(seed), len(NAMES), len(seg)
    y = angle[:, ::STRIDE]
    z2th = lambda z: LO + z * (HI - LO)
    res = lambda z: (simulate(z2th(z), seg)[:, :, ::STRIDE] - y).reshape(len(z), -1)
    # static pulse map from the last samples of each segment gives the start of the map parameters
    A = np.c_[angle[:, -20:].mean(1), np.ones(S)]
    slope, icpt = np.linalg.lstsq(A, seg.cmd_us[:, -1], rcond=None)[0]
    z = rng.uniform(0.15, 0.6, (starts, P))
    z[:, 0], z[:, 1] = np.clip((slope - LO[0]) / (HI - LO)[0], 0.02, 0.98), np.clip((icpt - LO[1]) / (HI - LO)[1], 0.02, 0.98)
    best, sols = None, []
    for z0 in z:
        lam, z0 = 1e-2, z0.copy()
        for it in range(iters):
            h = np.where(z0 > 0.5, -2e-3, 2e-3)
            r = res(np.vstack([z0, z0 + np.diag(h)]))
            r0, Jac = r[0], ((r[1:] - r[0]) / h[:, None]).T
            c0, H, g = r0 @ r0, Jac.T @ Jac, Jac.T @ r0
            lams = lam * np.array([0.1, 1.0, 10.0, 100.0])
            cand = np.array([np.clip(z0 - np.linalg.solve(H + l * np.diag(np.diag(H) + 1e-9), g), 0, 1) for l in lams])
            c = (res(cand) ** 2).sum(1); i = int(c.argmin())
            if c[i] >= c0:
                lam *= 100
                if lam > 1e8:
                    break
                continue
            done = c0 - c[i] < 1e-7 * c0
            z0, lam = cand[i], max(lams[i], 1e-9)
            if done:
                break
        cost = float((res(z0[None])[0] ** 2).sum())
        sols.append((cost, z0))
        if best is None or cost < best[0]:
            best = (cost, z0)
    cost, z0 = best
    h = np.where(z0 > 0.5, -4e-3, 4e-3)
    r = res(np.vstack([z0, z0 + np.diag(h)])); r0 = r[0]
    Jac = ((r[1:] - r0) / h[:, None]).T
    ev, V = np.linalg.eigh(Jac.T @ Jac)
    inv = (V / np.maximum(ev, 1e-12 * ev.max())) @ V.T               # flat directions keep an enormous variance
    s2 = cost / (r0.size - P)
    m = r0.size // S
    score = np.einsum("smp,sm->sp", Jac.reshape(S, m, P), r0.reshape(S, m))
    cov = inv @ (score.T @ score) @ inv * S / max(S - P, 1)
    half = 2.0 * np.sqrt(np.maximum(np.diag(cov), s2 * np.diag(inv)))
    half = np.maximum(WIDEN * half, [FLOOR.get(n, 0.0) / (hi - lo) for n, _, lo, hi in PARAMS])
    half = np.maximum(half, np.max([np.abs(z1 - z0) for c1, z1 in sols if c1 <= 1.02 * cost], 0))
    out = {}
    for k, (name, unit, lo, hi) in enumerate(PARAMS):
        # zero is a legitimate value of these two; elsewhere an interval that reaches the limit is not bounded by the data
        edge = (z0[k] - half[k] <= 0 and name not in ("deadband_deg", "frictionloss")) or z0[k] + half[k] >= 1
        ok = half[k] <= min(REFUSE, REFUSE_ABS.get(name, np.inf) / (hi - lo)) and not edge
        v, hw = float(lo + z0[k] * (hi - lo)), float(half[k] * (hi - lo))
        out[name] = dict(unit=unit, identified=True, value=v, ci95=[v - hw, v + hw]) if ok else dict(
            unit=unit, identified=False, reason="interval reaches the limit of the plausible range" if edge
            else f"95% half-width is {100 * min(half[k], 9.99):.0f}% of the plausible range")
    return dict(parameters=out, rms_residual_deg=float(np.degrees(np.sqrt(cost / r0.size))), segments=S)


def load(path):
    """CSV log plus <name>.json sidecar -> Segments, angle. See docs/SERVO_SYSID.md for the format."""
    meta = json.loads(Path(path).with_suffix(".json").read_text())
    rows = {}
    for r in csv.DictReader(open(path)):
        rows.setdefault(int(r["segment"]), []).append((int(r["t_us"]), float(r["cmd_us"]), int(r["angle_raw"])))
    n = min(len(v) for v in rows.values())
    cmd, ang = [], []
    for v in rows.values():
        a = np.array(v[:n], float)
        if np.abs(np.diff(a[:, 0]) - 1000).max() > 200:
            raise ValueError(f"{path}: sampling is not 1 kHz within 0.2 ms")
        cmd.append(a[:, 1])
        ang.append((np.unwrap(a[:, 2] * 2 * np.pi / 4096) - 2 * np.pi * meta["encoder_zero_raw"] / 4096) * meta["encoder_sign"])
    s = Segments(np.array(cmd), np.array([meta["segment_mass_kg"][str(k)] for k in rows]), meta["lever_m"],
                 meta["lever_inertia_kgm2"], meta["lever_mgl_nm"])
    return s, np.array(ang)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+"); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    res = {p: fit(*load(p)) for p in a.logs}
    for p, r in res.items():
        print(p, f"rms residual {r['rms_residual_deg']:.2f} deg")
        for k, v in r["parameters"].items():
            print(f"  {k:18s}", f"{v['value']:.4g} [{v['ci95'][0]:.4g}, {v['ci95'][1]:.4g}] {v['unit']}" if v["identified"] else f"REFUSED: {v['reason']}")
    json.dump(res, open(a.out, "w"), indent=1)
