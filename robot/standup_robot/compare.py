"""Compare a robot experiment log with a simulation trajectory.

Robot log: firmware .bin (or the CSV the dashboard downloads).
Sim trajectory: .npz or .csv with a time column `t` (s) and any of the channel names below.
Both are aligned on time from their first sample (or --sim-offset), resampled onto the robot
timestamps by linear interpolation, and compared per channel (RMSE, max abs error, correlation).

Channels: acc_x_g acc_y_g acc_z_g gyro_x gyro_y gyro_z roll pitch a_lower a_upper q_lower_cmd q_upper_cmd
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from .client import decode_log

CHANNELS = ["acc_x_g", "acc_y_g", "acc_z_g", "gyro_x", "gyro_y", "gyro_z", "roll", "pitch",
            "a_lower", "a_upper", "q_lower_cmd", "q_upper_cmd"]


def robot_table(path: Path) -> dict[str, np.ndarray]:
    if path.suffix == ".csv":
        with path.open() as f:
            rows = list(csv.DictReader(f))
        d = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
        d["t"] = (d["t_us"] - d["t_us"][0]) * 1e-6
        return d
    rec = decode_log(path.read_bytes())
    t = rec["t_us"].astype(np.int64)
    t = np.cumsum(np.r_[0, np.diff(t) % (1 << 32)]) * 1e-6  # handle 32-bit wrap
    d = {"t": t, "state": rec["state"].astype(float), "roll": rec["roll"], "pitch": rec["pitch"]}
    for i, ax in enumerate("xyz"):
        d[f"acc_{ax}_g"] = rec["acc"][:, i]
        d[f"gyro_{ax}"] = rec["gyro"][:, i]
    for i, j in enumerate(["lower", "upper"]):
        d[f"a_{j}"] = rec["act"][:, i]
        d[f"q_{j}_cmd"] = rec["q_cmd"][:, i]
    return d


def sim_table(path: Path) -> dict[str, np.ndarray]:
    if path.suffix == ".npz":
        z = np.load(path)
        return {k: np.asarray(z[k], float) for k in z.files}
    with path.open() as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def compare(robot: dict, sim: dict, sim_offset: float = 0.0) -> dict:
    t = robot["t"]
    ts = sim["t"] - sim["t"][0] + sim_offset
    out = {}
    for c in CHANNELS:
        if c not in robot or c not in sim:
            continue
        m = (t >= ts[0]) & (t <= ts[-1])
        if m.sum() < 2:
            continue
        r = robot[c][m]
        s = np.interp(t[m], ts, sim[c])
        e = r - s
        corr = float(np.corrcoef(r, s)[0, 1]) if r.std() > 0 and s.std() > 0 else None
        out[c] = {"n": int(m.sum()), "rmse": float(np.sqrt(np.mean(e ** 2))), "max_abs": float(np.abs(e).max()),
                  "bias": float(e.mean()), "corr": corr}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("robot_log", type=Path)
    ap.add_argument("sim", type=Path)
    ap.add_argument("--sim-offset", type=float, default=0.0, help="seconds to shift the sim trajectory")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    res = compare(robot_table(a.robot_log), sim_table(a.sim), a.sim_offset)
    if a.json:
        print(json.dumps(res, indent=2))
        return
    print(f"{'channel':14s} {'n':>6s} {'rmse':>10s} {'max_abs':>10s} {'bias':>10s} {'corr':>7s}")
    for c, v in res.items():
        corr = f"{v['corr']:.3f}" if v["corr"] is not None else "-"
        print(f"{c:14s} {v['n']:6d} {v['rmse']:10.4g} {v['max_abs']:10.4g} {v['bias']:10.4g} {corr:>7s}")


if __name__ == "__main__":
    main()
