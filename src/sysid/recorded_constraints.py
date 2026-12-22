"""What the existing hardware recordings already say about the servos (recorded hardware data, 2026-12-10, one robot).

    python src/sysid/recorded_constraints.py --out results/exploratory/recorded_servo_constraints.json

1. Pulse maps from docs/measurements/servo_*_cal_20261210.json: angles read from video, +-3 to 5 deg (taken as 2 deg rms).
2. Response delay: first gyro motion after the first policy command in the L and D trials, which started at rest,
   compared with the simulator at different latencies from the same recorded attitudes.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "baseline"))
from compare_controllers import POSES  # noqa: E402
from diagnose_side_on import LOG  # noqa: E402
from harness import NOMINAL_HW, ROOT, DeployedPolicy, make_env, quantize, with_  # noqa: E402

READ_SD, MOVE = 2.0, 0.3     # deg; rad/s


def pulse_map(joint):
    p = np.array(json.loads((ROOT / f"docs/measurements/servo_{joint}_cal_20261210.json").read_text())["points_us_deg"], float)
    A = np.c_[p[:, 1], np.ones(len(p))]
    c = np.linalg.lstsq(A, p[:, 0], rcond=None)[0]
    res = (p[:, 0] - A @ c) / abs(c[0])
    slopes = np.diff(p[:, 0]) / np.diff(p[:, 1])
    centre = np.abs(p[:-1, 1] + p[1:, 1]) < 45
    se = READ_SD * abs(c[0]) / np.sqrt(((p[:, 1] - p[:, 1].mean()) ** 2).sum())
    return dict(points=len(p), us_per_deg=abs(float(c[0])), us_per_deg_ci95=[abs(float(c[0])) - 2 * se, abs(float(c[0])) + 2 * se],
                centre_us=float(c[1]), max_residual_deg=float(np.abs(res).max()), rms_residual_deg=float(np.sqrt((res ** 2).mean())),
                centre_us_per_deg=float(np.abs(slopes[centre]).mean()), outer_us_per_deg=float(np.abs(slopes[~centre]).mean()))


def robot_onsets():
    out = {}
    for line in open(ROOT / "records/trials/series.jsonl"):
        r = json.loads(line)
        if r["label"][0] in "LD" and r["label"][1].isdigit() and not r.get("discarded"):
            x = np.frombuffer(next((ROOT / r["dir"]).glob("run_*.bin")).read_bytes(), LOG)
            i = np.flatnonzero(x["state"] == 2)[0]
            out[r["label"]] = int(np.argmax(np.linalg.norm(x["gyro"][i:i + 20], axis=1) > MOVE))
    return out


def sim_onsets(pose, ms, n=100):
    env = make_env(with_(NOMINAL_HW, latency_ms=(ms, ms)), n, 283_000, 3, pose=POSES[pose], jitter_deg=1.0)
    pol, w = DeployedPolicy(), []
    for _ in range(12):
        w.append(env.last_imu[:, 3:].norm(dim=1)); env.step(pol(quantize(env.obs())))
    return (torch.stack(w) > MOVE).float().argmax(0).numpy()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); a = ap.parse_args()
    torch.set_num_threads(1)
    maps = {j: pulse_map(j) for j in ("lower", "upper")}
    onset = robot_onsets()
    sim = {p: {ms: np.bincount(sim_onsets(p, ms), minlength=8)[:8].tolist() for ms in (10, 15, 20, 25, 30, 35, 40)} for p in ("L_horn_up", "D_horn_down")}
    for j, m in maps.items():
        print(j, {k: (np.round(v, 2).tolist() if isinstance(v, list) else round(v, 2)) for k, v in m.items()})
    print("robot onset, control steps after the first command:", onset)
    for p, t in sim.items():
        print("sim onset histogram", p, t)
    json.dump(dict(kind="recorded hardware data, one robot; simulated onsets for comparison", pulse_map=maps, robot_onset_steps=onset,
                   simulated_onset_step_histogram=sim), open(a.out, "w"), indent=1)
