"""Exploratory: how strongly the simulated side-on throw depends on each servo parameter (one at a time, others nominal).

Gives the accuracy a servo measurement needs. Deployed policy, measured J1-J5 attitudes, settled start, tuning seeds.

    python src/sysid/sensitivity.py --out results/exploratory/servo_sensitivity.json
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "baseline"))
from diagnose_side_on import UPS  # noqa: E402
from harness import NOMINAL_HW, C, DeployedPolicy, make_env, quantize, with_  # noqa: E402

SEED = 281_000
SWEEP = {
    "kp_duty": (4.0, 5.5, 6.5, 7.2, 8.0, 9.5, 12.0),
    "deadband_deg": (0.0, 0.25, 0.5, 0.75, 1.0, 1.5),
    "armature": (1.5e-5, 3e-5, 4.5e-5, 6e-5, 8e-5),
    "frictionloss": (0.001, 0.004, 0.008, 0.012, 0.02, 0.04),
    "extra_damp": (0.0, 0.002, 0.005, 0.01, 0.02),
    "peak_torque": (0.12, 0.14, 0.155, 0.17, 0.185, 0.21),
    "no_load_speed_deg": (400.0, 475.0, 550.0, 625.0, 700.0),
    "latency_ms": (10.0, 15.0, 20.0, 25.0, 30.0, 40.0),
    "backlash_deg": (0.0, 0.5, 1.0, 2.0, 3.0),
    "map_offset_deg": (-8.0, -4.0, -2.0, 0.0, 2.0, 4.0, 8.0),      # same offset on both joints
    "map_gain": (0.93, 0.97, 1.0, 1.03, 1.07),
}

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--n", type=int, default=60)
    ap.add_argument("--threads", type=int, default=3); a = ap.parse_args()
    torch.set_num_threads(1)
    pol, out = DeployedPolicy(), {}
    for name, values in SWEEP.items():
        out[name] = []
        for v in values:
            ranges = NOMINAL_HW if name.startswith("map_") else with_(NOMINAL_HW, **{name: (v, v)})
            fast, stand, peak = [], [], []
            for j, up in enumerate(UPS):
                env = make_env(ranges, a.n, SEED + j, a.threads, pose=up, jitter_deg=0.0)
                if name == "map_offset_deg":
                    env.b.cal_off[:] = np.radians(v)
                if name == "map_gain":
                    env.b.cal_gain[:] = v
                up_seen, pk = torch.zeros(a.n, dtype=torch.bool), torch.zeros(a.n)
                for t in range(200):
                    _, _, _, info = env.step(pol(quantize(env.obs())))
                    if t < 30:
                        up_seen |= info["tilt"] < C.UPRIGHT_TILT
                    if t < 50:
                        pk = torch.maximum(pk, env.last_imu[:, 3].abs())
                fast.append(up_seen); stand.append(info["stable"]); peak.append(pk)
            f, s, p = (torch.cat(x).float() for x in (fast, stand, peak))
            out[name].append(dict(value=v, upright_by_0p6s=float(f.mean()), standing_at_4s=float(s.mean()), peak_roll_rate=float(p.mean())))
        print(f"{name:18s}", "  ".join(f"{r['value']:g}: {r['upright_by_0p6s']:.2f}/{r['standing_at_4s']:.2f}/{r['peak_roll_rate']:.1f}" for r in out[name]), flush=True)
    json.dump(dict(kind="simulated, tuning seeds, exploratory", seed=SEED, n_per_value=a.n * len(UPS), sweep=out), open(a.out, "w"), indent=1)
