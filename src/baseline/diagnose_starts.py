"""Exploratory, tuning seeds: two checks of the simulated hardware start states against the recorded trials.

1. J (side-on): the servos were limp until 0.04-0.10 s before the policy started, so the joint angles are unknown. Sweep
   them, arm for 0.06 s, run the deployed policy with nominal parameters.
2. L and D: the robot rested with the joints commanded to neutral. Sweep a constant offset of each joint and find where
   the simulated resting attitude matches the recorded one.

    python src/baseline/diagnose_starts.py --out results/exploratory/start_states.json
"""
import argparse
import itertools
import json

import numpy as np
import torch

from compare_controllers import POSES
from harness import NOMINAL_HW, C, DeployedPolicy, make_env, quantize, quat_to_mat, up_to_quat, with_

SEED = 282_000


def place(up, q, off=None, noise=True):
    """One world per row of q (rad): attitude `up`, joints q, 0.5 mm above the floor."""
    n = len(q)
    r = NOMINAL_HW if noise else with_(NOMINAL_HW, acc_noise=(0.0, 0.0), gyro_noise=(0.0, 0.0))
    env = make_env(r, n, SEED, 3, pose=up, settle=False, jitter_deg=0.0)
    qpos = torch.zeros(n, 9); qpos[:, 2] = 0.3
    qpos[:, 3:7] = up_to_quat(torch.tensor(up, dtype=torch.float32).expand(n, 3)); qpos[:, 7:9] = q
    idx = torch.arange(n)
    env.b.set_state(idx, qpos, torch.zeros(n, 8))
    qpos[:, 2] += -env.b.lowest_z() + 0.0005
    env.b.set_state(idx, qpos, torch.zeros(n, 8))
    if off is not None:
        env.b.cal_off = off.double().numpy()
    return env


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); a = ap.parse_args()
    torch.set_num_threads(1)
    out, pol, R = {}, DeployedPolicy(), 40
    ql, qu = np.linspace(-1.5, 1.4, 7), np.linspace(-1.25, 1.55, 7)
    grid = torch.tensor(list(itertools.product(ql, qu)), dtype=torch.float32)
    env = place((0.027, -1.0, -0.02), grid.repeat_interleave(R, 0))
    for _ in range(3):
        env.step(torch.zeros(env.N, 2))
    fast, stand = torch.zeros(env.N, dtype=torch.bool), None
    for t in range(300):
        _, _, _, info = env.step(pol(quantize(env.obs())))
        if t < 30:
            fast |= info["tilt"] < C.UPRIGHT_TILT
    f, s = fast.float().view(-1, R).mean(1).view(7, 7), info["stable"].float().view(-1, R).mean(1).view(7, 7)
    print("J, upright by 0.6 s; rows lower joint", ql.round(2), "columns upper", qu.round(2)); print(f.numpy().round(2))
    print("mean over grid", f.mean().item(), "standing at 6 s", s.mean().item())
    out["J_start_joints"] = dict(lower=ql.tolist(), upper=qu.tolist(), n_per_cell=R, upright_by_0p6s=f.tolist(), standing_at_6s=s.tolist())
    o = np.arange(-24, 25, 4.0)
    grid = torch.tensor(np.radians(list(itertools.product(o, o))), dtype=torch.float32)
    ups = {}
    for k in ("L_horn_up", "D_horn_down"):
        env = place(POSES[k], grid, off=grid, noise=False)
        for _ in range(100):
            env.step(torch.zeros(env.N, 2))
        ups[k] = quat_to_mat(env.b.state()["qpos"][:, 3:7])[:, 2]
        ref = torch.tensor(POSES[k]); ref = ref / ref.norm()
        ang = torch.rad2deg(torch.acos((ups[k] @ ref).clamp(-1, 1)))
        zero = len(grid) // 2
        best = ang.argsort()[:6]
        print(k, "zero offset: up", ups[k][zero].numpy().round(3), f"{ang[zero]:.1f} deg off; best offsets (lower, upper deg):",
              [(*np.degrees(grid[i].numpy()).round().astype(int).tolist(), round(float(ang[i]), 1)) for i in best])
        out[f"rest_{k}"] = dict(offsets_deg=o.tolist(), error_deg=ang.view(len(o), -1).tolist(), recorded_up=POSES[k], up_at_zero=ups[k][zero].tolist())
    json.dump(dict(kind="simulated, tuning seeds, exploratory", seed=SEED, **out), open(a.out, "w"), indent=1)
