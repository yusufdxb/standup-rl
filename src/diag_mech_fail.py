"""Failure-mode trace for study_mech conditions: what does the robot do when it fails?
python -I diag_mech_fail.py <root> <ckpt> <cond> [n]"""
import sys, math, json
root, ck, cname = sys.argv[1], sys.argv[2], sys.argv[3]
n = int(sys.argv[4]) if len(sys.argv) > 4 else 20
sys.argv = ["study_mech.py", "--root", root, "--ckpt", ck, "--out", "/dev/null"]
sys.path.insert(0, f"{root}/src")
import numpy as np, torch
import study_mech as SM
from standup.config import CMD_LIMIT, CTRL_DT
from standup.env import StandupEnv
from standup.policy import Actor
c = SM.CONDS[cname]; rng = np.random.default_rng(424242)
import os
xml = SM.variant_xml(root, c, f"diag_{cname}")
b = SM.InstrumentedCpu(xml, n, c, rng); os.remove(xml)
env = StandupEnv(b, SM.RANGES[c["ranges"]], f"{root}/model/rl/mass_properties.json", seed=60_000, episode_s=20.0)
actor = Actor(); actor.load_state_dict(torch.load(ck, map_location="cpu", weights_only=False)["actor"]); actor.eval()
D = math.radians; tr = c["travel"]
lo = torch.tensor([D(tr[0]), D(tr[2])]); hi = torch.tensor([D(tr[1]), D(tr[3])])
if c["init"] == "settled":
    st = b.state(); qp = st["qpos"].clone(); qv = torch.zeros_like(st["qvel"])
    b.set_state(torch.arange(n), qp, qv); qp[:, 2] += -b.lowest_z() + 0.0005; b.set_state(torch.arange(n), qp, qv)
q0 = b.state()["qpos"][:, 7:9].clone()
for _ in range(int(c["settle_s"] / CTRL_DT)):
    env.step((q0 / CMD_LIMIT).clamp(-1, 1))
for k in ("t", "dwell", "best_dwell", "hold", "hold_still"): getattr(env, k).zero_()
env.first_up.fill_(-1); env.succ.zero_()
qcmd = torch.zeros(n, 2) if c["init_cmd"] == "hold_pose" else q0.clamp(lo, hi)
if c["init_cmd"] == "hold_pose":
    fr = env.obs_hist.clone(); fr[:, :, 6:8] = 0; env.obs_hist = fr
rate = c["max_rate"] * CTRL_DT if c["max_rate"] > 0 else 1e9
obs = env.obs(); T = 999
tilt, w, q, qc, goal_hist, stable = [], [], [], [], [], []
with torch.no_grad():
    for t in range(T):
        a = actor(obs).clamp(-1, 1)
        goal = torch.minimum(torch.maximum(a * CMD_LIMIT, lo), hi)
        qcmd = torch.minimum(torch.maximum(qcmd + (goal - qcmd).clamp(-rate, rate), lo), hi)
        obs, r, done, info = env.step(qcmd / CMD_LIMIT)
        st = b.state()
        tilt.append(info["tilt"].numpy()); w.append(st["qvel"][:, 3:6].norm(dim=1).numpy())
        q.append(st["qpos"][:, 7:9].numpy()); qc.append(qcmd.numpy().copy()); goal_hist.append((a * CMD_LIMIT).numpy())
        stable.append(info["stable"].numpy())
succ = env.succ.numpy()
tilt, w, q, qc, gl, stable = map(np.array, (tilt, w, q, qc, goal_hist, stable))
L = slice(250, None)  # after 5 s
for i in range(n):
    up = (tilt[L, i] < D(15)).mean()
    print(f"ep{i:2d} succ={int(succ[i])} upright_frac={up:.2f} stable_frac={stable[L, i].mean():.2f} "
          f"mean_w={w[L, i].mean():.2f} q_std_deg=({np.degrees(q[L, i, 0].std()):.1f},{np.degrees(q[L, i, 1].std()):.1f}) "
          f"q_mean_deg=({np.degrees(q[L, i, 0].mean()):.0f},{np.degrees(q[L, i, 1].mean()):.0f}) "
          f"raw_goal_beyond_travel={((gl[:, i] < lo.numpy() - 1e-3) | (gl[:, i] > hi.numpy() + 1e-3)).any(1).mean():.2f} "
          f"final_tilt={np.degrees(tilt[-1, i]):.0f}")
