"""Characterise joint over-speed (|qdot| > servo no-load speed): how often, when, and with what servo torque sign.

python diag_overspeed.py <root> <ckpt> [set]
"""
import sys, json, math
import numpy as np, torch
sys.path.insert(0, f"{sys.argv[1]}/src")
from standup import config as C
from standup.env import StandupEnv
from standup.backend_gpu import GpuBackend
from standup.policy import Actor

root, ck = sys.argv[1], sys.argv[2]
name = sys.argv[3] if len(sys.argv) > 3 else "robust_in_dist"
N = 1000
env = StandupEnv(GpuBackend(f"{root}/model/rl/standup_c3_r3d_train.xml", N), C.HELDOUT[name],
                 f"{root}/model/rl/mass_properties.json", seed=777, episode_s=C.EVAL_EPISODE_S)
a = Actor().cuda(); a.load_state_dict(torch.load(ck, weights_only=False)["actor"]); a.eval()
w0 = env.servo[:, :, 0] / env.servo[:, :, 1]  # tau_pk / b = no-load speed, per world & joint
obs = env.obs()
over_steps = np.zeros(env.T); over_any = torch.zeros(N, dtype=torch.bool, device="cuda")
upright_over = 0; total_upright = 0; ratio_max = []
with torch.no_grad():
    for t in range(env.T - 1):
        obs, _, _, info = env.step(a(obs))
        qd = env.b.qvel[:, 6:8].abs()
        over = (qd > 1.1 * w0).any(1)
        over_steps[t] = over.float().mean().item()
        over_any |= over
        up = info["tilt"] < math.radians(15)
        upright_over += int((over & up).sum()); total_upright += int(up.sum())
        ratio_max.append((qd / w0).max().item())
r = dict(set=name, episodes=N, frac_episodes_with_overspeed=over_any.float().mean().item(),
         frac_steps_overspeed_overall=float(over_steps.mean()),
         frac_steps_overspeed_first_1s=float(over_steps[:50].mean()), frac_steps_overspeed_after_2s=float(over_steps[100:].mean()),
         frac_upright_steps_overspeed=upright_over / max(total_upright, 1), max_speed_over_noload=max(ratio_max),
         when_peak_step=int(np.argmax(over_steps)))
print(json.dumps(r, indent=1))
json.dump(r, open(f"{root}/eval/overspeed_{name}.json", "w"), indent=1)
