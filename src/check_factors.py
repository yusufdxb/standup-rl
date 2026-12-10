"""Per-factor GPU screening of a checkpoint against the ROBUST2 extensions (one factor at a time on ROBUST, no push).
python -I check_factors.py <root> <ckpt> [n]"""
import sys, torch
root, ck = sys.argv[1], sys.argv[2]; n = int(sys.argv[3]) if len(sys.argv) > 3 else 1000
sys.path.insert(0, f"{root}/src")
from standup import config as C
from standup.config import Ranges, ROBUST, ROBUST2
from standup.env import StandupEnv
from standup.backend_gpu import GpuBackend
from standup.policy import Actor
from standup.success import episode_success
R2 = ROBUST2.__dict__
base = {**ROBUST.__dict__, "push_force": (0.0, 0.0), "push_prob": 0.0, "fw_obs": True}
sets = {"fw_obs_only": {}, "frictionloss": {"frictionloss": R2["frictionloss"]}, "travel": {"travel_deg": R2["travel_deg"]},
        "rate": {"max_rate": R2["max_rate"]}, "hold": {"arm_hold_prob": 1.0}, "settle": {"settle_prob": 1.0},
        "backlash": {"backlash_deg": R2["backlash_deg"]}, "extra_damp": {"extra_damp": R2["extra_damp"]},
        "cable": {"cable_n": R2["cable_n"], "cable_prob": 1.0}, "robust2": dict(R2)}
a = Actor().cuda(); a.load_state_dict(torch.load(ck, weights_only=False)["actor"]); a.eval()
b = GpuBackend(f"{root}/model/rl/standup_c3_r3d_train.xml", n)
for si, (nm, kw) in enumerate(sets.items()):
    env = StandupEnv(b, Ranges(**{**base, **kw}), f"{root}/model/rl/mass_properties.json", seed=71_000 + si,
                     episode_s=C.EVAL_EPISODE_S)
    obs = env.obs(); fin = None
    with torch.no_grad():
        for t in range(env.T):
            obs, r, d, info = env.step(a(obs))
            if "final" in info: fin = info["final"]
    f = fin
    print(f"{nm:14s} succ {episode_success(f).float().mean().item()*100:5.1f}%  best_dwell {f['best_dwell'].float().mean().item()*0.02:5.2f}s "
          f"first_up_med {f['first_up'][f['first_up']>=0].float().median().item()*0.02 if (f['first_up']>=0).any() else -1:.2f}s")
