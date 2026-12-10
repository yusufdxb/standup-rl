import sys, torch
root, ck = sys.argv[1], sys.argv[2]
sys.path.insert(0, f"{root}/src")
from standup import config as C
from standup.config import Ranges, ROBUST
from standup.env import StandupEnv
from standup.backend_gpu import GpuBackend
from standup.policy import Actor
from standup.success import episode_success
a = Actor().cuda(); a.load_state_dict(torch.load(ck, weights_only=False)["actor"]); a.eval()
b = GpuBackend(f"{root}/model/rl/standup_c3_r3d_train.xml", 500)
base = {**ROBUST.__dict__, "push_force": (0.0, 0.0), "push_prob": 0.0, "fw_obs": True}
for nm, kw in (("bl_0.01", {"backlash_deg": (0.01, 0.01)}), ("bl_0.3", {"backlash_deg": (0.3, 0.3)}),
               ("bl_1", {"backlash_deg": (1.0, 1.0)}), ("travel81", {"travel_deg": (81.25, 90.0)}),
               ("rate16", {"max_rate": (16.5, 20.0)}), ("nominal_bl_1", None)):
    rg = Ranges(backlash_deg=(1.0, 1.0)) if kw is None else Ranges(**{**base, **kw})
    env = StandupEnv(b, rg, f"{root}/model/rl/mass_properties.json", seed=9, episode_s=C.EVAL_EPISODE_S)
    obs = env.obs(); fin = None
    with torch.no_grad():
        for t in range(env.T):
            obs, r, d, info = env.step(a(obs))
            if "final" in info: fin = info["final"]
    print(f"{nm:14s} succ {episode_success(fin).float().mean().item()*100:5.1f}%")
