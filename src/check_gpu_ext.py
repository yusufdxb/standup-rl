"""Cross-check of the GPU env extensions against the CPU study: frozen policy, extension conditions on GPU.
python -I check_gpu_ext.py <root> <ckpt> [n]"""
import sys, torch
root, ck = sys.argv[1], sys.argv[2]; n = int(sys.argv[3]) if len(sys.argv) > 3 else 1000
sys.path.insert(0, f"{root}/src")
from standup import config as C
from standup.config import Ranges, ROBUST
from standup.env import StandupEnv
from standup.backend_gpu import GpuBackend
from standup.policy import Actor
from standup.success import episode_success
base = {**ROBUST.__dict__, "push_force": (0.0, 0.0), "push_prob": 0.0, "fw_obs": True, "settle_prob": 1.0,
        "arm_hold_prob": 1.0, "max_rate": (20.0, 20.0)}
sets = {"fw_path": {}, "backlash_2deg": {"backlash_deg": (2.0, 2.0)}, "backlash_4deg": {"backlash_deg": (4.0, 4.0)},
        "travel_75": {"travel_deg": (75.0, 75.0)}, "travel_65": {"travel_deg": (65.0, 65.0)},
        "gearfric_0p04": {"frictionloss": (0.04, 0.04)}, "cable_0p2": {"cable_n": (0.2, 0.2), "cable_prob": 1.0},
        "robust2_full": {**C.ROBUST2.__dict__}}
a = Actor().cuda(); a.load_state_dict(torch.load(ck, weights_only=False)["actor"]); a.eval()
b = GpuBackend(f"{root}/model/rl/standup_c3_r3d_train.xml", n)
for si, (nm, kw) in enumerate(sets.items()):
    env = StandupEnv(b, Ranges(**{**base, **kw}), f"{root}/model/rl/mass_properties.json", seed=70_000 + si,
                     episode_s=C.EVAL_EPISODE_S)
    obs = env.obs(); fin = None
    with torch.no_grad():
        for t in range(env.T):
            obs, r, d, info = env.step(a(obs))
            if "final" in info: fin = info["final"]
    print(f"{nm:16s} succ {episode_success(fin).float().mean().item()*100:5.1f}%  nonfinite {int(fin['bad'].sum())}")
