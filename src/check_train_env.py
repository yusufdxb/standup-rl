"""Debug: frozen policy in the training configuration (stochastic actions, 15 s episodes) for ROBUST vs ROBUST2@scale."""
import sys, torch
root, ck = sys.argv[1], sys.argv[2]
sys.path.insert(0, f"{root}/src")
from standup import config as C
from standup.env import StandupEnv
from standup.backend_gpu import GpuBackend
from standup.policy import Actor
from standup.success import episode_success
a = Actor().cuda(); a.load_state_dict(torch.load(ck, weights_only=False)["actor"]); a.eval()
b = GpuBackend(f"{root}/model/rl/standup_c3_r3d_train.xml", 1000)
for nm, rg, sc, stoch in (("robust_det", C.ROBUST, 1, 0), ("robust_stoch", C.ROBUST, 1, 1), ("r2_s0_det", C.ROBUST2, 0.0, 0),
                          ("r2_s0_stoch", C.ROBUST2, 0.0, 1), ("r2_s0.35_det", C.ROBUST2, 0.35, 0)):
    env = StandupEnv(b, rg, f"{root}/model/rl/mass_properties.json", seed=5, episode_s=C.TRAIN_EPISODE_S)
    env.ext_scale = sc; env.reset(torch.arange(1000, device="cuda"))
    obs = env.obs(); fin = None
    with torch.no_grad():
        for t in range(env.T):
            mu = a(obs); act = mu + a.log_std.exp() * torch.randn_like(mu) if stoch else mu
            obs, r, d, info = env.step(act)
            if "final" in info: fin = info["final"]
    print(f"{nm:14s} succ {episode_success(fin).float().mean().item()*100:5.1f}% best_dwell {fin['best_dwell'].float().mean().item()*0.02:.2f}")
