"""Check src/standup/embedded.py against the firmware reference (robot/standup_robot/policy_format.py) and PyTorch."""
import sys, json, numpy as np, torch
root, ck = sys.argv[1], sys.argv[2]
sys.path.insert(0, f"{root}/src"); sys.path.insert(0, f"{root}/robot")
from standup.embedded import EmbeddedActor
from standup.policy import Actor
from standup_robot.export import layers_from_torch
from standup_robot.policy_format import MlpPolicy
from pathlib import Path
sd = torch.load(ck, map_location="cpu", weights_only=False)["actor"]
a = Actor(); a.load_state_dict(sd); a.eval()
ws, bs, ex = layers_from_torch(Path(ck), None)
obs = np.load(sys.argv[3]).astype(np.float32) if len(sys.argv) > 3 else \
    (sd["norm.mean"].numpy() + np.random.default_rng(1).standard_normal((512, 24)) * np.sqrt(sd["norm.var"].numpy()) * 1.5).astype(np.float32)
out = {}
for mode in ("f32", "q8"):
    ref = MlpPolicy(ws, bs, ex["obs_mean"], ex["obs_std"], [1.5707963] * 2, [0, 0], quantized=(mode == "q8"))
    r = np.stack([ref.infer(o) for o in obs])
    e = EmbeddedActor(sd, mode)(torch.tensor(obs)).numpy()
    with torch.no_grad():
        t = a(torch.tensor(obs)).clamp(-1, 1).numpy()
    out[mode] = dict(n=len(obs), max_err_vs_firmware_ref=float(np.abs(e - r).max()),
                     max_err_ref_vs_torch=float(np.abs(r - t).max()), mean_err_ref_vs_torch=float(np.abs(r - t).mean()))
print(json.dumps(out, indent=1))
