"""Check the SPOL exporter against the training Actor (src/standup/policy.py) with PyTorch.

    python robot/scripts/check_export_vs_torch.py [--ckpt runs/x/best.pt]
Without --ckpt a randomly initialised Actor with a synthetic RunningNorm is used.
Prints max |torch - embedded mirror| for float and Q8 exports over 2000 observations.
"""
import argparse
import sys
import tempfile
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "robot")]
from standup.policy import Actor  # noqa: E402

from standup_robot.export import main as export_main  # noqa: E402
from standup_robot.policy_format import read  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--ckpt")
a = ap.parse_args()
tmp = Path(tempfile.mkdtemp(dir=ROOT / "robot"))
if a.ckpt:
    ck = Path(a.ckpt)
    actor = Actor()
    actor.load_state_dict(torch.load(ck, map_location="cpu", weights_only=False)["actor"])
else:
    torch.manual_seed(0)
    actor = Actor()
    for m in actor.net:
        if isinstance(m, torch.nn.Linear):
            torch.nn.init.normal_(m.weight, 0, 0.3)
    actor.norm.mean.copy_(torch.randn(24) * 0.3)
    actor.norm.var.copy_(torch.rand(24) * 2 + 0.1)
    ck = tmp / "ckpt.pt"
    torch.save({"actor": actor.state_dict()}, ck)
actor.eval()
mean = actor.norm.mean.numpy()
sd = np.sqrt(actor.norm.var.numpy() + 1e-6)
obs = (mean + np.random.default_rng(1).standard_normal((2000, 24)) * sd * 1.5).astype(np.float32)
with torch.no_grad():
    ref = actor(torch.from_numpy(obs)).clamp(-1, 1).numpy()
for q8 in (False, True):
    out = tmp / f"p_{int(q8)}.spol"
    export_main([str(ck), "-o", str(out)] + (["--q8"] if q8 else []))
    p, _, _ = read(out.read_bytes())
    emb = np.stack([p.infer(o) for o in obs])
    print(f"{'Q8 ' if q8 else 'F32'} max|torch - embedded| = {np.abs(emb - ref).max():.3g}  "
          f"(mean {np.abs(emb - ref).mean():.3g}) over {len(obs)} obs")
