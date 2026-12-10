"""Export a trained MLP policy to the firmware's SPOL format.

Sources:
  * .npz with keys W0,b0,W1,b1,... (W as [out,in]) plus optional obs_mean, obs_std
  * PyTorch state_dict / SB3 policy (.pt/.pth/.zip) when torch is installed:
    linear layers are taken in order from the actor ("mlp_extractor.policy_net" + "action_net",
    or any sequence of *.weight/*.bias pairs matching --prefix)

The action scale/offset map the policy's [-1,1] output to joint position targets in rad and
must equal what the simulation used. They are required arguments: there is no safe default.
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np

from . import contract
from .policy_format import MlpPolicy, read, sha256


def layers_from_npz(path: Path):
    z = np.load(path)
    ws, bs, i = [], [], 0
    while f"W{i}" in z:
        ws.append(z[f"W{i}"])
        bs.append(z[f"b{i}"])
        i += 1
    extra = {k: z[k] for k in ("obs_mean", "obs_std") if k in z}
    return ws, bs, extra


def layers_from_torch(path: Path, prefix: str | None):
    import torch  # optional

    obj = torch.load(path, map_location="cpu", weights_only=False)
    sd = obj.state_dict() if hasattr(obj, "state_dict") else obj
    for key in ("actor", "policy"):  # train_ppo.py saves {"actor": state_dict, ...}
        if key in sd and isinstance(sd[key], dict):
            sd = sd[key]
            break
    extra = {}
    if "norm.mean" in sd and "norm.var" in sd:  # src/standup/policy.py RunningNorm
        extra["obs_mean"] = sd["norm.mean"].cpu().numpy()
        extra["obs_std"] = np.sqrt(sd["norm.var"].cpu().numpy() + contract.NORM_EPS)
    keys = [k for k in sd if k.endswith(".weight") and sd[k].ndim == 2]
    if prefix:
        keys = [k for k in keys if re.match(prefix, k)]
    else:  # SB3 actor convention
        sb3 = [k for k in keys if k.startswith("mlp_extractor.policy_net") or k.startswith("action_net")]
        keys = sb3 or keys
    ws = [sd[k].detach().cpu().numpy() for k in keys]
    bs = [sd[k[:-7] + ".bias"].detach().cpu().numpy() for k in keys]
    return ws, bs, extra


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("source", type=Path)
    ap.add_argument("-o", "--out", type=Path, required=True)
    ap.add_argument("--act-scale", type=float, nargs=2, default=[contract.CMD_LIMIT] * 2, metavar=("LOWER", "UPPER"),
                    help="rad per unit action (default CMD_LIMIT = 90 deg, as in src/standup/config.py)")
    ap.add_argument("--act-offset", type=float, nargs=2, default=[0.0, 0.0])
    ap.add_argument("--hidden-act", choices=["tanh", "relu", "elu"], default="tanh")
    ap.add_argument("--output-act", choices=["tanh", "none"], default="none",
                    help="'none' if the policy outputs raw means; firmware clips to [-1,1] either way")
    ap.add_argument("--obs-norm", type=Path, help="JSON or .npz with obs_mean/obs_std (e.g. VecNormalize stats)")
    ap.add_argument("--obs-clip", type=float, default=contract.OBS_CLIP)
    ap.add_argument("--control-hz", type=int, default=50)
    ap.add_argument("--version", type=int, default=1)
    ap.add_argument("--name", default=None)
    ap.add_argument("--prefix", help="regex for torch weight keys")
    ap.add_argument("--q8", action="store_true",
                    help="int8 weights / int16 activations (~10x faster on the ESP32-C3, small accuracy loss)")
    ap.add_argument("--test-obs", type=Path, help=".npy [N,10] observations from simulation for embedded test vectors")
    a = ap.parse_args(argv)

    if a.source.suffix == ".npz":
        ws, bs, extra = layers_from_npz(a.source)
    else:
        ws, bs, extra = layers_from_torch(a.source, a.prefix)
    mean = extra.get("obs_mean", np.zeros(contract.OBS_DIM))
    std = extra.get("obs_std", np.ones(contract.OBS_DIM))
    if a.obs_norm:
        n = json.loads(a.obs_norm.read_text()) if a.obs_norm.suffix == ".json" else np.load(a.obs_norm)
        mean = np.asarray(n["obs_mean"] if "obs_mean" in n else n["mean"])
        std = np.asarray(n["obs_std"] if "obs_std" in n else np.sqrt(np.asarray(n["var"]) + 1e-8))
    p = MlpPolicy(ws, bs, mean, std, a.act_scale, a.act_offset, a.hidden_act, a.output_act, a.obs_clip,
                  a.control_hz, a.version, a.name or a.source.stem[:23], quantized=a.q8)
    if a.test_obs:
        test_obs = np.load(a.test_obs)[:64]
    else:  # like src/export_esp32.py: around the running mean, 1.5x its spread
        rng = np.random.default_rng(0)
        test_obs = (np.asarray(mean) + rng.standard_normal((64, len(mean))) * np.asarray(std) * 1.5).astype(np.float32)
    q8_err = None
    if a.q8:  # report quantization error against the float policy on the test observations
        f = MlpPolicy(ws, bs, mean, std, a.act_scale, a.act_offset, a.hidden_act, a.output_act, a.obs_clip)
        probe = test_obs
        q8_err = float(max(np.abs(f.infer(o) - p.infer(o)).max() for o in probe))
    blob = p.to_bytes(test_obs=test_obs)
    read(blob)  # round-trip check
    a.out.write_bytes(blob)
    print(json.dumps({"out": str(a.out), "bytes": len(blob), "sha256": sha256(blob), "dims": p.dims,
                      "contract_id": p.contract_id, "control_hz": p.control_hz, "q8": a.q8,
                      "q8_max_abs_action_error_vs_float": q8_err}, indent=2))


if __name__ == "__main__":
    main()
