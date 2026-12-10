"""Render evaluation episodes (CPU full-hull reference model) to MP4, classified success / failure.

python render.py --root R --ckpt C --out videos/<run> --set robust_in_dist --tries 40 --keep 3
"""
import argparse, json, os, sys
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, torch, mujoco, imageio

p = argparse.ArgumentParser()
p.add_argument("--root", required=True); p.add_argument("--ckpt", required=True); p.add_argument("--out", required=True)
p.add_argument("--set", default="robust_in_dist"); p.add_argument("--tries", type=int, default=40)
p.add_argument("--keep", type=int, default=3); p.add_argument("--seed", type=int, default=50_000)
args = p.parse_args()
sys.path.insert(0, f"{args.root}/src")
from standup import config as C
from standup.env import StandupEnv
from standup.backend_cpu import CpuBackend
from standup.policy import Actor
from standup.success import episode_success

os.makedirs(args.out, exist_ok=True)
ck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
actor = Actor(); actor.load_state_dict(ck["actor"]); actor.eval()
kept = {"success": 0, "failure": 0}
index = []
for k in range(args.tries):
    if all(v >= args.keep for v in kept.values()):
        break
    env = StandupEnv(CpuBackend(f"{args.root}/model/rl/standup_c3_r3d_rl.xml", 1), C.HELDOUT[args.set],
                     f"{args.root}/model/rl/mass_properties.json", seed=args.seed + k, episode_s=C.EVAL_EPISODE_S)
    m, d = env.b.models[0], env.b.datas[0]
    r = mujoco.Renderer(m, 480, 640)
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING; cam.trackbodyid = 1
    cam.distance, cam.azimuth, cam.elevation = 0.55, 135, -20
    frames, obs, final = [], env.obs(), None
    with torch.no_grad():
        for t in range(env.T):
            obs, _, _, info = env.step(actor(obs))
            if "final" in info:
                final = info["final"]
                break
            r.update_scene(d, cam); frames.append(r.render())
    ok = bool(episode_success(final)[0])
    tag = "success" if ok else "failure"
    if kept[tag] >= args.keep:
        continue
    kept[tag] += 1
    fn = f"{args.out}/{args.set}_{tag}_{kept[tag]}_seed{args.seed + k}.mp4"
    imageio.mimwrite(fn, frames, fps=int(1 / C.CTRL_DT), quality=7)
    index.append(dict(file=os.path.basename(fn), success=ok, best_dwell_s=float(final["best_dwell"][0]) * C.CTRL_DT,
                      first_stable_s=float(final["first_up"][0]) * C.CTRL_DT, seed=args.seed + k))
    print(index[-1], flush=True)
json.dump(index, open(f"{args.out}/index_{args.set}.json", "w"), indent=1)
