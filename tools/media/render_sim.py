#!/usr/bin/env python3
"""Offscreen MuJoCo renders of the training/evaluation environment and of the pretrained policy (CPU, evaluation only).

    .venv-sim/bin/python -I tools/media/render_sim.py --out docs/media/sim

Uses the CPU reference model (model/rl/standup_c3_r3d_rl.xml), the held-out sets of src/standup/config.py and the
deployed actor export/ft4_s0/actor_only.pt, exactly as src/evaluate.py does (deterministic mean action).
Writes 1600x1000 PNGs:
  start_nominal.png, start_on_side.png, start_upside_down.png : initial states (seed 10000 of each held-out set)
  recovery_strip.png : 6 frames of one upside_down episode (seed --strip-seed) at --strip-times seconds
  recovery_strip.json: seed, times, success and first-stable time of that episode
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
import torch
import mujoco
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from standup import config as C  # noqa: E402
from standup.env import StandupEnv  # noqa: E402
from standup.backend_cpu import CpuBackend  # noqa: E402
from standup.policy import Actor  # noqa: E402
from standup.success import episode_success  # noqa: E402

p = argparse.ArgumentParser()
p.add_argument("--out", required=True)
p.add_argument("--seed", type=int, default=10_000)
p.add_argument("--strip-seed", type=int, default=10_000)
p.add_argument("--strip-times", default="0,0.2,0.4,0.6,1.0,2.0")
a = p.parse_args()
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
W, H = 1600, 1000
XML = str(ROOT / "model/rl/standup_c3_r3d_rl.xml")
MASS = str(ROOT / "model/rl/mass_properties.json")


def make_env(setname, seed):
    return StandupEnv(CpuBackend(XML, 1), C.HELDOUT[setname], MASS, seed=seed, episode_s=C.EVAL_EPISODE_S)


_R = {}


def renderer(m):
    """One renderer per model. Visual-only styling for the release figures (physics untouched): the checker floor
    texture is lightened and pixels beyond the floor (depth at the far plane) are painted white."""
    if id(m) not in _R:
        tid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TEXTURE, "grid")
        if tid >= 0:
            adr, n = m.tex_adr[tid], m.tex_width[tid] * m.tex_height[tid] * m.tex_nchannel[tid]
            px = m.tex_data[adr:adr + n].astype(np.float32)
            m.tex_data[adr:adr + n] = (255 - (255 - px) * 0.18).astype(np.uint8)
        m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H, m.vis.global_.offheight)
        _R[id(m)] = (mujoco.Renderer(m, H, W), mujoco.Renderer(m, H, W))
    r, rd = _R[id(m)]
    rd.enable_depth_rendering()
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.azimuth, cam.elevation = 0.42, 135, -22
    return r, rd, cam


def shot(env):
    m, d = env.b.models[0], env.b.datas[0]
    mujoco.mj_forward(m, d)
    r, rd, cam = renderer(m)
    c = d.xpos[1]
    cam.lookat[:] = (c[0], c[1], 0.05)
    for _ in range(2):  # the first offscreen render of a new context can come back empty
        r.update_scene(d, cam)
        img = r.render().copy()
        rd.update_scene(d, cam)
        depth = rd.render()
    img[depth >= depth.max() * 0.999] = 255
    return img


FONT = None
for f in ("/System/Library/Fonts/Helvetica.ttc", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
    if os.path.exists(f):
        FONT = f
        break


def label(img, text):
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)
    font = ImageFont.truetype(FONT, 36) if FONT else ImageFont.load_default()
    dr.rectangle([0, 0, W, 64], fill=(255, 255, 255))
    dr.text((24, 12), text, fill=(30, 30, 30), font=font)
    return im


for setname in ("nominal", "on_side", "upside_down"):
    env = make_env(setname, a.seed)
    label(shot(env), f"Start state: held-out set '{setname}', seed {a.seed} (CPU reference model)").save(out / f"start_{setname}.png")
    print("wrote", out / f"start_{setname}.png")

ck = torch.load(ROOT / "export/ft4_s0/actor_only.pt", map_location="cpu", weights_only=False)
actor = Actor()
actor.load_state_dict(ck["actor"])
actor.eval()
times = [float(x) for x in a.strip_times.split(",")]
steps = {int(round(t / C.CTRL_DT)): t for t in times}
env = make_env("upside_down", a.strip_seed)
m, d = env.b.models[0], env.b.datas[0]
frames = {}
obs, final = env.obs(), None
if 0 in steps:
    frames[0] = shot(env)
with torch.no_grad():
    for k in range(1, env.T + 1):
        obs, _, _, info = env.step(actor(obs))
        if "final" in info:
            final = info["final"]
            break
        if k in steps:
            frames[k] = shot(env)
tiles = []
for k in sorted(frames):
    im = Image.fromarray(frames[k]).resize((W // 2, H // 2), Image.LANCZOS)
    dr = ImageDraw.Draw(im)
    font = ImageFont.truetype(FONT, 30) if FONT else ImageFont.load_default()
    dr.rectangle([0, 0, 200, 46], fill=(255, 255, 255))
    dr.text((14, 7), f"t = {steps[k]:.1f} s", fill=(30, 30, 30), font=font)
    tiles.append(im)
cols = 3
rows = (len(tiles) + cols - 1) // cols
strip = Image.new("RGB", (cols * W // 2, rows * H // 2), (255, 255, 255))
for i, im in enumerate(tiles):
    strip.paste(im, ((i % cols) * W // 2, (i // cols) * H // 2))
strip.save(out / "recovery_strip.png")
ok = bool(episode_success(final)[0]) if final is not None else None
meta = dict(set="upside_down", seed=a.strip_seed, policy="export/ft4_s0/actor_only.pt", times_s=times, success=ok,
            first_stable_s=float(final["first_up"][0]) * C.CTRL_DT if final is not None else None)
(out / "recovery_strip.json").write_text(json.dumps(meta, indent=1))
print("wrote", out / "recovery_strip.png", meta)
