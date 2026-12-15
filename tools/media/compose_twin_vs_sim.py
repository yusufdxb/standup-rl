#!/usr/bin/env python3
"""Side-by-side composite: twin replay pane (left) vs closed-loop MuJoCo sim (right), shared clock from policy start.

    .venv-sim/bin/python -I tools/media/compose_twin_vs_sim.py --twin-frames work/twin_frames --twin-fps 30 --t0 0.764 --twin-tilt work/twin_tilt.json \
        --sim-frames work/sim_frames --out work/composite --fps 15 --secs 4.4 --lead 0.5 --hold 1.0

twin frame index = round((t0 + t) * twin_fps) (export_video.py frames start at trial t = 0, speed 1);
sim frame index = round(t / 0.02). 'upright' badge when that side's tilt < 15 deg.
"""
import argparse, json, os
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

p = argparse.ArgumentParser()
p.add_argument("--twin-frames", required=True); p.add_argument("--twin-fps", type=float, default=30)
p.add_argument("--t0", type=float, required=True); p.add_argument("--twin-tilt", required=True)
p.add_argument("--sim-frames", required=True); p.add_argument("--out", required=True)
p.add_argument("--fps", type=float, default=15); p.add_argument("--secs", type=float, default=4.4)
p.add_argument("--lead", type=float, default=0.5); p.add_argument("--hold", type=float, default=1.0)
p.add_argument("--crop", type=int, nargs=4, default=[30, 240, 600, 504], help="x y w h in the 660x992 pane")
p.add_argument("--half", type=int, nargs=2, default=[500, 420], help="output size of each half")
a = p.parse_args()
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
for f in out.glob("c*.png"):
    f.unlink()
FONT = next(f for f in ("/System/Library/Fonts/Helvetica.ttc", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
            if os.path.exists(f))
F_T, F_S, F_C, F_B = (ImageFont.truetype(FONT, s) for s in (22, 15, 20, 15))
tw = json.loads(Path(a.twin_tilt).read_text()); tw_t, tw_tilt = np.array(tw["t"]), np.array(tw["tilt"])
sim = json.loads((Path(a.sim_frames) / "sim_track.json").read_text())["track"]
x, y, cw, ch = a.crop
w, h = a.half
TOP, BOT, GAP = 64, 40, 4
W, H = 2 * w + GAP, TOP + h + BOT
INK, SUB, BG = (30, 30, 30), (95, 95, 95), (255, 255, 255)


def badge(dr, x0, text, col):
    tw_ = dr.textlength(text, font=F_B)
    dr.rounded_rectangle([x0 - tw_ - 20, TOP + 10, x0 - 8, TOP + 34], 6, fill=col)
    dr.text((x0 - tw_ - 14, TOP + 13), text, fill=(255, 255, 255), font=F_B)


ts = [0.0] * int(round(a.lead * a.fps)) + [k / a.fps for k in range(int(a.secs * a.fps) + 1)]
ts += [ts[-1]] * int(round(a.hold * a.fps))
for n, t in enumerate(ts):
    ti = Image.open(Path(a.twin_frames) / f"f{int(round((a.t0 + t) * a.twin_fps)):05d}.png").convert("RGB")
    k = min(int(round(t / 0.02)), len(sim) - 1)
    si = Image.open(Path(a.sim_frames) / f"f{k:05d}.png").convert("RGB")
    im = Image.new("RGB", (W, H), BG)
    fit = lambda i: i.crop((x, y, x + cw, y + ch)).resize((w, h), Image.LANCZOS)
    im.paste(fit(ti), (0, TOP)); im.paste(fit(si), (w + GAP, TOP))
    dr = ImageDraw.Draw(im)
    dr.rectangle([w, TOP, w + GAP - 1, TOP + h], fill=(200, 204, 210))
    for x0, title, sub in ((0, "Real robot", "digital-twin replay of recorded telemetry"),
                           (w + GAP, "Simulation", "MuJoCo, same policy, same start pose")):
        dr.text((x0 + 16, 8), title, fill=INK, font=F_T); dr.text((x0 + 16, 38), sub, fill=SUB, font=F_S)
    real_tilt = float(np.interp(a.t0 + t, tw_t, tw_tilt)); sim_tilt = sim[k]["tilt"]
    for x0, tl in ((w, real_tilt), (W, sim_tilt)):
        if t > 0 and tl < 15:
            badge(dr, x0, "upright", (22, 140, 70))
        elif t > 0:
            badge(dr, x0, f"tilt {tl:.0f} deg", (110, 116, 126))
    clock = f"t = {t:.2f} s"
    dr.text(((W - dr.textlength(clock, font=F_C)) / 2, TOP + h + 9), clock, fill=INK, font=F_C)
    dr.text((16, TOP + h + 13), "t = 0: policy start", fill=SUB, font=F_S)
    im.save(out / f"c{n:05d}.png")
print(f"{len(ts)} frames {W}x{H} at {a.fps} fps")
