#!/usr/bin/env python3
"""Training milestones from the recorded benchmark summaries (no curve reconstruction).

    .venv-sim/bin/python -I tools/media/training_milestones.py docs/media/sim/training_milestones.png

Source: baseline/frozen_20261205/bench/learning_robust_s0.json and learning_nominal_s0.json, which store, per run,
the environment steps at which the rolling training success first reached 50/80/90/95% and the final success.
Full learning curves (TensorBoard logs) are not in the repository, so only these milestones are plotted.
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
B = ROOT / "baseline/frozen_20261205/bench"
runs = {}
for f in ("learning_nominal_s0.json", "learning_robust_s0.json"):
    runs.update(json.loads((B / f).read_text()))
names = sorted(runs, key=lambda n: (not n.startswith("robust"), n))
TH = [("to_50pct", "50%"), ("to_80pct", "80%"), ("to_90pct", "90%"), ("to_95pct", "95%")]
COL = ["#c6dbef", "#6baed6", "#2171b5", "#08306b"]  # one hue, light to dark = lower to higher threshold
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11})
fig, ax = plt.subplots(figsize=(8, 5), dpi=200)
fig.patch.set_facecolor("white")
for y, n in enumerate(names):
    r = runs[n]
    xs = [r[k]["steps_M"] if r.get(k) else None for k, _ in TH]
    pts = [x for x in xs if x is not None]
    ax.plot([0, max(pts)], [y, y], color="#d9d9d9", lw=2, zorder=1)
    for (k, lab), x, c in zip(TH, xs, COL):
        if x is not None:
            ax.scatter(x, y, s=70, color=c, edgecolor="white", linewidth=2, zorder=3, label=lab if y == 0 else None)
    ax.text(max(pts) + 0.6, y, f"final {r['final_success'] * 100:.1f}% at {r['steps'] / 1e6:.0f} M steps", va="center", fontsize=9, color="#444444")
ax.set_yticks(range(len(names)), names)
ax.invert_yaxis()
ax.set_xlabel("environment steps (millions) at which training success first reached the threshold")
ax.set_xlim(0, None)
ax.grid(axis="x", color="#eeeeee")
for s in ("top", "right", "left"):
    ax.spines[s].set_visible(False)
ax.legend(title="success threshold", frameon=False, loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=4)
ax.set_title("Training milestones per run (first campaign, 2048 envs, GPU)", loc="left", fontsize=12)
fig.tight_layout()
out = Path(sys.argv[1])
out.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(out, facecolor="white", bbox_inches="tight", pad_inches=0.2)
print("wrote", out)
