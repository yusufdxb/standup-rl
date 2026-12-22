"""Regenerate the comparison tables and figures from the committed result files.

    python src/baseline/report.py            # writes results/TABLES.md and docs/figures/fig9*.png, fig10*.png
    python src/baseline/report.py --check    # exit 1 if results/TABLES.md does not match the result files
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "results"
ARMS = ("none", "half", "full")
pct = lambda x: f"{100 * x:.1f}"


def load(p):
    return json.loads((RES / p).read_text())


def ci(d, scale=1.0, nd=1):
    return f"{d['diff'] * scale:+.{nd}f} [{d['ci95'][0] * scale:+.{nd}f}, {d['ci95'][1] * scale:+.{nd}f}]"


def verdict(d):
    lo, hi = d["ci95"]
    return "script better" if lo > 0 else "policy better" if hi < 0 else "matches (within 2 points)" if lo > -0.02 else "inconclusive"


def baseline_tables(r):
    n = r["episodes_per_condition"]
    L = [f"## Policy vs scripted controller (simulated, held-out seeds from {r['seed']}, n = {n} paired episodes per row)", "",
         "Differences are scripted minus policy with paired 95% intervals. Verdicts apply the protocol's rule to each row; "
         "only `varied` is the pre-registered primary test.", "",
         "| Condition | Recovered, policy % | scripted % | difference, points | only policy / only script | verdict |",
         "|---|---|---|---|---|---|"]
    for k, c in r["conditions"].items():
        p, s = c["controllers"]["policy"], c["controllers"]["scripted"]
        d = c["paired"]["scripted - policy"]["recovered"]
        L.append(f"| {k} | {pct(p['recovered']['rate'])} | {pct(s['recovered']['rate'])} | {ci(d, 100)} | "
                 f"{d['only_first']} / {d['only_second']} | {verdict(d)} |")
    L += ["", "| Condition | Stood within 6 s, policy % | scripted % | difference, points | latch time median s, policy / scripted | "
          "mean latch time difference, s (20 s if never) | effort to latch, mean, policy / scripted | effort difference | refell %, policy / scripted |",
          "|---|---|---|---|---|---|---|---|---|"]
    for k, c in r["conditions"].items():
        p, s, d = c["controllers"]["policy"], c["controllers"]["scripted"], c["paired"]["scripted - policy"]
        L.append(f"| {k} | {pct(p['stood_6s']['rate'])} | {pct(s['stood_6s']['rate'])} | {ci(d['stood_6s'], 100)} | "
                 f"{p['t_latch_s']['median']:.2f} / {s['t_latch_s']['median']:.2f} | {ci(d['t_latch_s'], 1, 2)} | "
                 f"{p['effort_to_latch']['mean']:.2f} / {s['effort_to_latch']['mean']:.2f} | {ci(d['effort_to_latch'], 1, 2)} | "
                 f"{pct(p['refell']['rate'])} / {pct(s['refell']['rate'])} |")
    return L


def face_tables(r):
    """Descriptive (protocol amendment 4): results by the body axis that points up at the start."""
    import numpy as np
    ep, rng, W = np.load(RES / "baseline/heldout_episodes.npz"), np.random.default_rng(0), ("+X", "-X", "+Y", "-Y")
    L = ["## By start face", "",
         "**Registered average (primary)**: starts as they occur in the condition. **Balanced average (secondary, added after the results were "
         "seen)**: the four resting faces weighted equally, upright starts left out; paired bootstrap within each face, 10,000 resamples.", "",
         "| Condition | Start face (axis up) | share of starts % | n | policy recovered % | scripted % | difference, points |", "|---|---|---|---|---|---|---|"]
    for k in ("varied", "varied_calib_com", "varied_dropped", "nominal", "latency_10ms", "latency_40ms"):
        c = r["conditions"][k]; f = c["by_start_face"]
        for name, v in f.items():
            L.append(f"| {k} | {name} | {pct(v['n'] / c['n'])} | {v['n']} | {pct(v['policy']['recovered'])} | {pct(v['scripted']['recovered'])} | "
                     f"{ci(v['scripted - policy'], 100)} |")
        P, S, F = (ep[f"{k}/{w}"] for w in ("policy/recovered", "scripted/recovered", "policy/start_face"))
        boot = np.mean([(lambda d: d[rng.integers(0, len(d), (10_000, len(d)))].mean(1))((S - P)[F == i]) for i in range(4)], 0)
        p, s = (np.mean([f[x][w]["recovered"] for x in W]) for w in ("policy", "scripted"))
        lo, hi = np.percentile(boot, [2.5, 97.5])
        o = c["controllers"]
        L.append(f"| {k} | **registered average** | 100.0 | {c['n']} | {pct(o['policy']['recovered']['rate'])} | {pct(o['scripted']['recovered']['rate'])} | "
                 f"{ci(c['paired']['scripted - policy']['recovered'], 100)} |")
        L.append(f"| {k} | balanced average (secondary) | | {sum(f[x]['n'] for x in W)} | {pct(p)} | {pct(s)} | {100 * (s - p):+.1f} [{100 * lo:+.1f}, {100 * hi:+.1f}] |")
    return L


def delay_table(r):
    L = ["## Sensitivity to actuator delay", "",
         "Nominal parameters except the command latency. The robot's logs fit more than 35 ms (first motion on the third control step in 10 of 10 trials); the simulator clamps latency at 40 ms, so the upper end is untested.", "",
         "| Latency | policy recovered % | scripted % | difference, points | stood within 6 s, difference | mean latch time difference, s |", "|---|---|---|---|---|---|"]
    for ms, k in ((10, "latency_10ms"), (20, "nominal"), (40, "latency_40ms")):
        c = r["conditions"][k]; o, d = c["controllers"], c["paired"]["scripted - policy"]
        L.append(f"| {ms} ms | {pct(o['policy']['recovered']['rate'])} | {pct(o['scripted']['recovered']['rate'])} | {ci(d['recovered'], 100)} | "
                 f"{ci(d['stood_6s'], 100)} | {ci(d['t_latch_s'], 1, 2)} |")
    return L


def trained(run):
    """The protocol's convergence rule: at least 90% and less than 2 points gained over the last 5 M steps."""
    c = run["curve"]
    past = [x for x in c if x["steps"] <= c[-1]["steps"] - 5e6][-1]
    return c[-1]["train_success"], c[-1]["train_success"] - past["train_success"]


def ablation_tables(r, runs):
    L = [f"## Domain-randomization ablation (simulated, n = {r['episodes_per_condition']} episodes per cell, 3 training seeds per arm)", "",
         "| Arm | Seed | Steps, M | Final success in own training distribution % | gain over last 5 M steps, points | meets the convergence rule |",
         "|---|---|---|---|---|---|"]
    for a in ARMS:
        for s in (1, 2, 3):
            x = runs[f"{a}_s{s}"]; f, g = trained(x)
            L.append(f"| {a} | {s} | {x['steps'] / 1e6:.1f} | {pct(f)} | {100 * g:+.1f} | {'yes' if f >= 0.9 and g < 0.02 else 'no'} |")
    L += ["", "Recovered %, mean over training seeds (each seed in brackets):", "",
          "| Condition | " + " | ".join(ARMS) + " |", "|---|---|---|---|"]
    for k, c in r["conditions"].items():
        cell = []
        for a in ARMS:
            v = [c["controllers"][f"{a}_s{s}"]["recovered"]["rate"] for s in (1, 2, 3)]
            cell.append(f"{pct(sum(v) / 3)} ({', '.join(pct(x) for x in v)})")
        L.append(f"| {k} | " + " | ".join(cell) + " |")
    return L


def posthoc_table(ph):
    c = ph["conditions"]["latency_10ms"]["controllers"]
    L = ["## Post hoc ablation cell: 10 ms latency", "",
         f"Run after the independent review of these results asked for it; not in the registered list. n = {ph['episodes_per_condition']} held-out episodes per policy.", "",
         "| Arm | recovered %, mean (seeds) |", "|---|---|"]
    for a in ARMS:
        v = [c[f"{a}_s{s}"]["recovered"]["rate"] for s in (1, 2, 3)]
        L.append(f"| {a} | {pct(sum(v) / 3)} ({', '.join(pct(x) for x in v)}) |")
    return L


def retrained_table():
    """Exploratory: the ablation policies saw the same first 500 worlds of each condition as the deployed policy and the script."""
    import numpy as np
    h = np.load(RES / "baseline/heldout_episodes.npz")
    q = dict(np.load(RES / "ablation/heldout_episodes.npz")) | dict(np.load(RES / "ablation/posthoc_latency10_episodes.npz"))
    sys.path[:0] = [str(ROOT / "src/baseline")]
    from compare_controllers import paired_binary
    conds = list(dict.fromkeys(k.split("/")[0] for k in q))
    L = ["## Retrained policies against the script and the deployed policy (exploratory, not pre-registered)", "",
         "Recovered, retrained minus the other controller, points, paired 95% intervals, on the 500 worlds common to both runs. `latency_10ms` is post hoc."]
    for arm in ("full", "none"):
        for other, name in (("scripted", "script"), ("policy", "deployed policy")):
            L += ["", f"**Arm `{arm}` minus {name}:**", "", "| Condition | seed 1 | seed 2 | seed 3 |", "|---|---|---|---|"]
            for k in conds:
                row = []
                for s in (1, 2, 3):
                    x = q[f"{k}/{arm}_s{s}/recovered"]
                    assert (q[f"{k}/{arm}_s{s}/start_face"] == h[f"{k}/policy/start_face"][:len(x)]).all()
                    row.append(ci(paired_binary(h[f"{k}/{other}/recovered"][:len(x)], x), 100))
                L.append(f"| {k} | " + " | ".join(row) + " |")
    return L


def figures(b, a, runs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = ROOT / "docs/figures"
    names = list(b["conditions"])[::-1]
    fig, ax = plt.subplots(1, 2, figsize=(11, 7.5), sharey=True)
    for x, key, title, sc in ((ax[0], "recovered", "Recovered, scripted minus policy (points)", 100),
                              (ax[1], "t_latch_s", "Mean time to standing latch, scripted minus policy (s)", 1)):
        for i, k in enumerate(names):
            d = b["conditions"][k]["paired"]["scripted - policy"][key]
            x.plot([c * sc for c in d["ci95"]], [i, i], color="0.45", lw=1.5)
            x.plot(d["diff"] * sc, i, "o", color="tab:red" if k == "varied" else "tab:blue", ms=5)
        x.axvline(0, color="k", lw=0.8); x.set_xlabel(title); x.grid(axis="x", alpha=0.3)
    ax[0].set_yticks(range(len(names)), names, fontsize=8)
    fig.suptitle(f"Simulation, held-out seeds, n = {b['episodes_per_condition']} paired episodes per condition, 95% intervals "
                 "(red: primary condition)", fontsize=10)
    fig.tight_layout(); fig.savefig(out / "fig9_baseline_comparison.png", dpi=130, metadata={"Software": None}); plt.close(fig)
    if not a:
        return
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    col = dict(none="tab:orange", half="tab:green", full="tab:blue")
    for r in runs.values():
        ax[0].plot([c["steps"] / 1e6 for c in r["curve"]], [100 * c["train_success"] for c in r["curve"]],
                   color=col[r["arm"]], lw=1.1, label=r["arm"] if r["seed"] == 1 else None)
    ax[0].set_xlabel("control steps (M)"); ax[0].set_ylabel("success in own training distribution (%)"); ax[0].legend(title="arm")
    ks = list(a["conditions"])
    for j, arm in enumerate(ARMS):
        for s in (1, 2, 3):
            ax[1].plot([i + 0.22 * (j - 1) for i in range(len(ks))],
                       [100 * a["conditions"][k]["controllers"][f"{arm}_s{s}"]["recovered"]["rate"] for k in ks], ".", color=col[arm])
    ax[1].set_xticks(range(len(ks)), ks, rotation=45, ha="right", fontsize=8); ax[1].set_ylabel("held-out recovered (%)")
    ax[1].grid(axis="y", alpha=0.3)
    fig.suptitle("Domain-randomization ablation, simulation, one line or dot per training seed", fontsize=10)
    fig.tight_layout(); fig.savefig(out / "fig10_dr_ablation.png", dpi=130, metadata={"Software": None}); plt.close(fig)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()
    b = load("baseline/heldout_summary.json")
    a = load("ablation/heldout_summary.json") if (RES / "ablation/heldout_summary.json").exists() else None
    runs = {p.stem: json.loads(p.read_text()) for p in sorted((RES / "ablation").glob("*_s[0-9].json"))}
    text = "\n".join(["Generated by `src/baseline/report.py`; do not edit. Simulation only.", ""] + baseline_tables(b) + [""] + face_tables(b) + [""] + delay_table(b)
                     + ([""] + ablation_tables(a, runs) + [""] + posthoc_table(load("ablation/posthoc_latency10_summary.json")) + [""] + retrained_table() if a else [])) + "\n"
    if args.check:
        ok = (RES / "TABLES.md").read_text() == text
        print("results/TABLES.md", "matches" if ok else "DOES NOT match", "the result files")
        sys.exit(0 if ok else 1)
    (RES / "TABLES.md").write_text(text)
    figures(b, a, runs)
