"""Held-out evaluation on the CPU reference model (all 40 CoACD hulls, every self-contact pair enabled).

The success test is physical (success.py) and independent of the training reward and of the GPU training model.
python evaluate.py --root R --ckpt checkpoints/<run>/best.pt --episodes 200 --sets all --out eval/<run>
Also usable with --backend gpu (train model) for fast screening.
"""
import argparse, json, os, sys, time
import multiprocessing as mp
import numpy as np
import torch

p = argparse.ArgumentParser()
p.add_argument("--root", required=True)
p.add_argument("--ckpt", required=True)
p.add_argument("--episodes", type=int, default=200)
p.add_argument("--sets", default="all")
p.add_argument("--out", required=True)
p.add_argument("--workers", type=int, default=7)
p.add_argument("--backend", default="cpu", choices=["cpu", "gpu"])
p.add_argument("--seed", type=int, default=10_000)  # held-out seeds, disjoint from training seeds (< 100)
p.add_argument("--deterministic", type=int, default=1)
args = p.parse_args()
sys.path.insert(0, f"{args.root}/src")
from standup import config as C
from standup.env import StandupEnv
from standup.success import episode_success, episode_success_strict, DWELL_STEPS


def load_actor(path, dev):
    from standup.policy import Actor
    ck = torch.load(path, map_location=dev, weights_only=False)
    a = Actor().to(dev); a.load_state_dict(ck["actor"]); a.eval()
    return a


def run_set(job):
    name, n_eps, seed, ckpt, backend = job
    torch.set_num_threads(1)
    ranges = C.HELDOUT[name]
    dev = torch.device("cuda:0" if backend == "gpu" else "cpu")
    if backend == "gpu":
        from standup.backend_gpu import GpuBackend
        b = GpuBackend(f"{args.root}/model/rl/standup_c3_r3d_train.xml", n_eps)
    else:
        from standup.backend_cpu import CpuBackend
        b = CpuBackend(f"{args.root}/model/rl/standup_c3_r3d_rl.xml", n_eps)
    env = StandupEnv(b, ranges, f"{args.root}/model/rl/mass_properties.json", seed=seed, episode_s=C.EVAL_EPISODE_S)
    actor = load_actor(ckpt, dev)
    obs = env.obs()
    finals = None
    max_tau_ratio = 0.0
    with torch.no_grad():
        for t in range(env.T):
            mu = actor(obs)
            a = mu if args.deterministic else mu + actor.log_std.exp() * torch.randn_like(mu)
            obs, r, done, info = env.step(a)
            if "final" in info:
                finals = info["final"]
    f = {k: v.cpu() for k, v in finals.items()}
    succ = episode_success(f)
    rec = dict(set=name, n=n_eps, seed=seed,
               success=succ.float().tolist(), strict_success=episode_success_strict(f).float().tolist(), best_dwell_s=(f["best_dwell"].float() * C.CTRL_DT).tolist(),
               first_stable_s=(f["first_up"].float() * C.CTRL_DT).tolist(), final_dwell_s=(f["final_dwell"].float() * C.CTRL_DT).tolist(),
               selfcol_steps=f["selfcol_steps"].tolist(), max_pen_mm=(f["max_pen"] * 1e3).tolist(),
               sat_frac=(f["sat_frac"] / env.T).tolist(), max_joint_speed_deg_s=np.degrees(f["max_jvel"].numpy()).tolist(),
               limit_steps=f["limit_steps"].tolist(), propped_steps=f["propped_steps"].tolist(),
               energy_proxy=f["energy"].tolist(), nonfinite=f["bad"].float().tolist())
    return rec


def wilson(k, n, z=1.96):
    if n == 0:
        return (0, 0)
    ph = k / n; den = 1 + z * z / n
    c = (ph + z * z / (2 * n)) / den; h = z * np.sqrt(ph * (1 - ph) / n + z * z / (4 * n * n)) / den
    return (c - h, c + h)


if __name__ == "__main__":
    os.makedirs(args.out, exist_ok=True)
    sets = list(C.HELDOUT) if args.sets == "all" else args.sets.split(",")
    jobs = []
    if args.backend == "cpu":
        chunk = 25
        for si, s in enumerate(sets):
            for c in range(0, args.episodes, chunk):
                jobs.append((s, min(chunk, args.episodes - c), args.seed + 1000 * si + c, args.ckpt, "cpu"))
        t0 = time.time()
        with mp.get_context("spawn").Pool(args.workers) as pool:
            recs = pool.map(run_set, jobs)
    else:
        t0 = time.time()
        recs = [run_set((s, args.episodes, args.seed + 1000 * si, args.ckpt, "gpu")) for si, s in enumerate(sets)]
    summary = {}
    for s in sets:
        rs = [r for r in recs if r["set"] == s]
        cat = lambda k: np.concatenate([np.asarray(r[k], dtype=float) for r in rs])
        sc = cat("success"); n = len(sc); k = int(sc.sum())
        fs = cat("first_stable_s")
        ks = int(cat("strict_success").sum())
        summary[s] = dict(episodes=n, success_rate=k / n, wilson95=wilson(k, n), strict_success_rate=ks / n,
                          median_time_to_stable_s=float(np.median(fs[fs >= 0])) if (fs >= 0).any() else None,
                          mean_best_dwell_s=float(cat("best_dwell_s").mean()),
                          episodes_with_selfcontact=int((cat("selfcol_steps") > 0).sum()),
                          episodes_invalid_penetration=int((cat("max_pen_mm") > 1.0).sum()),
                          max_penetration_mm=float(cat("max_pen_mm").max()),
                          mean_saturation_frac=float(cat("sat_frac").mean()),
                          max_joint_speed_deg_s=float(cat("max_joint_speed_deg_s").max()),
                          episodes_hitting_hard_limit=int((cat("limit_steps") > 0).sum()),
                          nonfinite=int(cat("nonfinite").sum()),
                          mean_energy_proxy=float(cat("energy_proxy").mean()))
    out = dict(ckpt=args.ckpt, backend=args.backend, model="full-hull CPU reference" if args.backend == "cpu" else "train model GPU",
               episode_s=C.EVAL_EPISODE_S, dwell_required_s=C.DWELL_S, deterministic=bool(args.deterministic),
               wall_s=time.time() - t0, summary=summary)
    json.dump(out, open(f"{args.out}/heldout_{args.backend}.json", "w"), indent=1)
    json.dump(recs, open(f"{args.out}/heldout_{args.backend}_episodes.json", "w"))
    for s, v in summary.items():
        print(f"{s:22s} succ {v['success_rate']*100:5.1f}% [{v['wilson95'][0]*100:.1f},{v['wilson95'][1]*100:.1f}] strict {v['strict_success_rate']*100:5.1f}% "
              f"t_up {v['median_time_to_stable_s']} selfcontact_eps {v['episodes_with_selfcontact']} "
              f"invalid_pen {v['episodes_invalid_penetration']} sat {v['mean_saturation_frac']:.3f} nan {v['nonfinite']}")
