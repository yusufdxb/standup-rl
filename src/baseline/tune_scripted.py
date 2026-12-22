"""Tune the scripted controller on tuning seeds only (cross-entropy method on simulator rollouts).

Stage 1, per face: a population of single-attempt primitives is scored on the same randomized worlds resting on that
face (fresh worlds every generation). Episode cost = 1 - stable at the end of the 2.5 s attempt
+ 0.2 * (time to first stable) / 2.5 s. Primitive set A minimizes it; set B is tuned the same way, but only on worlds
in which set A failed, so a retry is not a repeat of the attempt that just failed.
Stage 2: all parameters are refined together on complete 8 s episodes (retries included) from mixed starts.
Round 1 was run with commit 9777bdf, whose primitives had a single swing. Its validation showed that one swing almost
never gets the robot off the -Y face (76% failure). Round 2 (--refine) therefore uses primitives with repeated swings:
an exhaustive grid of three-pose sequences on that face, then CEM from the best ones on complete 6 s episodes with the rest of the
table fixed (cost + 0.5 if the robot is still on the face at the end), then a joint refinement of all 80 parameters.
Both rounds, and two abandoned searches (single swing; random screen), were decided on tuning and validation seeds before any held-out run.
Selection between stages uses validation seeds. Held-out seeds (compare_controllers.py) are never used here.

    python src/baseline/tune_scripted.py --out results/baseline/scripted_round1.json
    python src/baseline/tune_scripted.py --refine results/baseline/scripted_round1.json --face=-Y \
        --out results/baseline/scripted_params.json
"""
import argparse
import itertools
import json
import time

import numpy as np
import torch

from harness import C, VARIED, make_env, quat_to_mat, rollout, select
from standup.scripted import FACE_UP, FACES, HIGH, LOW, PARAMS, ScriptedController

ATTEMPT_S = 2.5
TUNE_SEED, VAL_SEED = 200_000, 300_000
LO, HI = torch.tensor(LOW), torch.tensor(HIGH)
P = len(PARAMS)
used = dict(tuning_seeds=[], validation_seeds=[], episodes=0, control_steps=0)


def pool(seed, n, kind):
    used[kind].append(seed)
    env = make_env(VARIED, n, seed, args.threads)
    up = quat_to_mat(env.b.state()["qpos"][:, 3:7])[:, 2]
    face = (up @ FACE_UP.T).argmax(1)
    return env, torch.where(up[:, 2] > np.cos(np.radians(15)), -1, face)


def cost(env, prim, seconds):
    rec, _ = rollout(env, ScriptedController(env.N, prim), seconds)
    used["episodes"] += env.N; used["control_steps"] += env.N * len(rec["stable"])
    st = rec["stable"] > 0
    first = torch.where(st.any(0), st.float().argmax(0).float() / len(st), torch.ones(env.N))
    fail = 1 - (st[-10:].float().mean(0) > 0.5).float()
    return fail + 0.2 * first, fail


def evaluate(env, worlds, cand, seconds):
    """Mean cost and failure rate per candidate [K, 2, 4, P]; every candidate runs on the same worlds."""
    K, W = len(cand), len(worlds)
    c, f = cost(select(env, worlds.repeat(K)), cand.repeat_interleave(W, 0), seconds)
    return c.view(K, W).mean(1), f.view(K, W).mean(1)


def cem(score, mean, std, pop, gens, tag):
    elite = max(4, pop // 10)
    keep = mean[None]
    for g in range(gens):
        x = torch.cat([keep, mean + std * torch.randn(pop - len(keep), len(mean), generator=G)]).clamp(0, 1)
        c, f = score(x, g)
        o = c.argsort()[:elite]
        keep = x[o[:4]]
        mean, std = 0.3 * mean + 0.7 * x[o].mean(0), (0.3 * std + 0.7 * x[o].std(0)).clamp(min=0.01)
        if g % 5 == 4 or g == gens - 1:
            print(f"{tag} gen {g + 1}: best cost {c[o[0]]:.3f}, elite failure rate {f[o].mean():.3f}, "
                  f"std {std.mean():.3f}", flush=True)
    return torch.cat([mean[None], keep])


def face_set(face, prim1):
    """Broadcast one face's primitive into both sets of an otherwise empty table."""
    t = ((LO + HI) / 2).expand(len(prim1), 2, 4, P).clone()
    t[:, :, face] = prim1[:, None]
    return t


def tune_face(face, exclude=None):
    def worlds(seed, n, kind):
        env, fc = pool(seed, 1500, kind)
        w = (fc == face).nonzero()[:, 0]
        if exclude is not None:   # set B: only worlds in which set A fails
            _, fail = cost(select(env, w), face_set(face, exclude[None]).expand(len(w), 2, 4, P), ATTEMPT_S)
            bad = w[fail > 0]
            w = bad if len(bad) >= 8 else w
        return env, w[:n]

    def score(x, g):
        env, w = worlds(TUNE_SEED + 1000 * face + 100 * (exclude is not None) + g, args.worlds, "tuning_seeds")
        return evaluate(env, w, face_set(face, LO + x * (HI - LO)), ATTEMPT_S)

    best = []
    for restart in range(args.restarts):
        cand = cem(score, torch.full((P,), 0.5), torch.full((P,), 0.35), args.pop, args.gens,
                   f"{FACES[face]} set {'B' if exclude is not None else 'A'} restart {restart}")
        best.append(LO + cand * (HI - LO))
    best = torch.cat(best)
    env, w = worlds(VAL_SEED + 10 * face + (exclude is not None), 300, "validation_seeds")
    c, f = evaluate(env, w, face_set(face, best), ATTEMPT_S)
    i = int(c.argmin())
    print(f"{FACES[face]} set {'B' if exclude is not None else 'A'}: validation single-attempt failure "
          f"{f[i]:.3f} (n = {len(w)})", flush=True)
    return best[i], float(f[i]), len(w)


def tune_all(table, base=50_000, std=0.05):
    scale = (HI - LO)
    m0 = ((table - LO) / scale).reshape(-1)
    span = lambda x: LO + x.view(-1, 2, 4, P) * scale

    def score(x, g):
        env, _ = pool(TUNE_SEED + base + g, args.worlds2, "tuning_seeds")
        return evaluate(env, torch.arange(args.worlds2), span(x), 8.0)

    cand = torch.cat([m0[None], cem(score, m0, torch.full_like(m0, std), args.pop, args.gens2, "stage 2")])
    env, _ = pool(VAL_SEED + base // 500, 600, "validation_seeds")
    c, f = evaluate(env, torch.arange(600), span(cand), 8.0)
    i = int(c.argmin())
    print(f"stage 2 validation: stage-1 table cost {c[0]:.4f} failure {f[0]:.3f}, selected #{i} cost {c[i]:.4f} "
          f"failure {f[i]:.3f}", flush=True)
    return span(cand)[i], dict(stage1=[float(c[0]), float(f[0])], selected=[float(c[i]), float(f[i])], n=600)


def refine_face(table, face):
    span = lambda x: LO + x * (HI - LO)

    def full(a, b):
        t = table.expand(len(a), 2, 4, P).clone(); t[:, 0, face], t[:, 1, face] = a, b
        return t

    def worlds(seed, n, kind):
        env, fc = pool(seed, 5 * n, kind)
        return env, (fc == face).nonzero()[:n, 0]

    def score(x, seed, n, seconds=6.0):
        env, w = worlds(seed, n, "tuning_seeds")
        K, W = len(x), len(w)
        e = select(env, w.repeat(K))
        c, f = cost(e, full(span(x), span(x)).repeat_interleave(W, 0), seconds)
        stuck = quat_to_mat(e.b.state()["qpos"][:, 3:7])[:, 2] @ FACE_UP[face] > 0.8
        return (c + 0.5 * stuck).view(K, W).mean(1), f.view(K, W).mean(1)

    # every sequence of three poses from {lower stop, neutral, upper stop}^2 with three durations for each of the first two
    ax = [(LOW[j], 0.0, HIGH[j]) for j in (0, 1)]
    poses, times = list(itertools.product(*ax)), (0.16, 0.32, 0.60)
    grid = torch.tensor([(*w, tw, *t, 0.05, tt, *c, 1.0) for w, tw, t, tt, c in
                         itertools.product(poses, times, poses, times, poses)])
    x = ((grid - LO) / (HI - LO)).clamp(0, 1)
    c = torch.cat([score(y, TUNE_SEED + 60_000, 4, ATTEMPT_S)[0] for y in x.split(1500)])
    x = x[c.argsort()[:200]]
    c, f = score(x, TUNE_SEED + 60_001, 40, ATTEMPT_S)
    starts = x[c.argsort()[:args.restarts]]
    print(f"{FACES[face]} grid of {len(grid)}: best single attempts fail {f[c.argsort()[:8]].numpy().round(2).tolist()}", flush=True)
    best = []
    for r in range(args.restarts):
        cand = cem(lambda y, g: score(y, TUNE_SEED + 60_100 + 100 * r + g, args.worlds), starts[r],
                   torch.full((P,), 0.12), args.pop, args.gens, f"{FACES[face]} episodes start {r}")
        best.append(span(cand[:3]))
    best = torch.cat(best)
    K = len(best)
    ia, ib = (v.reshape(-1) for v in torch.meshgrid(torch.arange(K), torch.arange(K), indexing="ij"))
    env, w = worlds(VAL_SEED + 200, 100, "validation_seeds")
    pairs = torch.cat([table[None], full(best[ia], best[ib])])
    c, f = evaluate(env, w, pairs, 6.0)
    i = int(c.argmin())
    print(f"{FACES[face]} 6 s episodes, validation failure: round 1 {f[0]:.3f}, selected {f[i]:.3f} (n = {len(w)})", flush=True)
    return pairs[i], dict(round1=float(f[0]), selected=float(f[i]), n=len(w))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--pop", type=int, default=96)
    ap.add_argument("--gens", type=int, default=12)
    ap.add_argument("--worlds", type=int, default=32)
    ap.add_argument("--restarts", type=int, default=2)
    ap.add_argument("--gens2", type=int, default=20)
    ap.add_argument("--worlds2", type=int, default=64)
    ap.add_argument("--refine", default="", help="round-1 result file to start round 2 from")
    ap.add_argument("--face", default="-Y", choices=FACES)
    args = ap.parse_args()
    torch.set_num_threads(1)
    G = torch.Generator().manual_seed(0)
    t0 = time.time()
    if args.refine:
        prev = json.load(open(args.refine))
        G.manual_seed(1)
        start = torch.tensor(prev["primitives"])
        if start.shape[-1] == P - 1:
            start = torch.cat([start, torch.ones(2, 4, 1)], 2)     # round-1 primitives: one swing
        s1, val = refine_face(start, FACES.index(args.face))
        table, v2 = tune_all(s1, base=70_000, std=0.03)
    else:
        prev, table, val = None, torch.zeros(2, 4, P), {}
        for f in range(4):
            table[0, f], *a = tune_face(f)
            table[1, f], *b = tune_face(f, exclude=table[0, f])
            val[FACES[f]] = dict(set_a_single_attempt_failure=a, set_b_failure_on_set_a_failures=b)
        s1 = table.clone()
        table, v2 = tune_all(table)
    out = dict(params=PARAMS, faces=FACES, primitives=table.tolist(), stage1_primitives=s1.tolist(),
               validation=dict(stage1=val, stage2=v2), budget=dict(**vars(args), wall_s=round(time.time() - t0), **used))
    if prev:
        out["round1"] = dict(budget=prev["budget"], validation=prev["validation"])
    json.dump(out, open(args.out, "w"), indent=1)
    print(f"done in {time.time() - t0:.0f} s, {used['episodes']} episodes, {used['control_steps'] / 1e6:.1f} M control steps")
