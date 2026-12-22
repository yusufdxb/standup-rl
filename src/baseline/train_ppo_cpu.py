"""CPU version of src/train_ppo.py for the domain-randomization ablation.

Same PPO, networks, reward, observation and hyperparameters as the GPU trainer; the physics is the native CPU stepper
on the training model. Every arm uses the robot's calibrated joint limits, rate limit, firmware observation and the
same start distribution, so the arms differ only in the randomization of physics, sensing and disturbances:
  none  nominal parameters      half  ranges halfway between nominal and full      full  ROBUST2 ranges
The final weights are used (no checkpoint selection).

    python src/baseline/train_ppo_cpu.py --arm full --seed 1 --steps 20e6 --out checkpoints/ablation
"""
import argparse
import json
import math
import os
import time

import numpy as np
import torch
import torch.nn as nn

from harness import MASS, ROOT, C, HwEnv, with_
from standup.backend_native import NativeBackend
from standup.env import PRIV_DIM
from standup.policy import Actor, Critic
from standup.success import episode_success

START = dict(fw_obs=True, arm_hold_prob=0.5, settle_prob=0.5, max_rate=(20.0, 20.0), travel_deg=(90.0, 90.0))
NONE, FULL = with_(C.NOMINAL, **START), with_(C.ROBUST2, **START)


def halfway(a, b):
    mid = {k: tuple((np.array(getattr(a, k), float) + np.array(getattr(b, k), float)) / 2)
           for k, v in vars(b).items() if isinstance(v, tuple)}
    mid["total_mass_g"] = b.total_mass_g
    mid["mass_scale"] = {k: ((1 + lo) / 2, (1 + hi) / 2) for k, (lo, hi) in b.mass_scale.items()}
    mid["push_prob"], mid["cable_prob"] = b.push_prob, b.cable_prob
    mid["obs_delay_steps"] = b.obs_delay_steps   # integer 0 or 1; not divisible, full value
    return with_(b, **mid)


ARMS = {"none": NONE, "half": halfway(NONE, FULL), "full": FULL}

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=list(ARMS), required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--steps", type=float, default=20e6)
    ap.add_argument("--n-envs", type=int, default=2048)
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    # hyperparameters of robust_s1 (docs/TRAINING.md)
    T, EPOCHS, MB, GAMMA, LAM, CLIP, ENT, KL, LR_MAX = 24, 5, 4, 0.99, 0.95, 0.2, 0.003, 0.01, 1e-3
    lr, N = 3e-4, a.n_envs
    torch.set_num_threads(a.threads)
    torch.manual_seed(a.seed); np.random.seed(a.seed)
    env = HwEnv(NativeBackend(str(ROOT / "model/rl/standup_c3_r3d_train.xml"), N, a.threads), ARMS[a.arm], str(MASS),
                seed=a.seed, episode_s=C.TRAIN_EPISODE_S)
    env.t = torch.randint(0, env.T, (N,))
    actor, critic = Actor(), Critic()
    params = list(actor.parameters()) + list(critic.parameters())
    opt = torch.optim.Adam(params, lr=lr, eps=1e-5)
    iters, B = math.ceil(a.steps / (N * T)), N * T
    obs, priv = env.obs(), env.priv_obs()
    log, succ, t0 = [], [], time.time()
    logp_of = lambda x, mu, std: (-0.5 * ((x - mu) / std) ** 2 - actor.log_std - 0.5 * math.log(2 * math.pi)).sum(1)
    for it in range(iters):
        buf = {k: [] for k in ("obs", "priv", "act", "logp", "rew", "done", "val")}
        with torch.no_grad():
            for _ in range(T):
                actor.norm.update(obs); critic.norm.update(priv)
                mu, std = actor(obs), actor.log_std.exp()
                x = mu + std * torch.randn_like(mu)
                step = dict(obs=obs, priv=priv, act=x, logp=logp_of(x, mu, std), val=critic(priv))
                obs, r, done, info = env.step(x)
                priv = env.priv_obs()
                if "final" in info:
                    f = info["final"]
                    r = r.clone(); r[f["idx"]] += GAMMA * critic(info["final_priv"]) * (~f["bad"]).float()
                    succ += episode_success(f).float().tolist()
                step |= dict(rew=r, done=done.float())
                for k, v in step.items():
                    buf[k].append(v)
            b = {k: torch.stack(v) for k, v in buf.items()}
            nv, gae, adv = critic(priv), torch.zeros(N), torch.zeros(T, N)
            for t in reversed(range(T)):
                nd = 1 - b["done"][t]
                gae = b["rew"][t] + GAMMA * nv * nd - b["val"][t] + GAMMA * LAM * nd * gae
                adv[t], nv = gae, b["val"][t]
            b["ret"] = adv + b["val"]
        O, PV, A, LP, RET, V = (b[k].reshape(B, *b[k].shape[2:]) for k in ("obs", "priv", "act", "logp", "ret", "val"))
        ADV = adv.reshape(B); ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
        for _ in range(EPOCHS):
            kls = []
            for mb in torch.randperm(B).chunk(MB):
                nlp = logp_of(A[mb], actor(O[mb]), actor.log_std.exp())
                ratio = (nlp - LP[mb]).exp()
                pl = -torch.min(ratio * ADV[mb], ratio.clamp(1 - CLIP, 1 + CLIP) * ADV[mb]).mean()
                vp = critic(PV[mb]); vc = V[mb] + (vp - V[mb]).clamp(-CLIP, CLIP)
                vl = torch.max((vp - RET[mb]) ** 2, (vc - RET[mb]) ** 2).mean()
                ent = (actor.log_std + 0.5 * math.log(2 * math.pi * math.e)).sum()
                opt.zero_grad(set_to_none=True); (pl + vl - ENT * ent).backward()
                nn.utils.clip_grad_norm_(params, 1.0); opt.step()
                kls.append(float((LP[mb] - nlp).detach().mean()))
            kl = float(np.mean(kls))
            lr = max(lr / 1.5, 1e-5) if kl > 2 * KL else (min(lr * 1.5, LR_MAX) if kl < KL / 2 else lr)
            for g in opt.param_groups:
                g["lr"] = lr
        with torch.no_grad():
            actor.log_std.clamp_(-3.0, 0.0)
        if it % 10 == 9 or it == iters - 1:
            sr = float(np.mean(succ[-2000:])) if succ else 0.0
            log.append(dict(steps=(it + 1) * B, train_success=round(sr, 4), step_reward=round(float(b["rew"].mean()), 4),
                            wall_s=round(time.time() - t0)))
            print(a.arm, a.seed, log[-1], flush=True)
    os.makedirs(a.out, exist_ok=True)
    stem = f"{a.out}/{a.arm}_s{a.seed}"
    torch.save(dict(actor=actor.state_dict(), arm=a.arm, seed=a.seed, steps=iters * B), f"{stem}.pt")
    json.dump(dict(kind="simulated", arm=a.arm, seed=a.seed, steps=iters * B, n_envs=N, wall_s=round(time.time() - t0),
                   nonfinite_resets=env.nan_resets, curve=log), open(f"{stem}.json", "w"), indent=1)
