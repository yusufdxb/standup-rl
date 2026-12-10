"""GPU-resident PPO for the Standup C3 R3d self-righting task (MuJoCo Warp + PyTorch, zero-copy).

Actor: 24 -> 64 -> 64 -> 2 (tanh), deployable sensor-only inputs. Critic: privileged, 256x256 (training only).
Examples:
  python train_ppo.py --root R --run nominal_s0 --ranges nominal --n-envs 2048 --steps 10e6 --seed 0
  python train_ppo.py --root R --bench --n-envs 1024 --iters 30
"""
import argparse, json, math, os, sys, threading, time
import numpy as np
import torch
import torch.nn as nn

p = argparse.ArgumentParser()
p.add_argument("--root", required=True)
p.add_argument("--run", default="dev")
p.add_argument("--ranges", default="nominal", choices=["nominal", "robust", "robust2"])
p.add_argument("--n-envs", type=int, default=2048)
p.add_argument("--steps", type=float, default=10e6, help="total control steps (env transitions)")
p.add_argument("--rollout", type=int, default=24)
p.add_argument("--epochs", type=int, default=5)
p.add_argument("--minibatches", type=int, default=4)
p.add_argument("--lr", type=float, default=3e-4)
p.add_argument("--gamma", type=float, default=0.99)
p.add_argument("--lam", type=float, default=0.95)
p.add_argument("--clip", type=float, default=0.2)
p.add_argument("--ent", type=float, default=0.003)
p.add_argument("--kl-target", type=float, default=0.01)
p.add_argument("--seed", type=int, default=0)
p.add_argument("--init-ckpt", default="")
p.add_argument("--lr-max", type=float, default=1e-3, help="upper bound of the KL-adaptive learning rate")
p.add_argument("--ext-ramp", type=float, default=0.0, help="steps over which ROBUST2 extensions ramp from 0 to full")
p.add_argument("--ckpt-every", type=int, default=50)
p.add_argument("--bench", action="store_true")
p.add_argument("--iters", type=int, default=30)
p.add_argument("--no-graph", action="store_true")
args = p.parse_args()
sys.path.insert(0, f"{args.root}/src")
from standup import config as C
from standup.backend_gpu import GpuBackend
from standup.env import StandupEnv, PRIV_DIM
from standup.success import episode_success, DWELL_STEPS
from standup.policy import Actor, Critic, RunningNorm

torch.manual_seed(args.seed); np.random.seed(args.seed)
dev = torch.device("cuda:0")
TR = f"{args.root}/model/rl/standup_c3_r3d_train.xml"
MJ = f"{args.root}/model/rl/mass_properties.json"


class GpuMon(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        import pynvml
        pynvml.nvmlInit(); self.nv = pynvml; self.h = pynvml.nvmlDeviceGetHandleByIndex(0)
        self.util, self.mem, self.stop_ = [], [], False

    def run(self):
        while not self.stop_:
            self.util.append(self.nv.nvmlDeviceGetUtilizationRates(self.h).gpu)
            self.mem.append(self.nv.nvmlDeviceGetMemoryInfo(self.h).used / 2 ** 20)
            time.sleep(0.2)

    def summary(self, reset=True):
        u, m = (np.mean(self.util) if self.util else float("nan")), (max(self.mem) if self.mem else float("nan"))
        if reset:
            self.util, self.mem = [], []
        return u, m


ranges = {"nominal": C.NOMINAL, "robust": C.ROBUST, "robust2": C.ROBUST2}[args.ranges]
N, T = args.n_envs, args.rollout
backend = GpuBackend(TR, N)
env = StandupEnv(backend, ranges, MJ, seed=args.seed, episode_s=C.TRAIN_EPISODE_S)
env.t = torch.randint(0, env.T, (N,), device=dev)  # de-synchronise episode boundaries
actor, critic = Actor().to(dev), Critic().to(dev)
if args.init_ckpt:
    ck = torch.load(args.init_ckpt, map_location=dev)
    actor.load_state_dict(ck["actor"])
    cs = ck["critic"]
    w0 = cs["net.0.weight"]
    if w0.shape[1] != PRIV_DIM:   # older critic: keep its weights, zero-initialise the new privileged inputs
        k = w0.shape[1]
        w = torch.zeros(w0.shape[0], PRIV_DIM, device=w0.device); w[:, :k] = w0; cs["net.0.weight"] = w
        for nm, fill in (("norm.mean", 0.0), ("norm.var", 1.0)):
            v = torch.full((PRIV_DIM,), fill, device=w0.device); v[:k] = cs[nm]; cs[nm] = v
        print(f"critic input expanded {k} -> {PRIV_DIM}")
    critic.load_state_dict(cs)
opt = torch.optim.Adam(list(actor.parameters()) + list(critic.parameters()), lr=args.lr, eps=1e-5)
lr = args.lr
use_graph = not args.no_graph
if args.no_graph:
    _cs = backend.control_step
    backend.control_step = lambda *a, **k: _cs(*a, use_graph=False)

run_dir = f"{args.root}/runs/{args.run}"
ck_dir = f"{args.root}/checkpoints/{args.run}"
writer = None
if not args.bench:
    from torch.utils.tensorboard import SummaryWriter
    os.makedirs(ck_dir, exist_ok=True)
    writer = SummaryWriter(run_dir)
    json.dump(vars(args) | dict(ranges_detail=ranges.__dict__), open(f"{ck_dir}/config.json", "w"), indent=1, default=str)

buf = dict(obs=torch.zeros(T, N, C.OBS_DIM, device=dev), priv=torch.zeros(T, N, PRIV_DIM, device=dev),
           act=torch.zeros(T, N, C.ACT_DIM, device=dev), logp=torch.zeros(T, N, device=dev),
           rew=torch.zeros(T, N, device=dev), done=torch.zeros(T, N, device=dev), val=torch.zeros(T, N, device=dev))
obs, priv = env.obs(), env.priv_obs()
iters = args.iters if args.bench else int(math.ceil(args.steps / (N * T)))
mon = GpuMon(); mon.start()
total_steps, t_start = 0, time.time()
ep_hist = dict(success=[], ret=[], best_dwell=[], first_up=[], selfcol=[], sat=[], energy=[], bad=[])
best_succ = -1.0
timing = dict(collect=0.0, update=0.0)

for it in range(iters):
    if args.ext_ramp > 0:
        env.ext_scale = min(1.0, it * N * T / args.ext_ramp)
    torch.cuda.synchronize(); t0 = time.time()
    with torch.no_grad():
        for t in range(T):
            actor.norm.update(obs); critic.norm.update(priv)
            mu = actor(obs)
            std = actor.log_std.exp()
            a = mu + std * torch.randn_like(mu)
            logp = (-0.5 * ((a - mu) / std) ** 2 - actor.log_std - 0.5 * math.log(2 * math.pi)).sum(1)
            v = critic(priv)
            nobs, r, done, info = env.step(a)
            npriv = env.priv_obs()
            if "final" in info:
                f = info["final"]; idx = f["idx"]
                boot = critic(info["final_priv"]) * (~f["bad"]).float()  # time-limit bootstrap
                r = r.clone(); r[idx] += args.gamma * boot
                succ = episode_success(f)
                ep_hist["success"] += succ.float().tolist(); ep_hist["ret"] += f["ret"].tolist()
                ep_hist["best_dwell"] += (f["best_dwell"].float() * C.CTRL_DT).tolist()
                ep_hist["first_up"] += (f["first_up"].float() * C.CTRL_DT).tolist()
                ep_hist["selfcol"] += f["selfcol_steps"].tolist(); ep_hist["bad"] += f["bad"].float().tolist()
                ep_hist["sat"] += (f["sat_frac"] / env.T).tolist(); ep_hist["energy"] += f["energy"].tolist()
            buf["obs"][t], buf["priv"][t], buf["act"][t], buf["logp"][t] = obs, priv, a, logp
            buf["rew"][t], buf["done"][t], buf["val"][t] = r, done.float(), v
            obs, priv = nobs, npriv
        last_v = critic(priv)
        adv = torch.zeros(T, N, device=dev); gae = torch.zeros(N, device=dev)
        for t in reversed(range(T)):
            nv = last_v if t == T - 1 else buf["val"][t + 1]
            nd = 1.0 - buf["done"][t]
            delta = buf["rew"][t] + args.gamma * nv * nd - buf["val"][t]
            gae = delta + args.gamma * args.lam * nd * gae
            adv[t] = gae
        ret = adv + buf["val"]
    torch.cuda.synchronize(); t1 = time.time()
    # ---------------- PPO update
    B = T * N
    fl = lambda x: x.reshape(B, *x.shape[2:])
    O, P, A, LP, ADV, RET, V = fl(buf["obs"]), fl(buf["priv"]), fl(buf["act"]), fl(buf["logp"]), fl(adv), fl(ret), fl(buf["val"])
    ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
    kls, pls, vls, ents = [], [], [], []
    for ep in range(args.epochs):
        perm = torch.randperm(B, device=dev)
        for mb in perm.chunk(args.minibatches):
            mu = actor(O[mb]); std = actor.log_std.exp()
            nlogp = (-0.5 * ((A[mb] - mu) / std) ** 2 - actor.log_std - 0.5 * math.log(2 * math.pi)).sum(1)
            ratio = (nlogp - LP[mb]).exp()
            pl = -torch.min(ratio * ADV[mb], ratio.clamp(1 - args.clip, 1 + args.clip) * ADV[mb]).mean()
            vp = critic(P[mb])
            vcl = V[mb] + (vp - V[mb]).clamp(-args.clip, args.clip)
            vl = torch.max((vp - RET[mb]) ** 2, (vcl - RET[mb]) ** 2).mean()
            ent = (actor.log_std + 0.5 * math.log(2 * math.pi * math.e)).sum()
            loss = pl + 1.0 * vl - args.ent * ent
            opt.zero_grad(set_to_none=True); loss.backward()
            nn.utils.clip_grad_norm_(list(actor.parameters()) + list(critic.parameters()), 1.0)
            opt.step()
            with torch.no_grad():
                kl = ((LP[mb] - nlogp)).mean()
            kls.append(kl.item()); pls.append(pl.item()); vls.append(vl.item()); ents.append(ent.item())
        with torch.no_grad():  # adaptive LR on KL
            mkl = float(np.mean(kls[-args.minibatches:]))
            if mkl > 2 * args.kl_target:
                lr = max(lr / 1.5, 1e-5)
            elif mkl < args.kl_target / 2:
                lr = min(lr * 1.5, args.lr_max)
            for g in opt.param_groups:
                g["lr"] = lr
    with torch.no_grad():
        actor.log_std.clamp_(-3.0, 0.0)
    torch.cuda.synchronize(); t2 = time.time()
    timing["collect"] += t1 - t0; timing["update"] += t2 - t1
    total_steps += B
    sps = B / (t2 - t0)
    if args.bench:
        if it == 1:  # exclude kernel compilation / graph capture warm-up from benchmark timing
            timing = dict(collect=0.0, update=0.0); total_steps = 0; mon.summary(); env.nan_resets = 0
            torch.cuda.reset_peak_memory_stats()
        continue
    gu, gm = mon.summary()
    recent = {k: v[-2000:] for k, v in ep_hist.items()}
    sr = float(np.mean(recent["success"])) if recent["success"] else 0.0
    w = writer
    w.add_scalar("perf/env_steps_per_s_end_to_end", sps, total_steps)
    w.add_scalar("perf/collect_steps_per_s", B / (t1 - t0), total_steps)
    w.add_scalar("perf/gpu_util_pct", gu, total_steps); w.add_scalar("perf/gpu_mem_used_mib", gm, total_steps)
    w.add_scalar("train/policy_loss", np.mean(pls), total_steps); w.add_scalar("train/value_loss", np.mean(vls), total_steps)
    w.add_scalar("train/kl", np.mean(kls), total_steps); w.add_scalar("train/lr", lr, total_steps)
    w.add_scalar("train/action_std", actor.log_std.exp().mean().item(), total_steps)
    w.add_scalar("train/step_reward", buf["rew"].mean().item(), total_steps)
    w.add_scalar("health/nonfinite_resets_total", env.nan_resets, total_steps)
    if recent["success"]:
        w.add_scalar("episode/physical_success_rate", sr, total_steps)
        w.add_scalar("episode/return", np.mean(recent["ret"]), total_steps)
        w.add_scalar("episode/best_dwell_s", np.mean(recent["best_dwell"]), total_steps)
        fu = [x for x in recent["first_up"] if x >= 0]
        w.add_scalar("episode/time_to_first_stable_s", np.mean(fu) if fu else -1, total_steps)
        w.add_scalar("episode/selfcol_steps", np.mean(recent["selfcol"]), total_steps)
        w.add_scalar("episode/servo_saturation_frac", np.mean(recent["sat"]), total_steps)
        w.add_scalar("episode/energy_proxy", np.mean(recent["energy"]), total_steps)
    if it % 10 == 0:
        print(f"it {it}/{iters} steps {total_steps/1e6:.2f}M sps {sps:,.0f} succ {sr:.3f} "
              f"dwell {np.mean(recent['best_dwell']) if recent['best_dwell'] else 0:.2f}s ret {np.mean(recent['ret']) if recent['ret'] else 0:.1f} "
              f"std {actor.log_std.exp().mean().item():.3f} kl {np.mean(kls):.4f} lr {lr:.1e} gpu {gu:.0f}% {gm:.0f}MiB nan {env.nan_resets}",
              flush=True)
        for k in ep_hist:
            ep_hist[k] = ep_hist[k][-4000:]
    state = dict(actor=actor.state_dict(), critic=critic.state_dict(), it=it, steps=total_steps, success=sr,
                 args=vars(args))
    if it % args.ckpt_every == 0 or it == iters - 1:
        torch.save(state, f"{ck_dir}/ckpt_{total_steps // 1_000_000:04d}M.pt")
        torch.save(state, f"{ck_dir}/last.pt")
    if recent["success"] and len(recent["success"]) >= 500 and sr > best_succ:
        best_succ = sr
        torch.save(state, f"{ck_dir}/best.pt")

mon.stop_ = True
wall = time.time() - t_start
if args.bench:
    gu, gm = mon.summary()
    res = dict(n_envs=N, rollout=T, iters=iters, env_steps=total_steps, wall_s=wall,
               end_to_end_sps=total_steps / (timing["collect"] + timing["update"]),
               collect_sps=total_steps / timing["collect"], physics_steps_per_s=total_steps * C.DECIM / timing["collect"],
               update_frac=timing["update"] / (timing["collect"] + timing["update"]),
               gpu_util_mean_pct=gu, gpu_mem_used_peak_mib=gm, torch_max_alloc_mib=torch.cuda.max_memory_allocated() / 2 ** 20,
               nonfinite_resets=env.nan_resets, cuda_graph=use_graph)
    print("BENCH", json.dumps(res))
else:
    print(f"DONE steps {total_steps} wall {wall:.0f}s best_success {best_succ:.3f}")
