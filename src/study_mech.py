"""Targeted mechanical / sim-to-real risk study of a FROZEN policy on the CPU full-hull reference model.

Evaluates the policy unchanged (no training) under conditions the training env did not cover:
  * initial placement: original drop (2-17 mm) vs physically settled contact pose (0.5 mm, 1.5 s passive hold)
  * deployment action path exactly as in the firmware (lib/core control_core.cpp): goal clamped to the
    calibrated travel, slew-limited at max_rate, previous-command observation = the processed target,
    and the target at arming = hold_pose (servo slews there from the unknown resting angle)
  * gearbox Coulomb friction, extra viscous loss, transmission backlash (motor-side state), contact restitution
  * USB / power cable force at the chassis cable exit
  * reduced and asymmetric joint travel (mechanical stop and firmware clamp)
Instrumentation per episode: joint over-speed split by phase (passive settle / policy first 1 s / later) and by
cause (back-driven against the servo torque vs moving with it), peak |tau|/tau_peak, saturation, positive and
negative actuator work, peak floor contact normal force and impulse, self-contact force, joint-stop torque.

Seeds: study seeds start at 50000 (held-out evaluation used 10000-19999; training < 100). Nothing here is tuned
against held-out seeds.

python -I study_mech.py --root R --ckpt checkpoints/robust_s1/best.pt --conds all --episodes 100 --out eval/mech
"""
import argparse, json, math, os, sys, time
import multiprocessing as mp
import numpy as np
import torch

p = argparse.ArgumentParser()
p.add_argument("--root", required=True)
p.add_argument("--ckpt", required=True)
p.add_argument("--conds", default="all")
p.add_argument("--episodes", type=int, default=100)
p.add_argument("--chunk", type=int, default=20)
p.add_argument("--workers", type=int, default=7)
p.add_argument("--seed", type=int, default=50_000)
p.add_argument("--out", required=True)
p.add_argument("--actor", default="torch", choices=["torch", "f32", "q8"],
               help="torch = trained network; f32/q8 = exact mirror of the firmware inference (standup/embedded.py)")
args = p.parse_args()
sys.path.insert(0, f"{args.root}/src")
import mujoco
from standup import config as C
from standup.config import Ranges, ROBUST, NOMINAL, DECIM, CMD_LIMIT, PHYS_DT, CTRL_DT
from standup.env import StandupEnv, quat_to_mat
from standup.backend_cpu import CpuBackend
from standup.success import episode_success, episode_success_strict

D = math.radians
CABLE_POINT = np.array([-0.030, 0.0, 0.012])  # ASSUMED cable exit, chassis frame (base edge, USB height)

# ---------------------------------------------------------------- conditions
BASE = dict(ranges="robust_no_push", init="drop", settle_s=0.0, init_cmd="actual", max_rate=0.0,
            travel=(-90, 90, -90, 90), stop=(-100, 100, -100, 100), gear_fric=None, extra_damp=0.0,
            backlash_deg=0.0, restitution_zeta=None, cable_n=0.0)


def cond(**kw):
    c = dict(BASE); c.update(kw); return c


FW = dict(init_cmd="hold_pose", max_rate=20.0)   # firmware semantics, max_rate at its validation maximum
ADVERSE = dict(ranges="weak_slow_low_fric_heavy", gear_fric=0.02, extra_damp=0.01, backlash_deg=2.0,
               restitution_zeta=0.5, cable_n=0.1)
CONDS = {
    # --- reference and placement
    "ref_drop": cond(),
    "ref_drop_robust_push": cond(ranges="robust_in_dist"),
    "settled": cond(init="settled", settle_s=1.5),
    "drop_then_settle": cond(init="drop", settle_s=1.5),
    # --- firmware action path
    "fw_path_settled": cond(init="settled", settle_s=1.5, **FW),
    "fw_rate10_settled": cond(init="settled", settle_s=1.5, init_cmd="hold_pose", max_rate=10.0),
    "fw_rate5_settled": cond(init="settled", settle_s=1.5, init_cmd="hold_pose", max_rate=5.0),
    # --- transmission / contact (single factors, settled + firmware path)
    "gearfric_0p01": cond(init="settled", settle_s=1.5, gear_fric=0.01, **FW),
    "gearfric_0p02": cond(init="settled", settle_s=1.5, gear_fric=0.02, **FW),
    "gearfric_0p04": cond(init="settled", settle_s=1.5, gear_fric=0.04, **FW),
    "viscous_x2": cond(init="settled", settle_s=1.5, extra_damp=0.0177, **FW),
    "backlash_2deg": cond(init="settled", settle_s=1.5, backlash_deg=2.0, **FW),
    "backlash_4deg": cond(init="settled", settle_s=1.5, backlash_deg=4.0, **FW),
    "restitution_z0p5": cond(init="settled", settle_s=1.5, restitution_zeta=0.5, **FW),
    "restitution_z0p3": cond(init="settled", settle_s=1.5, restitution_zeta=0.3, **FW),
    # --- cable
    "cable_0p05N": cond(init="settled", settle_s=1.5, cable_n=0.05, **FW),
    "cable_0p1N": cond(init="settled", settle_s=1.5, cable_n=0.1, **FW),
    "cable_0p2N": cond(init="settled", settle_s=1.5, cable_n=0.2, **FW),
    # --- reduced travel: firmware clamp at travel, mechanical stop 5 deg beyond
    "travel_80": cond(init="settled", settle_s=1.5, travel=(-80, 80, -80, 80), stop=(-85, 85, -85, 85), **FW),
    "travel_75": cond(init="settled", settle_s=1.5, travel=(-75, 75, -75, 75), stop=(-80, 80, -80, 80), **FW),
    "travel_65": cond(init="settled", settle_s=1.5, travel=(-65, 65, -65, 65), stop=(-70, 70, -70, 70), **FW),
    "travel_asym_a": cond(init="settled", settle_s=1.5, travel=(-60, 90, -90, 70), stop=(-65, 95, -95, 75), **FW),
    "travel_asym_b": cond(init="settled", settle_s=1.5, travel=(-90, 65, -70, 90), stop=(-95, 70, -75, 95), **FW),
    "stop_75_no_clamp": cond(init="settled", settle_s=1.5, stop=(-75, 75, -75, 75), init_cmd="hold_pose"),
    # --- combined adverse
    "adverse_settled": cond(init="settled", settle_s=1.5, **FW, **ADVERSE),
    "adverse_drop": cond(init="drop", settle_s=0.0, **FW, **ADVERSE),
    "adverse_travel75": cond(init="settled", settle_s=1.5, travel=(-75, 75, -75, 75), stop=(-80, 80, -80, 80),
                             **FW, **ADVERSE),
    "adverse_cable0p2_travel75": cond(init="settled", settle_s=1.5, travel=(-75, 75, -75, 75),
                                      stop=(-80, 80, -80, 80), **{**FW, **ADVERSE, "cable_n": 0.2}),
}

RANGES = dict(C.HELDOUT)
RANGES["weak_slow_low_fric_heavy"] = Ranges(**{**ROBUST.__dict__, "push_force": (0.0, 0.0), "push_prob": 0.0,
                                                "peak_torque": (0.12, 0.14), "no_load_speed_deg": (400.0, 450.0),
                                                "latency_ms": (30.0, 40.0), "floor_friction": (0.3, 0.45),
                                                "total_mass_g": (104.0, 115.0)})


def variant_xml(root, c, tag):
    """Write a model variant (joint stop range, contact damping ratio) into a private temp dir."""
    src = open(f"{root}/model/rl/standup_c3_r3d_rl.xml").read()
    s = [D(x) for x in c["stop"]]
    # per-joint ranges override the class default
    src = src.replace('<joint name="j_lower" class="servo"', f'<joint name="j_lower" class="servo" range="{s[0]:.6f} {s[1]:.6f}"')
    src = src.replace('<joint name="j_upper" class="servo"', f'<joint name="j_upper" class="servo" range="{s[2]:.6f} {s[3]:.6f}"')
    if c["restitution_zeta"] is not None:
        src = src.replace('solref="0.01 1"', f'solref="0.01 {c["restitution_zeta"]}"')
    # meshes are referenced relative to the model dir: keep the file next to the original
    path = f"{root}/model/rl/_mech_{tag}_{os.getpid()}.xml"
    open(path, "w").write(src)
    return path


class InstrumentedCpu(CpuBackend):
    """CpuBackend + backlash, extra gear losses, cable force, and impact/actuator instrumentation."""

    def __init__(self, xml, n, c, rng):
        super().__init__(xml, n)
        self.c = c
        self.beta = D(c["backlash_deg"]) / 2.0          # half play
        self.m_side = np.zeros((n, 2))                    # motor-side angle (backlash state)
        self.extra_fric = c["gear_fric"]
        F = c["cable_n"] * rng.uniform(0.5, 1.0, n)       # per-episode magnitude
        az = rng.uniform(0, 2 * np.pi, n); dn = rng.uniform(0.0, 0.5, n)
        v = np.stack([np.cos(az), np.sin(az), -dn], 1); v /= np.linalg.norm(v, axis=1, keepdims=True)
        self.cable = v * F[:, None]
        self.cable_phase = rng.uniform(0, 2 * np.pi, n)
        self.t = 0
        self.lim_jid = [mujoco.mj_name2id(self.mjm, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ("j_lower", "j_upper")]
        self.f6 = np.zeros(6)
        self.reset_meas()

    def reset_meas(self):
        n = self.n
        self.meas = dict(tau=np.zeros((n, 2)), wpos=np.zeros((n, 2)), wneg=np.zeros((n, 2)), floorF=np.zeros(n),
                         floorJ=np.zeros(n), selfF=np.zeros(n), stopT=np.zeros((n, 2)),
                         over_back=np.zeros((n, 2)), over_with=np.zeros((n, 2)), speed=np.zeros((n, 2)))

    def set_params(self, idx, p):
        super().set_params(idx, p)
        for k, i in enumerate(idx.tolist()):
            m = self.models[i]
            if self.extra_fric is not None:
                m.dof_frictionloss[6:8] = self.extra_fric
            m.dof_damping[6:8] += self.c["extra_damp"]

    def set_state(self, idx, qpos, qvel):
        super().set_state(idx, qpos, qvel)
        for k, i in enumerate(idx.tolist()):
            self.m_side[i] = 0.0

    def control_step(self, cmd_buf, latency, servo, xfrc_chassis, use_graph=None):
        n = self.n
        cmd, lat, sv = cmd_buf.double().numpy(), latency.numpy(), servo.double().numpy()
        xf = xfrc_chassis.double().numpy()
        tau2, sat = np.zeros((n, 2)), np.zeros((n, 2))
        flags, mind = np.zeros((n, 4)), np.ones(n)
        M = self.meas
        for i, (m, d) in enumerate(zip(self.models, self.datas)):
            f = xf[i].copy()
            if self.c["cable_n"] > 0:   # force at the cable exit point, slowly varying +-30 %
                Fw = self.cable[i] * (1 + 0.3 * np.sin(0.7 * self.t * CTRL_DT + self.cable_phase[i]))
                R = d.xmat[1].reshape(3, 3)
                r = R @ CABLE_POINT + d.xpos[1] - d.xipos[1]
                f[:3] += Fw; f[3:] += np.cross(r, Fw)
            d.xfrc_applied[1] = f
            tp, b, kp, db = sv[i, :, 0], sv[i, :, 1], sv[i, :, 2], sv[i, :, 3]
            w0 = tp / b
            for s in range(DECIM):
                k = 0 if s >= lat[i] else (1 if s + DECIM >= lat[i] else 2)
                target = cmd[i, k]
                q, v = d.qpos[7:9].copy(), d.qvel[6:8].copy()
                e = target - q
                e = np.where(np.abs(e) <= db, 0.0, e - np.sign(e) * db)
                duty = np.clip(kp * e, -1.0, 1.0)
                tau = np.clip(tp * duty - b * v, -tp, tp)
                applied = tau.copy()
                if self.beta > 0:   # backlash as torque-reversal dead time (same model as backend_gpu.py)
                    for j in range(2):
                        dirn = np.sign(tau[j]); s_ = self.m_side[i, j]
                        if dirn != 0 and s_ * dirn >= self.beta - 1e-7:
                            self.m_side[i, j] = dirn * self.beta
                        else:
                            applied[j] = 0.0
                            if dirn != 0:
                                spd = max(abs(tau[j]) / tp[j], 0.05) * w0[j]
                                self.m_side[i, j] = np.clip(s_ + dirn * spd * PHYS_DT, -self.beta, self.beta)
                d.ctrl[:] = applied + b * v
                tau2[i] += tau * tau
                sat[i] += np.abs(tau) >= 0.999 * tp
                mujoco.mj_step(m, d)
                v1 = d.qvel[6:8]
                M["tau"][i] = np.maximum(M["tau"][i], np.abs(applied) / tp)
                pw = applied * v1 * PHYS_DT
                M["wpos"][i] += np.clip(pw, 0, None); M["wneg"][i] += np.clip(pw, None, 0)
                ratio = np.abs(v1) / w0
                M["speed"][i] = np.maximum(M["speed"][i], ratio)
                over = ratio > 1.1
                M["over_back"][i] += over & (applied * v1 < 0)
                M["over_with"][i] += over & (applied * v1 >= 0)
                fF = 0.0
                for ci in range(d.ncon):
                    c = d.contact[ci]
                    if c.dist > 0:
                        continue
                    a, bb = self.gcls[c.geom1], self.gcls[c.geom2]
                    if a < 0 or bb < 0:
                        continue
                    mujoco.mj_contactForce(m, d, ci, self.f6)
                    if a == 0 or bb == 0:
                        flags[i, a + bb - 1] = 1.0
                        fF += self.f6[0]
                    else:
                        flags[i, 3] = 1.0
                        mind[i] = min(mind[i], c.dist)
                        M["selfF"][i] = max(M["selfF"][i], self.f6[0])
                M["floorF"][i] = max(M["floorF"][i], fF)
                M["floorJ"][i] += fF * PHYS_DT
                if d.nefc:
                    lm = d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT
                    if lm.any():
                        for jid, fr in zip(d.efc_id[:d.nefc][lm], np.abs(d.efc_force[:d.nefc][lm])):
                            j = self.lim_jid.index(jid)
                            M["stopT"][i, j] = max(M["stopT"][i, j], fr)
        self.t += 1
        T = lambda x: torch.tensor(x, dtype=torch.float32)
        return dict(tau2=T(tau2 / DECIM), sat=T(sat / DECIM), flags=T(flags), mind=T(mind))


def snapshot(b):
    M = b.meas
    return {k: v.copy() for k, v in M.items()}


def run_chunk(job):
    name, n, seed = job
    torch.set_num_threads(1)
    c = CONDS[name]
    rng = np.random.default_rng(seed + 7)
    xml = variant_xml(args.root, c, f"{name}_{seed}")
    try:
        b = InstrumentedCpu(xml, n, c, rng)
    finally:
        os.remove(xml)
    env = StandupEnv(b, RANGES[c["ranges"]], f"{args.root}/model/rl/mass_properties.json", seed=seed,
                     episode_s=C.EVAL_EPISODE_S)
    from standup.policy import Actor
    sd = torch.load(args.ckpt, map_location="cpu", weights_only=False)["actor"]
    actor = Actor(); actor.load_state_dict(sd); actor.eval()
    if args.actor != "torch":
        from standup.embedded import EmbeddedActor
        actor = EmbeddedActor(sd, args.actor)
    tr = c["travel"]; lo = torch.tensor([D(tr[0]), D(tr[2])]); hi = torch.tensor([D(tr[1]), D(tr[3])])
    # --- placement: settled = resting contact pose (0.5 mm) instead of the 2-17 mm drop
    if c["init"] == "settled":
        st = b.state(); qpos = st["qpos"].clone(); qvel = torch.zeros_like(st["qvel"])
        b.set_state(torch.arange(n), qpos, qvel)
        z = b.lowest_z()
        qpos[:, 2] += -z + 0.0005
        b.set_state(torch.arange(n), qpos, qvel)
    q0 = b.state()["qpos"][:, 7:9].clone()
    # --- passive settle: servos hold the resting joint angles (servo powered, no policy)
    phases = {}
    n_settle = int(round(c["settle_s"] / CTRL_DT))
    hold = (q0 / CMD_LIMIT).clamp(-1, 1)
    for t in range(n_settle):
        env.step(hold)
    phases["settle"] = snapshot(b); b.reset_meas()
    # restart episode bookkeeping at policy start (the robot now rests in contact)
    for k_ in ("t", "dwell", "best_dwell", "hold", "hold_still"):
        getattr(env, k_).zero_()
    env.first_up.fill_(-1); env.succ.zero_(); env.ep_ret.zero_()
    for v in env.stats.values():
        v.zero_()
    # --- firmware target at arming
    qcmd = torch.zeros(n, 2) if c["init_cmd"] == "hold_pose" else q0.clamp(lo, hi)
    if c["init_cmd"] == "hold_pose":   # the processed target is what the firmware feeds back as prev_cmd
        fr = env.obs_hist.clone(); fr[:, :, 6:8] = qcmd[:, None, :] / CMD_LIMIT; env.obs_hist = fr
    obs = env.obs()
    finals = None
    step_rate = c["max_rate"] * CTRL_DT if c["max_rate"] > 0 else 1e9
    with torch.no_grad():
        for t in range(env.T):
            a = actor(obs).clamp(-1, 1)
            goal = torch.minimum(torch.maximum(a * CMD_LIMIT, lo), hi)
            qcmd = torch.minimum(torch.maximum(qcmd + (goal - qcmd).clamp(-step_rate, step_rate), lo), hi)
            obs, r, done, info = env.step(qcmd / CMD_LIMIT)
            if t == 49:
                phases["policy_first1s"] = snapshot(b); b.reset_meas()
            if "final" in info:
                finals = info["final"]
    phases["policy_rest"] = snapshot(b)
    f = finals
    pol_speed = np.maximum(phases["policy_first1s"]["speed"], phases["policy_rest"]["speed"])
    out = dict(cond=name, n=n, seed=seed,
               success=episode_success(f).float().tolist(), strict=episode_success_strict(f).float().tolist(),
               first_up_s=(f["first_up"].float() * CTRL_DT).tolist(), max_pen_mm=(f["max_pen"] * 1e3).tolist(),
               selfcol_steps=f["selfcol_steps"].tolist(), sat_frac=(f["sat_frac"] / env.T).tolist(),
               nonfinite=f["bad"].float().tolist(), limit_steps=f["limit_steps"].tolist(),
               pol_speed_ratio=pol_speed.max(1).tolist())
    for ph, M in phases.items():
        out[ph] = {k: (v.max(1) if v.ndim == 2 and k in ("tau", "speed", "stopT") else
                       v.sum(1) if v.ndim == 2 else v).tolist() for k, v in M.items()}
    return out


def wilson(k, n, z=1.96):
    ph = k / n; den = 1 + z * z / n
    c = (ph + z * z / (2 * n)) / den; h = z * np.sqrt(ph * (1 - ph) / n + z * z / (4 * n * n)) / den
    return (c - h, c + h)


def summarize(rs):
    cat = lambda f: np.concatenate([np.asarray(f(r), dtype=float) for r in rs])
    sc = cat(lambda r: r["success"]); n = len(sc); k = int(sc.sum())
    fu = cat(lambda r: r["first_up_s"])
    s = dict(episodes=n, success=k / n, wilson95=wilson(k, n), strict=float(cat(lambda r: r["strict"]).mean()),
             median_t_up_s=float(np.median(fu[fu >= 0])) if (fu >= 0).any() else None,
             selfcontact_eps=int((cat(lambda r: r["selfcol_steps"]) > 0).sum()),
             invalid_pen_eps=int((cat(lambda r: r["max_pen_mm"]) > 1.0).sum()),
             nonfinite=int(cat(lambda r: r["nonfinite"]).sum()),
             sat_frac=float(cat(lambda r: r["sat_frac"]).mean()))
    sub = {}
    for ph in ("settle", "policy_first1s", "policy_rest"):
        g = lambda k: cat(lambda r: r[ph][k])
        sub[ph] = dict(eps_overspeed=float(((g("over_back") + g("over_with")) > 0).mean()),
                       eps_overspeed_backdriven=float((g("over_back") > 0).mean()),
                       eps_overspeed_with_servo=float((g("over_with") > 0).mean()),
                       peak_speed_ratio=float(g("speed").max()), p95_speed_ratio=float(np.percentile(g("speed"), 95)),
                       peak_tau_ratio=float(g("tau").max()),
                       mean_pos_work_mJ=float(g("wpos").mean() * 1e3), mean_neg_work_mJ=float(g("wneg").mean() * 1e3),
                       peak_floor_force_N=float(g("floorF").max()), p95_floor_force_N=float(np.percentile(g("floorF"), 95)),
                       mean_floor_impulse_Ns=float(g("floorJ").mean()), peak_self_force_N=float(g("selfF").max()),
                       peak_stop_torque_Nm=float(g("stopT").max()), p95_stop_torque_Nm=float(np.percentile(g("stopT"), 95)))
    s["phases"] = sub
    return s


if __name__ == "__main__":
    os.makedirs(args.out, exist_ok=True)
    names = list(CONDS) if args.conds == "all" else args.conds.split(",")
    jobs = []
    for ci, nm in enumerate(names):
        for c0 in range(0, args.episodes, args.chunk):
            # seed keyed to the condition's fixed index in CONDS: matched episodes across runs and policies
            jobs.append((nm, min(args.chunk, args.episodes - c0), args.seed + 1000 * list(CONDS).index(nm) + c0))
    t0 = time.time()
    with mp.get_context("spawn").Pool(args.workers) as pool:
        recs = pool.map(run_chunk, jobs, chunksize=1)
    summ = {nm: summarize([r for r in recs if r["cond"] == nm]) for nm in names}
    out = dict(ckpt=args.ckpt, actor=args.actor, model="CPU full-hull reference + study instrumentation", conds={k: CONDS[k] for k in names},
               cable_point_chassis_m=CABLE_POINT.tolist(), seeds_from=args.seed, wall_s=time.time() - t0, summary=summ)
    json.dump(out, open(f"{args.out}/mech_summary.json", "w"), indent=1)
    json.dump(recs, open(f"{args.out}/mech_episodes.json", "w"))
    for nm, s in summ.items():
        po = s["phases"]
        print(f"{nm:28s} succ {s['success']*100:5.1f}% [{s['wilson95'][0]*100:4.1f}] t_up {s['median_t_up_s']} "
              f"settle_os {po['settle']['eps_overspeed']:.2f} pol1s_os {po['policy_first1s']['eps_overspeed']:.2f} "
              f"(back {po['policy_first1s']['eps_overspeed_backdriven']:.2f}) rest_os {po['policy_rest']['eps_overspeed']:.2f} "
              f"pk {max(po['policy_first1s']['peak_speed_ratio'], po['policy_rest']['peak_speed_ratio']):.2f} "
              f"selfc {s['selfcontact_eps']} pen {s['invalid_pen_eps']} nan {s['nonfinite']}")
