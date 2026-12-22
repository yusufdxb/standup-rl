"""Paired comparison of self-righting controllers on held-out seeds (protocol: docs/BASELINE_PROTOCOL.md).

    python src/baseline/compare_controllers.py --out results/baseline/heldout            # policy vs scripted
    python src/baseline/compare_controllers.py --ablation checkpoints/ablation --out results/ablation/heldout

Every controller runs in the same worlds: same seed, initial state, physical parameters and noise sequence. Writes
<out>_episodes.npz (one value per episode, metric and controller) and <out>_summary.json.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
import torch

from harness import (C, NOMINAL_HW, ROOT, VARIED, DeployedPolicy, Supervised, TorchActor, make_env, quat_to_mat, rollout, with_)
from standup.scripted import FACE_UP, FACES, ScriptedController

HELDOUT_SEED = 400_000
SECONDS = C.EVAL_EPISODE_S
CHUNK = 250
LATCH = 50                       # steps of upright and still (1.0 s), the robot trials' "stood"
SCRIPT = ROOT / "results/baseline/scripted_params.json"
all_mass = lambda k: dict(mass_scale={c: (k, k) for c in C._MASS_DR})
POSES = {"J_side_on": (0.0, -1.0, 0.0), "L_horn_up": (-0.857, -0.029, -0.521), "D_horn_down": (0.960, 0.029, 0.254)}
NOISE = dict(acc_noise=(0.08, 0.08), gyro_noise=(0.05, 0.05), acc_bias=(0.0, 0.3), gyro_bias=(0.0, 0.05),
             imu_tilt_deg=(3.0, 3.0), obs_delay_steps=(0, 1))
CAL = (0.07, 8.0)                # servo map: gain +-7 %, offset +-8 deg per joint
CONDS = {                        # name: (ranges, make_env options)
    "varied": (VARIED, {}),      # primary condition
    "varied_supervised": (VARIED, dict(supervised=True)),
    "varied_calib_com": (VARIED, dict(cal=CAL, com_mm=3.0)),
    "varied_dropped": (with_(VARIED, settle_prob=0.0), dict(settle=False)),
    "nominal": (NOMINAL_HW, {}),
    "friction_0.3": (with_(NOMINAL_HW, floor_friction=(0.3, 0.3)), {}),
    "friction_1.0": (with_(NOMINAL_HW, floor_friction=(1.0, 1.0)), {}),
    "mass_-10pct": (with_(NOMINAL_HW, **all_mass(0.90)), {}),
    "mass_+15pct": (with_(NOMINAL_HW, **all_mass(1.15)), {}),
    "com_3mm": (NOMINAL_HW, dict(com_mm=3.0)),
    "torque_0.12": (with_(NOMINAL_HW, peak_torque=(0.12, 0.12)), {}),
    "torque_0.19": (with_(NOMINAL_HW, peak_torque=(0.19, 0.19)), {}),
    "speed_400": (with_(NOMINAL_HW, no_load_speed_deg=(400.0, 400.0)), {}),
    "speed_600": (with_(NOMINAL_HW, no_load_speed_deg=(600.0, 600.0)), {}),
    "gear_friction_0.04": (with_(NOMINAL_HW, frictionloss=(0.04, 0.04)), {}),
    "latency_10ms": (with_(NOMINAL_HW, latency_ms=(10.0, 10.0)), {}),
    "latency_40ms": (with_(NOMINAL_HW, latency_ms=(40.0, 40.0)), {}),
    "sensor_noise": (with_(NOMINAL_HW, **NOISE), {}),
    "calibration_error": (NOMINAL_HW, dict(cal=CAL)),
    "cable_0.2N": (with_(NOMINAL_HW, cable_n=(0.2, 0.2), cable_prob=1.0), {}),
}
for _k, _v in POSES.items():
    CONDS[f"pose_{_k}_nominal"] = (NOMINAL_HW, dict(pose=_v, settle=False))
    CONDS[f"pose_{_k}_varied"] = (VARIED, dict(pose=_v, settle=False))
# secondary (protocol amendment 5), appended last so that the seeds of the conditions above do not change
CONDS["pose_J_settled_nominal"] = (NOMINAL_HW, dict(pose=POSES["J_side_on"]))
CONDS["pose_J_settled_varied"] = (VARIED, dict(pose=POSES["J_side_on"]))
ABLATION_CONDS = ("varied", "varied_calib_com", "varied_dropped", "nominal", "friction_0.3", "mass_+15pct",
                  "torque_0.12", "speed_400", "latency_40ms", "sensor_noise", "calibration_error")
METRICS = ("recovered", "stood_6s", "latched", "t_upright_s", "t_latch_s", "effort_to_latch", "effort_total",
           "refell", "max_tilt_after_latch_deg", "saturation", "start_face")
START_FACES = (*FACES, "upright")   # which body axis points up when the controller starts


def episode_metrics(rec, end):
    T, n = rec["tilt"].shape
    dt = C.CTRL_DT
    up = rec["tilt"] < C.UPRIGHT_TILT
    ok = (up & (rec["still"] > 0)).numpy()
    run, latch = np.zeros(n, int), np.full(n, -1)
    for t in range(T):
        run = np.where(ok[t], run + 1, 0)
        latch = np.where((latch < 0) & (run >= LATCH), t, latch)
    has = latch >= 0
    upn = up.numpy()
    t_up = np.where(upn.any(0), (upn.argmax(0) + 1) * dt, SECONDS)
    steps = np.arange(T)[:, None]
    e = rec["energy"].numpy()
    after = steps > np.where(has, latch, T)
    tilt = np.degrees(rec["tilt"].numpy())
    fell, r = np.zeros(n, bool), np.zeros(n, int)
    for t in range(T):
        r = np.where(after[t] & ~upn[t], r + 1, 0)
        fell |= r >= 5                                   # the firmware's 0.1 s fall confirmation
    return dict(recovered=end["success"].numpy().astype(float), latched=has.astype(float),
                stood_6s=(has & ((latch + 1) * dt <= 6.0)).astype(float), t_upright_s=t_up,
                t_latch_s=np.where(has, (latch + 1) * dt, SECONDS),
                effort_to_latch=(e * (steps <= np.where(has, latch, T))).sum(0), effort_total=e.sum(0),
                refell=fell.astype(float), max_tilt_after_latch_deg=np.where(has, np.where(after, tilt, 0).max(0), np.nan),
                saturation=end["sat"].numpy())


def wilson(k, n, z=1.96):
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [max(0.0, c - h), min(1.0, c + h)]


def paired_binary(a, b):
    """b - a with the Bonett-Price 95% interval for paired proportions, and the discordant counts."""
    n, only_a, only_b = len(a), int(((a > 0) & (b == 0)).sum()), int(((b > 0) & (a == 0)).sum())
    p1, p2 = (only_a + 1) / (n + 2), (only_b + 1) / (n + 2)
    h = 1.96 * np.sqrt((p1 + p2 - (p2 - p1) ** 2) / (n + 2))
    return dict(diff=float(b.mean() - a.mean()), ci95=[p2 - p1 - h, p2 - p1 + h], only_first=only_a, only_second=only_b)


def paired_mean(a, b, rng, reps=10_000):
    d = b - a
    boot = np.concatenate([d[rng.integers(0, len(d), (500, len(d)))].mean(1) for _ in range(reps // 500)])
    return dict(diff=float(d.mean()), ci95=np.percentile(boot, [2.5, 97.5]).tolist())


def summarize(m, names, pairs):
    n = len(m[names[0]]["recovered"])
    out = dict(n=n, controllers={}, paired={})
    for c in names:
        s = out["controllers"][c] = {}
        for k in ("recovered", "stood_6s", "latched", "refell"):
            s[k] = dict(rate=float(m[c][k].mean()), wilson95=wilson(m[c][k].sum(), n))
        for k in ("t_upright_s", "t_latch_s", "effort_to_latch", "effort_total", "saturation"):
            s[k] = dict(mean=float(m[c][k].mean()), median=float(np.median(m[c][k])), p90=float(np.percentile(m[c][k], 90)))
        t = m[c]["max_tilt_after_latch_deg"]
        t = t[np.isfinite(t)]
        s["max_tilt_after_latch_deg"] = dict(median=float(np.median(t)), p95=float(np.percentile(t, 95))) if len(t) else None
    rng = np.random.default_rng(0)
    for a, b in pairs:
        q = {k: paired_binary(m[a][k], m[b][k]) for k in ("recovered", "stood_6s", "refell")}
        q |= {k: paired_mean(m[a][k], m[b][k], rng) for k in ("t_latch_s", "t_upright_s", "effort_to_latch", "effort_total")}
        out["paired"][f"{b} - {a}"] = q
    out["by_start_face"] = {}
    for i, f in enumerate(START_FACES):
        w = m[names[0]]["start_face"] == i
        if w.any():
            out["by_start_face"][f] = dict(n=int(w.sum()), **{c: {k: float(m[c][k][w].mean()) for k in ("recovered", "stood_6s", "t_latch_s")}
                                                              for c in names},
                                           **{f"{b} - {a}": paired_binary(m[a]["recovered"][w], m[b]["recovered"][w]) for a, b in pairs})
    return out


def run_condition(name, n, seed0, ctrls, threads):
    ranges, opt = CONDS[name]
    opt = dict(opt); sup = opt.pop("supervised", False)
    res = {c: [] for c in ctrls}
    ci = list(CONDS).index(name)
    for k in range(0, n, CHUNK):
        for c, make in ctrls.items():
            env = make_env(ranges, min(CHUNK, n - k), seed0 + 1000 * ci + k // CHUNK, threads, **opt)
            ctl = make(env.N)
            up = quat_to_mat(env.b.state()["qpos"][:, 3:7])[:, 2]
            face = torch.where(up[:, 2] > np.cos(C.UPRIGHT_TILT), 4, (up @ FACE_UP.T).argmax(1)).numpy()
            m = episode_metrics(*rollout(env, Supervised(ctl, env.N) if sup else ctl, SECONDS))
            res[c].append(m | dict(start_face=face))
    return {c: {k: np.concatenate([r[k] for r in v]) for k in METRICS} for c, v in res.items()}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--episodes", type=int, default=1000)
    ap.add_argument("--conds", default="")
    ap.add_argument("--threads", type=int, default=3)
    ap.add_argument("--seed", type=int, default=HELDOUT_SEED)
    ap.add_argument("--ablation", default="", help="directory with <arm>_s<seed>.pt: evaluate these instead")
    a = ap.parse_args()
    torch.set_num_threads(1)
    if a.ablation:
        files = sorted(Path(a.ablation).glob("*_s*.pt"))
        ctrls = {f.stem: (lambda n, f=f: TorchActor(f)) for f in files}
        conds, pairs = a.conds.split(",") if a.conds else ABLATION_CONDS, []
    else:
        ctrls = {"policy": lambda n: DeployedPolicy(), "scripted": lambda n: ScriptedController.from_json(n, SCRIPT)}
        conds, pairs = a.conds.split(",") if a.conds else CONDS, [("policy", "scripted")]
    t0, summary, arrays = time.time(), {}, {}
    for name in conds:
        m = run_condition(name, a.episodes, a.seed, ctrls, a.threads)
        summary[name] = s = summarize(m, list(ctrls), pairs)
        arrays |= {f"{name}/{c}/{k}": v.astype(np.float32) for c, r in m.items() for k, v in r.items()}
        print(name, {c: (round(v["recovered"]["rate"], 3), round(v["stood_6s"]["rate"], 3),
                         round(v["t_latch_s"]["median"], 2), round(v["effort_to_latch"]["mean"], 2))
                     for c, v in s["controllers"].items()}, f"{time.time() - t0:.0f}s", flush=True)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(f"{a.out}_episodes.npz", **arrays)
    json.dump(dict(kind="simulated", seed=a.seed, episodes_per_condition=a.episodes, episode_s=SECONDS,
                   conditions=summary), open(f"{a.out}_summary.json", "w"), indent=1)
