"""Diagnostic, not part of the pre-registered comparison: why does the side-on hardware start look harder in simulation?

Runs the deployed policy from the measured J1-J5 body-up vectors (joints at neutral) with nominal parameters, with one
parameter group randomized at a time, and with all of them, and compares with the J1-J5 on-board logs. Tuning seeds.
Each configuration is run twice: settled for 1.5 s with the joints held at neutral, and started at the instant of
placement. NEITHER is the start state of J1-J5: those trials were armed only 0.04 to 0.10 s before the policy started, with
unknown joint angles (docs/BASELINE_PROTOCOL.md, amendment 6).

    python src/baseline/diagnose_side_on.py --out results/exploratory/side_on_diagnostic.json
"""
import argparse
import itertools
import json

import numpy as np
import torch

from compare_controllers import CAL, wilson
from harness import NOMINAL_HW, ROOT, VARIED, C, DeployedPolicy, make_env, quantize, with_

SEED = 280_000
UPS = [(0.028, -1.0, -0.007), (0.027, -0.999, -0.043), (0.026, -0.999, -0.041), (0.028, -1.0, 0.009), (0.026, -1.0, -0.012)]
LOG = np.dtype([("t_us", "<u4"), ("state", "u1"), ("flags", "u1"), ("exec_us", "<u2"), ("infer_us", "<u2"),
                ("faults", "<u2"), ("acc", "<f4", 3), ("gyro", "<f4", 3), ("roll", "<f4"), ("pitch", "<f4"),
                ("act", "<f4", 2), ("q_cmd", "<f4", 2), ("replay_idx", "<i4")])
g = lambda *names: with_(NOMINAL_HW, **{k: getattr(VARIED, k) for k in names})
CONFIGS = {
    "nominal": (NOMINAL_HW, {}),
    "friction": (g("floor_friction"), {}),
    "mass_com": (g("mass_scale", "total_mass_g"), {}),
    "servo_torque_speed": (g("peak_torque", "no_load_speed_deg"), {}),
    "servo_gain_deadband_inertia_gear": (g("kp_duty", "deadband_deg", "armature", "frictionloss", "extra_damp"), {}),
    "latency": (g("latency_ms", "obs_delay_steps"), {}),
    "backlash": (g("backlash_deg"), {}),
    "sensor_noise_bias_tilt": (g("acc_noise", "gyro_noise", "acc_bias", "gyro_bias", "imu_tilt_deg"), {}),
    "cable": (g("cable_n", "cable_prob"), {}),
    "calibration_error": (NOMINAL_HW, dict(cal=CAL)),
    "all_randomized": (VARIED, {}),
    "nominal_lower_joint_only": (NOMINAL_HW, dict(lower_only=True)),
    "nominal_speed_x1.25": (with_(NOMINAL_HW, no_load_speed_deg=(687.5, 687.5)), {}),
}


def describe(up_t, peak, still_up):
    n = len(peak)
    r = dict(n=n, peak_roll_rate_first_1s=dict(mean=float(peak.mean()), p5=float(np.percentile(peak, 5)), p95=float(np.percentile(peak, 95))))
    for s in (0.6, 1.0, 6.0):
        k = int((up_t <= s).sum()); r[f"first_upright_by_{s}s"] = dict(rate=k / n, wilson95=wilson(k, n))
    r["median_time_to_upright_s"] = float(np.median(up_t)) if np.isfinite(np.median(up_t)) else None
    r["standing_at_6s"] = dict(rate=float(still_up.mean()), wilson95=wilson(int(still_up.sum()), n))
    return r


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--n", type=int, default=60, help="episodes per start")
    ap.add_argument("--threads", type=int, default=3); a = ap.parse_args()
    torch.set_num_threads(1)
    pol, out = DeployedPolicy(), {}
    for settle, (name, (ranges, opt)) in itertools.product((True, False), CONFIGS.items()):
        opt = dict(opt); lower_only = opt.pop("lower_only", False)
        up_t, peak, stand = [], [], []
        for j, up in enumerate(UPS):
            env = make_env(ranges, a.n, SEED + j, a.threads, pose=up, settle=settle, jitter_deg=0.0, **opt)
            if lower_only:
                env.lo[:, 1], env.hi[:, 1] = -0.01, 0.01
            first, pk = torch.full((a.n,), float("inf")), torch.zeros(a.n)
            for t in range(300):
                _, _, _, info = env.step(pol(quantize(env.obs())))
                first = torch.where((info["tilt"] < C.UPRIGHT_TILT) & torch.isinf(first), (t + 1) * C.CTRL_DT, first)
                if t < 50:
                    pk = torch.maximum(pk, env.last_imu[:, 3].abs())
            up_t.append(first); peak.append(pk); stand.append(info["stable"])
        name = ('settled/' if settle else 'placed/') + name
        out[name] = describe(*(torch.cat(v).float().numpy() for v in (up_t, peak, stand)))
        o = out[name]
        print(f"{name:41s} upright by 0.6 s {o['first_upright_by_0.6s']['rate']:.2f}, 1 s {o['first_upright_by_1.0s']['rate']:.2f}, "
              f"standing at 6 s {o['standing_at_6s']['rate']:.2f}, peak roll rate {o['peak_roll_rate_first_1s']['mean']:.2f}", flush=True)
    hw = {}
    for line in open(ROOT / "records/trials/series.jsonl"):
        r = json.loads(line)
        if r["label"] in ("J1", "J2", "J3", "J4", "J5"):
            x = np.frombuffer(next((ROOT / r["dir"]).glob("run_*.bin")).read_bytes(), LOG)
            x = x[np.flatnonzero(x["state"] == 2)[0]:][:50]
            tilt = np.degrees(np.arccos(np.clip(x["acc"][:, 2] / np.linalg.norm(x["acc"], axis=1), -1, 1)))
            hw[r["label"]] = dict(peak_roll_rate=float(np.abs(x["gyro"][:, 0]).max()), t_upright_s=float((x["t_us"][tilt < 15][0] - x["t_us"][0]) / 1e6))
    out_hw = dict(kind="measured on the robot", trials=hw, stood=dict(k=5, n=5, exact_one_sided_95_lower=0.05 ** 0.2, exact_two_sided_95_lower=0.025 ** 0.2))
    print(out_hw)
    json.dump(dict(kind="simulated, tuning seeds", seed=SEED, configs=out, hardware=out_hw), open(a.out, "w"), indent=1, default=float)
