"""Long-duration control-loop soak in SHADOW (no servo output). Polls telemetry and reports loop stability.

STANDUP_HOST=... robot/.venv/bin/python robot/scripts/soak.py --minutes 30 --out docs/measurements/soak_shadow.json
Requires DISARMED, no latched faults and a loaded policy. Stops SHADOW at the end (or on Ctrl-C)."""
import argparse, json, os, time
from standup_robot.client import Robot

ap = argparse.ArgumentParser()
ap.add_argument("--minutes", type=float, default=30)
ap.add_argument("--period", type=float, default=2.0)
ap.add_argument("--out", required=True)
a = ap.parse_args()
r = Robot(os.environ.get("STANDUP_HOST", "standup.local"))
st0 = r.status()
r.reset_stats()
t0 = r.telemetry()
res = r.shadow()
if not res.get("ok"):
    raise SystemExit(f"shadow refused: {res}")
samples, errors = [], 0
end = time.time() + a.minutes * 60
try:
    while time.time() < end:
        try:
            t = r.telemetry()
            samples.append({k: t.get(k) for k in ("t_ms", "iter", "state", "mode", "faults", "overruns", "jit_max", "jit_rms",
                                                   "exec_avg", "exec_max", "inf_mean", "inf_max", "loop_hz", "heap",
                                                   "heap_min", "rssi", "shadow_refused", "pwm_on")})
            if t.get("state") != "SHADOW":
                print("left SHADOW:", t.get("state"), t.get("faults"))
                break
        except Exception as e:  # Wi-Fi hiccup: count, keep going (the control loop does not depend on it)
            errors += 1
        time.sleep(a.period)
finally:
    try:
        if r.telemetry().get("state") == "SHADOW":
            r.stop()
    except Exception:
        pass
s = [x for x in samples if x.get("iter") is not None]
first, last = s[0], s[-1]
dur = (last["t_ms"] - first["t_ms"]) / 1000
summ = dict(fw=st0["fw"]["running"]["version"], policy=st0.get("policy", {}).get("name"),
            policy_sha256=st0.get("policy", {}).get("sha256"), minutes_requested=a.minutes, duration_s=dur,
            ticks=last["iter"] - first["iter"], expected_ticks=round(dur * 50),
            loop_hz_min=min(x["loop_hz"] for x in s), loop_hz_max=max(x["loop_hz"] for x in s),
            overruns_total=last["overruns"], jitter_max_us=max(x["jit_max"] for x in s),
            jitter_rms_us_max=max(x["jit_rms"] for x in s), exec_max_us=max(x["exec_max"] for x in s),
            infer_mean_us=last["inf_mean"], infer_max_us=max(x["inf_max"] for x in s),
            heap_min_bytes=min(x["heap_min"] for x in s), heap_first=first["heap"], heap_last=last["heap"],
            faults_seen=sorted({x["faults"] for x in s if x["faults"]}), final_state=last["state"],
            shadow_refused=last["shadow_refused"], pwm_on_ever=any(x["pwm_on"] for x in s),
            telemetry_poll_errors=errors, samples=len(s))
json.dump(dict(summary=summ, samples=samples), open(a.out, "w"), indent=1)
print(json.dumps(summ, indent=1))
