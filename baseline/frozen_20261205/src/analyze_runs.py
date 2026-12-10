"""Summarise TensorBoard runs: wall-clock and env steps to reach success thresholds, final metrics.

python analyze_runs.py <root> <run1> [<run2> ...]  -> prints table, writes bench/learning_<first>.json
"""
import sys, json
import numpy as np
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

root, runs = sys.argv[1], sys.argv[2:]
out = {}
for r in runs:
    ea = EventAccumulator(f"{root}/runs/{r}", size_guidance={"scalars": 0}); ea.Reload()
    s = ea.Scalars("episode/physical_success_rate")
    sps = ea.Scalars("perf/env_steps_per_s_end_to_end")
    t0 = s[0].wall_time if s else 0
    rec = dict(final_success=s[-1].value if s else None, steps=s[-1].step if s else None,
               wall_s=(s[-1].wall_time - t0) if s else None, median_sps=float(np.median([x.value for x in sps])),
               nonfinite=ea.Scalars("health/nonfinite_resets_total")[-1].value,
               gpu_util=float(np.median([x.value for x in ea.Scalars("perf/gpu_util_pct")])),
               gpu_mem_mib=float(max(x.value for x in ea.Scalars("perf/gpu_mem_used_mib"))))
    for th in (0.5, 0.8, 0.9, 0.95):
        hit = next((x for x in s if x.value >= th), None)
        rec[f"to_{int(th*100)}pct"] = None if hit is None else dict(steps_M=hit.step / 1e6, wall_s=hit.wall_time - t0)
    out[r] = rec
    f = lambda d: "-" if d is None else f"{d['steps_M']:.1f}M/{d['wall_s']:.0f}s"
    print(f"{r:28s} final {rec['final_success']:.3f} sps {rec['median_sps']:,.0f} gpu {rec['gpu_util']:.0f}% "
          f"mem {rec['gpu_mem_mib']:.0f}MiB nan {rec['nonfinite']:.0f} | 50% {f(rec['to_50pct'])} 80% {f(rec['to_80pct'])} "
          f"90% {f(rec['to_90pct'])} 95% {f(rec['to_95pct'])}")
json.dump(out, open(f"{root}/bench/learning_{runs[0]}.json", "w"), indent=1)
