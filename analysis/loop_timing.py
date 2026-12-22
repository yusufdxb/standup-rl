#!/usr/bin/env python3
"""Control-loop timing of a recorded session, from its telemetry.jsonl (standard library only).

    python3 -I analysis/loop_timing.py records/trials/20261210_140128

exec_avg is the firmware's running average of the time spent in one control tick (IMU read, inference, supervisor,
servo output): avg = 0.99 avg + 0.01 tick. It needs a few seconds to settle after the policy starts, so the first
10 s of RUNNING are left out. exec_max and overruns count from boot, so only the change in overruns is reported.
"""
import json
import statistics
import sys
from pathlib import Path

PERIOD_US = 20_000  # 50 Hz
SETTLE_MS = 10_000

frames = [json.loads(line) for line in (Path(sys.argv[1]) / "telemetry.jsonl").open()]
run = [f for f in frames if f.get("type") == "t" and f["state"] == "RUNNING"]
settled = [f for f in run if f["t_ms"] >= run[0]["t_ms"] + SETTLE_MS]
tick = [f["exec_avg"] for f in settled]
inference = [f["inf_us"] for f in settled]
median = statistics.median(tick)
print(f"physical IMU: {not any(f['sim'] for f in run)}; control ticks in RUNNING: {run[-1]['iter'] - run[0]['iter']}")
print(f"tick, running average: median {median / 1000:.2f} ms, range {min(tick) / 1000:.2f} to {max(tick) / 1000:.2f} ms, "
      f"{100 * median / PERIOD_US:.1f}% of the 20 ms period ({len(tick)} frames)")
print(f"inference, single ticks: median {statistics.median(inference) / 1000:.2f} ms, max {max(inference) / 1000:.2f} ms")
print(f"ticks longer than 20 ms during RUNNING: {run[-1]['overruns'] - run[0]['overruns']}")
