"""Sustained on-device stress: control rate x inference format, with WebSocket telemetry and HTTP polling.

    STANDUP_HOST=... python robot/hil/stress.py --seconds 60 --out docs/measurements/stress.json
Uses the mock IMU/servo backends. Each condition: reboot at the target rate, upload a 24-64-64-2 tanh policy
(the training Actor's shape), arm + start with heartbeats, reset stats, run, read final telemetry.
"""
import argparse
import json
import threading
import time

from standup_robot.client import Robot
from standup_robot.hil_common import MOCK_CFG  # noqa: F401  (kept in one place)
from standup_robot.policy_format import random_policy


def condition(r, hz, q8, seconds):
    st = r.status()
    res = r.set_config({**MOCK_CFG, "control_hz": hz})
    if res["reboot_required"]:
        r.reboot()
        r.wait_rebooted(st["sys"]["uptime_s"])
    r.inject("none")
    r.clear_faults()
    pol = random_policy((64, 64), seed=5, quantized=q8, name=f"stress-{'q8' if q8 else 'f32'}", control_hz=hz)
    r.upload_policy(pol.to_bytes())
    r.start_heartbeat(0.2)
    r.arm()
    r.start()
    time.sleep(1.0)
    r.reset_stats()
    stop = threading.Event()
    http_n = [0, 0]

    def poll():
        while not stop.is_set():
            try:
                r.telemetry()
                http_n[0] += 1
            except Exception:
                http_n[1] += 1
            time.sleep(0.2)
    th = threading.Thread(target=poll, daemon=True)
    th.start()
    frames = r.stream(seconds)
    stop.set()
    th.join()
    end = r.telemetry()
    r.disarm()
    r.stop_heartbeat()
    run = [f for f in frames if f["state"] == "RUNNING"]
    rx = [b["_rx"] - a["_rx"] for a, b in zip(frames, frames[1:])]
    return {
        "control_hz": hz, "format": "q8" if q8 else "float32", "seconds": seconds,
        "final_state": end["state"], "faults": end["faults"],
        "loop_hz_measured": end["loop_hz"], "iterations": end["iter"], "overruns": end["overruns"],
        "jitter_rms_us": end["jit_rms"], "jitter_max_us": end["jit_max"],
        "exec_avg_us": end["exec_avg"], "exec_max_us": end["exec_max"],
        "inference_last_us": end["inf_us"], "inference_max_us": end["inf_max"],
        "heap_free": end["heap"], "heap_min_since_boot": end["heap_min"], "rssi": end["rssi"],
        "ws_frames": len(frames), "ws_frames_running": len(run),
        "ws_max_gap_s": max(rx) if rx else None, "http_polls_ok": http_n[0], "http_poll_errors": http_n[1],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--rates", type=int, nargs="+", default=[25, 50, 100])
    ap.add_argument("--out")
    a = ap.parse_args()
    r = Robot()
    results = []
    for hz in a.rates:
        for q8 in (False, True):
            res = condition(r, hz, q8, a.seconds)
            print(json.dumps(res), flush=True)
            results.append(res)
    st = r.status()
    out = {"firmware": st["fw"]["running"], "chip": st["sys"]["chip"], "results": results}
    if a.out:
        open(a.out, "w").write(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
