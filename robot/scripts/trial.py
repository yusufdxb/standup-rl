"""One bounded physical policy trial: WS heartbeat, full telemetry log, firmware recording, then a summary.

  trial.py --host IP [--max-s 30] [--stand-hold-s 5] [--note TEXT]

Sequence: firmware record_start, arm, start (RUNNING, the on-board policy controls the servos). Ends at the
first of: STANDING held for --stand-hold-s, the robot leaving RUNNING (fault, F_SELFRIGHT after the firmware's
attempt limit, comm loss), --max-s, or Ctrl-C. Always disarms. Writes records/trials/<stamp>/ with
telemetry.jsonl (every WS frame), the firmware log, and summary.json. The heartbeat uses one persistent
WebSocket (per-request HTTP heartbeats can stall for over 1 s on Wi-Fi).
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from standup_robot.client import Robot  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True)
    ap.add_argument("--max-s", type=float, default=30)
    ap.add_argument("--stand-hold-s", type=float, default=5)
    ap.add_argument("--note", default="")
    ap.add_argument("--start-roll", type=float, default=None, help="required pre-arm roll (rad); refuse outside +-tol")
    ap.add_argument("--start-tol", type=float, default=0.04)
    ap.add_argument("--start-pitch-tol", type=float, default=0.05)
    ap.add_argument("--start-up", default=None, help="expected body-frame up axis at start, e.g. 0,1,0; gate on the gravity direction")
    ap.add_argument("--start-angle-tol", type=float, default=12.0, help="deg, gate on the POST-ARM orientation (joints at neutral)")
    ap.add_argument("--pre-angle-tol", type=float, default=60.0, help="deg, coarse pre-arm check against --start-up")
    ap.add_argument("--probe", action="store_true", help="arm, settle at neutral, record the post-arm orientation, disarm (no policy)")
    ap.add_argument("--profile", type=Path, default=None, help="config profile JSON applied (and read back) before arming")
    ap.add_argument("--continuous", action="store_true",
                    help="stay in RUNNING after standing: the on-board supervisor recovers from each new fall until "
                         "max-s, an interrupt (SIGINT/SIGTERM), or a fault; events are logged to meta['events']")
    ap.add_argument("--stop-file", type=Path, default=None,
                    help="end the run (disarm, then save and archive as usual) when this file appears")
    ap.add_argument("--stop-after-falls", type=int, default=0,
                    help="continuous: end once this many falls have occurred and the robot is standing again")
    ap.add_argument("--out-root", type=Path, default=None, help="parent directory for the run record (default records/trials)")
    ap.add_argument("--keep-onboard-log", action="store_true", help="do not delete the on-board log after a verified download")
    a = ap.parse_args()
    import websocket

    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGHUP, _stop)

    r = Robot(a.host)
    s = r.status()
    if s["state"] != "DISARMED" or s["faults"]:
        raise SystemExit(f"need DISARMED without faults (state {s['state']}, faults {s['faults']!r})")
    profile = None
    if a.profile:
        profile = json.loads(a.profile.read_text())
        patch = {k: v for k, v in profile.items() if not k.startswith("_")}
        res = r.set_config(patch)
        c = r.config()
        bad = [(i, k) for i, sv in enumerate(patch.get("servo", [])) for k, v in sv.items() if abs(c["servo"][i][k] - v) > 1e-6]
        bad += [k for k, v in patch.get("selfright", {}).items() if abs(c["selfright"][k] - v) > 1e-6]
        bad += [k for k, v in patch.items() if not isinstance(v, (list, dict)) and c.get(k) != v]
        if not res.get("ok") or bad:
            raise SystemExit(f"profile not applied: {res.get('msg', '')} mismatches {bad}")
        print(f"profile {a.profile.name} applied and verified", flush=True)
    t_pre = r.telemetry()
    if a.start_roll is not None and (abs(t_pre["roll"] - a.start_roll) > a.start_tol or abs(t_pre["pitch"]) > a.start_pitch_tol):
        raise SystemExit(f"START POSE REJECTED: roll {t_pre['roll']:+.3f} (want {a.start_roll:+.2f}+-{a.start_tol}), "
                         f"pitch {t_pre['pitch']:+.3f} (want 0+-{a.start_pitch_tol}); nothing armed")
    if a.start_up:
        import math
        u = [float(x) for x in a.start_up.split(",")]; nu = math.sqrt(sum(x * x for x in u))
        g = t_pre["acc"]; ng = math.sqrt(sum(x * x for x in g)) or 1.0
        ang = math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(u, g)) / (nu * ng)))))
        if ang > a.pre_angle_tol:
            raise SystemExit(f"START POSE REJECTED (pre-arm): body up {[round(x / ng, 2) for x in g]} is {ang:.1f} deg from "
                             f"{a.start_up} (coarse tol {a.pre_angle_tol}); nothing armed")
    out = (a.out_root or ROOT / "records" / "trials") / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    meta = {"note": a.note, "fw": s["fw"]["running"], "policy": s["policy"], "config": r.config(),
            "boots": s["sys"]["reset_history"]["boots"], "pre_roll": t_pre["roll"], "pre_pitch": t_pre["pitch"], "pre_acc": t_pre["acc"], "start_up": a.start_up,
            "profile": {"file": str(a.profile), "content": profile} if profile else None, "t_host_start": time.time()}
    twins = sorted((ROOT / "wt" / "digital-twin" / "twin" / "records").glob("twin_*.jsonl"))
    if twins and time.time() - twins[-1].stat().st_mtime < 10:
        meta["twin_record"] = str(twins[-1])  # same host clock as telemetry _rx
    frames, lock, stop = [], threading.Lock(), threading.Event()
    ws = None
    for _ in range(3):
        try:
            ws = websocket.create_connection(f"ws://{a.host}:81/", timeout=3)
            break
        except Exception as e:  # noqa: BLE001
            print(f"WS connect retry: {e}", flush=True)
    if ws is None:
        raise SystemExit("WS connect failed")
    ws.settimeout(0.2)
    ws.send('{"auth":"' + r.token + '"}')

    def hb():
        nxt = 0.0
        while not stop.is_set():
            if time.time() >= nxt:
                try:
                    ws.send("hb")
                except Exception:  # noqa: BLE001
                    pass
                nxt = time.time() + 0.1
            try:
                m = json.loads(ws.recv())
                if m.get("type") == "t":
                    m["_rx"] = time.time()
                    with lock:
                        frames.append(m)
            except Exception:  # noqa: BLE001
                pass
    threading.Thread(target=hb, daemon=True).start()
    time.sleep(0.5)
    end_reason, t_run, t_stand = "?", None, None
    try:
        r.record_start()
        r.arm()
        t_arm = time.time()
        import math
        post = None
        while time.time() - t_arm < 3.0:  # joints move to neutral; wait until the body is still
            time.sleep(0.05)
            with lock:
                recent = [m for m in frames if m["_rx"] >= max(t_arm + 0.3, time.time() - 0.5)]
            if len(recent) >= 5 and all(max(abs(x) for x in m["gyro"]) < 0.05 for m in recent):
                post = recent[-1]
                break
        if post is None:
            raise RuntimeError("post-arm: body did not settle within 3 s")
        g = post["acc"]; ng = math.sqrt(sum(x * x for x in g)) or 1.0
        meta["post_acc"] = g; meta["post_roll"] = post["roll"]; meta["post_pitch"] = post["pitch"]
        meta["post_tilt_deg"] = round(math.degrees(math.acos(max(-1.0, min(1.0, g[2] / ng)))), 1)
        msg = f"post-arm body up {[round(x / ng, 3) for x in g]} (tilt {meta['post_tilt_deg']} deg)"
        if a.start_up:
            u = [float(x) for x in a.start_up.split(",")]; nu = math.sqrt(sum(x * x for x in u))
            meta["post_angle_from_target_deg"] = round(math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(u, g)) / (nu * ng))))), 1)
            msg += f", {meta['post_angle_from_target_deg']} deg from target {a.start_up}"
        print(msg, flush=True)
        if a.probe:
            raise RuntimeError("probe only: post-arm orientation recorded")
        if a.start_up and meta["post_angle_from_target_deg"] > a.start_angle_tol:
            raise RuntimeError(f"START POSE REJECTED (post-arm): {meta['post_angle_from_target_deg']} deg > {a.start_angle_tol}")
        r.start()
        t_run = time.time()
        print(f"RUNNING (policy {s['policy']['name']}), max {a.max_s:.0f} s", flush=True)
        last_print = 0.0
        events = meta.setdefault("events", []) if a.continuous else None
        prev_sr = None
        while True:
            time.sleep(0.05)
            with lock:
                t = frames[-1] if frames else None
            if t is None or t["_rx"] < t_run:
                if time.time() - t_run > 2:
                    end_reason = "no telemetry"; break
                continue
            if time.time() - t["_rx"] > 2.0:  # robot silent (reset, power loss, link down): do not run on a stale frame
                end_reason = f"telemetry lost for {time.time() - t['_rx']:.1f} s"; break
            sr = t.get("sr") or {}
            standing = bool(sr.get("standing"))
            if t["state"] != "RUNNING":
                end_reason = f"left RUNNING: state {t['state']} faults {t['faults']!r}"; break
            if a.continuous:
                cur = (standing, sr.get("attempt"), sr.get("failures"))
                if prev_sr is not None and cur != prev_sr:
                    kind = ("STOOD" if standing else "FALL") if cur[0] != prev_sr[0] else "TIMEOUT" if (cur[2] or 0) > (prev_sr[2] or 0) else "ATTEMPT"
                    ev = dict(t=round(time.time() - t_run, 2), kind=kind, attempt=cur[1], failures=cur[2])
                    events.append(ev)
                    print(f"  EVENT {ev}", flush=True)
                prev_sr = cur
            if standing and t_stand is None:
                t_stand = time.time()
                print(f"  STANDING at {t_stand - t_run:.2f} s (attempt {sr.get('attempt')})", flush=True)
            if not standing:
                t_stand = None
            if (a.continuous and a.stop_after_falls and standing
                    and sum(e["kind"] == "FALL" for e in events) >= a.stop_after_falls):
                end_reason = f"target reached: {a.stop_after_falls} falls, standing"; break
            if t_stand and not a.continuous and time.time() - t_stand >= a.stand_hold_s:
                end_reason = f"standing held {a.stand_hold_s:.0f} s"; break
            if time.time() - t_run > a.max_s:
                end_reason = "time limit"; break
            if a.stop_file and a.stop_file.exists():
                end_reason = "stopped (stop file)"; break
            if time.time() - last_print > 1:
                print(f"  {time.time() - t_run:5.1f}s roll={t['roll']:+.2f} pitch={t['pitch']:+.2f} "
                      f"q_cmd={t['q_cmd']} attempt={sr.get('attempt')} fails={sr.get('failures')}", flush=True)
                last_print = time.time()
    except KeyboardInterrupt:
        end_reason = "interrupted"
    except RuntimeError as e:
        end_reason = str(e)
    finally:
        disarm_note = "DISARMED"
        try:
            r.disarm()
        except Exception as e:  # noqa: BLE001  robot unreachable (reset): it boots DISARMED; still save the record
            disarm_note = f"disarm request failed ({type(e).__name__}); robot unreachable"
        finally:
            time.sleep(0.5)
            stop.set()
            time.sleep(0.3)
            try:
                ws.close()
            except Exception:  # noqa: BLE001
                pass
    print(f"END: {end_reason}; {disarm_note}", flush=True)
    log_name = None
    try:
        log_name = r.record_stop()["name"]
        blob = r.download_log(log_name)
        listed = {x["name"]: x["bytes"] for x in r.logs()}.get(log_name)
        (out / log_name).write_bytes(blob)
        import hashlib
        same = hashlib.sha256((out / log_name).read_bytes()).hexdigest() == hashlib.sha256(blob).hexdigest()
        if listed == len(blob) and same and not a.keep_onboard_log:
            r.delete_log(log_name)
            print(f"on-board log {log_name} archived ({len(blob)} B, verified) and deleted on the robot", flush=True)
        else:
            print(f"on-board log {log_name} kept on the robot (listed {listed} B, got {len(blob)} B, hash ok {same})", flush=True)
    except Exception as e:  # noqa: BLE001
        print(f"firmware log download failed: {e}", flush=True)
    with (out / "telemetry.jsonl").open("w") as f:
        for m in frames:
            f.write(json.dumps(m) + "\n")
    run = [m for m in frames if t_run and m["_rx"] >= t_run and m["state"] == "RUNNING"]
    s2 = r.status()
    summ = {"end_reason": end_reason, "frames": len(run), "duration_s": round(run[-1]["_rx"] - t_run, 2) if run else 0,
            "stood": any((m.get("sr") or {}).get("standing") for m in run),
            "first_standing_s": next((round(m["_rx"] - t_run, 2) for m in run if (m.get("sr") or {}).get("standing")), None),
            "attempts": max(((m.get("sr") or {}).get("attempt") or 0 for m in run), default=0),
            "faults_after": s2["faults"], "state_after": s2["state"],
            "boots_before": meta["boots"], "boots_after": s2["sys"]["reset_history"]["boots"],
            "min_loop_hz": min((m["loop_hz"] for m in run), default=None),
            "overruns": [run[0]["overruns"], run[-1]["overruns"]] if run else None,
            "imu_err": [run[0]["imu_err"], run[-1]["imu_err"]] if run else None,
            "max_abs_roll_pitch_rad": max((max(abs(m["roll"]), abs(m["pitch"])) for m in run), default=None),
            "firmware_log": log_name,
            "pre_roll": round(meta["pre_roll"], 3), "pre_pitch": round(meta["pre_pitch"], 3),
            "peak_roll_rate_rad_s": round(max((m["gyro"][0] for m in run), default=0), 2),
            "peak_roll_rad": round(max((m["roll"] for m in run), default=-9), 3)}
    import math
    st_idx = next((i for i, m in enumerate(run) if (m.get("sr") or {}).get("standing")), None)
    if st_idx is not None:
        hold = run[st_idx:]
        tilt = [math.degrees(math.hypot(m["roll"], m["pitch"])) for m in hold]
        mean = sum(tilt) / len(tilt)
        summ.update(hold_s=round(hold[-1]["_rx"] - hold[0]["_rx"], 2), hold_max_tilt_deg=round(max(tilt), 1),
                    hold_tilt_std_deg=round((sum((x - mean) ** 2 for x in tilt) / len(tilt)) ** 0.5, 2),
                    hold_dropouts=sum(1 for p, q in zip(hold, hold[1:]) if (p.get("sr") or {}).get("standing") and not (q.get("sr") or {}).get("standing")))
    if log_name and (out / log_name).exists():  # authoritative metrics: on-board 50 Hz log (WS frames can be skipped)
        from standup_robot.client import decode_log
        from standup_robot.trial_metrics import metrics
        summ["onboard"] = metrics(decode_log((out / log_name).read_bytes()))
    meta["t_host_end"] = time.time()
    json.dump({"meta": meta, "summary": summ}, (out / "summary.json").open("w"), indent=2)
    print(json.dumps(summ, indent=1))
    print(f"record: {out}")


if __name__ == "__main__":
    main()
