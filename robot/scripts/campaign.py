#!/usr/bin/env python3
"""Final physical validation campaign runner (records every run, including failures).

Blocks (each block is started once, after the owner's confirmation; no per-trial commands):
  falls      one continuous session (max 15 min) until --target falls (default 50) and standing;
             the owner tips the robot in random directions. Re-run to add a session if needed.
  inverted   one continuous session until --target falls (default 10); the owner places the robot
             upside down each time. Every fall is classified from its orientation, so non-inverted
             placements are counted separately rather than silently included.
  joints     --target fixed-start trials (default 10) from non-neutral initial joint poses: the
             runner waits until the robot lies still (tilt > 45 deg, |gyro| < 0.05 rad/s for 3 s),
             then arms with the pose as hold pose (joints move there), and runs the policy. Lay the
             robot down after each stand; the next pose starts automatically.
  endurance  one continuous session of --minutes (default 15); the owner tips it at will.

Every run goes to records/campaign/<block>/<stamp>/ (trial.py layout) and one line per run to
records/campaign/campaign.jsonl. A block stops on any fault other than a completed run, so a failed
recovery is recorded and left for inspection instead of being retried automatically
(joints block: a failed recovery is recorded, the fault cleared, and the next pose follows).
Stop a running block early: touch records/campaign/STOP (the current run ends cleanly and is saved).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from standup_robot.client import Robot  # noqa: E402

PY = str(ROOT / "robot/.venv/bin/python")
CAMP = ROOT / "records/campaign"
STOP = CAMP / "STOP"
HOST = os.environ.get("STANDUP_HOST", "standup.local")
# Non-neutral initial joint poses (rad, within the calibrated limits lower -1.51..1.40, upper -1.27..1.55).
POSES = [(1.4, -1.27), (1.4, 1.55), (-1.51, -1.27), (-1.51, 1.55), (0.7, 0.8),
         (-0.8, -0.6), (0.7, -0.6), (-0.8, 0.8), (1.0, 0.0), (0.0, 1.2)]


def log(rec: dict):
    CAMP.mkdir(parents=True, exist_ok=True)
    rec["t_host"] = time.strftime("%Y-%m-%d %H:%M:%S")
    with (CAMP / "campaign.jsonl").open("a") as f:
        f.write(json.dumps(rec) + "\n")
    print("RECORD", json.dumps(rec), flush=True)


def newest(d: Path, before: set) -> Path | None:
    new = [p for p in d.iterdir() if p.is_dir() and p.name not in before] if d.exists() else []
    return max(new, key=lambda p: p.name) if new else None


def run_trial(block: str, args: list[str]) -> tuple[Path | None, dict]:
    out_root = CAMP / block
    out_root.mkdir(parents=True, exist_ok=True)
    before = {p.name for p in out_root.iterdir()}
    cmd = [PY, "-u", str(ROOT / "robot/scripts/trial.py"), "--host", HOST, "--out-root", str(out_root),
           "--stop-file", str(STOP)] + args
    print("RUN", " ".join(cmd[2:]), flush=True)
    subprocess.run(cmd, cwd=ROOT)
    d = newest(out_root, before)
    summ = json.loads((d / "summary.json").read_text()) if d and (d / "summary.json").exists() else {}
    return d, summ


def ready(r: Robot):
    s = r.status()
    if s["state"] != "DISARMED":
        raise SystemExit(f"robot not DISARMED ({s['state']})")
    return s


def classify(up):
    """Start-pose class from the body-frame up vector at the policy hand-off / landing."""
    x, y, z = up
    if z < -0.5:
        return "inverted"
    if abs(y) >= abs(x):
        return "side +Y up" if y > 0 else "side -Y up"
    return "lower horn up (-X up)" if x < 0 else "lower horn down (+X up)"


def continuous_block(block: str, target: int, max_s: float, note: str):
    """One continuous session (armed once). Ends at the fall target (standing again), the time limit,
    a fault (recorded, not retried) or records/campaign/STOP. Re-run the block to add a session."""
    r = Robot(HOST)
    ready(r)
    args = ["--continuous", "--profile", "robot/profiles/continuous.json", "--max-s", str(max_s),
            "--note", f"campaign {block}: {note}"]
    if target:
        args += ["--stop-after-falls", str(target)]
    d, summ = run_trial(block, args)
    rep = {}
    if d and (d / "telemetry.jsonl").exists():
        subprocess.run([PY, str(ROOT / "robot/scripts/continuous_report.py"), str(d)], cwd=ROOT)
        if (d / "continuous_report.json").exists():
            rep = json.loads((d / "continuous_report.json").read_text())
    falls = [e for e in rep.get("events", []) if e["kind"] == "fall"]
    s = summ.get("summary", {})
    prior = [json.loads(l) for l in (CAMP / "campaign.jsonl").read_text().splitlines()] if (CAMP / "campaign.jsonl").exists() else []
    cum = sum(x.get("falls", 0) for x in prior if x.get("block") == block) + len(falls)
    log(dict(block=block, dir=str(d.relative_to(ROOT)) if d else None, end=s.get("end_reason"),
             faults=s.get("faults_after"), duration_s=rep.get("duration_s"), falls=len(falls),
             recovered=sum(e["outcome"] == "stood" for e in falls),
             first_attempt=sum(e["outcome"] == "stood" and e["attempts"] == 1 for e in falls),
             unrecovered=[e["t_fall"] for e in falls if e["outcome"] != "stood"],
             classes=[classify(e["landed_up_body"]) for e in falls], block_cumulative_falls=cum))
    if s.get("faults_after"):
        print(f"SESSION ENDED ON FAULT {s.get('faults_after')!r}: recorded; inspect before the next session.")
    print(f"BLOCK {block}: {len(falls)} falls this session, {cum} in the block so far")


def wait_lying(timeout_s=600) -> list | None:
    """Read-only telemetry subscription; returns the body-frame up vector once the robot lies still."""
    import websocket
    ws = websocket.create_connection(f"ws://{HOST}:81/", timeout=3)
    t0, since = time.time(), None
    try:
        while time.time() - t0 < timeout_s and not STOP.exists():
            try:
                m = json.loads(ws.recv())
            except Exception:  # noqa: BLE001
                continue
            if m.get("type") != "t" or not m.get("acc"):
                continue
            a = m["acc"]; n = math.sqrt(sum(v * v for v in a)) or 1
            tilt = math.degrees(math.acos(max(-1, min(1, a[2] / n))))
            still = max(abs(g) for g in m["gyro"]) < 0.05
            if tilt > 45 and still:
                since = since or time.time()
                if time.time() - since >= 3:
                    return [round(v / n, 3) for v in a]
            else:
                since = None
    finally:
        ws.close()
    return None


def joints_block(target: int):
    poses = POSES[:target]
    for i, (ql, qu) in enumerate(poses, 1):
        if STOP.exists():
            break
        r = Robot(HOST)
        ready(r)
        print(f"[{i}/{len(poses)}] lay the robot down (any side) and let go; pose {ql:+.2f}, {qu:+.2f} starts 3 s after it is still", flush=True)
        up = wait_lying()
        if up is None:
            print("BLOCK PAUSED: robot not placed within 10 min"); return
        prof = json.loads((ROOT / "robot/profiles/continuous.json").read_text())
        prof["servo"][0]["hold_rad"], prof["servo"][1]["hold_rad"] = ql, qu
        prof["selfright"]["neutral_rate"] = 0  # fixed-start trial: end at the standing hold, as in J/L/D
        pf = CAMP / "joints" / f"pose_{i:02d}.json"
        pf.parent.mkdir(parents=True, exist_ok=True)
        pf.write_text(json.dumps(prof, indent=1))
        d, summ = run_trial("joints", ["--profile", str(pf), "--max-s", "20", "--note", f"campaign joints pose {ql},{qu}"])
        s, mt = summ.get("summary", {}), summ.get("meta", {})
        on = s.get("onboard", {})
        log(dict(block="joints", trial=i, pose=[ql, qu], placed_up=up, post_arm_up=mt.get("post_acc"),
                 placed_class=classify(up), dir=str(d.relative_to(ROOT)) if d else None, end=s.get("end_reason"),
                 stood=s.get("stood"), faults=s.get("faults_after"), t_upright_s=on.get("t_upright_s"),
                 t_standing_latch_s=on.get("t_standing_latch_s"), hold_max_tilt_deg=on.get("hold_max_tilt_deg")))
        if s.get("faults_after") and "SELFRIGHT" not in s.get("faults_after", ""):
            print(f"BLOCK STOPPED: fault {s.get('faults_after')!r}"); return
        if s.get("faults_after"):
            Robot(HOST).clear_faults()  # a failed recovery is a recorded result; continue with the next pose
    # restore the hold pose (neutral) for every later run
    Robot(HOST).set_config({"servo": [{"hold_rad": 0.0}, {"hold_rad": 0.0}]})
    c = Robot(HOST).config()
    print("hold pose restored:", [sv["hold_rad"] for sv in c["servo"]])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("block", choices=["falls", "inverted", "joints", "endurance"])
    ap.add_argument("--target", type=int, default=None)
    ap.add_argument("--minutes", type=float, default=15)
    a = ap.parse_args()
    STOP.unlink(missing_ok=True)
    if a.block == "falls":
        continuous_block("falls", a.target or 50, 900, "random-direction owner tip-overs")
    elif a.block == "inverted":
        continuous_block("inverted", a.target or 10, 900, "owner places the robot upside down")
    elif a.block == "joints":
        joints_block(a.target or 10)
    else:
        continuous_block("endurance", 0, a.minutes * 60, f"{a.minutes:.0f} min continuous operation")


if __name__ == "__main__":
    main()
