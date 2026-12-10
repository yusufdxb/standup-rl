"""Offline experiment replay: turn a records/trials/<stamp> directory into one time-synchronized track for the twin UI.

Sources, per robot-clock time (t_ms; on-board t_us/1000 is the same clock, checked: zero offset on 20261210_140128):
  - on-board log run_*.bin (50 Hz, LOG_DTYPE of robot/standup_robot/client.py) where it covers the time range,
  - host telemetry telemetry.jsonl (~17 Hz, drops) elsewhere. Supervisor fields (sr) exist only in host frames and are
    held from the latest host frame at or before each log sample.
Twin: body-frame up from core.UpFilter (MEASURED acc + gyro), joints COMMANDED q_cmd.
Sim: core.Sim driven by q_cmd, re-initialized from the twin pose at every policy hand-off (start of RUNNING and each
detected fall), mirrors the twin while not RUNNING. Nothing here talks to the robot.
"""
import glob
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from core import ROOT, Sim, TwinKinematics, UpFilter, rp_tilt_deg, swing_quat, tilt_deg, unit

LOG_DTYPE = np.dtype([   # copy of robot/standup_robot/client.py LOG_DTYPE (importing it pulls the robot client)
    ("t_us", "<u4"), ("state", "u1"), ("flags", "u1"), ("exec_us", "<u2"), ("infer_us", "<u2"), ("faults", "<u2"),
    ("acc", "<f4", 3), ("gyro", "<f4", 3), ("roll", "<f4"), ("pitch", "<f4"), ("act", "<f4", 2), ("q_cmd", "<f4", 2),
    ("replay_idx", "<i4")])
STATES = ["DISARMED", "ARMED_HOLD", "RUNNING", "CALIB", "SHADOW"]
GRID_HZ = 50.0
CACHE_VERSION = 1


def _label(trial_dir):
    s = ROOT / "records" / "trials" / "series.jsonl"
    rel = str(Path(trial_dir).resolve().relative_to(ROOT)) if Path(trial_dir).resolve().is_relative_to(ROOT) else ""
    if s.exists():
        for line in s.read_text().splitlines():
            if line.strip():
                j = json.loads(line)
                if j.get("dir") == rel:
                    return j.get("label") or ""
    return ""


def load_samples(trial_dir):
    """Merged sample list (dicts with t_ms, acc, gyro, roll, pitch, q_cmd, act, state, sr, src) sorted by t_ms."""
    d = Path(trial_dir)
    host = [json.loads(x) for x in (d / "telemetry.jsonl").read_text().splitlines() if x.strip()]
    host = [f for f in host if f.get("type") == "t" and "t_ms" in f and f.get("acc")]
    host.sort(key=lambda f: f["t_ms"])
    logs = [np.fromfile(b, LOG_DTYPE) for b in sorted(glob.glob(str(d / "run_*.bin")))]
    logs = [a for a in logs if len(a)]
    out, covered = [], []
    host_t = np.array([f["t_ms"] for f in host], float)
    for a in logs:
        t = a["t_us"].astype(np.float64) / 1000.0
        if len(t) > 1 and np.all(np.diff(t) > 0):
            covered.append((t[0], t[-1]))
            for k in range(len(a)):
                j = max(0, int(np.searchsorted(host_t, t[k], side="right")) - 1)
                h = host[j] if host else {}
                st = int(a["state"][k])
                out.append(dict(t_ms=float(t[k]), acc=a["acc"][k].tolist(), gyro=a["gyro"][k].tolist(),
                                roll=float(a["roll"][k]), pitch=float(a["pitch"][k]), q_cmd=a["q_cmd"][k].tolist(),
                                act=a["act"][k].tolist(), state=STATES[st] if st < len(STATES) else str(st),
                                sr=h.get("sr"), src="log"))
    for f in host:
        if not any(lo <= f["t_ms"] <= hi for lo, hi in covered):
            out.append(dict(t_ms=float(f["t_ms"]), acc=f["acc"], gyro=f.get("gyro"), roll=f.get("roll"),
                            pitch=f.get("pitch"), q_cmd=f.get("q_cmd"), act=f.get("act"), state=f.get("state"),
                            sr=f.get("sr"), src="host"))
    out.sort(key=lambda s: s["t_ms"])
    return out, host, covered


def events_from(samples, t0):
    """State changes, attempt changes, STOOD (standing latch rises) and FALL (standing latch drops while RUNNING)."""
    ev, prev = [], None
    falls = 0
    for s in samples:
        t = round((s["t_ms"] - t0) / 1000.0, 3)
        sr = s.get("sr") or {}
        cur = (s.get("state"), bool(sr.get("standing")), sr.get("attempt"))
        if prev is not None:
            if cur[0] != prev[0]:
                ev.append(dict(t=t, kind="state", text=cur[0]))
            if cur[1] and not prev[1]:
                ev.append(dict(t=t, kind="stood", text="STOOD"))
            if prev[1] and not cur[1] and cur[0] == "RUNNING" and prev[0] == "RUNNING":
                falls += 1
                ev.append(dict(t=t, kind="fall", text=f"FALL {falls}"))
            if cur[2] != prev[2] and cur[2]:
                ev.append(dict(t=t, kind="attempt", text=f"attempt {cur[2]}"))
        prev = cur
    return ev


def build(trial_dir, cache=True, grid_hz=GRID_HZ):
    trial_dir = Path(trial_dir).resolve()
    cpath = ROOT / "twin" / "build" / "trials" / f"{trial_dir.name}_v{CACHE_VERSION}.json"
    srcs = [trial_dir / "telemetry.jsonl", *map(Path, glob.glob(str(trial_dir / "run_*.bin"))),
            Path(__file__), ROOT / "twin" / "core.py"]
    if cache and cpath.exists() and cpath.stat().st_mtime > max(p.stat().st_mtime for p in srcs):
        return json.loads(cpath.read_text())
    samples, host, covered = load_samples(trial_dir)
    if not samples:
        raise SystemExit(f"no telemetry in {trial_dir}")
    t0 = samples[0]["t_ms"]
    upf = UpFilter()
    for s in samples:
        s["t"] = (s["t_ms"] - t0) / 1000.0
        g = s.get("gyro")
        s["up"] = upf.update(s["acc"], g if g and None not in g else None, s["t_ms"] / 1000.0)
    ts = np.array([s["t"] for s in samples])
    events = events_from(samples, t0)
    resync = sorted({e["t"] for e in events if e["kind"] == "fall" or (e["kind"] == "state" and e["text"] == "RUNNING")})

    kin, sim, simk = TwinKinematics(), Sim(), TwinKinematics()
    grid = np.arange(0.0, ts[-1] + 1e-9, 1.0 / grid_hz)
    G = dict(t=[], twin=[], sim=[], tilt=[], sim_tilt=[], sim_q=[], sim_mode=[])
    k_cmd, ri, sim_on = 0, 0, False
    q_of = lambda s: [float(v) if v is not None else 0.0 for v in (s.get("q_cmd") or [0.0, 0.0])]
    for tg in grid:
        i = max(0, int(np.searchsorted(ts, tg, side="right")) - 1)
        j = min(i + 1, len(samples) - 1)
        a, b = samples[i], samples[j]
        w = 0.0 if j == i else min(1.0, max(0.0, (tg - a["t"]) / max(1e-6, b["t"] - a["t"])))
        up = unit(a["up"] + w * (b["up"] - a["up"]))
        q = [x + w * (y - x) for x, y in zip(q_of(a), q_of(b))]
        tw = kin.pose_quat(swing_quat(up), q)
        running = a.get("state") == "RUNNING"
        # sim: re-init at hand-off, physics while RUNNING, mirror the twin otherwise
        while ri < len(resync) and resync[ri] <= tg:
            ri += 1
            sim.reset(0.0, 0.0, q, tg, quat=swing_quat(up))
            k_cmd = int(np.searchsorted(ts, tg, side="right"))
            sim_on = True
        if running and sim_on:
            while k_cmd < len(samples) and samples[k_cmd]["t"] <= tg:
                sim.command(samples[k_cmd]["t"], q_of(samples[k_cmd]))
                k_cmd += 1
            sim.advance_to(tg, max_steps=10 ** 6)
            sd = sim.d
            sb, sq = sim.poses(), [float(x) for x in sd.qpos[7:9]]
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, sd.qpos[3:7])
            st = tilt_deg(R.reshape(3, 3).T @ np.array([0.0, 0.0, 1.0]))
            mode = 1
        else:
            sim_on = False
            sb, sq, st, mode = tw, q, tilt_deg(up), 0
        G["t"].append(round(float(tg), 3))
        G["twin"].append([[round(x, 5) for x in p] for p in tw])
        G["sim"].append([[round(x, 5) for x in p] for p in sb])
        G["tilt"].append(round(tilt_deg(up), 2))
        G["sim_tilt"].append(round(st, 2))
        G["sim_q"].append([round(math.degrees(x), 2) for x in sq])
        G["sim_mode"].append(mode)

    D = math.degrees
    raw = dict(t=[round(s["t"], 3) for s in samples],
               src=[0 if s["src"] == "host" else 1 for s in samples],
               tilt_acc=[round(tilt_deg(s["acc"]), 2) for s in samples],
               tilt_fw=[round(rp_tilt_deg(s["roll"], s["pitch"]), 2) if s.get("roll") is not None else None
                        for s in samples],
               gyro=[round(D(float(np.linalg.norm(s["gyro"]))), 1) if s.get("gyro") and None not in s["gyro"] else None
                     for s in samples],
               q=[[round(D(x), 2) for x in q_of(s)] for s in samples],
               state=[s.get("state") for s in samples],
               standing=[bool((s.get("sr") or {}).get("standing")) for s in samples],
               attempt=[(s.get("sr") or {}).get("attempt") for s in samples])
    report = trial_dir / "continuous_report.json"
    out = dict(name=trial_dir.name, label=_label(trial_dir), duration=float(ts[-1]), t0_ms=t0,
               log_cover=[[round(float(lo - t0) / 1000.0, 3), round(float(hi - t0) / 1000.0, 3)] for lo, hi in covered],
               n_host=len(host), n_log=sum(1 for s in samples if s["src"] == "log"), grid_hz=grid_hz,
               resync=resync, events=events, grid=G, raw=raw,
               report=json.loads(report.read_text()) if report.exists() else None)
    if cache:
        cpath.parent.mkdir(parents=True, exist_ok=True)
        cpath.write_text(json.dumps(out, separators=(",", ":")))
    return out


if __name__ == "__main__":
    import sys
    import time
    t = time.time()
    o = build(sys.argv[1], cache="--no-cache" not in sys.argv)
    print(f"{o['name']} {o['label']} {o['duration']:.1f} s, host {o['n_host']} log {o['n_log']}, cover {o['log_cover']}, "
          f"events {len(o['events'])}, resync {len(o['resync'])}, {time.time() - t:.1f} s")
