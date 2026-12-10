"""IMU replay check: feed a recorded MuJoCo episode to the robot's mock IMU, run SHADOW inference and
compare the on-chip pipeline with the recording.

Recording (replay/<run>/epN.npz): imu[T,6] (acc m/s^2, gyro rad/s, chassis frame, already clamped),
obs[T,24], act[T,2], q_cmd[T,2]. Tick k reads imu[k], builds frame(imu[k], q_cmd[k-1]) with q_cmd[-1] = 0,
infers act[k]; history reset fills 3 copies of the first frame.

The firmware log has no observation field, so obs is rebuilt from the logged inputs exactly as
make_frame does (acc in g, gyro / 8, previous logged q_cmd / CMD_LIMIT, newest frame first).
"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from . import contract
from .client import STATES, Robot, decode_log

SHADOW = STATES.index("SHADOW")


def load_episode(path: Path, steps: int | None = None) -> dict[str, np.ndarray]:
    z = np.load(path)
    T = len(z["imu"]) if steps is None else min(steps, len(z["imu"]))
    return {k: np.asarray(z[k][:T], np.float32) for k in ("imu", "obs", "act", "q_cmd")}


def replay_bytes(imu: np.ndarray) -> bytes:
    return np.ascontiguousarray(imu, dtype="<f4").tobytes()


def rebuild_obs(acc_g: np.ndarray, gyro: np.ndarray, q_cmd: np.ndarray) -> np.ndarray:
    T = len(acc_g)
    q_prev = np.vstack([np.zeros((1, 2), np.float32), q_cmd[:-1]])
    frames = np.hstack([acc_g, gyro * np.float32(contract.GYRO_SCALE),
                        q_prev / np.float32(contract.CMD_LIMIT)]).astype(np.float32)
    obs = np.empty((T, 24), np.float32)
    for k in range(T):
        hist = [frames[max(k - j, 0)] for j in range(3)]  # reset fills with the first frame
        obs[k] = np.concatenate(hist)
    return obs


def analyze(log: np.ndarray, ep: dict[str, np.ndarray], period_us: float = 20000) -> dict:
    """Align a decoded firmware log with the episode by replay sample index and report errors."""
    sel = log[(log["state"] == SHADOW) & (log["replay_idx"] >= 0)]
    idx = sel["replay_idx"].astype(np.int64)
    T = len(ep["imu"])
    out: dict = {"episode_steps": T, "logged_shadow_ticks": int(len(sel))}
    if len(sel) == 0:
        out["error"] = "no SHADOW ticks with a replay index in the log"
        return out
    dup = int(len(idx) - len(np.unique(idx)))
    contiguous = bool(np.array_equal(idx, np.arange(len(idx))))
    out.update(first_idx=int(idx[0]), last_idx=int(idx[-1]), duplicate_idx=dup, contiguous_from_0=contiguous,
               missing_idx=int(T - len(np.unique(idx[idx < T]))))
    n = min(len(sel), T)
    if not contiguous:  # compare only the contiguous prefix; obs rebuild needs consecutive ticks
        bad = np.nonzero(idx[:n] != np.arange(n))[0]
        n = int(bad[0]) if len(bad) else n
    s, e = sel[:n], {k: v[:n] for k, v in ep.items()}
    obs = rebuild_obs(s["acc"], s["gyro"], s["q_cmd"])
    imu_err = np.abs(np.hstack([s["acc"] * np.float32(contract.G), s["gyro"]]) - e["imu"])
    out.update(
        compared_steps=n,
        max_abs_imu_input_diff=float(imu_err.max()),
        max_abs_obs_diff=float(np.abs(obs - e["obs"]).max()),
        max_abs_act_diff=float(np.abs(s["act"] - e["act"]).max()),
        max_abs_q_cmd_diff=float(np.abs(s["q_cmd"] - e["q_cmd"]).max()),
        first_act_diff_above_1e4=(int(np.argmax(np.abs(s["act"] - e["act"]).max(1) > 1e-4))
                                  if (np.abs(s["act"] - e["act"]) > 1e-4).any() else None),
        infer_us={"mean": float(s["infer_us"].mean()), "max": int(s["infer_us"].max()),
                  "p99": float(np.percentile(s["infer_us"], 99))},
        exec_us={"mean": float(s["exec_us"].mean()), "max": int(s["exec_us"].max())},
        ticks_exec_over_period=int((s["exec_us"] > period_us).sum()),
        faults_during=int(np.bitwise_or.reduce(s["faults"].astype(np.int64))),
    )
    return out


def run_on_robot(r: Robot, ep: dict[str, np.ndarray], keep_replay: bool = False, log_out: Path | None = None) -> dict:
    """Upload, run SHADOW with recording, download the log and analyze. Mock IMU only; drives nothing."""
    st = r.status()
    cfg = r.config()
    if cfg["imu_backend"] != "mock":
        raise SystemExit("replay needs imu_backend=mock")
    if st["state"] != "DISARMED" or st["faults"]:
        raise SystemExit(f"robot must be DISARMED without faults (is {st['state']} faults={st['faults']!r})")
    warn = []
    if any(abs(s["hold_rad"]) > 0 for s in cfg["servo"]):
        warn.append("hold_rad != 0: start target differs from the recording (0)")
    if any(s["calibrated"] for s in cfg["servo"]):
        warn.append("a servo is calibrated: SHADOW uses its limits/rate instead of the nominal +-90 deg, no slew")
    pol = st.get("policy") or {}
    if not pol.get("loaded"):
        raise SystemExit("no policy loaded")
    warn.append(f"active policy {pol.get('name')} sha256 {pol.get('sha256', '')[:8]}: must be the recording's policy")
    T = len(ep["imu"])
    t1: dict = {}
    up = r.upload_replay(replay_bytes(ep["imu"]))
    rec_kb = cfg["record_kb"]
    t0 = r.telemetry()
    try:
        need = (T + 100) * 64
        if rec_kb * 1024 < need:
            r.set_config({"record_kb": min(128, -(-need // 1024))})
        r.record_start()
        res = r.shadow()
        if not res.get("ok"):
            raise SystemExit(f"shadow refused: {res}")
        end = time.time() + T / 50.0 * 1.5 + 5
        while time.time() < end:
            t = r.telemetry()
            if t["state"] != "SHADOW":
                break
            time.sleep(0.25)
        t1 = r.telemetry()
        if t1["state"] == "SHADOW":
            r.stop()
    finally:
        if r.telemetry()["state"] == "SHADOW":
            r.disarm()
        try:
            name = r.record_stop()["name"]
        finally:  # always restore the operator's buffer size and remove the replay, even if saving failed
            if rec_kb != r.config()["record_kb"]:
                r.set_config({"record_kb": rec_kb})
            if not keep_replay:
                r.clear_replay()
    blob = r.download_log(name)
    if log_out:
        log_out.write_bytes(blob)
    rep = analyze(decode_log(blob), ep, 1e6 / max(1, cfg["control_hz"]))
    rep.update(upload=up, log=name, replay_done=bool(t1.get("replay_done")), final_state=t1["state"],
               final_faults=t1["faults"], shadow_nominal=t1.get("shadow_nominal"),
               deadline_overruns_during=int(t1["overruns"]) - int(t0["overruns"]), warnings=warn)
    return rep
