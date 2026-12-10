"""Trial metrics from the on-board 50 Hz log (complete even when Wi-Fi drops telemetry frames)."""
from __future__ import annotations

import numpy as np

RUNNING = 2


def metrics(log: np.ndarray, upright_deg: float = 15.0, still_rad_s: float = 0.5, hold_s: float = 1.0) -> dict:
    run = log[log["state"] == RUNNING]
    if len(run) == 0:
        return {"onboard_frames": 0}
    t = (run["t_us"].astype(np.int64) - int(run["t_us"][0])) / 1e6
    # Tilt from the measured gravity vector. The firmware roll/pitch is a complementary filter
    # (alpha ~0.98, ~1 s lag) and hypot(roll, pitch) is not the tilt angle at large angles, so it
    # reported upright ~1.7 s late (L4: acc tilt 1.6 deg at 1.2 s, filter 75 deg). Kept as fw_*.
    acc = run["acc"].astype(np.float64)
    tilt = np.degrees(np.arccos(np.clip(acc[:, 2] / np.maximum(np.linalg.norm(acc, axis=1), 1e-6), -1, 1)))
    fw_tilt = np.degrees(np.hypot(run["roll"], run["pitch"]))
    still = np.abs(run["gyro"]).max(1) < still_rad_s
    ok = (tilt < upright_deg) & still
    up = np.flatnonzero(tilt < upright_deg)
    above = np.flatnonzero(tilt >= upright_deg)  # settled: upright from here to the end of RUNNING
    settled = (above[-1] + 1 if len(above) else 0) if tilt[-1] < upright_deg else None
    fw_up = np.flatnonzero(fw_tilt < upright_deg)
    latch = None
    start = None
    for i in range(len(run)):  # firmware rule: upright and still continuously for hold_s
        if ok[i]:
            start = t[i] if start is None else start
            if t[i] - start >= hold_s:
                latch = i
                break
        else:
            start = None
    out = {"onboard_frames": int(len(run)), "onboard_duration_s": round(float(t[-1]), 2),
           "pre_roll_onboard": round(float(log["roll"][0]), 3),
           "peak_roll_rad": round(float(run["roll"].max()), 3),
           "peak_roll_rate_rad_s": round(float(run["gyro"][:, 0].max()), 2),
           "t_upright_s": round(float(t[up[0]]), 2) if len(up) else None,
           "t_upright_settled_s": round(float(t[settled]), 2) if settled is not None else None,
           "fw_t_upright_s": round(float(t[fw_up[0]]), 2) if len(fw_up) else None,
           "t_standing_latch_s": round(float(t[latch]), 2) if latch is not None else None,
           "final_roll_deg": round(float(np.degrees(run["roll"][-1])), 1), "final_tilt_deg": round(float(tilt[-1]), 1)}
    if latch is not None:
        h = tilt[latch:]
        out.update(hold_onboard_s=round(float(t[-1] - t[latch]), 2), hold_max_tilt_deg=round(float(h.max()), 1),
                   hold_tilt_std_deg=round(float(h.std()), 2),
                   hold_left_upright=int(np.sum((h[1:] >= upright_deg) & (h[:-1] < upright_deg))))
    return out
