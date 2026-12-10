"""Offline check of the twin orientation (core.UpFilter) against the MEASURED gravity vector, on recorded trials.

Pass criteria per trial:
  still   : where |gyro| < 0.3 rad/s and | |acc| - 1 g | < 0.05, p95 |tilt_twin - tilt_acc| <= 3 deg
  lag     : the shift that best aligns tilt_twin with tilt_acc during motion is <= 0.06 s
  settle  : at the start of every still period (>= 0.5 s), time until |tilt - tilt_acc| < 3 deg; twin p90 <= 0.15 s (two host frames).
            The firmware roll/pitch estimate is printed for comparison (its residual decays with a ~1 s time constant)
  pose    : (J1, D5 replay tracks) the chassis quaternion the UI receives (trial.build grid, body 0) maps the
            MEASURED gravity direction to world up: angle(R^T z, acc) <= 3 deg on every still STANDING frame, and the
            replay pose has tilt < 10 deg there (upright chassis, not lying)
Usage: twin/.venv/bin/python twin/test_orientation.py [TRIAL_DIR ...]   (default: J1 50 Hz log, C2 host telemetry)
"""
import sys

import numpy as np

from core import ROOT, UpFilter, rp_tilt_deg, tilt_deg
from trial import load_samples


def best_lag(t, ref, x, max_lag=1.5, step=0.01):
    g = np.arange(t[0], t[-1], step)
    r, y = np.interp(g, t, ref), np.interp(g, t, x)
    moving = np.abs(np.gradient(r, step)) > 20.0      # deg/s: only score the motion, still segments do not inform lag
    best = (1e9, 0.0)
    for k in range(int(max_lag / step) + 1):
        m = moving[:len(g) - k]
        if m.sum() < 10:
            continue
        e = float(np.mean(np.abs(y[k:][m] - r[:len(g) - k][m])))
        best = min(best, (e, k * step))
    return best[1], best[0]


def settle(t, ta, x, still, tol=3.0, min_len=0.5):
    out, i, n = [], 0, len(t)
    while i < n:
        if not still[i]:
            i += 1
            continue
        j = i
        while j < n and still[j]:
            j += 1
        if t[j - 1] - t[i] >= min_len:
            k = next((k for k in range(i, j) if abs(x[k] - ta[k]) < tol), None)
            out.append(t[j - 1] - t[i] if k is None else t[k] - t[i])
        i = j
    return np.array(out)


def check(trial_dir, only_host=False):
    samples, _, _ = load_samples(trial_dir)
    if only_host:
        samples = [s for s in samples if s["src"] == "host"]
    f = UpFilter()
    t, ta, tt, tf, still = [], [], [], [], []
    for s in samples:
        u = f.update(s["acc"], s["gyro"], s["t_ms"] / 1000.0)
        t.append(s["t_ms"] / 1000.0)
        ta.append(tilt_deg(s["acc"]))
        tt.append(tilt_deg(u))
        tf.append(rp_tilt_deg(s["roll"], s["pitch"]))
        still.append(np.linalg.norm(s["gyro"]) < 0.3 and abs(np.linalg.norm(s["acc"]) - 1) < 0.05)
    t, ta, tt, tf, still = map(np.array, (t, ta, tt, tf, still))
    err = np.abs(tt - ta)[still]
    p95 = float(np.percentile(err, 95))
    lag_t, mae_t = best_lag(t, ta, tt)
    lag_f, mae_f = best_lag(t, ta, tf)
    st_t, st_f = settle(t, ta, tt, still), settle(t, ta, tf, still)
    ok = p95 <= 3.0 and lag_t <= 0.06 and np.percentile(st_t, 90) <= 0.15
    src = "host" if only_host else ("log+host" if any(s["src"] == "log" for s in samples) else "host")
    print(f"{'PASS' if ok else 'FAIL'} {trial_dir} [{src}, {len(t)} samples] still: n={len(err)} p95={p95:.2f} "
          f"max={err.max():.2f} deg | lag twin {lag_t * 1e3:.0f} ms (mae {mae_t:.1f} deg), firmware {lag_f * 1e3:.0f} ms "
          f"(mae {mae_f:.1f} deg) | max |fw - acc| still {np.abs(tf - ta)[still].max():.1f} deg\n"
          f"     settle to 3 deg over {len(st_t)} still onsets: twin p90 {np.percentile(st_t, 90) * 1e3:.0f} ms "
          f"max {st_t.max() * 1e3:.0f} ms; firmware p90 {np.percentile(st_f, 90) * 1e3:.0f} ms max {st_f.max() * 1e3:.0f} ms")
    return ok


def check_pose(trial_dir):
    import mujoco
    from trial import build
    tr = build(trial_dir, cache=False)
    samples, _, _ = load_samples(trial_dir)
    ts = np.array([(x["t_ms"] - samples[0]["t_ms"]) / 1000.0 for x in samples])
    errs, tilts = [], []
    for i, tg in enumerate(tr["grid"]["t"]):
        k = int(np.argmin(np.abs(ts - tg)))
        x = samples[k]
        if abs(ts[k] - tg) > 0.011 or not (x.get("sr") or {}).get("standing") or x.get("state") != "RUNNING":
            continue
        if np.linalg.norm(x["gyro"]) > 0.3 or abs(np.linalg.norm(x["acc"]) - 1) > 0.05:
            continue
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.array(tr["grid"]["twin"][i][0][3:7], float))
        up_rendered = R.reshape(3, 3).T @ np.array([0.0, 0.0, 1.0])
        a = np.asarray(x["acc"], float) / np.linalg.norm(x["acc"])
        errs.append(np.degrees(np.arccos(np.clip(up_rendered @ a, -1, 1))))
        tilts.append(tilt_deg(up_rendered))
    errs, tilts = np.array(errs), np.array(tilts)
    ok = len(errs) > 50 and errs.max() <= 3.0 and tilts.max() < 10.0
    print(f"{'PASS' if ok else 'FAIL'} pose {trial_dir}: {len(errs)} still STANDING frames, rendered-vs-acc angle "
          f"max {errs.max():.2f} deg, rendered chassis tilt max {tilts.max():.1f} deg")
    return ok


if __name__ == "__main__":
    tr = ROOT / "records" / "trials"
    args = sys.argv[1:] or [str(tr / "20261210_130839"), str(tr / "20261210_133743"), "host:" + str(tr / "20261210_140128")]
    res = [check(a[5:], only_host=True) if a.startswith("host:") else check(a) for a in args]
    if not sys.argv[1:]:
        res += [check_pose(str(tr / "20261210_130839")), check_pose(str(tr / "20261210_133743"))]
    sys.exit(0 if all(res) else 1)
