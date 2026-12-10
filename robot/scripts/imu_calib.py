"""Interactive multi-pose IMU calibration and mounting check for the Standup C3 R3d (no motion is commanded).

The operator rests the robot on different faces. The tool detects when it is stationary, records each
stable pose automatically (no timing, no precise angles), then:
  - estimates gyro bias (mean over all still poses) and accelerometer bias (sphere fit: |a - b| = g),
  - fits per-axis accelerometer scale as a diagnostic only (the firmware applies bias, not scale),
  - explains the gravity magnitude seen before calibration,
  - derives the sensor-to-chassis axis map from two labelled poses and compares it with the simulation
    model (src/build_model.py: IMU site aligned with the chassis frame; ASSUMPTIONS.md: 0-3 deg tilt DR),
  - checks gyro axes and sign by integrating the gyro across each pose change and comparing it with the
    measured change of gravity direction,
  - with --save, writes gyro_bias/acc_bias/axis_map to the ESP32 config (NVS) and verifies it after a reboot.

Robot must be DISARMED; the tool aborts if the state changes or PWM turns on. It never arms or jogs.

  robot/.venv/bin/python robot/scripts/imu_calib.py [--host standup.local] [--speak] [--save]
  robot/.venv/bin/python robot/scripts/imu_calib.py --replay docs/measurements/imu_cal_<stamp>.json [--save]
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from standup_robot.client import Robot  # noqa: E402

G = 9.80665
OUT_DIR = ROOT / "docs/measurements"
# Stillness: 1 s window of raw samples.
STILL_GYRO = 0.03        # rad/s, max |g - window mean| per axis
STILL_ACC = 0.25         # m/s^2, max |a - window mean| per axis
CAPTURE_S = 2.0          # seconds of continuous stillness recorded per pose
NEW_POSE_DEG = 25.0      # gravity direction must differ this much from every earlier pose
MAX_POSES = 8
# Labelled poses define the chassis frame (src/build_model.py): +Z up when standing; the middle link
# attaches to the chassis at x = -19.2 mm, outside the lower servo box (x -10..12 mm), so that face is -X.
STEPS = [
    ("upright", "Stand the robot upright on its feet, as after a successful stand-up, and let go.",
     np.array([0.0, 0.0, 1.0])),
    ("lower_joint_up", "Lay the robot on its side with the lower joint (where the middle link attaches "
     "to the chassis) facing straight up, and let go.", np.array([-1.0, 0.0, 0.0])),
]
FREE_PROMPT = "Rest the robot on another stable face it has not been on yet, and let go."


def say(msg, speak):
    print(f"\n>>> {msg}", flush=True)
    if speak:
        subprocess.Popen(["say", msg], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class Stream:
    """WebSocket telemetry at the robot's telemetry_hz; checks the safety state on every frame."""

    def __init__(self, host):
        import websocket
        self.ws = websocket.create_connection(f"ws://{host}:81/", timeout=2)
        self.last_seq = None
        self.gaps = 0
        self.bad = 0

    def next(self):
        import websocket
        while True:
            try:
                m = json.loads(self.ws.recv())
            except websocket.WebSocketTimeoutException:
                raise RuntimeError("telemetry stalled for 2 s")
            if m.get("type") != "t":
                continue
            if m["state"] != "DISARMED" or m.get("pwm_on"):
                raise SystemExit(f"ABORT: robot state {m['state']} pwm_on={m.get('pwm_on')}; expected DISARMED")
            if self.last_seq is not None and m["seq"] != self.last_seq + 1:
                self.gaps += 1
            self.last_seq = m["seq"]
            a, g = m.get("acc_raw"), m.get("gyro_raw")
            if not m.get("imu_ok") or a is None or g is None or any(v is None for v in a + g):
                return m, None
            return m, (np.array(a, float), np.array(g, float), m["t_ms"] / 1000.0)


def still(win):
    a = np.array([w[0] for w in win]); g = np.array([w[1] for w in win])
    return (np.abs(g - g.mean(0)).max() < STILL_GYRO) and (np.abs(a - a.mean(0)).max() < STILL_ACC)


def angle_deg(u, v):
    u, v = u / np.linalg.norm(u), v / np.linalg.norm(v)
    return math.degrees(math.acos(np.clip(u @ v, -1, 1)))


def collect(host, speak, hz):
    """Returns poses [{label, acc, gyro, acc_sd, gyro_sd, n}] and transitions [{from, to, predicted, measured}]."""
    st = Stream(host)
    win_n = hz                      # 1 s window
    cap_n = int(CAPTURE_S * hz)
    poses, trans, bad = [], [], 0
    step = 0
    try:
        _collect_loop(st, speak, win_n, cap_n, poses, trans, step)
    except KeyboardInterrupt:
        print(f"\nstopped by operator with {len(poses)} poses", flush=True)
    st.ws.close()
    print(f"\ntelemetry: {st.bad} invalid IMU frames, {st.gaps} sequence gaps", flush=True)
    return poses, trans, st.bad, st.gaps


def _collect_loop(st, speak, win_n, cap_n, poses, trans, step):
    bad = 0
    while len(poses) < MAX_POSES:
        label, prompt, body_up = STEPS[step] if step < len(STEPS) else (f"face{len(poses) + 1}", FREE_PROMPT, None)
        say(f"Pose {len(poses) + 1}: {prompt}", speak)
        moved, win, path = False, [], []
        gravity0 = poses[-1]["acc"] if poses else None
        while True:
            m, s = st.next()
            if s is None:
                bad += 1
                win.clear()
                continue
            path.append(s)
            win.append(s)
            if len(win) > win_n:
                win.pop(0)
            if len(win) < win_n:
                continue
            if not still(win):
                if not moved:
                    print("  moving...", flush=True)
                moved = True
                continue
            if not moved:
                continue       # wait for the operator to pick it up first
            # Stable for 1 s: record CAPTURE_S of continuous stillness.
            cap = list(win)
            ok = True
            while len(cap) < cap_n:
                m, s = st.next()
                if s is None:
                    bad += 1; ok = False; break
                cap.append(s); path.append(s)
                if not still(cap[-win_n:]):
                    ok = False; break
            if not ok:
                print("  moved during capture, waiting for it to settle again", flush=True)
                win = cap[-win_n:]
                continue
            a = np.array([c[0] for c in cap]); g = np.array([c[1] for c in cap])
            am = a.mean(0)
            near = [i for i, p in enumerate(poses) if angle_deg(p["acc"], am) < NEW_POSE_DEG]
            if near:
                say(f"That is the same orientation as pose {near[0] + 1}. Use a different face.", speak)
                moved = False
                continue
            poses.append(dict(label=label, body_up=None if body_up is None else body_up.tolist(),
                              acc=am, gyro=g.mean(0), acc_sd=a.std(0), gyro_sd=g.std(0), n=len(cap)))
            print(f"  recorded {label}: acc_raw={np.round(am, 3)} m/s^2 |a|={np.linalg.norm(am) / G:.3f} g  "
                  f"gyro_raw={np.round(g.mean(0), 4)} rad/s  ({len(cap)} samples)", flush=True)
            if gravity0 is not None:
                trans.append(dict(frm=len(poses) - 2, to=len(poses) - 1, path=path[:len(path) - len(cap)]))
            break
        step += 1
        st.bad = bad
        if len(poses) >= 6 and coverage_ok(poses):
            break


def coverage_ok(poses):
    u = np.array([p["acc"] / np.linalg.norm(p["acc"]) for p in poses])
    return all((u[:, k].max() > 0.5) and (u[:, k].min() < -0.5) for k in range(3))


def fit_bias(A, scale=False):
    """Gauss-Newton fit of |(a - b) / s| = G. Returns b (m/s^2), s (per axis), rms residual (m/s^2)."""
    b = np.zeros(3); s = np.ones(3)
    for _ in range(50):
        r_vec = (A - b) / s
        n = np.linalg.norm(r_vec, axis=1)
        res = n - G
        J_b = -(r_vec / n[:, None]) / s
        cols = [J_b]
        if scale:
            cols.append(-(r_vec / n[:, None]) * r_vec / s)
        J = np.hstack(cols)
        dx = np.linalg.lstsq(J, -res, rcond=None)[0]
        b += dx[:3]
        if scale:
            s += dx[3:]
        if np.abs(dx).max() < 1e-9:
            break
    rms = float(np.sqrt(np.mean((np.linalg.norm((A - b) / s, axis=1) - G) ** 2)))
    return b, s, rms


def axis_map(poses, acc_bias):
    """Signed permutation M (body = M @ sensor) from the labelled poses."""
    lab = [p for p in poses if p["body_up"] is not None]
    if len(lab) < 2:
        return None, "need both labelled poses (upright, lower_joint_up)"
    Bv = np.array([p["body_up"] for p in lab])                                 # body-frame up
    Sv = np.array([(p["acc"] - acc_bias) / np.linalg.norm(p["acc"] - acc_bias) for p in lab])
    # Best rotation (Kabsch) with the third axis implied by the cross product.
    Bv = np.vstack([Bv, np.cross(Bv[0], Bv[1])]); Sv = np.vstack([Sv, np.cross(Sv[0], Sv[1])])
    U, _, Vt = np.linalg.svd(Bv.T @ Sv)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt                        # body = R @ sensor
    M = np.zeros((3, 3), int)
    for r in range(3):
        k = int(np.argmax(np.abs(R[r]))); M[r, k] = int(np.sign(R[r, k]))
    if sorted(np.abs(M).argmax(1).tolist()) != [0, 1, 2]:
        return None, f"rotation is not close to a signed permutation:\n{np.round(R, 3)}"
    resid = math.degrees(math.acos(np.clip((np.trace(M.T @ R) - 1) / 2, -1, 1)))
    return dict(M=M, R=R, resid_deg=resid, det=int(round(np.linalg.det(M)))), None


def gyro_check(poses, trans, gyro_bias, acc_bias):
    """Integrate bias-corrected gyro between poses; gravity in the sensor frame obeys v' = -w x v."""
    out = []
    for t in trans:
        v = poses[t["frm"]]["acc"] - acc_bias; v = v / np.linalg.norm(v)
        prev = None
        for a, g, ts in t["path"]:
            if prev is not None:
                dt = ts - prev
                if 0 < dt < 0.5:
                    w = g - gyro_bias
                    ang = np.linalg.norm(w) * dt
                    if ang > 0:
                        k = w / np.linalg.norm(w)   # Rodrigues rotation of v by -ang about k
                        v = v * math.cos(ang) - np.cross(k, v) * math.sin(ang) + k * (k @ v) * (1 - math.cos(ang))
            prev = ts
        meas = poses[t["to"]]["acc"] - acc_bias
        out.append(dict(frm=t["frm"] + 1, to=t["to"] + 1, err_deg=angle_deg(v, meas),
                        moved_deg=angle_deg(poses[t["frm"]]["acc"] - acc_bias, meas), n=len(t["path"])))
    return out


def analyse(poses, trans):
    A = np.array([p["acc"] for p in poses])
    gyro_bias = np.mean([p["gyro"] for p in poses], 0)
    gyro_spread = np.ptp([p["gyro"] for p in poses], 0)
    rep = dict(n_poses=len(poses), coverage_all_axes=coverage_ok(poses))
    rep["raw_g_magnitude"] = [round(float(np.linalg.norm(a) / G), 4) for a in A]
    if len(poses) >= 4:
        b, _, rms_b = fit_bias(A)
    else:
        b, rms_b = np.zeros(3), float("nan")
    rep["acc_bias"] = b.round(4).tolist(); rep["acc_bias_fit_rms_g"] = round(rms_b / G, 4)
    rep["corrected_g_magnitude"] = [round(float(np.linalg.norm(a - b) / G), 4) for a in A]
    if len(poses) >= 6:
        bs, s, rms_s = fit_bias(A, scale=True)
        rep["diag_bias_scale_fit"] = dict(bias=bs.round(4).tolist(), scale=s.round(4).tolist(),
                                          rms_g=round(rms_s / G, 4))
    rep["gyro_bias"] = gyro_bias.round(5).tolist(); rep["gyro_bias_spread_between_poses"] = gyro_spread.round(5).tolist()
    rep["gyro_noise_sd"] = np.mean([p["gyro_sd"] for p in poses], 0).round(5).tolist()
    rep["acc_noise_sd"] = np.mean([p["acc_sd"] for p in poses], 0).round(4).tolist()
    am, err = axis_map(poses, b)
    if am:
        rep["axis_map"] = am["M"].flatten().tolist(); rep["axis_map_residual_deg"] = round(am["resid_deg"], 2)
        rep["axis_map_proper_rotation"] = am["det"] == 1
        rep["axis_map_matches_sim_identity"] = bool((am["M"] == np.eye(3, dtype=int)).all())
        # Check every pose in the chassis frame.
        rep["poses_body_frame_g"] = [((am["M"] @ (p["acc"] - b)) / G).round(3).tolist() for p in poses]
    else:
        rep["axis_map_error"] = err
    rep["gyro_transitions"] = [{k: (round(v, 1) if isinstance(v, float) else v) for k, v in t.items()}
                               for t in gyro_check(poses, trans, gyro_bias, b)]
    return rep


def verdict(rep):
    """Pass/fail lines against the simulation DR (src/standup/config.py: acc_bias 0.3 m/s^2, gyro_bias
    0.05 rad/s, imu_tilt 3 deg). Returns (lines, ok_to_save)."""
    L, ok = [], True
    def chk(name, cond, detail):
        nonlocal ok
        L.append(f"{'PASS' if cond else 'FAIL'}  {name}: {detail}"); ok &= bool(cond)
    chk("poses", rep["n_poses"] >= 4, f"{rep['n_poses']} still poses, all-axis coverage {rep['coverage_all_axes']}")
    chk("gravity after bias", max(abs(x - 1) for x in rep["corrected_g_magnitude"]) < 0.03,
        f"|a| = {rep['corrected_g_magnitude']} g (raw {rep['raw_g_magnitude']})")
    if "axis_map" in rep:
        chk("axis map", rep["axis_map_proper_rotation"] and rep["axis_map_residual_deg"] < 10,
            f"{rep['axis_map']} residual {rep['axis_map_residual_deg']} deg, identity as in sim: "
            f"{rep['axis_map_matches_sim_identity']}")
    else:
        chk("axis map", False, rep["axis_map_error"])
    tr = rep["gyro_transitions"]
    if not tr:
        L.append("INFO  gyro axes/sign: not checked (no recorded transitions)")
    else:
      chk("gyro axes/sign", all(t["err_deg"] < 15 for t in tr if t["moved_deg"] > 30),
        "; ".join(f"{t['frm']}->{t['to']} moved {t['moved_deg']} deg, integration error {t['err_deg']} deg" for t in tr))
    L.append(f"INFO  gyro bias {rep['gyro_bias']} rad/s (sim DR max 0.05 per axis; firmware removes it)")
    L.append(f"INFO  acc bias {rep['acc_bias']} m/s^2 (sim DR max 0.3 per axis; firmware removes it)")
    if "diag_bias_scale_fit" in rep:
        d = rep["diag_bias_scale_fit"]
        L.append(f"INFO  bias+scale fit (diagnostic, not applied): scale {d['scale']} rms {d['rms_g']} g "
                 f"vs bias-only rms {rep['acc_bias_fit_rms_g']} g")
    return L, ok


def save(robot, rep):
    patch = {"imu": {"gyro_bias": rep["gyro_bias"], "acc_bias": rep["acc_bias"], "axis_map": rep["axis_map"],
                     "calibrated": True, "source": "multipose"}}
    r = robot.set_config(patch)
    if not r.get("ok"):
        raise SystemExit(f"config write refused: {r}")
    before = robot.status()["sys"]["uptime_s"]
    robot.reboot()
    robot.wait_rebooted(before)
    c = robot.config()["imu"]
    same = (np.allclose(c["gyro_bias"], rep["gyro_bias"], atol=1e-4) and np.allclose(c["acc_bias"], rep["acc_bias"], atol=1e-3)
            and list(c["axis_map"]) == rep["axis_map"] and c["calibrated"])
    print(f"saved to NVS and read back after reboot: {'OK' if same else 'MISMATCH'} {c}")
    t = robot.telemetry()
    print(f"live after reboot (chassis frame): acc {t['acc']} g  gyro {t['gyro']} rad/s  "
          f"roll {math.degrees(t['roll']):.1f} pitch {math.degrees(t['pitch']):.1f} deg  imu_ok {t['imu_ok']}")
    return same


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=None)
    ap.add_argument("--speak", action="store_true", help="speak prompts with macOS say")
    ap.add_argument("--save", action="store_true", help="write the calibration to the ESP32 if every check passes")
    ap.add_argument("--replay", help="re-analyse a saved capture instead of recording")
    a = ap.parse_args()
    robot = Robot(a.host)
    if a.replay:
        d = json.loads(Path(a.replay).read_text())
        poses = [dict(p, **{k: np.array(p[k]) for k in ("acc", "gyro", "acc_sd", "gyro_sd")}) for p in d["poses"]]
        trans = [dict(t, path=[(np.array(x[0]), np.array(x[1]), x[2]) for x in t["path"]]) for t in d["transitions"]]
        out = Path(a.replay)
    else:
        s = robot.status(); cfg = robot.config()
        if s["state"] != "DISARMED" or s["hw"]["imu_backend"] != "mpu6050" or not s["hw"]["imu_physical"] \
                or robot.telemetry().get("pwm_on"):
            raise SystemExit(f"precondition failed: state {s['state']} hw {s['hw']}")
        if any(cfg["imu"]["gyro_bias"]) or any(cfg["imu"]["acc_bias"]) or cfg["imu"]["axis_map"] != [1, 0, 0, 0, 1, 0, 0, 0, 1]:
            print("note: a calibration is already stored; raw fields are used, so it does not affect this capture")
        old_hz = cfg["telemetry_hz"]
        if old_hz != 50:
            robot.set_config({"telemetry_hz": 50})
        try:
            say("IMU calibration. The robot stays disarmed. Move it to each pose and let go; "
                "recording starts by itself when it is still.", a.speak)
            poses, trans, bad, gaps = collect(robot.host, a.speak, 50)  # Ctrl-C ends early, keeping poses
        finally:
            if old_hz != 50:
                robot.set_config({"telemetry_hz": old_hz})
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        out = OUT_DIR / f"imu_cal_{time.strftime('%Y%m%d_%H%M%S')}.json"
        out.write_text(json.dumps(dict(
            fw=s["fw"]["version"], host=robot.host, invalid_frames=bad, seq_gaps=gaps,
            poses=[{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in p.items()} for p in poses],
            transitions=[dict(t, path=[(x[0].tolist(), x[1].tolist(), x[2]) for x in t["path"]]) for t in trans])))
        say("Recording complete.", a.speak)
    rep = analyse(poses, trans)
    lines, ok = verdict(rep)
    print("\n" + "\n".join(lines))
    rep_path = out.with_name(out.stem + "_report.json")
    rep_path.write_text(json.dumps(rep, indent=1))
    print(f"\ncapture {out}\nreport  {rep_path}")
    if a.save:
        if not ok:
            raise SystemExit("not saved: a check failed")
        save(robot, rep)


if __name__ == "__main__":
    main()
