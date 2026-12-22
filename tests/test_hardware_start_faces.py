"""Which simulated face each hardware trial started from, derived from the recorded raw IMU samples.

raw accelerometer (sensor frame) -> firmware mapping acc = M (raw - bias) / g -> the frame the policy sees. The
simulator's accelerometer reads +g along the body axis that points up, so face "-Y" means body -Y points UP.
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "src/baseline")]
from compare_controllers import POSES  # noqa: E402
from harness import NOMINAL_HW, C, DeployedPolicy, make_env, quantize  # noqa: E402
from standup.scripted import FACE_UP, FACES  # noqa: E402

LOG = np.dtype([("t_us", "<u4"), ("state", "u1"), ("flags", "u1"), ("exec_us", "<u2"), ("infer_us", "<u2"),
                ("faults", "<u2"), ("acc", "<f4", 3), ("gyro", "<f4", 3), ("roll", "<f4"), ("pitch", "<f4"),
                ("act", "<f4", 2), ("q_cmd", "<f4", 2), ("replay_idx", "<i4")])
EXPECT = dict(J="-Y", L="-X", D="+X")
POSE = dict(J="J_side_on", L="L_horn_up", D="D_horn_down")
RUNNING = 2


def trials():
    for line in open(ROOT / "records/trials/series.jsonl"):
        r = json.loads(line)
        if r["label"][0] in EXPECT and r["label"][1].isdigit() and not r.get("discarded"):
            yield r["label"], ROOT / r["dir"]


def start_up(d):
    """Median body-up vector over the last samples before RUNNING, recomputed from the raw sensor values."""
    imu = json.loads((d / "summary.json").read_text())["meta"]["config"]["imu"]
    M, bias = np.array(imu["axis_map"], float).reshape(3, 3), np.array(imu["acc_bias"])
    assert np.linalg.det(M) < 0                       # the mirrored assembly: a reflection
    rows = []
    for line in open(d / "telemetry.jsonl"):
        x = json.loads(line)
        if x.get("state") == "RUNNING":
            break
        if x.get("acc_raw"):
            rows.append(x)
    rows = rows[-4:]
    acc = np.array([M @ (np.array(x["acc_raw"]) - bias) / 9.80665 for x in rows])
    assert np.abs(acc - [x["acc"] for x in rows]).max() < 5e-3     # same as the firmware's own output
    u = np.median(acc, 0)
    return u / np.linalg.norm(u)


def onboard(d):
    r = np.frombuffer(next(d.glob("run_*.bin")).read_bytes(), LOG)
    i = np.flatnonzero(r["state"] == RUNNING)
    return r[i[0]:i[0] + 25]


def test_every_trial_starts_on_the_expected_simulated_face():
    seen = {}
    for label, d in trials():
        u = start_up(d)
        face = FACES[int((u @ FACE_UP.numpy().T).argmax())]
        seen.setdefault(label[0], []).append(label)
        ref = np.array(POSES[POSE[label[0]]]); ref /= np.linalg.norm(ref)
        ang = np.degrees(np.arccos(np.clip(u @ ref, -1, 1)))
        print(label, "up", u.round(3), "face", face, f"{ang:.1f} deg from the simulated start pose")
        assert face == EXPECT[label[0]] and ang < 8, label
    assert {k: len(v) for k, v in seen.items()} == dict(J=5, L=5, D=5)


def test_simulated_accelerometer_uses_the_same_sign():
    env = make_env(NOMINAL_HW, 4, 0, pose=POSES["J_side_on"])
    assert (env.obs()[:, 1] < -0.9).all()             # body -Y up reads about -1 g on y, as in the J recordings


def test_joint_and_roll_signs_agree_between_robot_and_simulation():
    """From body -Y up the policy's first action and the resulting roll direction match; from +Y up they are opposite."""
    pol, sim = DeployedPolicy(), {}
    for name, up in (("-Y", (0.0, -1.0, 0.0)), ("+Y", (0.0, 1.0, 0.0))):
        env, gx, act = make_env(NOMINAL_HW, 8, 0, pose=up), [], []
        for _ in range(20):
            a = pol(quantize(env.obs())); env.step(a)
            act.append(a.mean(0).numpy()); gx.append(float(env.last_imu[:, 3].mean()))
        sim[name] = np.sign(act[0][0]), np.sign(gx[int(np.abs(gx).argmax())])
    for label, d in trials():
        if label[0] == "J":
            r = onboard(d)
            gx = r["gyro"][:, 0]
            got = np.sign(r["act"][0][0]), np.sign(gx[np.abs(gx).argmax()])
            assert got == sim["-Y"] and got != sim["+Y"], (label, got, sim)
    print("sign(first lower action), sign(peak roll rate):", sim)
