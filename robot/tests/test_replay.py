"""Host test of the replay alignment/analysis against a synthetic firmware log built from the recording."""
from pathlib import Path

import numpy as np
import pytest

from standup_robot import contract
from standup_robot.client import LOG_DTYPE, STATES, decode_log
from standup_robot.replay import analyze, load_episode, rebuild_obs, replay_bytes

EP = Path(__file__).resolve().parents[2] / "replay/robust_s1_f32/ep0.npz"
pytestmark = pytest.mark.skipif(not EP.exists(), reason="replay recording not present")


def fake_log(ep, pre=5, post=3):
    T = len(ep["imu"])
    log = np.zeros(pre + T + post, LOG_DTYPE)
    log["replay_idx"] = -1
    s = log[pre:pre + T]
    s["state"] = STATES.index("SHADOW")
    s["replay_idx"] = np.arange(T)
    s["acc"] = ep["imu"][:, :3] / np.float32(contract.G)
    s["gyro"] = ep["imu"][:, 3:]
    s["act"], s["q_cmd"] = ep["act"], ep["q_cmd"]
    s["infer_us"], s["exec_us"] = 1500, 2500
    return decode_log(log.tobytes())


def test_rebuilt_obs_matches_recording():
    ep = load_episode(EP)
    obs = rebuild_obs(ep["imu"][:, :3] / np.float32(contract.G), ep["imu"][:, 3:], ep["q_cmd"])
    assert np.abs(obs - ep["obs"]).max() < 1e-5
    assert len(replay_bytes(ep["imu"])) == 24 * len(ep["imu"])


def test_analyze_aligns_by_index():
    ep = load_episode(EP, 300)
    rep = analyze(fake_log(ep), ep)
    assert rep["compared_steps"] == 300 and rep["contiguous_from_0"] and rep["duplicate_idx"] == 0
    assert rep["max_abs_obs_diff"] < 1e-5 and rep["max_abs_act_diff"] == 0 and rep["ticks_exec_over_period"] == 0
    log = fake_log(ep)
    i = np.nonzero(log["replay_idx"] == 100)[0][0]
    log = log.copy()
    log["act"][i, 0] += 1e-3
    rep = analyze(log, ep)
    assert rep["first_act_diff_above_1e4"] == 100
