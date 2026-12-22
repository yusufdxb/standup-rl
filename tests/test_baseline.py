"""Interface and fairness checks of the scripted baseline and the comparison harness."""
import sys
from pathlib import Path

import numpy as np
import pytest
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "src/baseline")]
from compare_controllers import CONDS, episode_metrics, paired_binary, run_condition  # noqa: E402
from harness import (JOINT_HI, JOINT_LO, VARIED, C, DeployedPolicy, make_env, quantize, quat_to_mat, rollout,  # noqa: E402
                     select, up_to_quat)
from standup.scripted import FACE_UP, HOLD, WAIT, ScriptedController  # noqa: E402

PARAMS = ROOT / "results/baseline/scripted_params.json"


def test_deployed_policy_matches_reference_inference():
    p = DeployedPolicy()  # checks the sha256 of the file
    obs = torch.randn(100, 24, generator=torch.Generator().manual_seed(0)) * p.std + p.mean
    ref = np.stack([p.ref.infer(o.numpy()) for o in obs])
    assert np.abs(ref - p(obs).numpy()).max() < 1e-4
    with pytest.raises(ValueError):
        DeployedPolicy(sha="0" * 64)


@pytest.mark.parametrize("cond", ["varied", "varied_calib_com", "varied_dropped", "pose_L_horn_up_varied"])
def test_worlds_are_paired(cond):
    r, opt = CONDS[cond]
    a, b = (make_env(r, 5, 1, **opt) for _ in range(2))
    for _ in range(20):
        x = torch.rand(5, 2, generator=torch.Generator().manual_seed(0))
        assert torch.equal(a.obs(), b.obs()) and np.array_equal(a.b.params, b.b.params)
        a.step(x); b.step(x)
    assert np.array_equal(a.b.cal_off, b.b.cal_off) and np.array_equal(a.b.qpos, b.b.qpos)


def test_noise_sequence_does_not_depend_on_the_controller():
    a, b = make_env(VARIED, 4, 2), make_env(VARIED, 4, 2)
    for _ in range(10):
        a.step(torch.ones(4, 2)); b.step(-torch.ones(4, 2))
    assert torch.equal(a.gen.get_state(), b.gen.get_state())


def test_action_path_obeys_limits_and_rate():
    env = make_env(VARIED, 8, 3)
    ctl = ScriptedController.from_json(8, PARAMS)
    last = env.qcmd.clone()
    for _ in range(150):
        a = ctl(quantize(env.obs()))
        assert (a.abs() <= 1).all()
        env.step(a)
        assert ((env.qcmd - last).abs() <= 20 * C.CTRL_DT + 1e-6).all()
        assert (env.qcmd >= torch.tensor(JOINT_LO) - 1e-6).all() and (env.qcmd <= torch.tensor(JOINT_HI) + 1e-6).all()
        last = env.qcmd.clone()


def test_scripted_uses_only_the_newest_frame():
    obs = torch.randn(6, 24, generator=torch.Generator().manual_seed(1))
    other = obs.clone(); other[:, 8:] = 0
    a, b = (ScriptedController.from_json(6, PARAMS) for _ in range(2))
    for _ in range(30):
        assert torch.equal(a(obs), b(other))


def test_scripted_face_choice_and_upright_hold():
    n = 5
    up = torch.cat([FACE_UP, torch.tensor([[0.0, 0, 1]])])
    obs = torch.zeros(n, 24); obs[:, 0:3] = up
    ctl = ScriptedController.from_json(n, PARAMS)
    for _ in range(4):
        a = ctl(obs)
    assert ctl.face[:4].tolist() == [0, 1, 2, 3]
    assert ctl.phase[4] == HOLD and torch.equal(a[4], torch.zeros(2))
    assert (ctl.phase[:4] != WAIT).all()


def test_pose_start_has_requested_up_vector():
    up = torch.tensor([[-0.857, -0.029, -0.521], [0.0, -1, 0], [0, 0, 1], [0, 0, -1]])
    got = quat_to_mat(up_to_quat(up))[:, 2]
    assert torch.allclose(got, up / up.norm(dim=1, keepdim=True), atol=1e-5)


def test_select_reproduces_worlds():
    env = make_env(VARIED, 6, 4)
    two = select(env, torch.tensor([3, 3]))
    for _ in range(10):
        two.step(torch.zeros(2, 2))
    assert np.array_equal(two.b.qpos[0], two.b.qpos[1])


def test_metrics_on_constructed_traces():
    T = 1000
    tilt, still = torch.full((T, 2), 1.5), torch.ones(T, 2)
    tilt[100:, 0] = 0.01                     # upright from step 100: latch after 50 steps
    tilt[500:510, 0] = 0.5                   # a 0.2 s fall after the latch
    rec = dict(tilt=tilt, still=still, stable=still, energy=torch.ones(T, 2) * 0.01)
    m = episode_metrics(rec, dict(success=torch.tensor([True, False]), sat=torch.zeros(2)))
    assert m["t_upright_s"].tolist() == pytest.approx([2.02, 20.0])
    assert m["t_latch_s"].tolist() == pytest.approx([3.0, 20.0])
    assert m["refell"].tolist() == [1, 0] and m["stood_6s"].tolist() == [1, 0]
    assert m["effort_to_latch"].tolist() == pytest.approx([1.5, 10.0], rel=1e-4)


def test_paired_interval():
    a, b = np.r_[np.ones(90), np.zeros(10)], np.ones(100)
    r = paired_binary(a, b)
    assert r["only_second"] == 10 and r["only_first"] == 0 and r["ci95"][0] > 0
    s = paired_binary(a, a)
    assert s["diff"] == 0 and s["ci95"][0] < 0 < s["ci95"][1]


def test_scripted_recovers_on_scratch_seeds():
    m = run_condition("nominal", 40, 910_000, {"s": lambda n: ScriptedController.from_json(n, PARAMS)}, 1)
    assert m["s"]["recovered"].mean() > 0.8


def test_rollout_is_deterministic():
    out = [rollout(make_env(VARIED, 4, 7, threads=t), DeployedPolicy(), 2.0)[0]["tilt"] for t in (1, 2)]
    assert torch.equal(*out)
