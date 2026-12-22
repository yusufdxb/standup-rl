"""The native stepper must reproduce the Python reference backends bit for bit, with and without backlash."""
import sys
from pathlib import Path

import numpy as np
import pytest
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from standup import config as C  # noqa: E402
from standup.backend_cpu import CpuBackend  # noqa: E402
from standup.backend_native import NativeBackend  # noqa: E402
from standup.env import StandupEnv  # noqa: E402

RL = ROOT / "model" / "rl"
NO_BACKLASH = C.Ranges(**{**C.ROBUST2.__dict__, "backlash_deg": (0.0, 0.0)})  # CpuBackend has no backlash model


@pytest.mark.parametrize("xml", ["standup_c3_r3d_rl.xml", "standup_c3_r3d_train.xml"])
def test_bit_identical_to_reference(xml):
    n, envs = 6, []
    for b in (CpuBackend(str(RL / xml), n), NativeBackend(str(RL / xml), n, threads=2)):
        envs.append(StandupEnv(b, NO_BACKLASH, str(RL / "mass_properties.json"), seed=3, episode_s=2.0))
    g = torch.Generator().manual_seed(0)
    for _ in range(130):  # crosses the automatic reset at step 100
        a = torch.rand(n, 2, generator=g) * 2 - 1
        out = [e.step(a) for e in envs]
        assert torch.equal(out[0][0], out[1][0]) and torch.equal(out[0][1], out[1][1])
        for k in ("tilt", "flags", "energy"):
            assert torch.equal(out[0][3][k], out[1][3][k])
        assert torch.equal(envs[0].b.state()["qpos"], envs[1].b.state()["qpos"])


WIDE = C.Ranges(**{**NO_BACKLASH.__dict__, "peak_torque": (0.08, 0.25), "no_load_speed_deg": (300.0, 700.0),
                   "latency_ms": (0.0, 40.0), "floor_friction": (0.1, 1.5), "frictionloss": (0.0, 0.06),
                   "armature": (1e-5, 1e-4), "cable_n": (0.0, 0.5), "cable_prob": 1.0, "push_force": (0.0, 1.0),
                   "push_prob": 0.05, "total_mass_g": (80.0, 130.0)})


def reference(xml, n, play_deg):
    """Python reference: CpuBackend, or its subclass with the backlash model of the mechanical study."""
    if play_deg == 0:
        return CpuBackend(xml, n)
    argv, sys.argv = sys.argv, ["study_mech.py", "--root", str(ROOT), "--ckpt", "-", "--out", "-"]
    try:
        import study_mech
    finally:
        sys.argv = argv
    return study_mech.InstrumentedCpu(xml, n, study_mech.cond(backlash_deg=play_deg), np.random.default_rng(0))


@pytest.mark.parametrize("xml", ["standup_c3_r3d_rl.xml", "standup_c3_r3d_train.xml"])
@pytest.mark.parametrize("seed,play_deg", [(11, 0.0), (12, 0.0), (13, 0.5), (14, 3.0)])
def test_bit_identical_in_random_contact_heavy_states(xml, seed, play_deg):
    """Ranges beyond training, hard impacts, links folded into the chassis and the floor; every output compared."""
    n, rng = 12, np.random.default_rng(seed)
    ref, nat = reference(str(RL / xml), n, play_deg), NativeBackend(str(RL / xml), n, threads=2)
    envs = [StandupEnv(b, WIDE, str(RL / "mass_properties.json"), seed=seed) for b in (ref, nat)]
    assert len(np.unique(nat.params, axis=0)) == n   # every world has its own parameters
    idx = torch.arange(n)
    quat = rng.normal(size=(n, 4)); quat /= np.linalg.norm(quat, axis=1, keepdims=True)
    qpos = np.c_[np.zeros((n, 2)), rng.uniform(0.0, 0.06, n), quat, rng.uniform(-3.0, 3.0, (n, 2))]  # often penetrating, past the joint stops
    qvel = np.c_[rng.normal(0, 0.5, (n, 3)), rng.normal(0, 8, (n, 3)), rng.normal(0, 12, (n, 2))]
    for b in (ref, nat):
        b.set_state(idx, torch.tensor(qpos, dtype=torch.float32), torch.tensor(qvel, dtype=torch.float32))
    nat.beta[:] = np.radians(play_deg) / 2
    contacts, floor, selfcol = [], np.zeros(3), 0
    for t in range(100):
        cmd = torch.tensor(rng.uniform(-1.75, 1.75, (n, 3, 2)), dtype=torch.float32)
        xf = torch.tensor(rng.normal(0, 0.3, (n, 6)) * [1, 1, 1, .02, .02, .02], dtype=torch.float32)
        a, b = (e.b.control_step(cmd, e.lat, e.servo, xf) for e in envs)
        for k in ("tau2", "sat", "flags", "mind"):
            assert torch.equal(a[k], b[k]), (t, k)
        assert np.array_equal(np.stack([d.qpos for d in ref.datas]), nat.qpos), t       # float64, not rounded
        assert np.array_equal(np.stack([d.qvel for d in ref.datas]), nat.qvel), t
        assert np.array_equal(np.stack([d.qacc_warmstart for d in ref.datas]), nat.warm), t
        assert np.array_equal(np.stack([d.sensordata for d in ref.datas]), nat.sens), t
        if play_deg:
            assert np.array_equal(ref.m_side, nat.mside), t
        contacts += [d.ncon for d in ref.datas]
        floor += a["flags"][:, :3].sum(0).numpy(); selfcol += int(a["flags"][:, 3].sum())
    # the test must really exercise contact: every body on the floor, link-chassis contact, many simultaneous contacts
    assert (floor > 0).all() and selfcol > 0 and max(contacts) >= 8 and np.mean(np.array(contacts) > 0) > 0.5
    print(xml, "contacts mean/max", np.mean(contacts), max(contacts), "self-contact steps", selfcol)


def test_thread_count_does_not_change_results():
    q = []
    for th in (1, 3):
        torch.manual_seed(0)
        e = StandupEnv(NativeBackend(str(RL / "standup_c3_r3d_rl.xml"), 7, threads=th), C.ROBUST2,
                       str(RL / "mass_properties.json"), seed=5)
        g = torch.Generator().manual_seed(1)
        for _ in range(60):
            e.step(torch.rand(7, 2, generator=g) * 2 - 1)
        q.append(e.b.qpos.copy())
    assert np.array_equal(q[0], q[1])
