"""Policy format and Python-vs-firmware numerical agreement (host build of lib/core)."""
import struct
import subprocess
import zlib
from pathlib import Path

import numpy as np
import pytest

from standup_robot import contract
from standup_robot.compare import compare
from standup_robot.export import main as export_main
from standup_robot.policy_format import MlpPolicy, random_policy, read, sha256

FW = Path(__file__).resolve().parents[2] / "firmware"


@pytest.fixture(scope="session")
def host_policy(tmp_path_factory):
    exe = tmp_path_factory.mktemp("bin") / "host_policy"
    src = [FW / "tools/host_policy.cpp", FW / "lib/core/src/policy.cpp", FW / "lib/core/src/checksum.cpp"]
    subprocess.run(["c++", "-std=c++17", "-O2", f"-I{FW / 'lib/core/src'}", "-o", str(exe), *map(str, src)],
                   check=True)
    return exe


def run_host(exe, blob: bytes, vecs: np.ndarray | None, tmp: Path):
    p = tmp / "p.spol"
    p.write_bytes(blob)
    args = [str(exe), str(p)]
    if vecs is not None:
        v = tmp / "v.f32"
        v.write_bytes(np.ascontiguousarray(vecs, np.float32).tobytes())
        args.append(str(v))
    out = subprocess.run(args, capture_output=True, text=True).stdout.strip().splitlines()
    return out


def test_roundtrip():
    p = random_policy((32, 32), seed=3)
    blob = p.to_bytes()
    q, tin, tout = read(blob)
    assert q.dims == [contract.OBS_DIM, 32, 32, 2]
    for o, e in zip(tin, tout):
        np.testing.assert_array_equal(q.infer(o), e)


@pytest.mark.parametrize("q8", [False, True])
@pytest.mark.parametrize("hidden,act", [((16,), "tanh"), ((64, 64), "tanh"), ((64, 64), "relu"),
                                        ((128, 128), "relu"), ((32, 32, 32), "elu")])
def test_firmware_matches_python(host_policy, tmp_path, hidden, act, q8):
    p = random_policy(hidden, seed=11, hidden_act=act, quantized=q8)
    p.obs_mean = np.linspace(-0.5, 0.5, contract.OBS_DIM).astype(np.float32)
    p.obs_std = np.linspace(0.5, 2.0, contract.OBS_DIM).astype(np.float32)
    blob = p.to_bytes(n_test=32)
    rng = np.random.default_rng(5)
    vecs = rng.normal(0, 2, (500, contract.OBS_DIM)).astype(np.float32)
    out = run_host(host_policy, blob, vecs, tmp_path)
    tag, n, err, sha = out[0].split()
    tol = 1e-4 if q8 else 1e-5  # Q8: rare one-LSB int16 rounding flips; on-device self-test bound is 1e-4
    assert tag == "SELFTEST" and int(n) == 32 and float(err) < tol and sha == sha256(blob)
    fw = np.array([[float(x) for x in l.split()] for l in out[1:]], np.float32)
    py = np.stack([p.infer(v) for v in vecs])
    assert fw.shape == py.shape
    assert np.abs(fw - py).max() < tol


def test_firmware_rejects_corrupt_and_incompatible(host_policy, tmp_path):
    blob = bytearray(random_policy((16,), seed=1).to_bytes())
    bad = bytearray(blob)
    bad[100] ^= 1
    assert run_host(host_policy, bytes(bad), None, tmp_path)[0].startswith("LOAD_FAIL CRC")
    # wrong contract id with a valid CRC
    bad = bytearray(blob)
    struct.pack_into("<I", bad, 8, 99)
    struct.pack_into("<I", bad, len(bad) - 4, zlib.crc32(bytes(bad[:-4])) & 0xFFFFFFFF)
    assert "contract_id" in run_host(host_policy, bytes(bad), None, tmp_path)[0]
    assert run_host(host_policy, bytes(blob[:-10]), None, tmp_path)[0].startswith("LOAD_FAIL")


def test_writer_refuses_bad_policies():
    with pytest.raises(ValueError):
        random_policy((16,), seed=0).__class__([np.zeros((4, 9))], [np.zeros(4)], np.zeros(9), np.ones(9),
                                               np.ones(2), np.zeros(2)).to_bytes()
    p = random_policy((16,), seed=0)
    p.weights[0][0, 0] = np.nan
    with pytest.raises(ValueError):
        p.to_bytes()
    with pytest.raises(ValueError):
        random_policy((300,), seed=0).to_bytes()


def test_export_npz(tmp_path):
    p = random_policy((24, 24), seed=4)
    np.savez(tmp_path / "w.npz", **{f"W{i}": w for i, w in enumerate(p.weights)},
             **{f"b{i}": b for i, b in enumerate(p.biases)})
    out = tmp_path / "x.spol"
    export_main([str(tmp_path / "w.npz"), "-o", str(out), "--act-scale", "0.4", "0.4", "--name", "t"])
    q, _, _ = read(out.read_bytes())
    assert q.dims == [contract.OBS_DIM, 24, 24, 2] and np.allclose(q.act_scale, 0.4)


def test_action_mirror_matches_firmware_semantics():
    q = contract.action_to_targets([1, -1], [1, 1], [0, 0], [0, 0], [-0.5, -1], [0.5, 1], [2, 1], 0.02)
    np.testing.assert_allclose(q, [0.04, -0.02], atol=1e-6)


def test_compare_identical_is_zero():
    t = np.arange(0, 2, 0.02)
    robot = {"t": t, "pitch": np.sin(t), "roll": np.cos(t)}
    sim = {"t": t, "pitch": np.sin(t), "roll": np.cos(t)}
    r = compare(robot, sim)
    assert r["pitch"]["rmse"] < 1e-9 and r["roll"]["corr"] > 0.999


def test_q8_close_to_float_and_roundtrips():
    f = random_policy((64, 64), seed=2)
    q = random_policy((64, 64), seed=2, quantized=True)
    rng = np.random.default_rng(0)
    obs = rng.normal(0, 1, (300, contract.OBS_DIM)).astype(np.float32)
    err = max(np.abs(f.infer(o) - q.infer(o)).max() for o in obs)
    assert err < 0.05, err
    r, tin, tout = read(q.to_bytes())
    assert r.quantized
    for o, e in zip(tin, tout):
        np.testing.assert_array_equal(r.infer(o), e)


def test_fast_tanh_accuracy():
    from standup_robot.policy_format import fast_tanh
    x = np.linspace(-10, 10, 20001, dtype=np.float32)
    assert np.abs(fast_tanh(x) - np.tanh(x)).max() < 3e-5
