"""Shared closed-loop harness of the controller comparison.

Both controllers see the same StandupEnv (servo law, latency, firmware clamps and 20 rad/s rate limit, 50 Hz) with the
robot's calibrated joint limits, and the same observation quantized to the MPU-6050 resolution. A world is built from
(condition, seed) only, and noise and disturbances come from the environment's own generator, so running two
controllers on the same (condition, seed) gives identical initial states, parameters and noise sequences.
"""
import hashlib
import math
import sys
from pathlib import Path

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "robot")]
from standup import config as C  # noqa: E402
from standup.backend_native import NativeBackend  # noqa: E402
from standup.embedded import fast_tanh  # noqa: E402
from standup.env import StandupEnv, axis_angle_quat, quat_mul, quat_to_mat  # noqa: E402
from standup.scripted import JOINT_HI, JOINT_LO  # noqa: E402
from standup import success as S  # noqa: E402

SPOL = ROOT / "releases/v1.0-continuous-recovery/ft4_s0_q8.spol"
SPOL_SHA = "1b0f70aa4b4c5f9690e902c69e5a4a0ed751166ab5701ba55f591f0d100e2fcf"
XML = ROOT / "model/rl/standup_c3_r3d_rl.xml"
MASS = ROOT / "model/rl/mass_properties.json"
SETTLE_STEPS = 75      # 1.5 s with the joints commanded to neutral, as after arming the robot
ACC_LSB, GYRO_LSB = 1 / 8192.0, math.radians(1 / 32.8) * C.GYRO_SCALE

_BASE = dict(fw_obs=True, max_rate=(20.0, 20.0), arm_hold_prob=1.0, settle_prob=1.0)
NOMINAL_HW = C.Ranges(**{**C.NOMINAL.__dict__, **_BASE})
# Full ROBUST2 randomization of the fine-tuned policy except: no pushes, calibrated joint limits, robot rate limit.
VARIED = C.Ranges(**{**C.ROBUST2.__dict__, **_BASE, "travel_deg": (90.0, 90.0), "push_force": (0.0, 0.0),
                     "push_prob": 0.0})


def with_(base, **kw):
    return C.Ranges(**{**base.__dict__, **kw})


class DeployedPolicy:
    """Batched evaluation of the exact SPOL file on the robot (int8 weights, int16 activations)."""

    def __init__(self, path=SPOL, sha=SPOL_SHA):
        from standup_robot.policy_format import quantize_rows, read
        raw = Path(path).read_bytes()
        if sha and hashlib.sha256(raw).hexdigest() != sha:
            raise ValueError(f"{path} is not the deployed policy")
        self.ref = r = read(raw)[0]
        assert r.quantized and np.allclose(r.act_scale, C.CMD_LIMIT) and not np.any(r.act_offset)
        T = torch.from_numpy
        self.mean, self.std, self.clip = T(r.obs_mean.copy()), T(r.obs_std.copy()), float(r.obs_clip)
        self.layers = [(T(q.astype(np.float64)), T(s.copy()), T(b.copy()))
                       for (q, s), b in ((quantize_rows(w), b) for w, b in zip(r.weights, r.biases))]

    def __call__(self, obs):
        x = ((obs - self.mean) * (1.0 / self.std)).clamp(-self.clip, self.clip)
        for i, (q, s, b) in enumerate(self.layers):
            amax = x.abs().amax(1, keepdim=True)
            s_in = torch.where(amax > 0, amax / 32767.0, torch.ones_like(amax))
            inv = torch.where(amax > 0, 32767.0 / amax, torch.zeros_like(amax))
            xq = torch.clamp(torch.round(x * inv), -32767, 32767).double()
            x = (xq @ q.T).float() * (s[None] * s_in) + b
            if i < len(self.layers) - 1:
                x = fast_tanh(x)
        return x.clamp(-1, 1)


class TorchActor:
    """Deterministic float actor (ablation arms)."""

    def __init__(self, path):
        from standup.policy import Actor
        self.a = Actor()
        self.a.load_state_dict(torch.load(path, map_location="cpu", weights_only=False)["actor"])

    @torch.no_grad()
    def __call__(self, obs):
        return self.a(obs).clamp(-1, 1)


def quantize(obs):
    f = obs.reshape(-1, C.HIST, C.FRAME).clone()
    f[..., 0:3] = torch.round(f[..., 0:3] / ACC_LSB) * ACC_LSB
    f[..., 3:6] = torch.round(f[..., 3:6] / GYRO_LSB) * GYRO_LSB
    return f.reshape(-1, C.OBS_DIM)


def up_to_quat(up):
    """Attitude whose body-frame world-up vector is `up` [n, 3]."""
    up = up / up.norm(dim=1, keepdim=True)
    ez = torch.tensor([0.0, 0, 1]).expand_as(up)
    ax = torch.cross(up, ez, dim=1)
    ax = torch.where(ax.norm(dim=1, keepdim=True) > 1e-6, ax, torch.tensor([1.0, 0, 0]).expand_as(ax))
    return axis_angle_quat(ax, torch.acos((up * ez).sum(1).clamp(-1, 1)))


class HwEnv(StandupEnv):
    """StandupEnv with the robot's calibrated joint limits in every episode (instead of a sampled travel)."""

    def _sample_ext(self, idx, n, r):
        super()._sample_ext(idx, n, r)
        self.lo[idx], self.hi[idx] = torch.tensor(JOINT_LO), torch.tensor(JOINT_HI)


class Supervised:
    """The firmware's standing supervisor around a controller (control_core.cpp SelfRight, attempt limit not modelled):
    after 1.0 s upright and still both joints return to neutral at 2 rad/s; tilt >= 15 deg for 0.1 s hands back."""

    def __init__(self, ctrl, n):
        self.ctrl, self.standing = ctrl, torch.zeros(n, dtype=torch.bool)
        self.ok, self.fall = torch.zeros(n), torch.zeros(n)

    def __call__(self, obs):
        a = self.ctrl(obs)
        acc, gyr, prev = obs[:, 0:3], obs[:, 3:6] * 8.0, obs[:, 6:8]
        up = acc[:, 2] / acc.norm(dim=1).clamp(min=1e-3) > math.cos(C.UPRIGHT_TILT)
        self.ok = torch.where(up & (gyr.norm(dim=1) < 0.5) & ~self.standing, self.ok + C.CTRL_DT, 0.0)
        self.fall = torch.where(self.standing & ~up, self.fall + C.CTRL_DT, 0.0)
        self.standing = (self.standing | (self.ok > 1.0 - C.CTRL_DT / 2)) & ~(self.fall > 0.1 - C.CTRL_DT / 2)
        step = 2.0 * C.CTRL_DT / C.CMD_LIMIT
        return torch.where(self.standing[:, None], prev - prev.clamp(-step, step), a)


def make_env(ranges, n, seed, threads=1, pose=None, settle=True, cal=None, com_mm=None, xml=XML, jitter_deg=2.0):
    """n worlds ready for the controller. pose: measured body-frame up vector (joints at neutral, +-2 deg jitter).
    cal: (max |gain error|, max |offset| deg) of the servo maps. com_mm: chassis CoM displacement radius."""
    b = NativeBackend(str(xml), n, threads)
    rng = np.random.default_rng(seed + 500_000_000)
    if cal:
        b.cal_gain = 1 + rng.uniform(-cal[0], cal[0], (n, 2))
        b.cal_off = np.radians(rng.uniform(-cal[1], cal[1], (n, 2)))
    if com_mm:
        v = rng.normal(size=(n, 3)); b.com_shift = v / np.linalg.norm(v, axis=1, keepdims=True) * com_mm * 1e-3
    env = HwEnv(b, ranges, str(MASS), seed=seed, episode_s=1e6)
    allw = torch.arange(n)
    if pose is not None:
        q = up_to_quat(torch.tensor(pose, dtype=torch.float32).expand(n, 3))
        q = env._yaw(n, env._perturb(n, q, jitter_deg))
        qpos = torch.zeros(n, 9); qpos[:, 2] = 0.3; qpos[:, 3:7] = q
        b.set_state(allw, qpos, torch.zeros(n, 8))
        qpos[:, 2] += -b.lowest_z() + 0.0005
        b.set_state(allw, qpos, torch.zeros(n, 8))
        acc0 = quat_to_mat(q).transpose(1, 2) @ torch.tensor([0, 0, C.G])
        imu0 = torch.cat([acc0, torch.zeros(n, 3)], 1)
        env.qcmd[:] = 0; env.cmd_buf[:] = 0; env.act_hist[:] = 0; env.last_imu[:] = imu0
        env.obs_hist[:] = env._frame(imu0, allw, torch.zeros(n, 2))[:, None]
    if settle:
        for _ in range(SETTLE_STEPS):
            env.step(torch.zeros(n, 2))
    env.t[:] = 0; env.dwell[:] = 0; env.best_dwell[:] = 0; env.first_up[:] = -1
    env.hold[:] = 0; env.hold_still[:] = 0; env.succ[:] = False
    for v in env.stats.values():
        v[:] = 0
    return env


def rollout(env, ctrl, seconds):
    """Run ctrl for `seconds`; per-world arrays of tilt [T, n], stable [T, n], energy [T, n] and the end record."""
    T = int(round(seconds / C.CTRL_DT))
    rec = {k: torch.empty(T, env.N) for k in ("tilt", "still", "stable", "energy")}
    bad = torch.zeros(env.N, dtype=torch.bool)
    obs = env.obs()
    for t in range(T):
        obs, _, _, info = env.step(ctrl(quantize(obs)))
        rec["tilt"][t], rec["energy"][t] = info["tilt"], info["energy"] * C.CTRL_DT
        rec["still"][t] = (env.last_imu[:, 3:].abs().amax(1) < C.STABLE_W).float()
        rec["stable"][t] = info["stable"].float()
        bad |= info["bad"]
    end = dict(succ=env.succ.clone(), max_pen=env.stats["max_pen"].clone(), bad=bad, sat=env.stats["sat_frac"] / T)
    end["success"] = S.episode_success(end)
    return rec, end


def select(env, idx):
    """A new environment made of copies of worlds idx (repeats allowed), for scoring many candidates on one world set."""
    import copy
    e, n0 = copy.copy(env), env.N
    pick = lambda v: v[idx].clone() if isinstance(v, torch.Tensor) and v.ndim and len(v) == n0 else v
    for k, v in vars(env).items():
        setattr(e, k, {a: pick(b) for a, b in v.items()} if k == "stats" else pick(v))
    b = e.b = copy.copy(env.b)
    i = idx.numpy()
    for k in ("qpos", "qvel", "warm", "sens", "params", "beta", "mside", "cal_gain", "cal_off", "com_shift"):
        setattr(b, k, np.ascontiguousarray(getattr(env.b, k)[i]))
    e.N = b.n = len(idx)
    e.gen = torch.Generator().manual_seed(env.gen.initial_seed() + 1)
    return e
