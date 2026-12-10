"""Standup self-righting environment (backend-agnostic, batched torch).

Actor observation (deployable): HIST frames of [MPU6050 accel/g (3), gyro/8 (3), previous command/CMD_LIMIT (2)].
Critic observation (training only): actor obs + privileged state + DR parameters.
Action: 2 servo position commands in [-1, 1] * CMD_LIMIT.
The physical success metric (success.py) is computed from simulator state, independently of the reward.
"""
import math
import numpy as np
import torch

from .config import (CTRL_DT, DECIM, CMD_LIMIT, HARD_LIMIT, G, HIST, FRAME, OBS_DIM, ACC_RANGE, GYRO_RANGE,
                     ACC_SCALE, GYRO_SCALE, UPRIGHT_TILT, STABLE_W, STABLE_V, PHYS_DT, CABLE_POINT)
from .massmodel import MassModel
from . import success as S

PRIV_DIM = OBS_DIM + 27 + 7  # 24 + up(3) q(2) qd(2) w(3) v(3) h(1) dwell(1) t(1) act(2) push(1) dr(8) + dr2(7)


def quat_to_mat(q):
    w, x, y, z = q.unbind(-1)
    return torch.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1).reshape(q.shape[:-1] + (3, 3))


def quat_mul(a, b):
    aw, ax, ay, az = a.unbind(-1); bw, bx, by, bz = b.unbind(-1)
    return torch.stack([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                        aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw], -1)


def axis_angle_quat(axis, ang):
    axis = axis / axis.norm(dim=-1, keepdim=True)
    return torch.cat([torch.cos(ang / 2)[..., None], axis * torch.sin(ang / 2)[..., None]], -1)


class StandupEnv:
    def __init__(self, backend, ranges, mass_json, seed=0, episode_s=12.0, reward_cfg=None):
        self.b, self.N, self.dev = backend, backend.n, backend.device
        self.r = ranges
        self.rng = np.random.default_rng(seed)
        self.gen = torch.Generator(device=self.dev); self.gen.manual_seed(seed)
        self.mass = MassModel(mass_json)
        self.T = int(round(episode_s / CTRL_DT))
        self.rc = dict(tilt=1.0, upright=1.0, stable=2.0, pose=0.5, energy=0.05, smooth=0.1, jerk=0.05,
                       selfcol=1.0, limit=0.5, sat=0.05)
        if reward_cfg:
            self.rc.update(reward_cfg)
        N, d = self.N, self.dev
        z = lambda *s: torch.zeros(*s, device=d)
        self.cmd_buf, self.lat, self.servo = z(N, 3, 2), torch.zeros(N, dtype=torch.int32, device=d), z(N, 2, 4)
        self.act_hist, self.obs_hist = z(N, 2, 2), z(N, HIST, FRAME)
        self.last_imu = z(N, 6)
        self.acc_bias, self.gyro_bias, self.acc_noise, self.gyro_noise = z(N, 3), z(N, 3), z(N, 1), z(N, 1)
        self.R_imu = torch.eye(3, device=d).repeat(N, 1, 1)
        self.obs_delay = torch.zeros(N, dtype=torch.bool, device=d)
        self.push_max, self.push_t, self.push_vec = z(N), torch.zeros(N, dtype=torch.long, device=d), z(N, 3)
        self.t = torch.zeros(N, dtype=torch.long, device=d)
        self.dwell, self.best_dwell = torch.zeros_like(self.t), torch.zeros_like(self.t)
        self.first_up = torch.full_like(self.t, -1)
        self.hold, self.hold_still = torch.zeros_like(self.t), torch.zeros_like(self.t)
        self.succ = torch.zeros(N, dtype=torch.bool, device=d)
        self.dr_feat = z(N, 8)
        # firmware action path / mechanical extensions
        self.lo = torch.full((N, 2), -CMD_LIMIT, device=d); self.hi = torch.full((N, 2), CMD_LIMIT, device=d)
        self.rate = torch.full((N,), 1e9, device=d); self.qcmd = z(N, 2)
        self.cable_vec, self.ch_ipos = z(N, 3), z(N, 3)
        self.cable_pt = torch.tensor(CABLE_POINT, device=d)
        self.dr2 = z(N, 7)
        from .config import Ranges as _R
        _EXT = ("travel_deg", "max_rate", "fw_obs", "arm_hold_prob", "settle_prob", "backlash_deg", "extra_damp",
                "cable_n", "cable_prob")
        self.ext_scale = 1.0   # curriculum: 0 = original ranges, 1 = full extension ranges (set by the trainer)
        self.ext = any(getattr(ranges, f) != getattr(_R(), f) for f in _EXT)  # False: original env, same RNG stream
        self.ep_ret = z(N)
        self.stats = dict(selfcol_steps=z(N), max_pen=z(N), sat_frac=z(N), max_jvel=z(N), limit_steps=z(N),
                          propped_steps=z(N), energy=z(N))
        self.nan_resets = 0
        self.reset(torch.arange(N, device=d))

    # ------------------------------------------------------------------ randomization
    def _U(self, lo_hi, n):
        lo, hi = lo_hi
        return torch.tensor(self.rng.uniform(lo, hi, n), dtype=torch.float32, device=self.dev)

    def _sample_params(self, idx):
        n, r = len(idx), self.r
        mm = self.mass.sample(n, r, self.rng)
        T = lambda x: torch.tensor(x, dtype=torch.float32, device=self.dev)
        sub = np.stack([mm["mass"].sum(1), mm["mass"][:, 1] + mm["mass"][:, 2], mm["mass"][:, 2]], 1)
        tp = self._U(r.peak_torque, 2 * n).view(n, 2)
        w0 = torch.deg2rad(self._U(r.no_load_speed_deg, 2 * n).view(n, 2))
        b = tp / w0
        extra = self._U((r.extra_damp[0] * self.ext_scale, r.extra_damp[1] * self.ext_scale), 2 * n).view(n, 2) if self.ext else torch.zeros(n, 2, device=self.dev)
        p = dict(mass=T(mm["mass"]), ipos=T(mm["ipos"]), inertia=T(mm["inertia"]), iquat=T(mm["iquat"]),
                 subtreemass=T(sub), damping=b + extra, armature=self._U(r.armature, 2 * n).view(n, 2),
                 frictionloss=self._U(r.frictionloss, 2 * n).view(n, 2), floor_friction=self._U(r.floor_friction, n))
        if self.dev.type == "cpu":
            p = {k: v.cpu() for k, v in p.items()}
        self.b.set_params(idx, p)
        kp = self._U(r.kp_duty, 2 * n).view(n, 2)
        db = torch.deg2rad(self._U(r.deadband_deg, 2 * n).view(n, 2))
        self.servo[idx] = torch.stack([tp, b, kp, db], -1)
        self.lat[idx] = torch.round(self._U(r.latency_ms, n) / (1000 * CTRL_DT / DECIM)).int().clamp(0, 2 * DECIM)
        sgn = lambda m: torch.tensor(self.rng.choice([-1.0, 1.0], (n, m)), dtype=torch.float32, device=self.dev)
        self.acc_bias[idx] = sgn(3) * self._U((0, r.acc_bias[1]), 3 * n).view(n, 3) * (r.acc_bias[1] > 0)
        self.gyro_bias[idx] = sgn(3) * self._U((0, r.gyro_bias[1]), 3 * n).view(n, 3) * (r.gyro_bias[1] > 0)
        self.acc_noise[idx] = self._U(r.acc_noise, n)[:, None]
        self.gyro_noise[idx] = self._U(r.gyro_noise, n)[:, None]
        ang = torch.deg2rad(self._U(r.imu_tilt_deg, n))
        ax = torch.randn(n, 3, generator=self.gen, device=self.dev)
        self.R_imu[idx] = quat_to_mat(axis_angle_quat(ax, ang))
        self.obs_delay[idx] = torch.tensor(self.rng.integers(r.obs_delay_steps[0], r.obs_delay_steps[1] + 1, n) > 0,
                                           device=self.dev)
        self.ch_ipos[idx] = T(mm["ipos"])[:, 0]
        if self.ext:
            self._sample_ext(idx, n, r)
        self.push_max[idx] = self._U(r.push_force, n)
        self.push_t[idx] = 0
        self.dr_feat[idx] = torch.stack([tp.mean(1) / 0.17 - 1, w0.mean(1) / math.radians(550) - 1,
                                         self.lat[idx].float() / 10 - 1, p["floor_friction"].to(self.dev) - 0.6,
                                         T(mm["total"] * 1e3 / 100.7 - 1), kp.mean(1) / 7.2 - 1,
                                         db.mean(1) * 50, self.obs_delay[idx].float()], 1)

    def _sample_ext(self, idx, n, r):
        s = float(self.ext_scale)
        lerp = lambda full, lo_hi: (full - s * (full - lo_hi[0]), full - s * (full - lo_hi[1]))
        trv = torch.deg2rad(self._U(lerp(90.0, r.travel_deg), 4 * n).view(n, 4))
        self.lo[idx] = -trv[:, [0, 2]]; self.hi[idx] = trv[:, [1, 3]]
        rate = self._U(lerp(r.max_rate[1], r.max_rate), n)
        self.rate[idx] = torch.where(rate > 0, rate, torch.full_like(rate, 1e9))
        bl = torch.deg2rad(self._U((r.backlash_deg[0] * s, r.backlash_deg[1] * s), 2 * n).view(n, 2)) / 2
        if hasattr(self.b, "set_backlash"):
            self.b.set_backlash(idx.to(self.b.device), bl.to(self.b.device))
        cab = self._U((r.cable_n[0] * s, r.cable_n[1] * s), n) * torch.tensor(self.rng.random(n) < r.cable_prob, dtype=torch.float32, device=self.dev)
        az = self._U((0, 2 * math.pi), n); dn = self._U((0.0, 0.5), n)
        cv = torch.stack([torch.cos(az), torch.sin(az), -dn], 1)
        self.cable_vec[idx] = cv / cv.norm(dim=1, keepdim=True) * cab[:, None]
        self.dr2[idx] = torch.cat([trv / math.radians(90) - 1, (bl.mean(1) / math.radians(2))[:, None],
                                   (rate.clamp(max=20) / 20)[:, None], (cab / 0.25)[:, None]], 1)

    def _sample_orientation(self, idx):
        n, mode = len(idx), self.r.init
        q = torch.randn(n, 4, generator=self.gen, device=self.dev)
        q = q / q.norm(dim=1, keepdim=True)
        if mode == "random":   # mixture: 50% uniform SO(3), 25% on a side, 25% upside down
            u = torch.rand(n, generator=self.gen, device=self.dev)
            side, ud = self._side_quats(n), self._upside_quats(n)
            q = torch.where((u < 0.25)[:, None], side, torch.where((u < 0.5)[:, None], ud, q))
        elif mode == "on_side":
            q = self._side_quats(n)
        elif mode == "upside_down":
            q = self._upside_quats(n)
        elif mode == "upright":
            q = self._yaw(n, torch.zeros(n, 4, device=self.dev) + torch.tensor([1.0, 0, 0, 0], device=self.dev))
        return q

    def _yaw(self, n, q):
        yaw = torch.rand(n, generator=self.gen, device=self.dev) * 2 * math.pi
        qz = axis_angle_quat(torch.tensor([0.0, 0, 1], device=self.dev).expand(n, 3), yaw)
        return quat_mul(qz, q)

    def _perturb(self, n, q, deg):
        ax = torch.randn(n, 3, generator=self.gen, device=self.dev)
        ang = torch.deg2rad(torch.rand(n, generator=self.gen, device=self.dev) * deg)
        return quat_mul(axis_angle_quat(ax, ang), q)

    def _side_quats(self, n):
        k = torch.randint(0, 4, (n,), generator=self.gen, device=self.dev)
        axes = torch.tensor([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]], device=self.dev)[k]
        q = axis_angle_quat(axes, torch.full((n,), math.pi / 2, device=self.dev))
        return self._yaw(n, self._perturb(n, q, 20.0))

    def _upside_quats(self, n):
        k = torch.randint(0, 2, (n,), generator=self.gen, device=self.dev)
        axes = torch.tensor([[1.0, 0, 0], [0, 1, 0]], device=self.dev)[k]
        q = axis_angle_quat(axes, torch.full((n,), math.pi, device=self.dev))
        return self._yaw(n, self._perturb(n, q, 25.0))

    # ------------------------------------------------------------------ reset
    def reset(self, idx):
        if len(idx) == 0:
            return
        n = len(idx)
        self._sample_params(idx)
        bdev = self.b.device
        qpos = torch.zeros(n, 9, device=self.dev)
        qpos[:, 2] = 0.3
        qpos[:, 3:7] = self._sample_orientation(idx)
        qpos[:, 7:9] = (torch.rand(n, 2, generator=self.gen, device=self.dev) * 2 - 1) * math.radians(80)
        if self.r.init == "upright":
            qpos[:, 7:9] = 0.0
        qvel = torch.zeros(n, 8, device=self.dev)
        self.b.set_state(idx.to(bdev), qpos.to(bdev), qvel.to(bdev))
        z = self.b.lowest_z().to(self.dev)[idx]
        drop = 0.002 + torch.rand(n, generator=self.gen, device=self.dev) * 0.015
        if self.ext:
            settle = torch.rand(n, generator=self.gen, device=self.dev) < self.r.settle_prob
            drop = torch.where(settle, torch.full_like(drop, 0.0005), drop)
        qpos[:, 2] += -z + drop
        self.b.set_state(idx.to(bdev), qpos.to(bdev), qvel.to(bdev))
        q0 = torch.minimum(torch.maximum(qpos[:, 7:9], self.lo[idx]), self.hi[idx])
        if self.ext:
            hold = torch.rand(n, generator=self.gen, device=self.dev) < self.r.arm_hold_prob
            q0 = torch.where(hold[:, None], torch.zeros_like(q0), q0)  # firmware: target = hold pose at arming
        self.qcmd[idx] = q0
        self.cmd_buf[idx] = q0[:, None, :].expand(n, 3, 2)
        a0 = q0 / CMD_LIMIT
        self.act_hist[idx] = a0[:, None, :].expand(n, 2, 2)
        R = quat_to_mat(qpos[:, 3:7])
        acc0 = (R.transpose(1, 2) @ torch.tensor([0, 0, G], device=self.dev))  # at rest: specific force = +g up
        imu0 = torch.cat([acc0, torch.zeros(n, 3, device=self.dev)], 1)
        frame0 = self._frame(imu0, idx, a0)
        self.obs_hist[idx] = frame0[:, None, :].expand(n, HIST, FRAME)
        self.last_imu[idx] = imu0
        self.t[idx] = 0; self.dwell[idx] = 0; self.best_dwell[idx] = 0; self.first_up[idx] = -1
        self.hold[idx] = 0; self.hold_still[idx] = 0; self.succ[idx] = False
        self.ep_ret[idx] = 0
        for v in self.stats.values():
            v[idx] = 0

    # ------------------------------------------------------------------ observation
    def _frame(self, imu_true, idx, cmd_norm):
        n = imu_true.shape[0]
        R = self.R_imu[idx]
        acc = (R @ imu_true[:, :3, None])[..., 0] + self.acc_bias[idx] \
            + torch.randn(n, 3, generator=self.gen, device=self.dev) * self.acc_noise[idx]
        gyr = (R @ imu_true[:, 3:, None])[..., 0] + self.gyro_bias[idx] \
            + torch.randn(n, 3, generator=self.gen, device=self.dev) * self.gyro_noise[idx]
        acc = acc.clamp(-ACC_RANGE, ACC_RANGE) * ACC_SCALE
        gyr = gyr.clamp(-GYRO_RANGE, GYRO_RANGE) * GYRO_SCALE
        return torch.cat([acc, gyr, cmd_norm], 1)

    def obs(self):
        return self.obs_hist.reshape(self.N, OBS_DIM)

    def priv_obs(self, st=None):
        st = st or self._state()
        R = quat_to_mat(st["qpos"][:, 3:7])
        up_b = R[:, 2, :]  # world z expressed in body frame
        return torch.cat([self.obs(), up_b, st["qpos"][:, 7:9] / CMD_LIMIT, st["qvel"][:, 6:8] / 10.0,
                          st["qvel"][:, 3:6] / 5.0, st["qvel"][:, 0:3], st["qpos"][:, 2:3] * 10.0,
                          (self.dwell.float() / 500.0)[:, None], (self.t.float() / self.T)[:, None],
                          self.act_hist[:, 0], self.push_t.float()[:, None] / 5.0, self.dr_feat, self.dr2], 1)

    def _state(self):
        st = self.b.state()
        return {k: v.to(self.dev) for k, v in st.items()}

    # ------------------------------------------------------------------ step
    def step(self, action):
        N, dev = self.N, self.dev
        a = action.clamp(-1.0, 1.0)
        # firmware action path (lib/core control_core.cpp process_action/move_toward): clamp goal to travel,
        # slew-limit, clamp again. With default ranges (travel 90, no rate) this is the identity.
        goal = torch.minimum(torch.maximum(a * CMD_LIMIT, self.lo), self.hi)
        step = (self.rate * CTRL_DT)[:, None]
        self.qcmd = torch.minimum(torch.maximum(self.qcmd + torch.maximum(torch.minimum(goal - self.qcmd, step), -step),
                                                self.lo), self.hi)
        cmd = self.qcmd
        self.cmd_buf = torch.cat([cmd[:, None], self.cmd_buf[:, :2]], 1)
        # disturbances: random horizontal pushes on the chassis (0.1 s)
        start = (self.push_t == 0) & (torch.rand(N, generator=self.gen, device=dev) < self.r.push_prob) & (self.push_max > 0)
        if start.any():
            ang = torch.rand(N, generator=self.gen, device=dev) * 2 * math.pi
            mag = torch.rand(N, generator=self.gen, device=dev) * self.push_max
            vec = torch.stack([torch.cos(ang) * mag, torch.sin(ang) * mag, torch.zeros_like(mag)], 1)
            self.push_vec = torch.where(start[:, None], vec, self.push_vec)
            self.push_t = torch.where(start, torch.full_like(self.push_t, 5), self.push_t)
        xf = torch.zeros(N, 6, device=dev)
        xf[:, :3] = self.push_vec * (self.push_t > 0)[:, None]
        if self.r.cable_prob > 0:   # cable force at the cable exit: F at the CoM plus r x F
            qq = self.b.state()["qpos"][:, 3:7].to(dev)
            Rm = quat_to_mat(qq)
            rr = (Rm @ (self.cable_pt - self.ch_ipos)[..., None])[..., 0]
            xf[:, :3] += self.cable_vec
            xf[:, 3:] += torch.cross(rr, self.cable_vec, dim=1)
        self.push_t = (self.push_t - 1).clamp(min=0)
        bdev = self.b.device
        out = self.b.control_step(self.cmd_buf.to(bdev), self.lat.to(bdev), self.servo.to(bdev), xf.to(bdev))
        out = {k: v.to(dev) for k, v in out.items()}
        st = self._state()
        bad = ~(torch.isfinite(st["qpos"]).all(1) & torch.isfinite(st["qvel"]).all(1)) | (st["qvel"].abs() > 1e3).any(1)
        # ---- physical quantities
        R = quat_to_mat(st["qpos"][:, 3:7])
        upz = R[:, 2, 2].clamp(-1, 1)
        tilt = torch.acos(upz)
        w = st["qvel"][:, 3:6].norm(dim=1)
        v = st["qvel"][:, 0:3].norm(dim=1)
        q = st["qpos"][:, 7:9]
        flags = out["flags"]
        stable = S.stable_mask(tilt, w, v, flags)
        self.dwell = torch.where(stable, self.dwell + 1, torch.zeros_like(self.dwell))
        self.best_dwell = torch.maximum(self.best_dwell, self.dwell)
        self.first_up = torch.where((self.first_up < 0) & stable, self.t, self.first_up)
        hold = S.hold_mask(tilt, flags)
        self.hold = torch.where(hold, self.hold + 1, torch.zeros_like(self.hold))
        self.hold_still = torch.where(hold, self.hold_still + stable.long(), torch.zeros_like(self.hold_still))
        self.succ |= (self.hold >= S.DWELL_STEPS) & (self.hold_still >= S.STILL_FRAC * self.hold)
        # ---- reward (shaping; NOT used for success)
        rc = self.rc
        tp = self.servo[:, :, 0]
        energy = (out["tau2"] / tp ** 2).sum(1)
        jerk = (a - 2 * self.act_hist[:, 0] + self.act_hist[:, 1]).pow(2).sum(1)
        smooth = (a - self.act_hist[:, 0]).pow(2).sum(1)
        near_up = (tilt < UPRIGHT_TILT).float()
        at_limit = (q.abs() > HARD_LIMIT - math.radians(1)).any(1).float()
        r = (rc["tilt"] * (1 - tilt / math.pi) + rc["upright"] * torch.exp(-(tilt / 0.3) ** 2)
             + rc["stable"] * stable.float() + rc["pose"] * near_up * torch.exp(-(q ** 2).sum(1) / 0.15)
             - rc["energy"] * energy - rc["smooth"] * smooth - rc["jerk"] * jerk
             - rc["selfcol"] * flags[:, 3] - rc["limit"] * at_limit - rc["sat"] * out["sat"].sum(1))
        r = torch.where(bad, torch.full_like(r, -10.0), r)
        # ---- observation update
        imu = torch.cat([st["acc"], st["gyro"]], 1)
        all_idx = torch.arange(N, device=dev)
        imu_used = torch.where(self.obs_delay[:, None], self.last_imu, imu)
        self.last_imu = imu
        frame = self._frame(imu_used, all_idx, self.qcmd / CMD_LIMIT if self.r.fw_obs else a)
        self.obs_hist = torch.cat([frame[:, None], self.obs_hist[:, :-1]], 1)
        self.act_hist = torch.stack([a, self.act_hist[:, 0]], 1)
        # ---- bookkeeping
        s = self.stats
        s["selfcol_steps"] += flags[:, 3]
        s["max_pen"] = torch.maximum(s["max_pen"], (-out["mind"]).clamp(min=0) * flags[:, 3])
        s["sat_frac"] += out["sat"].mean(1)
        s["max_jvel"] = torch.maximum(s["max_jvel"], st["qvel"][:, 6:8].abs().max(1).values)
        s["limit_steps"] += at_limit
        s["propped_steps"] += near_up * ((flags[:, 1] + flags[:, 2]) > 0).float()
        s["energy"] += energy * CTRL_DT
        self.t += 1
        self.ep_ret += r
        trunc = (self.t >= self.T) | bad
        info = dict(tilt=tilt, stable=stable, flags=flags, energy=energy, bad=bad, trunc=trunc)
        if trunc.any():
            idx = trunc.nonzero()[:, 0]
            info["final"] = dict(idx=idx, ret=self.ep_ret[idx].clone(), best_dwell=self.best_dwell[idx].clone(),
                                 first_up=self.first_up[idx].clone(), final_dwell=self.dwell[idx].clone(),
                                 succ=self.succ[idx].clone(), final_hold=self.hold[idx].clone(),
                                 bad=bad[idx].clone(), **{k: v[idx].clone() for k, v in s.items()})
            info["final_priv"] = self.priv_obs(st)[idx]
            self.nan_resets += int(bad.sum())
            self.reset(idx)
        return self.obs(), r, trunc, info
