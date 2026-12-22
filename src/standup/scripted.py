"""Scripted (non-RL) self-righting controller: a state machine around tuned wind-up / throw / catch primitives.

It uses exactly what the policy gets: the newest frame of the 24-value observation (accelerometer, gyro, previous
joint command) at 50 Hz, and it returns the same normalized 2-joint action that goes through the same firmware clamps
and rate limit. Unlike the policy it keeps internal state (an attitude estimate and timers).

With the joints at neutral the settled robot lies on one of four faces (chassis +X, -X, +Y or -Y up) or stands.
  WAIT    joints to neutral until the gyro is quiet, then pick the face from the estimated gravity direction
  WINDUP  move the links to the face's wind-up pose for a fixed time
  THROW   swing both links to the throw pose; the reaction rolls the chassis; ends on tilt or on time
          If the tilt trigger has not fired, WINDUP and THROW repeat up to `swings` times, which pumps energy into
          the rocking motion (one swing is not enough from the -Y face)
  CATCH   move to the catch pose, which brakes the roll and balances the robot on its base
  HOLD    keep the command while upright; on a fall or a failed catch go back to WAIT and retry
On consecutive failed attempts the controller alternates between the face's two primitives.
Everything is a few dozen float operations per step, batched here over n worlds.
"""
import json
import math

import torch

from .config import CMD_LIMIT, CTRL_DT

FACES = ("+X", "-X", "+Y", "-Y")
FACE_UP = torch.tensor([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]])
# per-primitive parameters: angles in rad, times in s
PARAMS = ("wind_lower", "wind_upper", "t_wind", "throw_lower", "throw_upper", "catch_tilt", "t_throw",
          "catch_lower", "catch_upper", "swings")
JOINT_LO, JOINT_HI = (-1.51, -1.27), (1.40, 1.55)  # calibrated limits of the robot (robot_config_live.json)
LOW = (JOINT_LO[0], JOINT_LO[1], 0.10, JOINT_LO[0], JOINT_LO[1], 0.05, 0.06, JOINT_LO[0], JOINT_LO[1], 0.5)
HIGH = (JOINT_HI[0], JOINT_HI[1], 0.80, JOINT_HI[0], JOINT_HI[1], 1.70, 0.60, JOINT_HI[0], JOINT_HI[1], 6.5)

WAIT, WINDUP, THROW, CATCH, HOLD = range(5)
STILL_W = 0.5          # rad/s, largest gyro component that counts as still
WAIT_STILL_S, WAIT_MAX_S = 0.06, 1.0
CATCH_MAX_S = 1.2      # an attempt that is not upright and still by then has failed
UPRIGHT, FALLEN = math.radians(12.0), math.radians(20.0)
STILL_HOLD_S, FALL_S = 0.10, 0.10
ACC_GAIN, ACC_BAND = 0.05, 0.15   # accelerometer correction of the gyro-integrated gravity direction, | |a|-1 | gate


class ScriptedController:
    def __init__(self, n, prim):
        """prim: tensor [2, 4, 10] (primitive set, face, PARAMS) or [n, 2, 4, 10] for one parameter set per world."""
        prim = torch.as_tensor(prim, dtype=torch.float32)
        self.prim = prim.expand(n, 2, 4, len(PARAMS)) if prim.ndim == 3 else prim
        self.n, self.row = n, torch.arange(n)
        self.phase = torch.full((n,), WAIT)
        self.t, self.quiet, self.fall = torch.zeros(n), torch.zeros(n), torch.zeros(n)
        self.face, self.fails = torch.zeros(n, dtype=torch.long), torch.zeros(n, dtype=torch.long)
        self.swing = torch.zeros(n)
        self.u = None
        self.cmd = torch.zeros(n, 2)

    @classmethod
    def from_json(cls, n, path):
        return cls(n, torch.tensor(json.load(open(path))["primitives"]))

    def _attitude(self, acc, gyr):
        norm = acc.norm(dim=1, keepdim=True).clamp(min=1e-3)
        a = acc / norm
        if self.u is None:
            self.u = a.clone()
        u = self.u + CTRL_DT * torch.cross(self.u, gyr, dim=1)       # gravity direction seen from a rotating body
        u = u + ACC_GAIN * ((norm - 1).abs() < ACC_BAND) * (a - u)
        self.u = u / u.norm(dim=1, keepdim=True)
        return torch.acos(self.u[:, 2].clamp(-1, 1))

    def __call__(self, obs):
        acc, gyr = obs[:, 0:3], obs[:, 3:6] * 8.0
        tilt = self._attitude(acc, gyr)
        still = gyr.abs().amax(1) < STILL_W
        ph = self.phase
        self.t = self.t + CTRL_DT
        self.quiet = torch.where(still, self.quiet + CTRL_DT, torch.zeros_like(self.quiet))
        self.fall = torch.where((ph == HOLD) & (tilt > FALLEN), self.fall + CTRL_DT, torch.zeros_like(self.fall))
        p = self.prim[self.row, self.fails % 2, self.face]
        e = 0.5 * CTRL_DT
        # WAIT: leave when quiet (or after WAIT_MAX_S); at rest the accelerometer is the gravity direction
        go = (ph == WAIT) & ((self.quiet > WAIT_STILL_S - e) | (self.t > WAIT_MAX_S - e))
        if go.any():
            rest = go & still
            a = acc / acc.norm(dim=1, keepdim=True).clamp(min=1e-3)
            self.u = torch.where(rest[:, None], a, self.u)
            tilt = torch.acos(self.u[:, 2].clamp(-1, 1))
            self.face = torch.where(go, (self.u @ FACE_UP.T).argmax(1), self.face)
        up = tilt < UPRIGHT
        nxt = torch.where(go, torch.where(up, HOLD, WINDUP), ph)
        nxt = torch.where((ph == WINDUP) & (self.t > p[:, 2] - e), THROW, nxt)
        self.swing = torch.where(go, 0.0, self.swing)
        end = (ph == THROW) & (self.t > p[:, 6] - e)
        self.swing = self.swing + end.float()
        nxt = torch.where(end, torch.where(self.swing < torch.round(p[:, 9]), WINDUP, CATCH), nxt)
        nxt = torch.where((ph == THROW) & (tilt < p[:, 5]), CATCH, nxt)
        caught = (ph == CATCH) & up & (self.quiet > STILL_HOLD_S - e)
        missed = (ph == CATCH) & ~caught & (self.t > CATCH_MAX_S - e)
        nxt = torch.where(caught, HOLD, nxt)
        nxt = torch.where(missed | (self.fall > FALL_S - e), WAIT, nxt)
        self.fails = torch.where(caught, 0, self.fails + missed.long())
        changed = nxt != ph
        self.phase, self.t = nxt, torch.where(changed, torch.zeros_like(self.t), self.t)
        p = self.prim[self.row, self.fails % 2, self.face]
        c = self.cmd
        c = torch.where((nxt == WAIT)[:, None], torch.zeros_like(c), c)
        c = torch.where((nxt == WINDUP)[:, None], p[:, 0:2], c)
        c = torch.where((nxt == THROW)[:, None], p[:, 3:5], c)
        c = torch.where((nxt == CATCH)[:, None], p[:, 7:9], c)
        self.cmd = c                                                   # HOLD keeps the last command
        return c / CMD_LIMIT
