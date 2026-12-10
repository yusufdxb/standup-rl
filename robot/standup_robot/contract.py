"""Observation/action contract shared with the firmware (firmware/lib/core/src/contract.h).

Contract v2 follows the training environment (src/standup/config.py, env.py):
  actor obs = 3 frames, newest first, each [clamp(acc,+-4g)/g (3), clamp(gyro,+-1000dps)/8 (3), prev_cmd/CMD_LIMIT (2)]
  action    = a in [-1,1]^2 ; joint target (rad, CAD-pose zero) = a * CMD_LIMIT
  rate      = 50 Hz
Change firmware, this file and the env together and bump CONTRACT_ID.
"""
from __future__ import annotations

import math

import numpy as np

CONTRACT_ID = 2
FRAME = 8
HIST = 3
OBS_DIM = FRAME * HIST
ACT_DIM = 2
G = 9.81
ACC_RANGE = 4 * G
GYRO_RANGE = math.radians(1000)
ACC_SCALE, GYRO_SCALE = 1.0 / G, 1.0 / 8.0
CMD_LIMIT = math.radians(90.0)
CONTROL_HZ = 50
OBS_CLIP = 8.0           # RunningNorm clamp in src/standup/policy.py
NORM_EPS = 1e-6          # RunningNorm: (x - mean) / sqrt(var + eps)

FRAME_NAMES = ["acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z", "cmd_lower", "cmd_upper"]
OBS_NAMES = [f"{n}[t-{k}]" for k in range(HIST) for n in FRAME_NAMES]
ACT_NAMES = ["a_lower", "a_upper"]
JOINTS = ["j_lower", "j_upper"]


def make_frame(acc_mps2, gyro_rads, q_cmd) -> np.ndarray:
    f = np.empty(FRAME, np.float32)
    f[0:3] = np.clip(np.asarray(acc_mps2, np.float32), -ACC_RANGE, ACC_RANGE) * np.float32(ACC_SCALE)
    f[3:6] = np.clip(np.asarray(gyro_rads, np.float32), -GYRO_RANGE, GYRO_RANGE) * np.float32(GYRO_SCALE)
    f[6:8] = np.asarray(q_cmd, np.float32) / np.float32(CMD_LIMIT)
    return f


class ObsHistory:
    """Mirror of firmware ObsHistory: reset() fills all slots, push() inserts newest first."""

    def __init__(self):
        self.h = None

    def reset(self, frame):
        self.h = np.tile(np.asarray(frame, np.float32), (HIST, 1))

    def push(self, frame):
        if self.h is None:
            return self.reset(frame)
        self.h = np.vstack([np.asarray(frame, np.float32)[None], self.h[:-1]])

    def obs(self) -> np.ndarray:
        return self.h.reshape(OBS_DIM).copy()


def action_to_targets(a, act_scale, act_offset, q_prev, q_min, q_max, max_rate, dt) -> np.ndarray:
    """Mirror of firmware process_action(): clip, scale, clamp to calibrated limits, rate limit."""
    a = np.clip(np.asarray(a, dtype=np.float32), -1.0, 1.0)
    goal = np.clip(np.asarray(act_offset) + np.asarray(act_scale) * a, q_min, q_max)
    step = np.asarray(max_rate, dtype=np.float32) * dt
    q = np.asarray(q_prev, dtype=np.float32) + np.clip(goal - q_prev, -step, step)
    return np.clip(q, q_min, q_max).astype(np.float32)
