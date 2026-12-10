"""Independent physical success definition (not derived from the reward).

Stable upright step: chassis tilt < 15 deg, |omega| < 0.5 rad/s, |v| < 0.05 m/s, chassis touching the floor,
and neither the middle link nor the arm touching the floor (robot stands on its base, not propped).
Upright-hold step: tilt < 15 deg, chassis on floor, mid link and arm off the floor (no propping).
Episode success: a continuous upright-hold window of >= DWELL_S in which >= 90% of steps are also stable (tolerates
brief push transients), no invalid self-collision (penetration > 1 mm), no non-finite state.
Strict success (also reported): >= DWELL_S of consecutive fully stable steps.
"""
import torch
from .config import UPRIGHT_TILT, STABLE_W, STABLE_V, DWELL_S, CTRL_DT

DWELL_STEPS = int(round(DWELL_S / CTRL_DT))
PEN_INVALID = 1e-3


def stable_mask(tilt, w, v, flags):
    return (tilt < UPRIGHT_TILT) & (w < STABLE_W) & (v < STABLE_V) & (flags[:, 0] > 0) & (flags[:, 1] == 0) & (flags[:, 2] == 0)


STILL_FRAC = 0.9


def hold_mask(tilt, flags):
    return (tilt < UPRIGHT_TILT) & (flags[:, 0] > 0) & (flags[:, 1] == 0) & (flags[:, 2] == 0)


def episode_success(final):
    return final["succ"] & (final["max_pen"] <= PEN_INVALID) & (~final["bad"])


def episode_success_strict(final):
    return (final["best_dwell"] >= DWELL_STEPS) & (final["max_pen"] <= PEN_INVALID) & (~final["bad"])
