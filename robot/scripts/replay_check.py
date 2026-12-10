"""Replay a recorded MuJoCo episode through the robot's SHADOW pipeline and compare with the recording.

    STANDUP_HOST=... robot/.venv/bin/python robot/scripts/replay_check.py replay/robust_s1_f32/ep0.npz
    (same as: standup replay-check replay/robust_s1_f32/ep0.npz)

Needs imu_backend=mock, DISARMED, the recording's policy active (robust_s1) and uncalibrated servos with
hold_rad 0 so SHADOW uses the recording semantics. Exit status 1 if obs > --obs-tol or act > --act-tol.
"""
import argparse
import json
import sys
from pathlib import Path

from standup_robot.client import Robot
from standup_robot.replay import load_episode, run_on_robot

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("episode", type=Path)
ap.add_argument("--host")
ap.add_argument("--steps", type=int)
ap.add_argument("--obs-tol", type=float, default=1e-5)
ap.add_argument("--act-tol", type=float, default=1e-4)
ap.add_argument("--keep-replay", action="store_true")
ap.add_argument("--log-out", type=Path)
a = ap.parse_args()
rep = run_on_robot(Robot(a.host), load_episode(a.episode, a.steps), a.keep_replay, a.log_out)
print(json.dumps(rep, indent=2))
ok = (rep.get("compared_steps") == rep["episode_steps"] and rep.get("max_abs_obs_diff", 1) <= a.obs_tol
      and rep.get("max_abs_act_diff", 1) <= a.act_tol)
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
