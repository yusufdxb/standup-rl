# Digital twin (optional)

`twin/` is a local, read-only web view of the robot: a 3D twin posed from telemetry next to an independent
MuJoCo simulation driven by the same joint commands, with live plots. Nothing in the robot's control depends
on it. Full reference: [twin/README.md](../twin/README.md).

## Install and run

```sh
uv venv --python 3.12 twin/.venv
uv pip install --python twin/.venv/bin/python -r env/requirements-twin.txt   # pinned; twin/requirements.txt lists the loose names
twin/.venv/bin/python twin/twin.py --host standup.local          # live (or --host 192.168.4.1 on the robot's access point)
twin/.venv/bin/python twin/twin.py --replay-trial C2             # replay a recorded trial, no robot needed
open http://127.0.0.1:8790                                       # any browser; the UI binds to localhost only
```

The first run builds the twin's model with `src/build_model.py --train` into the git-ignored `twin/build/`.
`twin/mock_robot.py` provides an offline test robot. three.js r160 is vendored in `twin/web/vendor/` (MIT), so
the UI works without internet. Video export (`twin/export_video.py`) needs Google Chrome and ffmpeg.

**Read-only contract:** toward the robot the twin only sends `GET /api/status`, `GET /api/config` and one
WebSocket subscription; it never sends a command, heartbeat or authentication. It cannot arm or move the robot.

## What is measured, commanded, estimated and simulated

| Shown | Source | Kind |
|---|---|---|
| Chassis orientation of the twin (tilt and direction) | accelerometer gravity vector fused with the gyro on the host (vector complementary filter, 0.1 s) | **MEASURED** (heading about vertical is not observable and is held at 0) |
| Gyro plot | `gyro` | **MEASURED** |
| Joint angles of the twin | `q_cmd` | **COMMANDED**: there is no joint position feedback (`q_meas` is null). The real joint can lag, stall or be blocked without the twin showing it |
| "firmware est" tilt | firmware roll/pitch complementary filter (alpha 0.98, about 1 s lag) | **ESTIMATED** on the robot; shown for comparison only |
| SIM pane, "sim true", sim joints | MuJoCo with the nominal servo law driven by `q_cmd` | **SIMULATED** (unidentified nominal servo constants) |
| "sim est" | the firmware filter applied to the simulated IMU | **SIMULATED ESTIMATE** |
| State, mode, faults, supervisor lane | telemetry | reported by the robot |

**Reading the joints correctly.** Because the twin's joints are commands, the twin can show a pose the real
robot is not in. Example: in the single fixed-pose trials (J, L, D) the policy drives the joints to their
commanded limits while righting the robot, and the single-trial profile does not return them to neutral after
standing. The twin therefore shows the arm swung sideways at its limit while the chassis (measured) is upright.
In the continuous session C2 the supervisor returns both joints to neutral after each standing latch, so the
twin's arm returns upright.

**Mirror.** The twin renders the CAD-equivalent robot. The demonstrated robot is the y-mirror of the CAD
(see [FIRMWARE](FIRMWARE.md#assembly-mirror)), so the twin is the mirror image of what a camera sees.

## Replay of recorded trials

`--replay-trial` accepts a label from `records/trials/series.jsonl` (for example `C2`, `J1`), a trial
directory, or a stamp. The track combines the on-board 50 Hz log where it covers the time range and host
telemetry elsewhere, both on the robot clock. The SIM pane is re-initialized from the twin pose at each policy
hand-off. With the nominal servo constants the simulation does not reproduce every stand (for J1 it stalls near
59 deg): that is a model gap, not a replay error.

Videos produced this way (`twin/export_video.py`):

- `docs/media/twin_replay_C2_session_x10.mp4`: session C2, 300 s at 10x, 15/15 recoveries (primary demo).
- `docs/media/twin_replay_J1_recovery_realtime.mp4`: trial J1 in real time. Caption: joints are held at their
  commanded limits after standing; the chassis is upright.

## Validation

- `twin/test_orientation.py` (offline, on recorded trials J1, D5 and C2): in still periods the twin tilt
  matches the gravity tilt with p95 error 0.19 / 0.35 / 0.33 deg, alignment lag 0 ms during motion; the
  firmware estimate was off by up to 74.6 deg while still in C2. Rerun:
  `twin/.venv/bin/python twin/test_orientation.py`.
- Live synchronization (owner session, 383 s on the real robot, 2026-12-10; the recording is not in this
  repository): the twin received 99.8% of the frames the trial runner received (7615/7633), median arrival
  offset -1.5 ms relative to the runner (p95 0.9 ms, one 913 ms burst), displayed chassis up versus measured
  gravity median 0.11 deg, p95 1.58 deg.

Twin recordings of live sessions (`twin/records/`, host clock) are not included in this release; they contain
local network data.

## Replays of the logs

A read-only web twin replays recorded telemetry or follows the live robot. The chassis pose comes from the
**measured** gravity vector and gyro, the joints from the **commanded** angles (there is no joint feedback), next to
an independent MuJoCo simulation driven by the same commands.

<p align="center">
<img src="media/twin/C2_fall.png" alt="Twin replay, mid-fall" width="49%">
<img src="media/twin/C2_recovery.png" alt="Twin replay, mid-recovery" width="49%">
</p>
<img src="media/twin/C2_standing.png" alt="Twin replay, standing" width="100%">
<p align="center"><sub><i>Twin replay of session C2, fall 7 of 15: mid-fall (top left), mid-recovery (top right) and standing. Each view shows the twin and simulation panes, telemetry tiles, tilt and angular-rate plots, commanded joint angles, the supervisor lane and the replay controls.</i></sub></p>

In single fixed-pose trials such as J1 the joints stay at their commanded limits after standing, so the arm appears
sideways while the chassis is upright ([J1 screenshot](media/twin/J1_standing.png)). Twin replay videos:
[C2 at 10x](media/twin_replay_C2_session_x10.mp4), [J1 in real time](media/twin_replay_J1_recovery_realtime.mp4).
Details: [docs/TWIN.md](TWIN.md).
