# Live digital twin (read-only)

Local web UI that shows the Standup C3 R3d robot from its telemetry next to an independent MuJoCo sim driven by the
same joint commands.

![twin UI](../docs/measurements/twin/twin_ui_live_replay.png)

## Read-only contract

Toward the robot the twin issues only `GET /api/status`, `GET /api/config` and one WebSocket subscription on
`ws://<host>:81/`. It never sends a WebSocket message (no auth, no heartbeat, no command); only protocol pong and close
frames go out. The "Resync sim" button acts on the local sim only. `mock_robot.py` counts every client message and
reported `client_msgs=0` in all tests.

## Setup and launch

```
cd twin
uv venv --python 3.12 .venv && uv pip install --python .venv/bin/python -r requirements.txt
.venv/bin/python twin.py                     # robot standup.local (or --host <ip>)
open http://127.0.0.1:8790
```

The model is generated on first run by the unmodified `src/build_model.py <twin/build/model> --train` (the same
training MJCF as `model/rl/standup_c3_r3d_train.xml`, one convex hull per part), into the gitignored `twin/build/`.

Options: `--host H[:port]`, `--fallback ''`, `--ws-port`, `--port` (UI, bound to 127.0.0.1), `--delay` (display
delay, default 0.2 s), `--no-record`, `--replay FILE.jsonl[.gz] [--resim] [--loop]`, `--replay-trial DIR|LABEL`,
`--duration S`.

Offline test: `.venv/bin/python mock_robot.py [--silence-at 5 --silence-for 3 --close-at 12]` then
`.venv/bin/python twin.py --host 127.0.0.1:18080 --ws-port 18081 --fallback ''`.
Screenshot: `.venv/bin/python screenshot.py out.png [--url ...]` (installed Chrome, headless).

## What is shown, and how it is labelled

- TWIN pane: chassis tilt from the MEASURED body-frame gravity vector `acc` fused with `gyro` on the host
  (`core.UpFilter`: vector complementary filter on the body-frame up direction, 0.1 s time constant, accelerometer
  weight reduced when |acc| leaves 1 g), posed as the minimal rotation from body up to world up (heading not
  observable, held at 0; no Euler singularity at pitch +-90 deg). Tilt = acos(up_z). The firmware roll/pitch
  (alpha 0.98 at 50 Hz, about 1 s time constant) is shown only as "firmware est" for comparison: on hardware
  2026-12-10 it read 75 deg after a fast stand while the gravity vector read 1.6 deg. Joints posed from COMMANDED
  `q_cmd`. There is no joint feedback (`q_meas` is null),
  so the joint pose is never a measurement. Placed with its lowest collision point on the floor.
- SIM pane: MuJoCo physics, nominal servo law of `src/standup/backend_cpu.py` with `config.NOMINAL` constants
  (0.17 N m, 550 deg/s, kp 7.2/rad, 0.5 deg deadband, 20 ms latency). Commands are scheduled on the mapped robot
  time. The sim also runs the firmware attitude filter on its own IMU so "sim est" is comparable with "robot est";
  "sim true" is the exact sim attitude. Initialized from the first frame (orientation and q_cmd); "Resync sim" resets
  it to the current twin pose.
- Panels: tilt (twin, firmware est, sim true), MEASURED gyro, COMMANDED q_cmd (with sim joint angle), policy action, loop_hz, link delay and
  frame age, state, mode, faults, IMU, heap, RSSI, comm_age, inference time, frame gaps.

## Timing

- Robot `t_ms` is mapped to the host clock with offset = min over 10 s of (rx - t_ms); "delay" is the per-frame
  delay above that minimum. A `t_ms` restart (reboot) resets the mapping and the sim.
- Display time is host time minus `--delay`; the twin is interpolated between frames at that time and the sim is
  stepped to it, so both panes share one time axis. The browser renders on its own requestAnimationFrame loop and
  interpolates (lerp, slerp) between 60 Hz backend snapshots.
- No frame for 0.5 s: LOST (red pill and banner, last frame held). No frame for 1.5 s on an open socket, or socket
  closed: reconnect, alternating host and fallback.
- `seq` counts control iterations, not frames; gaps are detected from `t_ms` steps above 2.5x the recent median.

## Recording and replay

Every live session records to `twin/records/twin_<time>.jsonl` (gitignored): `meta`, `robot` (GET results), `c`
(connection events), `f` (raw frame with rx and mapped time), `s` (60 Hz snapshot: twin roll, pitch, q and sim qpos,
attitude, joint q, target, gyro). `--replay` replays frames in real time and shows the recorded sim trajectory
(`--resim` re-simulates instead).

## Orientation test

`.venv/bin/python test_orientation.py [TRIAL_DIR ...]` (default J1 and D5 with the 50 Hz on-board log, C2 host
telemetry only). Passes when, in still periods, p95 |twin tilt - acc tilt| <= 3 deg, the best alignment lag during
motion is <= 60 ms and the twin settles to within 3 deg of the gravity tilt within 150 ms (p90) of each still onset.
Result 2026-12-10: p95 0.19 / 0.35 / 0.33 deg, lag 0 ms; settle p90 0 / 0 / 100 ms for the twin versus 252 / 0 /
1020 ms for the firmware estimate; C2 firmware estimate off by up to 74.6 deg while still.

## Experiment replay (records/trials)

```
.venv/bin/python twin.py --replay-trial C2          # or records/trials/<stamp>, or any series.jsonl label
open http://127.0.0.1:8790
```

`trial.py` builds one track per trial (cached in `twin/build/trials/`): the on-board 50 Hz log (`run_*.bin`,
`LOG_DTYPE`) where it covers the time range, host telemetry (~17 Hz) elsewhere; both are on the robot clock (log
t_us / 1000 = t_ms, zero offset on C2). Supervisor fields (`sr`) exist only in host frames and are held between them.
The twin is resampled at 50 Hz. The SIM pane is MuJoCo driven by `q_cmd`, re-initialized from the twin pose at each
policy hand-off (RUNNING start and each FALL) and mirrors the twin while not RUNNING; with the nominal, unidentified
servo constants it does not reproduce every stand (J1: the sim stalls near 59 deg), which is a model gap, not a
replay error. Plots (playhead-centred window, plus a whole-session overview): tilt (twin, raw acc, firmware est,
sim), |gyro|, commanded joints with sim joints, supervisor state / standing / attempt lane. Markers: state changes,
STOOD (standing latch rises), FALL n (latch drops while RUNNING), attempt changes; shaded spans are 50 Hz log
coverage. Player: play/pause, speed 0.25 to 20x, scrubber, jump to event. No robot connection in this mode.

## Presentation media

Headless 1080p export with the installed Chrome and ffmpeg (`export_video.py`; without ffmpeg it writes PNG frames
and prints the ffmpeg command). From the repo root:

```
twin/.venv/bin/python twin/export_video.py C2 docs/media/twin_replay_C2_session_x10.mp4 --speed 10 --win 30
twin/.venv/bin/python twin/export_video.py J1 docs/media/twin_replay_J1_recovery_realtime.mp4 --speed 1 --win 8
```

C2 (`20261210_140128`): full 300 s continuous session, 15 owner tip-overs, 15/15 recovered, at 10x. Host telemetry
except the last 20 s (the on-board log ring holds 1024 samples). J1 (`20261210_130839`): one side-on recovery in
real time, fully covered by the 50 Hz log.

## Design decisions

- Stack: Python backend (mujoco, aiohttp) plus a three.js front end on localhost, chosen over the mjpython viewer:
  the viewer cannot host dashboards and plots alongside the 3D view, needs mjpython on macOS, and renders on the
  physics thread. The browser side gives a decoupled render loop, a studio look (PBR, environment light, soft
  shadows) and loads the same CAD STL meshes in the body frames of the MJCF. three.js r160 is vendored in `web/vendor`
  so it works without internet. Alternative considered: server-side MuJoCo offscreen render streamed as images
  (heavier, adds latency, no interactive orbit).
- Sim model: the existing training MJCF via the repo generator, not a new physics model. The servo law is a 20-line
  numpy copy of `CpuBackend.control_step` because importing that backend pulls in torch.
- Twin orientation: host vector complementary filter on body-frame up (acc + gyro), chosen over (a) the firmware
  roll/pitch (1 s lag, Euler singularity, hypot(roll, pitch) is not the tilt) and (b) acc-only with smoothing (lags or
  jitters on impacts; the gyro term carries fast motion). A full quaternion filter (Madgwick/Mahony) adds nothing
  here because heading is unobservable without a magnetometer. Replace if the firmware publishes a quaternion.
- Experiment replay and export run in the same page as the live view (one renderer, same look); the trial track is
  precomputed so scrubbing is exact and video frames are deterministic (`window.renderAt(t)`).
- Replace when: joint feedback appears (pose joints from `q_meas`), the firmware reports a quaternion with yaw, or
  a system-identified servo model supersedes `config.NOMINAL`.

## Known limits

- Twin joints are commands, not positions; a stalled or unpowered servo (PWM off) is not visible in the twin.
- Sim divergence from the robot is expected after contacts (chaotic) and from nominal, unidentified servo constants;
  use Resync. The sim starts from the robot's estimated attitude with zero velocity.
- Twin tilt uses the accelerometer as the gravity reference: sustained linear acceleration biases it (impacts are
  down-weighted, not removed); heading (yaw) is never shown for the twin. On 17 Hz host telemetry the gyro
  prediction is coarse during fast motion. The firmware roll/pitch remain what the robot itself uses.
- Display delay 0.2 s: measured live delay above minimum p95 83 ms, max 171 ms at 20 Hz; frames later than the
  delay are held, not extrapolated.
