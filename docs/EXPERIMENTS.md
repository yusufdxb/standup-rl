# Physical experiments

How the reported trials were run, what was recorded, and how every metric is computed. All reported numbers
are regenerated from the raw files by `analysis/make_figures.py` (output: `docs/figures/`, see
[FIGURES.md](figures/FIGURES.md), including automatic cross-checks between the indices and the raw logs).

## Setup

- One robot (as in [BUILD](BUILD.md)), policy ft4_s0_q8 (sha256 1b0f70aa...) in every trial, two firmware builds
  ([below](#firmware-used)). Each `summary.json` records the firmware, policy and full configuration of its trial;
  `releases/v1.0-continuous-recovery/robot_config_live.json` is the configuration archived after C2.
- Flat table surface; surface material not recorded.
- Tethered by a flexible USB-C cable from a 5 V 3 A supply (except the cable series, which compares cables).
- Host: a laptop on the same Wi-Fi network running `robot/scripts/trial.py` (heartbeat, telemetry capture).
  The policy runs on the robot; the host does not compute any control output.

## Firmware used

| Firmware (`meta.fw.version`) | Trials |
|---|---|
| 0.1.0+2e37921 | T1 to T4, S, U, F, J, H, L, D and the probes |
| 0.1.0+d3eb2bd | C2 and the validation campaign |

Two firmware commits separate them (private history; the d3eb2bd sources are in `firmware/`):

- be57aa7: the supervisor judges "upright" from the measured gravity vector instead of the roll/pitch filter, which
  lags about 1 s; the on-board log keeps the most recent samples instead of stopping when full.
- d3eb2bd: a fall must last `fall_confirm_s` (0.1 s) before standing ends, and while standing the joints can return to
  neutral at `neutral_rate` (off by default, 2 rad/s in `continuous.json`).

The policy, its observations and the mapping from action to joint target did not change. The firmware latch that ended
the 2e37921 trials used the lagging filter; the reported times are recomputed from the gravity vector for all trials.
The J, L and D series were not repeated on d3eb2bd.

## Trial types

| Series | Label | Profile | Start | Protocol |
|---|---|---|---|---|
| Early trials | T1 to T4 | (pre-profile) | side-on | first physical attempts with the stiff cable |
| Cable isolation | S1, S2 | not recorded in the index | side-on | stiff cable, hand-supported |
| | U1, U2 | not recorded in the index | side-on | stiff cable, unsupported |
| | F1 to F5 | `lower_only_baseline.json` | same | flexible cable, unsupported; upper joint clamped at neutral |
| Two-joint fixed poses | J1 to J5 | `two_joint.json` | lying side-on (body -Y up) | one attempt allowed |
| | L1 to L6 (L3b) | `two_joint.json` | lower horn up | start orientation gated after arming (`--start-up`, `--start-angle-tol`) |
| | H1, H2 | `two_joint.json` | lower horn up | as L but without the post-arm gate (superseded by L) |
| | D1 to D5 | `two_joint.json` | lower horn down | |
| Probes | HP1, DP1, UP1 | `two_joint.json` | | `--probe`: arm, settle at neutral, record orientation, disarm; no policy, excluded from success counts |
| Continuous | C2 | `continuous.json` | as left by the operator | armed once for 300 s; the operator tips the robot over by hand, in varied directions, after each stand |
| Campaign | falls, inverted, joints | `continuous.json` / per-pose profiles | see [CAMPAIGN_RESULTS](CAMPAIGN_RESULTS.md) | `robot/scripts/campaign.py` |

Profiles (`robot/profiles/*.json`) set the joint limits and supervisor timing and are read back before arming.
`two_joint.json` and `lower_only_baseline.json` allow one attempt of 6 s; `continuous.json` allows 3
consecutive attempts of 6 s per fall, confirms a fall after 0.1 s above 15 deg, and returns the joints to
neutral at 2 rad/s after each standing latch.

Example commands (host on the same network as the robot, or on its access point):

```sh
robot/.venv/bin/python robot/scripts/trial.py --host standup.local --profile robot/profiles/two_joint.json \
    --start-up=0,-1,0 --max-s 15 --note "J1"
robot/.venv/bin/python robot/scripts/trial.py --host standup.local --profile robot/profiles/continuous.json \
    --continuous --max-s 300 --note "C2"
robot/.venv/bin/python robot/scripts/continuous_report.py records/trials/<stamp>
```

`records/sim_checks_20261210/run_series_trial.sh` is the wrapper used for the fixed-pose series (labels,
start-up vectors and profiles). A trial ends at the first of: standing held for `--stand-hold-s` (default
5 s), the robot leaving RUNNING (fault, SELFRIGHT after the attempt limit, comm loss), `--max-s`, or Ctrl-C;
it always disarms.

**Discarded trials** keep their data and carry a `discarded` reason in the index: L2 (robot fell off the
table), L3 (operator error, reported by the operator). Validity was decided by the operator at the time and
recorded before analysis. L3 is also a recorded failure: tilt stayed near 66 deg from about 1 to 4.5 s with both joint
commands at their limits, as in H1, and the 6 s attempt timed out. "Discarded" states the operator's cause, "stalled"
what the log shows; the log cannot confirm the cause. Counting L3, the gated lower-horn-up result is 5/6.

## Success criteria and metrics

All tilt values are the angle between the chassis +z axis and the **measured gravity vector**:
`tilt = acos(a_z / |a|)` from the accelerometer (chassis frame, after calibration and axis map). The firmware's
own roll/pitch estimate (complementary filter, about 1 s lag) is not used for metrics: it read upright up to
1.8 s late on the L trials (fig7).

| Metric | Definition |
|---|---|
| Upright | tilt < 15 deg |
| Still | max absolute gyro component < 0.5 rad/s |
| Standing latch | upright and still continuously for 1.0 s (the firmware supervisor's rule; also recomputed offline) |
| Stood (trial success) | the standing latch was reached within the attempt limit with no fault |
| Time to upright | from the start of RUNNING (fixed-pose trials) or the policy hand-off after a fall (C2) to the first sample with tilt < 15 deg |
| Time to standing latch | from the same start to the end of the 1.0 s upright-and-still window |
| Peak tilt | maximum tilt during the fall and recovery |
| Recovered (C2) | a fall followed by a standing latch; `attempts` counts supervisor attempts used |
| Hold metrics | max and standard deviation of tilt while standing after the latch |

Code: `robot/standup_robot/trial_metrics.py` (on-board logs), `robot/scripts/continuous_report.py` (C2).
C2 falls are detected from the supervisor's STANDING transitions in telemetry; tilt excursions of 15 deg or
more while STANDING that did not end STANDING (debounced) are listed but not counted as falls, and falls whose
peak tilt stays below 25 deg are flagged as possible false detections (none in C2).

## Data dictionary

Each trial directory `records/trials/<YYYYMMDD_HHMMSS>/` (host local time of the trial start) contains:

### `telemetry.jsonl` (host capture of the WebSocket telemetry, about 17 to 20 Hz)

One JSON object per frame (`"type": "t"`). Main fields:

| Field | Unit | Meaning |
|---|---|---|
| `t_ms` | ms | robot clock (milliseconds since boot) |
| `seq` | count | control-loop iteration (not a frame counter) |
| `_rx` | s | host receive time, Unix epoch (host clock) |
| `state`, `mode` | | supervisor state (DISARMED, ARMED_HOLD, RUNNING, CALIB, SHADOW) and derived mode |
| `faults` | | latched faults, comma separated |
| `acc` | g | accelerometer, chassis frame, calibrated (MEASURED) |
| `gyro` | rad/s | gyro, chassis frame, calibrated (MEASURED) |
| `acc_raw`, `gyro_raw` | m/s^2, rad/s | sensor frame, before bias and axis map |
| `roll`, `pitch` | rad | firmware complementary-filter estimate (ESTIMATED, lags about 1 s) |
| `act` | [-1, 1] | policy output |
| `q_cmd` | rad | joint targets after clamps and rate limit (COMMANDED) |
| `us_cmd` | us | pulse widths sent to the servos (null when outputs are off) |
| `q_meas` | | always null: no joint feedback |
| `sr` | | supervisor: `standing`, `attempt`, `failures`, `max`, `t_state` (s), `last` (none, stood, timeout) |
| `loop_hz`, `jit_rms`, `jit_max`, `exec_avg`, `exec_max`, `overruns` | Hz, us | control loop timing |
| `inf_us`, `inf_max`, `inf_mean` | us | policy inference time |
| `pol_id`, `pol_name` | | first 8 hex digits of the loaded policy sha256, policy name |
| `rssi`, `comm_age` | dBm, ms | Wi-Fi signal, age of the last host heartbeat |
| `heap`, `heap_min` | bytes | free memory |

### `run_*.bin` (on-board 50 Hz log)

Little-endian records of 64 bytes (`LOG_DTYPE` in `robot/standup_robot/client.py`): `t_us` (u32, robot
microseconds), `state` (u8; 2 = RUNNING), `flags` (u8), `exec_us` (u16), `infer_us` (u16), `faults` (u16 bit
mask), `acc` (3 x f32, g), `gyro` (3 x f32, rad/s), `roll`, `pitch` (f32, rad), `act` (2 x f32), `q_cmd`
(2 x f32, rad), `replay_idx` (i32, -1 without replay). The on-board ring buffer holds the last 1024 samples
(about 20 s). Decode with `numpy.fromfile(path, dtype=LOG_DTYPE)`. `t_us / 1000` is on the same clock as
`t_ms`.

### `summary.json`

`meta`: note, firmware version, policy (name, sha256, self-test result), full robot configuration, boot
count, start roll/pitch, profile, host start/end time (Unix s), `twin_record` (name of the twin recording,
not in git). `summary`: end reason, frame count, duration, stood, first standing time, attempts, faults after,
loop rate minimum, overruns, IMU errors, and `onboard` (metrics recomputed from the on-board log).

### `continuous_report.json` (C2)

`duration_s`, `falls`, `recovered`, `standing_tilt_excursions_not_counted` (`t`, `dur_s`, `max_tilt`), and
`events` per fall: `t_fall` (s from session start), `start_up_body` (unit up vector in the chassis frame at
hand-off), `start_tilt_deg`, `start_q_cmd`, `landed_up_body`, `peak_tilt_deg`, `attempts`, `timeouts`,
`attempt_boundaries`, `t_to_upright_s`, `t_to_standing_latch_s`, `outcome`, `stand` (stability while standing
and neutral return).

### Indices

`records/trials/series.jsonl` (fixed-pose series and C2) and `records/trials/cable_series.jsonl` (S, U, F):
one object per trial with `label`, `dir`, `profile`, `stood`, `faults`, `discarded` (reason, if any), `note`,
start-orientation fields (`pre_acc`, `post_up`, `post_tilt`), metric fields as above, and `metrics_v2`
(gravity-vector metrics). Some top-level `t_upright_s` values in older index entries came from the lagging
firmware filter; `make_figures.py` recomputes from the on-board logs and lists every mismatch in
`docs/figures/data_checks.json`.

`records/robot_logs_backup_20261210/` holds a backup of the robot's on-board log files from the same day.

### Timestamps and clocks

Two clocks: the robot clock (`t_ms`, `t_us`, monotonic since boot) and the host clock (`_rx`,
`t_host_start`). Metrics use only the robot clock. Twin recordings (not in git) were stamped with the host
clock; `twin/trial.py` aligns telemetry and on-board logs on the robot clock.

## Cable isolation series

Early trials failed with the robot perched about 25 deg short of upright. To separate the cable from the
policy, side-on starts were run with the stiff cable supported by hand (S), unsupported (U)
and with a flexible cable (F). Result: S 2/2, U 1/2 (U2 stalled at a median 24.4 deg tilt and latched
SELFRIGHT), F 5/5. All later trials used the flexible cable. See `docs/figures/fig3_cable_isolation.png`.

## Validation campaign

Run on the same frozen baseline with `robot/scripts/campaign.py` (blocks: falls, inverted, joints; one line
per run in `records/campaign/campaign.jsonl`, sessions under `records/campaign/<block>/<stamp>/` with the same
files as above plus `runner_console.log`). Definitions, per-block protocol, results, exclusions and the power
interruptions are in [CAMPAIGN_RESULTS](CAMPAIGN_RESULTS.md), which is the authoritative record. In short:
falls 49/50 stood (1 interrupted by a power reset); hand-placed inverted attempts 10/10 stood (2 landed
inverted); non-neutral joints 6/6 valid starts stood, 2/6 sustained the 5 s hold, 2 excluded, 2 not run;
endurance not run. The suspected cause of the resets, an intermittent USB-C power connection, is unconfirmed.

The joints block arms with `servo.hold_rad` set to the pose, so arming moves the joints before the policy
starts; two poses stood the robot up during arming and were excluded.

## Safety during experiments

- Clear the area around the robot; the arm moves at up to 20 rad/s and can pinch fingers. Tip the robot over
  by pushing the chassis, not by holding the arm.
- Keep the USB-C plug within reach: unplugging it is the only hardware stop. DISARM and the comm-loss watchdog
  are software stops.
- Run on a table with a margin from the edge, or on the floor (L2 fell off the table).
- `trial.py` always disarms at the end, on Ctrl-C and on error. Watch servo temperature in long sessions;
  stalled servos heat up (`fault_response: limp` releases them on a fault).
