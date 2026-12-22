# Validation campaign results (2026-12-10)

Physical validation of the frozen baseline `v1.0-continuous-recovery` (firmware 0.1.0+d3eb2bd, policy
`ft4_s0_q8` sha256 1b0f70aa..., calibration in `releases/v1.0-continuous-recovery/robot_config_live.json`).
No firmware, policy, calibration or recovery-logic change was made during the campaign. Runner:
`robot/scripts/campaign.py`; every run is under `records/campaign/<block>/`, one line per run in
`records/campaign/campaign.jsonl`; per-fall metrics from `robot/scripts/continuous_report.py`
(`continuous_report.json` in each session directory). Falls were applied by hand by the operator.

## Definitions

- **Fall**: tilt (angle between body +Z and the measured gravity vector) >= 15 deg sustained for 0.1 s
  while the supervisor reported STANDING.
- **Upright**: first time after the fall that the gravity-vector tilt is < 15 deg.
- **Standing (latch)**: tilt < 15 deg and max |gyro| < 0.5 rad/s continuously for 1 s (firmware supervisor).
  "Stood" in this document means the standing latch was reached.
- **Sustained recovery** (fixed-start trials only): standing latch reached and standing then held for 5 s.
- **Attempt**: 6 s supervisor window; a fall that is not standing after 3 consecutive attempts latches a
  fault and disarms (never reached in this campaign).
- Times are measured from the fall confirmation on the robot clock (host telemetry, ~17 Hz).

## Summary

| Block | Runs | Outcome |
|---|---|---|
| Random-direction falls | 50 falls, 2 sessions (armed once each) | 49 stood (39 on the first attempt, 10 on the second); 1 interrupted by a power reset |
| Hand-placed "inverted" starts | 10 attempts, 1 session; plus 1 earlier session interrupted | 10/10 stood on the first attempt; only 2 of the 10 landed inverted (see below) |
| Non-neutral initial joints | 8 of 10 poses run (stopped after a power reset) | 6 valid starts: 6/6 stood, 2/6 completed the 5 s hold; 2 starts excluded; 2 poses untested |
| 15-min endurance | not run | stopped to prioritize the release |

These results are from one robot, one operator, one table surface and a tethered USB-C supply. They show
repeated recovery under these conditions; they do not establish a general reliability figure.

## Random-direction falls (`records/campaign/falls/`)

- Sessions `20261210_141955` (46 falls) and `20261210_142602` (4 falls, completes the 50).
- 49 of 50 falls reached the standing latch: 39 on the first attempt, 10 on the second, none needed a third.
- Time to upright: median 0.80 s, max 7.3 s. Time to standing latch: median 2.3 s, 90th percentile 7.6 s,
  max 10.0 s.
- 23 of 50 falls landed with the body inverted (body +Z pointing down by more than 60 deg); peak tilt 172 deg.
- All 10 second-attempt recoveries landed in the same region: lower horn up, rolled toward inverted (the
  region where the earlier fixed-start trials H1 and L3 stalled; L3 was discarded as an operator error, see
  [EXPERIMENTS](EXPERIMENTS.md#trial-types)). In 6 of them the policy kept the same
  saturated command across the attempt boundary; in 4 it produced a new movement. All stood within 10.1 s.
- 1 fall (session 141955, t = 255.6 s) was interrupted by a power-on reset of the robot during recovery and
  is counted as not stood. 18 brief tilt excursions >= 15 deg while standing (each <= 0.1 s) were filtered
  by the fall debounce; no fall was flagged as a possible false detection (peak tilt < 25 deg).

## Hand-placed inverted starts (`records/campaign/inverted/`)

- Session `20261210_143002`: 10 attempts in which the operator picked up the standing robot and set it down
  intending an inverted pose. 10/10 stood on the first attempt; time to upright median 0.36 s (max 0.76 s);
  standing latch median 1.49 s (max 1.88 s).
- Measured landing orientation: 2 inverted, 5 on the -Y side, 2 lower horn down, 1 lower horn up. One
  attempt reached only 25.6 deg peak tilt. This block is therefore reported as 10 hand-placed attempts,
  not 10 inverted starts; inverted landings are better represented by the 23 in the falls block.
- Session `20261210_142650` (earlier, interrupted): 1 attempt stood; the second was interrupted by a
  brownout reset. Its telemetry file was lost in the runner crash (fixed since); the console log is kept
  and the frames are in the twin recording of that time.

## Non-neutral initial joints (`records/campaign/joints/`)

Each trial: robot lying still, arming moves both joints to the pose (`servo.hold_rad`), then the policy
runs; end at 5 s standing hold or 20 s.

| Pose (lower, upper) rad | Tilt after arming | Result |
|---|---|---|
| (+1.40, -1.27) | 1 deg | excluded: the arming motion itself stood the robot up |
| (+1.40, +1.55) | 89 deg | stood at 1.3 s; 5 s hold not completed (tilted again, time limit) |
| (-1.51, -1.27) | 91 deg | stood at 1.6 s; 5 s hold not completed |
| (-1.51, +1.55) | 1 deg | excluded: the arming motion itself stood the robot up |
| (+0.70, +0.80) | 91 deg | stood at 2.0 s; 5 s hold completed |
| (-0.80, -0.60) | 69 deg | stood at 1.0 s; 5 s hold not completed |
| (+0.70, -0.60) | 59 deg | stood; run ended by telemetry loss (cause not established) |
| (-0.80, +0.80) | 69 deg | stood; 5 s hold completed |
| (+1.00, 0.00) | - | not run |
| (0.00, +1.20) | - | not run |

Whether the incomplete holds were caused by the robot or by the next placement starting early cannot be
determined from the data; they are reported as stood without sustained recovery.

## Power interruptions

The robot reset log (`/api/status` sys.reset_history) shows, in order: a power-on reset during a recovery
in the falls block (boot 36), a brownout during a recovery in the first inverted session (boot 37), a
power-on reset when the operator reseated the USB-C plug, which had not been fully inserted (boot 38), and
a power-on reset after joints pose 8 while the robot was disarmed with its servos unpowered (boot 39). The
operator also reported unplugging the cable once by accident between sessions. The telemetry loss during
joints pose 7 is not explained by the reset log.
**Suspected cause: an intermittent USB-C power connection at the robot.** This is not a confirmed
diagnosis: there is no supply-voltage sensing, and simultaneous servo load may contribute (the brownout
occurred during a recovery). The reset that occurred with the servos unpowered is not explained by servo
load. No hardware change was made.

## Earlier results with the same policy

- Session C2 (`records/trials/20261210_140128`, same firmware): 300 s, armed once, 15/15 operator tip-overs stood on the
  first attempt; median time to upright 0.50 s; standing latch 1.42-3.76 s; peak tilt 134 deg.
- Fixed-start trials (firmware 0.1.0+2e37921, see [EXPERIMENTS](EXPERIMENTS.md#firmware-used)): side-on 5/5 (J1-J5), lower horn up 5/5 valid (post-arm gated), lower horn down 5/5;
  lower-joint-only 5/5 (F1-F5). Index: `records/trials/series.jsonl`.
