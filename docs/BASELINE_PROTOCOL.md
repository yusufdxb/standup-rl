# Protocol: was reinforcement learning needed?

Written and committed to local git before any held-out episode was run (private history; GitHub first received it after
scoring, so there is no outside timestamp). Everything here is **simulation** on the CPU reference
model (`model/rl/standup_c3_r3d_rl.xml`, 40 hulls). The scripted controller has never run on the robot.

## Controllers

- **policy**: the exact file on the robot, `ft4_s0_q8.spol` (sha256 1b0f70aa..., checked at load), int8 weights and
  int16 activations as in the firmware.
- **scripted**: `src/standup/scripted.py`, a state machine (wait, wind up, throw, catch, hold, retry) with two tuned
  primitives for each of the four faces the robot rests on. Tuned by `src/baseline/tune_scripted.py`.

Both get the same 24-value observation (quantized to the MPU-6050 resolution) at 50 Hz and return the same normalized
action, which passes through the same clamps (calibrated joint limits -1.51..1.40 and -1.27..1.55 rad), 20 rad/s rate
limit, latency and servo model. The scripted controller keeps internal state (attitude estimate, timers); the policy
only sees three frames.

**Not symmetric, by construction:** the script is tuned in this simulator with the calibrated joint limits. The policy
was trained on a different contact model (single hulls) before those limits were measured, over sampled limits of 65
to 90 deg. The ablation arms below are trained with the calibrated limits, which gives an RL reference with the same
knowledge.

## Seeds

| Use | Seeds |
|---|---|
| Training (ablation) | 1, 2, 3 |
| Scripted tuning | 200000 to 299999 |
| Scripted selection (validation) | 300000 to 399999 |
| **Held-out comparison** | **400000 to 499999**, 1000 paired episodes per condition |
| Harness checks during development | 900000 (300 policy episodes per pose set were looked at) |

The existing seed ranges of the project (10000, 50000, 70000, 90000) are not reused.

## Start states

Unless stated: random orientation (50% uniform, 25% side, 25% upside down), placed on the floor, joints commanded to
neutral for 1.5 s as after arming, then the controller starts. `pose_*` starts at the body-up vector measured in the
hardware trials (J side-on, L lower horn up, D lower horn down) with 2 deg jitter, random yaw and no settling.
`varied_dropped` starts 2 to 17 mm above the floor with random joint angles and no settling.

## Conditions

`varied` randomizes everything the deployed policy was fine-tuned on (`ROBUST2`: torque, speed, latency, gains,
friction, masses, sensor noise and bias, backlash, cable force) except pushes. The other conditions change one factor
from nominal; the list and values are `CONDS` in `src/baseline/compare_controllers.py`.

## Metrics

- **Recovered (primary):** the project's existing criterion (`src/standup/success.py`): within a 20 s episode, 10 s
  continuously below 15 deg, chassis on the floor, links off it, at least 90% of steps still, no penetration above 1 mm.
- **Stood within 6 s:** the hardware trials' definition: tilt below 15 deg and every gyro axis below 0.5 rad/s for 1.0 s,
  reached within one 6 s attempt window. True chassis tilt is used, not the accelerometer.
- **Time to standing latch / to upright:** end of that 1.0 s window / first sample below 15 deg; 20 s if never.
- **Effort:** integral of (torque / peak torque)^2 summed over both joints, until the latch and over 20 s.
- **Refell:** tilt above 15 deg for 0.1 s after the latch. Also the largest tilt after the latch.

## Statistics and decision rule

Episodes are paired by world. Rates: Wilson 95%. Paired rate differences: Bonett-Price 95%, with discordant counts.
Paired mean differences: percentile bootstrap, 10,000 resamples over episodes. No correction for the number of
secondary conditions; they are descriptive.

The verdict uses `varied`, metric **recovered**, scripted minus policy:
lower bound above 0: the script beats the policy in simulation; lower bound above -2 points: it matches;
upper bound below 0: the policy is better; otherwise inconclusive.

## Domain-randomization ablation

`src/baseline/train_ppo_cpu.py`: arms `none`, `half`, `full` (ROBUST2 including pushes), 3 seeds, 30 M steps each from
scratch, same PPO settings as `robust_s1`, final weights, no selection. All arms share the calibrated joint limits, the
rate limit and the start distribution. This is less than the deployed policy got (72.7 M + 80 M steps).

An arm counts as trained only if, for every seed, success in its own training distribution is at least 90% over the
last 2000 episodes and rose by less than 2 points over the last 5 M steps. Otherwise the results are reported as a
pilot and no conclusion about randomization is drawn from that arm. Held-out: the same seeds and worlds as above, 500
episodes per condition and policy. The unit of replication is the training seed (n = 3 per arm), so seed-level values
are shown and no significance test is made.

## Amendments

All dated 2026-12-21 and made before any held-out episode was scored. Seeds, conditions, metrics and the decision rule
are unchanged.

1. **Scripted structure.** Validation after the first tuning round showed 76% single-attempt failure from the face with
   body -Y up. Primitives may now repeat their swing up to six times, and that face is searched again (`--refine`).
2. **Tuning cap.** The refinement running at the time of this note (6,561-sequence grid, 4 starts x 12 generations on
   the -Y face, then 12 joint generations) is the last one. Its validation-selected result is the controller that is
   compared, whatever its strength.
3. **Start-face labels.** Faces are named by the body axis that points **up**. The recorded raw IMU data of the hardware
   trials confirm J (side-on) = -Y up, L = -X up, D = +X up (`tests/test_hardware_start_faces.py`).
4. **Per-face results** are reported next to every average, because the average depends on how often each face occurs.
   This is descriptive and does not enter the verdict.
5. **Secondary conditions `pose_J_settled_nominal` and `pose_J_settled_varied`.** A diagnostic on tuning seeds
   (`src/baseline/diagnose_side_on.py`) showed that from the measured side-on attitude the policy's first throw depends
   strongly on whether the robot has settled with its joints at neutral, which it had in the trials and which the
   original `pose_J_*` conditions leave out. Those stay in the comparison unchanged; the settled versions are added.
6. **Correction to amendment 5.** The on-board logs show that J1-J5 were armed only 0.04 to 0.10 s before the policy
   started (L and D: 0.5 to 0.8 s, at rest). Before arming the servos are limp, so the joint angles at the start of the
   J trials are unknown, and it is wrong to say that the robot had settled at neutral. Neither `pose_J_*` nor
   `pose_J_settled_*` reproduces the J start; both stay as declared, and neither is presented as a replica of the trials.

## Added after scoring (2026-12-22)

The registered analysis above is reported unchanged. These were added after the results had been seen and are labelled so
wherever they appear: the balanced average over faces; the comparison of the retrained ablation policies with the script and
the deployed policy; and the ablation cell `latency_10ms`, which the registered list omitted and which was run after an
independent review of the results.
