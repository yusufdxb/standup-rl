# Was reinforcement learning needed?

**Everything on this page is simulation.** The scripted controller has never run on the robot, and the simulator has known
gaps to the robot that affect this comparison (listed below, next to the results).

**Answer.** In this unvalidated simulator, over its registered mix of randomized starts, the deployed policy recovers more
often than this one tuned script (92.3% against 84.5%, paired difference 7.8 points [5.3, 10.2]), entirely because of
-Y-up starts (body -Y axis pointing up, the side-on pose).

- **Other starts from rest:** the script is level or better from the other three simulated resting faces. This does not hold for
  the attitude recorded in the lower-horn-up trials, nor with servo calibration errors or a moving start.
- **Was RL needed?** For most settled starts in this simulator, no. It handled the hard face, which this script did not within its
  tuning cap. A better script may exist.
- **Actuator delay can reverse the ranking:** the script leads at 10 ms, the policy at 20 and 40 ms.

**Registration.** [BASELINE_PROTOCOL](BASELINE_PROTOCOL.md) was registered in local git before scoring (commit 9777bdf, 2026-12-21
16:22 -0500; final parameters 08066c6, 21:31; results 576c7ee, 22:31). That history is private and GitHub first received it after
scoring, so there is no outside timestamp. All tables: [results/TABLES.md](../results/TABLES.md), from
`src/baseline/report.py`.

## The scripted controller

`src/standup/scripted.py`: wait until still, choose the face from the accelerometer, wind up, throw, catch, hold; retry with a
second primitive after a failure. It uses the same sensors, 50 Hz rate, joint limits, 20 rad/s rate limit and quantized
observation as the policy. It keeps an attitude estimate and timers, which the policy does not have.

**Tuning effort** (tuning and validation seeds only): two completed runs with 1,078,848 episodes and 239.5 M control steps,
plus two abandoned searches and diagnostics that were not counted exactly. The policy had 152.7 M training steps. The first
round left the face with body -Y up at 76% single-attempt failure; repeated swings and an exhaustive grid of 6,561 pose
sequences reduced its 6 s failure rate from 68% to 47% on validation seeds, and tuning then stopped at the cap set in the
protocol.

## Results

| Start face (axis pointing up), `varied` | share of starts | policy recovered | scripted | difference, points |
|---|---|---|---|---|
| +X | 18.6% | 89.8% | 99.5% | +9.7 [+4.9, +14.3] |
| -X | 14.7% | 91.8% | 98.6% | +6.8 [+1.9, +11.5] |
| +Y | 27.4% | 99.3% | 100.0% | +0.7 [-0.7, +2.1] |
| **-Y** (side-on trials J) | 34.5% | 87.8% | 55.9% | **-31.9 [-37.2, -26.2]** |
| upright | 4.8% | 95.8% | 100.0% | +4.2 [-3.8, +11.8] |
| all starts (primary) | 100% | 92.3% | 84.5% | -7.8 [-10.2, -5.3] |

The registered average is the primary result. It depends on the mix, and the mix is a property of the test: random orientations
(50% uniform, 25% side, 25% upside down), then settling with the joints at neutral, happen to give 34.5% -Y starts. That share is
**not** derived from, or checked against, how the real robot falls; a different mix would change the average. As a
**secondary** figure, added after the results were seen, the balanced average (four faces weighted equally) gives:

| Condition | registered average, difference | balanced average, difference (secondary) |
|---|---|---|
| `varied` (primary) | -7.8 [-10.2, -5.3] | -3.7 [-5.7, -1.5] |
| `varied` + calibration error (gain +-7%, offset +-8 deg) and 3 mm CoM shift | -12.9 [-15.7, -10.0] | -11.4 [-14.4, -8.4] |
| `varied`, dropped, joints random, no settling | -10.1 [-12.9, -7.3] | -10.1 [-12.9, -7.3] |
| nominal parameters | -14.4 [-16.9, -11.8] | -11.2 [-13.0, -9.4] |

**Sensitivity to actuator delay** (nominal parameters otherwise). The logs fit a delay above 35 ms, upper end untested (the simulator clamps
latency at 40 ms), so 40 ms is a boundary value, not an estimate:

| Latency | policy recovered | scripted | difference, points |
|---|---|---|---|
| 10 ms | 80.1% | 89.4% | +9.3 [+6.3, +12.2] |
| 20 ms (nominal) | 97.7% | 83.3% | -14.4 [-16.9, -11.8] |
| 40 ms | 100.0% | 80.7% | -19.3 [-21.7, -16.8] |

The ranking reverses at 10 ms and the gap is widest at 40 ms, the longest delay that can be simulated, so the delay has to be measured before the size of the
difference means anything for the robot.

- **Speed and effort** (`varied`): median time to the standing latch 2.56 s for the policy and 2.30 s for the script, but the
  mean is 1.13 s [0.76, 1.53] longer for the script because it fails more often. Mean effort to the latch 1.16 and 0.99
  (difference -0.17 [-0.28, -0.06]).
- **Standing:** neither controller fell again after the latch in any condition.
- **Where the script is better:** slow servos (+8.2 points [+5.6, +10.8]), high gear friction (+10.6 [+7.8, +13.3]) and 10 ms
  latency. **Where the policy is better:** most other single-factor changes.
- **Starts at the attitudes recorded on the robot**, script minus policy, all of them:

  | Recorded attitude | nominal parameters | `varied` |
  |---|---|---|
  | D, lower horn down (+X up) | +8.4 [+6.6, +10.1] | +8.1 [+6.3, +9.9] |
  | L, lower horn up (-X up) | **-27.6 [-30.8, -24.3]** | **-20.9 [-23.7, -18.1]** |
  | J, side-on (-Y up), not settled | **-50.4 [-54.0, -46.6]** | **-34.5 [-37.8, -31.0]** |
  | J, settled (secondary) | **-55.8 [-59.0, -52.4]** | **-35.6 [-38.9, -32.1]** |

  L is a -X start, a face where the script leads when the robot starts from its **simulated** resting attitude. The recorded
  attitude is 20 deg away from that and the script then loses clearly, probably because its throws are tuned to the
  simulated resting attitudes. The per-face table therefore does not carry over to the recorded poses.
- **Both are weak at friction 0.3:** 68.6% and 70.4% (+1.8 [-1.3, +4.9]).

![Held-out comparison](figures/fig9_baseline_comparison.png)

**Not symmetric:** the script was tuned in this simulator with the robot's calibrated joint limits. The policy was trained
earlier, on a simpler contact model and over a range of limits. This favours the script. Policies retrained from scratch with
the calibrated limits (30 M steps, next section) remove that advantage. With full randomization all three seeds are ahead of the
script in each of the 11 registered ablation conditions: by 11.6 to 15.4 points in `varied`, and between 4.2 and 27.6 over all of
them. **Not at 10 ms latency** (post hoc): there one seed is 14.4 points behind the script [-18.9, -9.8], one is level and one is
10.6 ahead. Compared with the deployed policy they lead by 3.4 to 7.2 points in `varied`, lead at low friction, weak torque and slow
servos, are about level in the other registered single-factor conditions, and range from -6.0 to +19.0 points at 10 ms. None of this was pre-registered, and these policies have not been exported or run on the robot.

## Known gaps between the simulator and the robot

| Gap | Evidence | Likely effect on this comparison | What would resolve it |
|---|---|---|---|
| **Start joint angles of J1-J5 are unknown** | the servos were armed only 0.04 to 0.10 s before the policy started and were limp before | direction unknown. The `pose_J_*` rows are not replicas of the trials: over the possible start angles the simulated policy is upright within 0.6 s in 0 to 100% of episodes | side-on trials with measured joint angles ([MODEL_VALIDATION](MODEL_VALIDATION.md), part B) |
| **Resting attitude differs by 20 deg (L) and 24 deg (D)** | recorded accelerometer against the settled simulation; no joint offset within +-24 deg explains it | large and not in one direction: started at the recorded L attitude the script is 21 to 28 points behind, at the D attitude 8 ahead | part A: cable, clips, centre of mass, contact points |
| **Actuator delay** | first motion on the third control step in 10 of 10 L and D trials; the simulator shows this at 40 ms but not at 35 ms or below. The logs fit a delay above 35 ms, upper end untested, because the simulator clamps latency at 40 ms | in favour of the policy up to 40 ms (script 19.3 points behind, against 14.4 at the nominal 20 ms); unknown beyond that | servo bench ([SERVO_SYSID](SERVO_SYSID.md)) |

The policy stood 5 of 5 times from the side-on pose on the robot, upright after about 0.4 s. For one robot and five trials the
lower 95% limit of the success rate is 48%.

## Does domain randomization matter?

Three arms (nominal parameters only, half of the ranges, full ROBUST2 ranges), three training seeds each, 30 M steps from
scratch on CPU, same recipe, final weights. All nine runs met the convergence rule fixed in the protocol. Recovered, mean of three
seeds (each seed in brackets), 500 held-out simulated episodes per cell:

| Condition | none | half | full |
|---|---|---|---|
| `varied` | 88.1 (92.4, 81.2, 90.6) | 91.4 (95.4, 88.0, 90.8) | **97.7** (95.8, 97.8, 99.6) |
| `varied` + calibration error and CoM shift | 76.1 (79.4, 69.2, 79.6) | 77.7 (83.4, 73.8, 76.0) | **87.2** (86.2, 85.6, 89.8) |
| `varied`, dropped | 89.1 (92.2, 84.4, 90.6) | 92.4 (93.2, 91.0, 93.0) | **97.7** (96.2, 98.0, 98.8) |
| nominal | 100.0 | 99.9 | 99.2 (97.6, 100.0, 100.0) |
| friction 0.3 | **100.0** | 97.1 (96.2, 98.2, 97.0) | 91.3 (77.8, 98.0, 98.0) |
| calibration error alone | 96.7 (97.4, 95.4, 97.4) | 96.3 (98.2, 93.4, 97.2) | 97.7 (96.0, 97.6, 99.4) |

- **When many parameters vary together**, every full-randomization seed is above every seed of the other arms. `varied` is close
  to what the full arm was trained on, so this is expected; it also leads when calibration errors and a CoM shift, which no arm
  was trained on, come on top.
- **With one parameter changed at a time** these conditions mostly cannot show a benefit: the arm without randomization is at
  100% in 7 of the 8 (nominal included), so there is a ceiling. What they can show is a cost.
- **Full randomization has costs.** At friction 0.3 one seed drops to 77.8%. At 10 ms latency, a cell that the registered list left
  out and that was run after the independent review (500 held-out episodes), it recovers 87.5% (74.8, 88.0, 99.8) against 100%
  in every seed without randomization, 99.7% with half, and 89.2% for the script on the same worlds.
- The registered list tested only 40 ms among the latencies, which hid this cost.
- Three seeds per arm: no significance test is made. This says nothing about transfer to the robot, where the true parameters
  are not known.

![Ablation](figures/fig10_dr_ablation.png)

Follow-up idea, not tested: [a hybrid of both controllers](HYBRID_PROPOSAL.md).

## Reproduce

Linux, Python 3.12 environment from [QUICKSTART](QUICKSTART.md), and gcc: the native stepper
(`src/standup/backend_native.py`) is compiled on first use (single-threaded if the compiler has no OpenMP; not tested on macOS) and is bit-identical to the Python reference backend
(`tests/test_native_backend.py`). Results are deterministic for a given platform and library versions.

```sh
PY=.venv-sim/bin/python
$PY src/baseline/compare_controllers.py --out results/baseline/heldout          # 28 conditions x 1000 pairs, CPU
$PY src/baseline/compare_controllers.py --ablation results/ablation --episodes 500 --out results/ablation/heldout
$PY src/baseline/compare_controllers.py --ablation results/ablation --episodes 500 --conds latency_10ms --out results/ablation/posthoc_latency10  # post hoc
$PY src/baseline/report.py                                                       # tables and figures
src/baseline/run_ablation.sh                                                     # retrain the 9 ablation policies
$PY src/baseline/tune_scripted.py --help                                         # tuning; see the docstring for both rounds
```

Round 1 of the tuning ran with commit 9777bdf of the development repository, before the swing count was added; its
result file is `results/baseline/scripted_round1.json`.

## Limitations

- Simulation only, one robot design, a start mix that is not justified against real falls, assumed servo constants, and the three gaps above. The size and even the sign of the
  difference on the robot are unknown.
- One scripted structure, tuned by one procedure. Its failure from one face shows the limit of this effort, not of
  scripted control.
- The secondary conditions are descriptive and not corrected for their number.
- Exploratory findings on servo randomization, settling and start states ([results/exploratory](../results/exploratory)) were not
  pre-registered and do not enter the verdict.

## Robot experiment needed (January)

Not possible with the frozen firmware: the script needs its own build, which must keep the supervisor, limits and rate
limit unchanged, and must reproduce the Python controller on recorded observations before it moves the robot.

1. **Design:** 40 pairs from the -Y face and 20 pairs from each of the other three (200 trials), faces in random order. Each pair runs both controllers back to back from the same
   face, order decided by coin flip, joints held at neutral for at least 1.0 s and at rest before the start, start attitude within
   5 deg between the two, one attempt of 6 s. Same day, surface, cable and supply per pair; servo cooling pauses.
2. **Record:** on-board log, joint angles at the start from tagged video, surface, servo case temperature.
3. **Primary result:** difference in "stood within 6 s" over the 40 pairs from the -Y face, Bonett-Price 95% interval. If the
   robot behaved like the simulation (73% against 45%, discordant pairs 32% and 4%), 40 pairs would exclude zero with a
   probability of 91%, 25 pairs with 70%. The other faces are secondary: 20 pairs only detect large differences.
4. **Interpretation:** interval below 0: the policy is better on this robot. Above 0: the script is. Including 0: undecided,
   reported as such. Per-face results are reported in every case.
5. **Stop** if a servo case reaches 55 C, a joint hits its stop audibly, or either controller faults twice in a row.
