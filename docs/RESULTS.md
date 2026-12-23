# Results on the robot

Moved word for word from the front page on 2026-12-23. More detail: [CAMPAIGN_RESULTS](CAMPAIGN_RESULTS.md), [EXPERIMENTS](EXPERIMENTS.md).

The policy is a 24-64-64-2 MLP, quantized to 8 bits, that runs at 50 Hz on the microcontroller. In the
physical session C2 one inference took 2.0 ms and a whole control tick 3.5 ms, 17.5% of the 20 ms period, with no late
tick ([how it is computed](robot/PERFORMANCE.md#physical-session-c2)). It reads only the IMU; the hobby servos have no position feedback, and no host computer, network or
cloud service is in the control loop. This repository holds everything needed to build the robot, run the
simulation, deploy the pretrained policy, retrain it and repeat the physical experiments.

All physical results are from 2026-12-10 with one policy, ft4_s0_q8 (sha256 1b0f70aa...), on two firmware builds: the
fixed-pose and earlier trials ran 0.1.0+2e37921; session C2 and the campaign ran 0.1.0+d3eb2bd, the build archived in
`releases/v1.0-continuous-recovery/`. Between them only the supervisor and the on-board log changed, not the policy or
its inputs ([details](EXPERIMENTS.md#firmware-used)). The fixed-pose series was not repeated on d3eb2bd.

## Measured hardware results (logs)

| Experiment (physical robot, 2026-12-10) | Result |
|---|---|
| Continuous session C2: armed once, 15 falls by hand in 300 s | 15/15 recovered on the first attempt; median time to upright 0.50 s, to standing latch 1.66 s |
| Fixed start poses (side-on, lower horn up, lower horn down) | 5/5 each; lower horn up excludes two discarded trials, one of them a failure |
| Earlier trials with a stiff cable, or with the start pose not gated | 5/10 stood ([table](#earlier-and-failed-trials)) |
| Campaign: random-direction falls by hand | 49/50 stood; 1 interrupted by a power reset |
| Campaign: hand-placed "inverted" starts | 10/10 stood (only 2 actually landed inverted) |
| Campaign: non-neutral initial joints | 6/6 valid starts stood, 2/6 sustained a 5 s hold |

"Stood" means the firmware standing latch was reached (tilt below 15 deg and still for 1 s; d3eb2bd takes the tilt from
the gravity vector, 2e37921 from the slower roll/pitch filter); "sustained" means standing was then held for 5 s. These are results from one robot, one operator and one
surface; they show repeated recovery, not a general reliability figure.

### Details

All numbers are recomputed from the raw records by `analysis/make_figures.py`
([docs/figures/FIGURES.md](figures/FIGURES.md)); definitions are in [EXPERIMENTS](EXPERIMENTS.md).

**Continuous session C2** (`records/trials/20261210_140128`). The robot was armed once; each time the operator
tipped it over, the supervisor detected the fall, the policy righted the robot, the supervisor latched STANDING
and returned both joints to neutral.

<img src="figures/fig4_continuous_session.png" alt="Continuous session C2" width="100%">
<p align="center"><sub><i>Session C2: tilt over 300 s, the tip-over phase with fall and latch markers, joint commands, and per-fall recovery times.</i></sub></p>

| Metric (C2, n = 15 falls) | Value |
|---|---|
| Falls recovered | 15/15, all on the first attempt, 0 faults |
| Time to upright (tilt < 15 deg) | median 0.50 s, range 0.30 to 2.50 s |
| Time to standing latch | median 1.66 s, range 1.42 to 3.76 s |
| Tilt at policy hand-off | 29.6 to 120.2 deg; peak tilt up to 134 deg |
| Final stand | held 229.9 s to the end of the session |

**Fixed-pose trials** (robot placed in a start pose, one recovery per trial): side-on J1 to J5 5/5 (time to upright
0.38 to 0.40 s); lower horn up 5/5 valid (post-arm orientation gated; L2 and L3 discarded with recorded reasons);
lower horn down D1 to D5 5/5 (0.44 to 0.48 s); lower joint only with a flexible cable F1 to F5 5/5.

<a id="earlier-and-failed-trials"></a>**Earlier and failed trials** (firmware 2e37921, same policy; counts from the trial records, listed in
[FIGURES.md](figures/FIGURES.md) under fig2):

| Trials | Condition | Stood |
|---|---|---|
| T1 to T4 | first attempts, side-on, stiff cable; limits changed between trials | 1/4 |
| S1, S2 | side-on, stiff cable supported by hand | 2/2 |
| U1, U2 | side-on, stiff cable unsupported | 1/2 |
| H1, H2 | lower horn up, start pose not gated after arming | 1/2 |
| L2 | lower horn up; recorded as stood, then discarded because the robot fell off the table | not counted |
| L3 | lower horn up; stalled about 66 deg from upright and timed out; discarded because the operator reported causing it | not counted |

L3 stalled in the same way as H1, and the log cannot confirm the operator's explanation. Counting L3 as a failure, the
gated lower-horn-up result is 5/6.

**Validation campaign** on firmware d3eb2bd ([docs/CAMPAIGN_RESULTS.md](CAMPAIGN_RESULTS.md), raw
data in `records/campaign/`): random-direction falls 49/50 stood (39 on the first attempt, 10 on the second; 23 of
the 50 landed inverted, peak tilt 172 deg; time to upright median 0.80 s, standing latch median 2.3 s, max 10.0 s);
hand-placed "inverted" starts 10/10 stood, but only 2 landed inverted; non-neutral initial joints 6/6 valid
starts stood, 2/6 sustained the 5 s hold, 2 starts excluded and 2 poses not run; the 15-minute endurance test was
not run.

<img src="figures/fig8_campaign.png" alt="Validation campaign" width="100%">
<p align="center"><sub><i>Validation campaign outcomes per block.</i></sub></p>

**Power resets.** During the campaign the robot reset four times (power-on and brownout resets, one with the servos
unpowered). The suspected cause is an intermittent USB-C power connection at the robot; this is not confirmed
(there is no supply-voltage sensing), and no hardware change was made.

**Limitations.** One robot, one operator, one surface; no third-party rebuild. Tethered USB-C power: cable stiffness
changes the outcome, and battery operation was not tested. No joint position feedback: joint angles are commands.
Falls were produced by hand, so their direction and speed are not controlled, and sample sizes are small. The
firmware's roll/pitch estimate lags about 1 s, so all metrics use the gravity vector (fig7). The simulation's
servo constants are assumed, not identified, and the simulator is not a validated model of this robot
([known gaps](SIMULATION.md#simulation-and-known-gaps-to-the-robot)).
