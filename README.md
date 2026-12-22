# standup-rl

**A 101 g two-servo robot that rights itself with a reinforcement-learning policy trained in MuJoCo and run entirely on an ESP32-C3.**

[![Software: MIT](https://img.shields.io/badge/software-MIT-lightgrey)](LICENSE)
[![Hardware: CERN-OHL-P-2.0](https://img.shields.io/badge/hardware-CERN--OHL--P--2.0-lightgrey)](LICENSE-HARDWARE)
[![Data and media: CC BY 4.0](https://img.shields.io/badge/data%20%26%20media-CC%20BY%204.0-lightgrey)](LICENSE-DATA)

## Physical demonstration (video)

<p align="center"><a href="https://youtube.com/shorts/btpTydog7Jg"><img src="docs/media/hardware_demo_thumb.jpg" alt="Phone video of the physical robot: lying down after a push, then standing. Opens on YouTube." width="100%"></a></p>
<p align="center"><sub><i>Physical robot, phone video, 28 s: tipped over by hand, it stands up on its own. The measured results below come from the on-board logs, not from this video.</i></sub></p>

The policy is a 24-64-64-2 MLP, quantized to 8 bits, that runs at 50 Hz on the microcontroller. In the
physical session C2 one inference took 2.0 ms and a whole control tick 3.5 ms, 17.5% of the 20 ms period, with no late
tick ([how it is computed](docs/robot/PERFORMANCE.md#physical-session-c2)). It reads only the IMU; the hobby servos have no position feedback, and no host computer, network or
cloud service is in the control loop. This repository holds everything needed to build the robot, run the
simulation, deploy the pretrained policy, retrain it and repeat the physical experiments.

All physical results are from 2026-12-10 with one policy, ft4_s0_q8 (sha256 1b0f70aa...), on two firmware builds: the
fixed-pose and earlier trials ran 0.1.0+2e37921; session C2 and the campaign ran 0.1.0+d3eb2bd, the build archived in
`releases/v1.0-continuous-recovery/`. Between them only the supervisor and the on-board log changed, not the policy or
its inputs ([details](docs/EXPERIMENTS.md#firmware-used)). The fixed-pose series was not repeated on d3eb2bd.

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
([docs/figures/FIGURES.md](docs/figures/FIGURES.md)); definitions are in [EXPERIMENTS](docs/EXPERIMENTS.md).

**Continuous session C2** (`records/trials/20261210_140128`). The robot was armed once; each time the operator
tipped it over, the supervisor detected the fall, the policy righted the robot, the supervisor latched STANDING
and returned both joints to neutral.

<img src="docs/figures/fig4_continuous_session.png" alt="Continuous session C2" width="100%">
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
[FIGURES.md](docs/figures/FIGURES.md) under fig2):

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

**Validation campaign** on firmware d3eb2bd ([docs/CAMPAIGN_RESULTS.md](docs/CAMPAIGN_RESULTS.md), raw
data in `records/campaign/`): random-direction falls 49/50 stood (39 on the first attempt, 10 on the second; 23 of
the 50 landed inverted, peak tilt 172 deg; time to upright median 0.80 s, standing latch median 2.3 s, max 10.0 s);
hand-placed "inverted" starts 10/10 stood, but only 2 landed inverted; non-neutral initial joints 6/6 valid
starts stood, 2/6 sustained the 5 s hold, 2 starts excluded and 2 poses not run; the 15-minute endurance test was
not run.

<img src="docs/figures/fig8_campaign.png" alt="Validation campaign" width="100%">
<p align="center"><sub><i>Validation campaign outcomes per block.</i></sub></p>

**Power resets.** During the campaign the robot reset four times (power-on and brownout resets, one with the servos
unpowered). The suspected cause is an intermittent USB-C power connection at the robot; this is not confirmed
(there is no supply-voltage sensing), and no hardware change was made.

**Limitations.** One robot, one operator, one surface; no third-party rebuild. Tethered USB-C power: cable stiffness
changes the outcome, and battery operation was not tested. No joint position feedback: joint angles are commands.
Falls were produced by hand, so their direction and speed are not controlled, and sample sizes are small. The
firmware's roll/pitch estimate lags about 1 s, so all metrics use the gravity vector (fig7). The simulation's
servo constants are assumed, not identified, and the simulator is not a validated model of this robot
([known gaps](#simulation-and-known-gaps-to-the-robot)).

## Digital twin (replays of the logs)

A read-only web twin replays recorded telemetry or follows the live robot. The chassis pose comes from the
**measured** gravity vector and gyro, the joints from the **commanded** angles (there is no joint feedback), next to
an independent MuJoCo simulation driven by the same commands.

<p align="center">
<img src="docs/media/twin/C2_fall.png" alt="Twin replay, mid-fall" width="49%">
<img src="docs/media/twin/C2_recovery.png" alt="Twin replay, mid-recovery" width="49%">
</p>
<img src="docs/media/twin/C2_standing.png" alt="Twin replay, standing" width="100%">
<p align="center"><sub><i>Twin replay of session C2, fall 7 of 15: mid-fall (top left), mid-recovery (top right) and standing. Each view shows the twin and simulation panes, telemetry tiles, tilt and angular-rate plots, commanded joint angles, the supervisor lane and the replay controls.</i></sub></p>

In single fixed-pose trials such as J1 the joints stay at their commanded limits after standing, so the arm appears
sideways while the chassis is upright ([J1 screenshot](docs/media/twin/J1_standing.png)). Twin replay videos:
[C2 at 10x](docs/media/twin_replay_C2_session_x10.mp4), [J1 in real time](docs/media/twin_replay_J1_recovery_realtime.mp4).
Details: [docs/TWIN.md](docs/TWIN.md).

## Simulation

Everything in this section is simulated or rendered, except the panes and curves marked as recorded.

<p align="center"><a href="docs/media/teaser_720p_silent.mp4"><img src="docs/media/teaser_preview.gif" alt="Teaser, opening seconds" width="100%"></a></p>
<p align="center"><sub><i>Opening seconds of the 60 s teaser (rendered CAD and simulation animation, not experimental footage). Click for the full silent video.</i></sub></p>

**Held-out sets.** With the full +-90 deg joint travel, the policy recovers in 99 to 100% of 200 episodes on each of ten
held-out sets; the rate is lower with the robot's calibrated joint limits ([comparison](docs/BASELINE_COMPARISON.md)).

### Simulation and known gaps to the robot

The policy was trained with PPO on MuJoCo Warp (GPU) with domain randomization of servo strength, speed and
latency, friction, masses, sensor noise, joint travel, backlash and cable force, and is evaluated on a CPU reference
model with 40 convex hulls.

<p align="center">
<img src="docs/media/sim/start_nominal.png" alt="Nominal start" width="32%">
<img src="docs/media/sim/start_on_side.png" alt="On-side start" width="32%">
<img src="docs/media/sim/start_upside_down.png" alt="Upside-down start" width="32%">
</p>
<p align="center"><sub><i>Start states of three held-out evaluation sets (nominal, on its side, upside down; seed 10000), offscreen MuJoCo renders of the CPU reference model.</i></sub></p>

<img src="docs/media/sim/recovery_strip.png" alt="Pretrained policy recovering in simulation" width="100%">
<p align="center"><sub><i>The deployed policy recovering from an upside-down start in simulation (deterministic, CPU; first stable upright at 1.7 s).</i></sub></p>

<img src="docs/media/sim/training_milestones.png" alt="Training milestones" width="100%">
<p align="center"><sub><i>Environment steps at which training success first reached 50, 80, 90 and 95% in the first training campaign (recorded summaries; full learning curves are not available).</i></sub></p>

<p align="center"><a href="docs/media/twin_vs_sim_J1.mp4"><img src="docs/media/twin_vs_sim_J1.gif" alt="Twin replay of trial J1 next to a simulation from the same start attitude" width="100%"></a></p>
<p align="center"><sub><i>Trial J1, real time. Left: twin replay of the recorded telemetry (not camera footage). Right: closed-loop MuJoCo simulation of the same policy from the same measured start attitude (on its side) and joint limits, with the joints assumed at neutral. The robot is upright at 0.4 s in one throw; the simulation falls back several times and is upright at 3.8 s. This is not the same start state: the servos were armed less than 0.1 s before the policy started, so the real joint angles are unknown, and the simulated outcome depends strongly on them.</i></sub></p>

**The simulator does not reproduce the robot in at least three known ways:** the start joint angles of the side-on
trials are unknown; the simulated robot rests 20 to 24 deg away from the attitudes recorded in the other two start poses;
and the robot starts to move later than the simulation does at its nominal 20 ms latency (the recordings fit a
delay above 35 ms, upper end untested). Simulated and recorded recovery times also differ ([fig6](docs/figures/fig6_sim_vs_real.png)). Simulated results
in this repository are therefore not predictions for the robot. Planned experiments to close the gaps:
[servo identification](docs/SERVO_SYSID.md), [independent validation](docs/MODEL_VALIDATION.md). Training details:
[docs/TRAINING.md](docs/TRAINING.md).

### Was reinforcement learning needed? (simulation only)

A scripted controller with the same sensors, rate and joint limits was tuned on about 1.1 million simulated episodes and compared
with the exact deployed policy on held-out seeds. In this unvalidated simulator, over its registered mix of randomized starts, the deployed policy recovers more
often than this one tuned script (92.3% against 84.5%, paired difference 7.8 points [5.3, 10.2]), entirely because of
-Y-up starts. From the other simulated resting
faces the script is level or better, but not from the recorded lower-horn-up attitude, nor with calibration errors, and a
different start mix or actuator delay can change the ranking. The protocol was registered in local git before scoring (private
history, no outside timestamp). The script has not run on the robot, and these numbers do not predict what would happen
there. Details, model gaps and the robot experiment needed: [BASELINE_COMPARISON](docs/BASELINE_COMPARISON.md).

### Randomization ablation (simulation only)

Policies trained with no, half and full domain randomization (three seeds each) recover in 88.1, 91.4 and 97.7% of episodes
when many parameters vary together. Full randomization also has costs: 91.3% against 100% without randomization at
friction 0.3, and 87.5% against 100% at 10 ms latency (a cell added after the registered list). This says nothing about
transfer to the robot ([details](docs/BASELINE_COMPARISON.md#does-domain-randomization-matter)).

## CAD renders

<p align="center">
<img src="docs/media/cad/teaser_render_standing.png" alt="CAD render, assembled" width="32%">
<img src="docs/media/cad/teaser_render_assembly.png" alt="CAD render, electronics in the chassis" width="32%">
<img src="docs/media/cad/teaser_render_exploded.png" alt="CAD render, exploded view" width="32%">
</p>
<p align="center"><sub><i>Rendered stills from the teaser: assembled robot, electronics in the chassis, exploded view.</i></sub></p>

## Hardware

<p align="center">
<img src="docs/media/hero.png" alt="standup-rl robot" width="49%">
<img src="assets/photos/02-electronics-board-assembly.webp" alt="Electronics board" width="49%">
</p>
<p align="center"><sub><i>Right: the hand-soldered perfboard with the ESP32-C3 SuperMini (top left), MPU-6050 (lower left) and USB-C power breakout (right edge), unedited photograph. Build photographs: <a href="docs/BUILD.md#assembly">BUILD</a>.</i></sub></p>

- **Parts:** four PLA parts (one print-ready STL in [hardware/](hardware/README.md)), two MG90S-class servos,
  an ESP32-C3 SuperMini, an MPU-6050 breakout, a USB-C power breakout on a perfboard. Bill of materials, assembly
  photographs and unconfirmed specifications: [BUILD](docs/BUILD.md).
- **Wiring:** lower servo GPIO4, upper servo GPIO3, MPU-6050 on I2C (SDA GPIO6, SCL GPIO7, 0x68, 3.3 V). Servos and
  ESP32-C3 share a 5 V rail fed through the USB-C breakout. Schematic and perfboard drawings:
  [ELECTRONICS](docs/ELECTRONICS.md).
- **Power:** tethered to a 5 V 3 A USB-C supply. A flexible cable is required: a stiff one held the robot about
  25 deg short of upright.
- **Control:** 50 Hz loop on the ESP32-C3: IMU, observation history (3 frames x 8), MLP, clamped and rate-limited
  joint targets, PWM. A supervisor detects falls and standing, returns the joints to neutral while standing and
  latches faults.
- **Assembly mirror:** the built robot is the mirror image (in y) of the CAD, handled by an improper IMU axis map in
  firmware ([FIRMWARE](docs/FIRMWARE.md#assembly-mirror)).

## Reproducing

**Software (verified from a clean checkout; see [REPRODUCIBILITY_CHECK](docs/REPRODUCIBILITY_CHECK.md)).** On macOS
arm64 with Python 3.12 and uv:

```sh
uv venv --python 3.12 .venv-sim && uv pip install --python .venv-sim/bin/python -r env/requirements-sim.txt
uv venv --python 3.12 robot/.venv && uv pip install --python robot/.venv/bin/python -r robot/requirements.lock \
    && uv pip install --python robot/.venv/bin/python --no-deps -e robot
make check-full   # checksums, firmware host tests and build, host-tool tests, policy export check,
                  # pretrained-policy evaluation on the CPU, figure regeneration from the raw records
```

Pretrained policy in simulation, firmware build and deployment, and retraining on a GPU:
[QUICKSTART](docs/QUICKSTART.md), [FIRMWARE](docs/FIRMWARE.md), [TRAINING](docs/TRAINING.md). Retraining is
stochastic; the exact artifacts are verified by checksum and by re-export.

**Hardware (not independently verified).** No third party has rebuilt the robot. Follow [BUILD](docs/BUILD.md),
[ELECTRONICS](docs/ELECTRONICS.md) and [FIRMWARE](docs/FIRMWARE.md), then the trial protocol in
[EXPERIMENTS](docs/EXPERIMENTS.md). Some part specifications are unconfirmed; they are listed in BUILD.

## Repository layout

| Path | Contents |
|---|---|
| [`hardware/`](hardware/README.md) | One print-ready STL with all four parts, and print settings |
| [`model/`](model/README.md) | CAD-derived MuJoCo model, collision hulls, generated training and evaluation models |
| [`src/`](src/) | Simulation and RL: environment, CPU and GPU backends, PPO, evaluation, export |
| [`export/ft4_s0/`](export/ft4_s0/), [`baseline/frozen_20261205/`](baseline/frozen_20261205/) | Deployed policy (actor, SPOL files, C export, test vectors); frozen first-generation policy |
| [`firmware/`](firmware/) | ESP32-C3 firmware (PlatformIO): IMU, inference, safety supervisor, Wi-Fi dashboard, OTA |
| [`robot/`](robot/) | Host tools: `standup` CLI, deployment, calibration, trial and campaign runners, reports, tests |
| [`twin/`](twin/README.md) | Read-only digital twin: live view, trial replay, video export |
| [`records/`](records/) | Raw experimental data, campaign records, simulation sweep logs |
| [`tests/`](tests/), [`results/`](results/) | Tests of the simulator code and tools; result files of the controller comparison and ablation |
| [`analysis/`](analysis/make_figures.py) | Regenerates every figure in `docs/figures/` from the raw records |
| [`assets/`](assets/) | Photographs, perfboard drawings, schematic, slicer screenshots |
| [`releases/v1.0-continuous-recovery/`](releases/v1.0-continuous-recovery/) | Policy, live configuration and manifest of the validated system; public firmware rebuild |
| [`replay/`](replay/) | Recorded simulation episodes and on-chip replay reports (inference equivalence) |
| [`env/`](env/), [`tools/`](tools/) | Pinned environments; checks, artifact verification, print and media scripts |

## Documentation

[QUICKSTART](docs/QUICKSTART.md) · [BUILD](docs/BUILD.md) · [ELECTRONICS](docs/ELECTRONICS.md) ·
[FIRMWARE](docs/FIRMWARE.md) · [TRAINING](docs/TRAINING.md) · [EXPERIMENTS](docs/EXPERIMENTS.md) ·
[CAMPAIGN_RESULTS](docs/CAMPAIGN_RESULTS.md) · [BASELINE_COMPARISON](docs/BASELINE_COMPARISON.md) · [TWIN](docs/TWIN.md) · [TROUBLESHOOTING](docs/TROUBLESHOOTING.md) ·
[REPRODUCIBILITY_CHECK](docs/REPRODUCIBILITY_CHECK.md) · [RELEASE_MANIFEST](docs/RELEASE_MANIFEST.md) ·
[media sources](docs/media/MEDIA.md)

Development reports: [REPORT](docs/REPORT.md), [MECH_STUDY](docs/MECH_STUDY.md), [EMBEDDED](docs/EMBEDDED.md),
[HARDWARE_QUALIFICATION](docs/HARDWARE_QUALIFICATION.md), [CALIBRATION_CHECKLIST](docs/CALIBRATION_CHECKLIST.md),
[ASSUMPTIONS](docs/ASSUMPTIONS.md), [docs/robot/](docs/robot/README.md). They were written before the robot was
assembled; statements in them about pending hardware work are historical.

## Safety

The robot boots disarmed; arming needs an authenticated two-step command, completed calibration, a physical IMU and
an operator-validated policy. DISARM, comm-loss and fault responses are software stops; the only independent stop
is removing power (unplug the USB-C cable). Keep fingers clear of the arm while armed: the servos move at up to
20 rad/s.

## Acknowledgements

The idea and the two-joint layout come from [standup](https://github.com/pathofseb/standup) by Sebastian
([@pathofseb](https://github.com/pathofseb)). The printed parts, model, training, firmware and tools here were made
independently for this project; no files from that repository are included. Built on MuJoCo and MuJoCo Warp,
PyTorch, CoACD, trimesh, PlatformIO with the pioarduino platform, Arduino-ESP32 and ESP-IDF, ArduinoJson,
arduinoWebSockets and three.js ([THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)).

## Citation

```
Yusuf Guenena. standup-rl: a self-righting robot with an on-board
reinforcement-learning policy on an ESP32-C3. Version 1.0.0, 2026.
```

Machine-readable metadata: [CITATION.cff](CITATION.cff).

## License

Software is licensed under MIT ([LICENSE](LICENSE)), hardware designs under CERN-OHL-P-2.0
([LICENSE-HARDWARE](LICENSE-HARDWARE)), and original data and media under CC BY 4.0 ([LICENSE-DATA](LICENSE-DATA)).
The directory map and the exclusions are in [LICENSING.md](LICENSING.md). Copyright 2026 Yusuf Guenena.
