# Servo identification experiment (January, proposed)

Exploratory work, separate from the pre-registered comparison in [BASELINE_PROTOCOL](BASELINE_PROTOCOL.md). **No bench
test has been run.** The fitter has only seen synthetic data, and the bench sketch has never been compiled for a board,
flashed or run. The robot's firmware stays as it is.

## Why

All servo constants in the simulator are assumed, and the randomization ranges around them are guesses. From the
side-on start they decide the result: randomizing gain, deadband, inertia and gear losses alone cuts the share of
simulated episodes that are upright within 0.6 s from 83% to 6% (`results/exploratory/side_on_diagnostic.json`).

## Accuracy needed

The shift from nominal that changes "upright within 0.6 s" by 15 points in simulation, one parameter at a time
(`results/exploratory/servo_sensitivity.json`, 300 episodes per value, settled side-on start). The curves are not
monotonic, so this is a local figure. Fitter columns: see "Validation".

| Parameter | Shift that matters | Fitter: 95% half-width per session (synthetic) |
|---|---|---|
| Speed (`no_load_speed_deg`, includes `extra_damp`) | -20 / +42 deg/s | 6.8 deg/s |
| Latency | -5.7 / +7.3 ms | 1 ms |
| Pulse map gain | -1.6% | 0.29% |
| Pulse map offset | +0.9 deg | 0.11 deg |
| Gear friction | +0.009 N m | 0.0018 N m |
| Reflected inertia (`armature`) | -1.2e-5 / +1.1e-5 kg m^2 | 1e-05 kg m^2 (**no margin**) |
| Gain (`kp_duty`) | -1.6 /rad | 0.79 /rad |
| Peak torque | -0.036 / +0.030 N m | 0.0021 N m |
| Backlash | +0.36 deg | not fitted; rocking test |
| Deadband | +0.8 deg | 0.11 deg |

## What existing recordings already say (recorded hardware, one robot)

`src/sysid/recorded_constraints.py`, `results/exploratory/recorded_servo_constraints.json`:

- **Pulse map:** slope 11.6 us/deg (lower) and 11.0 us/deg (upper), +-0.2 from an assumed 2 deg rms video reading error.
  A straight line misses by up to 4.8 and 6.7 deg. The map looks flatter near the centre (12.8 and 13.2 us/deg against
  10.2 and 10.8 outside), but there is a single point in the centre, so this needs denser data.
- **Response delay:** in all 10 L and D trials, which started at rest, the first gyro motion appears on the third control
  step after the first command. The simulator shows it on the second step for 20 to 35 ms latency and on the third at
  40 ms, where it clamps latency (`src/standup/env.py`). So the logs fit a delay above 35 ms, upper end untested. The robot's delay includes the PWM frame and the IMU filter. The
  nominal 20 ms therefore looks too low; this is evidence against "all ranges are too wide".
- **Rest attitude:** the simulated robot rests 20 deg (L) and 24 deg (D) away from the recorded attitude, and no joint
  offset within +-24 deg brings it closer than 12 and 18 deg (`results/exploratory/start_states.json`). That is not a servo
  parameter; it points at contact geometry, the cable or the horns.
- **J trials** cannot be used for this: the servos were limp until 0.04 to 0.10 s before the start, so the joint angles are
  unknown, and the simulated outcome runs from 0 to 100% over the possible angles.

Nothing recorded constrains gain, deadband, inertia, gear losses, torque or backlash.

## What the frozen firmware can do

CALIB mode moves the pulse at no more than 2000 us/s, about 3 rad/s, and telemetry has no joint angle. With an external
angle sensor it is enough for the static map, but not for steps. Everything else needs the separate bench.

## Bench

| Item | Requirement | Approx. cost |
|---|---|---|
| Spare ESP32-C3 board | runs `tools/servo_bench/servo_bench.ino`; never the robot's board | $4 |
| AS5600 magnetic angle sensor and diametric magnet | 12 bit (0.088 deg), read at 1 kHz; check linearity against a printed protractor at 10 deg steps and correct it if the error exceeds 0.5 deg | $5 |
| Rigid clamp and 0.10 m lever on the horn | lever horizontal at neutral; servo and sensor on the same plate; no visible flex at full load | printed |
| Masses 25 g and 50 g | +-0.5 g; lever weighed and its inertia measured from its swing period | $10 |
| Adjustable 5 V supply, 3 A | voltage logged at the servo connector, +-20 mV | lab |
| Current sensor, thermocouple or IR thermometer | +-20 mA; +-2 C on the servo case | $10 |

## Tests

`src/sysid/make_sequence.py` writes one session: 9 blocks (4.8, 5.0, 5.5 V x 0, 25, 50 g) in random order, 16 segments per
block in random order, 1 s rest between segments. 5.0 V is the robot's supply.

| Test | Identifies | Cannot separate |
|---|---|---|
| Large steps, no load | latency (the fitter searches 0 to 100 ms but was validated from 12 to 60 ms only; the simulator stops at 40 ms), no-load speed | torque, inertia and friction: only their ratios appear |
| Large steps with known loads | peak torque, then inertia and friction | inherent viscous loss and the simulator's `extra_damp`: only the total slope, reported as effective no-load speed |
| Droop under known loads, small staircases | gain times torque; with torque known, gain | |
| Small staircase with reversal | deadband plus friction hysteresis; friction comes from the loaded steps | |
| Rocking by hand, servo powered, +-0.02 N m on the lever, 10 times | static gear play | play and deadband if the servo is allowed to react: subtract the droop predicted by the fitted gain. The simulator models play as a delay after torque reversal, so this value is an estimate of its `backlash_deg`, not the same quantity |
| Staircase 1000 to 2000 us in 50 us steps, up and down, 3 times | map slope, centre and nonlinearity | |

- **Units:** 5 new servos of the robot's type from one order. The robot's own two servos only if the owner agrees to remove
  them. Five units give a poor estimate of the spread: the upper 95% limit of a standard deviation from n = 5 is 2.9
  times the estimate.
- **Repeats:** 3 sessions per unit on different days, with the lever removed and refitted. Unit order randomized per day.
- **Temperature:** sessions start at room temperature. One extra 5.0 V session per unit starts with the case at 45 C after
  repeated moves. Ambient and case temperature are logged per block.
- **Blinding:** the fitter is run with the committed settings on every accepted log; no segment is removed by hand.

**Accept a block if** no sample is more than 0.2 ms late, supply voltage stays within 0.1 V of its setting outside the
first 100 ms after a step, and the fit residual is below 0.4 deg rms. A higher residual means the servo does not follow
this model; report that, not the parameters. **Stop a unit if** the case reaches 55 C, current stays above 900 mA for
150 ms, or the no-load speed falls by more than 10% from its first session.

**Safety:** pulses stay within 1000 to 2000 us and loads below 0.06 N m, about a third of the assumed peak torque. No
stall tests: peak torque is extrapolated from speed against load. Supply never above 5.5 V. Eye protection, a guard over
the lever, masses fixed with a screw, supply switch within reach.

## Log format

One CSV per block, 1 kHz: `segment,t_us,cmd_us,angle_raw,supply_mv,current_ma` (lines starting with `#` are notes; remove
them first), and a JSON file with the same name: `unit`, `session`, `supply_v`, `ambient_c`, `case_c`, `encoder_zero_raw` (reading
with the lever horizontal), `encoder_sign`, `lever_m`, `lever_inertia_kgm2`, `lever_mgl_nm`, `segment_mass_kg`. Then
`python src/sysid/fit_servo.py LOG.csv --out fit.json`. To identify torque, one fit must contain all loads at one voltage.

## Validation of the fitter (synthetic data only)

Synthetic units with random known parameters, 0.2 deg repeatability error per segment, encoder quantization and noise; true latencies from 12 to 60 ms. Share of
units whose reported 95% interval contains the true value (`results/exploratory/fitter_validation.json`, 60 units per case, 30 for gear play):

| Parameter | First version, protocol data | Final: protocol data | 10-bit noisy sensor | gear play not modelled | No added load, negligible lever |
|---|---|---|---|---|---|
| us_per_rad | 93% | 97% | 98% | 100% | 98% |
| neutral_us | 93% | 98% | 97% | 100% | 97% |
| kp_duty | 95% | 98% | 97% | 93% | 90% (83% refused) |
| deadband_deg | 93% | 100% | 95% | 60% | 100% (98% refused) |
| peak_torque | 86% | 97% | 95% | 100% | refused |
| no_load_speed_deg | 93% | 100% | 100% | 83% | 89% (85% refused) |
| armature | 79% | 98% (13% refused) | 98% (12% refused) | 44% (10% refused) | refused |
| frictionloss | 84% | 98% | 95% | 83% | refused |
| latency_ms | 70% | 98% | 100% | 83% | 85% |

- **Coverage with the protocol's data is about 95%, lowest for inertia and friction.** The table shows one run of 60 units. An
  independent run on 60 fresh units per case gave 91 to 100% (inertia 91%, friction 92%); pooled, those two are at about 94 to 95%.
- **Latency was validated from 12 to 60 ms only.** A fitted value above 60 ms needs a new validation first.
- **The first version's intervals were too narrow** (`fitter_validation_first.json`, 100 units). They are now widened by a factor of 1.3 and by the spread between equally good fits, with floors of 1 ms for latency
  and 1e-5 kg m^2 for inertia, and an interval that reaches a limit of the plausible range is refused. Checked again on new units.
- **Without loads** torque, inertia and friction cannot be separated and are refused in all units. Gain, speed and deadband are refused in most; where a poorly
  determined parameter is still reported it is less reliable: do not use fits without loads.
- **Unmodelled gear play** biases deadband, inertia and latency without raising the residual (0.21 deg against 0.20), so the fitter
  cannot notice it. The rocking test is therefore mandatory.
- **A pulse map with a flat centre**, as the recordings suggest, makes the slope wrong by about 90 us/rad. The residual rises to 1.1 deg, so the
  0.4 deg limit rejects it: measure the map first and fit a piecewise map if it is confirmed.

## Using the result

1. Per voltage, take each unit's fitted values. New nominal: mean over units at 5.0 V. New range: mean +-(2 x between-unit
   standard deviation, widened by its uncertainty), extended to cover the warm session and 4.8 to 5.5 V.
2. Put them into `NOMINAL` and a new range set in `src/standup/config.py`. `latency_ms` gets the fitted latency plus the
   0 to 20 ms PWM frame delay of the robot. If that exceeds 40 ms, the simulator's command buffer and clamp must be extended first;
   otherwise the value would be cut silently. `extra_damp` becomes zero with the effective no-load speed as measured.
3. Repeat `diagnose_side_on.py` and the comparison under the new ranges, with a new protocol committed first.

**The current ranges are too wide** for a parameter if the measured range, including its uncertainty, lies strictly
inside the current one and covers less than half of it. **They are misplaced** if the measured mean lies outside. The
claim that randomization causes the gap to the robot is supported only if, with measured ranges, the simulated
L and D trials (whose starts are known) match the recorded time to upright, and not merely because success went up.
The rest-attitude mismatch above has to be resolved first, because it affects the same trials.
