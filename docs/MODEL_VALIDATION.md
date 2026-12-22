# Independent validation of the simulator (January, proposed)

Not run. This is separate from the [servo identification](SERVO_SYSID.md): that experiment fits parameters, this one tests
whether the fitted simulator **predicts robot trials that were not used for fitting**. At present the simulator is not a
validated model of this robot.

## Open model gaps

| Gap | Evidence | What would resolve it |
|---|---|---|
| Start joint angles of J1-J5 unknown | servos armed 0.04 to 0.10 s before the policy started, limp before that | new side-on trials with measured joint angles (part B) |
| Resting attitude 20 deg (L) and 24 deg (D) off | recorded accelerometer against the settled simulation; no joint offset within +-24 deg gets closer than 12 and 18 deg | part A |
| Actuator delay | first motion on the third control step in 10/10 L and D trials; reproduced in simulation only above 35 ms, upper end untested because latency is clamped at 40 ms; nominal is 20 ms | servo bench, then the first-motion check in part B |

## Part A: resting attitude

The robot rests on each of its four faces with both joints at neutral. Three configurations, 6 placements each, order
randomized: servos holding with the cable attached; printed clips holding the joints, power off, cable attached; clips,
power off, cable removed.
Record 2 s of accelerometer data (or, with power off, a digital level on the lid, +-0.2 deg) and side photographs with
fiducial tags on chassis, middle link and arm.

Also measure: mass of each assembled body (+-0.1 g); centre of mass of the whole robot on a knife edge along three axes
(+-0.5 mm); contact points, by laying the robot on carbon paper, against the simulated contact points.

| Observation | Cause indicated |
|---|---|
| attitude changes by more than 5 deg when the cable is removed | cable load; model it or suspend the cable |
| clips and servo hold differ by more than 5 deg | joint angle error or servo droop |
| same attitude in all configurations, contact points differ from simulation | collision geometry (horns, screws, connector missing from the hulls) |
| same attitude, same contact points, centre of mass off by more than 1 mm | mass distribution |

Half of the placements of each face (chosen at random before measuring) may be used to correct the model. The corrected
model must then predict the attitude of the other half, and of six joint poses never used for correction, within 3 deg.

## Part B: predicting unseen trials

**Conditions.** Deployed firmware and policy, unchanged. Starts J, L and D, 20 trials each, in random order over two
days. The servos hold neutral for at least 1.0 s before the policy starts and every gyro axis reads below 0.05 rad/s for
the last 0.2 s; other starts are repeated and counted. **Joint angles at policy start are measured** to +-1 deg from tagged
photographs or video frames (an offset of about 1 deg already changes the simulated first throw by 15 points).

**Before the first trial, commit:** the fitted parameters and their uncertainty (from the servo bench and part A only), the
simulator commit, and the prediction script. No earlier J, L, D, C2 or campaign trial may be used for fitting and
later counted as a prediction.

**Prediction.** For every trial, 500 simulations from its measured start state with parameters drawn from the fitted
uncertainty give a 90% predictive interval for: first motion (control step), peak roll rate, time to first upright and
time to standing latch, and a probability of standing within 6 s. They are computed and hashed before the trial outcome is
looked at; the start state is the only input taken from the trial.

**Acceptance limits, fixed here:**

1. For each of the four quantities the interval covers the observation in at least 50 of the 60 trials (a correct 90%
   interval falls below that with less than 5% probability).
2. The intervals are informative: median width at most 0.5 s for time to upright and 3 rad/s for peak roll rate.
3. For each start, the predicted mean probability of standing within 6 s lies inside the 95% interval of the observed
   rate. With 20 trials that interval is wide, so this only catches large errors.
4. First motion is predicted within one control step in at least 90% of trials.

**The simulator must be changed before any further simulated comparison is trusted** if part A misses its 3 deg limit,
or if limit 1 or 4 fails for any quantity. If only limit 2 fails, the model is not refuted but is too uncertain to
rank controllers. If a change is made after seeing part B, those trials become fitting data and new trials are needed.

Passing supports the simulator for these starts, this surface and this robot. It does not validate controllers that move
the joints differently; the scripted controller therefore needs its own robot trials
([BASELINE_COMPARISON](BASELINE_COMPARISON.md)).
