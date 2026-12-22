# Proposal: choose between script and policy from the IMU

**Status: idea only. Not implemented, tuned or evaluated.** It was chosen **after** seeing the per-face results of
[BASELINE_COMPARISON](BASELINE_COMPARISON.md), where the script did better from two simulated resting faces and the policy from the -Y face. Those
results therefore cannot count as evidence for it.

**Rule.** Measured input only: calibrated accelerometer `a` (g) and gyro. At rest (every gyro axis below 0.5 rad/s for 0.06 s and
| |a| - 1 | < 0.1) compute `s = -a_y / |a|`, which is 1 when body -Y points up.

- `s > 0.75`: policy. `s < 0.60`: script.
- **Between 0.60 and 0.75 (hysteresis band):** keep the controller of the previous attempt; at the first attempt use the policy.
- The choice is **latched for the whole attempt**: until the standing latch, or until the script reports a missed catch or the
  policy has run for 3 s without standing. There is no switching during a throw. After a failed attempt the robot must be at
  rest before the next choice.
- **Not at rest within 1.0 s, or accelerometer norm out of range: policy**, because the script needs a known resting face.
- At a switch the joint command continues from its last value through the existing 20 rad/s limit, and the policy's
  observation history holds real frames.

The settled simulated faces have `s` near 0.99 (-Y) and 0.0 (+-X), so the band is rarely visited at rest; the recorded L and D
attitudes give 0.03 and -0.03. Thresholds are set by this geometry, not tuned. Report how often the band is entered.

**Evaluation.** Frozen policy and script, against **each** controller alone, paired worlds, seeds 600000 to 699999 only. Seeds
400000 to 499999 have been seen and must not be used. n = 3000 per condition. If one method recovers where the other fails in
about 4% of episodes, as when the script replaced the policy on +-X, this detects a 1-point difference with about 78% power
and a 1.2-point difference with about 90%. Conditions, all required: `varied`; `varied` with calibration error and CoM shift; and `varied`
with latency fixed at the value measured by the servo bench (the simulator must first be extended if that is above 40 ms).

**Criterion** (recovered, hybrid minus the better single controller): worth pursuing if the 95% lower bound is above 0 in `varied`
**and** the lower bound is above -1 point in the other two.

**Not worth it if** any of these holds: the gain in `varied` is below 1 point; it loses more than 1 point with calibration error or at
the measured delay; or the measured delay is one at which the policy alone already recovers nearly always. The logs fit a delay above
35 ms, upper end untested, and at 40 ms and nominal
parameters the policy already recovered 1000 of 1000 simulated episodes, so a hybrid could not improve on it. **Measure the
delay first.** The script's advantage also vanished with calibration errors, and it lost 21 to 28 points from the recorded
lower-horn-up attitude, a -X start that this rule would send to the script. Both argue against the idea.

A positive result would still be simulation only and would need the robot experiment in BASELINE_COMPARISON.
