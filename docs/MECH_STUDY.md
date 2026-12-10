> Historical development report (dated 2026-12-05); written before the physical validation. Current results: [CAMPAIGN_RESULTS.md](CAMPAIGN_RESULTS.md) and the [README](../README.md).

# Mechanical and sim-to-real risk study (2026-12-05)

**Simulation only.** Every number here comes from the CPU full-hull MuJoCo reference model
(`model/rl/standup_c3_r3d_rl.xml`, all self-contacts enabled). None of it is a hardware measurement.

- Code: `src/study_mech.py` (conditions and instrumentation), `src/diag_mech_fail.py` (failure traces),
  `src/check_factors.py` (GPU per-factor screening), `src/mech_table.py` (tables).
- Raw results on the GPU workstation:
  - `eval/mech_v2/`: frozen policy, development seeds 50000+;
  - `eval/final_cmp/`: matched final comparison, fresh seeds 90000+;
  - `eval/mech_q8`, `eval/mech_f32`, `eval/mech_ft4_q8`: embedded inference in closed loop.

## Protocol

1. Froze the selected policy (`baseline/frozen_20261205`, git tag `baseline-rl-20261205`).
2. Evaluated it unchanged under the conditions below (200 episodes each, development seeds 50000+).
3. Fine-tuned only where a deficiency was shown (reduced joint travel).
4. Compared original against fine-tuned on matched episodes with fresh seeds 90000+, used for this comparison
   only.
5. Also ran the original held-out sets (seeds 10000+) once at the end.

Training never used the evaluation seeds; training seeds are below 100. Fine-tune checkpoints were selected by
GPU screening on separate seeds (70000+).

Each condition differs from the original training environment in at least one of these ways:

- **Placement.**
  - `drop`: the original 2–17 mm drop.
  - `settled`: a resting contact pose (0.5 mm), then 1.5 s with the servos holding the resting angles before
    the policy starts.
- **Firmware action path** (`fw_*` and every later row): the target at arming is the hold pose, the goal is
  clamped to the calibrated travel and slew-limited at `max_rate`, and the previous-command observation is
  the processed target. This mirrors `firmware/lib/core` `process_action` / `move_toward`.
- **Gearbox Coulomb friction** `gearfric_*` (N m), extra viscous loss `viscous_x2` (doubles the back-EMF
  damping), and contact restitution `restitution_z*` (contact damping ratio 0.5 / 0.3, about
  e = 0.16 / 0.37).
- **Backlash** `backlash_*` (total play). The model is a torque-reversal dead time: after the servo torque
  changes sign, the motor crosses the play at its unloaded speed before torque is transmitted again.
- **Cable** `cable_*`: a USB/power cable force at an assumed exit point (-30, 0, 12) mm in the chassis frame.
  Random horizontal direction, up to 50% downward component, slow ±30% variation. 0.2 N is about the weight
  of 0.6 m of USB-C cable lifted off the table.
- **Reduced travel** `travel_*`: firmware clamp at the travel, with the mechanical stop 5 deg beyond it.
  `stop_75_no_clamp` is a mechanical stop only. Asymmetric travel, in deg:
  - case a: lower -60/+90, upper -90/+70;
  - case b: lower -90/+65, upper -70/+90.
- **Combined adverse** (`adverse_*`), all at once:
  - weak, slow servos: 0.12–0.14 N m, 400–450 deg/s, 30–40 ms latency;
  - low friction (μ 0.30–0.45) and a heavy robot (104–115 g);
  - gear friction 0.02 N m, extra damping 0.01;
  - 2 deg backlash, restitution ζ 0.5 and a 0.1 N cable.

## A model error found and corrected during the study

The first backlash model was a massless motor-side position state. It switched torque transmission on and off
almost every physics step, whatever the play, so 0.01 deg of play gave the same 30% success as 3 deg. That made
backlash look like the dominant risk (45% at 2 deg), and a first fine-tune trained on it collapsed.

It was replaced by the dead-time model, which tends to no backlash as the play goes to zero (0.01 deg: 99.6%).
`eval/mech_v1` and the fine-tune runs `ft2` and `ft3` used the faulty model and are superseded. All tables
below use the corrected model.

## Results: frozen policy robust_s1 (development seeds)

| condition | success [Wilson 95% low] | median t_up s | episodes with over-speed: settle / policy first 1 s / later | back-driven first 1 s | peak joint speed / no-load | peak floor force N | peak joint-stop torque N m | actuator work +/- mJ |
|---|---|---|---|---|---|---|---|---|
| ref_drop | 99.0% [96.4] | 0.7 | 0.00 / 0.39 / 0.01 | 0.38 | 2.68 | 34.0 | 2.282 | 138 / -36 |
| ref_drop_robust_push | 99.0% [96.4] | 0.7 | 0.00 / 0.38 / 0.00 | 0.38 | 2.85 | 24.2 | 0.293 | 153 / -39 |
| settled | 99.0% [96.4] | 0.6 | 0.04 / 0.07 / 0.00 | 0.07 | 1.22 | 27.5 | 0.000 | 144 / -31 |
| drop_then_settle | 100.0% [98.1] | 0.56 | 0.06 / 0.10 / 0.00 | 0.10 | 1.30 | 33.0 | 0.000 | 109 / -24 |
| fw_path_settled | 98.0% [95.0] | 0.55 | 0.01 / 0.07 / 0.00 | 0.07 | 1.27 | 35.8 | 0.000 | 148 / -31 |
| fw_rate10_settled | 98.5% [95.7] | 0.58 | 0.03 / 0.08 / 0.01 | 0.08 | 1.27 | 33.6 | 0.000 | 158 / -44 |
| fw_rate5_settled | 96.0% [92.3] | 0.71 | 0.04 / 0.01 / 0.00 | 0.01 | 1.26 | 25.7 | 0.000 | 194 / -78 |
| gearfric_0p01 | 99.0% [96.4] | 0.58 | 0.07 / 0.06 / 0.01 | 0.05 | 1.26 | 35.8 | 0.000 | 187 / -30 |
| gearfric_0p02 | 98.5% [95.7] | 0.62 | 0.01 / 0.01 / 0.00 | 0.01 | 1.20 | 26.5 | 0.000 | 260 / -20 |
| gearfric_0p04 | 99.5% [97.2] | 0.76 | 0.01 / 0.00 / 0.00 | 0.00 | 1.04 | 31.6 | 0.000 | 392 / -13 |
| viscous_x2 | 94.0% [89.8] | 1.29 | 0.01 / 0.00 / 0.00 | 0.00 | 0.78 | 30.7 | 0.000 | 1028 / -5 |
| backlash_2deg | 100.0% [98.1] | 0.58 | 0.07 / 0.20 / 0.01 | 0.12 | 1.49 | 24.3 | 0.000 | 114 / -21 |
| backlash_4deg | 99.5% [97.2] | 0.56 | 0.08 / 0.24 / 0.01 | 0.07 | 1.79 | 31.0 | 0.000 | 117 / -18 |
| restitution_z0p5 | 99.5% [97.2] | 0.58 | 0.07 / 0.14 / 0.01 | 0.12 | 1.46 | 42.0 | 0.000 | 126 / -29 |
| restitution_z0p3 | 100.0% [98.1] | 0.56 | 0.07 / 0.23 / 0.02 | 0.21 | 1.35 | 57.2 | 0.000 | 123 / -29 |
| cable_0p05N | 100.0% [98.1] | 0.52 | 0.04 / 0.08 / 0.01 | 0.08 | 1.27 | 34.3 | 0.000 | 108 / -25 |
| cable_0p1N | 100.0% [98.1] | 0.59 | 0.02 / 0.07 / 0.01 | 0.06 | 1.23 | 32.6 | 0.000 | 124 / -28 |
| cable_0p2N | 99.0% [96.4] | 0.56 | 0.02 / 0.06 / 0.01 | 0.06 | 1.32 | 36.3 | 0.000 | 115 / -28 |
| travel_80 | 55.0% [48.1] | 0.62 | 0.03 / 0.07 / 0.04 | 0.07 | 1.31 | 31.1 | 0.000 | 1077 / -259 |
| travel_75 | 49.5% [42.6] | 0.66 | 0.04 / 0.04 / 0.03 | 0.04 | 1.29 | 35.6 | 0.093 | 1198 / -314 |
| travel_65 | 10.5% [7.0] | 0.0 | 0.05 / 0.04 / 0.01 | 0.04 | 1.17 | 28.7 | 0.851 | 1568 / -431 |
| travel_asym_a | 43.5% [36.8] | 0.46 | 0.04 / 0.04 / 0.00 | 0.04 | 1.37 | 29.4 | 0.998 | 1410 / -330 |
| travel_asym_b | 84.5% [78.8] | 1.0 | 0.03 / 0.01 / 0.01 | 0.01 | 1.15 | 30.9 | 0.610 | 224 / -43 |
| stop_75_no_clamp | 49.5% [42.6] | 0.66 | 0.04 / 0.07 / 0.07 | 0.07 | 1.33 | 34.1 | 0.581 | 1242 / -226 |
| adverse_settled | 97.0% [93.6] | 1.7 | 0.06 / 0.00 / 0.00 | 0.00 | 0.91 | 52.9 | 0.000 | 703 / -2 |
| adverse_drop | 98.0% [95.0] | 1.42 | 0.00 / 0.05 / 0.00 | 0.03 | 2.22 | 53.0 | 0.000 | 664 / -2 |
| adverse_travel75 | 29.0% [23.2] | 1.31 | 0.04 / 0.00 / 0.00 | 0.00 | 0.96 | 44.7 | 0.219 | 2323 / -13 |
| adverse_cable0p2_travel75 | 32.5% [26.4] | 1.12 | 0.06 / 0.00 / 0.00 | 0.00 | 0.99 | 43.0 | 1.385 | 2415 / -13 |

Over-speed means |joint speed| above 1.1 x that world's no-load speed, sampled at 500 Hz. "Back-driven" means
the servo torque opposed the motion.

## Findings

1. **The over-speed seen in the original evaluation comes from the 2–17 mm drop at reset, not from the policy.**
   - After a drop, 38–39% of episodes exceed no-load speed in the first second, peaking at 2.7x when sampled at
     500 Hz (the earlier 1.5x figure was sampled at 50 Hz). Every such event is back-driven.
   - The same drops slam a joint into its 100 deg mechanical stop at up to 2.3 N m, about 13x stall torque.
   - Starting from a settled contact pose cuts over-speed to 7% of episodes (peak 1.2–1.3x), and the stop torque
     falls to 0.
   - Gear friction of 0.02 N m or more removes over-speed almost entirely.
   - **For hardware:** start trials from a resting pose, never from a drop, and expect the policy's own motion
     to stay within no-load speed except briefly while ground contact back-drives a joint.
2. **The firmware action path is safe.** Hold-pose arming, clamping and a 10–20 rad/s slew limit leave success
   at 98–99%. A 5 rad/s limit costs 2 points.
3. **Backlash up to 4 deg, gear friction up to 0.04 N m, restitution and cable forces up to 0.2 N are not
   deficiencies** (96–100%). Doubled viscous loss gives 94–96%. Combined adverse conditions at full travel give
   96–98%.
4. **Reduced joint travel is the one demonstrated deficiency.**
   - The original policy self-rights through the ±90 deg extremes and stands with its joints near ±90 deg.
   - At ±80 deg it succeeds in 55–56%, at ±75 deg in 50%, at ±65 deg in 10%. Asymmetric travel gives 44–85%.
   - Failures are continuous rocking (body angular velocity about 3 rad/s) that never settles.
5. **Embedded inference is equivalent in closed loop.** The float32 and Q8 firmware math (`standup/embedded.py`,
   checked against the firmware reference to 2e-5) gives the same success as PyTorch on matched episodes,
   for both policies, even though Q8 changes single actions by up to 0.039.

## Fine-tune (ft4) and matched comparison

- **Ranges:** ROBUST2 in `src/standup/config.py`. It is ROBUST plus:
  - the firmware action path;
  - travel 65–90 deg per joint side;
  - slew limit 10–20 rad/s;
  - 50% settled starts and 50% hold-pose arming;
  - backlash 0–3 deg and gear friction 0.001–0.04 N m;
  - extra damping up to 0.02;
  - a cable force of 0–0.25 N in 50% of episodes.
- **Schedule:** the extensions ramp in over the first 20 M steps. Learning rate 3e-4 (adaptive, capped at
  3e-4), 80 M steps.
- **Starting point and size:** initialised from robust_s1. Same actor (24-64-64-2) and observation contract,
  so the firmware is unchanged.
- **Seeds:** three seeds (40, 41, 42). Selected `ft4_s0/last.pt`, saved as `checkpoints/ft4_s0/selected.pt`,
  sha256 c7658cb7....

**Matched comparison** (fresh seeds 90000+, identical episodes for both policies, success [Wilson 95%]):

| condition | robust_s1 (original, frozen) | ft4_s0 (fine-tuned) |
|---|---|---|
| ref_drop | 99.5% [97.2, 99.9] | 100.0% [98.1, 100.0] |
| ref_drop_robust_push | 97.5% [94.3, 98.9] | 100.0% [98.1, 100.0] |
| settled | 100.0% [98.1, 100.0] | 99.5% [97.2, 99.9] |
| drop_then_settle | 100.0% [98.1, 100.0] | 100.0% [98.1, 100.0] |
| fw_path_settled | 98.5% [95.7, 99.5] | 100.0% [98.1, 100.0] |
| fw_rate10_settled | 99.5% [97.2, 99.9] | 99.0% [96.4, 99.7] |
| fw_rate5_settled | 98.0% [95.0, 99.2] | 99.0% [96.4, 99.7] |
| gearfric_0p01 | 99.0% [96.4, 99.7] | 99.5% [97.2, 99.9] |
| gearfric_0p02 | 98.5% [95.7, 99.5] | 99.5% [97.2, 99.9] |
| gearfric_0p04 | 99.5% [97.2, 99.9] | 100.0% [98.1, 100.0] |
| viscous_x2 | 96.0% [92.3, 98.0] | 97.5% [94.3, 98.9] |
| backlash_2deg | 99.5% [97.2, 99.9] | 99.0% [96.4, 99.7] |
| backlash_4deg | 99.5% [97.2, 99.9] | 100.0% [98.1, 100.0] |
| restitution_z0p5 | 100.0% [98.1, 100.0] | 99.0% [96.4, 99.7] |
| restitution_z0p3 | 100.0% [98.1, 100.0] | 99.5% [97.2, 99.9] |
| cable_0p05N | 100.0% [98.1, 100.0] | 100.0% [98.1, 100.0] |
| cable_0p1N | 100.0% [98.1, 100.0] | 100.0% [98.1, 100.0] |
| cable_0p2N | 99.5% [97.2, 99.9] | 100.0% [98.1, 100.0] |
| travel_80 | 56.0% [49.1, 62.7] | 96.5% [93.0, 98.3] |
| travel_75 | 51.0% [44.1, 57.8] | 96.0% [92.3, 98.0] |
| travel_65 | 10.0% [6.6, 14.9] | 18.5% [13.7, 24.5] |
| travel_asym_a | 57.5% [50.6, 64.1] | 60.5% [53.6, 67.0] |
| travel_asym_b | 76.5% [70.2, 81.8] | 52.5% [45.6, 59.3] |
| stop_75_no_clamp | 52.5% [45.6, 59.3] | 93.0% [88.6, 95.8] |
| adverse_settled | 96.0% [92.3, 98.0] | 97.5% [94.3, 98.9] |
| adverse_drop | 96.5% [93.0, 98.3] | 98.0% [95.0, 99.2] |
| adverse_travel75 | 37.0% [30.6, 43.9] | 72.0% [65.4, 77.8] |
| adverse_cable0p2_travel75 | 34.5% [28.3, 41.3] | 69.5% [62.8, 75.5] |

**Original held-out sets** (`src/evaluate.py`, seeds 10000+, 200 episodes each). ft4_s0 scores 99–100% on all
ten sets: nominal, robust_in_dist and robust_no_push, weak_slow_servo, heavy, high_friction and
extrap_torque_0p11 at 100%; upside_down and on_side at 99.5%; low_friction at 99.0%. In every set:
0 self-contact, 0 penetration, 0 non-finite. robust_s1 scored 97.0–100% on the same sets.

**Q8 closed loop, ft4_s0** (fresh seeds):

| Condition | Q8 | PyTorch |
|---|---|---|
| ref_drop | 100% | 100% |
| fw_path_settled | 100% | 100% |
| backlash_4deg | 100% | 100% |
| adverse_settled | 99.5% | 97.5% |
| travel_75 | 97.0% | 96.0% |
| adverse_travel75 | 73.5% | 72.0% |

## Recommendation

- **Deploy ft4_s0** (Q8 or float32) as the first hardware candidate. Keep robust_s1 as the fallback.
- **ft4_s0 is better where it counts.** It is at least as good as robust_s1 on everything except
  `travel_asym_b` (52.5% vs 76.5%). It is much better at ±75–80 deg travel (96% vs 51–56%).
- **Measure travel first.** Measure each joint's real travel in stage C of `HARDWARE_QUALIFICATION.md`.
  - If both joints reach ±80 deg or more, ft4_s0 is covered.
  - If the travel is asymmetric like case b, or below ±70 deg, run a targeted fine-tune with the measured
    limits (about 25 min on the GPU workstation with `--ranges robust2` and travel_deg set to the measured values).
    Then compare again on matched seeds.
- **Start every trial from a resting pose.**
