> Historical development report (dated 2026-12-05); written before the physical validation. Current results: [CAMPAIGN_RESULTS.md](CAMPAIGN_RESULTS.md) and the [README](../README.md).

# Hardware qualification procedure: Standup C3 R3d (ESP32-C3, MPU-6050, 2x Miuzei MS60 MG90S-class servos)

**Status: not started.** The PCB and wiring are not assembled. Nothing in this repository is physical evidence.
A stage passes only on recorded telemetry plus independent video, reviewed by the owner. Simulation results,
firmware self-tests and the IMU replay are inputs to this procedure, not results of it.

Related: firmware operation `robot/OPERATIONS.md`, wiring `robot/WIRING_TEMPLATE.md`,
calibration detail `CALIBRATION_CHECKLIST.md`, measurement recorder `../robot/scripts/hw_measure.py`,
simulation risk study `MECH_STUDY.md`.

## Rules for every stage

- **Motion approval.** Every stage that can move a joint (C, D, F, G, H) needs the owner's explicit
  go-ahead for that session. A software command never stands in for that approval.
- **Physical stop.** Keep a physical servo-power switch, or the pulled servo 5 V lead, within reach at all
  times. DISARM over Wi-Fi, comm-loss and `fault_response` are software stops, not hardware emergency stops.
- **Evidence.** Record every run (`standup experiment ... --out`, or record start/stop plus `standup pull-log`)
  and film it from a fixed phone position at 60 fps or more, with a visible clock or the dashboard in frame.
  Name files `<stage>_<YYYYMMDD-HHMM>_<trial>`.
- **Stop conditions, in every stage:**
  - any reset or brownout (the RESET fault in telemetry, or `boot_history`);
  - grinding, clicking or skipping gears;
  - a servo too hot to hold a finger on;
  - smoke or smell;
  - any motion that was not commanded;
  - any fault you cannot explain.

  Stop, cut servo power, write down what happened, and do not clear the fault until it is understood.
- **Fault response setting.** Keep `fault_response = limp` until stage G. Limp lets the arm drop, while
  hold leaves both servos powered and stalled. Choose per pose after stage D.

## Stage A: electrical and mechanical inspection (no power to the servos)

1. **Continuity.** Common ground between the servo supply, ESP32 and IMU. No short between 5 V and ground on
   the servo rail. A 10 kOhm pull-down on each servo signal line.
2. **GPIOs.** Check the assignment on the board silkscreen against the owner's proposal:
   lower servo GPIO4, upper servo GPIO3, SDA GPIO6, SCL GPIO7.
   - The config validator rejects 11–17 (flash) and 18/19 (USB). Avoid 2, 8 and 9 (strapping).
   - GPIO4–7 are the JTAG pins, which is fine when using USB-JTAG.
   - Enter the verified pins into the config only after this check. The firmware defaults stay at -1.
3. **Supply.** The servo supply is regulated 5 V and rated for both stall currents (about 2 x 0.7 A for MG90S-class
   servos; confirm with the measurement in stage C). Add bulk capacitance near the servos (at least 470 uF).
   Never feed the servos from the ESP32 3V3 or USB 5 V.
4. **Mechanics.**
   - Horns seated on the correct spline tooth.
   - Screws tight.
   - Cable routing clear of both joints over the full travel, which you will check in stage D.
   - USB and power cables strain-relieved at the chassis.
5. **Mass.** Weigh the parts and the complete robot: `hw_measure.py mass`, then `hw_measure.py com`.
6. **Firmware.** Boot with the servo supply OFF.
   - The status reports mode DISARMED, `servo_backend` as configured, and no RESET fault (or the cause is known).
   - Record `fw_version` and the policy SHA-256.

**Pass:** no continuity faults, pins verified and entered, total mass recorded, firmware boots DISARMED.

## Stage B: IMU calibration and verification (no servo power)

1. Set `imu_backend = mpu6050` and reboot. Telemetry shows the MPU-6050 at ±4 g, ±1000 deg/s and DLPF about 44 Hz.
2. **Bias.** With the robot level and still, run IMU calibration (dashboard, or `/api/calib/imu`) to set the
   gyro and accelerometer biases. Repeat three times; the biases should agree within 0.02 rad/s and 0.1 m/s^2.
3. **Axes.** Set the mounting rotation (`axis_map`) so the body frame matches the simulation:
   z up through the base, x along the lower joint axis.

   | Pose | Expected accelerometer (m/s^2) |
   |---|---|
   | Upright | (0, 0, +9.81) |
   | Lying on +x | about (+9.81, 0, 0) |
   | Lying on +y | about (0, +9.81, 0) |
   | Upside down | (0, 0, -9.81) |

   Turning the robot about +z by hand must give a positive gyro z.
4. **Noise.** Collect a 60 s still log. Sim assumes accelerometer noise ≤ 0.08 m/s^2 rms and gyro ≤ 0.05 rad/s rms.
5. **Stale and frozen detection.** Unplug the IMU connector with the servos unpowered. The IMU fault must latch
   within 0.2 s.

**Pass:** all four orientations match within 0.5 m/s^2 per axis, the gyro sign is correct, noise is inside the
sim range, and the stale/frozen fault works.

## Stage C: individual servo calibration and low-speed motion (one servo at a time, horn or linkage free first)

1. **Supply.** Servo power ON, robot clamped to the bench, the other servo's signal unplugged.
2. **Neutral.**
   - Enter SERVO_CALIBRATION (`arm_calib`) and jog from 1500 us in steps of 20 us or less, at
     `calib_rate_us_s` 200 or less.
   - Find the pulse that puts the joint at the CAD zero (`hw_measure.py travel` records `neutral_us`).
3. **Direction and scale.**
   - Jog +100 us and note the direction against the simulation convention: lower = +x right-hand, upper = +y.
   - Set `dir`, then measure `us_per_rad` from two angles at least 40 deg apart (protractor or printed gauge).
4. **Travel.**
   - Move toward each limit in steps of 20 us or less and stop at the first contact.
   - Set `min_rad` and `max_rad` 5 deg inside the contact point and record them with `hw_measure.py travel`.
   - The simulation shows the original policy degrades quickly below ±80 deg; see `MECH_STUDY.md`.
5. **Speed and latency.** Film a 60 deg jog at 240 fps. Record with `hw_measure.py servo`; the sim range is
   400–600 deg/s unloaded and 10–40 ms latency.
6. **Backlash.** Rock the powered, holding horn by hand and read the play: `hw_measure.py backlash`.
   The sim covers 0–3 deg total.
7. **Supply sag.** With the joint held against a soft stop for 1 s or less, measure the rail minimum and the
   current (scope or INA219).
8. Mark the servo calibrated: `max_rate` 20 rad/s, the value the fine-tuned policy was trained with.
9. Repeat for the other servo.

**Pass:**
- neutral, direction, scale, travel, speed, backlash and stall supply are recorded for both servos;
- no grinding;
- the rail stays at 4.6 V or above at single stall.

## Stage D: full mechanical clearance verification (assembled, both servos, slow)

1. Arm with the robot held upright in a clamp, at `max_rate` 1 rad/s.
2. Sweep a coarse grid inside the calibrated travel: lower joint in 15 deg steps x upper joint in 15 deg steps,
   pausing 1 s at each point. Watch for link-to-link, cable and horn contacts. Never sweep outside the
   calibrated limits.
3. Repeat at `max_rate` 5 rad/s and then 20 rad/s.
4. Check the supply minimum at 20 rad/s with both joints moving.

**Pass:**
- the full grid has no contact, grinding or cable snag;
- no reset;
- the rail stays at 4.5 V or above.

## Stage E: shadow inference on the physical robot (servo outputs disabled)

1. Upload the deployment policy (`standup deploy-policy <file>.spol`). The on-chip self-test must pass.
2. Mark the policy validated for this hardware only after the replay check and stage E review
   (`standup validate-policy`).
3. Start SHADOW with servo power OFF.
4. Place the robot by hand in each of these poses for at least 10 s, then move it slowly between them:
   - upright;
   - on each side;
   - upside down;
   - propped.
5. **Check:**
   - `shadow_refused` stays 0;
   - no IMU, OBS or DEADLINE faults;
   - loop jitter p99 below 0.5 ms, no missed deadlines;
   - inference latency is logged;
   - commanded targets are plausible (see below).

   When the robot is upright the targets should settle and not oscillate. When it is lying down they should
   swing toward a righting motion.
6. Compare against the simulation with `standup compare` (robot log vs sim trajectory) for the static poses.

**Pass:**
- a 10 min shadow session with no fault and no missed deadline;
- targets stay inside the calibrated limits;
- the upright pose gives a steady target.

## Stage F: supervised, constrained policy execution

1. **Setup.**
   - Use a soft surface with a tether or a hand within 5 cm. Upright start only.
   - Set `max_rate` to 10 rad/s, and the comm-loss watchdog to disarm at 1 s.
2. **Hold test.** Arm, start, and let the policy hold the upright pose for 30 s. Repeat 5 times.
3. **Rescue test.** Tilt the robot about 20 deg by hand, then release with a hand ready. Repeat 5 times.
4. **Fault response.** Trigger DISARM from the dashboard during a hold, then pull servo power during a hold.
   Note what the arm does with `fault_response` limp, then hold.

**Pass:**
- no unexpected motion or reset;
- the policy holds upright for 30 s in at least 4/5 trials;
- the stop paths behave as documented.

## Stage G: unassisted self-standing trials

1. Start from a resting pose on a hard flat surface, with nobody touching the robot. `max_rate` is the
   calibrated value (20 rad/s).
2. Run 20 trials from at least 4 resting orientations: left side, right side, upside down, and the natural
   rest pose.
3. **A trial succeeds only if all of these hold:**
   - it goes from resting to standing without help;
   - it stays upright and still for at least 10 s;
   - it stands on its base alone (no propping on the arm or mid link);
   - there is no grinding or interference;
   - there is no reset, brownout or unsafe motion;
   - all of the above is visible in the video and consistent with the telemetry (mode STANDING for at least 10 s).
4. Report every trial, success or failure, with its log and video file names. Do not drop failed trials.

**Pass:** at least 18/20 successes (90%; the 95% target needs at least 60 trials for a meaningful bound) and no
unsafe event.

## Stage H: robustness across orientations and surfaces

1. Repeat stage G (at least 10 trials per cell) on these surfaces:
   - wooden table (around μ 0.4);
   - laminate or tile (slippery, around μ 0.3);
   - cork, rubber mat or paper (high friction);
   - a slight 3 deg incline.

   Measure the friction with an incline test.
2. Repeat with the USB/power cable routed to each of 4 sides of the robot.
3. Run 10 extra trials with the battery or supply at its lowest expected voltage.
4. Report a table of successes/trials per cell with Wilson 95% intervals, plus every failure mode seen.

**Pass:** the owner defines it before the stage starts. Suggested: at least 90% per cell, no unsafe event, no reset.

## What still needs a person or extra instruments

- **Bench instruments:**
  - a 0.1 g scale;
  - a knife edge and ruler (CoM);
  - a protractor or printed angle gauge;
  - a 240 fps phone video;
  - a multimeter;
  - an oscilloscope or logging INA219 for supply sag.
- **Spring scale and lever arm:** stall torque per servo (chassis clamped).
- **Hands-on only:**
  - gear back-drive friction (feel and spring scale);
  - surface friction (incline);
  - IMU mounting angle (precision level).
- **Every stage:** physical observation of grinding, heat and clearance, and the owner's approval before any
  motion.
