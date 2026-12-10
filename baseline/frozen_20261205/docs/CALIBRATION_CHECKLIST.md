# Hardware calibration checklist (before any policy runs on the robot)

Hardware motion requires the owner's explicit approval. Use a bench supply with current limiting and keep a hand stop within reach. Start with the robot lying on a soft mat.

## A. Static measurements (no motion)
1. **Weigh each rigid body as it is actually bolted together.**
   - Chassis with the lower servo case, electronics, PCB and wires.
   - Mid link with the upper servo case and the lower horn.
   - Arm with the upper horn.
   - Replace the provisional 12 g and the 13.0/0.4 g case/horn split in `src/build_model.py`.
2. **COM of each body**: balance it on a knife edge along two axes, or hang it from two points. Compare with `model/rl/mass_properties.json`.
3. **IMU mounting**
   - Record the MPU6050 chip position and axis directions relative to the chassis frame.
   - Robot resting upright: confirm +9.81 m/s^2 on the axis the firmware maps to +z.
   - Rest on each side: the expected axis reads +-g.
   - Fix the axis mapping in firmware, not in the policy.
4. **IMU bias and noise**: log 60 s at rest at 50 Hz with the deployed DLPF setting. Compare with the robust DR (accel bias <= 0.3 m/s^2, gyro bias <= 0.05 rad/s).
5. **Floor friction**: find the tilt angle at which the chassis slides on the intended surface (mu = tan(angle)). The DR covers 0.3-1.0.

## B. Servo characterization (robot clamped, arm free)
6. **Neutral and sign**
   - Command 1500 us and record each joint angle relative to the CAD pose (arm vertical, link vertical). Set the firmware offset so 1500 us equals joint zero.
   - Confirm that +cmd rotates the joint positively: lower about chassis +X, upper about mid-link +Y.
7. **Travel**: measure the reachable angle at the PWM extremes and confirm +-90 deg. Find the mechanical stops. The model assumes +-100 deg.
8. **No-load speed**: step 0 to 60 deg and log angle at >= 200 Hz (camera or external encoder). The model gives 0.14 s to 90% at 550 deg/s with 20 ms latency.
9. **Latency**: measure the time from the PWM edge to first motion. The model range is 10-40 ms.
10. **Stall torque at 5 V**: lever plus scale, or hanging masses at a known radius; ramp slowly. The model is 0.17 N m, with DR 0.12-0.19.
11. **Holding droop and deadband**: hang a known torque and measure the steady error. The model's P-servo droop is tau / (0.17 * 7.2) rad, plus a 0.5 deg deadband.
12. **Backlash**: measure the angular play at the horn with the servo powered. The model's deadband proxy covers 0-1.5 deg.
13. **Supply sag**: log the 5 V rail during simultaneous stalls of both servos. A brown-out resets the ESP32; this is not modeled.

## C. Firmware integration
14. Run the policy at exactly 50 Hz with the observation layout in `export/*/standup_policy.h`: newest frame first, scaled, clipped. Feed back the previous **command**, not a measured angle.
15. On the ESP32, replay `test_obs.txt` and confirm |action - test_act| < 1e-4.
16. **Safety**:
    - Clamp commands to +-90 deg.
    - Add a watchdog that stops sending PWM (or holds neutral) if the loop misses more than 2 periods.
    - Add a manual kill switch.
17. **First powered test**: robot clamped, policy in the loop, servos on. Compare the commanded trajectories with simulation for the same IMU inputs.
18. **First free test** (owner approval required): robot on its side on a mat, a single trial, with an observer ready to cut power.

## D. Feed back into simulation
19. Update the nominal values in `src/standup/config.py` and the masses in `src/build_model.py`.
20. Re-run `src/validate.py`, the held-out evaluation and, if necessary, fine-tune training. Hardware success counts only on physical trials.
