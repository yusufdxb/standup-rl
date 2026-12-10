# Hardware integration checklist (firmware side)

Complements `docs/CALIBRATION_CHECKLIST.md` (mechanical and model calibration, from the simulation work).
Every motion step needs the owner's explicit approval, a current-limited servo supply and a physical
power cutoff. The software DISARM (dashboard, `POST /api/disarm`, WebSocket `estop`, serial `disarm`)
is **not** a guaranteed physical stop.

## 0. Before connecting anything
- [ ] Firmware flashed over USB; `standup status` shows `DISARMED`, no faults.
- [ ] Note the firmware version and keep the previous `.bin` for OTA rollback.

## 1. IMU (no motion)
- [ ] Wire the MPU-6050 (3V3, GND, SDA, SCL) per `WIRING_TEMPLATE.md`. Record the GPIOs actually used.
- [ ] `config-set {"imu_backend":"mpu6050","i2c_sda":X,"i2c_scl":Y}` then reboot. Status should show
      `mpu6050 ok (WHO_AM_I 0x68)`.
- [ ] Robot upright and still: telemetry `acc` close to (0, 0, +1) g. If not, set `imu.axis_map`
      (signed permutation, body = M x sensor) and re-check each side (+-g on the expected axis).
- [ ] Rotate by hand about chassis +X, then +Y: gyro sign positive per the right-hand rule.
- [ ] Calibrate the IMU (dashboard or `POST /api/calib/imu`) with the robot still and level.
- [ ] Unplug SDA while disarmed: `imu_ok` false and arming refused. Reconnect.

## 2. Servos, one at a time, horn removed or linkage free
- [ ] Servo signal pull-downs fitted, servo supply off, common ground.
- [ ] Set `servo_backend":"pwm"` and the pins, reboot. Pins stay high-impedance (scope: no pulses).
- [ ] Servo supply on. `hw_checklist_ack` is still false, so arming is refused (expected).
- [ ] After this section is reviewed, set `hw_checklist_ack:true`. Calibration mode (`arm --calib`) then
      allows `jog` within `calib_min_us..calib_max_us` (default 1300-1700 us) at `calib_rate_us_s`.
- [ ] Find the pulse that puts each joint at the CAD zero pose: `neutral_us`.
- [ ] Measure the pulse change per radian (two angles, protractor or IMU on the link): `us_per_rad`,
      sign: `dir` so that +q is positive rotation about the MJCF axis.
- [ ] Find safe travel: `min_rad`, `max_rad` (stay clear of hard stops and self-collision).
- [ ] Measure the no-load speed: set `max_rate` at or below it.
- [ ] Set `min_us`/`max_us` absolute pulse clamps, then `calibrated:true` for both servos.

## 3. Hold and safety behaviour (robot on a stand, supervised)
- [ ] Arm (two-step, ARMED_HOLD): joints go to `hold_rad` at `max_rate`. Disarm: pulses stop.
      Record whether the servo goes limp or keeps holding when pulses stop (servo-dependent).
- [ ] Close the dashboard while armed: the comm-loss watchdog disarms after `comm_timeout_ms`.
- [ ] Unplug the IMU while armed: IMU fault and disarm within `imu_timeout_ms`.
- [ ] Reset the board while armed: it reboots DISARMED, with no pulses during boot (scope).
- [ ] Brown out the servo rail (if safe): reset reason is recorded and the RESET fault is latched.

## 4. Policy on hardware
- [ ] Policy exported with `contract_id` 2 and on-device self-test passing.
- [ ] Bench-replay: run with servo power OFF in ARMED_HOLD/RUNNING and record, then compare the logged
      actions with simulation (`standup compare`).
- [ ] Mark the policy validated (SHA-256 confirmation) only after that review.
- [ ] First powered run: robot lying on a soft mat, operator at the power cutoff.
