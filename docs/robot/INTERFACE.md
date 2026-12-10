# Robot interface contract (v2)

Single source of truth in code: `firmware/lib/core/src/contract.h` (firmware),
`robot/standup_robot/contract.py` (Python), `src/standup/config.py` + `env.py` (training).
The firmware rejects any policy whose `contract_id` differs from its own.

| Item | Value | Source |
|---|---|---|
| Control rate | 50 Hz (20 ms), configurable 25/50/100/200 Hz on the robot; the policy file carries its training rate | `config.CTRL_DT` |
| Observation | 24 = 3 frames x 8, newest frame first | `config.HIST`, `FRAME`; `env.obs_hist` |
| Frame | `clamp(acc, +-4 g)/g` (3), `clamp(gyro, +-1000 deg/s)/8` (3), `prev_cmd/CMD_LIMIT` (2) | `env._frame` |
| g | 9.81 m/s^2 | `config.G` |
| Accelerometer | specific force in the chassis frame, +1 on z when upright | MJCF `accelerometer` on site `imu` |
| Gyro | rad/s in the chassis frame | MJCF `gyro` on site `imu` |
| prev_cmd | the joint target applied during the previous control step | `env.step` (frame built from the applied `a`) |
| History reset | every slot filled with the first frame at episode start; firmware does this on START | `env.reset` |
| Normalization | `(x - mean) / sqrt(var + 1e-6)`, clamp +-8; mean/std carried in the policy file | `policy.RunningNorm` |
| Actor | 24-64-64-2, tanh hidden, linear output, clamp to [-1, 1] | `policy.Actor` |
| Action | joint position target (rad, CAD-pose zero) = `a * CMD_LIMIT`, CMD_LIMIT = 90 deg | `env.step` |
| Joint order | `j_lower` (axis +X, chassis to mid link), `j_upper` (axis +Y, mid link to arm) | MJCF |

## Firmware-side processing (not in the simulator)

- **IMU mounting:** `imu.axis_map` (signed permutation, body = M x sensor) and biases from calibration.
  The simulator randomizes a small mounting tilt; gross axis remapping must be configured.
- **Joint limits and rate limit:** targets are clamped to the calibrated `[min_rad, max_rad]` and moved at
  most `max_rate` rad/s. The simulator has no rate limit beyond its servo model, so a `max_rate` below
  the real servo speed creates a sim-to-real mismatch. Set it from the measured servo speed.
- **Command to pulse:** `us = neutral_us + dir * us_per_rad * q`, clamped to `[min_us, max_us]`.
- **Inference arithmetic:** float32 with a table-based tanh (|err| < 3e-5), or Q8 (int8 weights, int16
  activations). The exporter reports the deviation from the PyTorch actor.

## Known gaps between simulation and firmware (need hardware data)

1. Servo neutral, direction, travel and speed are ASSUMED in `config.py`. The firmware refuses to arm
   physical servos until calibration values are entered.
2. Hobby servos have no position feedback, so `prev_cmd` is the commanded target, not the measured angle.
   This matches the simulator's observation, but the robot cannot detect a stalled servo.
3. At arming, the servo jumps from its unknown current angle to the hold pose at its own speed. Arm only
   with the robot resting near the hold pose.
4. The MPU-6050 must be set to +-4 g and +-1000 deg/s, as the firmware does, to match the simulator's clamps.
