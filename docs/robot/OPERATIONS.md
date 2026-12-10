# Operating the Standup C3 R3d controller

## Paths

| Thing | Where |
|---|---|
| Firmware (PlatformIO) | `firmware/` |
| Workstation tools | `robot/` (`standup` CLI, `standup_robot` package) |
| Factory flash backup (blank chip, 4 MB) | `firmware-backup/esp32c3_<mac>_factory_20261205.bin` (not in git) |

## Toolchain (reproducible)

- PlatformIO Core 6.2.0 (`uv tool install platformio`)
- Platform `pioarduino/platform-espressif32` release **55.03.313** (Arduino-ESP32 3.3.13, ESP-IDF 5.5.6).
  The official `espressif32@6.x` ships an x86_64-only RISC-V toolchain on macOS, and this Mac has no Rosetta.
- Libraries: ArduinoJson 7.2.1, WebSockets (links2004) 2.6.1
- Python tools: `robot/pyproject.toml`; exact versions in `robot/requirements.lock`
  (`uv venv robot/.venv && uv pip install -e 'robot[test]'`)

## First flash (USB)

```sh
cd firmware
pio run -e c3 -t upload --upload-port /dev/cu.usbmodem101   # Espressif USB-JTAG port (VID 303a)
pio device monitor -p /dev/cu.usbmodem101
```

## Provisioning (USB, no Wi-Fi needed)

```sh
cd robot
.venv/bin/python -m standup_robot.usb provision-wifi --ssid <2.4 GHz SSID>   # password via no-echo prompt
.venv/bin/python -m standup_robot.usb token --save    # API/OTA token -> ~/.config/standup/token (0600)
.venv/bin/python -m standup_robot.usb ap-password     # fallback AP password
```

The credentials live only in the ESP32's NVS and in `~/.config/standup/token`, never in the repo.
If the station connection fails for 20 s, the robot opens the WPA2 AP `standup-XXXX` (192.168.4.1). A
client on that AP may set Wi-Fi without the token.

## Dashboard

`http://standup.local/` (or the IP from `standup status`). Read-only views need no token. Paste the token
once (stored in the browser) to enable controls. DISARM needs no token.

## OTA

```sh
export STANDUP_TOKEN=$(cat ~/.config/standup/token)
pio run -e c3                                   # build
robot/.venv/bin/standup ota firmware/.pio/build/c3/firmware.bin   # HTTP OTA + MD5 + reboot + version check
# or ArduinoOTA:  pio run -e c3_ota -t upload
robot/.venv/bin/standup ota-rollback            # boot the other slot (previous firmware)
```

OTA is refused while armed: HTTP returns 409, and ArduinoOTA is not serviced at all while armed.

## Recovery

1. Firmware broken but bootloader fine: `standup ota-rollback` if the robot is reachable, else USB flash.
2. Any state: USB flash always works through the ROM bootloader on the USB-JTAG port. If the app crashes
   too fast for the port to enumerate, hold BOOT (GPIO9) while plugging USB, then flash.
3. Full reset: serial `factory-reset` (erases config, Wi-Fi, secrets, filesystem), or
   `esptool --port /dev/cu.usbmodem101 erase-flash` and re-flash.
4. To restore the factory image: `esptool --port ... write-flash 0 firmware-backup/esp32c3_..._factory_20261205.bin`.

## Policy deployment

```sh
robot/.venv/bin/python -m standup_robot.export src/../runs/<run>/best.pt -o best.spol --q8   # from train_ppo.py checkpoint
robot/.venv/bin/standup deploy-policy best.spol    # verifies locally, uploads, checks robot hash + self-test
robot/.venv/bin/standup rollback-policy
robot/.venv/bin/standup validate-policy <sha256>   # operator decision: allows physical actuators
```

## Experiment

```sh
standup experiment --seconds 10 -o run.bin   # record + arm + start + disarm + download (asks if not SIM)
standup pull-log run_0003.bin -o run.csv
standup compare run.bin sim_traj.npz
```

Recording buffers in RAM (default 64 KB, about 21 s at 50 Hz) and writes to flash only after stop:
flash writes stall code execution on the single-core C3.

## Operating modes

Telemetry and `/api/status` report `mode` next to the unchanged `state` field:

| mode | state | meaning |
|---|---|---|
| DISARMED | DISARMED | no faults, outputs high-Z |
| SENSOR_CALIBRATION | DISARMED | IMU calibration in progress |
| SERVO_CALIBRATION | CALIB | jogging raw pulses inside the calib window |
| SHADOW_INFERENCE | SHADOW | full pipeline, servo outputs never driven |
| ARMED | ARMED_HOLD | servos driven to the hold pose |
| SELF_RIGHTING | RUNNING | policy running, robot not (yet) standing |
| STANDING | RUNNING | upright and still for `selfright.standing_hold_s` |
| FAULT | DISARMED | one or more latched faults |

## Shadow inference

Python client `Robot.shadow()`, HTTP `POST /api/shadow` (token), WS message `shadow` (after auth) or
USB console `shadow`. Allowed only from DISARMED with no latched faults, a loaded policy that passed its
self-test and a healthy IMU; no servo backend, calibration or policy validation is needed. Every tick runs
IMU -> health -> frame -> history -> policy -> process_action -> rad_to_us and reports the would-be pulse
widths (`us_cmd`) and targets (`q_cmd`), which also feed back as `prev_cmd` exactly as in RUNNING. The servo
outputs are never attached: the output stage refuses any write in SHADOW (`shadow_refused` counts attempts
and must stay 0), the PWM driver ignores writes while disabled, and the control task latches CONFIG if it
ever finds outputs enabled in SHADOW. Uncalibrated servos use nominal values in shadow (travel
+-90 deg, no extra rate limit, 1500 us neutral, 1000..2000 us over +-90 deg; `shadow_nominal: true`).
Exits: `stop` (WS/console `stop`, HTTP `/api/stop`), DISARM, or any IMU/OBS/POLICY/DEADLINE fault. The tilt
limit and the comm-loss watchdog do not apply in SHADOW because nothing is actuated. OTA, config changes and
policy swaps are refused while in SHADOW.

## Self-righting supervision (RUNNING)

Upright = tilt from the attitude estimate below `selfright.upright_deg` (default 15); still = |gyro| below
`selfright.still_rad_s` (default 0.5 rad/s). STANDING after `selfright.standing_hold_s` (default 1.0 s) of
continuous upright+still, otherwise SELF_RIGHTING. An attempt fails if STANDING is not reached within
`selfright.attempt_timeout_s` (default 8 s) of RUNNING start or of leaving STANDING; after
`selfright.max_attempts` (default 3) consecutive failures the SELFRIGHT fault latches and the fault response
applies. Telemetry `sr`: attempt, consecutive failures, time in state, last result (`none|stood|timeout`).
This also applies in mock mode: a RUNNING session that never stands latches SELFRIGHT after 3 x 8 s.

## Fault response

Config `fault_response`:

- `limp` (default): on a latched fault the PWM outputs are detached (high-Z). The servos stop holding torque,
  so the **arm falls** under gravity.
- `hold`: the outputs stay attached with the **last written pulse widths frozen** (no policy, no new
  targets). The servos stay **powered and may stall** against an obstacle or the ground, heating up. The
  hold ends only with an explicit DISARM (fault clearing is refused while holding; OTA/config stay refused).

E-stop (DISARM) and comm loss are always limp; comm loss keeps its own `comm_loss_action`. **Neither limp
nor hold is a hardware e-stop.** Both are software behaviour of the same microcontroller; the physical
servo-power disconnect is the only independent stop. Keep it within reach.

## Output guards

Right before any PWM write each pulse must be finite and inside the servo's `[min_us, max_us]` (the calib
window in CALIB) and the absolute 500..2500 us; otherwise nothing is written and PULSE latches. Rate limiting
is unchanged; additionally SLEW latches if a written target ever moves more than `max_rate * dt + 1e-4` rad
between ticks (defensive invariant; should never trigger).

## Diagnostics

`/api/status`: `mode`, `fault_response`, `holding`, `calibration` (IMU and per-servo items),
`sys.reset_history` (last 8 reset reasons, newest first, stored in NVS namespace `boot`). Telemetry adds
`acc_raw`/`gyro_raw` (sensor frame, before bias and axis map), `inf_mean` (with `inf_us`, `inf_max`),
`pol_id` (first 8 hex of the policy SHA-256), `pol_name`, `pwm_on`, `sr`.

## IMU replay (mock IMU only)

`POST /api/sim/replay` (token, DISARMED, `imu_backend=mock`, multipart field `replay`): a little-endian
float32 T x 6 stream (acc m/s^2, gyro rad/s, chassis frame), at most 64 KB, size a multiple of 24 bytes,
every value finite and plausible. Stored as `/sim/replay.f32` and loaded into RAM (not reloaded after a
reboot); `DELETE /api/sim/replay` clears it. While loaded, SHADOW (or RUNNING on mock servos) reads sample k on
its k-th control tick (one IMU read per tick; bias and axis map are bypassed because the samples are already
chassis frame; injected mock faults take precedence). After the last sample the next tick holds it, sets
`replay_done`, and SHADOW stops cleanly (RUNNING disarms) so the frozen-IMU check never sees the held sample.
Telemetry `replay_idx`/`replay_n`/`replay_done`; log records now carry `replay_idx` (64-byte records; logs
from older firmware are 60-byte and no longer decode with the current client).
SHADOW nominal limits (+-90 deg, no slew limit, start target `hold_rad` = 0) equal the recording semantics
only while both servos are uncalibrated and `hold_rad` is 0. RUNNING uses the configured joint limits
(rate <= 20 rad/s), which is a slew limit, so RUNNING replays do not match the recording.

    robot/.venv/bin/python robot/scripts/make_replay_fixture.py --weights replay/robust_s1_weights.npz \
        --spol-out replay/robust_s1_f32.spol          # float32 SPOL of the recording's policy
    standup deploy-policy replay/robust_s1_f32.spol
    standup replay-check replay/robust_s1_f32/ep0.npz  # or robot/scripts/replay_check.py (exit 1 on mismatch)
