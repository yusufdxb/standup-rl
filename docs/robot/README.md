> Historical development report (dated 2026-12-05); written before the physical validation. Current results: [CAMPAIGN_RESULTS.md](../CAMPAIGN_RESULTS.md) and the [README](../../README.md).

# Standup C3 R3d: on-robot controller (ESP32-C3)

Firmware, workstation tools and test suites for running the MuJoCo-trained policy locally on the
ESP32-C3. Status date: 2026-12-05.

| Doc | Content |
|---|---|
| [OPERATIONS.md](OPERATIONS.md) | toolchain, first flash, provisioning, dashboard, OTA, recovery, deployment |
| [INTERFACE.md](INTERFACE.md) | observation/action contract v2 shared with `src/standup` |
| [POLICY_FORMAT.md](POLICY_FORMAT.md) | SPOL binary format and on-robot validation |
| [PERFORMANCE.md](PERFORMANCE.md) | measured inference, loop timing, memory, flash |
| [WIRING_TEMPLATE.md](WIRING_TEMPLATE.md) | GPIO/power template, **pending physical verification** |
| [HARDWARE_INTEGRATION_CHECKLIST.md](HARDWARE_INTEGRATION_CHECKLIST.md) | step-by-step bring-up, with `../CALIBRATION_CHECKLIST.md` |

## Architecture

```
            USB console (provisioning, recovery)          Wi-Fi: HTTP :80 / WS :81 / OTA :3232 / mDNS standup.local
                       |                                                   |
                  Arduino loop task (low priority) --- net.cpp, console.cpp, storage.cpp (LittleFS)
                       |  command queue (arm/start/stop/disarm/jog/policy swap/config), e-stop flag, heartbeat
                       v
   control task (highest priority, vTaskDelayUntil, task watchdog 2 s)  <- independent of Wi-Fi
     IMU driver (mock | MPU-6050) -> ImuHealth -> imu_to_body -> make_frame -> ObsHistory (3 x 8)
     -> Safety supervisor (state, faults, readiness) -> Policy (float32 | Q8 MLP) -> process_action
     (clip, x CMD_LIMIT, joint clamp, rate limit) -> rad_to_us -> servo driver (mock | LEDC PWM)
     -> telemetry snapshot + RAM recording
```

- `firmware/lib/core`: hardware-independent C++ (contract, policy format and inference, safety, observation,
  actions, timing). Unit-tested on the host.
- `firmware/src`: ESP32 layer (config/NVS, hardware backends, control task, storage, network, console, benchmark).
- `firmware/web/index.html`: dashboard (single file, no external assets, gzipped into the firmware).
- `robot/standup_robot`: `client` (HTTP/WS), `usb` (serial provisioning/recovery), `export` (checkpoint to SPOL),
  `policy_format` (writer + reference inference, mirrors the firmware math), `compare` (robot vs sim
  trajectories), `cli` (`standup` command).

## Safety model

- Boots DISARMED, always. Servo GPIOs stay high-impedance until armed; nothing is driven during boot.
- States: DISARMED -> ARMED_HOLD (two-step arm with a 5 s nonce) -> RUNNING (start) -> back via stop/disarm.
  CALIB is a separate armed state for jogging raw pulses inside a narrow window.
  SHADOW (from DISARMED) runs the whole pipeline without ever attaching servo outputs. A derived `mode`
  (DISARMED, SENSOR_CALIBRATION, SERVO_CALIBRATION, SHADOW_INFERENCE, ARMED, SELF_RIGHTING, STANDING,
  FAULT) is reported alongside `state`; see OPERATIONS.md.
- Physical arming requires all of: physical servo backend with both pins set, a physical IMU (a mock IMU can
  never drive PWM; enforced in config validation and again at boot), IMU healthy and calibrated, both servos
  calibrated (neutral, us/rad, limits, rate), and the hardware checklist acknowledged. RUNNING on physical
  servos also requires a policy whose SHA-256 the operator marked validated.
- Latched faults (each disarms immediately): IMU (missing/stale/frozen/read errors), OBS (non-finite or
  implausible), DEADLINE (N consecutive overruns), COMM (heartbeat lost while armed; configurable
  disarm/hold/ignore), TILT (optional), RESET (previous reset was panic/watchdog/brownout), POLICY (non-finite
  output), CONFIG, ESTOP, SELFRIGHT (repeated failed self-righting attempts), PULSE (pulse width outside
  calibrated/absolute range), SLEW (target jump beyond the rate limit). Clearing is refused while the cause
  persists. `fault_response` = limp (default, detach) or hold (freeze last pulses); neither is a hardware stop.
- OTA, policy upload, config changes and flash writes are refused while armed.
- The Wi-Fi DISARM and the comm-loss watchdog are **software** stops over a wireless link. They are not a
  guaranteed physical safety mechanism. Keep a physical servo-power cutoff.

## Status matrix

Legend: **HW** = verified on the physical ESP32-C3 (mock IMU/servo backends where noted),
**HOST** = tested on the Mac with the same C++ core, **MOCK** = exercised on the chip with mock hardware,
**PENDING** = implemented, awaiting physical assembly.

| Function | Status | Evidence |
|---|---|---|
| Board identification, flash backup | HW | esptool: ESP32-C3 rev0.4, 4 MB XMC; backup SHA-256 3501df7e... |
| USB flashing, USB console, provisioning | HW | `standup_robot.usb`; Wi-Fi provisioned over USB with a no-echo prompt |
| Wi-Fi STA, persistent creds, auto-reconnect logic | HW (connect, persistence across reboots); reconnect after AP loss not yet forced | `net` status, many reboots |
| Fallback AP | HW (comes up without creds) | `standup-XXXX` at 192.168.4.1 |
| mDNS `standup.local` | HW | macOS resolver -> robot LAN address |
| HTTP OTA (token + MD5) | HW | app0 -> app1 -> app0 updates, version reported per slot |
| ArduinoOTA (espota, PBKDF2 auth) | HW | `pio run -e c3_ota -t upload` |
| Firmware rollback (boot other slot) | HW | app0 -> app1 with previous version |
| OTA refused while armed | MOCK | hil `test_ota_and_config_refused_while_armed` |
| Firmware version reporting (both slots) | HW | strong `esp_app_desc` |
| Dashboard + WebSocket telemetry | HW (rendered in headless Chrome against the robot while running in mock mode; WS used by all HIL tests) | readiness, SIM banner, live plots, versions, unavailable fields marked |
| Policy upload, integrity, contract checks, self-test, rollback | MOCK + HOST | hil `test_policy_upload_rollback_and_rejection`, pytest |
| Python vs embedded numerical agreement | HOST (float <1e-5, Q8 <1e-4) + on-chip self-test (<1e-4) | pytest, on-device `selftest_max_err` |
| Export from training checkpoint | HOST (GPU workstation, torch 2.11): float max err 2.4e-5 vs PyTorch | `robot/scripts/check_export_vs_torch.py` |
| Obs -> inference -> action pipeline | MOCK + HOST | hil `test_start_requires_arm_and_runs_pipeline` |
| Invalid observation / IMU failure detection | MOCK | nan->OBS, saturate->OBS, dropout->IMU, freeze->IMU |
| Comm-loss watchdog | MOCK | disarms in < 2.5 s at 1 s timeout |
| Deadline monitor | MOCK | injected overrun -> DEADLINE |
| Task watchdog + reboot recovery | MOCK | injected hang -> TASK_WDT reboot -> DISARMED, RESET latched, policy reloaded |
| Emergency disarm (HTTP, WS, serial) | MOCK | `test_websocket_estop`, `test_auth_required_but_disarm_is_open` |
| Recording + log download (bin/csv) | MOCK | `test_recording_and_logs` |
| Inference benchmark, loop jitter, RAM, flash, 25/50/100 Hz stress | HW | PERFORMANCE.md |
| MPU-6050 driver, IMU calibration on real sensor | PENDING | driver written, never run on a sensor |
| PWM servo output, servo calibration, jog | PENDING | LEDC code written; no servo connected; mock only |
| Servo position feedback | not available | hobby servos; reported as unavailable |
| Servo rail voltage sense | PENDING (optional pin) | reported unavailable |
| Physical safety behaviour (pulses stop, servo limp/hold) | PENDING | checklist section 3 |
| Trained policy on robot | PENDING | no trained checkpoint existed at the time of writing |
