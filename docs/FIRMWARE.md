# Firmware

ESP32-C3 firmware in `firmware/` (PlatformIO). The hardware-independent core (`firmware/lib/core`: observation,
policy format and inference, actions, safety, timing) is unit-tested on the host; `firmware/src` holds the
ESP32 layer (configuration in NVS, IMU and servo drivers, control task, storage, Wi-Fi, console). Detailed
reference: [docs/robot/OPERATIONS.md](robot/OPERATIONS.md) (all operating modes and APIs),
[INTERFACE](robot/INTERFACE.md) (observation/action contract), [POLICY_FORMAT](robot/POLICY_FORMAT.md) (SPOL),
[PERFORMANCE](robot/PERFORMANCE.md) (timing, memory).

## Toolchain (pinned)

| Item | Version | Where pinned |
|---|---|---|
| PlatformIO Core | 6.2.0 | install with `uv tool install platformio==6.2.0` |
| Platform | pioarduino platform-espressif32 55.03.313 (Arduino-ESP32 3.3.13 on ESP-IDF 5.5.6) | `firmware/platformio.ini` (release zip URL) |
| Board definition | `esp32-c3-devkitm-1`, 4 MB flash, DIO, custom `partitions.csv` | `platformio.ini` |
| ArduinoJson | 7.2.1 | `lib_deps` |
| WebSockets (links2004) | 2.6.1 | `lib_deps` |
| Unit tests | Unity, `env:native` (host compiler) | `platformio.ini` |

The pioarduino platform is used because the official espressif32 6.x RISC-V toolchain is x86_64-only on
macOS; pioarduino ships native arm64 toolchains. The board definition is generic: it works for any ESP32-C3
board with 4 MB flash and native USB.

## Build, test, flash

```sh
cd firmware
pio test -e native                 # 34 host unit tests of the core
pio run -e c3                      # build; the first run downloads the platform and toolchains (about 5 GB on macOS arm64, several minutes)
pio run -e c3 -t upload            # flash over USB (add --upload-port /dev/cu.usbmodemXXXX or /dev/ttyACM0 if needed)
pio device monitor                 # USB console, 115200
```

If the app crashes before USB enumerates, hold BOOT (GPIO9) while plugging in USB, then flash. Full reset:
`esptool --port <port> erase-flash`, then flash again.

The firmware version string is `0.1.0+<git describe>` (from `firmware/scripts/prebuild.py`), or the value of
`STANDUP_FW_VERSION`. The firmware sources are unchanged since commit d3eb2bd, which built the demonstrated
binary; a rebuild is functionally the same but not byte-identical (version string and build date are embedded).
The image uses about 90% of the 1.5 MB application slot (`partitions.csv`), so there is little room for
additions without changing the partition table.

### Firmware binaries

| Binary | sha256 | Status |
|---|---|---|
| validated `firmware_0.1.0+d3eb2bd.bin` | `a8e770ed632f024f560ecea85f12ace5b99f4d80baac626220061be0e7260ebd` | ran during session C2 and the campaign (earlier trials: [0.1.0+2e37921](EXPERIMENTS.md#firmware-used)); **not distributed** (it embeds build-machine paths) |
| `releases/v1.0-continuous-recovery/public_rebuild/firmware_0.1.0+d3eb2bd.pub.bin` | `b71131b979062544501849784c65a19567e7dd31c0664c4a96bff08536a11326` | rebuilt from the validated source with path prefix maps (`tools/build_public_firmware.sh`); **not independently hardware-tested** |

Recommended: build from source (above); the source is the validated d3eb2bd tree. To use the public binary, flash
one source build over USB first (bootloader and partition table; a binary alone holds only the application), then:

```sh
robot/.venv/bin/standup ota releases/v1.0-continuous-recovery/public_rebuild/firmware_0.1.0+d3eb2bd.pub.bin
```

It reports version `0.1.0+d3eb2bd.pub`. Writing it to app0 over USB with esptool (`write-flash 0x10000 <bin>`,
then `erase-region 0xe000 0x2000`) is possible but untested here.

## Network and secrets (user-supplied)

No credentials are compiled in or stored in this repository. All are set over USB and stored in the chip's NVS.

```sh
robot/.venv/bin/python -m standup_robot.usb provision-wifi --ssid <2.4 GHz SSID>   # password prompted without echo
robot/.venv/bin/python -m standup_robot.usb token --save   # creates the API/OTA token; saved to ~/.config/standup/token (mode 0600)
robot/.venv/bin/python -m standup_robot.usb ap-password    # shows the robot's own access-point password
robot/.venv/bin/python -m standup_robot.usb net            # connection state and address
robot/.venv/bin/python -m standup_robot.usb wifi-clear     # forget the station network
```

Connection modes of the validated firmware (0.1.0+d3eb2bd, `firmware/src/net.cpp`):

- **Station mode:** the robot joins your 2.4 GHz network and announces `standup.local` (mDNS). Use
  `--host standup.local` or its address.
- **Fallback access point:** when the station link has not been up for more than 20 s (including at boot
  without stored credentials), the robot starts a WPA2 access point named `standup-` plus the last four hex
  digits of its MAC, at the ESP32 default address `192.168.4.1`, and serves the dashboard and API there. It
  stops the access point as soon as the station link comes back. Get its password over USB with
  `python -m standup_robot.usb ap-password` (or the serial command `ap`). A client on this access point may set
  Wi-Fi credentials without the token. The access point coming up without credentials was verified on the
  robot; the reported trials all used station mode.

A dedicated direct-to-robot connection mode (selectable access-point operation without a home network) is
**implemented on branch `conn-modes`, not merged and not yet physically verified**. It is not part of the
validated firmware or the release artifacts.

Ports: HTTP 80 (dashboard and API), WebSocket 81 (telemetry and commands), OTA 3232. Read-only views need no
token; commands need the token (paste it once into the dashboard). DISARM never needs the token. Host tools
read the token from `STANDUP_TOKEN` or `~/.config/standup/token`.

## Configuration

Configuration is JSON in NVS (`standup config` to read, `standup set-config '<json>'` to change; refused
while armed). Pins and backends first, then reboot:

```sh
robot/.venv/bin/standup set-config '{"imu_backend":"mpu6050","i2c_sda":6,"i2c_scl":7,"imu_addr":104,"servo_backend":"pwm","servo":[{"pin":4},{"pin":3}]}'
robot/.venv/bin/standup reboot
```

The complete configuration of the demonstrated robot is `releases/v1.0-continuous-recovery/robot_config_live.json`.
Use it as a reference for keys and safe values; the calibration values in it are specific to that robot.
Trial profiles in `robot/profiles/` (joint limits, supervisor timing) are applied and read back by
`robot/scripts/trial.py --profile`.

## Calibration

Order: IMU (no motion), then servos one at a time. Detailed procedures:
[HARDWARE_QUALIFICATION](HARDWARE_QUALIFICATION.md), [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md),
[robot/HARDWARE_INTEGRATION_CHECKLIST](robot/HARDWARE_INTEGRATION_CHECKLIST.md).

1. **IMU** (robot DISARMED, never moves):
   `robot/.venv/bin/python robot/scripts/imu_calib.py --host <host> --save`. Rest the robot still on different
   faces when prompted. The tool fits gyro bias and accelerometer bias, derives the sensor-to-chassis axis
   map from labelled poses, checks gyro signs, writes the result to NVS and verifies it after a reboot.
   Reference result of the demonstrated robot: `docs/measurements/imu_cal_20261210_0021.json`.
2. **Servos**, one at a time with only that servo plugged in:
   `robot/scripts/servo_commission.py check`, then `prepare --apply`, then `center lower` / `center upper`
   (fit the horn at neutral, trim `neutral_us`). Then measure `us_per_rad`, direction and safe travel
   (`min_rad`, `max_rad`) with the CALIB jog mode (pulses clamped to `calib_min_us..calib_max_us`).
   Reference: `docs/measurements/servo_lower_cal_20261210.json`, `servo_upper_cal_20261210.json`.

Demonstrated robot (for comparison only):

| Joint | GPIO | neutral | dir | scale | limits |
|---|---|---|---|---|---|
| lower (servo[0]) | 4 | 1500 us | +1 | 662 us/rad | -1.51 to +1.40 rad |
| upper (servo[1]) | 3 | 1350 us | +1 | 640 us/rad | -1.27 to +1.55 rad |

Both: `max_rate` 20 rad/s, absolute pulse clamp 500 to 2500 us, `hold_rad` 0.

### Assembly mirror

The demonstrated robot is the y-mirror of the CAD (`docs/measurements/assembly_mirror_20261210.json`). Instead
of reassembling or retraining, the firmware maps the IMU into the CAD-equivalent frame with an improper axis
map (determinant -1): `imu.axis_map = [0,-1,0, -1,0,0, 0,0,1]` (row-major, body = M x sensor). Acceleration
maps as M, the gyro as det(M) x M (it is a pseudovector). A host unit test covers this
(`test_imu_improper_axis_map_reflects_gyro_as_pseudovector`). A robot built like the CAD needs a proper map
instead; `imu_calib.py` derives the right one for your build.

## Safe first power-up

1. Servos unplugged. Flash, provision, check `standup status`: DISARMED, no faults, IMU ok.
2. Configure pins, calibrate the IMU. Confirm upright reads about (0, 0, +1) g after the axis map.
3. Plug in one servo at a time for commissioning. Robot lying on a soft mat, power cable within reach.
4. Set `hw_checklist_ack: true` only after reviewing the checklist; arming is refused until then.
5. Deploy the policy, try SHADOW mode (`Robot.shadow()` / dashboard): the full pipeline runs on the real IMU
   and reports the pulses it would send, with servo outputs never attached.
6. Validate the policy hash (`standup validate-policy <sha256>`), then run the first powered trial with
   `trial.py`.

## Arming, running, disarming

- The robot always boots DISARMED; servo pins stay high-impedance until armed. Nothing arms automatically.
- Arming is two-step (a nonce valid for 5 s) and requires: physical IMU and servo backends with pins set, IMU
  healthy and calibrated, both servos calibrated, `hw_checklist_ack`, and for RUNNING on real servos a policy
  whose sha256 the operator marked validated.
- `start` enters RUNNING: the on-board policy controls the joints. `stop` returns to ARMED_HOLD; `disarm`
  (dashboard button, `standup disarm`, WebSocket `estop`, serial `disarm`; no token needed) detaches the PWM.
- Latched faults (IMU, OBS, DEADLINE, COMM, TILT, RESET, POLICY, CONFIG, ESTOP, SELFRIGHT, PULSE, SLEW) disarm
  immediately. `fault_response` `limp` (default) detaches the outputs; `hold` freezes the last pulses.
- **Software stops are not hardware stops.** Unplugging the USB-C cable is the only independent stop.

## Autonomy without a host

Sensing, inference, the action pipeline and the self-righting supervisor (fall detection, attempt counting,
standing latch, neutral return) all run on the ESP32-C3. The host is not in the control loop.

The host is still involved in two ways in the demonstrated configuration:

- **Arming** is a host (or dashboard) command; the robot never arms itself.
- **Comm-loss watchdog:** with `comm_loss_action: "disarm"` and `comm_timeout_ms: 1000` (demonstrated
  configuration) the robot disarms if the host heartbeat stops for 1 s. `trial.py` keeps the heartbeat on one
  WebSocket. To keep running without any host after arming, set `comm_loss_action` to `"ignore"` (or `"hold"`).
  This removes a safety layer; it was not used in the reported trials.

The supervisor parameters (`selfright.*`: `upright_deg` 15, `still_rad_s` 0.5, `standing_hold_s` 1.0,
`attempt_timeout_s`, `max_attempts` 3, `fall_confirm_s`, `neutral_rate`) are in the config and in
`robot/profiles/continuous.json`.
