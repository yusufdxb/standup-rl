# Wiring and GPIO template. ALL ASSIGNMENTS PENDING PHYSICAL VERIFICATION

Board identified over USB: **ESP32-C3 (QFN32) rev v0.4, 4 MB embedded flash (XMC), USB-Serial/JTAG,
MAC redacted** (likely an ESP32-C3FH4 module or board; the exact carrier board and its pinout
were not visible to software). Firmware ships with **every GPIO unassigned (-1)**. Nothing is driven
until you set pins in the config and reboot.

## Pin constraints on this chip (from the ESP32-C3 datasheet, enforced by the config validator)

| GPIO | Use | Notes |
|---|---|---|
| 11-17 | in-package flash / VDD_SPI | **rejected by firmware** |
| 18, 19 | USB D-/D+ | **rejected**: USB recovery and console path |
| 2, 8, 9 | strapping pins | usable after boot, but external pulls can change boot mode; avoid for servo PWM |
| 20, 21 | UART0 RX/TX | free (console runs on USB) |
| 0, 1, 3, 4, 5, 6, 7, 10 | general purpose | candidates |

## Proposed allocation (fill in after checking your board's silkscreen)

The owner's proposal (lower servo GPIO4, upper servo GPIO3, SDA GPIO6, SCL GPIO7) passes the firmware's pin
validator and avoids the strapping (2, 8, 9), flash (11-17) and USB (18, 19) pins. GPIO4-7 double as JTAG
pins, which is harmless while debugging over USB-JTAG. The firmware defaults stay at -1 (unassigned): these
values are entered only after the board check in docs/HARDWARE_QUALIFICATION.md stage A. The earlier example
values in this file (SDA 4, SCL 5, servos 6/7) were placeholders and are replaced by the owner's proposal.

| Signal | Config key | Candidate | Verified? |
|---|---|---|---|
| MPU-6050 SDA | `i2c_sda` | GPIO6 (owner proposal 2026-12-05) | [ ] |
| MPU-6050 SCL | `i2c_scl` | GPIO7 (owner proposal) | [ ] |
| MPU-6050 AD0 -> GND (addr 0x68) | `imu_addr` | 0x68 | [ ] |
| Servo lower (j_lower) signal | `servo[0].pin` | GPIO4 (owner proposal) | [ ] |
| Servo upper (j_upper) signal | `servo[1].pin` | GPIO3 (owner proposal) | [ ] |
| Servo rail voltage sense (optional, divider) | `servo_vsense_pin` | ADC GPIO 0-4 | [ ] |

## Power (external servo distribution)

- Servos on their own supply (rated for both servos' stall current). **Do not power servos from the
  ESP32 3V3 or USB 5V.**
- Common ground between servo supply, ESP32 and IMU.
- 10 kOhm pull-down on each servo signal line, so servos see no pulses while the ESP32 resets or its pins
  float (the firmware keeps the pins high-impedance until armed).
- A physical servo-power switch within reach. The Wi-Fi disarm is a software stop only.
- Bulk capacitor on the servo rail near the servos to reduce brownout resets. A brownout reset latches
  the RESET fault, and the robot stays disarmed until it is cleared.

## Config snippet (after verification)

```json
{"imu_backend":"mpu6050","i2c_sda":6,"i2c_scl":7,"servo_backend":"pwm",
 "servo":[{"pin":4},{"pin":3}]}
```
