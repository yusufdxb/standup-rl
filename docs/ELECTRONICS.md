# Electronics

Legend: **VERIFIED** = confirmed on the built robot by the firmware, its configuration or recorded
measurements. **AS DRAWN** = shown in the owner's perfboard drawings (`assets/wiring/`) and consistent with the photographs,
not electrically measured.
**NOT FITTED** = absent from the drawings and photographs.

## Signal and power map

| Net | From | To | Status |
|---|---|---|---|
| Lower servo signal (joint j_lower, servo[0]) | ESP32-C3 GPIO4 (LEDC PWM, 50 Hz) | lower servo signal | VERIFIED (live config, servo calibration record `docs/measurements/servo_lower_cal_20261210.json`) |
| Upper servo signal (j_upper, servo[1]) | ESP32-C3 GPIO3 | upper servo signal | VERIFIED (live config, `servo_upper_cal_20261210.json`) |
| I2C SDA | ESP32-C3 GPIO6 | MPU-6050 SDA | VERIFIED (live config; IMU reads on every trial) |
| I2C SCL | ESP32-C3 GPIO7 | MPU-6050 SCL | VERIFIED (live config, 400 kHz) |
| MPU-6050 address select | AD0 | GND (address 0x68) | VERIFIED (`imu_addr` 104 = 0x68 in the live config) |
| MPU-6050 supply | ESP32-C3 3V3 pin | MPU-6050 VCC | AS DRAWN (owner perfboard drawing) and photographed |
| 5 V rail | USB-C breakout VBUS | ESP32-C3 SuperMini 5V pin, both servo headers (5V) | AS DRAWN and photographed; one 5 V 3 A supply |
| Ground | ground rail | USB-C breakout, ESP32-C3, MPU-6050, both servos | AS DRAWN |
| Servo signal pull-downs (10 kOhm) | servo signal | GND | NOT FITTED (absent from the drawings; recommended in `docs/robot/WIRING_TEMPLATE.md`) |
| Bulk capacitor on the 5 V rail | 5 V | GND | NOT FITTED (absent from the drawings; recommended) |
| Power switch | in the 5 V path | | NOT FITTED; power is removed by unplugging the USB-C cable |
| Servo rail voltage sense | optional divider to an ADC pin | | not fitted (`servo_vsense_pin` = -1) |

In the owner's perfboard drawings the 5 V enters the ESP32-C3 SuperMini on its 5V pin from the rail.
No protection diode or fuse appears in the drawings. The board's own USB-C port remains on the SuperMini (photo 2). Firmware flashing and the USB console use the board's native
USB-Serial/JTAG port (GPIO18/19); over-the-air updates work without it. Avoid connecting the board's USB port
and the rail supply at the same time unless you know the board isolates them.

## Schematic

![Schematic](../assets/wiring/schematic.svg)

`assets/wiring/schematic.svg`, drawn for this release from the owner's perfboard drawings and checked against
the validated configuration (`releases/v1.0-continuous-recovery/robot_config_live.json`).

| From | To | Config key |
|---|---|---|
| USB-C breakout VBUS | 5 V rail | |
| USB-C breakout GND | ground rail | |
| 5 V rail, ground rail | ESP32-C3 SuperMini 5V, GND | |
| 5 V rail, ground rail | lower servo 5V (red), G (brown) | |
| 5 V rail, ground rail | upper servo 5V (red), G (brown) | |
| ESP32-C3 IO4 | lower servo SIG (orange) | `servo[0].pin` = 4 |
| ESP32-C3 IO3 | upper servo SIG (orange) | `servo[1].pin` = 3 |
| ESP32-C3 3V3 | MPU-6050 VCC | |
| ground rail | MPU-6050 GND | |
| ESP32-C3 IO6 | MPU-6050 SDA | `i2c_sda` = 6 |
| ESP32-C3 IO7 | MPU-6050 SCL | `i2c_scl` = 7 |
| (breakout default, AD0 low) | MPU-6050 address 0x68 | `imu_addr` = 104 |

Power: the servos and the ESP32-C3 share the 5 V rail fed by the USB-C breakout from one 5 V 3 A supply over a
flexible USB-C cable; the MPU-6050 runs from the ESP32-C3's 3.3 V regulator. There is no separate servo supply,
no power switch and no supply-voltage sensing on the demonstrated robot.

## Pin constraints (ESP32-C3)

The firmware's config validator rejects GPIO11 to 17 (in-package flash) and GPIO18/19 (USB). GPIO2, 8 and 9 are
strapping pins (avoid them for servo PWM; GPIO9 is the BOOT button). GPIO3 to 7 are also JTAG pins, which is
harmless while debugging over USB-JTAG. Firmware defaults leave every pin unassigned (-1): nothing is driven
until you set the pins in the configuration ([FIRMWARE](FIRMWARE.md#configuration)).

## Perfboard layout and soldering

The owner's perfboard drawings (`assets/wiring/`) match the validated pin assignment above.

| Component side (USB-C facing outward) | Solder side (mirrored left to right) |
|---|---|
| ![Component side](../assets/wiring/perfboard_component_side.png) | ![Solder side](../assets/wiring/perfboard_solder_side.png) |

The built board is shown in `assets/photos/02-electronics-board-assembly.webp` and, installed and powered, in
`03-powered-electronics-in-chassis.webp` (see [BUILD](BUILD.md#assembly)). Soldering notes:

1. Trim the double-sided perfboard to fit the chassis body (photo 1) before soldering.
2. Place the ESP32-C3 SuperMini, the MPU-6050 breakout and the USB-C breakout as in the component-side drawing;
   the USB-C breakout goes at the board edge facing outward so its socket is reachable through the chassis wall.
3. Run the 5 V rail and the ground rail as drawn (solder side drawing), then the four signal wires (IO3, IO4,
   IO6, IO7) and the 3V3 wire to the MPU-6050.
4. Fit 3-pin headers (G, 5V, SIG) for the servos so each servo can be unplugged on its own (commissioning is
   done one servo at a time).
5. Mount the MPU-6050 flat and square to the board edges. Rotations by multiples of 90 deg are calibrated into
   the axis map; small tilts up to 3 deg are covered by training randomization. The mass model assumes the IMU
   at (0, 0, 11.5) mm in the chassis frame.
6. Solder the USB-C breakout firmly and strain-relieve the cable: an intermittent USB-C power connection is the
   suspected cause of the resets seen in the validation campaign ([CAMPAIGN_RESULTS](CAMPAIGN_RESULTS.md)).
7. Before connecting servos, check with a meter: no short between 5 V and ground; 3.3 V present at the
   MPU-6050.

Recommended but not fitted on the demonstrated robot: 10 kOhm pull-downs on the servo signal lines, a bulk
capacitor across the 5 V rail near the servos, an in-line power switch. A KiCad schematic and board file do
not exist; the drawings and the schematic above are the reference.
