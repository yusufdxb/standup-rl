# Build the robot

Status of this guide: the robot was built once, by its designer. Items marked **NOT RECORDED** were not
recorded in the repository and must be supplied before the hardware can be rebuilt exactly. Nothing here has
been checked by an independent rebuild (see [REPRODUCIBILITY_CHECK](REPRODUCIBILITY_CHECK.md)).

## Bill of materials

Prices are approximate (USD, late 2026, single-unit retail) and vary by seller. Purchasing links are search
or vendor pages, not endorsements; part quality of generic servos and boards varies between sellers.

| # | Part | Qty | Specification (what the design relies on) | Source used | Purchasing reference | Est. cost |
|---|---|---|---|---|---|---|
| 1 | ESP32-C3 development board | 1 | ESP32-C3 (QFN32, rev 0.4 used) with **4 MB embedded flash and native USB-Serial/JTAG on a USB connector**; GPIO3, 4, 6, 7 broken out; 5 V input | **ESP32-C3 SuperMini** according to the owner's PCB layout diagram (visible in `assets/photos/02`; over USB the chip identifies as "ESP32-C3, 4 MB embedded flash, USB-Serial/JTAG", consistent with a SuperMini) | ESP32-C3 SuperMini, about 22.5 x 18 mm, USB-C (generic, many sellers). Alternative with the same chip features (untested here): [Seeed XIAO ESP32C3](https://www.seeedstudio.com/Seeed-XIAO-ESP32C3-p-5431.html), which has a different pinout. Espressif ESP32-C3-DevKitM-1 uses a USB-UART bridge on its connector, not native USB | 3 to 6 |
| 2 | Metal-gear micro servo, MG90S class | 2 | 180 deg, 50 Hz PWM, about 500 to 2500 us usable; stall torque about 0.2 N m at 6 V (datasheet class); 13.4 g | Recorded as "Miuzei MS60, MG90S class" (the "MS60" model name could not be confirmed on the vendor's listings) | [Miuzei MG90S packs](https://www.amazon.com/s?k=miuzei+mg90s) | 10 to 15 per 4 to 6 pack |
| 3 | MPU-6050 IMU breakout | 1 | 3.3 V I2C, address 0x68 (AD0 low) | GY-521-style blue breakout (photo 2); exact product **NOT RECORDED** | [GY-521 MPU-6050](https://www.amazon.com/s?k=GY-521+MPU-6050) | 2 to 5 |
| 4 | Prototyping PCB (perfboard) | 1 | Double-sided, trimmed to fit inside the chassis (photo 1; outer chassis envelope 72 x 52 mm) | hand-soldered | [5 x 7 cm perfboard](https://www.amazon.com/s?k=5x7cm+perfboard) | 1 (5 to 10 per pack) |
| 5 | USB-C power input module | 1 | USB-C receptacle breakout (red board, photo 2); its VBUS and GND feed the 5 V and ground rails | exact product **NOT RECORDED** | generic USB-C breakout board | 1 to 3 |
| 6 | Flexible USB-C cable | 1 | **Soft, flexible (for example silicone-jacketed) cable**, rated for 3 A. A stiff cable prevented standing (see below) | Model and length **NOT RECORDED** | [silicone USB-C cable](https://www.amazon.com/s?k=silicone+usb-c+cable) | 6 to 10 |
| 7 | 5 V 3 A USB-C power supply | 1 | Regulated 5 V, at least 3 A; powers the ESP32-C3 and both servos | Model **NOT RECORDED** | [5 V 3 A USB-C supply](https://www.amazon.com/s?k=5V+3A+USB-C+charger) | 8 to 15 |
| 8 | PLA filament | about 57 g | Printed parts: body, lid, middle link, arm | Generic PLA profile, black (print project); brand not recorded | any 1.75 mm PLA | 2 (of a 15 to 25 spool) |
| 9 | Hook-up wire, pin headers, solder | as needed | servo leads can be shortened; I2C wires to the IMU | | | 2 |
| 10 | Fasteners | **NOT RECORDED** (sizes and counts) | screws for the printed parts and servo cases; servo horns and horn screws come with the servos | | | 1 |

Estimated total: about 35 to 60 USD for one robot, excluding tools and the printer.

Recommended (not fitted on the demonstrated robot as far as the records show; see [ELECTRONICS](ELECTRONICS.md)):
10 kOhm pull-down resistors on both servo signal lines, a bulk capacitor (for example 470 to 1000 uF, 6.3 V or
higher) across the 5 V rail near the servos, and an in-line power switch.

## Unconfirmed specifications

These items were not recorded for the demonstrated robot. The table gives only what the evidence shows; no value
is assumed.

| Item | What is known | Evidence | Status |
|---|---|---|---|
| Fasteners (sizes, lengths, counts) | screws hold the lid, the servo cases, the middle link and the arm | owner build | unconfirmed |
| USB-C breakout model | a red USB-C receptacle breakout whose VBUS and GND feed the 5 V and ground rails | photos 2 and 3, `assets/wiring/` | unconfirmed |
| MPU-6050 board variant | a blue breakout of the GY-521 style; I2C address 0x68 | photo 2; `imu_addr` 104 in the live configuration | unconfirmed |
| Servo vendor | MG90S-class metal-gear micro servos, recorded in the design notes as "Miuzei MS60, MG90S class" | `docs/ASSUMPTIONS.md` | unconfirmed (the "MS60" model name could not be found in the vendor's listings) |
| USB-C cable | a flexible USB-C cable was used for all reported results; a stiffer one failed | cable series in `docs/EXPERIMENTS.md` | product and length unconfirmed |
| 5 V supply rating | "5 V 3 A" as stated by the builder | builder statement only; no label photo or measurement | unconfirmed |
| Print file is the exact printed revision | `hardware/print/standup_c3_r3d_all_parts.stl` comes from the latest print project in the builder's files; its sliced weight is 56.71 g, and the printed parts weighed on 2026-12-05 total about 55.9 g (29.0 + 12.6 + 4.7 + 9.6 g); the weighing predates the file date, so it may refer to an earlier print of the same parts | print project metadata, `docs/ASSUMPTIONS.md` | unconfirmed (weights consistent) |

## Printed parts

| Part | Plate position in the print STL | Weighed printed mass | Implied fill vs solid PLA |
|---|---|---|---|
| Body (base) | back left | 29.0 g | about 95% |
| Lid (carries the lower servo) | centre left | 12.6 g (26 g with lower servo) | about 83% |
| Middle link, revision R3d | front left (supports) | about 4.7 g | about 72% |
| Arm | right | 9.6 g (23 g with upper servo) | about 81% |

Masses are from `docs/ASSUMPTIONS.md` (owner weighing). All four parts are in one file,
`hardware/print/standup_c3_r3d_all_parts.stl`, in millimeters, print orientation and plate layout ([hardware/README.md](../hardware/README.md)). The meshes in
`model/source_r3d/meshes/` are the same parts for simulation (meters, body frames); do not print those.

**Print settings** (from the owner's print project; see [hardware/README.md](../hardware/README.md) for the full list):
Bambu Lab X2D, 0.4 mm nozzle, Generic PLA, "0.16mm Standard @BBL X2D" with 5 walls, 25% gyroid infill, top/bottom
6/4 layers, first layer 0.2 mm, supports on the build plate for the middle link only, no prime tower. Slicer
estimate 56.71 g and 2 h 40 min for all four parts. The owner has not confirmed that this exact project printed the
demonstrated parts; it is the latest print project in the owner's files and its weight matches the weighed parts.
The screenshots in `assets/slicer/` show an older two-colour project reopened with default settings and are kept
only as evidence of the printer and nozzle.

On other printers: PLA, 0.4 mm nozzle, 0.16 mm layers, 5 walls, 25% gyroid; then compare part masses with the table
above (the policy was trained for 90 to 115 g total robot mass; the built robot weighs 101 g).

## Assembly

The owner's photographs, in build order (`assets/photos/`, original files):

| | |
|---|---|
| ![](../assets/photos/01-perfboard-chassis-fit.webp) | **1. Perfboard test fit.** A double-sided prototyping board is trimmed and test-fitted inside the printed chassis body (lid off), before soldering. The modules (ESP32-C3 SuperMini, MPU-6050 breakout, red USB-C power breakout) and header pins are next to it. |
| ![](../assets/photos/02-electronics-board-assembly.webp) | **2. Electronics board.** Soldered board under a magnifier: ESP32-C3 SuperMini with its own USB-C port (top left), MPU-6050 breakout (lower left, flat and square to the board edges), USB-C power breakout at the board edge (right), facing outward. Wiring per [ELECTRONICS](ELECTRONICS.md). |
| ![](../assets/photos/03-powered-electronics-in-chassis.webp) | **3. Powered board in the chassis.** The board is installed in the body and powered through the USB-C breakout (module LEDs lit); the two MG90S servo leads (brown G, red 5V, orange SIG) are routed out of the chassis. Test the electronics at this stage, servos not yet mounted. |

Step by step (steps reconstructed from the CAD, the mass budget, the commissioning tools and the photographs):

1. **Print** the four parts and weigh them (table above).
2. **Fit the perfboard** in the body and trim it (photo 1). The USB-C breakout sits at the board edge so that
   its socket faces outward through the chassis wall.
3. **Solder the board** (photo 2) per [ELECTRONICS](ELECTRONICS.md): ESP32-C3 SuperMini, MPU-6050 breakout
   (flat, edges square to the board), USB-C breakout, 3-pin headers (G, 5V, SIG) for the two servos. Solder the
   USB-C breakout firmly: an intermittent power connection is the suspected cause of the resets in the
   validation campaign.
4. **Flash and test the electronics** ([FIRMWARE](FIRMWARE.md)) with the board in the chassis and powered
   through the USB-C breakout (photo 3): USB console, IMU reading, network, dashboard. Servos unplugged or not
   yet mounted. The mass model places the IMU 11.5 mm above the chassis floor.
5. **Mount the lower servo** on the chassis top/lid with its output shaft on the lower hinge axis, and the
   **upper servo case on the middle link**, output horn toward the arm side.
6. **Center both servos before fitting horns.** Run `robot/scripts/servo_commission.py center lower` (then
   `upper`) with only that servo plugged in: the tool holds the neutral pulse while you fit the horn so the joint
   is at the CAD zero pose (middle link straight up from the chassis; arm straight up along the middle link),
   then trims and saves `neutral_us`.
7. **Attach the middle link** to the lower horn and **the arm** to the upper horn. With power off,
   swing both joints by hand through their travel: nothing may touch, and the servo leads must not be pinched.
8. **Close the chassis**, route the cables, connect the flexible USB-C cable, and weigh the robot (101 g as
   built).

Fastener sizes and counts are not recorded for this revision. The owner's notes for the earlier R2 design (same
body envelope) specify four M2 screws, 6 to 8 mm, into 1.75 mm pilot holes for the lid; this is unconfirmed for R3.
Use the horn screws supplied with the servos.

**Mirror note.** The demonstrated robot was assembled as the mirror image of the CAD in y (arm and upper horn
on the opposite side). This does not need to be copied or corrected: the firmware axis map handles either
build, but the map must match your build. Determine it with `robot/scripts/imu_calib.py` (see
[FIRMWARE](FIRMWARE.md#calibration)).

## Power and the USB-C cable

Tested arrangement: **one 5 V 3 A USB-C supply, one flexible USB-C cable to the robot, shared by the
ESP32-C3 and both servos.** The robot is tethered for all reported results; battery operation was not tested.

The cable is part of the mechanics. In the early trials a stiff USB-C cable held the robot about 25 deg short
of upright: with the stiff cable unsupported, trial U2 stalled at a median 24.4 deg tilt and latched the
SELFRIGHT fault; with the cable supported by hand (S1, S2) or replaced by a flexible cable (F1 to F5) the robot
stood every time ([EXPERIMENTS](EXPERIMENTS.md#cable-isolation-series), `docs/figures/fig3_cable_isolation.png`).
Use the most flexible cable you can find, let it leave the chassis without a tight bend, and keep it slack
behind the robot.

Peak current of both servos stalling together was not measured. MG90S-class servos draw on the order of
0.7 A each at stall; a 3 A supply leaves margin for the ESP32-C3. If the ESP32 resets during fast motion
(the firmware then latches the RESET fault), suspect supply sag and add bulk capacitance.

## Renders and hardware summary

<p align="center">
<img src="media/cad/teaser_render_standing.png" alt="CAD render, assembled" width="32%">
<img src="media/cad/teaser_render_assembly.png" alt="CAD render, electronics in the chassis" width="32%">
<img src="media/cad/teaser_render_exploded.png" alt="CAD render, exploded view" width="32%">
</p>
<p align="center"><sub><i>Rendered stills from the teaser: assembled robot, electronics in the chassis, exploded view.</i></sub></p>

<p align="center">
<img src="media/hero.png" alt="standup-rl robot" width="49%">
<img src="../assets/photos/02-electronics-board-assembly.webp" alt="Electronics board" width="49%">
</p>
<p align="center"><sub><i>Right: the hand-soldered perfboard with the ESP32-C3 SuperMini (top left), MPU-6050 (lower left) and USB-C power breakout (right edge), unedited photograph. Build photographs: <a href="BUILD.md#assembly">BUILD</a>.</i></sub></p>

- **Parts:** four PLA parts (one print-ready STL in [hardware/](../hardware/README.md)), two MG90S-class servos,
  an ESP32-C3 SuperMini, an MPU-6050 breakout, a USB-C power breakout on a perfboard. Bill of materials, assembly
  photographs and unconfirmed specifications: [BUILD](BUILD.md).
- **Wiring:** lower servo GPIO4, upper servo GPIO3, MPU-6050 on I2C (SDA GPIO6, SCL GPIO7, 0x68, 3.3 V). Servos and
  ESP32-C3 share a 5 V rail fed through the USB-C breakout. Schematic and perfboard drawings:
  [ELECTRONICS](ELECTRONICS.md).
- **Power:** tethered to a 5 V 3 A USB-C supply. A flexible cable is required: a stiff one held the robot about
  25 deg short of upright.
- **Control:** 50 Hz loop on the ESP32-C3: IMU, observation history (3 frames x 8), MLP, clamped and rate-limited
  joint targets, PWM. A supervisor detects falls and standing, returns the joints to neutral while standing and
  latches faults.
- **Assembly mirror:** the built robot is the mirror image (in y) of the CAD, handled by an improper IMU axis map in
  firmware ([FIRMWARE](FIRMWARE.md#assembly-mirror)).
