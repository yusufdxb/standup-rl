> Historical development report (dated 2026-12-05); written before the physical validation. Current results: [CAMPAIGN_RESULTS.md](CAMPAIGN_RESULTS.md) and the [README](../README.md).

# Standup C3 R3d: parameter provenance and assumptions

Status: **simulation only. No hardware validation has been performed.** Every number below is tagged.

- **MEASURED**: given by the owner from weighing or the datasheet.
- **CAD**: derived from the supplied STL/3MF geometry, which was registered to better than 0.0001 mm (source README).
- **DERIVED**: arithmetic on MEASURED values.
- **ASSUMED**: a provisional engineering estimate that needs hardware calibration (see `CALIBRATION_CHECKLIST.md`).

## Kinematics (CAD)
| Item | Value | Tag |
|---|---|---|
| Chassis (body + lid) envelope | 72 x 52 x 67.5 mm | CAD |
| Lower hinge (chassis to mid link) | axis +X, at (-19.2, 0, 54.1) mm in the chassis frame | CAD (coaxial shells, residual < 0.00001 mm) |
| Upper hinge (mid link to arm) | axis +Y, at (17.4, -17.4, 45.0) mm in the mid-link frame | CAD |
| Joint zero | CAD reference pose (arm vertical) | CAD |
| Servo neutral (1500 us) is at joint zero | yes | **ASSUMED** |
| Servo command span | +-90 deg about neutral (180 deg servo) | **ASSUMED** |
| Hard stop | +-100 deg | **ASSUMED** |
| Command sign | +cmd = +joint rotation about the axes above | **ASSUMED** (check per servo) |
| Self-collision-free range | lower -108..+104 deg, upper -146..+144 deg; the full +-90 x +-90 command grid is free | CAD (40 CoACD hulls + servo boxes) |

## Mass budget (total 100.7 g)
CAD shows the **upper servo case is bolted to the middle link**, in the `mid_link_hardware` shell next to the arm, with its output horn on the arm side. The owner's weighing groups are therefore split by rigid body:

| Rigid body | Component | g | Tag |
|---|---|---|---|
| chassis 72.6 g | body print ("empty base") | 29.0 | MEASURED |
| | lid print = 26 g (lid + lower servo) - 13.4 g servo | 12.6 | DERIVED |
| | lower servo case + flange (at CAD shell position) | 13.0 | DATASHEET-class 13.4 g total, case/horn split ASSUMED |
| | USB module + MPU6050 + ESP32 (on PCB top) | 6.0 | MEASURED mass, ASSUMED placement |
| | PCB (CAD PCB shell) | 6.0 | ASSUMED split of the provisional 12 g |
| | wires + fasteners (uniform over interior) | 6.0 | ASSUMED split of the provisional 12 g |
| mid_link 18.1 g | R3d mid link print | 4.7 | MEASURED (approx.) |
| | upper servo case + flange | 13.0 | DATASHEET-class, ASSUMED split |
| | lower servo horn | 0.4 | ASSUMED |
| arm 10.0 g | arm print = 23 g (arm + upper servo) - 13.4 g | 9.6 | DERIVED |
| | upper servo horn | 0.4 | ASSUMED |

- Printed parts have uniform density within each part, scaled to the measured mass. The implied fill relative to solid PLA is body 95%, lid 83%, link 72% and arm 81%.
- Servo cases are uniform boxes at the CAD hardware-shell pose.
- Inertia per body is the parallel-axis sum of its components (`model/rl/mass_properties.json`).
- Assembly COM at the reference pose is (-1.2, -1.8, 46.6) mm in the chassis frame.

## Servo model (Miuzei MS60, MG90S class) at 50 Hz commands and 500 Hz physics
- **Torque law**, evaluated every physics step: tau = clip(tau_pk * clip(Kp * (e - deadband), -1, 1) - (tau_pk / w0) * qdot, -tau_pk, +tau_pk).
  - This is a linear torque-speed line with |tau| <= peak.
  - The back-EMF slope is joint damping, integrated implicitly.

| Parameter | Nominal | Robust DR | Tag |
|---|---|---|---|
| Peak torque at 5 V | 0.17 N m | 0.12-0.19 | ASSUMED (owner provisional; 0.196 N m at 6 V is datasheet) |
| No-load speed | 550 deg/s | 400-600 | ASSUMED (owner estimate) |
| Command latency | 20 ms | 10-40 ms | ASSUMED |
| Duty gain Kp | 7.2 /rad (full duty at ~8 deg error) | 4-12 | ASSUMED |
| Deadband + backlash proxy | 0.5 deg | 0-1.5 deg | ASSUMED |
| Reflected armature | 3e-5 kg m^2 | 1.5e-5 to 8e-5 | ASSUMED |
| Gear Coulomb friction | 0.004 N m | 0.001-0.01 | ASSUMED |

## Contact, sensors, environment
| Item | Nominal | Robust DR | Tag |
|---|---|---|---|
| Floor friction (PLA on surface) | 0.6 | 0.3-1.0 | ASSUMED |
| Contact solref | 0.01 s, damping ratio 1 | not randomized | ASSUMED |
| IMU position | (0, 0, 11.5) mm on the PCB | - | ASSUMED |
| IMU axes | aligned with the chassis frame | misalignment 0-3 deg | ASSUMED |
| Accelerometer range / noise / bias | +-4 g / 0.03 m/s^2 / 0 | 0.01-0.08 / 0-0.3 m/s^2 | ASSUMED |
| Gyro range / noise / bias | +-1000 deg/s / 0.02 rad/s / 0 | 0.005-0.05 / 0-0.05 rad/s | ASSUMED |
| Observation delay | 0 | 0-1 control step | ASSUMED |
| Pushes | none | <= 0.25 N for 0.1 s, p = 0.01 per step | ASSUMED |
| Total mass | 100.7 g | 90-115 g, component-wise | owner spec |

## Simulation-model differences
- **GPU training model**: one convex hull per rigid part, plus the upper-servo boxes. Arm-chassis self-contact is on. Contacts between adjacent bodies are filtered, which the sweep shows is safe within +-100 deg.
- **CPU reference / evaluation model**: 40 CoACD hulls plus servo boxes, with **all** body pairs colliding (parent filter disabled; no pair touches at the CAD pose).
- **Not updated when masses are randomized**: `body_invweight0` / `dof_invweight0`. These only affect constraint-softness scaling.
- **Contact model**: MuJoCo soft contact. PLA impact restitution is not modeled.
