# Troubleshooting

## The robot gets most of the way up, then stops about 20 to 30 deg short

The USB-C cable is too stiff. This was the main early failure (trial U2: median 24.4 deg tilt, SELFRIGHT
fault). Use a soft, flexible cable, let it leave the chassis without a tight bend and keep it slack. If it
then stands with the cable held up by hand but not without, the cable is still the cause
([EXPERIMENTS](EXPERIMENTS.md#cable-isolation-series)).

## Arming is refused

Check `standup status`: arming needs a physical IMU and servo backend with pins set, IMU healthy and
calibrated, both servos `calibrated: true`, `hw_checklist_ack: true`, no latched faults, and for RUNNING a
policy whose sha256 was validated (`standup validate-policy <sha256>`). Clear faults with
`standup clear-faults` once their cause is gone (clearing is refused while the cause persists).

## RESET fault after power-up or during motion

The previous reset was a brown-out, panic or watchdog (`sys.reset_history` in `/api/status`). During motion
this usually means supply sag: use a 5 V supply rated at least 3 A, a short, adequate cable, and add bulk
capacitance on the servo rail. Then `standup clear-faults`.

## Wrong direction: the robot flails or throws itself further over

Axis map or servo direction does not match the build. Re-run `robot/scripts/imu_calib.py` (upright must read
about (0, 0, +1) g, and each labelled face the expected axis), then check each servo's `dir` with
`servo_commission.py`: positive `q` must rotate the joint positively about its model axis (lower: chassis +X,
upper: middle-link +Y). A mirrored build needs the improper axis map described in
[FIRMWARE](FIRMWARE.md#assembly-mirror). Try SHADOW mode before powering the servos.

## Recovery time looks slow in my own analysis

If you use the firmware `roll`/`pitch`, they lag about 1 s (complementary filter). Use the gravity vector
from `acc` as in `robot/standup_robot/trial_metrics.py` (fig7).

## The robot cannot be found on the network

`python -m standup_robot.usb net` over USB shows the connection state and address. Only 2.4 GHz networks work.
Some networks block mDNS (`standup.local`); use the address instead. Without station credentials or after
20 s without a connection the robot opens its access point `standup-XXXX` at 192.168.4.1
(`python -m standup_robot.usb ap-password`).

## The robot disarms after about 1 s without the host

Expected with `comm_loss_action: "disarm"` and `comm_timeout_ms: 1000`: the host heartbeat stopped (laptop
asleep, Wi-Fi dropout, script ended). Keep `trial.py` running, or see
[FIRMWARE](FIRMWARE.md#autonomy-without-a-host).

## Flashing fails or the USB port does not appear

Hold BOOT (GPIO9) while plugging in USB, then flash. Use a data-capable USB cable for flashing (some
power-only cables have no data lines). On Linux add a udev rule for VID 303a or run with access to
`/dev/ttyACM*`. `pio run -e c3` downloads about 5 GB of platform files and toolchains on the first run.

## OTA or configuration changes are refused

They are refused while armed, in SHADOW and while a fault `hold` is active. Disarm first.

## Simulation: `evaluate.py` cannot find `model/rl/...`

Pass `--root` as the repository root (absolute path). The committed `model/rl` files reference meshes in
`model/source_r3d/meshes` and `model/collision` by relative paths; keep the folder structure intact.

## torch installs CUDA libraries on Linux

Install the CPU wheel first: `uv pip install torch==2.15.0 --index-url https://download.pytorch.org/whl/cpu`.
