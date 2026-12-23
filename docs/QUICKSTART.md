# Quick start

Two paths: **A** needs only a computer (about 10 minutes); **B** needs a built robot (see [BUILD](BUILD.md)).
All commands run from the repository root.

Supported platforms:

| Task | Tested on | Expected to work |
|---|---|---|
| Simulation, evaluation, export, figures (A) | macOS 27.2, Apple Silicon (arm64), Python 3.12 | Linux x86_64 / arm64 with Python 3.12 (untested) |
| Firmware build and flash, host tools (B) | macOS arm64, PlatformIO Core 6.2.0 | Linux (untested; add the udev rule for Espressif USB, VID 303a) |
| GPU training | Linux, one NVIDIA GPU with CUDA 12.8 (see [TRAINING](TRAINING.md)) | not on macOS |

Windows was not tested.

Prerequisites: [uv](https://docs.astral.sh/uv/) (Python environments), git. For B also
[PlatformIO Core](https://docs.platformio.org/) 6.2.0 (`uv tool install platformio==6.2.0`).

## A. Pretrained policy in simulation (CPU only)

```sh
uv venv --python 3.12 .venv-sim
uv pip install --python .venv-sim/bin/python -r env/requirements-sim.txt
```

On Linux, install the CPU build of torch first to avoid downloading CUDA libraries:
`uv pip install --python .venv-sim/bin/python torch==2.15.0 --index-url https://download.pytorch.org/whl/cpu`,
then the requirements file.

**Evaluate the deployed policy** (ft4_s0) in closed loop on the full-hull CPU reference model:

```sh
.venv-sim/bin/python -I src/evaluate.py --root "$PWD" --ckpt export/ft4_s0/actor_only.pt \
    --episodes 25 --sets nominal,on_side,upside_down --workers 4 --out eval/quickstart
```

Each line prints the success rate with a Wilson 95% interval, the median time to a stable upright pose and
counts of self-contact, penetration and non-finite states. Results are written to
`eval/quickstart/heldout_cpu.json`. The full held-out evaluation in [TRAINING](TRAINING.md) uses
`--episodes 200 --sets all`. Success is defined in `src/standup/success.py` (10 s upright hold).

**Look at it** (needs a display):

```sh
.venv-sim/bin/python -m mujoco.viewer --mjcf model/rl/standup_c3_r3d_rl.xml   # model only, no policy
.venv-sim/bin/python -I tools/sim/repro_trial1.py --up=0,-1,0 --secs 6           # one closed-loop episode, prints a SUMMARY line
```

`tools/sim/repro_trial1.py` simulates one physical start pose with the measured joint limits and the firmware
action path (`--help` lists the options; `--up` is the world up direction in the body frame).

**Check the artifacts and regenerate the figures:**

```sh
python3 tools/verify_artifacts.py                         # sha256 of firmware, policy, config, records, models
.venv-sim/bin/python -I tools/verify_artifacts.py --export # re-export the Q8 policy and compare with the deployed one
.venv-sim/bin/python -I analysis/make_figures.py --out /tmp/figs   # figures and FIGURES.md from the raw records
make check                                                 # everything above plus firmware/host unit tests
```

## B. Deploy to a robot

Read [FIRMWARE](FIRMWARE.md) first; it covers safety, calibration and arming in detail. The short version:

1. **Host tools.**

   ```sh
   uv venv --python 3.12 robot/.venv
   uv pip install --python robot/.venv/bin/python -r robot/requirements.lock
   uv pip install --python robot/.venv/bin/python --no-deps -e robot
   ```

2. **Firmware.** Connect the ESP32-C3 by USB **with the servos unplugged or the robot lying on a soft mat**.

   ```sh
   cd firmware && pio test -e native && pio run -e c3 -t upload && cd ..
   ```

   The source is the validated firmware; a prebuilt public binary is described in
   [FIRMWARE](FIRMWARE.md#firmware-binaries).

3. **Network.** Either join the robot to your 2.4 GHz Wi-Fi over USB, or use its own access point:

   ```sh
   robot/.venv/bin/python -m standup_robot.usb provision-wifi --ssid <your 2.4 GHz SSID>   # password prompted, stored only on the chip
   robot/.venv/bin/python -m standup_robot.usb token --save   # API/OTA token -> ~/.config/standup/token
   robot/.venv/bin/python -m standup_robot.usb ap-password    # password of the robot's own access point
   ```

   Without a working station connection for more than 20 s the robot opens a WPA2 access point
   `standup-XXXX` at `192.168.4.1` (fallback mode of the validated firmware). Join it and use
   `--host 192.168.4.1`. On your own network use
   `standup.local` (mDNS) or the address printed by `python -m standup_robot.usb net`.

4. **Configure and calibrate** (pins, IMU, servos): [FIRMWARE](FIRMWARE.md#configuration) and
   [FIRMWARE](FIRMWARE.md#calibration). The calibration in `releases/.../robot_config_live.json` belongs to one
   specific robot; measure your own.

5. **Deploy and validate the policy.**

   ```sh
   export STANDUP_HOST=standup.local          # or 192.168.4.1 on the robot's access point
   robot/.venv/bin/standup deploy-policy export/ft4_s0/ft4_s0_q8.spol   # checks, uploads, robot self-test
   robot/.venv/bin/standup validate-policy 1b0f70aa4b4c5f9690e902c69e5a4a0ed751166ab5701ba55f591f0d100e2fcf
   ```

6. **First trial** (robot on a clear, flat surface, power within reach):

   ```sh
   robot/.venv/bin/python robot/scripts/trial.py --host "$STANDUP_HOST" --profile robot/profiles/two_joint.json --max-s 15
   ```

   For hands-off continuous recovery use `--profile robot/profiles/continuous.json --continuous` (see
   [EXPERIMENTS](EXPERIMENTS.md)). Once armed, the policy runs on the chip; the host only keeps a heartbeat
   for the comm-loss watchdog and records telemetry.

## Reproducing, in brief

**Software (verified from a clean checkout; see [REPRODUCIBILITY_CHECK](REPRODUCIBILITY_CHECK.md)).** On macOS
arm64 with Python 3.12 and uv:

```sh
uv venv --python 3.12 .venv-sim && uv pip install --python .venv-sim/bin/python -r env/requirements-sim.txt
uv venv --python 3.12 robot/.venv && uv pip install --python robot/.venv/bin/python -r robot/requirements.lock \
    && uv pip install --python robot/.venv/bin/python --no-deps -e robot
make check-full   # checksums, firmware host tests and build, host-tool tests, policy export check,
                  # pretrained-policy evaluation on the CPU, figure regeneration from the raw records
```

Pretrained policy in simulation, firmware build and deployment, and retraining on a GPU:
[QUICKSTART](QUICKSTART.md), [FIRMWARE](FIRMWARE.md), [TRAINING](TRAINING.md). Retraining is
stochastic; the exact artifacts are verified by checksum and by re-export.

**Hardware (not independently verified).** No third party has rebuilt the robot. Follow [BUILD](BUILD.md),
[ELECTRONICS](ELECTRONICS.md) and [FIRMWARE](FIRMWARE.md), then the trial protocol in
[EXPERIMENTS](EXPERIMENTS.md). Some part specifications are unconfirmed; they are listed in BUILD.

## Safety

The robot boots disarmed; arming needs an authenticated two-step command, completed calibration, a physical IMU and
an operator-validated policy. DISARM, comm-loss and fault responses are software stops; the only independent stop
is removing power (unplug the USB-C cable). Keep fingers clear of the arm while armed: the servos move at up to
20 rad/s.
