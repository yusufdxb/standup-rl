# Training

Everything needed to evaluate, export and fine-tune the released policies is in the repository. Training
itself needs an NVIDIA GPU (MuJoCo Warp); evaluation, export and the single-episode simulations run on a CPU.
Background and full results: [REPORT](REPORT.md) (first campaign, robust_s1), [MECH_STUDY](MECH_STUDY.md)
(sim-to-real study and the ft4_s0 fine-tune), [ASSUMPTIONS](ASSUMPTIONS.md) (provenance of every parameter).

## Policies in this repository

| Policy | Files | Role |
|---|---|---|
| ft4_s0 (deployed) | `export/ft4_s0/actor_only.pt` (sha256 b820dc4e...), `ft4_s0_q8.spol` (1b0f70aa..., on the robot), `ft4_s0_f32.spol`, `standup_policy.c/h` | fine-tuned from robust_s1 for the firmware action path, reduced travel, backlash, friction, cable force |
| robust_s1 | `baseline/frozen_20261205/robust_s1_best.pt` (full checkpoint: actor, critic, step count, args), `export_robust_s1/` | first-generation policy, frozen baseline, fine-tune starting point |
| nominal_s1 | `baseline/frozen_20261205/nominal_s1_best.pt` | trained without randomization (comparison only) |

The full ft4_s0 training checkpoint (`selected.pt`, sha256 c7658cb7..., with critic and optimizer state) and
the TensorBoard logs stayed in the training workspace and are **not** in the repository. The actor in
`actor_only.pt` is the complete deployed policy.

## Physics model

- **Geometry and mass:** `model/source_r3d` (CAD-derived meshes, hinge axes fitted to the CAD to better than
  0.00001 mm) plus `src/build_model.py`, which assigns masses from the owner's weighing (total 100.7 g) and
  computes inertia per rigid body. Three bodies: chassis (with the lower servo case and electronics), middle
  link (with the upper servo case), arm. Two hinges: lower (chassis +X axis), upper (middle-link +Y axis). Joint
  zero is the CAD pose (arm straight up).
- **Two models from the same sources:**
  - `model/rl/standup_c3_r3d_train.xml` (GPU training): one convex hull per rigid body, arm-chassis self-contact on.
  - `model/rl/standup_c3_r3d_rl.xml` (CPU reference and evaluation): 40 CoACD hulls plus servo boxes, all body
    pairs colliding. Success is always judged on this model.
- **Timing:** physics 500 Hz (`PHYS_DT` 0.002 s), policy 50 Hz (10 substeps).
- **Contact:** MuJoCo soft contact, floor friction 0.6 nominal; PLA impact restitution is not modelled.

## Actuator model (MG90S class, no feedback)

Per physics step: `tau = clip(tau_pk * clip(Kp * (e - deadband), -1, 1) - (tau_pk / w0) * qdot, -tau_pk, tau_pk)`,
a position servo with a linear torque-speed line. Nominal values (all ASSUMED, not identified on the robot):
peak torque 0.17 N m at 5 V, no-load speed 550 deg/s, `Kp` 7.2 /rad (full duty at about 8 deg error),
deadband 0.5 deg, reflected armature 3e-5 kg m^2, gear Coulomb friction 0.004 N m, command latency 20 ms.
CPU and GPU backends implement the same law (`src/standup/backend_cpu.py`, `backend_gpu.py`).

## Observation and action (contract v2, shared with the firmware)

- **Observation (24):** 3 frames (current and two previous) of 8 values: accelerometer (3, in g, chassis
  frame), gyro (3, rad/s divided by 8), previous joint command (2, normalized to [-1, 1] of 90 deg). With
  `fw_obs` (ft4_s0) the previous command is the processed target after the firmware clamps and rate limit.
  Running mean/std normalization is part of the exported policy.
- **Action (2):** joint targets in [-1, 1] scaled by 90 deg (`CMD_LIMIT`). The firmware then clips to the
  calibrated joint limits and rate-limits (`max_rate`), and converts to pulse widths.
- **Network:** MLP 24-64-64-2, tanh hidden layers, linear output, 5,890 parameters; Gaussian policy with a
  learned state-independent log std (deterministic mean at deployment). Critic (asymmetric, training only):
  MLP 58-256-256-1 with ELU on privileged inputs (true attitude, joint state, velocities, randomized
  parameters; `src/standup/policy.py`, `PRIV_DIM` in `env.py`).

Details: [robot/INTERFACE.md](robot/INTERFACE.md), `src/standup/config.py`, `src/standup/env.py`.

## Reward, episodes, termination

Shaping reward per control step (`src/standup/env.py`, weights in `self.rc`):
`1.0 * (1 - tilt/pi) + 1.0 * exp(-(tilt/0.3)^2) + 2.0 * stable + 0.5 * near_upright * exp(-|q|^2/0.15)`
`- 0.05 * energy - 0.1 * smoothness - 0.05 * jerk - 1.0 * self_collision - 0.5 * at_hard_limit - 0.05 * saturation`;
a non-finite state gives -10 and ends the episode. Episodes last 15 s in training (20 s in evaluation); there
is no early termination on success.

**Success is not the reward.** `src/standup/success.py`: a continuous window of at least 10 s with chassis tilt
below 15 deg, the chassis on the floor and neither link nor arm touching it, at least 90% of those steps also
still (angular speed below 0.5 rad/s, linear speed below 0.05 m/s); no penetration above 1 mm; no non-finite
state. A strict variant requires 10 s of consecutive fully stable steps.

**Initial state:** random orientation (or `upside_down` / `on_side` sets), joints uniform within +-80 deg, dropped
from 2 to 17 mm above the floor; with the ft4 extensions 50% start in resting contact and 50% start with the
arm at the hold pose (as after firmware arming).

## Domain randomization

Ranges in `src/standup/config.py` (`NOMINAL`, `ROBUST`, `ROBUST2`; held-out sets in `HELDOUT`):

| Parameter | ROBUST | ROBUST2 (ft4_s0) adds or changes |
|---|---|---|
| Peak torque | 0.12 to 0.19 N m | |
| No-load speed | 400 to 600 deg/s | |
| Command latency | 10 to 40 ms | |
| Kp, deadband, armature | 4 to 12 /rad, 0 to 1.5 deg, 1.5e-5 to 8e-5 kg m^2 | |
| Gear friction | 0.001 to 0.01 N m | 0.001 to 0.04 N m |
| Floor friction | 0.3 to 1.0 | |
| IMU noise, bias, mounting tilt | acc 0.01 to 0.08 m/s^2, gyro 0.005 to 0.05 rad/s; biases up to 0.3 m/s^2, 0.05 rad/s; tilt 0 to 3 deg | |
| Observation delay | 0 to 1 control step | |
| Pushes | up to 0.25 N for 0.1 s, p = 0.004 per step | |
| Masses | per component (servo cases +-8%, PCB 0.5 to 1.5x, wires 0.3 to 2x), total 90 to 115 g | |
| Joint travel | | 65 to 90 deg per side, firmware clamp |
| Slew limit | | 10 to 20 rad/s |
| Backlash, extra damping | | 0 to 3 deg, 0 to 0.02 N m s/rad |
| Cable force | | 0 to 0.25 N at the cable exit, in 50% of episodes |
| Starts | | 50% settled, 50% hold-pose arming |

The ROBUST2 extensions ramp in linearly over the first 20 M steps (`--ext-ramp`).

## Hyperparameters and seeds

PPO (`src/train_ppo.py`), GPU-resident with MuJoCo Warp, one CUDA graph per control step.

| Setting | robust_s1 | ft4_s0 |
|---|---|---|
| Ranges | `robust` | `robust2` |
| Parallel environments | 2048 | 2048 |
| Total control steps | 100e6 (selected `best.pt` at 72.7 M) | 80e6 (selected `last.pt`) |
| Seed | 1 | 40 (ft4_s1, ft4_s2: 41, 42) |
| Initialization | random | robust_s1 `best.pt` |
| Learning rate | KL-adaptive, start 3e-4, cap 1e-3 | KL-adaptive, start 3e-4, cap 3e-4 |
| Rollout, epochs, minibatches | 24 steps, 5, 4 | same |
| gamma, lambda, clip, entropy, KL target | 0.99, 0.95, 0.2, 0.003, 0.01 | same |
| Grad-norm clip, log-std clamp | 1.0, [-3, 0] | same |

Training seeds are below 100; evaluation seeds start at 10000 (held-out sets) and 90000 (matched comparison),
so they never overlap.

**Recorded software versions (training workspace):** Python 3.12, torch 2.11+cu128, warp 1.20, mujoco and
mujoco-warp 4.1.0, CUDA 12.8. Only these versions are recorded; no lock file of the GPU environment exists.
**Hardware:** one desktop NVIDIA GPU with 16 GB; about 67,600 environment steps/s at 2048 environments
(100 M steps in about 25 min, 5.4 GB GPU memory; `baseline/frozen_20261205/bench/learning_robust_s0.json`).
CPU-only training is not supported by `train_ppo.py`.

**Learning curves:** milestone summaries (steps and wall time to 50/80/90% success) are in
`baseline/frozen_20261205/bench/learning_*.json`. Full TensorBoard curves are not in the repository.

## Reproduce: exact artifacts vs retraining

**Exact (deterministic, CPU):**

```sh
python3 tools/verify_artifacts.py                          # sha256 of every released artifact and model file
.venv-sim/bin/python -I tools/verify_artifacts.py --export # re-export Q8 from actor_only.pt: identical policy content
.venv-sim/bin/python -I src/evaluate.py --root "$PWD" --ckpt export/ft4_s0/actor_only.pt --episodes 200 --sets all \
    --workers 8 --out eval/ft4_s0                        # held-out evaluation (CPU; minutes on 8 cores, estimated from the smoke test)
```

The held-out evaluation is seeded and deterministic for a given platform and library versions; results on
other platforms can differ in individual episodes. Reported reference: ft4_s0 99 to 100% on all ten held-out
sets ([MECH_STUDY](MECH_STUDY.md)).

**Retraining (stochastic, GPU):** retraining with the same seeds and versions gives a statistically similar
policy, not identical weights (GPU kernels and CUDA graphs are not bit-deterministic).

```sh
uv venv --python 3.12 .venv-train
uv pip install --python .venv-train/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv-train/bin/python warp-lang==1.20.0 mujoco==4.1.0 mujoco-warp==4.1.0 tensorboard trimesh
# fine-tune exactly like ft4_s0 (about 25 min):
.venv-train/bin/python -I src/train_ppo.py --root "$PWD" --run ft4_s0 --ranges robust2 --n-envs 2048 --steps 80e6 \
    --seed 40 --lr 3e-4 --lr-max 3e-4 --ext-ramp 20e6 --init-ckpt baseline/frozen_20261205/robust_s1_best.pt
# from scratch like robust_s1:
.venv-train/bin/python -I src/train_ppo.py --root "$PWD" --run robust_s1 --ranges robust --n-envs 2048 --steps 100e6 --seed 1
```

Checkpoints go to `checkpoints/<run>/` (`best.pt`, `last.pt`, `ckpt_XXXXM.pt`), TensorBoard logs to `runs/`. The
exact package versions above are the recorded ones; the install commands were not re-run for this release
(documented, untested).

**Regenerating the models** (optional; the committed `model/` files are the ones used):

```sh
uv pip install --python .venv-sim/bin/python -r env/requirements-model-regen.txt
.venv-sim/bin/python -I src/decompose.py model/source_r3d/meshes /tmp/regen/collision   # CoACD, seed 7
```

CoACD output can differ between versions and platforms; compare with `model/collision/decomposition.json`
before using regenerated hulls. See [REPRODUCIBILITY_CHECK](REPRODUCIBILITY_CHECK.md) for the observed result.

## Export and checksum verification

```sh
cd robot
../.venv-sim/bin/python -m standup_robot.export ../checkpoints/<run>/best.pt -o ../export/<run>_q8.spol --q8 --name <run>_q8
../.venv-sim/bin/python -m standup_robot.export ../checkpoints/<run>/best.pt -o ../export/<run>_f32.spol --name <run>_f32
```

The exporter prints the file sha256 and, for Q8, the maximum action error against float32 (0.034 for ft4_s0
on its test observations). A SPOL file stores the network, normalization, action scaling, a name, a creation
time and 64 embedded test vectors; the robot runs the test vectors as a self-test after upload and reports
`selftest_max_err`. Because of the creation time, a fresh export has a different sha256 from the released
file even when the policy is identical: `tools/verify_artifacts.py --export` compares the policy content
field by field instead. The on-robot sha256 shown by `standup policy` and in telemetry (`pol_id`) identifies
exactly which file is loaded.

C export for other targets: `src/export_esp32.py` writes `standup_policy.c/h` and test vectors
(`export/ft4_s0/`, max error 1.0e-6 against PyTorch).
