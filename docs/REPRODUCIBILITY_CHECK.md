# Reproducibility check (2026-12-10)

An independent run of the documentation as an outsider would follow it: a fresh clone of branch
`public-release`, fresh virtual environments, then the commands from [QUICKSTART](QUICKSTART.md),
[TRAINING](TRAINING.md), [FIRMWARE](FIRMWARE.md) and [TWIN](TWIN.md). No robot, network service or GPU was
used. Machine: Apple Silicon Mac (arm64), macOS 27.2, 10 cores; uv 0.13.0, PlatformIO Core 6.2.0, Python 3.12.15
(provided by uv).

**Update 2026-12-22 (Linux x86-64, CPU only).** The published repository did not contain the policy files
(`export/ft4_s0/*.spol`, `releases/v1.0-continuous-recovery/ft4_s0_q8.spol`): `.gitignore` excluded `*.spol`, so the checksum and export
steps failed in a fresh clone. The files are now included, with the sha256 recorded in the trials (1b0f70aa... for the
deployed policy). Four firmware host tests also failed with g++ on x86-64 because of an argument-order error in the test
code; the firmware itself was not changed. All steps of `tools/check.sh` now run in CI on Linux. The rest of this page is
the original check of 2026-12-10.

## Summary

| Scope | Status |
|---|---|
| **Software reproducibility** (simulation, evaluation, export, checksums, figures, firmware build and host tests, twin offline test) | **Verified from a clean checkout** on macOS arm64; see the table below. Not verified on Linux or Windows |
| **Hardware reproducibility** (building the robot, calibrating it and repeating the physical experiments) | **NOT independently verified.** No third party has rebuilt the robot; all physical results come from the one robot built by its designer. Build documentation has open gaps (below) |

## Software: steps run

Two passes. **Pass 1**: clean clone of commit 4f2b339 with warm download caches (uv and PlatformIO caches
already populated on the machine; measures correctness, not download time). **Pass 2**: clean clone of commit
8458f3d with **empty** uv and PlatformIO caches (`UV_CACHE_DIR`, `PLATFORMIO_CORE_DIR` pointing to new
directories), as a first-time user would see it. The later commits change documentation and the release
manifest only.

| # | Step (command as documented) | Result | Time |
|---|---|---|---|
| 1 | `git clone --branch public-release ...` | PASS | 1 s |
| 2 | sim environment: `uv venv --python 3.12 .venv-sim && uv pip install -r env/requirements-sim.txt` | PASS | 46 s cold (downloads included), 1 s warm |
| 3 | host tools: `uv pip install -r robot/requirements.lock` + `-e robot` | PASS | 1 s (pass 2, NumPy already in the new cache from step 2) |
| 4 | QUICKSTART evaluation: `src/evaluate.py --ckpt export/ft4_s0/actor_only.pt --episodes 25 --sets nominal,on_side,upside_down --workers 4` | PASS: 100% on all three sets (25/25 each, Wilson 95% lower bound 86.7%), median time to stable 1.12 / 0.78 / 0.78 s, 0 self-contact, 0 penetration, 0 non-finite | 29 s |
| 5 | single physical-pose simulation: `tools/sim/repro_trial1.py --up=0,-1,0 --secs 6` | PASS: stood, time to upright 0.44 s | 1 s |
| 6 | checksums: `python3 tools/verify_artifacts.py` | PASS: 174 checks at that commit (v1.0 manifest: firmware, policy, torch actor, config, calibration, CAD, sim model; records index; model copies). In the public tree the validated firmware binary is not distributed and is reported by hash only | <1 s |
| 7 | export reproduction: `tools/verify_artifacts.py --export` | PASS: fresh Q8 export from `actor_only.pt` equals the deployed SPOL on all 14 policy fields; inference max abs difference 0 on 64 observations. File sha256 differs by design (creation time, test vectors) | 1 s |
| 8 | figures: `analysis/make_figures.py` | PASS: all figures regenerated; `FIGURES.md` and `data_checks.json` byte-identical to the committed ones (pass 1: 7 figures at that commit; the final tree has 8, re-checked by `make check`) | 5 s |
| 9 | firmware host tests: `cd firmware && pio test -e native` | PASS: 34/34 test cases | 8 s cold |
| 10 | firmware build: `pio run -e c3` | PASS: RAM 16.0% (52,276 bytes), flash 90.1% of the 1.5 MB app slot (1,417,909 bytes). The first build downloads the pioarduino platform, Arduino-ESP32 3.3.13 and toolchains: the new PlatformIO directory ends at 4.8 GB (6.7 GB peak while unpacking); the new uv cache is 0.8 GB | 250 s cold (download included), 14 s warm |
| 11 | `tools/check.sh --fw-build` (all smoke tests) | PASS: checksums, firmware native, firmware build, robot tests, export check, policy evaluation, figures | 29 s (warm) |
| 12 | twin environment `env/requirements-twin.txt` and `twin/test_orientation.py` | PASS: J1, D5 and C2 orientation checks pass (still-period p95 0.19 / 0.35 / 0.33 deg) | 10 s |
| 13 | collision-hull regeneration: `src/decompose.py` with `env/requirements-model-regen.txt` (CoACD 1.0.14) | **DIFFERENT**: 40 hulls produced, none byte-identical; summed hull volume body 82.6 vs 53.4 cm^3, lid 12.5 vs 12.5, link 5.5 vs 5.5, arm 10.0 vs 10.6. The committed hulls (from the training workspace, matching the recorded model hashes) are therefore required; regeneration is documented as not reproducible | 38 s |

Final confirmation in the fresh public repository (the exact published tree: one commit, validated firmware binary
excluded), fresh virtual environments, `make check-full`: all 7 steps PASS (checksums: 797 checks including the owner
assets, the print files, the public firmware rebuild and RELEASE_MANIFEST.sha256; firmware native tests; firmware
build; robot tests; export check; policy evaluation; figures fig1 to fig8), 44 s with warm caches.

Media scripts run for this release (all PASS, outputs in `docs/media/`, commands in `docs/media/MEDIA.md`): twin
replay screenshots with headless Chrome, offscreen MuJoCo renders and the pretrained-policy recovery strip (episode
succeeded, first stable upright at 1.7 s), training milestones from the recorded summaries.
Public firmware rebuild (`tools/build_public_firmware.sh` equivalent): PASS, no home paths in `strings`.

## Software: documented but not tested here

- GPU training (`src/train_ppo.py`) and the GPU environment install in [TRAINING](TRAINING.md): needs a Linux
  machine with an NVIDIA GPU; no training was run for this check (only the recorded versions are documented).
- Full held-out evaluation (200 episodes x 10 sets) and `src/study_mech.py` matched comparisons: only the short
  evaluation above was run.
- Linux and Windows installs; Linux CPU torch wheel instructions.
- Flashing a chip, OTA, provisioning, calibration tools, `trial.py`, `campaign.py`, live twin: need a robot.
- `esptool write-flash` of the released binary to app0 (OTA is the method used on the robot).
- Twin video export (needs Chrome and ffmpeg).

## Missing assets

- Camera footage of the recorded trials is not included. The README links one phone video of the robot, which is a
  demonstration and not tied to a trial record; the other demo videos are twin replays from telemetry.
- Editable CAD (STEP or native parametric source); the print project and print STL are included.
- Unconfirmed specifications listed in [BUILD](BUILD.md#unconfirmed-specifications): fasteners, USB-C breakout,
  MPU-6050 board variant, servo vendor, cable, supply.
- A schematic and board file in an EDA tool (the release has the owner's perfboard drawings and an SVG schematic).
- Full ft4_s0 training checkpoint (critic, optimizer) and TensorBoard logs.
- Collision-hull regeneration with CoACD 1.0.14 does not reproduce the committed hulls (step 13).

## Assumptions made by the documentation

- The ESP32-C3 board is an ESP32-C3 SuperMini (owner drawings and photograph 02); other ESP32-C3 boards need
  their own pin check.
- MG90S-class servos from different sellers behave similarly enough; servo torque, speed and latency were
  never identified on the robot (simulation uses assumed values with randomization).
- Print infill and wall settings that give part masses within the trained 90 to 115 g total are sufficient.
- A flexible USB-C cable comparable to the one used; cable stiffness is known to matter.

## Fixes made during the check

- `evaluate.py` could not run from a clean checkout: `model/rl/` and the collision hulls were missing (they
  existed only in the training workspace). Added `model/collision`, `model/collision_train`, `model/rl` with
  matching hashes.
- `robot/requirements.lock` contained an absolute editable path; removed (install the package with `-e robot`).
- Scripts referenced a duplicated MJCF with absolute paths (`scratch/model_rl`); repointed to `model/rl`.
- `tools/verify_artifacts.py` and `tools/check.sh` added; pinned environment files added under `env/`.
