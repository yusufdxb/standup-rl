> Historical development report (dated 2026-12-05); written before the physical validation. Current results: [CAMPAIGN_RESULTS.md](CAMPAIGN_RESULTS.md) and the [README](../README.md).

# Embedded inference: equivalence and performance (2026-12-05)

- **Chip under test:** the physical ESP32-C3 (rev 0.4, 4 MB flash, MAC redacted), connected over
  Wi-Fi.
- **Firmware:** measured on 0.1.0+c1d20e5-dirty (same code as b73b46b). The board now runs the clean build
  0.1.0+b73b46b.
- **Backends:** mock IMU and servos. There are no sensors or servos on the board, and the servo pins are
  unassigned. Every chip number below comes from a real on-chip measurement, but no actuator was involved.

## Equivalence chain (identical inputs at every step)

| Comparison | Inputs | Max abs difference |
|---|---|---|
| PyTorch vs exported C (`export/ft4_s0/standup_policy.c`, `src/export_esp32.py`) | 256 test vectors | 1.0e-6 (robust_s1: 8.9e-7) |
| PyTorch vs firmware float32 reference math (`policy_format.py`; tanh lookup table) | 512 vectors | 1.1e-5 |
| Torch mirror `standup/embedded.py` vs firmware reference: float32 / Q8 | 512 vectors | 4.8e-7 / 2.0e-5 |
| Q8 vs float32 policy, the inherent quantisation effect | MuJoCo observations | 0.011 (ft4_s0), up to 0.039 off-distribution |
| Host C++ firmware core, full pipeline (frame, history, policy, action path) vs MuJoCo recording | 200 steps | obs 6.0e-7, action 6.0e-7 |
| On-chip self-test: chip vs exported reference | 64 recorded MuJoCo observations | f32 7.5e-8, Q8 0 |
| **On-chip replay**: recorded MuJoCo IMU stream through SHADOW (IMU, frame, history, policy, action path) vs the simulation | 4 episodes x 400 contiguous ticks | f32: obs 1.5e-6, act 1.5e-6, q_cmd 2.4e-6. Q8: act 4.4e-5 (see note) |

- **Q8 replay tolerance.** Q8 re-quantises each activation vector on the fly, so a float32 rounding
  difference can flip one int16 step. Two Q8 episodes exceeded the float tolerance of 1e-5, at 1.0e-5 and
  4.4e-5, and pass at 1e-3. That is still 250x below the quantisation effect itself.
- **Closed loop.** Q8 is equivalent in closed-loop simulation: the same success as PyTorch on matched episodes
  (`MECH_STUDY.md`).
- **Reports:**
  - `replay/<policy>_<fmt>/chip_ep*_report*.json` for the chip replays;
  - `replay/*/meta.json` for the recording semantics.
- **Replay length.** Replays are limited to 400 steps because of RAM. A full 999-step replay plus the recording
  buffer leaves no contiguous 64 KB block. The tool now always restores `record_kb`.

## Performance on the chip (ft4_s0, 24-64-64-2 tanh, 5,890 parameters)

Bench figures with mock IMU and servos. On the assembled robot a control tick took 3.5 ms (17.5% of the period) in
session C2: [PERFORMANCE](robot/PERFORMANCE.md#physical-session-c2).

| Metric | float32 | Q8 |
|---|---|---|
| Inference mean / p99 / max (replay, 1,600 ticks) | 9.11 / 9.21 / 9.23 ms | 1.96 / 1.98 / 1.99 ms |
| Inference share of the 20 ms period | 46% | 10% |
| Loop execution max (soak) | 11.0 ms | 3.8 ms |
| Soak in SHADOW, 50 Hz | 30 min: 89,983 / 89,983 ticks, 0 overruns, jitter max 45 us (rms 3.4) | 10 min: 29,908 / 29,908 ticks, 0 overruns, jitter max 8 us (rms 1.3) |
| Policy file on flash (SPOL with 64 test vectors) | 30.5 KB | 13.7 KB |

These figures come from the soak runs (`docs/measurements/soak_shadow_f32_30min.json` and
`soak_shadow_ft4_q8_10min.json`), which polled telemetry over Wi-Fi throughout, plus the replay runs.

**Firmware image:** 1,478,272 B of the 1,572,864 B OTA slot (94.0%, 94 KB headroom).

**RAM:**
- Static: 52.2 KB of 320 KB (15.9%).
- Free heap at steady state: about 136 KB, with the largest block 114 KB.
- Minimum free heap since boot: 92.7 KB with a policy upload and shadow run. It fell to 2.1 KB during the
  stacked replay and recording tests.
- Stack high-water marks: control task 3,280 B free of 6,144 B; loop task 3,844 B free.

**Missed deadlines:** 0 in every soak and replay. **Known artefact:** installing a policy (at boot or by upload)
runs its 64-vector self-test inside one control tick. With Q8 that one tick takes about 122 ms and counts one
overrun. It only happens while DISARMED, because policy changes are refused while armed or in SHADOW.

**Recommendation:** Q8 at 50 Hz, with float32 as the fallback. Both meet the deadline. Q8 leaves about 80% of
the CPU for Wi-Fi and telemetry, and the same 100 Hz headroom measured in `docs/robot/PERFORMANCE.md`.

## Hardware-independent test results on the chip

- **HIL suite:** `robot/hil/test_device.py` passed 20/20 on the final firmware. It covers:
  - authentication; config validation; arming nonce;
  - policy upload, rollback and rejection; the pipeline;
  - comm loss; NaN, dropout, freeze and saturate faults;
  - WebSocket e-stop; OTA and config refused while armed;
  - the deadline monitor; recording and logs;
  - watchdog reboot recovering to DISARMED;
  - shadow running without PWM; shadow exiting on fault or disarm;
  - fault response limp and hold.
- **Host tests:** `pio test -e native` 32/32. `robot` pytest 20 passed, with the board tests run separately.
- **Persistence:** calibration and config persistence is covered by the config validation test and by
  reboots with policy reload. The boot reason history is recorded in NVS (the reboots logged reason 3).
- **Wi-Fi:**
  - connection and persistence across many reboots: verified;
  - reconnection after an access-point outage: **not tested**, because it cannot be forced remotely
    (see README).
