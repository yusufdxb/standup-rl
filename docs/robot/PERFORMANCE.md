# Measured embedded performance (ESP32-C3, 2026-12-05)

Hardware: ESP32-C3 (QFN32) rev v0.4, 160 MHz single-core RV32IMC (**no FPU**), 4 MB embedded flash, Wi-Fi
STA on 2.4 GHz (RSSI -38 to -63 dBm). Firmware 0.1.0+1c7edd6 / +9665186, Arduino-ESP32 3.3.13, -O2.
All numbers were measured on the chip; nothing below is a theoretical estimate. **The tables in sections 1 and 2 are bench
runs with mock IMU and servo backends on that earlier firmware, not runs of the assembled robot**; the timing of the
physical robot is under [Physical session C2](#physical-session-c2). Raw data:
`docs/measurements/bench_usb_nowifi.json`, `stress_90s.json`, `stress_100hz_q8_comm3s.json`.

## 1. Inference benchmark (isolated, `bench 500`, 500 runs, Wi-Fi idle)

Run from the loop task while the control task is active, so `max` includes preemption. Use the median.
Float tanh rows were measured with the earlier libm `tanhf`; the shipped firmware uses a table tanh
(see section 2 for the in-loop number).

| Network (10 inputs in this bench) | Format | Params | Heap used | File size | Median | p99 |
|---|---|---|---|---|---|---|
| 32-32 relu | float32 | 1,474 | 6.4 KB | 6.1 KB | 3.6 ms | 4.3 ms |
| 32-32 relu | Q8 | 1,474 | 2.4 KB | 2.1 KB | 0.86 ms | 1.3 ms |
| 64-64 tanh | float32 | 4,994 | 21.0 KB | 20.1 KB | 14.4 ms | 15.9 ms |
| 64-64 tanh | Q8 | 4,994 | 6.9 KB | 6.1 KB | 3.2 ms | 3.9 ms |
| 64-64 relu | float32 | 4,994 | 21.0 KB | 20.1 KB | 11.9 ms | 13.0 ms |
| 64-64 relu | Q8 | 4,994 | 6.9 KB | 6.1 KB | 1.9 ms | 2.4 ms |
| 128-128 relu | float32 | 18,178 | 74.8 KB | 72.9 KB | 42.6 ms | 44.9 ms |
| 128-128 relu | Q8 | 18,178 | 22.0 KB | 20.1 KB | 4.7 ms | 5.7 ms |
| 256-256 relu | float32 | 69,122 | **out of memory** | - | - | - |
| 256-256 relu | Q8 | 69,122 | 76.7 KB | 72.9 KB | 13.1 ms | 14.1 ms |
| 64-64-64 elu | Q8 | 9,154 | 11.5 KB | 10.7 KB | 5.7 ms | 6.6 ms |

Why: float32 is software-emulated (about 1 us per add or multiply), and libm `tanhf` cost about 47 us. Q8
stores int8 weights with per-row scales, quantizes activations to int16 per layer and accumulates in int32
on the hardware multiplier; scale, bias and activation stay in float.

## 2. Closed-loop stress (control loop + inference + WS telemetry 20 Hz + HTTP polling 5 Hz + heartbeats)

Policy shape = the training Actor, 24-64-64-2 tanh. Mock IMU/servo backends. 90 s per condition.

| Rate | Format | Result | Jitter rms / max | Loop exec avg / max | Inference | CPU used by loop | Heap min |
|---|---|---|---|---|---|---|---|
| 25 Hz | float32 | 90 s clean, 0 overruns | 1 / 9 us | 9.94 / 10.01 ms | 9.18 ms | 25 % | 79 KB |
| 25 Hz | Q8 | 90 s clean, 0 overruns | 1 / 8 us | 2.74 / 2.79 ms | 1.96 ms | 7 % | 70 KB |
| 50 Hz | float32 | 90 s clean, 0 overruns | 1 / 11 us | 9.90 / 10.00 ms | 9.17 ms | 50 % | 82 KB |
| 50 Hz | Q8 | 90 s clean, 0 overruns | 1 / 9 us | 2.69 / 2.79 ms | 1.98 ms | 13 % | 44 KB |
| 100 Hz | float32 | **COMM fault** (heartbeat starved) | 2 / 62 us | ~9.9 ms | 9.12 ms | **~99 %** | 57 KB |
| 100 Hz | Q8 | **COMM fault** after about 12 s at 1 s timeout | 2 / 13 us | 2.78 ms max | 1.99 ms | 28 % | 56 KB |
| 100 Hz | Q8, comm timeout 3 s | 90 s clean, 0 overruns, max WS gap 0.18 s | 1.1 / 8 us | 2.64 / 2.79 ms | 1.96 ms | 26 % | 56 KB |

Jitter is the deviation of each control-loop start from the nominal period (`vTaskDelayUntil` on the 1 kHz
tick, highest priority). "Heap min" is the minimum since boot, which includes policy upload and HTTP buffers.

### Physical session C2

The assembled robot (real IMU and servos, firmware 0.1.0+d3eb2bd, deployed Q8 policy, 50 Hz) in the 300 s session C2,
computed from its telemetry:

```sh
python3 -I analysis/loop_timing.py records/trials/20261210_140128
```

| Quantity | C2 | Mock stress run, 50 Hz Q8 |
|---|---|---|
| Control tick, running average | 3.50 ms (3.49 to 3.52), **17.5%** of the period | 2.69 ms, 13% |
| Inference | 1.97 ms, max 1.99 | 1.98 ms |
| Ticks longer than 20 ms | 0 of 15,001 | 0 |

The tick is about 0.8 ms longer than in the mock run; the firmware and backends both differ, so the cause is not
separated. The firmware reports a running average, not each tick, so no percentile is available. Its maximum (122.6 ms)
counts from boot and is unchanged through C2; it comes from before the policy started ([EMBEDDED](../EMBEDDED.md)
describes the policy self-test that takes this long while disarmed). The percentage is the control tick only, without
Wi-Fi and telemetry.

### Conclusions

- **50 Hz (the training rate) works with either format.** Float32 uses half the CPU but reproduces the
  PyTorch actor to 2.4e-5. Q8 uses 13 % but deviates from PyTorch by up to 0.09 (normalized action) on a
  saturated test actor, so check Q8 per trained policy with `robot/scripts/check_export_vs_torch.py --ckpt`.
- **100 Hz needs Q8, and it was only run with mock hardware.** At the 1 s comm timeout the Q8 run faulted after about
  12 s. Float32 leaves no CPU for Wi-Fi. With Q8 the loop itself is fine; the failure at
  100 Hz with a 1 s comm timeout was a single heartbeat gap over 1 s on Wi-Fi, not CPU starvation (the same
  run with a 3 s timeout was clean). Choose `comm_timeout_ms` of 2-3 s, or send heartbeats over the
  WebSocket, which the dashboard does every 250 ms.
- 25 Hz has the most headroom. It would require retraining at that rate.

## 3. Flash write stalls

Flash erase/write suspends instruction fetch on the single core. A policy install (several file writes) was
observed to stretch one control iteration to **31 ms** (11.3 ms start jitter, 2 overruns) while disarmed.
For this reason, policy upload, OTA, config save, log save and IMU-calibration save are refused while armed,
and recording uses a RAM buffer (default 64 KB = about 21 s at 50 Hz) that is written to flash only after stop.

## 4. Memory and flash budget

| Item | Value |
|---|---|
| Static RAM (.data/.bss) | 50.4 KB of 320 KB |
| Free heap idle, Wi-Fi up | 152-156 KB |
| Free heap running (Q8 24-64-64-2 + WS client) | 126-143 KB |
| Minimum heap observed (upload + HTTP + WS, 100 Hz) | 44 KB |
| Firmware image | 1,454 KB of 1,536 KB OTA slot (**95 %**; about 80 KB headroom) |
| Partitions | nvs 20 KB, otadata 8 KB, app0/app1 1.5 MB each, LittleFS 896 KB, coredump 64 KB |
| Dashboard (gzipped, embedded) | 8.3 KB |
| Policy file, actor 24-64-64-2 | float32 23.6 KB, Q8 8.7 KB (limit 160 KB) |

The image headroom is the tightest budget. Options if it runs out: build with `-Os` (about 10-15 % smaller,
needs re-benchmarking), drop ArduinoOTA in favour of HTTP OTA only, or move to a 2 x 1.75 MB layout with a
smaller filesystem.

## 5. Network

- HTTP OTA of 1.45 MB: about 11-13 s end to end, including reboot and version check.
- Dashboard load by IP: 0.31 s. Via `standup.local` from curl: about 5 s (macOS mDNS lookup, not the robot).
- WebSocket telemetry at 20 Hz: about 1,700 frames per 90 s per client; max gap 0.18-0.20 s at 25/50 Hz.

## Not yet optimized (unmeasured potential)

Fully integer requantization between layers (no per-element float work), IRAM placement of the inner loop,
and a fixed-point tanh. Expect Q8 to get faster; the gain has not been measured.
