# Documentation

[RESULTS](RESULTS.md) · [SIMULATION](SIMULATION.md) ·
[QUICKSTART](QUICKSTART.md) · [BUILD](BUILD.md) · [ELECTRONICS](ELECTRONICS.md) ·
[FIRMWARE](FIRMWARE.md) · [TRAINING](TRAINING.md) · [EXPERIMENTS](EXPERIMENTS.md) ·
[CAMPAIGN_RESULTS](CAMPAIGN_RESULTS.md) · [BASELINE_COMPARISON](BASELINE_COMPARISON.md) · [TWIN](TWIN.md) · [TROUBLESHOOTING](TROUBLESHOOTING.md) ·
[REPRODUCIBILITY_CHECK](REPRODUCIBILITY_CHECK.md) · [RELEASE_MANIFEST](RELEASE_MANIFEST.md) ·
[media sources](media/MEDIA.md)

Development reports: [REPORT](REPORT.md), [MECH_STUDY](MECH_STUDY.md), [EMBEDDED](EMBEDDED.md),
[HARDWARE_QUALIFICATION](HARDWARE_QUALIFICATION.md), [CALIBRATION_CHECKLIST](CALIBRATION_CHECKLIST.md),
[ASSUMPTIONS](ASSUMPTIONS.md), [docs/robot/](robot/README.md). They were written before the robot was
assembled; statements in them about pending hardware work are historical.

## Repository layout

| Path | Contents |
|---|---|
| [`hardware/`](../hardware/README.md) | One print-ready STL with all four parts, and print settings |
| [`model/`](../model/README.md) | CAD-derived MuJoCo model, collision hulls, generated training and evaluation models |
| [`src/`](../src/) | Simulation and RL: environment, CPU and GPU backends, PPO, evaluation, export |
| [`export/ft4_s0/`](../export/ft4_s0/), [`baseline/frozen_20261205/`](../baseline/frozen_20261205/) | Deployed policy (actor, SPOL files, C export, test vectors); frozen first-generation policy |
| [`firmware/`](../firmware/) | ESP32-C3 firmware (PlatformIO): IMU, inference, safety supervisor, Wi-Fi dashboard, OTA |
| [`robot/`](../robot/) | Host tools: `standup` CLI, deployment, calibration, trial and campaign runners, reports, tests |
| [`twin/`](../twin/README.md) | Read-only digital twin: live view, trial replay, video export |
| [`records/`](../records/) | Raw experimental data, campaign records, simulation sweep logs |
| [`tests/`](../tests/), [`results/`](../results/) | Tests of the simulator code and tools; result files of the controller comparison and ablation |
| [`analysis/`](../analysis/make_figures.py) | Regenerates every figure in `docs/figures/` from the raw records |
| [`assets/`](../assets/) | Photographs, perfboard drawings, schematic, slicer screenshots |
| [`releases/v1.0-continuous-recovery/`](../releases/v1.0-continuous-recovery/) | Policy, live configuration and manifest of the validated system; public firmware rebuild |
| [`replay/`](../replay/) | Recorded simulation episodes and on-chip replay reports (inference equivalence) |
| [`env/`](../env/), [`tools/`](../tools/) | Pinned environments; checks, artifact verification, print and media scripts |

## Physical demonstration (video)

<p align="center"><a href="https://youtube.com/shorts/btpTydog7Jg"><img src="media/hardware_demo_thumb.jpg" alt="Phone video of the physical robot: lying down after a push, then standing. Opens on YouTube." width="100%"></a></p>
<p align="center"><sub><i>Physical robot, phone video, 28 s: tipped over by hand, it stands up on its own. The measured results below come from the on-board logs, not from this video.</i></sub></p>

## Acknowledgements

The idea and the two-joint layout come from [standup](https://github.com/pathofseb/standup) by Sebastian
([@pathofseb](https://github.com/pathofseb)). The printed parts, model, training, firmware and tools here were made
independently for this project; no files from that repository are included. Built on MuJoCo and MuJoCo Warp,
PyTorch, CoACD, trimesh, PlatformIO with the pioarduino platform, Arduino-ESP32 and ESP-IDF, ArduinoJson,
arduinoWebSockets and three.js ([THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)).

## Citation

```
Yusuf Guenena. standup-rl: a self-righting robot with an on-board
reinforcement-learning policy on an ESP32-C3. Version 1.0.0, 2026.
```

Machine-readable metadata: [CITATION.cff](../CITATION.cff).

## License

Software is licensed under MIT ([LICENSE](../LICENSE)), hardware designs under CERN-OHL-P-2.0
([LICENSE-HARDWARE](../LICENSE-HARDWARE)), and original data and media under CC BY 4.0 ([LICENSE-DATA](../LICENSE-DATA)).
The directory map and the exclusions are in [LICENSING.md](../LICENSING.md). Copyright 2026 Yusuf Guenena.
