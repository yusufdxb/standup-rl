# Licensing

Copyright 2026 Yusuf Guenena, unless a file or directory below says otherwise.

| Path | Licence | Text |
|---|---|---|
| `src/`, `robot/`, `firmware/`, `twin/` (except `twin/web/vendor/`), `analysis/`, `tools/`, `tests/`, `env/`, `Makefile` | MIT | [LICENSE](LICENSE) |
| `model/rl/`, `export/`, `baseline/frozen_20261205/` (code, models, policy weights), `releases/v1.0-continuous-recovery/ft4_s0_q8.spol` | MIT | [LICENSE](LICENSE) |
| `hardware/` (print project, print STL), `model/source_r3d/` (CAD-derived meshes and MJCF), `model/collision/`, `model/collision_train/`, `assets/wiring/` (perfboard drawings, schematic), `docs/BUILD.md`, `docs/ELECTRONICS.md` | CERN-OHL-P-2.0 | [LICENSE-HARDWARE](LICENSE-HARDWARE) |
| `records/`, `results/`, `docs/` (text, figures, media, measurements; except BUILD and ELECTRONICS above), `assets/photos/`, `assets/slicer/`, `releases/v1.0-continuous-recovery/*.json`, `*.sha256`, `*.md` | CC BY 4.0 | [LICENSE-DATA](LICENSE-DATA) |
| `docs/media/hero.png` | CC BY 4.0; presentation image of the assembled robot, not used as experimental evidence. Evidence figures and the build guide use only the original, unedited photographs in `assets/photos/` | [LICENSE-DATA](LICENSE-DATA) |
| `docs/media/hardware_demo_thumb.jpg` | CC BY 4.0; two frames of the author's own phone video with a play button. The video itself is on YouTube and is not part of this repository | [LICENSE-DATA](LICENSE-DATA) |
| `twin/web/vendor/` (three.js r160 and examples) | MIT, Copyright 2010-2023 three.js authors | [twin/web/vendor/LICENSE-three.js.txt](twin/web/vendor/LICENSE-three.js.txt) |
| `releases/v1.0-continuous-recovery/public_rebuild/firmware_0.1.0+d3eb2bd.pub.bin` | own code MIT; the binary also contains Arduino-ESP32 3.3.13 (LGPL-2.1), arduinoWebSockets 2.6.1 (LGPL-2.1), ArduinoJson 7.2.1 (MIT) and ESP-IDF 5.5.6 (Apache-2.0) | `releases/v1.0-continuous-recovery/public_rebuild/licenses/`. The complete source and pinned build configuration to rebuild or relink it are in this repository (`firmware/`, `tools/build_public_firmware.sh`) |

Attribution for CC BY 4.0 material: "standup-rl, Yusuf Guenena, 2026" with a link to this repository.

Dependencies that are installed, not redistributed (MuJoCo, MuJoCo Warp, PyTorch, NumPy, Matplotlib, trimesh,
CoACD, aiohttp, Playwright, PlatformIO, pioarduino platform) keep their own licences: see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Excluded from this repository

Files that could not be shown to be the author's own or permissively licensed, or that the author chose not to
publish, are not included (they are not licensed here):

- the validated firmware binary `firmware_0.1.0+d3eb2bd.bin` (embeds build-machine paths; sha256
  `a8e770ed632f024f560ecea85f12ace5b99f4d80baac626220061be0e7260ebd` is published; a rebuilt binary is provided);
- the course slide deck and its build assets (contain images of third-party robots);
- the teaser's audio track (origin unknown); the video is included without audio;
- earlier design revisions (R2, R3b, R3c), the R3 assembly model and other presentation working files;
- live twin recordings and robot status snapshots that contain local network data;
- the full ft4_s0 training checkpoint and TensorBoard logs (not available);
- development scratch scripts and internal release-preparation notes;
- any file from pathofseb/standup (none is used).
