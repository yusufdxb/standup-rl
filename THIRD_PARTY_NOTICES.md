# Third-party notices

| Component | Where | License | Notes |
|---|---|---|---|
| three.js r160 (`three.module.min.js`, `OrbitControls.js`, `STLLoader.js`, `RoomEnvironment.js`) | `twin/web/vendor/` (redistributed) | MIT, Copyright 2010-2023 three.js authors | Licence text in `twin/web/vendor/LICENSE-three.js.txt` (copyright years from the vendored file header; compare with https://github.com/mrdoob/three.js/blob/r160/LICENSE before publication) |
| ArduinoJson 7.2.1 | fetched by PlatformIO, linked into the firmware | MIT (Benoit Blanchon) | |
| arduinoWebSockets 2.6.1 (links2004) | fetched by PlatformIO, linked into the firmware | LGPL-2.1 | The released firmware binary is a combined work: ship the LGPL text and keep the full buildable source and build configuration available (they are in this repository), so users can relink with a modified library |
| Arduino-ESP32 core 3.3.13 | via the pioarduino platform, linked into the firmware | LGPL-2.1 | as above |
| ESP-IDF 5.5.6 | via the pioarduino platform, linked into the firmware | Apache-2.0 | |
| pioarduino platform-espressif32 55.03.313 | build platform (not redistributed) | Apache-2.0 | |
| MuJoCo, MuJoCo Warp 4.1.0 | Python dependencies (not redistributed) | Apache-2.0 | |
| PyTorch, NumPy, Matplotlib, trimesh, CoACD, aiohttp, Playwright | Python dependencies (not redistributed) | BSD / MIT / PSF-style / Apache-2.0 (see each package) | |
| DejaVu fonts (subset) | embedded by Matplotlib in `docs/figures/*.pdf` | Bitstream Vera / DejaVu license (permissive) | |

Inspiration: [pathofseb/standup](https://github.com/pathofseb/standup) (no licence file). No files from it are
included: the owner's design notes for the first redesign state that the parts are "original replacement CAD, not a
copy of the creator's STL files", drawn from the published joint geometry. Firmware binary licence texts:
`releases/v1.0-continuous-recovery/public_rebuild/licenses/`.
