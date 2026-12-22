# Public firmware binary

| File | sha256 | Status |
|---|---|---|
| `firmware_0.1.0+d3eb2bd.pub.bin` | `b71131b979062544501849784c65a19567e7dd31c0664c4a96bff08536a11326` | **Rebuilt from the validated source; not independently hardware-tested.** Never flashed. |
| validated binary `firmware_0.1.0+d3eb2bd.bin` (not distributed) | `a8e770ed632f024f560ecea85f12ace5b99f4d80baac626220061be0e7260ebd` | The binary that ran during session C2 and the campaign; earlier trials ran 0.1.0+2e37921 (`docs/EXPERIMENTS.md`). Kept private because it embeds build-machine paths. |

The public binary was built from commit d3eb2bd (the `firmware/` tree in this repository is identical) with
`tools/build_public_firmware.sh`: PlatformIO Core 6.2.0, platform pioarduino 55.03.313, path prefix maps
(`-ffile-prefix-map`, `-fdebug-prefix-map`, `-fmacro-prefix-map`) and the version string `0.1.0+d3eb2bd.pub`, so a
robot running it reports a version distinct from the validated build. It is not byte-identical to the validated
binary (different version string, build date and embedded source paths); the code and configuration are the same.
`strings` on it finds no home paths or user names (the only match for "users" is the ESP-IDF watchdog message
"tasks/users did not reset the watchdog").

For the exact demonstrated behaviour, build from source as in `docs/FIRMWARE.md`; to use this file, flash a
source build once (bootloader and partitions), then `standup ota firmware_0.1.0+d3eb2bd.pub.bin`.
