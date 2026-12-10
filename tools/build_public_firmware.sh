#!/usr/bin/env bash
# Rebuild the public firmware binary from the validated source (commit d3eb2bd; firmware/ is unchanged since)
# with path prefix maps, so no build-machine home paths or user names end up in the binary.
#   tools/build_public_firmware.sh [OUT.bin]
# Not byte-reproducible (the build date is embedded). Check: strings OUT.bin | grep -iE 'Users|home' (only the
# ESP-IDF message "tasks/users did not reset the watchdog" is expected).
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
OUT=${1:-$ROOT/firmware_0.1.0+d3eb2bd.pub.bin}
PIO_CORE=${PLATFORMIO_CORE_DIR:-$HOME/.platformio}
export STANDUP_FW_VERSION=0.1.0+d3eb2bd.pub
M="$ROOT=/standup $PIO_CORE=/pio"
F=""
for m in $M; do F="$F -ffile-prefix-map=$m -fdebug-prefix-map=$m -fmacro-prefix-map=$m"; done
export PLATFORMIO_BUILD_FLAGS="$F"
(cd firmware && pio run -e c3)
cp firmware/.pio/build/c3/firmware.bin "$OUT"
shasum -a 256 "$OUT"
LC_ALL=C strings "$OUT" | grep -iE 'Users|home' || true
