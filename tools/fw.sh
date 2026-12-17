#!/usr/bin/env bash
# Build and flash the ChristmasMapper firmware (ESP32 DevKit, or the DOMRAEM board, same build).
#
#   tools/fw.sh build   <sketch>            compile only
#   tools/fw.sh usb     <sketch> [port]     flash over USB
#   tools/fw.sh ota     <sketch> [host]     flash over the network (default: $FW_HOST, else
#                                           MAPPED_HOSTNAME from secrets.h + ".local")
#   tools/fw.sh monitor [port]              serial monitor (USB, 115200)
#   tools/fw.sh bundle  <sketch>            put the built binaries into the app (assets/firmware)
#                                           so the phone can flash the ESP32 over USB
#
# <sketch> is a folder name under firmware/, e.g. "livemap".
# Needs arduino-cli with the esp32:esp32 core and the FastLED library.
# Environment: FW_HOST (OTA host), FW_PORT (USB port), BOARD=devkit (default) or BOARD=cam (ESP32-CAM).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FW="$ROOT/firmware"
BOARD="${BOARD:-devkit}"
case "$BOARD" in
  # min_spiffs = 1.9 MB per app slot (two slots, which OTA needs); the default 1.25 MB is too small
  # once Ethernet is in. Also used for the DOMRAEM board (same WROOM-32E module; it picks its pins
  # at runtime with "board domraem").
  devkit) FQBN="esp32:esp32:esp32:PartitionScheme=min_spiffs"; BOARD_DEF="-DMAPPED_BOARD_DEVKIT" ;;
  cam)    FQBN="esp32:esp32:esp32cam:PartitionScheme=min_spiffs"; BOARD_DEF="-DMAPPED_BOARD_CAM" ;;
  *) echo "Unknown BOARD=$BOARD (use devkit or cam)" >&2; exit 1 ;;
esac
SECRETS="$FW/secrets.h"

secret() { sed -nE "s/^#define[[:space:]]+$1[[:space:]]+\"(.*)\".*/\1/p" "$SECRETS"; }

need_secrets() {
  if [[ ! -f "$SECRETS" ]]; then
    echo "firmware/secrets.h not found - copy firmware/secrets.example.h to it and fill in your WiFi." >&2
    exit 1
  fi
}

default_port() {
  local p="${FW_PORT:-}"
  [[ -n "$p" ]] || p=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -n1 || true)
  [[ -n "$p" ]] || { echo "No USB serial port found. Is the board plugged in?" >&2; exit 1; }
  echo "$p"
}

build() {
  need_secrets
  # Build id (UTC) for "v"/"st"/the beacon, so the app can tell which firmware a board runs.
  local id
  id="$(date -u +%Y%m%d-%H%M%S)"
  arduino-cli compile \
    --fqbn "$FQBN" \
    --libraries "$FW/libraries" \
    --build-property "compiler.cpp.extra_flags=-I$FW $BOARD_DEF -DMAPPED_BUILD_ID=$id" \
    --output-dir "$ROOT/build/$BOARD/$1" \
    "$FW/$1"
  echo "$id" > "$ROOT/build/$BOARD/$1/build_id.txt"
}

# Copies the 4 flash parts + a manifest into the app, for flashing from the phone.
bundle() {
  local sketch="$1"
  local out="$ROOT/mapper/app/src/main/assets/firmware" dir="$ROOT/build/$BOARD/$sketch"
  [[ -f "$dir/build_id.txt" ]] || { echo "Build $sketch first (tools/fw.sh build $sketch)" >&2; exit 1; }
  local boot_app0
  boot_app0=$(ls ~/.arduino15/packages/esp32/hardware/esp32/*/tools/partitions/boot_app0.bin | tail -n1)
  mkdir -p "$out"
  cp "$dir/$sketch.ino.bootloader.bin" "$out/bootloader.bin"
  cp "$dir/$sketch.ino.partitions.bin" "$out/partitions.bin"
  cp "$boot_app0" "$out/boot_app0.bin"
  cp "$dir/$sketch.ino.bin" "$out/app.bin"
  # Offsets of the default 4 MB layout; "erase" wipes the NVS partition so old settings never survive.
  cat > "$out/manifest.json" <<EOF2
{"name":"$sketch","chip":"esp32","build":"$(cat "$dir/build_id.txt")","flash_size":"4MB",
 "parts":[{"offset":4096,"file":"bootloader.bin"},{"offset":32768,"file":"partitions.bin"},
          {"offset":57344,"file":"boot_app0.bin"},{"offset":65536,"file":"app.bin"}],
 "erase":[{"offset":36864,"size":20480}]}
EOF2
  echo "Bundled $sketch build $(cat "$dir/build_id.txt") -> $out ($(du -sh "$out" | cut -f1))"
}

cmd="${1:-}"; shift || true
case "$cmd" in
  build)
    build "${1:?sketch missing}"
    ;;
  usb)
    sketch="${1:?sketch missing}"; port="${2:-$(default_port)}"
    build "$sketch"
    arduino-cli upload --fqbn "$FQBN" -p "$port" --input-dir "$ROOT/build/$BOARD/$sketch"
    ;;
  ota)
    sketch="${1:?sketch missing}"; build "$sketch"
    host="${2:-${FW_HOST:-$(secret MAPPED_HOSTNAME).local}}"
    espota=$(ls ~/.arduino15/packages/esp32/hardware/esp32/*/tools/espota.py | tail -n1)
    # Weak WiFi: retry a few times before giving up (then use "usb").
    # espota may warn "Unexpected response '16'" - harmless.
    for try in 1 2 3; do
      python3 "$espota" -r -t 20 -i "$host" -p 3232 -a "$(secret MAPPED_OTA_PASSWORD)" \
        -f "$ROOT/build/$BOARD/$sketch/$sketch.ino.bin" && exit 0
      echo "OTA failed (attempt $try/3), retrying in 5 s..." >&2
      sleep 5
    done
    echo "OTA gave up - use: tools/fw.sh usb $sketch" >&2; exit 1
    ;;
  monitor)
    port="${1:-$(default_port)}"
    arduino-cli monitor -p "$port" -c baudrate=115200
    ;;
  bundle)
    bundle "${1:?sketch missing}"
    ;;
  *)
    sed -n '2,15p' "$0"; exit 1
    ;;
esac
