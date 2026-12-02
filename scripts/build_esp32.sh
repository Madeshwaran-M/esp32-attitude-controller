#!/usr/bin/env bash
# Build the firmware for the classic ESP32 with ESP-IDF v5.x.
#   IDF_PATH defaults to ~/esp/esp-idf. Extra args are passed to idf.py,
#   e.g. scripts/build_esp32.sh -p /dev/ttyUSB0 flash monitor
set -euo pipefail
cd "$(dirname "$0")/.."

IDF_PATH="${IDF_PATH:-$HOME/esp/esp-idf}"
# shellcheck disable=SC1091
. "$IDF_PATH/export.sh" >/dev/null

if [ ! -f sdkconfig ]; then
  idf.py set-target esp32
fi
idf.py build "$@"
