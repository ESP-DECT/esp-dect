#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Flash a firmware build dir to the ESP32-S3 (native USB).
# usage: tools/flash.sh <build dir>     e.g. tools/flash.sh firmware/dect_scan/build
# Needs ESP-IDF: source its export.sh first, or set IDF_PATH. PORT overrides the serial port.
set -eu
B=${1:?build dir}
if ! python -c "import esptool" 2>/dev/null; then
  # shellcheck disable=SC1091
  source "${IDF_PATH:?source ESP-IDF export.sh first or set IDF_PATH}/export.sh" >/dev/null
fi
PORT=${PORT:-$(ls /dev/serial/by-id/*Espressif* 2>/dev/null | head -1 || true)}
PORT=${PORT:-/dev/ttyACM0}
cd "$B" && python -m esptool --chip esp32s3 -p "$PORT" -b 460800 --after watchdog-reset write-flash @flash_args
