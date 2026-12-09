#!/usr/bin/env bash
# Update a running camera over Wi-Fi.
#
#   tools/flash-ota.sh <camera-ip-or-hostname.local>
set -euo pipefail
cd "$(dirname "$0")/.."

HOST=${1:?usage: tools/flash-ota.sh <camera-ip-or-hostname.local>}
DATA=$(arduino-cli config get directories.data 2>/dev/null || true)
ESPOTA=$(ls "$DATA"/packages/esp32/hardware/esp32/*/tools/espota.py 2>/dev/null | tail -1 || true)
if [[ -z $ESPOTA ]]; then
  echo "espota.py not found; install the esp32 core with arduino-cli first." >&2
  exit 1
fi
# Read the OTA password from secrets.h without printing it.
OTA_PASSWORD=$(sed -nE 's/^#define OTA_PASSWORD "(.*)"/\1/p' firmware/esp32cam_onvif/secrets.h)

tools/build.sh
python3 "$ESPOTA" -i "$HOST" -a "$OTA_PASSWORD" -f build/esp32cam_onvif.ino.bin -r
