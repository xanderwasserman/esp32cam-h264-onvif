#!/usr/bin/env bash
# First-time flash over the USB-serial cable.
# Before running: bridge IO0 to GND and press RST. Afterwards: remove the bridge and press RST.
#
#   tools/flash-serial.sh [port, e.g. /dev/cu.usbserial-XXXX or /dev/ttyUSB0]
set -euo pipefail
cd "$(dirname "$0")/.."

# macOS: /dev/cu.usbserial-*, /dev/cu.wchusbserial*; Linux: /dev/ttyUSB*, /dev/ttyACM*.
PORT=${1:-$(ls /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1 || true)}
if [[ -z $PORT ]]; then
  echo "No USB-serial adapter found. Plug it in, or pass the port as an argument." >&2
  exit 1
fi

tools/build.sh
echo "Flashing over $PORT ..."
arduino-cli upload \
  --fqbn esp32:esp32:esp32cam:PartitionScheme=min_spiffs \
  --input-dir build \
  --port "$PORT" \
  firmware/esp32cam_onvif
echo "Done. Remove the IO0-GND bridge and press RST to start the camera."
