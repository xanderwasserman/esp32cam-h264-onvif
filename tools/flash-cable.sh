#!/usr/bin/env bash
# Update a running camera over the USB-serial cable, without IO0/RST.
# Needs this firmware already on the board (it listens for SERIALOTA on the serial port).
#
#   tools/flash-cable.sh [port, e.g. /dev/cu.usbserial-XXXX or /dev/ttyUSB0]
set -euo pipefail
cd "$(dirname "$0")/.."

# macOS: /dev/cu.usbserial-*, /dev/cu.wchusbserial*; Linux: /dev/ttyUSB*, /dev/ttyACM*.
PORT=${1:-$(ls /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1 || true)}
if [[ -z $PORT ]]; then
  echo "No USB-serial adapter found. Plug it in, or pass the port as an argument." >&2
  exit 1
fi

tools/build.sh
python3 -I tools/serial_ota.py "$PORT" update build/esp32cam_onvif.ino.bin
