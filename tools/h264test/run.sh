#!/usr/bin/env bash
# Builds the H.264 encoder (firmware/esp32cam_onvif/h264.cpp) for this computer, encodes test
# frames, decodes them with ffmpeg and checks that the decoder's pictures match the encoder's own
# reconstruction exactly.
#
#   tools/h264test/run.sh                       synthetic 320x240 frames at every QP
#   tools/h264test/run.sh QP a.jpg b.jpg        640x480 camera snapshots (http://<camera>/snapshot.jpg)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
fw="$here/../../firmware/esp32cam_onvif"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
cp "$here"/Arduino.h "$here"/app.h "$here"/main.cpp "$here"/replay.cpp "$fw"/h264.h "$fw"/h264.cpp "$work"/
args=("$@")
for i in "${!args[@]}"; do [[ $i -gt 0 ]] && args[$i]="$(cd "$(dirname "${args[$i]}")" && pwd)/$(basename "${args[$i]}")"; done
cd "$work"
if [[ $# -eq 0 ]]; then
  c++ -std=c++17 -O2 -DH264_HOST_TEST -I. -o enc main.cpp h264.cpp
  ./enc 2>/dev/null
  out=out.264 rec=rec.yuv
else
  c++ -std=c++17 -O2 -DH264_HOST_TEST -I. -o replay replay.cpp h264.cpp
  frames=("${args[0]}")
  for i in "${!args[@]}"; do
    [[ $i -eq 0 ]] && continue
    ffmpeg -v error -i "${args[$i]}" -f rawvideo -pix_fmt yuv420p -y "frame$i.yuv"
    frames+=("frame$i.yuv")
  done
  ./replay "${frames[@]}" 2>/dev/null
  out=rp.264 rec=rp_rec.yuv
fi
ffmpeg -v error -i "$out" -f rawvideo -pix_fmt yuv420p dec.yuv
if cmp -s dec.yuv "$rec"; then echo "PASS: decoder output matches the encoder bit for bit"; else echo "FAIL: decoder output differs"; exit 1; fi
