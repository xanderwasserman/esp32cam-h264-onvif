#!/usr/bin/env bash
# Builds the JPEG decoder (firmware/esp32cam_onvif/jpegdec.cpp) for this computer and checks it
# against ffmpeg's decoder on test pictures: ffmpeg's test pattern, plain and noisy, at two JPEG
# qualities, with 4:2:0 chroma; and, if cjpeg (libjpeg) is installed, with 4:2:2 chroma laid out as
# the camera does it, with and without restart markers. Needs ffmpeg.
#
#   tools/jpegtest/run.sh                 the generated pictures
#   tools/jpegtest/run.sh a.jpg b.jpg     640x480 JPEGs of your own (e.g. http://<camera>/snapshot.jpg)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
fw="$here/../../firmware/esp32cam_onvif"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
c++ -std=c++17 -O2 -I"$fw" -o "$work/test" "$here/test.cpp" "$fw/jpegdec.cpp"

files=()
for f in "$@"; do files+=("$(cd "$(dirname "$f")" && pwd)/$(basename "$f")"); done
cd "$work"
if [[ ${#files[@]} -eq 0 ]]; then
  for noise in 0 25; do
    ffmpeg -v error -f lavfi -i "testsrc2=size=640x480:rate=1,noise=alls=${noise}:allf=t" -frames:v 1 -y "src$noise.ppm"
    for q in 2 6; do
      name="pattern_420_noise${noise}_q${q}.jpg"
      ffmpeg -v error -i "src$noise.ppm" -pix_fmt yuvj420p -q:v "$q" -y "$name"
      files+=("$work/$name")
    done
    if command -v cjpeg >/dev/null; then
      for q in 90 60; do
        cjpeg -sample 2x1 -quality "$q" -outfile "pattern_422_noise${noise}_q${q}.jpg" "src$noise.ppm"
        files+=("$work/pattern_422_noise${noise}_q${q}.jpg")
      done
      cjpeg -sample 2x1 -quality 80 -restart 1 -outfile "pattern_422_noise${noise}_restarts.jpg" "src$noise.ppm"
      files+=("$work/pattern_422_noise${noise}_restarts.jpg")
    fi
  done
  command -v cjpeg >/dev/null || echo "(cjpeg not found: skipping the 4:2:2 pictures)"
fi
failed=0
for f in "${files[@]}"; do
  ffmpeg -v error -i "$f" -vf "scale=in_range=pc:out_range=tv:flags=accurate_rnd+full_chroma_int+bitexact,format=yuv420p" \
    -f rawvideo -y ref.yuv
  ./test "$f" ref.yuv || failed=1
done
exit $failed
