// Decodes a 640x480 JPEG with the firmware's decoder (firmware/esp32cam_onvif/jpegdec.cpp) and
// checks it against a reference decode (ffmpeg's, converted to video range, as yuv420p):
//   - both ways of keeping a strip (coefficients, and pixels) give the same picture;
//   - the luma's 2x2 means are within 1 of the decoded pixels' (exact when kept as pixels);
//   - the luma is within 2 levels of the reference almost everywhere, with no overall bias;
//   - the chroma has no overall bias beyond the two decoders' rounding conventions.
//
//   test <file.jpg> <reference.yuv>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "jpegdec.h"

static const int W = 640, H = 480, CW = W / 2, CH = H / 2;

static bool decode(const std::vector<uint8_t> &jpg, bool pixels, std::vector<uint8_t> &out, std::vector<uint8_t> &map) {
  const char *err = "";
  out.assign(W * H * 3 / 2, 0);
  map.assign(CW * CH, 0);
  std::vector<uint32_t> store(jpegStripWords(W));
  if (!jpegStart(jpg.data(), jpg.size(), W, H, &err)) {
    printf("FAIL: %s\n", err);
    return false;
  }
  for (int r = 0; r < H / 16; r++) {
    if (!jpegStrip(store.data(), &map[r * 8 * CW], pixels, &err)) {
      printf("FAIL: %s\n", err);
      return false;
    }
    for (int mbx = 0; mbx < W / 16; mbx++) {
      alignas(4) uint8_t y[256], u[64], v[64];
      jpegRenderMb(store.data(), mbx, y, u, v);
      for (int i = 0; i < 16; i++) memcpy(&out[(r * 16 + i) * W + mbx * 16], y + 16 * i, 16);
      for (int i = 0; i < 8; i++) {
        memcpy(&out[W * H + (r * 8 + i) * CW + mbx * 8], u + 8 * i, 8);
        memcpy(&out[W * H + CW * CH + (r * 8 + i) * CW + mbx * 8], v + 8 * i, 8);
      }
    }
  }
  return true;
}

static int mapError(const std::vector<uint8_t> &out, const std::vector<uint8_t> &map) {
  int worst = 0;
  for (int y = 0; y < CH; y++)
    for (int x = 0; x < CW; x++) {
      const uint8_t *p = &out[2 * y * W + 2 * x];
      const int mean = (p[0] + p[1] + p[W] + p[W + 1] + 2) >> 2, d = abs(mean - map[y * CW + x]);
      if (d > worst) worst = d;
    }
  return worst;
}

int main(int argc, char **argv) {
  if (argc != 3) {
    fprintf(stderr, "usage: test <file.jpg> <reference.yuv>\n");
    return 2;
  }
  std::vector<uint8_t> jpg, ref(W * H * 3 / 2);
  FILE *f = fopen(argv[1], "rb");
  for (int c; f && (c = fgetc(f)) != EOF;) jpg.push_back((uint8_t)c);
  if (f) fclose(f);
  f = fopen(argv[2], "rb");
  if (!f || fread(ref.data(), 1, ref.size(), f) != ref.size()) {
    printf("FAIL: can't read %s\n", argv[2]);
    return 1;
  }
  fclose(f);

  std::vector<uint8_t> a, b, ma, mb;
  if (!decode(jpg, false, a, ma) || !decode(jpg, true, b, mb)) return 1;
  bool ok = true;
  auto check = [&](bool cond, const char *what) {
    if (!cond) printf("FAIL: %s\n", what);
    ok = ok && cond;
  };
  check(a == b, "kept as coefficients and as pixels, the pictures differ");
  check(mapError(a, ma) <= 1, "2x2 means off by more than 1 (coefficients)");
  check(mapError(b, mb) == 0, "2x2 means not exact (pixels)");

  long far = 0;
  int worst = 0;
  double bias[3] = {0, 0, 0};
  for (int i = 0; i < W * H * 3 / 2; i++) {
    // ffmpeg clips to 0..255 before converting to video range, so its pictures stay within it;
    // jpegdec converts first, so overshoot at hard edges can go past it, as players allow (they
    // clip it when they show the picture). Compare what is shown.
    const int lo = 16, hi = i < W * H ? 235 : 240;
    const int v = a[i] < lo ? lo : a[i] > hi ? hi : a[i];
    const int p = i < W * H ? 0 : i < W * H + CW * CH ? 1 : 2, d = v - ref[i];
    bias[p] += d;
    if (p == 0 && abs(d) > 2) far++;
    if (p == 0 && abs(d) > worst) worst = abs(d);
  }
  bias[0] /= W * H;
  bias[1] /= CW * CH;
  bias[2] /= CW * CH;
  // The fast (AAN) inverse DCT is a little less exact than ffmpeg's on dense blocks, as libjpeg's
  // "ifast" is. ffmpeg maps chroma 0..255 onto 16..240 (neutral 128 -> 128.44); jpegdec keeps 128
  // neutral.
  check(far <= W * H / 100, "luma more than 2 levels from the reference in over 1% of pixels");
  check(worst <= 8, "luma more than 8 levels from the reference");
  check(bias[0] > -0.25 && bias[0] < 0.25, "luma biased against the reference");
  check(bias[1] > -0.75 && bias[1] < 0.25 && bias[2] > -0.75 && bias[2] < 0.25, "chroma biased against the reference");
  const char *name = strrchr(argv[1], '/') ? strrchr(argv[1], '/') + 1 : argv[1];
  printf("%s %s: luma bias %+.2f, %ld pixels > 2 off (worst %d); chroma bias %+.2f %+.2f\n", ok ? "PASS" : "FAIL",
         name, bias[0], far, worst, bias[1], bias[2]);
  return ok ? 0 : 1;
}
