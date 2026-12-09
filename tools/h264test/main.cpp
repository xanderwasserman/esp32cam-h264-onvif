// Host test: encode synthetic and noisy frames at many QPs, decode with ffmpeg, and require the
// decoder's output to equal the encoder's own reconstruction exactly. The second half is a mostly
// still scene with a moving box, sensor-like noise and a slowly changing QP, so keyframes reuse
// macroblocks from the keyframe before.
#include "app.h"
#include "h264.h"
#include <vector>
#include <cmath>
uint32_t g_millis = 1;
void h264TestRecon(const uint8_t **y, const uint8_t **u, const uint8_t **v);
void h264TestSetQp(int qp);
int main(int argc, char **argv) {
  const int W = 320, H = 240, N = 160;
  std::vector<uint8_t> f(W * H * 2);
  FILE *out = fopen("out.264", "wb"), *rec = fopen("rec.yuv", "wb");
  h264Begin(W, H);
  int v = h264ViewerStart();
  srand(1);
  size_t total = 0;
  int written = 0;
  for (int i = 0; i < N; i++) {
    g_millis = 1 + i * 400;  // keyframe every 5 frames
    const bool still = i >= 80;
    h264TestSetQp(still ? 24 + ((i - 80) / 3) % 5 : (i * 7) % 52);
    for (int y = 0; y < H; y++)
      for (int x = 0; x < W; x++) {
        uint8_t *p = &f[(y * W + x) * 2];
        if (still) {
          int Y = 40 + (x * 150) / W + ((x * y) % 23) + ((x / 8 + y / 8) & 1) * 30 + rand() % 3;
          if (x >= 20 + (i - 80) * 2 && x < 60 + (i - 80) * 2 && y >= 100 && y < 140) Y = 220 - ((x + y) & 31);
          if (y >= 200 && x >= 200 && (i / 7) & 1) Y += 40;  // a patch that changes now and then
          p[0] = Y < 0 ? 0 : Y > 255 ? 255 : Y;
          p[1] = (x & 1) ? 110 + (y * 40) / H : 140 - (x * 30) / W;
          continue;
        }
        int Y = 16 + (x * 200) / W + (int)(20 * sin((x + y + i * 3) * 0.2));
        if (x >= 30 + i * 3 && x < 100 + i * 3 && y >= 60 && y < 150) Y = 235 - ((x * y) & 63);
        if (y > 200) Y = rand() % 256;                    // noise: big levels, escapes
        if (x < 40 && y < 40) Y = (i & 1) ? 0 : 255;      // flashing corner: extremes
        p[0] = Y < 0 ? 0 : Y > 255 ? 255 : Y;
        int c = (x & 1) ? 128 + (int)(100 * sin(y * 0.05 + i)) : 128 + (int)(100 * cos(x * 0.03 - i));
        if (y > 200) c = rand() % 256;
        p[1] = c;
      }
    // Planar I420 from the YUYV test pattern.
    std::vector<uint8_t> py(W * H), pu(W * H / 4), pv(W * H / 4);
    for (int k = 0; k < W * H; k++) py[k] = f[2 * k];
    for (int yy = 0; yy < H / 2; yy++)
      for (int xx = 0; xx < W / 2; xx++) {
        const uint8_t *a = &f[((2 * yy) * W + 2 * xx) * 2], *b = a + W * 2;
        pu[yy * W / 2 + xx] = (a[1] + b[1] + 1) >> 1;
        pv[yy * W / 2 + xx] = (a[3] + b[3] + 1) >> 1;
      }
    h264EncodeFrame(py.data(), pu.data(), pv.data(), i * 6000);
    AuView au;
    if (h264Next(v, au)) {
      for (int n = 0; n < au.nalCount; n++) {
        fwrite("\0\0\0\1", 1, 4, out);
        fwrite(au.data + au.off[n], 1, au.len[n], out);
        total += au.len[n];
      }
      h264Done(v, au.seq);
      const uint8_t *ry, *ru, *rv;
      h264TestRecon(&ry, &ru, &rv);
      fwrite(ry, 1, W * H, rec);
      fwrite(ru, 1, W * H / 4, rec);
      fwrite(rv, 1, W * H / 4, rec);
      written++;
    }
  }
  fprintf(stderr, "%d frames produced\n", written);
  fclose(out);
  fclose(rec);
  fprintf(stderr, "%d frames, %zu bytes\n", N, total);
}
