// Replays 640x480 I420 frames (e.g. camera snapshots decoded with ffmpeg) through the encoder at
// the QP from argv, as an IDR followed by P frames.
#include "app.h"
#include "h264.h"
#include <vector>
uint32_t g_millis = 1;
void h264TestRecon(const uint8_t **y, const uint8_t **u, const uint8_t **v);
void h264TestSetQp(int qp);
int main(int argc, char **argv) {
  const int W = 640, H = 480;
  int qp = atoi(argv[1]);
  std::vector<uint8_t> f(W * H * 3 / 2);
  FILE *out = fopen("rp.264", "wb"), *rec = fopen("rp_rec.yuv", "wb");
  h264Begin(W, H);
  int v = h264ViewerStart();
  for (int i = 2; i < argc; i++) {
    FILE *in = fopen(argv[i], "rb");
    fread(f.data(), 1, f.size(), in);
    fclose(in);
    g_millis += 200;
    h264TestSetQp(qp);
    h264EncodeFrame(f.data(), f.data() + W * H, f.data() + W * H * 5 / 4, i * 18000);
    AuView au;
    if (h264Next(v, au)) {
      for (int n = 0; n < au.nalCount; n++) {
        fwrite("\0\0\0\1", 1, 4, out);
        fwrite(au.data + au.off[n], 1, au.len[n], out);
      }
      h264Done(v, au.seq);
      const uint8_t *ry, *ru, *rv;
      h264TestRecon(&ry, &ru, &rv);
      fwrite(ry, 1, W * H, rec);
      fwrite(ru, 1, W * H / 4, rec);
      fwrite(rv, 1, W * H / 4, rec);
    }
  }
  fclose(out);
  fclose(rec);
}
