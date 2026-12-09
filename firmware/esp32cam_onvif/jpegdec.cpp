// Fast baseline JPEG decoder for the H.264 encoder. See jpegdec.h.
//
// Huffman codes up to 9 bits (with their value bits, for DC and most AC) are decoded with one table
// lookup; longer ones (rare) with the usual max-code search. The inverse DCT is the AAN integer
// algorithm (as in libjpeg's "ifast"), with the AAN scale factors folded into the dequantization
// tables, and shortcuts for sparse blocks, which are most of them.

#pragma GCC optimize("O2")

#include "jpegdec.h"
#include <math.h>
#include <string.h>

#if __has_include("esp_attr.h")
#include "esp_attr.h"
#else
#define IRAM_ATTR
#define DRAM_ATTR
#endif
// Code stays in flash: the decoder runs on core 1, whose cache has little else to hold, so it runs
// as fast as from IRAM, and the IRAM is worth more as memory (camera.cpp).
#define HOT

namespace {

struct Huff {
  uint8_t lookLen[512];  // by the next 9 bits: code length, or 0 if the code is longer
  uint8_t lookSym[512];
  int32_t maxcode[18];   // largest code of each length, -1 if none
  int32_t valoff[17];    // symbol index = code + valoff[length]
  uint8_t vals[256];
};

struct Comp {
  uint8_t id, h, v, tq, td, ta;
  int pred;
  // The DC's multiplier and offset (the luma's shift to video range), with 6 more fraction bits
  // than the others: an error in it shifts the whole picture's levels.
  int32_t qdc, dcOff;
};

struct Dec {
  const uint8_t *p, *end;
  uint32_t buf;  // next bits, most significant first
  int bits;
  bool marker;   // reached a marker; feeding zeros
  Huff dc[2], ac[2];
  // For the AC tables, by the next 9 bits, when the code and its value bits both fit in them:
  // value << 8 | run << 4 | bits used. A value of 0 means end of block (run 0) or 16 zeros (run 15).
  int16_t fastAc[2][512];
  // For the DC tables, the same when the code and its value bits fit in 9 bits: value << 4 | bits used.
  int16_t fastDc[2][512];
  uint8_t qraw[4][64];  // quantization tables, natural order
  bool qok[4];
  int32_t qm[3][64];    // per component: dequantization multipliers, AAN and range scale folded in
  Comp comp[3];
  int ncomp, w, h, dri;
  // Progress through the scan.
  int mcusX, mcusY, mcuV, my, mcuCount;
  int mapStride;
};

}  // namespace

static DRAM_ATTR Dec s_d;
static DRAM_ATTR uint16_t s_aan[64];
static bool s_init = false;

static const DRAM_ATTR uint8_t kNatural[64] = {
    0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
    41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
    30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};

static DRAM_ATTR uint8_t s_zigzagIndex[64];  // natural position -> zigzag index

static void initTables() {
  for (int k = 0; k < 64; k++) s_zigzagIndex[kNatural[k]] = k;
  // AAN scale factors: 16384 * s(row) * s(col), s(0) = 1, s(k) = cos(k*pi/16) * sqrt(2).
  for (int i = 0; i < 8; i++)
    for (int j = 0; j < 8; j++) {
      double si = i ? cos(i * M_PI / 16) * M_SQRT2 : 1.0, sj = j ? cos(j * M_PI / 16) * M_SQRT2 : 1.0;
      s_aan[i * 8 + j] = (uint16_t)lround(16384.0 * si * sj);
    }
  s_init = true;
}

static bool buildHuff(Huff &t, const uint8_t *counts, const uint8_t *vals, int nvals, int16_t *fastAc,
                      int16_t *fastDc) {
  if (nvals > 256) return false;
  memcpy(t.vals, vals, nvals);
  memset(t.lookLen, 0, sizeof t.lookLen);
  int code = 0, k = 0;
  for (int len = 1; len <= 16; len++) {
    int n = counts[len - 1];
    t.valoff[len] = k - code;
    for (int i = 0; i < n; i++, k++, code++) {
      if (code >= (1 << len)) return false;
      if (len <= 9) {
        int shift = 9 - len, base = code << shift;
        for (int j = 0; j < (1 << shift); j++) {
          t.lookLen[base + j] = len;
          t.lookSym[base + j] = vals[k];
        }
      }
    }
    t.maxcode[len] = n ? code - 1 : -1;
    code <<= 1;
  }
  t.maxcode[17] = 0x7FFFFFFF;
  for (int look = 0; fastAc && look < 512; look++) {
    int len = t.lookLen[look], rs = t.lookSym[look], run = rs >> 4, sz = rs & 15;
    int16_t f = 0;
    if (len && !sz) {
      f = (run == 15 ? 0xF0 : 0) | len;
    } else if (len && len + sz <= 9) {
      int v = ((look << len) & 0x1FF) >> (9 - sz);
      if (v < (1 << (sz - 1))) v += 1 - (1 << sz);
      if (v >= -128 && v <= 127) f = (int16_t)(v * 256 + (run << 4) + len + sz);
    }
    fastAc[look] = f;
  }
  for (int look = 0; fastDc && look < 512; look++) {
    int len = t.lookLen[look], sz = t.lookSym[look];
    int16_t f = 0;
    if (len && sz <= 11 && len + sz <= 9) {
      int v = sz ? ((look << len) & 0x1FF) >> (9 - sz) : 0;
      if (sz && v < (1 << (sz - 1))) v += 1 - (1 << sz);
      f = (int16_t)(v * 16 + len + sz);
    }
    fastDc[look] = f;
  }
  return true;
}

// ---------------------------------------------------------------------------------------------
// Entropy decoding

static inline HOT void fill(Dec &d) {
  // Usually two ordinary bytes (no 0xFF) at once.
  if (d.bits <= 16 && !d.marker && d.p + 2 <= d.end && d.p[0] != 0xFF && d.p[1] != 0xFF) {
    d.buf |= (uint32_t)(d.p[0] << 8 | d.p[1]) << (16 - d.bits);
    d.p += 2;
    d.bits += 16;
  }
  while (d.bits <= 24) {
    uint32_t b = 0;
    if (!d.marker && d.p < d.end) {
      b = *d.p;
      if (b == 0xFF) {
        uint8_t c = d.p + 1 < d.end ? d.p[1] : 0xD9;
        if (c == 0) {
          d.p += 2;  // stuffed zero after FF
        } else {
          d.marker = true;  // leave the marker for the restart logic
          b = 0;
        }
      } else {
        d.p++;
      }
    }
    d.buf |= b << (24 - d.bits);
    d.bits += 8;
  }
}

// Decodes one block's coefficients (dequantized, natural order) into c[64], which must be zero.
// Only entries up to the returned zigzag index are written, and with LIST, the positions of those
// after the DC (in zigzag order) go into zl, *n of them.
// Returns the highest zigzag index with a coefficient (0 = DC only), or -1 on a corrupt stream.
template <bool LIST = false>
static HOT int decodeBlock(Dec &d, Comp &cp, int32_t *c, int &zor, uint8_t *zl = nullptr, int *n = nullptr) {
  // The bit buffer lives in registers for the whole block (the coefficient stores could alias d).
  uint32_t buf = d.buf;
  int bits = d.bits;
  auto refill = [&]() {
    d.buf = buf;
    d.bits = bits;
    fill(d);
    buf = d.buf;
    bits = d.bits;
  };
  auto slowHuff = [&](const Huff &t) -> int {
    if (bits < 16) refill();
    uint32_t look = buf >> 23;
    int len = t.lookLen[look];
    if (len) {
      buf <<= len;
      bits -= len;
      return t.lookSym[look];
    }
    for (len = 10; len <= 16; len++) {
      int32_t code = buf >> (32 - len);
      if (code <= t.maxcode[len]) {
        buf <<= len;
        bits -= len;
        return t.vals[(code + t.valoff[len]) & 0xFF];
      }
    }
    return -1;
  };
  auto extend = [&](int sz) -> int {
    if (!sz) return 0;
    if (bits < sz) refill();
    int v = buf >> (32 - sz);
    buf <<= sz;
    bits -= sz;
    return v < (1 << (sz - 1)) ? v - (1 << sz) + 1 : v;
  };

  const int32_t *qm = d.qm[&cp - d.comp];
  if (bits < 16) refill();
  const int fd = d.fastDc[cp.td][buf >> 23];
  int s;
  if (fd) {
    buf <<= fd & 15;
    bits -= fd & 15;
    cp.pred += fd >> 4;
  } else {
    s = slowHuff(d.dc[cp.td]);
    if (s < 0 || s > 11) return -1;
    cp.pred += extend(s);
  }
  c[0] = (cp.pred * cp.qdc + cp.dcOff) >> 6;
  int last = 0, zo = 0, nl = 0;
  const Huff &ac = d.ac[cp.ta];
  const int16_t *fast = d.fastAc[cp.ta];
  for (int k = 1; k < 64;) {
    if (bits < 16) refill();
    int f = fast[buf >> 23];
    if (f) {
      int used = f & 15;
      buf <<= used;
      bits -= used;
      int v = f >> 8;
      if (v) {
        k += (f >> 4) & 15;
        if (k > 63) return -1;
        int z = kNatural[k];
        c[z] = v * qm[z];
        zo |= z;
        if (LIST) zl[nl++] = z;
        last = k++;
      } else if (f & 0xF0) {
        k += 16;
      } else {
        break;  // end of block
      }
      continue;
    }
    int rs = slowHuff(ac);
    if (rs < 0) return -1;
    int r = rs >> 4;
    s = rs & 15;
    if (s) {
      k += r;
      if (k > 63) return -1;
      int z = kNatural[k];
      c[z] = extend(s) * qm[z];
      zo |= z;
      if (LIST) zl[nl++] = z;
      last = k++;
    } else if (r == 15) {
      k += 16;
    } else {
      break;  // end of block
    }
  }
  d.buf = buf;
  d.bits = bits;
  zor = zo;
  if (LIST) *n = nl;
  return last;
}

// ---------------------------------------------------------------------------------------------
// Inverse DCT (AAN). Input is dequantized with the AAN scale (2 extra fraction bits); output
// is 8x8 pixels.

#define FIX_1_082392200 277
#define FIX_1_414213562 362
#define FIX_1_847759065 473
#define FIX_2_613125930 669
#define MUL(v, c) (((v) * (c)) >> 8)

static inline uint32_t clamp8(int v) {
  return v < 0 ? 0 : v > 255 ? 255 : v;
}

// Output goes out as whole 32-bit words (out is 4-byte aligned), so it may be in IRAM, which only
// takes 32-bit accesses.
static inline void put8(uint8_t *o, uint32_t a, uint32_t b) {
  ((uint32_t *)o)[0] = a;
  ((uint32_t *)o)[1] = b;
}

// The transforms below write ROWS rows: 8, or 4 for 4:2:2 chroma, where each output row is the
// average of two rows of the block (made 4:2:0 on the way, before rounding). The row pairs are
// summed after the column pass, so the row pass does half the work and shifts one bit more.
template <int ROWS> struct Scale {
  // 2 fraction bits from dequantization and 3 from the two 1-D passes (+1 for summed row pairs);
  // +128 level shift, + half for rounding.
  static constexpr int SH = ROWS == 8 ? 5 : 6;
  static constexpr int32_t BIAS = (128 << SH) + (1 << (SH - 1));
};

// Column outputs o[0..7] into ws (stride 'ws' columns), as 8 rows or 4 summed pairs.
template <int ROWS>
static inline void putColumn(int32_t *w, int stride, int32_t o0, int32_t o1, int32_t o2, int32_t o3, int32_t o4,
                             int32_t o5, int32_t o6, int32_t o7) {
  if (ROWS == 8) {
    w[0] = o0;
    w[stride] = o1;
    w[2 * stride] = o2;
    w[3 * stride] = o3;
    w[4 * stride] = o4;
    w[5 * stride] = o5;
    w[6 * stride] = o6;
    w[7 * stride] = o7;
  } else {
    w[0] = o0 + o1;
    w[stride] = o2 + o3;
    w[2 * stride] = o4 + o5;
    w[3 * stride] = o6 + o7;
  }
}

// 1-D 8-point AAN inverse DCT (inputs in natural order). Callers pass literal zeros for inputs they
// know are zero, and the compiler drops that arithmetic: the result is the same either way.
static inline __attribute__((always_inline)) void tx8(int32_t i0, int32_t i1, int32_t i2, int32_t i3, int32_t i4,
                                                      int32_t i5, int32_t i6, int32_t i7, int32_t *o) {
  int32_t t10 = i0 + i4, t11 = i0 - i4, t13 = i2 + i6, t12 = MUL(i2 - i6, FIX_1_414213562) - t13;
  const int32_t e0 = t10 + t13, e3 = t10 - t13, e1 = t11 + t12, e2 = t11 - t12;
  const int32_t z13 = i5 + i3, z10 = i5 - i3, z11 = i1 + i7, z12 = i1 - i7;
  const int32_t t7 = z11 + z13;
  t11 = MUL(z11 - z13, FIX_1_414213562);
  const int32_t z5 = MUL(z10 + z12, FIX_1_847759065);
  t10 = MUL(z12, FIX_1_082392200) - z5;
  t12 = MUL(z10, -FIX_2_613125930) + z5;
  const int32_t t6 = t12 - t7, t5 = t11 - t6, t4 = t10 + t5;
  o[0] = e0 + t7;
  o[1] = e1 + t6;
  o[2] = e2 + t5;
  o[3] = e3 - t4;
  o[4] = e3 + t4;
  o[5] = e2 - t5;
  o[6] = e1 - t6;
  o[7] = e0 - t7;
}

// 2-D inverse DCT of a block whose coefficients are all in the first NC columns and NR rows
// (4 or 8 each), writing ROWS rows of pixels.
template <int ROWS, int NC, int NR>
static HOT void idct(const int32_t *in, uint8_t *out, int stride) {
  constexpr int SH = Scale<ROWS>::SH;
  int32_t ws[ROWS * NC];
  for (int col = 0; col < NC; col++) {
    const int32_t *p = in + col;
    const int32_t a1 = p[8], a2 = p[16], a3 = p[24];
    const int32_t a4 = NR == 8 ? p[32] : 0, a5 = NR == 8 ? p[40] : 0, a6 = NR == 8 ? p[48] : 0,
                  a7 = NR == 8 ? p[56] : 0;
    int32_t *w = ws + col;
    if (!(a1 | a2 | a3 | a4 | a5 | a6 | a7)) {
      const int32_t dc = p[0] * (8 / ROWS);
      for (int r = 0; r < ROWS; r++) w[r * NC] = dc;
      continue;
    }
    int32_t o[8];
    if (NR == 8)
      tx8(p[0], a1, a2, a3, a4, a5, a6, a7, o);
    else
      tx8(p[0], a1, a2, a3, 0, 0, 0, 0, o);
    putColumn<ROWS>(w, NC, o[0], o[1], o[2], o[3], o[4], o[5], o[6], o[7]);
  }
  for (int row = 0; row < ROWS; row++) {
    const int32_t *w = ws + row * NC;
    uint8_t *op = out + row * stride;
    // The level shift and rounding ride on the DC input, which reaches every output unscaled.
    const int32_t b0 = w[0] + Scale<ROWS>::BIAS, b1 = w[1], b2 = w[2], b3 = w[3];
    const int32_t b4 = NC == 8 ? w[4] : 0, b5 = NC == 8 ? w[5] : 0, b6 = NC == 8 ? w[6] : 0,
                  b7 = NC == 8 ? w[7] : 0;
    if (!(b1 | b2 | b3 | b4 | b5 | b6 | b7)) {
      uint32_t v = clamp8(b0 >> SH) * 0x01010101u;
      put8(op, v, v);
      continue;
    }
    int32_t o[8];
    if (NC == 8)
      tx8(b0, b1, b2, b3, b4, b5, b6, b7, o);
    else
      tx8(b0, b1, b2, b3, 0, 0, 0, 0, o);
    put8(op,
         clamp8(o[0] >> SH) | clamp8(o[1] >> SH) << 8 | clamp8(o[2] >> SH) << 16 | clamp8(o[3] >> SH) << 24,
         clamp8(o[4] >> SH) | clamp8(o[5] >> SH) << 8 | clamp8(o[6] >> SH) << 16 | clamp8(o[7] >> SH) << 24);
  }
}

// The odd half of the 1-D AAN transform for an input with only coefficient 1 set, as idct() computes
// it, in output order. Lets blocks with only coefficients 0, 1 and 8 skip the full transform with
// exactly the same result: out[y][x] = c0 + k8[y] + k1[x].
static inline void odd1(int32_t a, int32_t *k) {
  int32_t z5 = MUL(a, FIX_1_847759065);
  int32_t t10 = MUL(a, FIX_1_082392200) - z5, t11 = MUL(a, FIX_1_414213562);
  int32_t t6 = z5 - a, t5 = t11 - t6, t4 = t10 + t5;
  k[0] = a;
  k[1] = t6;
  k[2] = t5;
  k[3] = -t4;
  k[4] = t4;
  k[5] = -t5;
  k[6] = -t6;
  k[7] = -a;
}

static inline int32_t iabs(int32_t v) {
  return v < 0 ? -v : v;
}

static inline int32_t maxAbs4(const int32_t *k) {
  int32_t a = iabs(k[0]), b = iabs(k[1]), c = iabs(k[2]), d = iabs(k[3]);
  a = a > b ? a : b;
  c = c > d ? c : d;
  return a > c ? a : c;
}

// Blocks with only coefficients 0, 1 and 8: out[y][x] = c0 + k8[y] + k1[x].
template <int ROWS>
static inline HOT void separable(int32_t c0, int32_t c1, int32_t c8, uint8_t *out, int stride) {
  constexpr int SH = Scale<ROWS>::SH;
  constexpr int M = 8 / ROWS;  // 2 when row pairs are summed
  int32_t kx[8], ky[8], base[ROWS];
  odd1(c1, kx);
  odd1(c8, ky);
  for (int x = 0; x < 8; x++) kx[x] *= M;
  for (int r = 0; r < ROWS; r++) base[r] = M * c0 + Scale<ROWS>::BIAS + (M == 1 ? ky[r] : ky[2 * r] + ky[2 * r + 1]);
  // odd1() outputs are +-a, +-t6, +-t5, +-t4, so these bound every row and column term.
  const int32_t bx = maxAbs4(kx), by = M * maxAbs4(ky);
  const int32_t mid = M * c0 + Scale<ROWS>::BIAS;
  if (mid - bx - by >= 0 && mid + bx + by < (256 << SH)) {
    // No pixel needs clamping: two pixels per 32-bit add, in 16-bit lanes (each lane stays in
    // 0..2^(8+SH)-1, so nothing carries between lanes and the shifts land each pixel in its byte).
    const uint32_t ka = (uint32_t)kx[0] + ((uint32_t)kx[2] << 16), kb = (uint32_t)kx[1] + ((uint32_t)kx[3] << 16);
    const uint32_t kc = (uint32_t)kx[4] + ((uint32_t)kx[6] << 16), kd = (uint32_t)kx[5] + ((uint32_t)kx[7] << 16);
    for (int r = 0; r < ROWS; r++) {
      const uint32_t b2 = (uint32_t)base[r] * 0x10001u;
      put8(out + r * stride,
           (((b2 + ka) >> SH) & 0x00FF00FFu) | ((((b2 + kb) >> SH) & 0x00FF00FFu) << 8),
           (((b2 + kc) >> SH) & 0x00FF00FFu) | ((((b2 + kd) >> SH) & 0x00FF00FFu) << 8));
    }
    return;
  }
  for (int r = 0; r < ROWS; r++) {
    const int32_t b = base[r];
    put8(out + r * stride,
         clamp8((b + kx[0]) >> SH) | clamp8((b + kx[1]) >> SH) << 8 | clamp8((b + kx[2]) >> SH) << 16 |
             clamp8((b + kx[3]) >> SH) << 24,
         clamp8((b + kx[4]) >> SH) | clamp8((b + kx[5]) >> SH) << 8 | clamp8((b + kx[6]) >> SH) << 16 |
             clamp8((b + kx[7]) >> SH) << 24);
  }
}

// 2x2 pixel sums of four bytes in each of two rows: two 16-bit lanes, columns (0,1) and (2,3).
static inline uint32_t pairSums(uint32_t a, uint32_t b) {
  return (a & 0x00FF00FF) + ((a >> 8) & 0x00FF00FF) + (b & 0x00FF00FF) + ((b >> 8) & 0x00FF00FF);
}

// Stores an 8x8 luma block (tmp, stride 8) and its 2x2 means (4 rows of 4, rounded like the encoder's).
static inline HOT void emitLuma(const uint8_t *tmp, uint8_t *out, int stride, uint8_t *map, int mstride) {
  const uint32_t *t = (const uint32_t *)tmp;
  for (int r = 0; r < 4; r++, t += 4) {
    const uint32_t a0 = t[0], a1 = t[1], b0 = t[2], b1 = t[3];
    put8(out + 2 * r * stride, a0, a1);
    put8(out + (2 * r + 1) * stride, b0, b1);
    const uint32_t w0 = pairSums(a0, b0) + 0x00020002u, w1 = pairSums(a1, b1) + 0x00020002u;
    *(uint32_t *)(map + r * mstride) =
        ((w0 >> 2) & 0xFF) | ((w0 >> 18) & 0xFF) << 8 | ((w1 >> 2) & 0xFF) << 16 | ((w1 >> 18) & 0xFF) << 24;
  }
}

// Coefficients of the block being decoded; kept all zero between blocks (only the entries a block
// used are cleared after it, which is usually one or two).
static DRAM_ATTR int32_t s_coef[64];

// Writes a block's pixels (ROWS rows, see Scale) from its coefficients c (dequantized, natural
// order): last is the zigzag index of the last one, zor the OR of their positions (bit 2 = a column
// >= 4, bit 5 = a row >= 4). With a map (luma only), also its 2x2 means. Sparse blocks (most of
// them) skip the full transform.
template <int ROWS>
static inline HOT void renderBlock(const int32_t *c, int last, int zor, uint8_t *out, int stride, uint8_t *map,
                                   int mstride) {
  if (last == 0) {
    // (2 c0 + BIAS<4>) >> 6 == (c0 + BIAS<8>) >> 5, so this serves both.
    uint32_t v = clamp8((c[0] + Scale<8>::BIAS) >> 5) * 0x01010101u;
    for (int r = 0; r < ROWS; r++) put8(out + r * stride, v, v);
    if (ROWS == 8 && map)
      for (int r = 0; r < 4; r++) *(uint32_t *)(map + r * mstride) = v;
    return;
  }
  // With a map, render to tmp first, then store it and its means together.
  alignas(4) uint8_t tmp[64];
  const bool mapped = ROWS == 8 && map;
  uint8_t *o = mapped ? tmp : out;
  const int os = mapped ? 8 : stride;
  if (last <= 2) {
    separable<ROWS>(c[0], c[1], c[8], o, os);
  } else if (!(zor & 0x24)) {
    idct<ROWS, 4, 4>(c, o, os);
  } else if (!(zor & 0x04)) {
    idct<ROWS, 4, 8>(c, o, os);
  } else if (!(zor & 0x20)) {
    idct<ROWS, 8, 4>(c, o, os);
  } else {
    idct<ROWS, 8, 8>(c, o, os);
  }
  if (mapped) emitLuma(tmp, out, stride, map, mstride);
}

// The 2x2 means of the block's pixels, computed from its coefficients without the pixels: the
// pair sums of the 1-D transform's outputs (o0+o1, o2+o3, o4+o5, o6+o7) simplify to
// A + C, B + D, B - D, A - C below, half its work. Rounding and clamping happen once per mean, not
// per pixel, so a mean can differ by 1 from the mean of the decoded pixels (more where pixels clip),
// which change detection doesn't notice.
static inline __attribute__((always_inline)) void pairs8(int32_t i0, int32_t i1, int32_t i2, int32_t i3,
                                                         int32_t i5, int32_t i6, int32_t i7, int32_t *o) {
  const int32_t m = MUL(i2 - i6, FIX_1_414213562);
  const int32_t A = 2 * i0 + m, B = 2 * i0 - m;
  const int32_t z10 = i5 - i3, z12 = i1 - i7;
  const int32_t z5 = MUL(z10 + z12, FIX_1_847759065);
  const int32_t C = MUL(z10, -FIX_2_613125930) + z5, D = z5 - MUL(z12, FIX_1_082392200);
  o[0] = A + C;
  o[1] = B + D;
  o[2] = B - D;
  o[3] = A - C;
}

template <int NC, int NR>
static HOT void mapIdct(const int32_t *in, uint8_t *map, int mstride) {
  // Each mean is (sum of 4 transform outputs + 4 * (128 << 5) + 64) >> 7; the row pass's pair sums
  // count its DC input twice, so it carries half of that.
  constexpr int32_t K = (4 * (128 << 5) + 64) / 2;
  int32_t ws[4 * NC];
  for (int col = 0; col < NC; col++) {
    const int32_t *p = in + col;
    const int32_t a1 = p[8], a2 = p[16], a3 = p[24];
    const int32_t a5 = NR == 8 ? p[40] : 0, a6 = NR == 8 ? p[48] : 0, a7 = NR == 8 ? p[56] : 0;
    int32_t *w = ws + col;
    if (!(a1 | a2 | a3 | a5 | a6 | a7)) {
      // (Coefficient 4 of a column, or of a row, adds nothing to the pair sums.)
      const int32_t dc = 2 * p[0];
      for (int r = 0; r < 4; r++) w[r * NC] = dc;
      continue;
    }
    int32_t o[4];
    pairs8(p[0], a1, a2, a3, a5, a6, a7, o);
    for (int r = 0; r < 4; r++) w[r * NC] = o[r];
  }
  for (int row = 0; row < 4; row++) {
    const int32_t *w = ws + row * NC;
    const int32_t b0 = w[0] + K, b1 = w[1], b2 = w[2], b3 = w[3];
    const int32_t b5 = NC == 8 ? w[5] : 0, b6 = NC == 8 ? w[6] : 0, b7 = NC == 8 ? w[7] : 0;
    uint32_t v;
    if (!(b1 | b2 | b3 | b5 | b6 | b7)) {
      v = clamp8((2 * b0) >> 7) * 0x01010101u;
    } else {
      int32_t o[4];
      pairs8(b0, b1, b2, b3, b5, b6, b7, o);
      v = clamp8(o[0] >> 7) | clamp8(o[1] >> 7) << 8 | clamp8(o[2] >> 7) << 16 | clamp8(o[3] >> 7) << 24;
    }
    *(uint32_t *)(map + row * mstride) = v;
  }
}

// Strip store (32-bit words, so it may be in IRAM):
//   [0] mcusX | mcuV << 8
//   [1 .. 1 + MCUs) one word per MCU of the strip (in decoding order): where its blocks start | a
//     bit per block (luma blocks, then Cb, Cr) at 16 + block if that block is stored as pixels;
//   then the blocks. A block is its pixels (8 rows of 8, or 4 for 4:2:2 chroma, see Scale) or, if
//   that's smaller, its coefficients: value << 7 | last << 6 | position, DC first (even if 0).
// So a strip never needs more words than its pixels, plus the headers.
size_t jpegStripWords(int width) {
  const int mbs = width / 16;
  return 1 + 2 * mbs + mbs * (256 + 128) / 4;
}

// Decodes a block into the store at w, as pixels if asked to or if they're smaller; returns false
// on corrupt data. Luma also writes its means.
template <int ROWS>
static inline HOT bool storeBlock(Dec &d, Comp &cp, uint32_t *&w, uint32_t &header, int bit, uint8_t *map,
                                  bool pixels) {
  int32_t *c = s_coef;
  uint8_t zl[64];
  int n, zor;
  const int last = decodeBlock<true>(d, cp, c, zor, zl, &n);
  if (last < 0) {
    memset(c, 0, sizeof s_coef);
    return false;
  }
  constexpr int cap = ROWS * 2;  // words of pixels
  if (!pixels && n < cap) {
    if (map) {
      if (last == 0) {
        const uint32_t v = clamp8((c[0] + Scale<8>::BIAS) >> 5) * 0x01010101u;
        for (int r = 0; r < 4; r++) *(uint32_t *)(map + r * d.mapStride) = v;
      } else if (!(zor & 0x24)) {
        mapIdct<4, 4>(c, map, d.mapStride);
      } else if (!(zor & 0x04)) {
        mapIdct<4, 8>(c, map, d.mapStride);
      } else if (!(zor & 0x20)) {
        mapIdct<8, 4>(c, map, d.mapStride);
      } else {
        mapIdct<8, 8>(c, map, d.mapStride);
      }
    }
    uint32_t *o = w;
    *o++ = (uint32_t)c[0] << 7;
    c[0] = 0;
    for (int i = 0; i < n; i++) {
      const int z = zl[i];
      *o++ = (uint32_t)c[z] << 7 | z;
      c[z] = 0;
    }
    o[-1] |= 1u << 6;  // last
    w = o;
  } else {
    renderBlock<ROWS>(c, last, zor, (uint8_t *)w, 8, map, d.mapStride);
    c[0] = 0;
    for (int i = 0; i < n; i++) c[zl[i]] = 0;
    header |= 1u << (16 + bit);
    w += cap;
  }
  return true;
}

// Writes a stored block's pixels; returns the next block.
template <int ROWS>
static inline HOT const uint32_t *renderStored(const uint32_t *b, bool pixels, uint8_t *out, int stride) {
  if (pixels) {
    for (int r = 0; r < ROWS; r++) put8(out + r * stride, b[2 * r], b[2 * r + 1]);
    return b + 2 * ROWS;
  }
  int32_t c[64];
  memset(c, 0, sizeof c);
  int last = 0, zor = 0;
  uint32_t e;
  do {
    e = *b++;
    const int z = e & 63;
    c[z] = (int32_t)e >> 7;
    zor |= z;
    if (s_zigzagIndex[z] > last) last = s_zigzagIndex[z];
  } while (!(e & (1u << 6)));
  renderBlock<ROWS>(c, last, zor, out, stride, nullptr, 0);
  return b;
}

void jpegRenderMb(const uint32_t *store, int mbx, uint8_t *y, uint8_t *u, uint8_t *v) {
  const int mcusX = store[0] & 0xFF, mcuV = (store[0] >> 8) & 0xFF;
  const uint32_t *headers = store + 1, *data = store + 1 + 2 * mcusX;
  if (mcuV == 2) {
    const uint32_t h = headers[mbx];
    const uint32_t *b = data + (h & 0xFFFF);
    for (int i = 0; i < 4; i++) b = renderStored<8>(b, h >> (16 + i) & 1, y + (i >> 1) * 128 + (i & 1) * 8, 16);
    b = renderStored<8>(b, h >> 20 & 1, u, 8);
    renderStored<8>(b, h >> 21 & 1, v, 8);
  } else {
    for (int k = 0; k < 2; k++) {
      const uint32_t h = headers[k * mcusX + mbx];
      const uint32_t *b = data + (h & 0xFFFF);
      for (int i = 0; i < 2; i++) b = renderStored<8>(b, h >> (16 + i) & 1, y + k * 128 + i * 8, 16);
      b = renderStored<4>(b, h >> 18 & 1, u + k * 32, 8);
      renderStored<4>(b, h >> 19 & 1, v + k * 32, 8);
    }
  }
}

// ---------------------------------------------------------------------------------------------

static bool fail(const char **err, const char *why) {
  if (err) *err = why;
  return false;
}

bool jpegStart(const uint8_t *jpg, size_t len, int width, int height, const char **err) {
  if (!s_init) initTables();
  Dec &d = s_d;
  d.ncomp = 0;
  d.dri = 0;
  d.w = d.h = 0;
  memset(d.qok, 0, sizeof d.qok);
  if (len < 4 || jpg[0] != 0xFF || jpg[1] != 0xD8) return fail(err, "not a JPEG");
  const uint8_t *p = jpg + 2, *end = jpg + len;

  // Headers, up to the start of scan.
  for (;;) {
    while (p < end && *p != 0xFF) p++;
    while (p < end && *p == 0xFF) p++;
    if (p + 3 > end) return fail(err, "truncated header");
    uint8_t m = *p++;
    if (m == 0xD9) return fail(err, "no image data");
    if (m == 0x01 || (m >= 0xD0 && m <= 0xD7)) continue;
    int L = (p[0] << 8) | p[1];
    if (L < 2 || p + L > end) return fail(err, "bad segment length");
    const uint8_t *s = p + 2, *se = p + L;
    p += L;
    if (m == 0xDB) {
      while (s < se) {
        int pq = *s >> 4, tq = *s & 15;
        s++;
        if (pq || tq > 3 || s + 64 > se) return fail(err, "unsupported quantization table");
        for (int k = 0; k < 64; k++) d.qraw[tq][kNatural[k]] = s[k];
        d.qok[tq] = true;
        s += 64;
      }
    } else if (m == 0xC4) {
      while (s + 17 <= se) {
        int tc = *s >> 4, th = *s & 15;
        const uint8_t *counts = s + 1;
        int n = 0;
        for (int i = 0; i < 16; i++) n += counts[i];
        if (th > 1 || tc > 1 || s + 17 + n > se) return fail(err, "unsupported Huffman table");
        if (!buildHuff(tc ? d.ac[th] : d.dc[th], counts, s + 17, n, tc ? d.fastAc[th] : nullptr,
                       tc ? nullptr : d.fastDc[th])) return fail(err, "bad Huffman table");
        s += 17 + n;
      }
    } else if (m == 0xC0 || m == 0xC1) {
      if (L < 17 || s[0] != 8) return fail(err, "unsupported frame");
      d.h = (s[1] << 8) | s[2];
      d.w = (s[3] << 8) | s[4];
      d.ncomp = s[5];
      if (d.ncomp != 3) return fail(err, "not a colour JPEG");
      for (int i = 0; i < 3; i++) {
        d.comp[i].id = s[6 + 3 * i];
        d.comp[i].h = s[7 + 3 * i] >> 4;
        d.comp[i].v = s[7 + 3 * i] & 15;
        d.comp[i].tq = s[8 + 3 * i] & 3;
      }
    } else if (m >= 0xC2 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC) {
      return fail(err, "progressive or arithmetic JPEG");
    } else if (m == 0xDD) {
      d.dri = (s[0] << 8) | s[1];
    } else if (m == 0xDA) {
      int ns = s[0];
      if (ns != 3 || !d.ncomp) return fail(err, "unsupported scan");
      for (int i = 0; i < 3; i++) {
        int cid = s[1 + 2 * i], tables = s[2 + 2 * i];
        int ci = -1;
        for (int k = 0; k < 3; k++)
          if (d.comp[k].id == cid) ci = k;
        if (ci != i) return fail(err, "unexpected component order");
        d.comp[i].td = (tables >> 4) & 1;
        d.comp[i].ta = tables & 1;
      }
      break;  // entropy-coded data follows
    }
  }

  if (d.w != width || d.h != height) return fail(err, "unexpected picture size");
  const Comp &cy = d.comp[0];
  if (cy.h != 2 || (cy.v != 1 && cy.v != 2) || d.comp[1].h != 1 || d.comp[1].v != 1 || d.comp[2].h != 1 ||
      d.comp[2].v != 1)
    return fail(err, "unsupported chroma subsampling");
  for (int i = 0; i < 3; i++) {
    if (!d.qok[d.comp[i].tq]) return fail(err, "missing quantization table");
  }
  // Dequantization multipliers with the AAN scale (14 bits) folded in, keeping 2 fraction bits.
  // JPEG uses the full 0..255 range; H.264 decoders expect video range (Y 16..235, Cb and Cr
  // 16..240) unless told otherwise, and not all players honour the flag that tells them. So the
  // output is scaled to video range here, which costs nothing: luma by 219/255, around a level
  // shift of 16 + 128 * 219/255 instead of 128 (the DC offset, in 1/32 levels); chroma by 224/255
  // around 128.
  for (int i = 0; i < 3; i++) {
    const int64_t num = i == 0 ? 219 : 224;
    for (int k = 0; k < 64; k++)
      d.qm[i][k] = (int32_t)(((int64_t)d.qraw[d.comp[i].tq][k] * s_aan[k] * num + 255 * (1 << 11)) / (255 << 12));
    const int64_t qdc = (int64_t)d.qraw[d.comp[i].tq][0] * s_aan[0] * num * 64;
    d.comp[i].qdc = (int32_t)((qdc + 255 * (1 << 11)) / (255 << 12));
    // (16 + 128 * 219 / 255 - 128) * 32 levels, * 64, + half for rounding.
    d.comp[i].dcOff = (i == 0 ? (int32_t)lround((16 + 128 * 219 / 255.0 - 128) * 32 * 64) : 0) + 32;
  }

  if (width % 16 || height % 16) return fail(err, "size not a multiple of 16");
  d.mcusX = width / 16;
  d.mcusY = height / (cy.v * 8);
  d.mcuV = cy.v;
  d.my = 0;
  d.mcuCount = 0;
  d.p = p;
  d.end = end;
  d.buf = 0;
  d.bits = 0;
  d.marker = false;
  for (int i = 0; i < 3; i++) d.comp[i].pred = 0;
  return true;
}

// At a restart interval: drop the padding bits, skip the RSTn marker, reset the DC predictions.
static inline void restartIfDue(Dec &d) {
  if (d.dri && d.mcuCount && d.mcuCount % d.dri == 0) {
    d.buf = 0;
    d.bits = 0;
    d.marker = false;
    while (d.p + 1 < d.end && !(d.p[0] == 0xFF && (d.p[1] & 0xF8) == 0xD0)) d.p++;
    if (d.p + 1 < d.end) d.p += 2;
    for (int i = 0; i < 3; i++) d.comp[i].pred = 0;
  }
  d.mcuCount++;
}

HOT bool jpegStrip(uint32_t *store, uint8_t *map, bool pixels, const char **err) {
  Dec &d = s_d;
  const int cw = d.w / 2;
  d.mapStride = cw;
  store[0] = d.mcusX | d.mcuV << 8;
  uint32_t *headers = store + 1, *data = store + 1 + 2 * d.mcusX, *w = data;
  const Comp &cy = d.comp[0];
  const int mcuRows = d.mcuV == 1 ? 2 : 1;
  for (int k = 0; k < mcuRows; k++, d.my++) {
    if (d.my >= d.mcusY) return fail(err, "past the end of the picture");
    for (int mx = 0; mx < d.mcusX; mx++) {
      restartIfDue(d);
      uint32_t header = w - data;
      int bit = 0;
      for (int by = 0; by < cy.v; by++)
        for (int bx = 0; bx < 2; bx++, bit++)
          if (!storeBlock<8>(d, d.comp[0], w, header, bit, map + (k + by) * 4 * cw + mx * 8 + bx * 4, pixels))
            return fail(err, "corrupt data");
      for (int ci = 1; ci < 3; ci++, bit++) {
        bool ok = cy.v == 2 ? storeBlock<8>(d, d.comp[ci], w, header, bit, nullptr, pixels)
                            : storeBlock<4>(d, d.comp[ci], w, header, bit, nullptr, pixels);
        if (!ok) return fail(err, "corrupt data");
      }
      headers[k * d.mcusX + mx] = header;
    }
  }
  return true;
}

