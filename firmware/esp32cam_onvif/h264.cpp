// H.264 Baseline encoder for a fixed camera on a chip with no video hardware.
//
// The camera rarely moves, so most of the picture is the same from frame to frame. Every 16x16
// macroblock is first compared with what the decoder already shows; unchanged ones are sent as
// P_Skip, which costs a few bits. Changed ones are coded properly: predicted either from the same
// place in the previous frame or from their neighbours (16x16 intra prediction, whichever is
// closer), and the difference is sent through the 4x4 integer transform, quantization and CAVLC.
// No motion search, no deblocking filter: both cost CPU the ESP32 doesn't have.
//
// The encoder keeps its own copy of the decoded picture (s_recY/U/V), computed with the same
// integer arithmetic as any decoder, so the two never drift apart.

// Arduino builds for size (-Os); this file is the hot loop of the camera, so build it for speed.
#pragma GCC optimize("O2")

#include "app.h"
#include "h264.h"

// Code runs from flash (through each core's cache), leaving IRAM free for the decoder's strips.
// Tables live in internal RAM.
#define HOT

#define LOG2_MAX_FRAME_NUM 8
#define MAX_VIEWERS RTSP_MAX_CLIENTS


namespace {

// Writes RBSP bits into a NAL unit, inserting emulation-prevention bytes (00 00 0x -> 00 00 03 0x).
struct NalWriter {
  uint8_t *out;
  size_t cap, len;
  int zeros, nbits;
  uint64_t acc;       // bits not yet in out: the last nbits (< 32) of acc
  uint32_t rbspBits;  // bits written with u() so far (the NAL payload without emulation prevention)
  bool overflow;

  void begin(uint8_t *o, size_t c) {
    out = o;
    cap = c;
    len = 0;
    zeros = 0;
    nbits = 0;
    acc = 0;
    rbspBits = 0;
    overflow = false;
  }
  inline HOT void emit(uint8_t b) {
    if (len < cap) out[len++] = b;
    else overflow = true;
  }
  inline HOT void putByte(uint8_t b) {
    if (zeros >= 2 && b <= 3) {
      emit(3);
      zeros = 0;
    }
    emit(b);
    zeros = b == 0 ? zeros + 1 : 0;
  }
  // Moves 32 bits from acc to out. Usually none of its bytes is zero, and then none needs escaping
  // (but the first, after two zeros).
  HOT void flush32() {
    nbits -= 32;
    const uint32_t word = (uint32_t)(acc >> nbits);
    if (!((word - 0x01010101u) & ~word & 0x80808080u) && (zeros < 2 || word > 0x03FFFFFFu) && len + 4 <= cap) {
      uint8_t *o = out + len;
      o[0] = word >> 24;
      o[1] = word >> 16;
      o[2] = word >> 8;
      o[3] = word;
      len += 4;
      zeros = 0;
      return;
    }
    putByte(word >> 24);
    putByte(word >> 16);
    putByte(word >> 8);
    putByte(word);
  }
  // Writes the low n bits of v (n <= 32), most significant first.
  inline HOT void u(int n, uint32_t v) {
    rbspBits += n;
    acc = acc << n | (v & (uint32_t)((1ull << n) - 1));
    nbits += n;
    if (nbits >= 32) flush32();
  }
  inline HOT void ue(uint32_t v) {
    uint32_t x = v + 1;
    int width = 32 - __builtin_clz(x);
    u(width - 1, 0);
    u(width, x);
  }
  inline HOT void se(int32_t v) {
    ue(v > 0 ? 2 * v - 1 : -2 * v);
  }
  void trailing() {
    u(1, 1);
    if (nbits & 7) u(8 - (nbits & 7), 0);
    while (nbits) {
      nbits -= 8;
      putByte(acc >> nbits);
    }
  }
  // Copies bits [from, to) of an RBSP (padded with 4 readable bytes past its end).
  HOT void copy(const uint8_t *src, uint32_t from, uint32_t to) {
    while (from < to) {
      int n = to - from > 24 ? 24 : to - from;
      const uint8_t *p = src + (from >> 3);
      uint32_t word = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
      u(n, (word << (from & 7)) >> (32 - n));
      from += n;
    }
  }
};

struct Viewer {
  bool active;
  volatile uint32_t consumed;
  volatile bool needIdr;
};

// Everything decided about one macroblock before its bits are written.
struct Mb {
  bool intra;
  int predMode;            // intra 16x16: 0 vertical, 1 horizontal, 2 DC
  int cbpL, cbpC;          // coded block pattern: luma (4 bits, one per 8x8), chroma (0, 1 or 2)
  int16_t luma[16][16];    // per 4x4 block in raster order (bx + 4*by), coefficients in zigzag order
  int16_t lumaDc[16];      // intra 16x16 only, zigzag order
  int16_t chromaDc[2][4];
  int16_t chromaAc[2][4][16];  // [plane][block raster][zigzag], index 0 unused
  uint8_t nz[24];          // non-zero coefficients per block: 16 luma (raster), 4 Cb, 4 Cr
};

}  // namespace

// ---------------------------------------------------------------------------------------------
// Tables (ITU-T H.264)

static const DRAM_ATTR uint8_t kZigzag[16] = {0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15};
static const DRAM_ATTR int kQuantMF[6][3] = {{13107, 5243, 8066}, {11916, 4660, 7490}, {10082, 4194, 6554},
                                   {9362, 3647, 5825},  {8192, 3355, 5243},  {7282, 2893, 4559}};
static const DRAM_ATTR int kDequantV[6][3] = {{10, 16, 13}, {11, 18, 14}, {13, 20, 16},
                                    {14, 23, 18}, {16, 25, 20}, {18, 29, 23}};
static const DRAM_ATTR uint8_t kChromaQp[52] = {0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17,
                                      18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 29, 30, 31, 32, 32, 33,
                                      34, 34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 38, 39, 39, 39, 39};
// codeNum of coded_block_pattern for inter macroblocks, indexed by cbp (inverse of table 9-4).
static DRAM_ATTR uint8_t kInterCbpCode[48];
static const DRAM_ATTR uint8_t kInterCbpFromCode[48] = {0,  16, 1,  2,  4,  8,  32, 3,  5,  10, 12, 15, 47, 7,  11, 13,
                                             14, 6,  9,  31, 35, 37, 42, 44, 33, 34, 36, 40, 39, 43, 45, 46,
                                             17, 18, 20, 24, 19, 21, 26, 28, 23, 27, 29, 30, 22, 25, 38, 41};

// coeff_token, indexed [table][totalCoeff * 4 + trailingOnes]; tables for 0<=nC<2, 2<=nC<4, 4<=nC<8.
static const DRAM_ATTR uint8_t kCoeffTokenLen[3][68] = {
    {1,  0,  0,  0,  6,  2,  0,  0,  8,  6,  3,  0,  9,  8,  7,  5,  10, 9,  8,  6,  11, 10, 9,
     7,  13, 11, 10, 8,  13, 13, 11, 9,  13, 13, 13, 10, 14, 14, 13, 11, 14, 14, 14, 13, 15, 15,
     14, 14, 15, 15, 15, 14, 16, 15, 15, 15, 16, 16, 16, 15, 16, 16, 16, 16, 16, 16, 16, 16},
    {2,  0,  0,  0,  6,  2,  0,  0,  6,  5,  3,  0,  7,  6,  6,  4,  8,  6,  6,  4,  8,  7,  7,
     5,  9,  8,  8,  6,  11, 9,  9,  6,  11, 11, 11, 7,  12, 11, 11, 9,  12, 12, 12, 11, 12, 12,
     12, 11, 13, 13, 13, 12, 13, 13, 13, 13, 13, 14, 13, 13, 14, 14, 14, 13, 14, 14, 14, 14},
    {4, 0, 0, 0, 6, 4, 0, 0, 6, 5, 4, 0, 6, 5, 5, 4, 7, 5, 5, 4,  7,  5,  5,  4,  7,  6,  6,
     4, 7, 6, 6, 4, 8, 7, 7, 5, 8, 8, 7, 6, 9, 8, 8, 7, 9, 9, 8, 8, 9, 9, 9, 8, 10, 9, 9,
     9, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10, 10},
};
static const DRAM_ATTR uint8_t kCoeffTokenBits[3][68] = {
    {1, 0, 0, 0, 5,  1,  0,  0,  7,  4,  1,  0,  7,  6, 5,  3,  7,  6, 5, 3,  7,  6,  5,
     4, 15, 6, 5, 4, 11, 14, 5,  4,  8,  10, 13, 4,  15, 14, 9, 4,  11, 10, 13, 12, 15, 14,
     9, 12, 11, 10, 13, 8, 15, 1, 9, 12, 11, 14, 13, 8,  7,  10, 9,  12, 4,  6,  5,  8},
    {3,  0,  0, 0, 11, 2,  0,  0, 7,  7,  3,  0,  7,  10, 9,  5,  7,  6,  5,  4,  4,  6,  5,
     6,  7,  6, 5, 8,  15, 6,  5,  4,  11, 14, 13, 4,  15, 10, 9,  4,  11, 14, 13, 12, 8,  10,
     9,  8,  15, 14, 13, 12, 11, 10, 9, 12, 7,  11, 6,  8,  9,  8,  10, 1,  7,  6,  5,  4},
    {15, 0,  0, 0,  15, 14, 0,  0,  11, 15, 13, 0,  8,  12, 14, 12, 15, 10, 11, 11, 11, 8,  9,
     10, 9,  14, 13, 9, 8,  10, 9,  8,  15, 14, 13, 13, 11, 14, 10, 12, 15, 10, 13, 12, 11, 14,
     9,  12, 8,  10, 13, 8, 13, 7,  9,  12, 9,  12, 11, 10, 5,  8,  7,  6,  1,  4,  3,  2},
};
static const DRAM_ATTR uint8_t kChromaDcTokenLen[20] = {2, 0, 0, 0, 6, 1, 0, 0, 6, 6, 3, 0, 6, 7, 7, 6, 6, 8, 8, 7};
static const DRAM_ATTR uint8_t kChromaDcTokenBits[20] = {1, 0, 0, 0, 7, 1, 0, 0, 4, 6, 1, 0, 3, 3, 2, 5, 2, 3, 2, 0};

// total_zeros, indexed [totalCoeff - 1][totalZeros].
static const DRAM_ATTR uint8_t kTotalZerosLen[15][16] = {
    {1, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 9}, {3, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 6, 6, 6, 6},
    {4, 3, 3, 3, 4, 4, 3, 3, 4, 5, 5, 6, 5, 6},       {5, 3, 4, 4, 3, 3, 3, 4, 3, 4, 5, 5, 5},
    {4, 4, 4, 3, 3, 3, 3, 3, 4, 5, 4, 5},             {6, 5, 3, 3, 3, 3, 3, 3, 4, 3, 6},
    {6, 5, 3, 3, 3, 2, 3, 4, 3, 6},                   {6, 4, 5, 3, 2, 2, 3, 3, 6},
    {6, 6, 4, 2, 2, 3, 2, 5},                         {5, 5, 3, 2, 2, 2, 4},
    {4, 4, 3, 3, 1, 3},                               {4, 4, 2, 1, 3},
    {3, 3, 1, 2},                                     {2, 2, 1},
    {1, 1},
};
static const DRAM_ATTR uint8_t kTotalZerosBits[15][16] = {
    {1, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 3, 2, 1}, {7, 6, 5, 4, 3, 5, 4, 3, 2, 3, 2, 3, 2, 1, 0},
    {5, 7, 6, 5, 4, 3, 4, 3, 2, 3, 2, 1, 1, 0},       {3, 7, 5, 4, 6, 5, 4, 3, 3, 2, 2, 1, 0},
    {5, 4, 3, 7, 6, 5, 4, 3, 2, 1, 1, 0},             {1, 1, 7, 6, 5, 4, 3, 2, 1, 1, 0},
    {1, 1, 5, 4, 3, 3, 2, 1, 1, 0},                   {1, 1, 1, 3, 3, 2, 2, 1, 0},
    {1, 0, 1, 3, 2, 1, 1, 1},                         {1, 0, 1, 3, 2, 1, 1},
    {0, 1, 1, 2, 1, 3},                               {0, 1, 1, 1, 1},
    {0, 1, 1, 1},                                     {0, 1, 1},
    {0, 1},
};
static const DRAM_ATTR uint8_t kChromaDcTotalZerosLen[3][4] = {{1, 2, 3, 3}, {1, 2, 2, 0}, {1, 1, 0, 0}};
static const DRAM_ATTR uint8_t kChromaDcTotalZerosBits[3][4] = {{1, 1, 1, 0}, {1, 1, 0, 0}, {1, 0, 0, 0}};

// run_before, indexed [min(zerosLeft, 7) - 1][runBefore].
static const DRAM_ATTR uint8_t kRunLen[7][15] = {
    {1, 1}, {1, 2, 2}, {2, 2, 2, 2}, {2, 2, 2, 3, 3}, {2, 2, 3, 3, 3, 3}, {2, 3, 3, 3, 3, 3, 3},
    {3, 3, 3, 3, 3, 3, 3, 4, 5, 6, 7, 8, 9, 10, 11},
};
static const DRAM_ATTR uint8_t kRunBits[7][15] = {
    {1, 0}, {1, 1, 0}, {3, 2, 1, 0}, {3, 2, 1, 1, 0}, {3, 2, 3, 2, 1, 0}, {3, 0, 1, 3, 2, 5, 4},
    {7, 6, 5, 4, 3, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1},
};

// ---------------------------------------------------------------------------------------------
// State

static uint16_t s_w, s_h, s_mbW, s_mbH;
static uint8_t *s_recY = nullptr, *s_recU = nullptr, *s_recV = nullptr;  // the decoder's picture
// The decoder's luma averaged over 2x2 pixels (rounded): change detection reads this instead of the
// full picture, a quarter of the PSRAM traffic.
static uint8_t *s_mapY = nullptr;

// Keyframe reuse. A macroblock whose picture hasn't changed since it was last coded in a keyframe
// decodes to exactly the same pixels from the same bits, as long as its left and top neighbours
// (which its prediction and coefficient tables depend on) are reused too. So the next keyframe
// copies those bits instead of coding it again, which is most of a still picture.
struct KfMb {
  uint32_t b0, b1, b2, b3;  // RBSP bits in s_kfRbsp: start, mb_qp_delta start and end, end
  uint8_t qp;
};
static uint8_t *s_kfRbsp = nullptr;               // the last keyframe's slice, without emulation prevention
static KfMb *s_kf = nullptr, *s_kfNew = nullptr;  // per macroblock: in s_kfRbsp, and in the keyframe being written
static uint8_t *s_kfNz = nullptr;                 // per macroblock: its non-zero counts there (24)
static uint8_t *s_clean = nullptr;                // per macroblock: picture unchanged since then
static bool s_kfValid = false;
static uint8_t *s_nz = nullptr;  // 24 per macroblock, see Mb::nz
// Two access-unit buffers: viewers send one while the encoder writes the other. Access unit n lives
// in buffer n & 1.
static uint8_t *s_au[2] = {};
static size_t s_auCap = 0;
static AuView s_aus[2] = {};
static volatile uint32_t s_seq = 0;
static volatile bool s_forceIdr = true;
static uint32_t s_frameNum = 0, s_idrPicId = 0, s_lastIdrMs = 0;
static uint8_t s_sps[48], s_pps[16];
static size_t s_spsLen = 0, s_ppsLen = 0;
static Viewer s_viewers[MAX_VIEWERS];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_profileLevelId[7];

// Rate control: QP moves one step per frame to keep the bitrate near H264_TARGET_KBPS.
static int s_qp = 30;
static int32_t s_bucket = 0;  // bytes sent beyond the budget
static uint32_t s_lastFrameMs = 0;

// Stats, logged every 10 s while someone watches.
static uint32_t s_statStart = 0, s_statFrames = 0, s_statBytes = 0, s_statCoded = 0, s_statIdrBytes = 0;
static uint32_t s_statIdrReused = 0;  // % of the last keyframe's macroblocks reused
static uint32_t s_statEncodeMs = 0, s_statMaxEncodeMs = 0, s_statQpSum = 0, s_statWaitMs = 0;

static void initQuantTables();

// ---------------------------------------------------------------------------------------------
// Parameter sets

static size_t writeSps(uint8_t *o, size_t cap) {
  NalWriter w;
  w.begin(o, cap);
  w.emit(0x67);  // nal_ref_idc 3, SPS
  w.u(8, 66);    // profile_idc: Baseline
  w.u(8, 0xE0);  // constraint_set0/1/2: constrained baseline
  w.u(8, H264_LEVEL);
  w.ue(0);                        // seq_parameter_set_id
  w.ue(LOG2_MAX_FRAME_NUM - 4);   // log2_max_frame_num_minus4
  w.ue(2);                        // pic_order_cnt_type 2: output order = decode order
  w.ue(1);                        // max_num_ref_frames
  w.u(1, 0);                      // gaps_in_frame_num_value_allowed_flag
  w.ue(s_mbW - 1);                // pic_width_in_mbs_minus1
  w.ue(s_mbH - 1);                // pic_height_in_map_units_minus1
  w.u(1, 1);                      // frame_mbs_only_flag
  w.u(1, 1);                      // direct_8x8_inference_flag
  w.u(1, 0);                      // frame_cropping_flag
  w.u(1, 1);                      // vui_parameters_present_flag
  w.u(1, 0);                      // aspect_ratio_info_present_flag
  w.u(1, 0);                      // overscan_info_present_flag
  w.u(1, 1);                      // video_signal_type_present_flag
  w.u(3, 5);                      // video_format: unspecified
  w.u(1, 0);                      // video_full_range_flag: video range (jpegdec.cpp converts)
  w.u(1, 1);                      // colour_description_present_flag
  w.u(8, 6);                      // colour_primaries: SMPTE 170M (standard definition)
  w.u(8, 6);                      // transfer_characteristics: SMPTE 170M
  w.u(8, 6);                      // matrix_coefficients: BT.601, as JPEG uses
  w.u(1, 0);                      // chroma_loc_info_present_flag
  w.u(1, 1);                      // timing_info_present_flag
  w.u(32, 1);                     // num_units_in_tick
  w.u(32, 2 * CAM_MAX_FPS);       // time_scale
  w.u(1, 0);                      // fixed_frame_rate_flag
  w.u(1, 0);                      // nal_hrd_parameters_present_flag
  w.u(1, 0);                      // vcl_hrd_parameters_present_flag
  w.u(1, 0);                      // pic_struct_present_flag
  w.u(1, 1);                      // bitstream_restriction_flag
  w.u(1, 1);                      // motion_vectors_over_pic_boundaries_flag
  w.ue(0);                        // max_bytes_per_pic_denom
  w.ue(0);                        // max_bits_per_mb_denom
  w.ue(16);                       // log2_max_mv_length_horizontal
  w.ue(16);                       // log2_max_mv_length_vertical
  w.ue(0);                        // max_num_reorder_frames
  w.ue(1);                        // max_dec_frame_buffering
  w.trailing();
  return w.len;
}

static size_t writePps(uint8_t *o, size_t cap) {
  NalWriter w;
  w.begin(o, cap);
  w.emit(0x68);  // nal_ref_idc 3, PPS
  w.ue(0);       // pic_parameter_set_id
  w.ue(0);       // seq_parameter_set_id
  w.u(1, 0);     // entropy_coding_mode_flag: CAVLC
  w.u(1, 0);     // bottom_field_pic_order_in_frame_present_flag
  w.ue(0);       // num_slice_groups_minus1
  w.ue(0);       // num_ref_idx_l0_default_active_minus1
  w.ue(0);       // num_ref_idx_l1_default_active_minus1
  w.u(1, 0);     // weighted_pred_flag
  w.u(2, 0);     // weighted_bipred_idc
  w.se(0);       // pic_init_qp_minus26
  w.se(0);       // pic_init_qs_minus26
  w.se(0);       // chroma_qp_index_offset
  w.u(1, 1);     // deblocking_filter_control_present_flag
  w.u(1, 0);     // constrained_intra_pred_flag
  w.u(1, 0);     // redundant_pic_cnt_present_flag
  w.trailing();
  return w.len;
}

static bool kfBegin();

bool h264Begin(uint16_t width, uint16_t height) {
  if (width % 16 || height % 16) {
    logf("h264: %ux%u is not a multiple of 16", width, height);
    return false;
  }
  s_w = width;
  s_h = height;
  s_mbW = width / 16;
  s_mbH = height / 16;
  const size_t px = (size_t)width * height;
  s_recY = (uint8_t *)ps_calloc(px, 1);
  s_recU = (uint8_t *)ps_calloc(px / 4, 1);
  s_recV = (uint8_t *)ps_calloc(px / 4, 1);
  s_nz = (uint8_t *)ps_calloc((size_t)s_mbW * s_mbH * 24, 1);
  s_mapY = (uint8_t *)ps_calloc(px / 4, 1);
  const size_t mbs = (size_t)s_mbW * s_mbH;
  s_kf = (KfMb *)ps_calloc(mbs, sizeof(KfMb));
  s_kfNew = (KfMb *)ps_calloc(mbs, sizeof(KfMb));
  s_kfNz = (uint8_t *)ps_calloc(mbs * 24, 1);
  s_clean = (uint8_t *)ps_calloc(mbs, 1);
  // Room for a keyframe at the lowest QP the rate control uses; a bigger frame is dropped and the
  // stream continues with a keyframe at a higher QP.
  s_auCap = (size_t)s_mbW * s_mbH * 80 + 1024;
  s_au[0] = (uint8_t *)ps_malloc(s_auCap);
  s_au[1] = (uint8_t *)ps_malloc(s_auCap);
  s_kfRbsp = (uint8_t *)ps_calloc(s_auCap + 8, 1);
  if (!s_recY || !s_recU || !s_recV || !s_nz || !s_mapY || !s_au[0] || !s_au[1] || !s_kfRbsp || !s_kf ||
      !s_kfNew || !s_kfNz || !s_clean) {
    logf("h264: not enough PSRAM for %ux%u", width, height);
    return false;
  }
  if (!kfBegin()) {
    logf("h264: not enough memory for the keyframe queue");
    return false;
  }
  for (int i = 0; i < 48; i++) kInterCbpCode[kInterCbpFromCode[i]] = i;
  initQuantTables();
  s_spsLen = writeSps(s_sps, sizeof s_sps);
  s_ppsLen = writePps(s_pps, sizeof s_pps);
  snprintf(s_profileLevelId, sizeof s_profileLevelId, "42E0%02X", H264_LEVEL);
  logf("h264: %ux%u, keyframe every %d s, target %d kbit/s", width, height, H264_GOP_SECONDS, H264_TARGET_KBPS);
  return true;
}

String h264Sprop() {
  return base64Encode(s_sps, s_spsLen) + "," + base64Encode(s_pps, s_ppsLen);
}

const char *h264ProfileLevelId() {
  return s_profileLevelId;
}

// ---------------------------------------------------------------------------------------------
// Transform and quantization

static inline uint8_t clip255(int v) {
  return v < 0 ? 0 : v > 255 ? 255 : v;
}

static inline int posClass(int i) {
  int r = i >> 2, c = i & 3;
  if (!(r & 1) && !(c & 1)) return 0;
  if ((r & 1) && (c & 1)) return 1;
  return 2;
}

// Residual (src - pred, 4x4 at the given strides, 4-byte aligned) through the forward 4x4 core
// transform; out is raster order (x + 4*y).
static inline __attribute__((always_inline)) void fdct4(const uint8_t *src, int sstride, const uint8_t *pred,
                                                        int pstride, int *out) {
  int t[16];
#pragma GCC unroll 4
  for (int y = 0; y < 4; y++) {
    const uint32_t sw = *(const uint32_t *)(src + y * sstride), pw = *(const uint32_t *)(pred + y * pstride);
    const int r0 = (int)(sw & 0xFF) - (int)(pw & 0xFF), r1 = (int)((sw >> 8) & 0xFF) - (int)((pw >> 8) & 0xFF);
    const int r2 = (int)((sw >> 16) & 0xFF) - (int)((pw >> 16) & 0xFF), r3 = (int)(sw >> 24) - (int)(pw >> 24);
    const int s03 = r0 + r3, d03 = r0 - r3, s12 = r1 + r2, d12 = r1 - r2;
    t[4 * y + 0] = s03 + s12;
    t[4 * y + 1] = 2 * d03 + d12;
    t[4 * y + 2] = s03 - s12;
    t[4 * y + 3] = d03 - 2 * d12;
  }
#pragma GCC unroll 4
  for (int x = 0; x < 4; x++) {
    int s03 = t[x] + t[12 + x], d03 = t[x] - t[12 + x], s12 = t[4 + x] + t[8 + x], d12 = t[4 + x] - t[8 + x];
    out[x] = s03 + s12;
    out[4 + x] = 2 * d03 + d12;
    out[8 + x] = s03 - s12;
    out[12 + x] = d03 - 2 * d12;
  }
}

static inline uint32_t clampAdd(uint32_t p, int v) {
  int x = (int)p + v;
  return x < 0 ? 0 : x > 255 ? 255 : x;
}

// Inverse transform exactly as the decoder does it, added to pred and stored in dst. pred and dst
// are 4-byte aligned with strides that are multiples of 4; d may be modified.
static HOT void idct4Add(int *d, const uint8_t *pred, int pstride, uint8_t *dst, int dstride) {
  if (!(d[1] | d[2] | d[3] | d[4] | d[5] | d[6] | d[7] | d[8] | d[9] | d[10] | d[11] | d[12] | d[13] | d[14] | d[15])) {
    // DC only: every pixel moves by the same amount.
    const int k = (d[0] + 32) >> 6;
#pragma GCC unroll 4
    for (int y = 0; y < 4; y++) {
      const uint32_t p = *(const uint32_t *)(pred + y * pstride);
      *(uint32_t *)(dst + y * dstride) = k == 0 ? p
                                                : clampAdd(p & 0xFF, k) | clampAdd((p >> 8) & 0xFF, k) << 8 |
                                                      clampAdd((p >> 16) & 0xFF, k) << 16 | clampAdd(p >> 24, k) << 24;
    }
    return;
  }
  int t[16];
#pragma GCC unroll 4
  for (int y = 0; y < 4; y++) {
    int *r = d + 4 * y;
    int e0 = r[0] + r[2], e1 = r[0] - r[2], e2 = (r[1] >> 1) - r[3], e3 = r[1] + (r[3] >> 1);
    t[4 * y + 0] = e0 + e3;
    t[4 * y + 1] = e1 + e2;
    t[4 * y + 2] = e1 - e2;
    t[4 * y + 3] = e0 - e3;
  }
  int h[16];  // raster
#pragma GCC unroll 4
  for (int x = 0; x < 4; x++) {
    int g0 = t[x] + t[8 + x], g1 = t[x] - t[8 + x], g2 = (t[4 + x] >> 1) - t[12 + x], g3 = t[4 + x] + (t[12 + x] >> 1);
    h[x] = (g0 + g3 + 32) >> 6;
    h[4 + x] = (g1 + g2 + 32) >> 6;
    h[8 + x] = (g1 - g2 + 32) >> 6;
    h[12 + x] = (g0 - g3 + 32) >> 6;
  }
#pragma GCC unroll 4
  for (int y = 0; y < 4; y++) {
    const uint32_t p = *(const uint32_t *)(pred + y * pstride);
    const int *hr = h + 4 * y;
    *(uint32_t *)(dst + y * dstride) = clampAdd(p & 0xFF, hr[0]) | clampAdd((p >> 8) & 0xFF, hr[1]) << 8 |
                                       clampAdd((p >> 16) & 0xFF, hr[2]) << 16 | clampAdd(p >> 24, hr[3]) << 24;
  }
}

// Per QP, in zigzag order: quantizer multipliers and dequantizer scales (already shifted by QP/6).
static DRAM_ATTR uint16_t s_mfZ[52][16], s_vZ[52][16];

static void initQuantTables() {
  for (int qp = 0; qp < 52; qp++)
    for (int k = 0; k < 16; k++) {
      int c = posClass(kZigzag[k]);
      s_mfZ[qp][k] = kQuantMF[qp % 6][c];
      s_vZ[qp][k] = kDequantV[qp % 6][c] << (qp / 6);
    }
}

static inline int16_t quant(int v, int mf, int f, int qbits) {
  int a = v < 0 ? -v : v;
  int l = (a * mf + f) >> qbits;
  if (l > 2000) l = 2000;  // keeps every level codable with a 12-bit escape
  return v < 0 ? -l : l;
}

// Quantizer settings for one QP and block type, with the smallest magnitude of each coefficient
// that doesn't quantize to zero, so most coefficients cost a compare.
struct QTab {
  int qp, intra, qbits, f;
  uint16_t mf[16], v[16];
  int32_t thr[16];
};
static DRAM_ATTR QTab s_qtab[4];

static HOT const QTab &quantTab(int qp, bool intra) {
  for (QTab &q : s_qtab)
    if (q.qp == qp && q.intra == intra) return q;
  static int next = 0;
  QTab &q = s_qtab[next];
  next = (next + 1) & 3;
  q.qp = qp;
  q.intra = intra;
  q.qbits = 15 + qp / 6;
  q.f = intra ? (1 << q.qbits) / 3 : (1 << q.qbits) / 6;
  for (int k = 0; k < 16; k++) {
    q.mf[k] = s_mfZ[qp][k];
    q.v[k] = s_vZ[qp][k];
    q.thr[k] = ((1 << q.qbits) - q.f + q.mf[k] - 1) / q.mf[k];
  }
  return q;
}

// Codes one 4x4 block of residual (src - pred) at qp: writes levels (zigzag) and the reconstructed
// coefficients for the inverse transform (raster, AC only when dcSeparate). levels must be 4-byte
// aligned. Returns the number of non-zero coefficients it kept (excluding DC when dcSeparate).
static HOT int codeBlock(const uint8_t *src, int sstride, const uint8_t *pred, int pstride, int qp, bool intra,
                         bool dcSeparate, int16_t *levels, int *coef, int *dcOut) {
  int w[16];
  fdct4(src, sstride, pred, pstride, w);
  const QTab &q = quantTab(qp, intra);
  uint32_t *lw = (uint32_t *)levels;
  for (int i = 0; i < 8; i++) lw[i] = 0;
  for (int i = 0; i < 16; i++) coef[i] = 0;
  int nz = 0;
  const int f = q.f, qbits = q.qbits;
#define QK(k, pos)                                  \
  do {                                              \
    const int x = w[pos], a = x < 0 ? -x : x;       \
    if (a >= q.thr[k]) {                            \
      int l = (a * q.mf[k] + f) >> qbits;           \
      if (l > 2000) l = 2000; /* 12-bit escape */   \
      if (x < 0) l = -l;                            \
      levels[k] = l;                                \
      coef[pos] = l * q.v[k];                       \
      nz++;                                         \
    }                                               \
  } while (0)
  if (dcSeparate) *dcOut = w[0];
  else QK(0, 0);
  QK(1, 1); QK(2, 4); QK(3, 8); QK(4, 5); QK(5, 2); QK(6, 3); QK(7, 6);
  QK(8, 9); QK(9, 12); QK(10, 13); QK(11, 10); QK(12, 7); QK(13, 11); QK(14, 14); QK(15, 15);
#undef QK
  return nz;
}

// ---------------------------------------------------------------------------------------------
// CAVLC

static HOT void writeResidual(NalWriter &w, const int16_t *coef, int maxNum, int nC) {
  int idx[16], n = 0;
  for (int i = maxNum - 1; i >= 0; i--)
    if (coef[i]) idx[n++] = i;
  int t1 = 0;
  while (t1 < n && t1 < 3 && (coef[idx[t1]] == 1 || coef[idx[t1]] == -1)) t1++;

  if (nC == -1) {
    w.u(kChromaDcTokenLen[n * 4 + t1], kChromaDcTokenBits[n * 4 + t1]);
  } else if (nC >= 8) {
    w.u(6, n ? ((n - 1) << 2) | t1 : 3);
  } else {
    int t = nC < 2 ? 0 : nC < 4 ? 1 : 2;
    w.u(kCoeffTokenLen[t][n * 4 + t1], kCoeffTokenBits[t][n * 4 + t1]);
  }
  if (!n) return;

  for (int k = 0; k < t1; k++) w.u(1, coef[idx[k]] < 0);

  int suffixLength = (n > 10 && t1 < 3) ? 1 : 0;
  for (int k = t1; k < n; k++) {
    int level = coef[idx[k]];
    int levelCode = level > 0 ? 2 * level - 2 : -2 * level - 1;
    if (k == t1 && t1 < 3) levelCode -= 2;
    if (suffixLength == 0) {
      if (levelCode < 14) {
        w.u(levelCode + 1, 1);
      } else if (levelCode < 30) {
        w.u(15, 1);  // prefix 14
        w.u(4, levelCode - 14);
      } else {
        w.u(16, 1);  // prefix 15
        w.u(12, levelCode - 30);
      }
    } else {
      if (levelCode < (15 << suffixLength)) {
        w.u((levelCode >> suffixLength) + 1, 1);
        w.u(suffixLength, levelCode & ((1 << suffixLength) - 1));
      } else {
        w.u(16, 1);
        w.u(12, levelCode - (15 << suffixLength));
      }
    }
    if (suffixLength == 0) suffixLength = 1;
    int a = level < 0 ? -level : level;
    if (a > (3 << (suffixLength - 1)) && suffixLength < 6) suffixLength++;
  }

  int totalZeros = idx[0] + 1 - n;
  if (n < maxNum) {
    if (maxNum == 4) w.u(kChromaDcTotalZerosLen[n - 1][totalZeros], kChromaDcTotalZerosBits[n - 1][totalZeros]);
    else w.u(kTotalZerosLen[n - 1][totalZeros], kTotalZerosBits[n - 1][totalZeros]);
  }
  int zerosLeft = totalZeros;
  for (int k = 0; k < n - 1 && zerosLeft > 0; k++) {
    int run = idx[k] - idx[k + 1] - 1;
    int t = (zerosLeft < 7 ? zerosLeft : 7) - 1;
    w.u(kRunLen[t][run], kRunBits[t][run]);
    zerosLeft -= run;
  }
}

// nC for a block: average of the non-zero counts of the blocks to its left and above.
static HOT int predictNc(int mbx, int mby, const uint8_t *cur, int idx, bool chroma) {
  const int size = chroma ? 2 : 4, base = chroma ? idx & ~3 : 0, i = chroma ? idx & 3 : idx;
  const int bx = i % size, by = i / size;
  int nA = -1, nB = -1;
  if (bx > 0) nA = cur[base + i - 1];
  else if (mbx > 0) nA = (cur - 24)[base + by * size + size - 1];
  if (by > 0) nB = cur[base + i - size];
  else if (mby > 0) nB = (cur - 24 * s_mbW)[base + (size - 1) * size + bx];
  if (nA >= 0 && nB >= 0) return (nA + nB + 1) >> 1;
  if (nA >= 0) return nA;
  if (nB >= 0) return nB;
  return 0;
}

// ---------------------------------------------------------------------------------------------
// Macroblock coding

// Source samples for one macroblock, in internal RAM.
struct MbSrc {
  alignas(4) uint8_t y[256];
  alignas(4) uint8_t u[64];
  alignas(4) uint8_t v[64];
};

// One row of macroblocks, planar I420: 16 rows of Y (stride s_w), 8 rows each of Cb and Cr (stride
// s_w / 2), for h264EncodeFrame.
struct Planes {
  const uint8_t *y, *u, *v;
};

static void loadPlanes(void *ctx, int mbx, uint8_t *y, uint8_t *u, uint8_t *v) {
  const Planes &f = *(const Planes *)ctx;
  for (int r = 0; r < 16; r++) memcpy(y + 16 * r, f.y + (size_t)r * s_w + mbx * 16, 16);
  const int cw = s_w / 2;
  for (int r = 0; r < 8; r++) {
    memcpy(u + 8 * r, f.u + (size_t)r * cw + mbx * 8, 8);
    memcpy(v + 8 * r, f.v + (size_t)r * cw + mbx * 8, 8);
  }
}

// 2x2 pixel sums of four bytes in each of two rows: two 16-bit lanes, columns (0,1) and (2,3).
static inline uint32_t pairSums(uint32_t a, uint32_t b) {
  return (a & 0x00FF00FF) + ((a >> 8) & 0x00FF00FF) + (b & 0x00FF00FF) + ((b >> 8) & 0x00FF00FF);
}

// Refreshes the 2x2 map for one macroblock from the decoder's picture (just written, so cached).
static HOT void updateMap(int mbx, int mby) {
  const int mw = s_w / 2;
  for (int cy = 0; cy < 8; cy++) {
    const uint32_t *r0 = (const uint32_t *)(s_recY + (size_t)(mby * 16 + 2 * cy) * s_w + mbx * 16);
    const uint32_t *r1 = r0 + s_w / 4;
    uint32_t out[2];
    for (int h = 0; h < 2; h++) {
      uint32_t s0 = pairSums(r0[2 * h], r1[2 * h]) + 0x00020002, s1 = pairSums(r0[2 * h + 1], r1[2 * h + 1]) + 0x00020002;
      out[h] = ((s0 >> 2) & 0xFF) | ((s0 >> 18) & 0xFF) << 8 | ((s1 >> 2) & 0xFF) << 16 | ((s1 >> 18) & 0xFF) << 24;
    }
    uint32_t *m = (uint32_t *)(s_mapY + (size_t)(mby * 8 + cy) * mw + mbx * 8);
    m[0] = out[0];
    m[1] = out[1];
  }
}

// The decoder's picture for one macroblock, for inter prediction.
static HOT void loadRef(int mbx, int mby, uint8_t *ref16) {
  const uint32_t *s = (const uint32_t *)(s_recY + (size_t)mby * 16 * s_w + mbx * 16);
  uint32_t *d = (uint32_t *)ref16;
  for (int r = 0; r < 16; r++, s += s_w / 4, d += 4) {
    d[0] = s[0];
    d[1] = s[1];
    d[2] = s[2];
    d[3] = s[3];
  }
}

// Which 8x8 quarters of a macroblock (bit (y/8)*2 + x/8, as in coded_block_pattern) differ from the
// decoder's picture by more than the change threshold (h264SetChangeThreshold) per pixel. Compares
// 2x2 means (cur: the macroblock's 8 rows of 8, stride s_w / 2) with the same of the decoder's
// picture: a quarter changed if a 4x4 area's mean moved by more than the threshold, which cancels
// most sensor noise, or the 2x2 means differ by more than twice that on average (texture changed,
// same brightness).
// The threshold is in the sensor's 0..255 levels; the pictures are in video range (219 levels).
// Keyframes reuse a macroblock only if it's within half that: so a still picture that drifts
// slowly (daylight changing) is brought up to date every keyframe, not a block at a time as each
// crosses the threshold.
#define CHANGE_MEAN(t) ((16 * (t) * 219 + 127) / 255)
#define CHANGE_SAD(t) ((32 * (t) * 219 + 127) / 255)
static volatile int s_changeMean = CHANGE_MEAN(H264_CHANGE_THRESHOLD);
static volatile int s_changeSad = CHANGE_SAD(H264_CHANGE_THRESHOLD);

void h264SetChangeThreshold(int t) {
  s_changeMean = CHANGE_MEAN(t);
  s_changeSad = CHANGE_SAD(t);
}

static HOT int changedQuarters(const uint8_t *cur, int mbx, int mby, int meanMax, int sadMax) {
  const int mw = s_w / 2;
  const uint8_t *ref = s_mapY + (size_t)mby * 8 * mw + mbx * 8;
  int changed = 0;
  for (int q = 0; q < 4; q++) {
    const size_t off = (size_t)(q >> 1) * 4 * mw + (q & 1) * 4;
    int s00 = 0, s01 = 0, s10 = 0, s11 = 0, sad = 0;  // per 4x4 area: sum of (current - reference)
#pragma GCC unroll 4
    for (int cy = 0; cy < 4; cy++) {
      const uint32_t c = *(const uint32_t *)(cur + off + (size_t)cy * mw), r = *(const uint32_t *)(ref + off + (size_t)cy * mw);
      const int e0 = (int)(c & 0xFF) - (int)(r & 0xFF), e1 = (int)((c >> 8) & 0xFF) - (int)((r >> 8) & 0xFF);
      const int e2 = (int)((c >> 16) & 0xFF) - (int)((r >> 16) & 0xFF), e3 = (int)(c >> 24) - (int)(r >> 24);
      if (cy < 2) {
        s00 += e0 + e1;
        s01 += e2 + e3;
      } else {
        s10 += e0 + e1;
        s11 += e2 + e3;
      }
      sad += (e0 < 0 ? -e0 : e0) + (e1 < 0 ? -e1 : e1) + (e2 < 0 ? -e2 : e2) + (e3 < 0 ? -e3 : e3);
    }
    // In 2x2-mean units: a 4x4 area is 4 means, so its mean moved by T when |sum| > 4T.
    const int mean = (s00 < 0 ? -s00 : s00) + (s01 < 0 ? -s01 : s01) + (s10 < 0 ? -s10 : s10) + (s11 < 0 ? -s11 : s11);
    if (mean > meanMax || sad > sadMax) changed |= 1 << q;
  }
  return changed;
}

// Whether an inter macroblock's chroma needs coding: any 4x4 block whose mean moved by more than 2,
// or whose texture changed by more than 4 per pixel. Otherwise the decoder's picture stays.
static HOT bool chromaChanged(const MbSrc &m, const uint8_t *predU, const uint8_t *predV) {
  for (int p = 0; p < 2; p++) {
    const uint8_t *src = p ? m.v : m.u, *pred = p ? predV : predU;
    for (int b = 0; b < 4; b++) {
      const int o = (b >> 1) * 32 + (b & 1) * 4;
      int sum = 0, sad = 0;
      for (int y = 0; y < 4; y++)
        for (int x = 0; x < 4; x++) {
          const int d = src[o + 8 * y + x] - pred[o + 8 * y + x];
          sum += d;
          sad += d < 0 ? -d : d;
        }
      if (sum > 32 || sum < -32 || sad > 64) return true;
    }
  }
  return false;
}

// 16x16 luma intra prediction from the decoder's picture; returns false if the mode can't be used.
static HOT bool predictLuma(int mbx, int mby, int mode, uint8_t *pred) {
  const uint8_t *top = mby > 0 ? s_recY + (size_t)(mby * 16 - 1) * s_w + mbx * 16 : nullptr;
  const bool left = mbx > 0;
  auto L = [&](int y) { return s_recY[(size_t)(mby * 16 + y) * s_w + mbx * 16 - 1]; };
  if (mode == 0) {
    if (!top) return false;
    for (int y = 0; y < 16; y++) memcpy(pred + 16 * y, top, 16);
  } else if (mode == 1) {
    if (!left) return false;
    for (int y = 0; y < 16; y++) memset(pred + 16 * y, L(y), 16);
  } else {
    int s = 0, dc = 128;
    if (top && left) {
      for (int i = 0; i < 16; i++) s += top[i] + L(i);
      dc = (s + 16) >> 5;
    } else if (left) {
      for (int i = 0; i < 16; i++) s += L(i);
      dc = (s + 8) >> 4;
    } else if (top) {
      for (int i = 0; i < 16; i++) s += top[i];
      dc = (s + 8) >> 4;
    }
    memset(pred, dc, 256);
  }
  return true;
}

// 8x8 chroma DC intra prediction (each 4x4 quarter has its own rule).
static HOT void predictChromaDc(const uint8_t *plane, int mbx, int mby, uint8_t *pred) {
  const int cw = s_w / 2;
  const uint8_t *top = mby > 0 ? plane + (size_t)(mby * 8 - 1) * cw + mbx * 8 : nullptr;
  const bool left = mbx > 0;
  for (int b = 0; b < 4; b++) {
    int xO = (b & 1) * 4, yO = (b >> 1) * 4;
    int st = 0, sl = 0;
    if (top)
      for (int i = 0; i < 4; i++) st += top[xO + i];
    if (left)
      for (int i = 0; i < 4; i++) sl += plane[(size_t)(mby * 8 + yO + i) * cw + mbx * 8 - 1];
    int dc = 128;
    if ((xO == 0 && yO == 0) || (xO > 0 && yO > 0)) {
      if (top && left) dc = (st + sl + 4) >> 3;
      else if (left) dc = (sl + 2) >> 2;
      else if (top) dc = (st + 2) >> 2;
    } else if (xO > 0) {
      if (top) dc = (st + 2) >> 2;
      else if (left) dc = (sl + 2) >> 2;
    } else {
      if (left) dc = (sl + 2) >> 2;
      else if (top) dc = (st + 2) >> 2;
    }
    for (int y = 0; y < 4; y++) memset(pred + (yO + y) * 8 + xO, dc, 4);
  }
}

// Sum of absolute differences of two 16x16 blocks (4-byte aligned) over the even rows, doubled.
static HOT int sadEvenRows(const uint8_t *a, const uint8_t *b) {
  int s = 0;
  for (int y = 0; y < 16; y += 2) {
    const uint32_t *pa = (const uint32_t *)(a + 16 * y), *pb = (const uint32_t *)(b + 16 * y);
#pragma GCC unroll 4
    for (int i = 0; i < 4; i++) {
      const uint32_t x = pa[i], z = pb[i];
      const int d0 = (int)(x & 0xFF) - (int)(z & 0xFF), d1 = (int)((x >> 8) & 0xFF) - (int)((z >> 8) & 0xFF);
      const int d2 = (int)((x >> 16) & 0xFF) - (int)((z >> 16) & 0xFF), d3 = (int)(x >> 24) - (int)(z >> 24);
      s += (d0 < 0 ? -d0 : d0) + (d1 < 0 ? -d1 : d1) + (d2 < 0 ? -d2 : d2) + (d3 < 0 ? -d3 : d3);
    }
  }
  return 2 * s;
}

// Codes one chroma plane (8x8) of a macroblock and reconstructs it into dst.
static HOT void codeChroma(const uint8_t *src, const uint8_t *pred, int qpc, bool intra, int16_t *dcLevels,
                       int16_t (*ac)[16], uint8_t *nz, uint8_t *dst, int dstride, bool &anyDc, bool &anyAc) {
  int dcs[4], coef[4][16];
  for (int b = 0; b < 4; b++) {
    const int o = (b >> 1) * 32 + (b & 1) * 4;
    nz[b] = codeBlock(src + o, 8, pred + o, 8, qpc, intra, true, ac[b], coef[b], &dcs[b]);
    if (nz[b]) anyAc = true;
  }
  // 2x2 Hadamard of the DC coefficients.
  int t[4] = {dcs[0] + dcs[1] + dcs[2] + dcs[3], dcs[0] - dcs[1] + dcs[2] - dcs[3],
              dcs[0] + dcs[1] - dcs[2] - dcs[3], dcs[0] - dcs[1] - dcs[2] + dcs[3]};
  const int qbits = 15 + qpc / 6, f = intra ? (1 << qbits) / 3 : (1 << qbits) / 6;
  for (int i = 0; i < 4; i++) {
    dcLevels[i] = quant(t[i], kQuantMF[qpc % 6][0], 2 * f, qbits + 1);
    if (dcLevels[i]) anyDc = true;
  }
  // Decoder side: inverse Hadamard and scaling.
  int c[4] = {dcLevels[0], dcLevels[1], dcLevels[2], dcLevels[3]};
  int g[4] = {c[0] + c[1] + c[2] + c[3], c[0] - c[1] + c[2] - c[3], c[0] + c[1] - c[2] - c[3],
              c[0] - c[1] - c[2] + c[3]};
  const int ls = 16 * kDequantV[qpc % 6][0];
  for (int b = 0; b < 4; b++) coef[b][0] = ((g[b] * ls) << (qpc / 6)) >> 5;
  for (int b = 0; b < 4; b++) {
    int xO = (b & 1) * 4, yO = (b >> 1) * 4;
    idct4Add(coef[b], pred + yO * 8 + xO, 8, dst + yO * dstride + xO, dstride);
  }
}

// Decides how to code one changed macroblock, computes its levels and reconstructs it in place.
// quarters: its changed 8x8 quarters (changedQuarters()); if it ends up inter coded, the others
// keep the decoder's picture, as a skipped macroblock would. Returns false if it turned out
// identical to a skip (inter with nothing to send).
// Intra chroma (DC prediction) of a macroblock whose mb.nz has been cleared: sets the chroma
// levels, nz and cbpC, and reconstructs the chroma into the decoder's picture.
static HOT void codeIntraChroma(Mb &mb, int mbx, int mby, const uint8_t *u, const uint8_t *v) {
  const int qpc = kChromaQp[s_qp], cw = s_w / 2;
  alignas(4) uint8_t predU[64], predV[64];
  predictChromaDc(s_recU, mbx, mby, predU);
  predictChromaDc(s_recV, mbx, mby, predV);
  bool anyDc = false, anyAc = false;
  const size_t off = (size_t)mby * 8 * cw + mbx * 8;
  codeChroma(u, predU, qpc, true, mb.chromaDc[0], mb.chromaAc[0], mb.nz + 16, s_recU + off, cw, anyDc, anyAc);
  codeChroma(v, predV, qpc, true, mb.chromaDc[1], mb.chromaAc[1], mb.nz + 20, s_recV + off, cw, anyDc, anyAc);
  mb.cbpC = anyAc ? 2 : anyDc ? 1 : 0;
}

// Codes a macroblock (all of it, or for a keyframe with chroma false, all but its chroma: see
// codeIntraChroma). Returns false if it's the same as a skipped one.
static HOT bool codeMacroblock(const MbSrc &m, int mbx, int mby, bool idr, Mb &mb, const uint8_t *ref16,
                               int quarters, bool chroma = true) {
  const int qp = s_qp, qpc = kChromaQp[qp];
  uint8_t *recY = s_recY + (size_t)mby * 16 * s_w + mbx * 16;
  const int cw = s_w / 2;
  uint8_t *recU = s_recU + (size_t)mby * 8 * cw + mbx * 8;
  uint8_t *recV = s_recV + (size_t)mby * 8 * cw + mbx * 8;

  alignas(4) uint8_t predY[256], predU[64], predV[64];
  // Inter candidate: the same place in the previous picture. Costs are sums of absolute
  // differences over every other row (doubled), which is plenty to choose by.
  int bestSad = 1 << 30;
  mb.intra = idr;
  if (!idr) bestSad = sadEvenRows(m.y, ref16);
  // A close inter match won't lose to intra, so don't spend time looking.
  if (bestSad > 256 * 3) {
    // All three intra 16x16 modes (vertical, horizontal, DC) costed in one pass.
    alignas(4) uint8_t top[16], left[16];
    const bool hasTop = mby > 0, hasLeft = mbx > 0;
    int sum = 0;
    if (hasTop) {
      memcpy(top, s_recY + (size_t)(mby * 16 - 1) * s_w + mbx * 16, 16);
      for (int i = 0; i < 16; i++) sum += top[i];
    }
    if (hasLeft) {
      const uint8_t *l = s_recY + (size_t)mby * 16 * s_w + mbx * 16 - 1;
      for (int i = 0; i < 16; i++) sum += left[i] = l[(size_t)i * s_w];
    }
    const int dc = hasTop && hasLeft ? (sum + 16) >> 5 : hasTop || hasLeft ? (sum + 8) >> 4 : 128;
    if (!hasTop) memset(top, 0, 16);
    if (!hasLeft) memset(left, 0, 16);
    int cV = 0, cH = 0, cD = 0;
    const uint32_t *tw = (const uint32_t *)top;
    for (int y = 0; y < 16; y += 2) {
      const uint32_t *rw = (const uint32_t *)(m.y + 16 * y);
      const int l = left[y];
#pragma GCC unroll 4
      for (int i = 0; i < 4; i++) {
        const uint32_t pw = rw[i], qw = tw[i];
#pragma GCC unroll 4
        for (int k = 0; k < 32; k += 8) {
          const int p = (pw >> k) & 0xFF, dv = p - (int)((qw >> k) & 0xFF), dh = p - l, dd = p - dc;
          cV += dv < 0 ? -dv : dv;
          cH += dh < 0 ? -dh : dh;
          cD += dd < 0 ? -dd : dd;
        }
      }
    }
    // Intra costs more bits for the same error, so it has to win clearly.
    const int penalty = idr ? 0 : 256;
    const int costs[3] = {hasTop ? 2 * cV + penalty : 1 << 30, hasLeft ? 2 * cH + penalty : 1 << 30, 2 * cD + penalty};
    for (int mode = 0; mode < 3; mode++) {
      if (costs[mode] < bestSad) {
        bestSad = costs[mode];
        mb.intra = true;
        mb.predMode = mode;
      }
    }
  }
  if (mb.intra) predictLuma(mbx, mby, mb.predMode, predY);
  else memcpy(predY, ref16, 256);
  if (mb.intra) {
    if (chroma) {
      predictChromaDc(s_recU, mbx, mby, predU);
      predictChromaDc(s_recV, mbx, mby, predV);
    }
  } else {
    for (int y = 0; y < 8; y++) {
      memcpy(predU + 8 * y, recU + y * cw, 8);
      memcpy(predV + 8 * y, recV + y * cw, 8);
    }
  }

  // Luma
  int coef[16][16];
  memset(mb.nz, 0, sizeof mb.nz);
  mb.cbpL = 0;
  if (mb.intra) {
    int dcs[16];
    bool anyAc = false;
    for (int b = 0; b < 16; b++) {
      const int o = (b >> 2) * 64 + (b & 3) * 4;
      mb.nz[b] = codeBlock(m.y + o, 16, predY + o, 16, qp, true, true, mb.luma[b], coef[b], &dcs[b]);
      anyAc |= mb.nz[b] != 0;
    }
    // 4x4 Hadamard of the 16 DC coefficients (raster by block position), halved.
    int t[16], hd[16];
    for (int y = 0; y < 4; y++) {
      int *r = dcs + 4 * y;
      int s01 = r[0] + r[1], d01 = r[0] - r[1], s23 = r[2] + r[3], d23 = r[2] - r[3];
      t[4 * y + 0] = s01 + s23;
      t[4 * y + 1] = s01 - s23;
      t[4 * y + 2] = d01 - d23;
      t[4 * y + 3] = d01 + d23;
    }
    for (int x = 0; x < 4; x++) {
      int s01 = t[x] + t[4 + x], d01 = t[x] - t[4 + x], s23 = t[8 + x] + t[12 + x], d23 = t[8 + x] - t[12 + x];
      hd[x] = (s01 + s23) >> 1;
      hd[4 + x] = (s01 - s23) >> 1;
      hd[8 + x] = (d01 - d23) >> 1;
      hd[12 + x] = (d01 + d23) >> 1;
    }
    const int qbits = 15 + qp / 6, f = (1 << qbits) / 3;
    int c[16];
    for (int k = 0; k < 16; k++) {
      int pos = kZigzag[k];
      mb.lumaDc[k] = quant(hd[pos], kQuantMF[qp % 6][0], 2 * f, qbits + 1);
      c[pos] = mb.lumaDc[k];
    }
    // Decoder side: inverse Hadamard and scaling of the DC levels.
    for (int y = 0; y < 4; y++) {
      int *r = c + 4 * y;
      int s01 = r[0] + r[1], d01 = r[0] - r[1], s23 = r[2] + r[3], d23 = r[2] - r[3];
      t[4 * y + 0] = s01 + s23;
      t[4 * y + 1] = s01 - s23;
      t[4 * y + 2] = d01 - d23;
      t[4 * y + 3] = d01 + d23;
    }
    const int ls = 16 * kDequantV[qp % 6][0];
    for (int x = 0; x < 4; x++) {
      int s01 = t[x] + t[4 + x], d01 = t[x] - t[4 + x], s23 = t[8 + x] + t[12 + x], d23 = t[8 + x] - t[12 + x];
      int fv[4] = {s01 + s23, s01 - s23, d01 - d23, d01 + d23};
      for (int y = 0; y < 4; y++) {
        int dc;
        if (qp >= 36) dc = (fv[y] * ls) << (qp / 6 - 6);
        else dc = (fv[y] * ls + (1 << (5 - qp / 6))) >> (6 - qp / 6);
        coef[4 * y + x][0] = dc;
      }
    }
    if (anyAc) {
      mb.cbpL = 15;
    } else {
      for (int b = 0; b < 16; b++)
        for (int k = 1; k < 16; k++) coef[b][kZigzag[k]] = 0;
    }
  } else {
    for (int b = 0; b < 16; b++) {
      const int bx = b & 3, by = b >> 2, o = by * 64 + bx * 4, q = (by >> 1) * 2 + (bx >> 1);
      if (!(quarters >> q & 1)) continue;  // nz stays 0; never reconstructed (see below)
      mb.nz[b] = codeBlock(m.y + o, 16, predY + o, 16, qp, false, false, mb.luma[b], coef[b], nullptr);
      if (mb.nz[b]) mb.cbpL |= 1 << q;
    }
  }

  // Chroma (left as it is in the decoder's picture when an inter macroblock's hasn't changed)
  bool anyDc = false, anyAc = false;
  if (!chroma) {
    // Left to codeIntraChroma.
  } else if (mb.intra || chromaChanged(m, predU, predV)) {
    codeChroma(m.u, predU, qpc, mb.intra, mb.chromaDc[0], mb.chromaAc[0], mb.nz + 16, recU, cw, anyDc, anyAc);
    codeChroma(m.v, predV, qpc, mb.intra, mb.chromaDc[1], mb.chromaAc[1], mb.nz + 20, recV, cw, anyDc, anyAc);
  }
  mb.cbpC = anyAc ? 2 : anyDc ? 1 : 0;

  if (!mb.intra && mb.cbpL == 0 && mb.cbpC == 0) return false;  // same as P_Skip; recon is pred

  // Reconstruct luma. (Chroma was reconstructed in codeChroma; if cbpC is 0 or 1 the AC levels
  // that decoder won't see are all zero already, because cbpC < 2 means none were non-zero.)
  // Inter blocks with nothing coded are their prediction, which is what recY already holds.
  for (int b = 0; b < 16; b++) {
    int bx = b & 3, by = b >> 2;
    if (!mb.intra && !mb.nz[b]) continue;
    idct4Add(coef[b], predY + by * 4 * 16 + bx * 4, 16, recY + by * 4 * s_w + bx * 4, s_w);
  }
  return true;
}

// qpDelta: this macroblock's QP minus the previous one's. Intra macroblocks report where
// mb_qp_delta starts and ends in marks (RBSP bits), for keyframe reuse.
static HOT void writeMacroblock(NalWriter &w, const Mb &mb, int mbx, int mby, bool pSlice, uint8_t *nzStore,
                                int qpDelta, uint32_t *marks) {
  memcpy(nzStore, mb.nz, 24);
  if (mb.intra) {
    int type = 1 + mb.predMode + 4 * mb.cbpC + (mb.cbpL ? 12 : 0);
    w.ue(type + (pSlice ? 5 : 0));
    w.ue(0);  // intra_chroma_pred_mode: DC
    marks[0] = w.rbspBits;
    w.se(qpDelta);  // mb_qp_delta
    marks[1] = w.rbspBits;
    writeResidual(w, mb.lumaDc, 16, predictNc(mbx, mby, nzStore, 0, false));
    if (mb.cbpL) {
      for (int blk = 0; blk < 16; blk++) {
        int r = (((blk >> 3) & 1) * 2 + ((blk >> 1) & 1)) * 4 + ((blk >> 2) & 1) * 2 + (blk & 1);
        writeResidual(w, mb.luma[r] + 1, 15, predictNc(mbx, mby, nzStore, r, false));
      }
    }
  } else {
    w.ue(0);  // mb_type P_L0_16x16
    w.se(0);  // mvd x
    w.se(0);  // mvd y
    w.ue(kInterCbpCode[mb.cbpL | (mb.cbpC << 4)]);
    if (mb.cbpL || mb.cbpC) w.se(qpDelta);  // mb_qp_delta
    for (int blk = 0; blk < 16; blk++) {
      if (!(mb.cbpL & (1 << (blk >> 2)))) continue;
      int r = (((blk >> 3) & 1) * 2 + ((blk >> 1) & 1)) * 4 + ((blk >> 2) & 1) * 2 + (blk & 1);
      writeResidual(w, mb.luma[r], 16, predictNc(mbx, mby, nzStore, r, false));
    }
  }
  if (mb.cbpC) {
    for (int p = 0; p < 2; p++) writeResidual(w, mb.chromaDc[p], 4, -1);
  }
  if (mb.cbpC == 2) {
    for (int p = 0; p < 2; p++)
      for (int b = 0; b < 4; b++) writeResidual(w, mb.chromaAc[p][b] + 1, 15, predictNc(mbx, mby, nzStore, 16 + 4 * p + b, true));
  }
}

// ---------------------------------------------------------------------------------------------
// Frames

static bool waitForViewers() {
  uint32_t start = millis();
  for (;;) {
    bool waiting = false;
    portENTER_CRITICAL(&s_mux);
    // The buffer about to be written holds access unit s_seq - 1.
    for (auto &v : s_viewers) waiting |= v.active && (int32_t)(s_seq - 1 - v.consumed) > 0;
    portEXIT_CRITICAL(&s_mux);
    if (!waiting) return true;
    if (millis() - start > 1500) {
      // Someone is too slow: let them catch up from the next keyframe instead of holding everyone.
      portENTER_CRITICAL(&s_mux);
      for (auto &v : s_viewers) {
        if (v.active && (int32_t)(s_seq - 1 - v.consumed) > 0) {
          v.needIdr = true;
          v.consumed = s_seq;
        }
      }
      portEXIT_CRITICAL(&s_mux);
      s_forceIdr = true;
      logf("h264: a viewer fell behind, sending a keyframe");
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

static void rateControl(size_t bytes) {
  uint32_t now = millis();
  uint32_t el = s_lastFrameMs ? now - s_lastFrameMs : 0;
  s_lastFrameMs = now;
  if (el > 1000) el = 1000;
  s_bucket += (int32_t)bytes - (int32_t)(el * H264_TARGET_KBPS / 8);
  const int32_t perSecond = H264_TARGET_KBPS * 1000 / 8;
  if (s_bucket < -perSecond / 2) s_bucket = -perSecond / 2;  // don't bank unused bandwidth for long
  if (s_bucket > perSecond && s_qp < H264_QP_MAX) s_qp++;
  else if (s_bucket < 0 && s_qp > H264_QP_MIN) s_qp--;
}

// The frame being encoded, one row of macroblocks at a time.
static struct {
  bool active, failed, idr;
  int row;
  uint32_t skip, coded, reused, ts, t0;
  int qpPrev;            // QP of the previous macroblock (mb_qp_delta is relative to it)
  bool reuse[2][128];    // keyframe reuse decisions, this row and the one above
  size_t pos;
  uint8_t *buf;
  AuView info;
  NalWriter w;
  Mb mb;  // ~1.3 KB, too big for the stack
} s_f;

// Keyframes are split between the cores: this one (the encoder's) decides each macroblock and codes
// and reconstructs its luma; the other one, which is otherwise waiting for the encoder during a
// keyframe, codes its chroma and writes its bits, in order, from a small queue. (Intra luma and
// chroma are predicted only from themselves, so the two never wait for each other.)
namespace {
struct KfItem {
  bool reuse;  // write the last keyframe's bits for it again (see s_kf)
  uint8_t mbx, mby;
  Mb mb;
  alignas(4) uint8_t u[64], v[64];
};
}  // namespace
#define KF_SLOTS 3
static KfItem *s_kfq = nullptr;
static int s_kfHead = 0, s_kfTail = 0;
#ifndef H264_HOST_TEST
static SemaphoreHandle_t s_kfFull, s_kfFree;
#endif

static HOT void kfProcess(KfItem &it) {
  if (s_f.failed) return;
  NalWriter &w = s_f.w;
  const int m = it.mby * s_mbW + it.mbx;
  uint8_t *nz = s_nz + (size_t)m * 24;
  if (it.reuse) {
    const KfMb &k = s_kf[m];
    KfMb &n = s_kfNew[m];
    n.qp = k.qp;
    n.b0 = w.rbspBits;
    w.copy(s_kfRbsp, k.b0, k.b1);
    n.b1 = w.rbspBits;
    w.se(k.qp - s_f.qpPrev);  // mb_qp_delta: keep the QP it was coded at
    n.b2 = w.rbspBits;
    w.copy(s_kfRbsp, k.b2, k.b3);
    n.b3 = w.rbspBits;
    s_f.qpPrev = k.qp;
    memcpy(nz, s_kfNz + (size_t)m * 24, 24);
    s_f.coded++;
    s_f.reused++;
  } else {
    updateMap(it.mbx, it.mby);  // from the luma the other core has reconstructed
    codeIntraChroma(it.mb, it.mbx, it.mby, it.u, it.v);
    uint32_t marks[2];
    const uint32_t start = w.rbspBits;
    writeMacroblock(w, it.mb, it.mbx, it.mby, false, nz, s_qp - s_f.qpPrev, marks);
    s_f.qpPrev = s_qp;
    KfMb &n = s_kfNew[m];
    n.qp = s_qp;
    n.b0 = start;
    n.b1 = marks[0];
    n.b2 = marks[1];
    n.b3 = w.rbspBits;
    memcpy(s_kfNz + (size_t)m * 24, nz, 24);
    s_clean[m] = 1;
    s_f.coded++;
  }
  if (w.overflow) s_f.failed = true;
}

static KfItem &kfAcquire() {
#ifndef H264_HOST_TEST
  xSemaphoreTake(s_kfFree, portMAX_DELAY);
#endif
  return s_kfq[s_kfHead];
}

static void kfSubmit() {
  s_kfHead = (s_kfHead + 1) % KF_SLOTS;
#ifndef H264_HOST_TEST
  xSemaphoreGive(s_kfFull);
#else
  kfProcess(s_kfq[s_kfTail]);
  s_kfTail = (s_kfTail + 1) % KF_SLOTS;
#endif
}

// Waits until every queued macroblock is written.
static void kfDrain() {
#ifndef H264_HOST_TEST
  for (int i = 0; i < KF_SLOTS; i++) xSemaphoreTake(s_kfFree, portMAX_DELAY);
  for (int i = 0; i < KF_SLOTS; i++) xSemaphoreGive(s_kfFree);
#endif
}

#ifndef H264_HOST_TEST
static void kfTask(void *) {
  for (;;) {
    xSemaphoreTake(s_kfFull, portMAX_DELAY);
    kfProcess(s_kfq[s_kfTail]);
    s_kfTail = (s_kfTail + 1) % KF_SLOTS;
    xSemaphoreGive(s_kfFree);
  }
}
#endif

static bool kfBegin() {
  s_kfq = (KfItem *)calloc(KF_SLOTS, sizeof(KfItem));  // internal RAM: both cores use it
  if (!s_kfq) return false;
#ifndef H264_HOST_TEST
  s_kfFull = xSemaphoreCreateCounting(KF_SLOTS, 0);
  s_kfFree = xSemaphoreCreateCounting(KF_SLOTS, KF_SLOTS);
  // On core 1, above the JPEG decoder, which is waiting for the encoder anyway while a keyframe is coded.
  if (!s_kfFull || !s_kfFree || xTaskCreatePinnedToCore(kfTask, "h264-kf", 3072, nullptr, 3, nullptr, 1) != pdPASS)
    return false;
#endif
  return true;
}

void h264FrameStart(uint32_t ts90k) {
  if (!s_au[0]) return;
  memWatch("encoder");
  const uint32_t w0 = millis();
  waitForViewers();
  s_f.t0 = millis();
  s_statWaitMs += s_f.t0 - w0;

  const bool idr = s_forceIdr || millis() - s_lastIdrMs >= (uint32_t)H264_GOP_SECONDS * 1000;
  s_f.idr = idr;
  s_f.ts = ts90k;
  s_f.buf = s_au[(s_seq + 1) & 1];
  s_f.info = {};
  s_f.pos = 0;
  if (idr) {
    s_frameNum = 0;
    memcpy(s_f.buf, s_sps, s_spsLen);
    s_f.info.off[0] = 0;
    s_f.info.len[0] = s_spsLen;
    memcpy(s_f.buf + s_spsLen, s_pps, s_ppsLen);
    s_f.info.off[1] = s_spsLen;
    s_f.info.len[1] = s_ppsLen;
    s_f.info.nalCount = 2;
    s_f.pos = s_spsLen + s_ppsLen;
  }
  NalWriter &w = s_f.w;
  w.begin(s_f.buf + s_f.pos, s_auCap - s_f.pos);
  w.emit(idr ? 0x65 : 0x41);  // IDR slice (ref_idc 3) or non-IDR slice (ref_idc 2)
  w.ue(0);                    // first_mb_in_slice
  w.ue(idr ? 7 : 5);          // slice_type: all I or all P
  w.ue(0);                    // pic_parameter_set_id
  w.u(LOG2_MAX_FRAME_NUM, s_frameNum);
  if (idr) w.ue(s_idrPicId);
  if (!idr) {
    w.u(1, 0);  // num_ref_idx_active_override_flag
    w.u(1, 0);  // ref_pic_list_modification_flag_l0
  }
  if (idr) {
    w.u(1, 0);  // no_output_of_prior_pics_flag
    w.u(1, 0);  // long_term_reference_flag
  } else {
    w.u(1, 0);  // adaptive_ref_pic_marking_mode_flag
  }
  w.se(s_qp - 26);  // slice_qp_delta
  w.ue(1);          // disable_deblocking_filter_idc: off
  s_f.row = 0;
  s_f.skip = s_f.coded = s_f.reused = 0;
  s_f.qpPrev = s_qp;
  s_f.failed = false;
  s_f.active = true;
}

bool h264NextIsKeyframe() {
  return s_forceIdr || millis() - s_lastIdrMs >= (uint32_t)H264_GOP_SECONDS * 1000;
}

HOT void h264FrameRow(const uint8_t *map, H264MbLoader load, void *ctx) {
  if (!s_f.active || s_f.row >= s_mbH) return;
  const int mby = s_f.row++;
  if (s_f.failed) return;
  const bool idr = s_f.idr;
  NalWriter &w = s_f.w;
  Mb &mb = s_f.mb;
  MbSrc src;
  alignas(4) uint8_t ref16[256];
  for (int mbx = 0; mbx < s_mbW; mbx++) {
    const int m = mby * s_mbW + mbx;
    uint8_t *nz = s_nz + (size_t)m * 24;
    const uint8_t *cur = map + mbx * 8;
    bool code;
    int quarters = 15;
    if (idr) {
      const KfMb &k = s_kf[m];
      const int dq = (int)k.qp - s_qp;
      const bool reuse = s_kfValid && s_clean[m] && dq >= -3 && dq <= 3 &&
                         (mbx == 0 || s_f.reuse[mby & 1][mbx - 1]) && (mby == 0 || s_f.reuse[~mby & 1][mbx]) &&
                         !changedQuarters(cur, mbx, mby, s_changeMean / 2, s_changeSad / 2);
      s_f.reuse[mby & 1][mbx] = reuse;
      KfItem &it = kfAcquire();
      it.reuse = reuse;
      it.mbx = mbx;
      it.mby = mby;
      if (!reuse) {
        load(ctx, mbx, src.y, it.u, it.v);
        codeMacroblock(src, mbx, mby, true, it.mb, nullptr, 15, false);
      }
      kfSubmit();
      if (s_f.failed) return;
      continue;
    }
    // A P frame's macroblock.
    quarters = changedQuarters(cur, mbx, mby, s_changeMean, s_changeSad);
    code = quarters != 0;
    if (code) {
      load(ctx, mbx, src.y, src.u, src.v);
      loadRef(mbx, mby, ref16);
      code = codeMacroblock(src, mbx, mby, false, mb, ref16, quarters);
      updateMap(mbx, mby);
      if (code) s_clean[m] = 0;  // no longer what its keyframe bits decode to
    }
    if (!code) {
      memset(nz, 0, 24);
      s_f.skip++;
      continue;
    }
    w.ue(s_f.skip);  // mb_skip_run
    s_f.skip = 0;
    uint32_t marks[2];
    writeMacroblock(w, mb, mbx, mby, true, nz, s_qp - s_f.qpPrev, marks);
    if (mb.intra || mb.cbpL || mb.cbpC) s_f.qpPrev = s_qp;
    s_f.coded++;
    if (w.overflow) {
      s_f.failed = true;
      return;
    }
  }
}

void h264FrameAbort() {
  if (!s_f.active) return;
  if (s_f.idr) kfDrain();
  s_f.active = false;
  s_forceIdr = true;  // the decoder's picture is now partly updated
  if (s_f.idr) s_kfValid = false;
}

void h264FrameEnd() {
  if (!s_f.active) return;
  if (s_f.idr) kfDrain();
  s_f.active = false;
  NalWriter &w = s_f.w;
  if (!s_f.failed && s_f.row == s_mbH) {
    if (!s_f.idr && s_f.skip) w.ue(s_f.skip);
    w.trailing();
  }
  if (s_f.failed || w.overflow || s_f.row != s_mbH) {
    // Dropped. Our copy of the decoder's picture is partly updated, so continue with a keyframe.
    s_forceIdr = true;
    if (s_f.idr) s_kfValid = false;
    if (s_f.failed || w.overflow) {
      s_qp = s_qp + 6 > H264_QP_MAX ? H264_QP_MAX : s_qp + 6;
      logf("h264: frame too big for the buffer, continuing at QP %d", s_qp);
    }
    return;
  }
  const bool idr = s_f.idr;
  const size_t pos = s_f.pos, len = w.len;
  const uint32_t coded = s_f.coded;
  AuView &info = s_f.info;
  info.off[info.nalCount] = pos;
  info.len[info.nalCount] = len;
  info.nalCount++;
  info.data = s_f.buf;
  info.idr = idr;
  info.ts = s_f.ts;

  s_frameNum = (s_frameNum + 1) % (1u << LOG2_MAX_FRAME_NUM);
  if (idr) {
    // Keep this keyframe's slice, unescaped, for reusing its macroblocks next time.
    const uint8_t *p = s_f.buf + pos + 1;  // after the NAL header
    uint8_t *o = s_kfRbsp;
    int zeros = 0;
    for (size_t i = 0; i + 1 < len; i++) {
      const uint8_t b = p[i];
      if (zeros >= 2 && b == 3) {
        zeros = 0;
        continue;
      }
      *o++ = b;
      zeros = b ? 0 : zeros + 1;
    }
    memset(o, 0, 4);
    KfMb *t = s_kf;
    s_kf = s_kfNew;
    s_kfNew = t;
    s_kfValid = true;
    s_statIdrReused = s_f.reused * 100 / ((uint32_t)s_mbW * s_mbH);
    s_idrPicId = (s_idrPicId + 1) & 0xFFFF;
    s_lastIdrMs = millis();
    s_forceIdr = false;
    s_statIdrBytes = pos + len;
  }
  const int frameQp = s_qp;
  rateControl(pos + len);

  const uint32_t seq = s_seq + 1;
  info.seq = seq;
  s_aus[seq & 1] = info;
  __sync_synchronize();
  s_seq = seq;

  const uint32_t t0 = s_f.t0;
  const uint32_t encMs = millis() - t0;
  s_statFrames++;
  s_statBytes += pos + len;
  s_statCoded += coded;
  s_statEncodeMs += encMs;
  s_statQpSum += frameQp;
  if (encMs > s_statMaxEncodeMs) s_statMaxEncodeMs = encMs;
  uint32_t el = millis() - s_statStart;
  if (el >= 10000) {
    if (s_statStart && s_statFrames) {
      logf("h264: %.1f fps, %lu kbit/s, QP %lu, %lu%% of blocks coded, encode %lu ms (max %lu), wait %lu ms, "
           "keyframe %lu KB (%lu%% reused)",
           s_statFrames * 1000.0f / el, (unsigned long)(s_statBytes * 8ULL / el),
           (unsigned long)(s_statQpSum / s_statFrames),
           (unsigned long)(s_statCoded * 100 / (s_statFrames * (uint32_t)s_mbW * s_mbH)),
           (unsigned long)(s_statEncodeMs / s_statFrames), (unsigned long)s_statMaxEncodeMs,
           (unsigned long)(s_statWaitMs / s_statFrames),
           (unsigned long)(s_statIdrBytes / 1024), (unsigned long)s_statIdrReused);
    }
    s_statStart = millis();
    s_statFrames = s_statBytes = s_statCoded = s_statEncodeMs = s_statMaxEncodeMs = s_statQpSum = s_statWaitMs = 0;
  }
}

void h264EncodeFrame(const uint8_t *y, const uint8_t *u, const uint8_t *v, uint32_t ts90k) {
  const size_t cw = s_w / 2;
  static uint8_t *map = nullptr;
  if (!map) map = (uint8_t *)malloc(cw * 8);
  if (!map) return;
  h264FrameStart(ts90k);
  for (int mby = 0; mby < s_mbH; mby++) {
    const uint8_t *ys = y + (size_t)mby * 16 * s_w;
    for (int r = 0; r < 8; r++)
      for (size_t x = 0; x < cw; x += 2) {
        const uint32_t s = pairSums(*(const uint32_t *)(ys + 2 * r * s_w + 2 * x), *(const uint32_t *)(ys + (2 * r + 1) * s_w + 2 * x)) + 0x00020002u;
        map[r * cw + x] = (s >> 2) & 0xFF;
        map[r * cw + x + 1] = (s >> 18) & 0xFF;
      }
    Planes rows = {ys, u + (size_t)mby * 8 * cw, v + (size_t)mby * 8 * cw};
    h264FrameRow(map, loadPlanes, &rows);
  }
  h264FrameEnd();
}

#ifdef H264_HOST_TEST
void h264TestRecon(const uint8_t **y, const uint8_t **u, const uint8_t **v) {
  *y = s_recY;
  *u = s_recU;
  *v = s_recV;
}
void h264TestSetQp(int qp) {
  s_qp = qp;
}
#endif

// ---------------------------------------------------------------------------------------------
// Viewers

int h264ViewerCount() {
  int n = 0;
  for (auto &v : s_viewers) n += v.active;
  return n;
}

int h264ViewerStart() {
  int slot = -1;
  portENTER_CRITICAL(&s_mux);
  for (int i = 0; i < MAX_VIEWERS; i++) {
    if (!s_viewers[i].active) {
      s_viewers[i].active = true;
      s_viewers[i].consumed = s_seq;
      s_viewers[i].needIdr = true;
      slot = i;
      break;
    }
  }
  portEXIT_CRITICAL(&s_mux);
  if (slot >= 0) s_forceIdr = true;
  return slot;
}

void h264ViewerStop(int v) {
  if (v < 0 || v >= MAX_VIEWERS) return;
  portENTER_CRITICAL(&s_mux);
  s_viewers[v].active = false;
  portEXIT_CRITICAL(&s_mux);
}

bool h264Next(int v, AuView &au) {
  Viewer &vw = s_viewers[v];
  const uint32_t latest = s_seq;
  if (latest == vw.consumed) return false;
  __sync_synchronize();
  // Every access unit, in order: P frames depend on the one before.
  const uint32_t want = vw.consumed + 1;
  au = s_aus[want & 1];
  if (au.seq != want) {
    // Fell more than a frame behind (only after the encoder gave up waiting): resync at a keyframe.
    vw.consumed = latest;
    vw.needIdr = true;
    s_forceIdr = true;
    return false;
  }
  if (vw.needIdr && !au.idr) {
    vw.consumed = want;  // skip until a keyframe arrives
    return false;
  }
  vw.needIdr = false;
  return true;
}

void h264Done(int v, uint32_t seq) {
  s_viewers[v].consumed = seq;
}
