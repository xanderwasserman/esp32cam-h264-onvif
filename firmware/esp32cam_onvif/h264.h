#pragma once

// A small H.264 Baseline encoder for a fixed camera with no hardware encoder.
//
// Each frame is split into 16x16 macroblocks. Blocks that haven't changed since the decoder's copy
// are coded as P_Skip (a few bits: "reuse what you have"). Changed blocks are predicted from the same
// place in the previous picture or from their neighbours (intra 16x16), transformed, quantized and
// CAVLC-coded. Every H264_GOP_SECONDS (and whenever a viewer joins) the whole frame is sent as an IDR
// keyframe. The result is a standard stream any decoder plays; its bitrate follows the motion.

#include <Arduino.h>

struct AuView {
  const uint8_t *data;  // NAL units without start codes
  uint8_t nalCount;
  uint32_t off[3];
  uint32_t len[3];
  bool idr;
  uint32_t ts;   // RTP timestamp, 90 kHz
  uint32_t seq;  // access unit number
};

bool h264Begin(uint16_t width, uint16_t height);

// Encodes a frame given row by row, so it never has to be held whole: h264FrameStart, then
// h264FrameRow for each row of macroblocks from the top, then h264FrameEnd. A row is given as its
// luma's 2x2 means (8 rows, stride half the width, each (sum + 2) / 4, read with 32-bit loads only),
// which decide what gets coded, and load, which writes macroblock mbx's samples (Y 16x16 with a
// stride of 16, Cb and Cr 8x8 with a stride of 8; 4-byte aligned) when it does. h264FrameAbort
// drops a frame that can't be finished. h264FrameStart waits until every viewer has sent the access
// unit before last, so each viewer gets every frame.
typedef void (*H264MbLoader)(void *ctx, int mbx, uint8_t *y, uint8_t *u, uint8_t *v);
void h264FrameStart(uint32_t ts90k);
// Whether the next frame will probably be a keyframe (every macroblock gets coded).
bool h264NextIsKeyframe();
void h264FrameRow(const uint8_t *map, H264MbLoader load, void *ctx);
void h264FrameEnd();
void h264FrameAbort();
// The same for a whole planar I420 frame (Y, then Cb and Cr at half width and height).
void h264EncodeFrame(const uint8_t *y, const uint8_t *u, const uint8_t *v, uint32_t ts90k);

// Sets the change threshold (in 0..255 levels, see H264_CHANGE_THRESHOLD); any thread may call it.
void h264SetChangeThreshold(int threshold);

int h264ViewerCount();
int h264ViewerStart();  // returns a viewer slot, or -1
void h264ViewerStop(int viewer);
// Returns true with the next access unit to send; call h264Done(viewer, au.seq) after sending it.
bool h264Next(int viewer, AuView &au);
void h264Done(int viewer, uint32_t seq);


String h264Sprop();  // "base64(SPS),base64(PPS)" for the SDP
const char *h264ProfileLevelId();
