#pragma once
#include "Arduino.h"
#define CAM_MAX_FPS 15
#define RTSP_MAX_CLIENTS 2
#define H264_LEVEL 40
#define H264_GOP_SECONDS 2
#define H264_CHANGE_THRESHOLD 6
inline void logf(const char *f, ...) { va_list a; va_start(a, f); vfprintf(stderr, f, a); va_end(a); fputc('\n', stderr); }
inline String base64Encode(const uint8_t *, size_t) { return String("x"); }
#define H264_TARGET_KBPS 100000
#define H264_QP_MIN 0
#define H264_QP_MAX 51
inline void memWatch(const char *) {}
