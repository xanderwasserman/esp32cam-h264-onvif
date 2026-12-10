#pragma once

// Settings for the firmware. Anything here can be overridden per camera by
// defining it in secrets.h, which is included first.

#if __has_include("secrets.h")
#include "secrets.h"
#else
#error "Copy secrets.example.h to secrets.h and fill in your Wi-Fi and camera passwords"
#endif

#define FW_VERSION "0.3.0"

// Firmware updates from SimpleOTA: see secrets.example.h. An empty token turns them off.
#ifndef SIMPLEOTA_TOKEN
#define SIMPLEOTA_TOKEN ""
#endif
// How often the camera asks for an update. POST /update or the serial command UPDATE asks now.
#ifndef SIMPLEOTA_CHECK_INTERVAL_S
#define SIMPLEOTA_CHECK_INTERVAL_S 3600
#endif
// A new firmware runs on trial and goes back to the previous one unless, within this time, it
// has checked in with SimpleOTA, run for a minute, and the camera is delivering frames.
#ifndef SIMPLEOTA_CONFIRM_TIMEOUT_S
#define SIMPLEOTA_CONFIRM_TIMEOUT_S 600
#endif
// Reported to SimpleOTA, which offers an upload only to devices that match its board id and
// partition profile; the release workflow uploads with the same values.
#define SIMPLEOTA_BOARD_ID "ai-thinker-esp32-cam"
#define SIMPLEOTA_PARTITION_PROFILE "min_spiffs"

// Picture. FRAMESIZE_SVGA = 800x600, FRAMESIZE_XGA = 1024x768, FRAMESIZE_HD = 1280x720,
// FRAMESIZE_UXGA = 1600x1200. Bigger frames mean fewer frames per second.
#ifndef CAM_FRAMESIZE
#define CAM_FRAMESIZE FRAMESIZE_SVGA
#endif
// JPEG quality 4..63, lower is better quality and bigger frames.
#ifndef CAM_JPEG_QUALITY
#define CAM_JPEG_QUALITY 12
#endif
// Sensor clock: 24 MHz, the OV2640's maximum, gives about 30 fps at 640x480 (20 MHz, about 25).
#ifndef CAM_XCLK_HZ
#define CAM_XCLK_HZ 24000000
#endif
#ifndef CAM_VFLIP
#define CAM_VFLIP 0
#endif
#ifndef CAM_HMIRROR
#define CAM_HMIRROR 0
#endif

// Ports
#define HTTP_PORT 80
#define RTSP_PORT 554
#define RTP_UDP_BASE_PORT 6970

// Clients. lwIP has 16 sockets in total, so keep these small.
#define RTSP_MAX_CLIENTS 3
#define HTTP_MAX_STREAMS 2
#define RTSP_SESSION_TIMEOUT_MS 90000

// Authentication. ONVIF uses WS-UsernameToken; RTSP uses Digest; the web pages use Basic.
// All use ONVIF_USER / ONVIF_PASSWORD from secrets.h.
#ifndef ONVIF_REQUIRE_AUTH
#define ONVIF_REQUIRE_AUTH 1
#endif
#ifndef RTSP_REQUIRE_AUTH
#define RTSP_REQUIRE_AUTH 1
#endif
#ifndef WEB_REQUIRE_AUTH
#define WEB_REQUIRE_AUTH 1
#endif

// Video codec. 1 = H.264 over RTSP (what UniFi Protect and most NVRs need), 0 = MJPEG over RTSP.
// Snapshots and the /stream page are JPEG either way.
#ifndef VIDEO_H264
#define VIDEO_H264 1
#endif
// Frame rate cap. With H.264 the encoder pipeline sets the real rate below this.
#ifndef CAM_MAX_FPS
#if VIDEO_H264
#define CAM_MAX_FPS 30
#else
#define CAM_MAX_FPS 15
#endif
#endif
// JPEG quality the sensor uses for the frames the H.264 encoder decodes (lower = better, 4..63).
// Better than 10 adds nothing the sensor's own noise doesn't swamp, and bigger JPEGs take longer to
// decode. Below about 8, 640x480 frames can outgrow the camera driver's buffers and get dropped.
#ifndef H264_SENSOR_JPEG_QUALITY
#define H264_SENSOR_JPEG_QUALITY 10
#endif
// What the quality governor (H264_MIN_FPS) may go up to when decoding holds the frame rate down, as
// the big, noisy JPEGs of a dark picture do. 12 makes JPEGs about 12% smaller and loses next to
// nothing; 14 visibly blurs.
#ifndef H264_SENSOR_JPEG_QUALITY_MAX
#define H264_SENSOR_JPEG_QUALITY_MAX 12
#endif
// H.264 picture size; width and height must be multiples of 16: FRAMESIZE_QVGA (320x240),
// FRAMESIZE_HVGA (480x320) or FRAMESIZE_VGA (640x480). CAM_FRAMESIZE applies to MJPEG only.
#ifndef H264_FRAMESIZE
#define H264_FRAMESIZE FRAMESIZE_VGA
#endif
// Seconds between full keyframes. Shorter = faster start for new viewers, more bandwidth.
#ifndef H264_GOP_SECONDS
#define H264_GOP_SECONDS 2
#endif
// How much an 8x8 area must change (mean absolute difference, in 0..255 levels) before it is
// re-sent. Lower = moving things and slow lighting changes are followed more faithfully, but more
// sensor noise gets re-sent too, which takes encoding time. The quality governor uses the lowest
// value in this range that the frame rate allows.
#ifndef H264_CHANGE_THRESHOLD_MIN
#define H264_CHANGE_THRESHOLD_MIN 4
#endif
#ifndef H264_CHANGE_THRESHOLD
#define H264_CHANGE_THRESHOLD 6
#endif
// Quality governor: every 2 s, while the H.264 stream has viewers, if the frame rate is below
// H264_MIN_FPS + 1 because a core is busy, it steps back whichever setting costs that core time
// (change threshold for encoding, sensor JPEG quality for decoding). Above H264_MIN_FPS + 3.5, it
// steps forward again, unless it had to step back in the last 30 s (longer, up to 5 minutes, when
// stepping forward keeps having to be undone).
#ifndef H264_MIN_FPS
#define H264_MIN_FPS 23
#endif
// Bitrate the H.264 encoder aims for, per stream. The ESP32 manages roughly 2-4 Mbit/s in total
// over Wi-Fi, and UniFi Protect opens two streams.
#ifndef H264_TARGET_KBPS
#define H264_TARGET_KBPS 1000
#endif
// Quantizer range for rate control: lower = sharper and bigger (H.264 QP, 0..51).
#ifndef H264_QP_MIN
#define H264_QP_MIN 22
#endif
#ifndef H264_QP_MAX
#define H264_QP_MAX 42
#endif
// H.264 level times ten (40 = level 4.0).
#ifndef H264_LEVEL
#define H264_LEVEL 40
#endif

// AI-Thinker ESP32-CAM LEDs
#define STATUS_LED_PIN 33  // small red LED on the back, active low
#define FLASH_LED_PIN 4    // bright white LED on the front
