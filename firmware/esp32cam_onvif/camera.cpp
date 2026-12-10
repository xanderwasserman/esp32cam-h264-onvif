// Camera capture. One task grabs JPEG frames from the sensor and keeps the newest in a shared
// buffer; every JPEG consumer (MJPEG page, snapshot, MJPEG RTSP sessions) copies it out with
// frameGet().
//
// With VIDEO_H264 the frames also feed the H.264 encoder, in a two-stage pipeline across both cores:
// core 1 decodes the sensor's JPEG (jpegdec.cpp), core 0 encodes it (h264.cpp). They pass the
// picture 16 rows at a time through two strips (block coefficients or pixels in IRAM, luma means in
// internal RAM), so it never goes through PSRAM, whose bandwidth both cores would otherwise spend
// most of their time waiting on.

#include "app.h"
#include "esp_camera.h"
#include "esp_timer.h"
#include "esp_cpu.h"
#include "esp_memory_utils.h"
#include "h264.h"
#include "jpegdec.h"

static SemaphoreHandle_t s_mtx;
static uint8_t *s_buf = nullptr;
static size_t s_cap = 0, s_len = 0;
static volatile uint32_t s_seq = 0;
static bool s_ok = false;
static uint16_t s_w = 0, s_h = 0;
static volatile float s_fps = 0;
static volatile uint32_t s_jpegWantedUntil = 0;  // millis(); frameGet() keeps this in the future
static volatile uint32_t s_jpegMs = 0;           // when the newest JPEG was taken
static volatile bool s_paused = false;            // while a firmware update downloads

void cameraPause(bool pause) {
  s_paused = pause;
}

bool cameraOk() {
  return s_ok;
}
uint16_t frameWidth() {
  return s_w;
}
uint16_t frameHeight() {
  return s_h;
}
float cameraFps() {
  return s_fps;
}

// Must hold s_mtx. Makes the first len bytes of s_buf the newest JPEG.
static void publishLocked(size_t len) {
  s_len = len;
  s_jpegMs = millis();
  uint32_t next = s_seq + 1;
  s_seq = next ? next : 1;
}

static bool reserveLocked(size_t need) {
  if (need <= s_cap) return true;
  size_t nc = need + 16384;
  uint8_t *nb = (uint8_t *)ps_realloc(s_buf, nc);
  if (!nb) return false;
  s_buf = nb;
  s_cap = nc;
  return true;
}

static void storeJpeg(const uint8_t *jpg, size_t len) {
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  if (reserveLocked(len)) {
    memcpy(s_buf, jpg, len);
    publishLocked(len);
  }
  xSemaphoreGive(s_mtx);
}

#if VIDEO_H264
// A ring of strips, each one row of macroblocks as the decoder left it (see jpegStrip).
#define STRIPS 2
struct Strip {
  uint32_t *store;  // the blocks' coefficients (or pixels), made into pixels only where the encoder needs them
  uint8_t *map;     // the luma's 2x2 means, for the encoder's change detection
  uint32_t ts;
  int row;     // row of macroblocks, from the top
  bool abort;  // the decoder gave up on this frame
};
static Strip s_strips[STRIPS];
static SemaphoreHandle_t s_stripFull, s_stripFree;  // counting semaphores
static volatile uint32_t s_encoded = 0;
static volatile uint32_t s_encodeBusyUs = 0;  // encoder time spent working, not waiting for strips

static void stripLoad(void *ctx, int mbx, uint8_t *y, uint8_t *u, uint8_t *v) {
  jpegRenderMb(((const Strip *)ctx)->store, mbx, y, u, v);
}

static void encoderTask(void *) {
  const int lastRow = s_h / 16 - 1;
  int tail = 0;
  for (;;) {
    xSemaphoreTake(s_stripFull, portMAX_DELAY);
    const int64_t t0 = esp_timer_get_time();
    const Strip &st = s_strips[tail];
    tail = (tail + 1) % STRIPS;
    if (st.abort) {
      h264FrameAbort();
    } else {
      if (st.row == 0) h264FrameStart(st.ts);
      h264FrameRow(st.map, stripLoad, (void *)&st);
      if (st.row == lastRow) {
        h264FrameEnd();
        s_encoded = s_encoded + 1;  // only this task writes it
      }
    }
    s_encodeBusyUs = s_encodeBusyUs + (uint32_t)(esp_timer_get_time() - t0);
    xSemaphoreGive(s_stripFree);
  }
}

// Decodes the frame into the strip ring as fast as the encoder takes it. Returns the time spent
// decoding (not waiting for the encoder) in microseconds, or 0 if the frame couldn't be decoded.
static uint32_t decodeForEncoder(const camera_fb_t *fb, uint32_t ts, uint32_t &failures) {
  static int head = 0;
  const char *err = nullptr;
  const int64_t t0 = esp_timer_get_time();
  if (!jpegStart(fb->buf, fb->len, s_w, s_h, &err)) {
    if (failures++ % 50 == 0) logf("camera: JPEG decode failed: %s (%lu so far)", err, (unsigned long)failures);
    return 0;
  }
  int64_t busy = esp_timer_get_time() - t0;
  // A keyframe codes every macroblock: then make the pixels here, on this core, which would
  // otherwise wait for the encoder, instead of on the encoder's.
  const bool pixels = h264NextIsKeyframe();
  for (int row = 0; row < s_h / 16; row++) {
    xSemaphoreTake(s_stripFree, portMAX_DELAY);
    Strip &st = s_strips[head];
    head = (head + 1) % STRIPS;
    const int64_t r0 = esp_timer_get_time();
    const bool ok = jpegStrip(st.store, st.map, pixels, &err);
    busy += esp_timer_get_time() - r0;
    st.row = row;
    st.ts = ts;
    st.abort = !ok;
    xSemaphoreGive(s_stripFull);
    if (!ok) {
      if (failures++ % 50 == 0) logf("camera: JPEG decode failed: %s (%lu so far)", err, (unsigned long)failures);
      return 0;
    }
  }
  return busy > 0 ? (uint32_t)busy : 1;
}

// Strips are only touched with 32-bit loads and stores, so they can use the leftover IRAM, which
// is otherwise idle (not after a crash, in case that was the cause); then ordinary internal RAM;
// PSRAM as a last resort (slow, but works).
static uint8_t *allocStrip(size_t n, const char **where) {
  void *p = g_bootCrashes ? nullptr : heap_caps_malloc(n, MALLOC_CAP_EXEC | MALLOC_CAP_32BIT);
  *where = esp_ptr_in_iram(p) ? "IRAM" : "internal RAM";  // falls back to the shared D/IRAM bank
  if (!p) {
    p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    *where = "internal RAM";
  }
  if (!p) {
    p = ps_malloc(n);
    *where = "PSRAM";
  }
  return (uint8_t *)p;
}
#endif

#if VIDEO_H264
// The quality governor (see H264_MIN_FPS in config.h). Called every 2 s with the frames encoded and
// each core's busy time over that period.
static void governQuality(uint32_t frames, uint32_t elapsedMs, uint32_t decodeUs, uint32_t encodeUs) {
  static int threshold = H264_CHANGE_THRESHOLD, quality = H264_SENSOR_JPEG_QUALITY;
  // Periods to wait after stepping back before stepping forward again: 15 (30 s), doubled up to
  // 5 minutes each time a step forward has to be undone within 10 s.
  static int hold = 0, holdLen = 15, sinceForward = 1000;
  sinceForward++;
  if (!frames) return;
  const float fps = frames * 1000.0f / elapsedMs;
  const uint32_t dec = decodeUs / frames, enc = encodeUs / frames, period = elapsedMs * 1000 / frames;
  const int oldT = threshold, oldQ = quality;
  if (fps < H264_MIN_FPS + 1) {
    // Only if a core is what holds it back (not, say, the sensor or a slow viewer).
    // Each setting only saves its own core time, so step back the one of the busier core.
    if ((dec > enc ? dec : enc) > period * 3 / 4) {
      if (dec > enc) {
        if (quality < H264_SENSOR_JPEG_QUALITY_MAX) quality++;
      } else if (threshold < H264_CHANGE_THRESHOLD) {
        threshold++;
      }
      holdLen = sinceForward <= 5 ? (holdLen * 2 > 150 ? 150 : holdLen * 2) : 15;
      hold = holdLen;
    }
  } else if (hold) {
    hold--;
  } else if (fps > H264_MIN_FPS + 3.5f) {
    if (quality > H264_SENSOR_JPEG_QUALITY) quality--;
    else if (threshold > H264_CHANGE_THRESHOLD_MIN) threshold--;
    if (threshold != oldT || quality != oldQ) sinceForward = 0;
  }
  if (threshold != oldT) h264SetChangeThreshold(threshold);
  if (quality != oldQ) {
    sensor_t *s = esp_camera_sensor_get();
    if (s) s->set_quality(s, quality);
  }
  if (threshold != oldT || quality != oldQ)
    logf("camera: change threshold %d, sensor JPEG quality %d (at %.1f fps: decode %lu ms, encode %lu ms per frame)",
         threshold, quality, fps, (unsigned long)(dec / 1000), (unsigned long)(enc / 1000));
}
#endif

static void captureTask(void *) {
  const uint32_t minInterval = 1000 / CAM_MAX_FPS;
  uint32_t last = 0, frames = 0, failures = 0, t0 = millis(), statBytes = 0, statGrabMs = 0;
#if VIDEO_H264
  uint32_t decodeFailures = 0, statDecodeMs = 0, statDecodeMax = 0, statDecodes = 0;
  uint32_t encodedAtStart = 0, statReports = 0;
  uint32_t govStart = millis(), govEncoded = 0, govDecodeUs = 0, govEncodeUs = 0;
#endif
  for (;;) {
    if (s_paused) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    uint32_t since = millis() - last;
    if (since < minInterval) {
      vTaskDelay(pdMS_TO_TICKS(minInterval - since));
      continue;
    }
    memWatch("capture");
    const uint32_t g0 = millis();
    camera_fb_t *fb = esp_camera_fb_get();
    last = millis();
    statGrabMs += last - g0;
    if (!fb) {
      if (++failures % 50 == 1) logf("camera: frame grab failed (%lu so far)", (unsigned long)failures);
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if ((int32_t)(s_jpegWantedUntil - millis()) > 0 || !VIDEO_H264) storeJpeg(fb->buf, fb->len);
#if VIDEO_H264
    if (h264ViewerCount() > 0) {
      const uint32_t ts = (uint32_t)((esp_timer_get_time() * 9) / 100);  // 90 kHz
      uint32_t ms = decodeForEncoder(fb, ts, decodeFailures);
      govDecodeUs += ms;
      if (ms) {
        statDecodes++;
        statDecodeMs += ms;  // microseconds
        if (ms > statDecodeMax) statDecodeMax = ms;
      }
    }
#endif
    statBytes += fb->len;
    frames++;
    esp_camera_fb_return(fb);
#if VIDEO_H264
    if (millis() - govStart >= 2000) {
      const uint32_t enc = s_encoded, encUs = s_encodeBusyUs;
      if (h264ViewerCount() > 0) governQuality(enc - govEncoded, millis() - govStart, govDecodeUs, encUs - govEncodeUs);
      govStart = millis();
      govEncoded = enc;
      govEncodeUs = encUs;
      govDecodeUs = 0;
    }
#endif
    uint32_t el = millis() - t0;
    if (el >= 5000) {
      s_fps = frames * 1000.0f / el;
#if VIDEO_H264
      if (++statReports % 2 == 0 && statDecodes) {
        const char *memWhere;
        const uint32_t memLow = memWatchTake(&memWhere);
        logf("camera: %.1f fps from the sensor (waited %lu ms per frame), %lu KB per JPEG, decode %lu ms (max %lu), "
             "%.1f fps encoded",
             s_fps, (unsigned long)(statGrabMs / frames), (unsigned long)(statBytes / frames / 1024),
             (unsigned long)(statDecodeMs / statDecodes / 1000), (unsigned long)(statDecodeMax / 1000),
             (s_encoded - encodedAtStart) * 1000.0f / el);
        logf("memory: internal RAM %u bytes free, lowest %u (in %s), largest block %u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT), (unsigned)memLow, memWhere,
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
      }
      encodedAtStart = s_encoded;
      statDecodeMs = statDecodeMax = statDecodes = 0;
#endif
      statBytes = statGrabMs = 0;
      frames = 0;
      t0 = millis();
    }
  }
}

uint32_t frameGet(uint8_t **buf, size_t *cap, size_t *len, uint32_t lastSeq, uint32_t waitMs) {
  uint32_t start = millis();
  s_jpegWantedUntil = start + 1500;
  // A first request (lastSeq 0) gets a fresh picture, not one left over from minutes ago.
  if (lastSeq == 0 && millis() - s_jpegMs > 1000) lastSeq = s_seq;
  while (s_seq == 0 || s_seq == lastSeq) {
    if (millis() - start >= waitMs) return 0;
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  xSemaphoreTake(s_mtx, portMAX_DELAY);
  if (*cap < s_len) {
    size_t nc = s_len + 16384;
    uint8_t *nb = (uint8_t *)(psramFound() ? ps_realloc(*buf, nc) : realloc(*buf, nc));
    if (!nb) {
      xSemaphoreGive(s_mtx);
      return 0;
    }
    *buf = nb;
    *cap = nc;
  }
  memcpy(*buf, s_buf, s_len);
  *len = s_len;
  uint32_t seq = s_seq;
  xSemaphoreGive(s_mtx);
  return seq;
}

bool cameraBegin() {
  s_mtx = xSemaphoreCreateMutex();

  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  // AI-Thinker ESP32-CAM pin map
  c.pin_d0 = 5;
  c.pin_d1 = 18;
  c.pin_d2 = 19;
  c.pin_d3 = 21;
  c.pin_d4 = 36;
  c.pin_d5 = 39;
  c.pin_d6 = 34;
  c.pin_d7 = 35;
  c.pin_xclk = 0;
  c.pin_pclk = 22;
  c.pin_vsync = 25;
  c.pin_href = 23;
  c.pin_sccb_sda = 26;
  c.pin_sccb_scl = 27;
  c.pin_pwdn = 32;
  c.pin_reset = -1;
  c.xclk_freq_hz = CAM_XCLK_HZ;
  c.pixel_format = PIXFORMAT_JPEG;
#if VIDEO_H264
  // The sensor compresses to JPEG itself at full speed; we decode it for the H.264 encoder.
  c.frame_size = H264_FRAMESIZE;
  c.jpeg_quality = H264_SENSOR_JPEG_QUALITY;
#else
  c.frame_size = CAM_FRAMESIZE;
  c.jpeg_quality = CAM_JPEG_QUALITY;
#endif
  // Three, so the driver always has one to capture into while we decode one and the newest waits.
  c.fb_count = VIDEO_H264 ? 3 : 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  if (!psramFound()) {
    logf("camera: no PSRAM found, using 640x480 with one frame buffer");
    c.frame_size = FRAMESIZE_VGA;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK && c.fb_count > 1) {
    logf("camera: init with %d frame buffers failed (0x%x), trying with one", c.fb_count, err);
    esp_camera_deinit();
    c.fb_count = 1;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    err = esp_camera_init(&c);
  }
  if (err != ESP_OK) {
    logf("camera: init failed, error 0x%x (check the ribbon cable)", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, CAM_VFLIP);
    s->set_hmirror(s, CAM_HMIRROR);
    logf("camera: sensor PID 0x%02x", s->id.PID);
  }
  s_w = resolution[c.frame_size].width;
  s_h = resolution[c.frame_size].height;
  s_cap = 64 * 1024;
  s_buf = (uint8_t *)(psramFound() ? ps_malloc(s_cap) : malloc(s_cap));
  if (!s_buf) s_cap = 0;

#if VIDEO_H264
  if (!psramFound() || !h264Begin(s_w, s_h)) return false;
  // The stores go in IRAM, which is otherwise unused but slow for data (a 32-bit load takes about
  // 4x as long as from internal RAM). Internal RAM is what Wi-Fi and TCP run out of when a viewer's
  // connection is slow, so it's kept for the maps, which change detection reads all of.
  const char *whereS[STRIPS], *whereM[STRIPS];
  for (int i = 0; i < STRIPS; i++) s_strips[i].store = (uint32_t *)allocStrip(jpegStripWords(s_w) * 4, &whereS[i]);
  for (int i = 0; i < STRIPS; i++) {
    const size_t n = (size_t)s_w / 2 * 8;
    s_strips[i].map = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    whereM[i] = "internal RAM";
    if (!s_strips[i].map) {
      s_strips[i].map = (uint8_t *)ps_malloc(n);
      whereM[i] = "PSRAM";
    }
  }
  for (int i = 0; i < STRIPS; i++) {
    if (!s_strips[i].store || !s_strips[i].map) {
      logf("camera: no memory for the H.264 strips");
      return false;
    }
    logf("camera: strip %d: %u bytes in %s, map in %s", i, (unsigned)(jpegStripWords(s_w) * 4), whereS[i], whereM[i]);
  }
  s_stripFull = xSemaphoreCreateCounting(STRIPS, 0);
  s_stripFree = xSemaphoreCreateCounting(STRIPS, STRIPS);
  // Core 1 captures and decodes, the bigger job; core 0 encodes, sharing that core with Wi-Fi, the
  // TCP/IP stack and the camera driver, which are all pinned there. Both run below the RTSP
  // senders (priority 5), so sending always comes first. The decoder can keep core 1 busy, so it
  // runs at priority 1 and takes turns with the tasks there: the Arduino loop and SimpleOTA's
  // update checks (build_opt.h sets that priority).
  xTaskCreatePinnedToCore(captureTask, "camera", 5120, nullptr, 1, nullptr, 1);
  xTaskCreatePinnedToCore(encoderTask, "h264", 5120, nullptr, 4, nullptr, 0);
  logf("camera: %ux%u, sensor JPEG quality %d, H.264 up to %d fps, %u KB PSRAM free", s_w, s_h,
       H264_SENSOR_JPEG_QUALITY, CAM_MAX_FPS, (unsigned)(ESP.getFreePsram() / 1024));
#else
  xTaskCreatePinnedToCore(captureTask, "camera", 8192, nullptr, 5, nullptr, 1);
  logf("camera: %ux%u JPEG, quality %d, up to %d fps", s_w, s_h, CAM_JPEG_QUALITY, CAM_MAX_FPS);
#endif
  s_ok = true;
  return true;
}
