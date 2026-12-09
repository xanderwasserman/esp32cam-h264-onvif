#include "app.h"
#include <WiFi.h>
#include <stdarg.h>
#include <time.h>
#include "esp_mac.h"
#include "esp_random.h"

DeviceIdentity g_id;

void identityInit() {
  uint8_t m[6];
  esp_read_mac(m, ESP_MAC_WIFI_STA);
  snprintf(g_id.mac, sizeof g_id.mac, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  snprintf(g_id.serial, sizeof g_id.serial, "%02X%02X%02X%02X%02X%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
  // Fixed prefix + MAC, so the ONVIF endpoint UUID stays the same across reboots.
  snprintf(g_id.uuid, sizeof g_id.uuid, "e5032c40-0000-4000-8000-%02x%02x%02x%02x%02x%02x", m[0], m[1], m[2], m[3], m[4],
           m[5]);
  if (CAM_HOSTNAME[0]) {
    strlcpy(g_id.hostname, CAM_HOSTNAME, sizeof g_id.hostname);
  } else {
    snprintf(g_id.hostname, sizeof g_id.hostname, "esp32cam-%02x%02x", m[4], m[5]);
  }
}

// ---------------------------------------------------------------------------------------------
// Log: printed to Serial and kept in a ring buffer that the web page shows at /log.

#define LOG_LINES 300
#define LOG_LINE_LEN 200

static char *s_log = nullptr;
static int s_logHead = 0, s_logCount = 0;
static SemaphoreHandle_t s_logMtx = nullptr;

// Low-water mark of internal RAM (the 8-bit kind Wi-Fi and TCP need), with where it was seen.
static volatile uint32_t s_memMin = UINT32_MAX;
static const char *volatile s_memWhere = "";

void memWatch(const char *where) {
  uint32_t f = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (f < s_memMin) {
    s_memMin = f;
    s_memWhere = where;
  }
}

uint32_t memWatchTake(const char **where) {
  uint32_t m = s_memMin;
  *where = s_memWhere;
  s_memMin = UINT32_MAX;
  return m;
}

void logInit() {
  s_logMtx = xSemaphoreCreateMutex();
  s_log = (char *)(psramFound() ? ps_calloc(LOG_LINES, LOG_LINE_LEN) : calloc(LOG_LINES, LOG_LINE_LEN));
}

void logf(const char *fmt, ...) {
  char line[LOG_LINE_LEN];
  time_t now = time(nullptr);
  int n;
  if (now > 1700000000) {
    struct tm t;
    gmtime_r(&now, &t);
    n = snprintf(line, sizeof line, "%02d:%02d:%02dZ ", t.tm_hour, t.tm_min, t.tm_sec);
  } else {
    n = snprintf(line, sizeof line, "+%lus ", (unsigned long)(millis() / 1000));
  }
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line + n, sizeof line - n, fmt, ap);
  va_end(ap);
  Serial.println(line);
  if (!s_log || !s_logMtx) return;
  xSemaphoreTake(s_logMtx, portMAX_DELAY);
  strlcpy(s_log + s_logHead * LOG_LINE_LEN, line, LOG_LINE_LEN);
  s_logHead = (s_logHead + 1) % LOG_LINES;
  if (s_logCount < LOG_LINES) s_logCount++;
  xSemaphoreGive(s_logMtx);
}

size_t logDump(char *out, size_t cap) {
  size_t used = 0;
  if (!s_log || cap == 0) return 0;
  out[0] = 0;
  xSemaphoreTake(s_logMtx, portMAX_DELAY);
  // The newest lines that fit, oldest first.
  int n = 0;
  size_t need = 1;
  while (n < s_logCount) {
    const char *l = s_log + ((s_logHead - 1 - n + LOG_LINES) % LOG_LINES) * LOG_LINE_LEN;
    const size_t len = strlen(l) + 1;
    if (need + len > cap) break;
    need += len;
    n++;
  }
  const int start = (s_logHead - n + LOG_LINES) % LOG_LINES;
  for (int i = 0; i < n; i++) {
    const char *l = s_log + ((start + i) % LOG_LINES) * LOG_LINE_LEN;
    used += snprintf(out + used, cap - used, "%s\n", l);
  }
  xSemaphoreGive(s_logMtx);
  return used;
}

// ---------------------------------------------------------------------------------------------

String ipString() {
  return WiFi.localIP().toString();
}

static String httpBase() {
  String s = "http://" + ipString();
  if (HTTP_PORT != 80) s += ":" + String(HTTP_PORT);
  return s;
}

String deviceServiceUrl() {
  return httpBase() + "/onvif/device_service";
}
String mediaServiceUrl() {
  return httpBase() + "/onvif/media_service";
}
String snapshotUrl() {
  return httpBase() + "/snapshot.jpg";
}
String rtspUrl() {
  return "rtsp://" + ipString() + ":" + String(RTSP_PORT) + (VIDEO_H264 ? "/h264/1" : "/mjpeg/1");
}

String newUuid() {
  uint8_t r[16];
  esp_fill_random(r, sizeof r);
  r[6] = (r[6] & 0x0F) | 0x40;
  r[8] = (r[8] & 0x3F) | 0x80;
  char b[37];
  snprintf(b, sizeof b, "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x", r[0], r[1], r[2], r[3],
           r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12], r[13], r[14], r[15]);
  return String(b);
}

static const char *const kScopes[] = {
  "onvif://www.onvif.org/type/video_encoder",
  "onvif://www.onvif.org/type/Network_Video_Transmitter",
  "onvif://www.onvif.org/Profile/Streaming",
  "onvif://www.onvif.org/hardware/ESP32-CAM",
  "onvif://www.onvif.org/location/home",
};

int scopeCount() {
  return sizeof kScopes / sizeof kScopes[0] + 1;
}

String scopeAt(int i) {
  if (i < (int)(sizeof kScopes / sizeof kScopes[0])) return kScopes[i];
  return String("onvif://www.onvif.org/name/") + g_id.hostname;
}

static void rebootTask(void *) {
  vTaskDelay(pdMS_TO_TICKS(1500));
  ESP.restart();
}

void rebootSoon() {
  xTaskCreate(rebootTask, "reboot", 2048, nullptr, 1, nullptr);
}
