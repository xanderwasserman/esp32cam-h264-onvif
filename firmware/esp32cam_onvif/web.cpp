// HTTP server on port 80: status page, MJPEG stream, snapshot, log, update check, and the ONVIF
// SOAP endpoints.

#include "app.h"
#include <WiFi.h>
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "esp_random.h"
#include "esp_camera.h"
#include <atomic>

static httpd_handle_t s_server = nullptr;
static std::atomic<int> s_streams{0};

static void clientIp(httpd_req_t *req, char *out, size_t cap) {
  out[0] = 0;
  int fd = httpd_req_to_sockfd(req);
  struct sockaddr_in6 addr;
  socklen_t len = sizeof addr;
  if (getpeername(fd, (struct sockaddr *)&addr, &len) == 0) {
    if (addr.sin6_family == AF_INET) {
      inet_ntop(AF_INET, &((struct sockaddr_in *)&addr)->sin_addr, out, cap);
    } else {
      // IPv4-mapped IPv6 address: the last four bytes are the IPv4 address.
      const uint8_t *b = (const uint8_t *)&addr.sin6_addr;
      snprintf(out, cap, "%u.%u.%u.%u", b[12], b[13], b[14], b[15]);
    }
  }
}

// Web pages accept HTTP Basic and Digest logins (NVRs usually use Digest for snapshots).
static char s_nonce[33], s_prevNonce[33];
static uint32_t s_nonceAt = 0;

static const char *webNonce() {
  if (!s_nonce[0] || millis() - s_nonceAt > 600000) {
    strlcpy(s_prevNonce, s_nonce, sizeof s_prevNonce);
    snprintf(s_nonce, sizeof s_nonce, "%08lx%08lx%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random(),
             (unsigned long)esp_random(), (unsigned long)esp_random());
    s_nonceAt = millis();
  }
  return s_nonce;
}

static bool authorized(httpd_req_t *req) {
#if WEB_REQUIRE_AUTH
  char ip[48];
  clientIp(req, ip, sizeof ip);
  size_t len = httpd_req_get_hdr_value_len(req, "Authorization");
  if (len > 0 && len < 1024) {
    char *hdr = (char *)malloc(len + 1);
    bool ok = false;
    const char *scheme = "unknown";
    if (hdr && httpd_req_get_hdr_value_str(req, "Authorization", hdr, len + 1) == ESP_OK) {
      if (strncmp(hdr, "Basic ", 6) == 0) {
        scheme = "Basic";
        ok = httpBasicOk(hdr);
      } else if (strncmp(hdr, "Digest ", 7) == 0) {
        scheme = "Digest";
        ok = digestOk(String(hdr), http_method_str((enum http_method)req->method), webNonce(), s_prevNonce);
      }
    }
    free(hdr);
    if (ok) return true;
    logf("web: %s from %s refused: wrong username or password (%s)", req->uri, ip, scheme);
  } else {
    logf("web: %s from %s: asking for a login", req->uri, ip);
  }
  char digest[160];
  snprintf(digest, sizeof digest, "Digest realm=\"" DIGEST_REALM "\", qop=\"auth\", nonce=\"%s\", algorithm=MD5",
           webNonce());
  httpd_resp_set_status(req, "401 Unauthorized");
  httpd_resp_set_hdr(req, "WWW-Authenticate", digest);
  httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"" DIGEST_REALM "\"");
  httpd_resp_sendstr(req, "Unauthorized");
  return false;
#else
  return true;
#endif
}

static esp_err_t indexHandler(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  String h;
  h.reserve(2048);
  h += "<!DOCTYPE html><html><head><meta name=viewport content='width=device-width,initial-scale=1'><title>";
  h += g_id.hostname;
  h += "</title><style>body{font-family:system-ui,sans-serif;margin:16px;background:#111;color:#eee}"
       "img{max-width:100%;border-radius:6px}td{padding:2px 12px 2px 0}code{color:#9cf}a{color:#9cf}</style>"
       "</head><body><h2>";
  h += g_id.hostname;
  h += "</h2><img src='/stream'><table>";
  h += "<tr><td>Firmware</td><td>" FW_VERSION "</td></tr>";
  h += "<tr><td>IP</td><td>" + ipString() + "</td></tr>";
  h += "<tr><td>MAC</td><td>" + String(g_id.mac) + "</td></tr>";
  h += "<tr><td>Wi-Fi signal</td><td>" + String(WiFi.RSSI()) + " dBm</td></tr>";
  h += "<tr><td>Resolution</td><td>" + String(frameWidth()) + "x" + String(frameHeight()) + "</td></tr>";
  h += "<tr><td>Camera fps</td><td>" + String(cameraFps(), 1) + "</td></tr>";
  h += "<tr><td>RTSP clients</td><td>" + String(rtspClientCount()) + "</td></tr>";
  h += "<tr><td>Uptime</td><td>" + String(millis() / 60000) + " min</td></tr>";
  h += "<tr><td>Free heap / PSRAM</td><td>" + String(ESP.getFreeHeap() / 1024) + " KB / " +
       String(ESP.getFreePsram() / 1024) + " KB</td></tr>";
  h += "<tr><td>ONVIF</td><td><code>" + deviceServiceUrl() + "</code></td></tr>";
  h += "<tr><td>RTSP</td><td><code>" + rtspUrl() + "</code></td></tr>";
  h += "</table><p><a href='/snapshot.jpg'>Snapshot</a> · <a href='/log'>Log</a></p></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, h.c_str(), h.length());
}

static esp_err_t snapshotHandler(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  uint8_t *buf = nullptr;
  size_t cap = 0, len = 0;
  if (!frameGet(&buf, &cap, &len, 0, 2000)) {
    free(buf);
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No frame from camera");
    return ESP_OK;
  }
  static uint32_t lastLog = 0;
  if (!lastLog || millis() - lastLog > 60000) {
    char ip[48];
    clientIp(req, ip, sizeof ip);
    logf("web: snapshot sent to %s", ip);
    lastLog = millis();
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  esp_err_t r = httpd_resp_send(req, (const char *)buf, len);
  free(buf);
  return r;
}

// /reg?r=0x111[&v=0x80]: read (and write) a camera sensor register, for tuning; /reg?xclk=16
// changes the sensor clock (MHz). For the OV2640,
// 0x1xx is the sensor bank and 0x0xx the DSP bank.
static esp_err_t regHandler(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  char q[64], r[16] = {0}, v[16] = {0};
  sensor_t *s = esp_camera_sensor_get();
  if (s && httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK &&
      httpd_query_key_value(q, "xclk", v, sizeof v) == ESP_OK) {
    int mhz = atoi(v);
    int err = s->set_xclk(s, LEDC_TIMER_0, mhz);
    logf("web: camera XCLK set to %d MHz (%d)", mhz, err);
    char out[32];
    int n = snprintf(out, sizeof out, "xclk %d MHz: %d\n", mhz, err);
    return httpd_resp_send(req, out, n);
  }
  if (!s || httpd_req_get_url_query_str(req, q, sizeof q) != ESP_OK || httpd_query_key_value(q, "r", r, sizeof r) != ESP_OK)
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "use /reg?r=0x111 or /reg?r=0x111&v=0x80");
  int reg = strtol(r, nullptr, 0);
  if (httpd_query_key_value(q, "v", v, sizeof v) == ESP_OK) {
    int val = strtol(v, nullptr, 0);
    s->set_reg(s, reg, 0xFF, val);
    logf("web: sensor register 0x%03x set to 0x%02x", reg, val);
  }
  char out[48];
  int n = snprintf(out, sizeof out, "0x%03x = 0x%02x\n", reg, s->get_reg(s, reg, 0xFF));
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, out, n);
}

static esp_err_t logHandler(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  const size_t cap = 20000;
  char *buf = (char *)(psramFound() ? ps_malloc(cap) : malloc(cap));
  if (!buf) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
  size_t n = logDump(buf, cap);
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  esp_err_t r = httpd_resp_send(req, buf, n);
  free(buf);
  return r;
}

// POST /update: ask SimpleOTA for an update now instead of at the next scheduled check.
static esp_err_t updateHandler(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  if (!otaCheckNow()) {
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "SimpleOTA updates are off: set SIMPLEOTA_TOKEN in secrets.h\n");
  }
  logf("ota: update check requested over HTTP");
  return httpd_resp_sendstr(req, "Checking SimpleOTA for an update; see /log\n");
}

// The MJPEG stream runs in its own task so it doesn't block the server.
static void streamTask(void *arg) {
  httpd_req_t *req = (httpd_req_t *)arg;
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  uint8_t *buf = nullptr;
  size_t cap = 0, len = 0;
  uint32_t seq = 0;
  int misses = 0;
  char part[96];
  for (;;) {
    uint32_t n = frameGet(&buf, &cap, &len, seq, 2000);
    if (!n) {
      if (++misses >= 5) break;
      continue;
    }
    misses = 0;
    seq = n;
    int hl = snprintf(part, sizeof part, "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                      (unsigned)len);
    if (httpd_resp_send_chunk(req, part, hl) != ESP_OK) break;
    if (httpd_resp_send_chunk(req, (const char *)buf, len) != ESP_OK) break;
  }
  free(buf);
  httpd_req_async_handler_complete(req);
  s_streams--;
  vTaskDelete(nullptr);
}

static esp_err_t streamHandler(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  if (s_streams >= HTTP_MAX_STREAMS) {
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_sendstr(req, "Too many viewers");
    return ESP_OK;
  }
  httpd_req_t *copy = nullptr;
  if (httpd_req_async_handler_begin(req, &copy) != ESP_OK) return ESP_FAIL;
  s_streams++;
  if (xTaskCreate(streamTask, "mjpeg", 4096, copy, 4, nullptr) != pdPASS) {
    s_streams--;
    httpd_req_async_handler_complete(copy);
    return ESP_FAIL;
  }
  return ESP_OK;
}

static esp_err_t onvifHandler(httpd_req_t *req) {
  size_t total = req->content_len;
  if (total == 0 || total > 32768) {
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad SOAP request");
  }
  String body;
  body.reserve(total + 1);
  char tmp[512];
  size_t got = 0;
  while (got < total) {
    int r = httpd_req_recv(req, tmp, min(sizeof tmp, total - got));
    if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
    if (r <= 0) return ESP_FAIL;
    body.concat(tmp, r);
    got += r;
  }
  char ip[48];
  clientIp(req, ip, sizeof ip);
  String out;
  int status = onvifHandle(body, ip, out);
  httpd_resp_set_status(req, status == 200 ? "200 OK" : status == 400 ? "400 Bad Request" : "500 Internal Server Error");
  httpd_resp_set_type(req, "application/soap+xml; charset=utf-8");
  return httpd_resp_send(req, out.c_str(), out.length());
}

void webBegin() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = HTTP_PORT;
  cfg.max_open_sockets = 5;
  cfg.lru_purge_enable = true;
  cfg.stack_size = 4608;
  cfg.max_uri_handlers = 8;
  cfg.uri_match_fn = httpd_uri_match_wildcard;
  if (httpd_start(&s_server, &cfg) != ESP_OK) {
    logf("web: failed to start the HTTP server");
    return;
  }
  httpd_uri_t uris[] = {
    {.uri = "/", .method = HTTP_GET, .handler = indexHandler, .user_ctx = nullptr},
    {.uri = "/stream", .method = HTTP_GET, .handler = streamHandler, .user_ctx = nullptr},
    {.uri = "/snapshot.jpg", .method = HTTP_GET, .handler = snapshotHandler, .user_ctx = nullptr},
    {.uri = "/log", .method = HTTP_GET, .handler = logHandler, .user_ctx = nullptr},
    {.uri = "/update", .method = HTTP_POST, .handler = updateHandler, .user_ctx = nullptr},
    {.uri = "/reg", .method = HTTP_GET, .handler = regHandler, .user_ctx = nullptr},
    {.uri = "/onvif/*", .method = HTTP_POST, .handler = onvifHandler, .user_ctx = nullptr},
  };
  for (auto &u : uris) httpd_register_uri_handler(s_server, &u);
  logf("web: listening on port %d", HTTP_PORT);
}
