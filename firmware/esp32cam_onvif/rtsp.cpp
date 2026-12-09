// RTSP server. Streams H.264 (RFC 6184) with VIDEO_H264, otherwise the camera's JPEG frames as
// RTP/JPEG (RFC 2435). Supports RTP over the RTSP TCP connection (interleaved) and over UDP.

#include "app.h"
#include "h264.h"
#include "lwip/sockets.h"
#include "esp_random.h"
#include "esp_timer.h"
#include <atomic>

#define RTSP_INBUF 2048
#define RTSP_SESSION_STACK 3584
#define RTP_MAX_PACKET 1400

struct RtspSession {
  int sock = -1;
  sockaddr_in peer{};
  char peerIp[16] = {0};
  int slot = -1;
  bool tcp = false;
  uint8_t rtpChannel = 0;
  int udpSock = -1;
  uint16_t clientRtpPort = 0;
  bool playing = false;
  bool authed = !RTSP_REQUIRE_AUTH;
  uint32_t ssrc = 0;
  uint16_t seq = 0;
  char sessionId[17] = {0};
  char nonce[33] = {0};
  uint32_t lastActivity = 0;
  int viewer = -1;  // H.264 viewer slot while playing
};

static std::atomic<int> s_clients{0};
static bool s_slotUsed[RTSP_MAX_CLIENTS];
static portMUX_TYPE s_slotMux = portMUX_INITIALIZER_UNLOCKED;

int rtspClientCount() {
  return s_clients;
}

static int claimSlot() {
  int slot = -1;
  portENTER_CRITICAL(&s_slotMux);
  for (int i = 0; i < RTSP_MAX_CLIENTS; i++) {
    if (!s_slotUsed[i]) {
      s_slotUsed[i] = true;
      slot = i;
      s_clients++;
      break;
    }
  }
  portEXIT_CRITICAL(&s_slotMux);
  return slot;
}

static void releaseSlot(int slot) {
  portENTER_CRITICAL(&s_slotMux);
  s_slotUsed[slot] = false;
  s_clients--;
  portEXIT_CRITICAL(&s_slotMux);
}

// Each send() is copied into internal RAM (TCP buffers, then Wi-Fi's), which two viewers on a slow
// link can nearly exhaust. Sending in small pieces, and pausing while internal RAM is low, keeps a
// reserve for everything else.
#define RTSP_SEND_PIECE 2048
#define RTSP_MIN_FREE_INTERNAL (16 * 1024)

static bool sendAll(int fd, const uint8_t *d, size_t n) {
  while (n) {
    for (int waited = 0; waited < 500 && heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) <
                                             RTSP_MIN_FREE_INTERNAL;
         waited += 2)
      vTaskDelay(pdMS_TO_TICKS(2));
    int r = send(fd, d, n < RTSP_SEND_PIECE ? n : RTSP_SEND_PIECE, 0);
    if (r <= 0) return false;  // includes the 3 s send timeout
    d += r;
    n -= r;
  }
  return true;
}

// Case-insensitive header lookup.
static String header(const String &req, const char *name) {
  int nl = strlen(name);
  int p = 0;
  while ((p = req.indexOf("\r\n", p)) >= 0) {
    p += 2;
    if (p + nl < (int)req.length() && req[p + nl] == ':' && strncasecmp(req.c_str() + p, name, nl) == 0) {
      int e = req.indexOf("\r\n", p);
      String v = req.substring(p + nl + 1, e < 0 ? req.length() : e);
      v.trim();
      return v;
    }
  }
  return String();
}

static bool authOk(RtspSession &s, const String &req, const String &method) {
  if (s.authed) return true;
  String a = header(req, "Authorization");
  if (a.startsWith("Basic ")) return s.authed = httpBasicOk(a.c_str());
  if (!a.startsWith("Digest ")) return false;
  return s.authed = digestOk(a, method.c_str(), s.nonce, nullptr);
}

static uint32_t rtpTimestamp() {
  return (uint32_t)((esp_timer_get_time() * 9) / 100);  // 90 kHz
}

// ---------------------------------------------------------------------------------------------
// JPEG -> RTP/JPEG

#if !VIDEO_H264
struct JpegInfo {
  const uint8_t *scan;
  size_t scanLen;
  const uint8_t *qt[2];
  uint8_t type;
  uint16_t width, height, restartInterval;
};

static bool parseJpeg(const uint8_t *b, size_t n, JpegInfo &j) {
  memset(&j, 0, sizeof j);
  if (n < 4 || b[0] != 0xFF || b[1] != 0xD8) return false;
  size_t i = 2;
  bool haveSof = false;
  while (i + 4 <= n) {
    if (b[i] != 0xFF) return false;
    uint8_t m = b[i + 1];
    if (m == 0xFF) {
      i++;
      continue;
    }
    if (m == 0xD8 || m == 0x01 || (m >= 0xD0 && m <= 0xD7)) {
      i += 2;
      continue;
    }
    uint16_t L = (b[i + 2] << 8) | b[i + 3];
    if (L < 2 || i + 2 + L > n) return false;
    const uint8_t *seg = b + i + 4;
    size_t segLen = L - 2;
    switch (m) {
      case 0xDB: {  // quantization tables
        size_t k = 0;
        while (k < segLen) {
          uint8_t precision = seg[k] >> 4, id = seg[k] & 0x0F;
          size_t tl = precision ? 128 : 64;
          if (k + 1 + tl > segLen) return false;
          if (precision == 0 && id < 2) j.qt[id] = seg + k + 1;
          k += 1 + tl;
        }
        break;
      }
      case 0xC0:
      case 0xC1: {  // start of frame
        if (segLen < 15 || seg[5] != 3) return false;
        j.height = (seg[1] << 8) | seg[2];
        j.width = (seg[3] << 8) | seg[4];
        uint8_t ySampling = seg[7];
        if (ySampling == 0x21) j.type = 0;       // 4:2:2
        else if (ySampling == 0x22) j.type = 1;  // 4:2:0
        else return false;
        haveSof = true;
        break;
      }
      case 0xDD:  // restart interval
        if (segLen >= 2) j.restartInterval = (seg[0] << 8) | seg[1];
        break;
      case 0xDA: {  // start of scan: entropy-coded data runs to the EOI marker
        size_t start = i + 2 + L, end = n;
        while (end >= start + 2 && !(b[end - 2] == 0xFF && b[end - 1] == 0xD9)) end--;
        if (end < start + 2) return false;
        j.scan = b + start;
        j.scanLen = end - 2 - start;
        return haveSof && j.qt[0] && j.qt[1] && j.width <= 2040 && j.height <= 2040;
      }
    }
    i += 2 + L;
  }
  return false;
}

static bool sendFrame(RtspSession &s, const uint8_t *jpg, size_t len, uint8_t *pkt) {
  JpegInfo j;
  if (!parseJpeg(jpg, len, j)) {
    static uint32_t warned = 0;
    if (warned++ % 100 == 0) logf("rtsp: skipped a JPEG frame that could not be parsed");
    return true;
  }
  const uint32_t ts = rtpTimestamp();
  size_t off = 0;
  while (off < j.scanLen) {
    uint8_t *p = pkt + 4;  // room for the interleaved header
    size_t h = 0;
    p[h++] = 0x80;
    p[h++] = 26;  // payload type JPEG
    p[h++] = s.seq >> 8;
    p[h++] = s.seq & 0xFF;
    p[h++] = ts >> 24;
    p[h++] = ts >> 16;
    p[h++] = ts >> 8;
    p[h++] = ts;
    p[h++] = s.ssrc >> 24;
    p[h++] = s.ssrc >> 16;
    p[h++] = s.ssrc >> 8;
    p[h++] = s.ssrc;
    // RFC 2435 main header
    p[h++] = 0;
    p[h++] = off >> 16;
    p[h++] = off >> 8;
    p[h++] = off;
    p[h++] = j.type + (j.restartInterval ? 64 : 0);
    p[h++] = 255;  // Q >= 128: quantization tables are sent in-band
    p[h++] = j.width / 8;
    p[h++] = j.height / 8;
    if (j.restartInterval) {
      p[h++] = j.restartInterval >> 8;
      p[h++] = j.restartInterval & 0xFF;
      p[h++] = 0xFF;  // F=1, L=1, count=0x3FFF: packets aren't aligned to restart intervals
      p[h++] = 0xFF;
    }
    if (off == 0) {
      p[h++] = 0;  // MBZ
      p[h++] = 0;  // precision: 8-bit tables
      p[h++] = 0;
      p[h++] = 128;  // length of two tables
      memcpy(p + h, j.qt[0], 64);
      h += 64;
      memcpy(p + h, j.qt[1], 64);
      h += 64;
    }
    size_t chunk = min((size_t)(RTP_MAX_PACKET - h), j.scanLen - off);
    memcpy(p + h, j.scan + off, chunk);
    off += chunk;
    if (off >= j.scanLen) p[1] |= 0x80;  // marker: last packet of the frame
    size_t plen = h + chunk;
    s.seq++;
    if (s.tcp) {
      pkt[0] = '$';
      pkt[1] = s.rtpChannel;
      pkt[2] = plen >> 8;
      pkt[3] = plen & 0xFF;
      if (!sendAll(s.sock, pkt, plen + 4)) return false;
    } else {
      sockaddr_in to = s.peer;
      to.sin_port = htons(s.clientRtpPort);
      for (int attempt = 0; attempt < 3; attempt++) {
        if (sendto(s.udpSock, p, plen, 0, (sockaddr *)&to, sizeof to) >= 0) break;
        vTaskDelay(pdMS_TO_TICKS(2));  // lwIP out of buffers; give Wi-Fi a moment
      }
    }
  }
  return true;
}
#endif

// ---------------------------------------------------------------------------------------------
// H.264 -> RTP (RFC 6184): small NAL units go one per packet, bigger ones are split into FU-A
// fragments. Over TCP, packets are gathered into one buffer and sent in large writes.

#if VIDEO_H264
#define TX_CAP 16384

struct Tx {
  uint8_t *buf;
  size_t len;
  uint32_t udpPackets;
};

static bool txFlush(RtspSession &s, Tx &tx) {
  bool ok = !tx.len || sendAll(s.sock, tx.buf, tx.len);
  tx.len = 0;
  return ok;
}

// Sends one RTP packet whose payload is prefix (0..2 bytes) followed by body.
static bool rtpPacket(RtspSession &s, Tx &tx, uint32_t ts, bool marker, const uint8_t *prefix, size_t plen,
                      const uint8_t *body, size_t blen) {
  const size_t rtpLen = 12 + plen + blen;
  if (s.tcp && tx.len + 4 + rtpLen > TX_CAP && !txFlush(s, tx)) return false;
  uint8_t *o = s.tcp ? tx.buf + tx.len : tx.buf;
  size_t h = 0;
  if (s.tcp) {
    o[h++] = '$';
    o[h++] = s.rtpChannel;
    o[h++] = rtpLen >> 8;
    o[h++] = rtpLen & 0xFF;
  }
  o[h++] = 0x80;
  o[h++] = 96 | (marker ? 0x80 : 0);
  o[h++] = s.seq >> 8;
  o[h++] = s.seq & 0xFF;
  o[h++] = ts >> 24;
  o[h++] = ts >> 16;
  o[h++] = ts >> 8;
  o[h++] = ts;
  o[h++] = s.ssrc >> 24;
  o[h++] = s.ssrc >> 16;
  o[h++] = s.ssrc >> 8;
  o[h++] = s.ssrc;
  memcpy(o + h, prefix, plen);
  memcpy(o + h + plen, body, blen);
  s.seq++;
  if (s.tcp) {
    tx.len += h + plen + blen;
    return true;
  }
  sockaddr_in to = s.peer;
  to.sin_port = htons(s.clientRtpPort);
  for (int attempt = 0; attempt < 25; attempt++) {
    if (sendto(s.udpSock, o, rtpLen, 0, (sockaddr *)&to, sizeof to) >= 0) break;
    vTaskDelay(pdMS_TO_TICKS(2));  // lwIP out of buffers; give Wi-Fi a moment
  }
  // Pace bursts (keyframes are hundreds of packets) so the Wi-Fi queue doesn't overflow.
  if (++tx.udpPackets % 6 == 0) vTaskDelay(1);
  return true;
}

static bool sendAccessUnit(RtspSession &s, const AuView &au, Tx &tx) {
  const size_t maxBody = RTP_MAX_PACKET - 12;
  for (int n = 0; n < au.nalCount; n++) {
    const uint8_t *nal = au.data + au.off[n];
    const size_t len = au.len[n];
    const bool lastNal = n == au.nalCount - 1;
    if (len <= maxBody) {
      if (!rtpPacket(s, tx, au.ts, lastNal, nullptr, 0, nal, len)) return false;
      continue;
    }
    const uint8_t hdr = nal[0];
    size_t off = 1;
    while (off < len) {
      size_t chunk = min(maxBody - 2, len - off);
      uint8_t fu[2];
      fu[0] = (hdr & 0xE0) | 28;  // FU indicator: F and NRI from the NAL, type FU-A
      fu[1] = hdr & 0x1F;         // FU header: original NAL type
      if (off == 1) fu[1] |= 0x80;  // start
      const bool end = off + chunk >= len;
      if (end) fu[1] |= 0x40;
      if (!rtpPacket(s, tx, au.ts, lastNal && end, fu, 2, nal + off, chunk)) return false;
      off += chunk;
    }
  }
  return !s.tcp || txFlush(s, tx);
}
#endif

// ---------------------------------------------------------------------------------------------
// RTSP requests

static String sdp() {
  String ip = ipString();
  String s;
  s += "v=0\r\n";
  s += "o=- " + String(esp_random() & 0x7FFFFFFF) + " 1 IN IP4 " + ip + "\r\n";
  s += "s=" + String(g_id.hostname) + "\r\n";
  s += "c=IN IP4 0.0.0.0\r\n";
  s += "t=0 0\r\n";
  s += "a=control:*\r\n";
  s += "a=range:npt=0-\r\n";
#if VIDEO_H264
  s += "m=video 0 RTP/AVP 96\r\n";
  s += "a=rtpmap:96 H264/90000\r\n";
  s += "a=fmtp:96 packetization-mode=1;profile-level-id=" + String(h264ProfileLevelId()) +
       ";sprop-parameter-sets=" + h264Sprop() + "\r\n";
  s += "a=control:track1\r\n";
  s += "a=framerate:" + String(CAM_MAX_FPS) + "\r\n";
  s += "a=framesize:96 " + String(frameWidth()) + "-" + String(frameHeight()) + "\r\n";
#else
  s += "m=video 0 RTP/AVP 26\r\n";
  s += "a=rtpmap:26 JPEG/90000\r\n";
  s += "a=control:track1\r\n";
  s += "a=framerate:" + String(CAM_MAX_FPS) + "\r\n";
  s += "a=framesize:26 " + String(frameWidth()) + "-" + String(frameHeight()) + "\r\n";
#endif
  s += "a=x-dimensions:" + String(frameWidth()) + "," + String(frameHeight()) + "\r\n";
  return s;
}

static bool openUdp(RtspSession &s, uint16_t &serverPort) {
  serverPort = RTP_UDP_BASE_PORT + 2 * s.slot;
  s.udpSock = socket(AF_INET, SOCK_DGRAM, 0);
  if (s.udpSock < 0) return false;
  int one = 1;
  setsockopt(s.udpSock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(serverPort);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(s.udpSock, (sockaddr *)&a, sizeof a) < 0) {
    close(s.udpSock);
    s.udpSock = -1;
    return false;
  }
  return true;
}

// Returns false when the connection should close.
static bool handleRequest(RtspSession &s, const String &req) {
  int sp1 = req.indexOf(' '), sp2 = req.indexOf(' ', sp1 + 1);
  if (sp1 < 0 || sp2 < 0) return false;
  String method = req.substring(0, sp1), uri = req.substring(sp1 + 1, sp2);
  String cseq = header(req, "CSeq");
  if (method != "GET_PARAMETER") logf("rtsp: %s %s from %s", method.c_str(), uri.c_str(), s.peerIp);

  auto reply = [&](const char *status, const String &extra, const String &body) {
    String r = "RTSP/1.0 ";
    r += status;
    r += "\r\nCSeq: " + cseq + "\r\nServer: esp32cam-onvif/" FW_VERSION "\r\n";
    r += extra;
    if (body.length()) r += "Content-Length: " + String(body.length()) + "\r\n";
    r += "\r\n";
    r += body;
    return sendAll(s.sock, (const uint8_t *)r.c_str(), r.length());
  };
  const String sessionHdr = "Session: " + String(s.sessionId) + ";timeout=60\r\n";

  if (method == "OPTIONS") {
    return reply("200 OK", "Public: OPTIONS, DESCRIBE, SETUP, PLAY, PAUSE, TEARDOWN, GET_PARAMETER, SET_PARAMETER\r\n",
                 "");
  }
  if (method == "TEARDOWN") {
    reply("200 OK", sessionHdr, "");
    return false;
  }
  if (method == "GET_PARAMETER" || method == "SET_PARAMETER") {
    return reply("200 OK", sessionHdr, "");
  }
  if (method != "DESCRIBE" && method != "SETUP" && method != "PLAY" && method != "PAUSE") {
    return reply("501 Not Implemented", "", "");
  }
  if (!authOk(s, req, method)) {
    logf("rtsp: %s from %s refused: %s", method.c_str(), s.peerIp,
         header(req, "Authorization").length() ? "wrong username or password" : "no username/password sent (asking)");
    return reply("401 Unauthorized", "WWW-Authenticate: Digest realm=\"esp32cam\", nonce=\"" + String(s.nonce) + "\"\r\n",
                 "");
  }
  if (method == "DESCRIBE") {
    return reply("200 OK", "Content-Base: " + rtspUrl() + "/\r\nContent-Type: application/sdp\r\n", sdp());
  }
  if (method == "SETUP") {
    String t = header(req, "Transport");
    String tr;
    if (t.indexOf("multicast") >= 0) return reply("461 Unsupported Transport", "", "");
    if (t.indexOf("RTP/AVP/TCP") >= 0) {
      s.tcp = true;
      int p = t.indexOf("interleaved=");
      s.rtpChannel = p >= 0 ? t.substring(p + 12).toInt() : 0;
      tr = "RTP/AVP/TCP;unicast;interleaved=" + String(s.rtpChannel) + "-" + String(s.rtpChannel + 1);
    } else {
      int p = t.indexOf("client_port=");
      if (p < 0) return reply("461 Unsupported Transport", "", "");
      s.clientRtpPort = t.substring(p + 12).toInt();
      uint16_t serverPort;
      if (s.udpSock < 0 && !openUdp(s, serverPort)) return reply("500 Internal Server Error", "", "");
      serverPort = RTP_UDP_BASE_PORT + 2 * s.slot;
      tr = "RTP/AVP;unicast;client_port=" + String(s.clientRtpPort) + "-" + String(s.clientRtpPort + 1) +
           ";server_port=" + String(serverPort) + "-" + String(serverPort + 1);
    }
    char ssrc[9];
    snprintf(ssrc, sizeof ssrc, "%08lX", (unsigned long)s.ssrc);
    tr += ";ssrc=";
    tr += ssrc;
    logf("rtsp: %s streaming over %s", s.peerIp, s.tcp ? "TCP" : "UDP");
    return reply("200 OK", "Transport: " + tr + "\r\n" + sessionHdr, "");
  }
  if (method == "PLAY") {
    s.playing = true;
#if VIDEO_H264
    if (s.viewer < 0) s.viewer = h264ViewerStart();
#endif
    String info = "Range: npt=0.000-\r\nRTP-Info: url=" + rtspUrl() + "/track1;seq=" + String(s.seq) +
                  ";rtptime=" + String(rtpTimestamp()) + "\r\n";
    return reply("200 OK", sessionHdr + info, "");
  }
  // PAUSE
  s.playing = false;
  h264ViewerStop(s.viewer);
  s.viewer = -1;
  return reply("200 OK", sessionHdr, "");
}

static void sessionTask(void *arg) {
  RtspSession *s = (RtspSession *)arg;
  // Buffers go to PSRAM where possible: internal RAM is what Wi-Fi needs to send.
#if VIDEO_H264
  uint8_t *pkt = nullptr;
  Tx tx = {(uint8_t *)ps_malloc(TX_CAP), 0, 0};
  bool alive = tx.buf != nullptr;
#else
  uint8_t *pkt = (uint8_t *)malloc(RTP_MAX_PACKET + 8);
  bool alive = pkt != nullptr;
#endif
  char *in = (char *)(psramFound() ? ps_malloc(RTSP_INBUF) : malloc(RTSP_INBUF));
  size_t inLen = 0, skip = 0;
#if !VIDEO_H264
  uint8_t *frame = nullptr;
  size_t cap = 0, flen = 0;
  uint32_t frameSeq = 0, lastFrameMs = 0;
  const uint32_t interval = 1000 / CAM_MAX_FPS;
#endif
  alive = alive && in;

  while (alive) {
    memWatch("rtsp session");
    int r = recv(s->sock, in + inLen, RTSP_INBUF - 1 - inLen, MSG_DONTWAIT);
    if (r == 0) break;
    if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK) break;
    if (r > 0) {
      inLen += r;
      s->lastActivity = millis();
    }
    // Drop the rest of an interleaved packet (RTCP from the client) that didn't fit.
    if (skip) {
      size_t d = min(skip, inLen);
      memmove(in, in + d, inLen - d);
      inLen -= d;
      skip -= d;
    }
    while (alive && inLen > 0 && !skip) {
      if (in[0] == '$') {
        if (inLen < 4) break;
        size_t L = 4 + (((uint8_t)in[2] << 8) | (uint8_t)in[3]);
        if (inLen < L) {
          if (L > RTSP_INBUF - 1) {
            skip = L - inLen;
            inLen = 0;
          }
          break;
        }
        memmove(in, in + L, inLen - L);
        inLen -= L;
        continue;
      }
      in[inLen] = 0;
      char *end = strstr(in, "\r\n\r\n");
      if (!end) {
        if (inLen >= RTSP_INBUF - 1) inLen = 0;  // oversized garbage
        break;
      }
      size_t reqLen = end + 4 - in;
      String req;
      req.concat(in, reqLen);
      size_t bodyLen = header(req, "Content-Length").toInt();
      if (inLen < reqLen + bodyLen) break;
      if (!handleRequest(*s, req)) alive = false;
      memmove(in, in + reqLen + bodyLen, inLen - reqLen - bodyLen);
      inLen -= reqLen + bodyLen;
    }
#if VIDEO_H264
    if (alive && s->playing && s->viewer >= 0) {
      AuView au;
      if (h264Next(s->viewer, au)) {
        bool ok = sendAccessUnit(*s, au, tx);
        memWatch(au.idr ? "rtsp after a keyframe" : "rtsp after a frame");
        h264Done(s->viewer, au.seq);
        if (!ok) {
          logf("rtsp: %s stopped receiving (errno %d, last heard from it %lu ms ago)", s->peerIp, errno,
               (unsigned long)(millis() - s->lastActivity));
          alive = false;
        }
        continue;  // check for the next frame straight away
      }
    }
#else
    if (alive && s->playing && millis() - lastFrameMs >= interval) {
      uint32_t n = frameGet(&frame, &cap, &flen, frameSeq, 0);
      if (n) {
        frameSeq = n;
        lastFrameMs = millis();
        if (!sendFrame(*s, frame, flen, pkt)) {
          logf("rtsp: %s stopped receiving", s->peerIp);
          alive = false;
        }
      }
    }
#endif
    // UDP viewers and idle connections must send keepalives (GET_PARAMETER/OPTIONS).
    if ((!s->tcp || !s->playing) && millis() - s->lastActivity > RTSP_SESSION_TIMEOUT_MS) {
      logf("rtsp: %s timed out", s->peerIp);
      alive = false;
    }
    vTaskDelay(pdMS_TO_TICKS(r > 0 ? 1 : 5));
  }

  logf("rtsp: %s disconnected (session used %u of %u bytes of stack)", s->peerIp,
       (unsigned)(RTSP_SESSION_STACK - uxTaskGetStackHighWaterMark(nullptr)), (unsigned)RTSP_SESSION_STACK);
  h264ViewerStop(s->viewer);
#if VIDEO_H264
  free(tx.buf);
#else
  free(frame);
#endif
  close(s->sock);
  if (s->udpSock >= 0) close(s->udpSock);
  free(pkt);
  free(in);
  releaseSlot(s->slot);
  delete s;
  vTaskDelete(nullptr);
}

static void serverTask(void *) {
  int ls = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(RTSP_PORT);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (ls < 0 || bind(ls, (sockaddr *)&a, sizeof a) < 0 || listen(ls, 2) < 0) {
    logf("rtsp: could not listen on port %d", RTSP_PORT);
    vTaskDelete(nullptr);
    return;
  }
  logf("rtsp: listening on port %d", RTSP_PORT);
  for (;;) {
    sockaddr_in peer;
    socklen_t pl = sizeof peer;
    int c = accept(ls, (sockaddr *)&peer, &pl);
    if (c < 0) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    char ip[16];
    inet_ntop(AF_INET, &peer.sin_addr, ip, sizeof ip);
    int slot = claimSlot();
    if (slot < 0) {
      static const char busy[] = "RTSP/1.0 503 Service Unavailable\r\n\r\n";
      send(c, busy, sizeof busy - 1, 0);
      close(c);
      logf("rtsp: turned away %s, already %d clients", ip, RTSP_MAX_CLIENTS);
      continue;
    }
    logf("rtsp: connection from %s", ip);
    setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    timeval tv = {3, 0};
    setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);

    RtspSession *s = new RtspSession();
    s->sock = c;
    s->peer = peer;
    strlcpy(s->peerIp, ip, sizeof s->peerIp);
    s->slot = slot;
    s->ssrc = esp_random();
    s->seq = esp_random() & 0xFFFF;
    snprintf(s->sessionId, sizeof s->sessionId, "%08lX%08lX", (unsigned long)esp_random(),
             (unsigned long)esp_random());
    snprintf(s->nonce, sizeof s->nonce, "%08lx%08lx%08lx%08lx", (unsigned long)esp_random(),
             (unsigned long)esp_random(), (unsigned long)esp_random(), (unsigned long)esp_random());
    s->lastActivity = millis();
    // On core 0 with the TCP/IP stack, leaving core 1 to the JPEG decoder.
    if (xTaskCreatePinnedToCore(sessionTask, "rtsp-session", RTSP_SESSION_STACK, s, 5, nullptr, 0) != pdPASS) {
      logf("rtsp: out of memory for a new session");
      close(c);
      releaseSlot(slot);
      delete s;
    }
  }
}

void rtspBegin() {
  xTaskCreate(serverTask, "rtsp", 3072, nullptr, 4, nullptr);
}
