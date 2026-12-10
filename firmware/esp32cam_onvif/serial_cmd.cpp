// Commands over the USB-serial cable, one per line at 115200 baud:
//   STATUS               one-line summary
//   LOG                  the recent log
//   SCAN                 list visible Wi-Fi networks
//   UPDATE               ask SimpleOTA for an update now
//   REBOOT               restart
//   SERIALOTA <size> <md5>
//                        firmware update over the cable (see tools/serial_ota.py): the board answers
//                        "SOTA READY", then acknowledges each 4096-byte block with "SOTA ACK <bytes>",
//                        and ends with "SOTA OK" before restarting, or "SOTA ERR <reason>".
// This lets the board be updated and inspected over the cable without IO0/RST, even with no Wi-Fi.

#include "app.h"
#include <WiFi.h>
#include <Update.h>

#define SOTA_BLOCK 4096

int wifiScan();  // esp32cam_onvif.ino

void serialCommandsBegin() {
  Serial.setRxBufferSize(SOTA_BLOCK + 1024);
  Serial.begin(115200);
}

static void serialUpdate(size_t size, const String &md5) {
  logf("serial: firmware update of %u bytes starting", (unsigned)size);
  if (!Update.begin(size)) {
    Serial.printf("SOTA ERR begin: %s\n", Update.errorString());
    return;
  }
  if (md5.length() == 32) Update.setMD5(md5.c_str());
  uint8_t *buf = (uint8_t *)malloc(SOTA_BLOCK);
  if (!buf) {
    Update.abort();
    Serial.println("SOTA ERR out of memory");
    return;
  }
  Serial.setTimeout(15000);
  Serial.println("SOTA READY");
  size_t got = 0;
  while (got < size) {
    size_t want = min((size_t)SOTA_BLOCK, size - got);
    size_t n = Serial.readBytes(buf, want);
    if (n != want) {
      Serial.printf("SOTA ERR timeout after %u bytes\n", (unsigned)got);
      Update.abort();
      free(buf);
      return;
    }
    if (Update.write(buf, n) != n) {
      Serial.printf("SOTA ERR write: %s\n", Update.errorString());
      Update.abort();
      free(buf);
      return;
    }
    got += n;
    Serial.printf("SOTA ACK %u\n", (unsigned)got);
  }
  free(buf);
  if (!Update.end(true)) {
    Serial.printf("SOTA ERR finish: %s\n", Update.errorString());
    return;
  }
  Serial.println("SOTA OK");
  Serial.flush();
  delay(300);
  ESP.restart();
}

static void runCommand(String line) {
  line.trim();
  if (line.startsWith("SERIALOTA ")) {
    int sp = line.indexOf(' ', 10);
    size_t size = line.substring(10, sp < 0 ? line.length() : sp).toInt();
    String md5 = sp < 0 ? String() : line.substring(sp + 1);
    md5.trim();
    if (size == 0) {
      Serial.println("SOTA ERR bad size");
      return;
    }
    serialUpdate(size, md5);
  } else if (line == "LOG") {
    const size_t cap = 20000;
    char *buf = (char *)(psramFound() ? ps_malloc(cap) : malloc(cap));
    if (!buf) return;
    size_t n = logDump(buf, cap);
    Serial.println("--- log ---");
    Serial.write((const uint8_t *)buf, n);
    Serial.println("--- end ---");
    free(buf);
  } else if (line == "STATUS") {
    Serial.printf("STATUS fw=%s build=%u host=%s mac=%s wifi=%s ssid=\"%s\" ip=%s rssi=%d fps=%.1f rtsp=%d heap=%u psram=%u up=%lus\n",
                  FW_VERSION, (unsigned)otaBuild(), g_id.hostname, g_id.mac, WiFi.status() == WL_CONNECTED ? "up" : "down", WiFi.SSID().c_str(),
                  ipString().c_str(), WiFi.RSSI(), cameraFps(), rtspClientCount(), (unsigned)ESP.getFreeHeap(),
                  (unsigned)ESP.getFreePsram(), (unsigned long)(millis() / 1000));
  } else if (line == "UPDATE") {
    Serial.println(otaCheckNow() ? "checking SimpleOTA for an update" : "SimpleOTA updates are off");
  } else if (line == "SCAN") {
    wifiScan();
  } else if (line == "REBOOT") {
    Serial.println("rebooting");
    Serial.flush();
    ESP.restart();
  } else if (line.length()) {
    Serial.printf("unknown command: %s (try STATUS, LOG, SCAN, UPDATE, REBOOT)\n", line.c_str());
  }
}

void serialCommandsPoll() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) runCommand(line);
      line = "";
    } else if (line.length() < 200) {
      line += c;
    }
  }
}
