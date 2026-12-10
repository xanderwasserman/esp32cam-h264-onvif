#pragma once

#include <Arduino.h>
#include "config.h"

struct DeviceIdentity {
  char hostname[33];
  char mac[18];     // AA:BB:CC:DD:EE:FF
  char serial[13];  // AABBCCDDEEFF
  char uuid[37];    // stable, derived from the MAC
};
extern DeviceIdentity g_id;

// ---- common.cpp ----
void identityInit();
void logInit();
void logf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
size_t logDump(char *out, size_t cap);
String ipString();
String deviceServiceUrl();
String mediaServiceUrl();
String snapshotUrl();
String rtspUrl();
String newUuid();
int scopeCount();
String scopeAt(int i);
void rebootSoon();

// ---- xml.cpp ----
// Finds the first element with this local name (any namespace prefix) at or after `from`.
bool findElement(const String &x, const char *local, int from, int &tagStart, int &contentStart, int &contentEnd);
String xmlText(const String &x, const char *local);

// ---- auth.cpp ----
String base64Encode(const uint8_t *data, size_t len);
bool wsseCheck(const String &soap);
bool httpBasicOk(const char *authorizationHeader);
#define DIGEST_REALM "esp32cam"
// Checks an "Authorization: Digest ..." header against either nonce we handed out (nonce2 may be null).
bool digestOk(const String &header, const char *method, const char *nonce1, const char *nonce2);
String md5Hex(const String &s);

// ---- camera.cpp ----
// Tracks the lowest free internal RAM and where it was seen; memWatchTake returns it and resets.
void memWatch(const char *where);
uint32_t memWatchTake(const char **where);

bool cameraBegin();
void cameraPause(bool pause);  // stops capturing (while a firmware update downloads)
extern uint32_t g_bootCrashes;  // crashes in a row before this boot
bool cameraOk();
uint16_t frameWidth();
uint16_t frameHeight();
float cameraFps();
// Copies the newest JPEG into *buf (growing it as needed) if its sequence number differs from
// lastSeq, waiting up to waitMs for one. Returns the new sequence number, or 0 if none arrived.
uint32_t frameGet(uint8_t **buf, size_t *cap, size_t *len, uint32_t lastSeq, uint32_t waitMs);

// ---- ota.cpp ----
void otaBegin();      // starts SimpleOTA updates, if secrets.h has a token
void otaPoll();       // from loop(): confirms a new firmware on trial once it works
bool otaCheckNow();   // asks SimpleOTA for an update now; false if updates are off
uint32_t otaBuild();  // the SimpleOTA build number this firmware reports, 0 if none
// ---- serial_cmd.cpp ----
void serialCommandsBegin();
void serialCommandsPoll();

// ---- services ----
void webBegin();
void rtspBegin();
int rtspClientCount();
void discoveryBegin();
void discoverySendHello();
int onvifHandle(const String &request, const char *clientIp, String &response);
