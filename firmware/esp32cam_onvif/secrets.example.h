#pragma once

// Copy this file to secrets.h and fill it in. secrets.h is ignored by git.

#define WIFI_SSID "your-wifi-name"
#define WIFI_PASSWORD "your-wifi-password"

// The username and password you give UniFi Protect when adopting the camera.
// Also protects the RTSP stream and the camera's web page.
#define ONVIF_USER "admin"
#define ONVIF_PASSWORD "change-me"

// Optional: firmware updates over the internet from SimpleOTA (https://simpleota.com). Leave the
// token empty to turn them off; tools/flash-cable.sh still updates the camera over USB.
//
// A project token with the "device" scope only (never "api": an api token can upload firmware).
#define SIMPLEOTA_TOKEN ""
