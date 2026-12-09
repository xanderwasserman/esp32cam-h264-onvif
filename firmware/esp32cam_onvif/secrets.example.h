#pragma once

// Copy this file to secrets.h and fill it in. secrets.h is ignored by git.

#define WIFI_SSID "your-wifi-name"
#define WIFI_PASSWORD "your-wifi-password"

// The username and password you give UniFi Protect when adopting the camera.
// Also protects the RTSP stream and the camera's web page.
#define ONVIF_USER "admin"
#define ONVIF_PASSWORD "change-me"

// Password for firmware updates over Wi-Fi.
#define OTA_PASSWORD "change-me-too"

// Optional: name this camera, e.g. "cam-hallway". Leave empty for esp32cam-xxxx.
#define CAM_HOSTNAME ""
