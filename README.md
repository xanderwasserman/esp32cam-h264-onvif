# esp32cam-h264-onvif

Firmware that turns an inexpensive AI-Thinker ESP32-CAM into a standalone ONVIF camera with a 640x480 H.264 stream at up to 30 fps, so UniFi Protect (or another NVR) can find and adopt it without a server in between.

The ESP32 has no video encoder, so the firmware has its own: a JPEG decoder and an H.264 encoder written for this chip, running on both cores at once (see [How the video works](#how-the-video-works)).

<p>
  <img src="docs/images/board.jpg" alt="The AI-Thinker ESP32-CAM board with its OV2640 camera" height="420">
  <img src="docs/images/protect-live.png" alt="The camera's live view in UniFi Protect" height="420">
</p>

The camera provides:

| What | Where |
|---|---|
| Status page with live view | `http://<camera>/` |
| RTSP stream (H.264 over RTP, TCP or UDP) | `rtsp://<camera>:554/h264/1` |
| MJPEG stream (slow, for a browser) | `http://<camera>/stream` |
| Snapshot | `http://<camera>/snapshot.jpg` |
| Log of recent events (ONVIF and RTSP requests, encoder stats, errors) | `http://<camera>/log` |
| ONVIF device service | `http://<camera>/onvif/device_service` |
| ONVIF discovery | UDP multicast 239.255.255.250:3702 |
| Updates over Wi-Fi | ArduinoOTA on port 3232 |
| Read or write a sensor register, or set the sensor clock | `http://<camera>/reg?r=0x111[&v=0x01]`, `http://<camera>/reg?xclk=10` |

`<camera>` is its IP address or `esp32cam-xxxx.local`, where `xxxx` is the end of its MAC address.
Everything asks for the username and password set in `secrets.h`.

## Limits

- **Picture:** 640x480 at up to 30 fps. The sensor delivers 30 fps at its 24 MHz clock (`CAM_XCLK_HZ`). In a dark room the sensor's noise makes its JPEGs about twice as big and puts noise in more blocks, and the rate drops to about 22–26 fps. The OV2640 is weak in low light and has no night vision.
- **No motion events or audio.** Protect gets the video stream only.
- **Clients:** three RTSP clients and two browser streams at a time. All RTSP viewers get the same frames, so the slowest one sets the pace for everyone; a viewer that falls 1.5 s behind skips ahead to the next keyframe.
- **Snapshots** are the sensor's own 640x480 JPEGs.

## How the video works

The ESP32 has no video encoder. The sensor sends JPEG, and the firmware turns it into H.264 on both cores at once:

- Core 1 decodes each JPEG (`jpegdec.cpp`) 16 rows at a time. It keeps each 8x8 block as its JPEG coefficients, or as pixels where those take less room, in two strips in the ESP32's otherwise unused instruction RAM. Alongside, it computes the 2x2 means of the luma, which is all change detection needs.
- Core 0 encodes each strip as soon as it's ready (`h264.cpp`), and makes the pixels of only the blocks it codes.
- Keyframes, the most work, are split: core 0 does the intra prediction and luma, and a third task on core 1 (`h264-kf`) does the chroma and writes the bits.
- The decoder also converts the JPEG's full 0–255 range to the 16–235 video range H.264 players expect, by scaling its dequantization tables, so it costs nothing. The stream says so (BT.601, video range).

A quality governor spends spare processor time on picture quality. Every 2 seconds, if the frame rate is below `H264_MIN_FPS` + 1 (24 fps) because a core is busy, it steps back the setting that costs that core time: the change threshold (from 4 up to 6) for the encoder, or the sensor's JPEG quality (from 10 up to 12) for the decoder. Above 26.5 fps it steps forward again. Each change is logged:

```
camera: change threshold 4, sensor JPEG quality 10 (at 27.8 fps: decode 20 ms, encode 13 ms per frame)
```

`h264.cpp` is a small H.264 Baseline encoder written for a camera that doesn't move:

- Each 16x16 block is compared with what the viewer already shows. Blocks that changed by no more than the change threshold are sent as "skip", which costs a few bits, so a still scene uses almost no bandwidth.
- Changed blocks are predicted from the previous frame or from their neighbours, whichever is closer, and the difference is compressed with the standard H.264 transform and CAVLC coding.
- A full keyframe goes out every 2 seconds and whenever a viewer joins. Blocks within half the change threshold of what the last keyframe showed reuse its bits, so a still, well-lit scene's keyframes take little work; the rest are coded afresh, which also brings slowly drifting areas (daylight changing) up to date.
- Rate control adjusts the quantizer (QP 22–42) to stay under 1000 kbit/s per viewer.

There is no motion search and no deblocking filter: the ESP32 doesn't have the processor time for them. Moving areas can look blocky.

Every 10 seconds the log shows lines like:

```
camera: 28.0 fps from the sensor (waited 0 ms per frame), 11 KB per JPEG, decode 20 ms (max 166), 28.0 fps encoded
h264: 28.0 fps, 29 kbit/s, QP 22, 1% of blocks coded, encode 20 ms (max 194), wait 0 ms, keyframe 7 KB (0% reused)
```

The RTSP sessions pause sending while the ESP32's internal RAM is below 16 KB, so a slow viewer can't starve Wi-Fi of memory.

`tools/h264test/run.sh` builds the encoder on a computer, decodes its output with ffmpeg, and checks that the decoded pictures match the encoder's own copy bit for bit. It needs `ffmpeg`. With no arguments it uses synthetic frames. To use real ones, give it a QP and snapshots from `http://<camera>/snapshot.jpg`:

```
tools/h264test/run.sh 24 frame1.jpg frame2.jpg
```

`tools/jpegtest/run.sh` does the same for the JPEG decoder: it decodes test pictures and compares them with ffmpeg's decoder. It makes its own pictures (the 4:2:2 ones, laid out as the camera does, need `cjpeg` from libjpeg), or takes 640x480 JPEGs you give it.

## What you need

- An AI-Thinker ESP32-CAM (OV2640 camera, with PSRAM) with an ESP32 of chip revision 3 (ESP32-D0WDQ6-V3, as on the boards this was built with). The camera logs a warning at startup on an older chip; see `build_opt.h` under [Flashing](#flashing).
- A USB-serial adapter for the first flash, and a 5V supply.
- macOS (tested) or Linux (the scripts support it, untested) with:
  - [arduino-cli](https://arduino.github.io/arduino-cli/) and the ESP32 core, version 3.3.12 (the version this firmware is built and measured with):

    ```
    arduino-cli core update-index
    arduino-cli core install esp32:esp32@3.3.12
    ```
  - Python 3, for flashing over Wi-Fi and the tools in `tools/`.
  - `ffmpeg`, only for the tests.

## Setup

1. Copy `firmware/esp32cam_onvif/secrets.example.h` to `secrets.h` in the same folder and fill in:
   - your Wi-Fi name and password
   - `ONVIF_USER` and `ONVIF_PASSWORD`, the login you'll give UniFi Protect
   - `OTA_PASSWORD`
   - optionally `CAM_HOSTNAME`

   `secrets.h` is ignored by git.
2. Other settings are in `config.h`: video codec (`VIDEO_H264`, or MJPEG), H.264 picture size, keyframe interval, bitrate, quality range, change threshold range, minimum frame rate, sensor clock, flip/mirror, and auth on/off. You can override any of them per camera in `secrets.h`.

## Flashing

### First time, over the USB-serial cable

| USB-TTL adapter | ESP32-CAM |
|---|---|
| GND | GND |
| 5V | 5V |
| TX | U0R |
| RX | U0T |
| — | IO0 bridged to the GND next to it (only while flashing) |

1. Bridge IO0 to GND, then press RST. The chip only checks IO0 at the moment it starts.
2. Run `tools/flash-serial.sh`.
3. Remove the bridge and press RST.

To watch the serial log at 115200 baud:

```
arduino-cli monitor -p /dev/cu.usbserial-XXXX -c baudrate=115200
```

### Later, over Wi-Fi (about 30 seconds)

```
tools/flash-ota.sh esp32cam-xxxx.local
```

### Later, over the cable (about 2 minutes, no Wi-Fi needed)

```
tools/flash-cable.sh
```

The cable must still be connected, but you don't need the IO0 bridge or RST.

The firmware also answers these commands on the serial port:

```
python3 tools/serial_ota.py /dev/cu.usbserial-XXXX cmd STATUS
python3 tools/serial_ota.py /dev/cu.usbserial-XXXX cmd LOG
python3 tools/serial_ota.py /dev/cu.usbserial-XXXX cmd SCAN
python3 tools/serial_ota.py /dev/cu.usbserial-XXXX cmd REBOOT
```

`SCAN` lists the 2.4 GHz networks the camera can see.

`tools/build.sh` only compiles. `build_opt.h` turns off the compiler's workaround for the original ESP32's PSRAM cache bug, which chip revision 3 (ESP32-D0WDQ6-V3, as on these boards) doesn't have; the workaround makes every PSRAM access slower. Boards with an older chip need it back.

## Second Wi-Fi network

If `firmware/esp32cam_onvif/secrets2.h` exists, the build also uses its `WIFI_SSID` and `WIFI_PASSWORD`, and ignores everything else in that file.

The camera scans at startup and tries whichever configured network is visible. It switches between networks every 25 seconds until one connects.

## Checking ONVIF without an NVR

```
python3 tools/onvif_check.py <camera-ip> <user> <password>
python3 tools/onvif_check.py --discover
```

The first command runs discovery and the device and media requests an NVR makes. `--discover` lists every ONVIF device on the network.

## Adopting in UniFi Protect

1. In Protect, go to **Settings → System** and turn on **Discover Third-Party Cameras**. This needs Protect 5.0.33 or newer.
2. The camera should appear under **UniFi Devices**. Click **Adopt** and enter `ONVIF_USER` and `ONVIF_PASSWORD`.
3. If it doesn't appear or adoption fails, open `http://<camera>/log`. It lists every ONVIF and RTSP request Protect made, plus any it refused or doesn't support.

![The camera in UniFi Protect's device list, next to the console](docs/images/protect-list.png)

Protect only accepts H.264 cameras. With `VIDEO_H264 0` the ONVIF profile says JPEG, and Protect refuses to adopt the camera with "Invalid credentials" even when the password is right. Once adopted, Protect keeps two RTSP streams open to the camera.

## Security

Keep the camera on your own network, and don't forward its ports to the internet. It speaks plain HTTP and RTSP, without TLS. The web pages accept HTTP Basic logins, whose password anyone on the network path can read, and `/reg` can change the sensor's settings. The serial port accepts firmware updates without a password, from anyone with the cable plugged in.

## Board notes

- **Power:** feed 5V, not 3.3V. Weak USB ports and hubs cause restart loops.
- **LEDs:** the red LED on the back blinks while the camera looks for Wi-Fi and goes off once connected. The white flash LED stays off.

## Licence

MIT, see [LICENSE](LICENSE).
