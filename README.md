# 📷 Snapshot Cam v2.0
> A minimal, self-contained wildlife / trail / timelapse camera built on the **AI-Thinker ESP32-CAM**. Press a button, take a photo, browse and edit it from your phone — no cloud, no app, no internet required.

---

## ✨ Features

| Feature | Details |
|---|---|
| **Physical Shutter** | GPIO 13 button — short press captures instantly |
| **Remote Shutter** | "Capture" button in the browser web UI |
| **Quality Control** | Set JPEG quality (1–63) and frame size from browser Settings panel, saved to EEPROM |
| **Gallery Lightbox** | Thumbnail grid → full-screen viewer with ← / → navigation and swipe support |
| **Photo Editor** | Brightness, contrast, saturation, vignette, and 5 filter presets (Retro, B&W, Warm, Cool, Faded) |
| **Deep Sleep** | Sleeps between captures for ultra-low power draw |
| **AP Mode** | Built-in WiFi access point — no router needed |
| **SD Card Storage** | Photos saved as sequential JPEGs on a MicroSD card |

---

## 🔧 Hardware

| Component | Value |
|---|---|
| Board | AI-Thinker ESP32-CAM |
| Button | GPIO 13 → GND (internal pull-up, no resistor needed) |
| Status LED | GPIO 33 — built-in red LED (active LOW) |
| Flash LED | GPIO 4 — built-in white flash (active HIGH) |
| Storage | MicroSD card (FAT32 formatted) |

---

## 🛠️ Arduino IDE Settings

```
Board            : AI Thinker ESP32-CAM
Partition Scheme : Huge APP (3MB No OTA / 1MB SPIFFS)
Upload Speed     : 115200
PSRAM            : Enabled
```

> ⚠️ **PSRAM must be enabled.** Without it, the maximum frame size is capped at SVGA (800×600).

---

## 🚀 Getting Started

1. **Flash the firmware** using the settings above.
2. **Insert a FAT32-formatted MicroSD card**.
3. **Power on** the ESP32-CAM — it will flash the red LED twice and enter deep sleep.
4. **Short press** the GPIO 13 button to wake and capture a photo.
5. **Long press** (5–10 s) to enter AP mode — the red LED flashes 5 times.
6. **Connect** your phone/PC to WiFi: `Snapshot-Cam` / password: `snapshot123`
7. **Open browser** → `http://192.168.4.1`

---

## 🕹️ Button Behaviour

| Press Duration | Action |
|---|---|
| `< 5 s` (short) | Capture photo, return to deep sleep |
| `5 – 10 s` (long) | Flash LED ×5 → Enter AP mode |
| Long press **in AP mode** | Exit AP mode, return to deep sleep |
| `> 10 s` | Ignored |

---

## 🌐 Web UI Routes

| Route | Description |
|---|---|
| `/` | Home — shows last photo + Capture button |
| `/gallery` | Thumbnail grid of all photos |
| `/viewer?f=<name>` | Full-screen lightbox viewer |
| `/photo?f=<name>` | Photo editor |
| `/photo?f=<name>&raw=1` | Serve raw JPEG |
| `/shutter` | Trigger remote capture (GET) |
| `/settings` | Read / write quality & frame-size |
| `/delete?f=<name>` | Delete photo from SD card |

---

## ⚙️ Settings (Quality & Frame Size)

Settings are adjusted from the **Settings panel** in the web UI and saved to EEPROM so they survive reboots and deep sleep.

| Setting | Range | Default | Notes |
|---|---|---|---|
| JPEG Quality | 1 – 63 | **10** | **Lower = better quality, larger file.** 10 is excellent. |
| Frame Size | 96×96 → 1600×1200 | **UXGA (1600×1200)** | Requires PSRAM for sizes above SVGA |

### 🏆 Best Quality Settings
For the sharpest, largest, most vibrant images:
- **JPEG Quality: 4–6** (lower number = higher quality, less compression)
- **Frame Size: UXGA — 1600×1200** (maximum, requires PSRAM enabled)

---

## 📁 EEPROM Layout

| Byte(s) | Content |
|---|---|
| 0 – 3 | Photo count (`uint32_t`) |
| 4 | JPEG quality (`uint8_t`, 1–63) |
| 5 | Frame size (`uint8_t`, `framesize_t` enum) |

---

## 📂 File Structure on SD Card

```
/photos/
  image1.jpg
  image2.jpg
  image3.jpg
  ...
```

---

## 📦 Dependencies

All libraries are bundled with the **ESP32 Arduino Core**:
- `esp_camera.h`
- `FS.h` / `SD_MMC.h`
- `EEPROM.h`
- `WiFi.h` / `WebServer.h`

Install the ESP32 board package via Arduino IDE → Board Manager → search `esp32` by Espressif.

---

## 📜 License

MIT — free to use, modify, and distribute.
