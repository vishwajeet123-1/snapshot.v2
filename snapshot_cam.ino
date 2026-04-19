/*
 * ============================================================
 *  SNAPSHOT CAM — ESP32-CAM AI-Thinker Firmware  v2.0
 * ============================================================
 *
 *  NEW IN v2.0:
 *    ① Quality Control  — set JPEG quality (1-63) and frame
 *      size from the browser Settings panel. Saved to EEPROM.
 *    ② Remote Shutter   — "Capture" button in the web UI
 *      triggers a photo exactly like the physical button.
 *    ③ Gallery Lightbox — clicking a thumbnail opens a
 *      full-screen viewer with ← / → navigation, swipe
 *      support, and an "Edit" button that drops into the
 *      existing editor. "Back" returns to the viewer.
 *
 *  BUTTON LOGIC (unchanged):
 *    Short press  (<5 s)  → capture photo, sleep again
 *    Long press   (5–10s) → flash LED 5x, enter AP mode
 *    Long press in AP     → exit AP, return to sleep
 *
 *  HARDWARE:
 *    Board   : AI-Thinker ESP32-CAM
 *    Button  : GPIO 13 → GND  (no resistor needed)
 *    LED     : GPIO 33 built-in red LED  (active LOW)
 *              GPIO 4  built-in white flash LED (active HIGH)
 *
 *  WEB EDITOR (AP mode only):
 *    Connect to WiFi "Snapshot-Cam" / "snapshot123"
 *    Open http://192.168.4.1
 *
 *  ARDUINO IDE SETTINGS:
 *    Board            : AI Thinker ESP32-CAM
 *    Partition Scheme : Huge APP (3MB No OTA / 1MB SPIFFS)
 *    Upload Speed     : 115200
 *    PSRAM            : Enabled
 * ============================================================
 */

#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "driver/rtc_io.h"
#include "FS.h"
#include "SD_MMC.h"
#include "EEPROM.h"
#include <WiFi.h>
#include <WebServer.h>

// ─── Camera Pin Definitions (AI-Thinker) ─────────────────────
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ─── Hardware Pins ────────────────────────────────────────────
#define BUTTON_PIN        GPIO_NUM_13
#define LED_PIN           33    // small red LED,    active LOW
#define FLASH_LED_PIN      4    // white flash LED,  active HIGH
#define LED_ON            LOW
#define LED_OFF           HIGH

// ─── AP Credentials ──────────────────────────────────────────
const char* AP_SSID     = "Snapshot-Cam";
const char* AP_PASSWORD = "snapshot123";

// ─── Timing ──────────────────────────────────────────────────
#define HOLD_MIN_MS       5000
#define HOLD_MAX_MS      10000
#define MODE_FLASH_COUNT     5
#define MODE_FLASH_ON      150
#define MODE_FLASH_OFF     150
#define CAPTURE_FLASH_MS   120
#define AP_BLINK_MS        400

// ─── EEPROM layout ───────────────────────────────────────────
//  Bytes 0-3 : photo count  (uint32_t)
//  Byte  4   : jpeg quality (uint8_t, 1-63)
//  Byte  5   : frame size   (uint8_t, framesize_t enum)
#define EEPROM_SIZE          6
#define ADDR_PHOTO_COUNT     0
#define ADDR_JPEG_QUALITY    4
#define ADDR_FRAME_SIZE      5

// ─── RTC Memory — survives deep sleep ────────────────────────
RTC_DATA_ATTR int rtcMode      = 0;   // 0=CAPTURE 1=AP
RTC_DATA_ATTR int rtcBootCount = 0;

// ─── Globals ─────────────────────────────────────────────────
WebServer    server(80);
unsigned int pictureCount  = 0;
uint8_t      jpegQuality   = 10;    // default: good quality (lower = better)
uint8_t      frameSize     = (uint8_t)FRAMESIZE_UXGA; // default: 1600x1200
bool         sdReady       = false;
bool         camReady      = false;

// ─── Forward Declarations ────────────────────────────────────
void          configESPCamera();
void          initMicroSDCard();
void          takeAndSavePhoto();
void          enterAPMode();
void          flashLED(int n, int on = MODE_FLASH_ON, int off = MODE_FLASH_OFF);
void          solidLED(bool on);
unsigned long measureButtonHold();
void          handleRoot();
void          handleGallery();
void          handleViewer();
void          handlePhoto();
void          handleDelete();
void          handleShutter();
void          handleSettings();
void          handleNotFound();
String        buildGalleryPage();
String        buildViewerPage(String fn);
String        buildEditorPage(String fn);
void          serveJpeg(String path);
String        getFrameSizeName(uint8_t fs);

// =====================================================================
//  SETUP
// =====================================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  rtcBootCount++;
  Serial.printf("\n=== SNAPSHOT CAM v2 | Boot #%d | Mode: %s ===\n",
    rtcBootCount, rtcMode == 1 ? "AP" : "CAPTURE");

  pinMode(LED_PIN,       OUTPUT);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(LED_PIN,       LED_OFF);
  digitalWrite(FLASH_LED_PIN, LOW);

  // Load settings from EEPROM
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(ADDR_PHOTO_COUNT, pictureCount);
  if (pictureCount == 0xFFFF || pictureCount == 0xFFFFFFFF) pictureCount = 0;

  jpegQuality = EEPROM.read(ADDR_JPEG_QUALITY);
  if (jpegQuality == 0xFF || jpegQuality == 0 || jpegQuality > 63) jpegQuality = 10;

  frameSize = EEPROM.read(ADDR_FRAME_SIZE);
  if (frameSize == 0xFF || frameSize > (uint8_t)FRAMESIZE_QSXGA) {
    frameSize = (uint8_t)(psramFound() ? FRAMESIZE_UXGA : FRAMESIZE_SVGA);
  }

  Serial.printf("Photos: %u | Quality: %u | Size: %s\n",
    pictureCount, jpegQuality, getFrameSizeName(frameSize).c_str());

  // ── CAPTURE MODE ─────────────────────────────────────────
  if (rtcMode == 0) {
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

    if (cause == ESP_SLEEP_WAKEUP_EXT0) {
      Serial.println("Woken by GPIO 13 button press");
      solidLED(true);
      unsigned long held = measureButtonHold();
      Serial.printf("Held: %lu ms\n", held);

      if (held >= HOLD_MIN_MS && held <= HOLD_MAX_MS) {
        Serial.println("Long press -> AP mode");
        solidLED(false);
        delay(80);
        flashLED(MODE_FLASH_COUNT);
        rtcMode = 1;
        enterAPMode();

      } else if (held < HOLD_MIN_MS) {
        Serial.println("Short press -> capturing");
        configESPCamera();
        initMicroSDCard();

        if (camReady && sdReady) {
          takeAndSavePhoto();
          flashLED(1, CAPTURE_FLASH_MS, CAPTURE_FLASH_MS);
        } else {
          for (int i = 0; i < 3; i++) { flashLED(3, 60, 60); delay(250); }
        }
      } else {
        Serial.println("Hold >10s, ignored");
      }

    } else {
      Serial.println("Fresh boot — ready, sleeping now");
      flashLED(2, 80, 80);
    }

    solidLED(false);
    Serial.println("Deep sleep. Press GPIO13 button to wake.");
    delay(300);
    esp_sleep_enable_ext0_wakeup(BUTTON_PIN, 0);
    esp_deep_sleep_start();
  }

  // ── AP MODE ──────────────────────────────────────────────
  if (rtcMode == 1) {
    Serial.println("Resuming AP mode...");
    flashLED(MODE_FLASH_COUNT);
    enterAPMode();
  }
}

void loop() { /* never reached */ }

// =====================================================================
//  MEASURE BUTTON HOLD
// =====================================================================
unsigned long measureButtonHold() {
  unsigned long t = millis();
  while (digitalRead(BUTTON_PIN) == LOW) {
    if (millis() - t > 12000) break;
    delay(10);
  }
  return millis() - t;
}

// =====================================================================
//  LED HELPERS
// =====================================================================
void solidLED(bool on) { digitalWrite(LED_PIN, on ? LED_ON : LED_OFF); }

void flashLED(int n, int on, int off) {
  for (int i = 0; i < n; i++) {
    digitalWrite(LED_PIN, LED_ON);  delay(on);
    digitalWrite(LED_PIN, LED_OFF); delay(off);
  }
}

// =====================================================================
//  FRAME SIZE NAME
// =====================================================================
String getFrameSizeName(uint8_t fs) {
  switch ((framesize_t)fs) {
    case FRAMESIZE_96X96:   return "96x96";
    case FRAMESIZE_QQVGA:   return "160x120";
    case FRAMESIZE_QCIF:    return "176x144";
    case FRAMESIZE_HQVGA:   return "240x176";
    case FRAMESIZE_240X240: return "240x240";
    case FRAMESIZE_QVGA:    return "320x240";
    case FRAMESIZE_CIF:     return "400x296";
    case FRAMESIZE_HVGA:    return "480x320";
    case FRAMESIZE_VGA:     return "640x480";
    case FRAMESIZE_SVGA:    return "800x600";
    case FRAMESIZE_XGA:     return "1024x768";
    case FRAMESIZE_HD:      return "1280x720";
    case FRAMESIZE_SXGA:    return "1280x1024";
    case FRAMESIZE_UXGA:    return "1600x1200";
    default:                return "Unknown";
  }
}

// =====================================================================
//  CAMERA CONFIG
// =====================================================================
void configESPCamera() {
  camera_config_t config;
  config.ledc_channel  = LEDC_CHANNEL_0;
  config.ledc_timer    = LEDC_TIMER_0;
  config.pin_d0        = Y2_GPIO_NUM;
  config.pin_d1        = Y3_GPIO_NUM;
  config.pin_d2        = Y4_GPIO_NUM;
  config.pin_d3        = Y5_GPIO_NUM;
  config.pin_d4        = Y6_GPIO_NUM;
  config.pin_d5        = Y7_GPIO_NUM;
  config.pin_d6        = Y8_GPIO_NUM;
  config.pin_d7        = Y9_GPIO_NUM;
  config.pin_xclk      = XCLK_GPIO_NUM;
  config.pin_pclk      = PCLK_GPIO_NUM;
  config.pin_vsync     = VSYNC_GPIO_NUM;
  config.pin_href      = HREF_GPIO_NUM;
  config.pin_sscb_sda  = SIOD_GPIO_NUM;
  config.pin_sscb_scl  = SIOC_GPIO_NUM;
  config.pin_pwdn      = PWDN_GPIO_NUM;
  config.pin_reset     = RESET_GPIO_NUM;
  config.xclk_freq_hz  = 20000000;
  config.pixel_format  = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size   = (framesize_t)frameSize;
    config.jpeg_quality = jpegQuality;
    config.fb_count     = 2;
  } else {
    // Without PSRAM, cap at SVGA
    framesize_t safe = ((framesize_t)frameSize > FRAMESIZE_SVGA) ? FRAMESIZE_SVGA : (framesize_t)frameSize;
    config.frame_size   = safe;
    config.jpeg_quality = jpegQuality;
    config.fb_count     = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED: 0x%x\n", err);
    camReady = false;
    return;
  }

  sensor_t* s = esp_camera_sensor_get();
  s->set_brightness(s,    0);
  s->set_contrast(s,      0);
  s->set_saturation(s,    0);
  s->set_special_effect(s,0);
  s->set_whitebal(s,      1);
  s->set_awb_gain(s,      1);
  s->set_wb_mode(s,       0);
  s->set_exposure_ctrl(s, 1);
  s->set_aec2(s,          0);
  s->set_ae_level(s,      0);
  s->set_aec_value(s,   300);
  s->set_gain_ctrl(s,     1);
  s->set_agc_gain(s,      0);
  s->set_gainceiling(s,  (gainceiling_t)0);
  s->set_bpc(s,           0);
  s->set_wpc(s,           1);
  s->set_raw_gma(s,       1);
  s->set_lenc(s,          1);
  s->set_hmirror(s,       0);
  s->set_vflip(s,         0);
  s->set_dcw(s,           1);
  s->set_colorbar(s,      0);

  camReady = true;
  Serial.println("Camera OK");
}

// =====================================================================
//  SD CARD INIT
// =====================================================================
void initMicroSDCard() {
  Serial.println("Mounting MicroSD...");
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("MicroSD Mount FAILED");
    sdReady = false;
    return;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    Serial.println("No SD card detected");
    sdReady = false;
    return;
  }
  if (!SD_MMC.exists("/photos")) SD_MMC.mkdir("/photos");
  sdReady = true;
  Serial.println("MicroSD OK");
}

// =====================================================================
//  TAKE & SAVE PHOTO
// =====================================================================
void takeAndSavePhoto() {
  digitalWrite(FLASH_LED_PIN, HIGH);
  delay(50);

  camera_fb_t* fb = esp_camera_fb_get();
  digitalWrite(FLASH_LED_PIN, LOW);

  if (!fb) {
    Serial.println("Capture FAILED");
    camReady = false;
    return;
  }

  pictureCount++;
  String path = "/photos/image" + String(pictureCount) + ".jpg";

  fs::FS &fs = SD_MMC;
  File file  = fs.open(path.c_str(), FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
  } else {
    file.write(fb->buf, fb->len);
    Serial.printf("Saved: %s (%u bytes)\n", path.c_str(), fb->len);
  }
  file.close();
  esp_camera_fb_return(fb);

  EEPROM.put(ADDR_PHOTO_COUNT, pictureCount);
  EEPROM.commit();
}

// =====================================================================
//  ENTER AP MODE
// =====================================================================
void enterAPMode() {
  Serial.println(">>> Entering AP Mode");
  initMicroSDCard();
  configESPCamera();   // init camera for remote shutter

  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.printf("SSID: %s  IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  server.on("/",         handleRoot);
  server.on("/gallery",  handleGallery);
  server.on("/viewer",   handleViewer);
  server.on("/photo",    handlePhoto);
  server.on("/delete",   handleDelete);
  server.on("/shutter",  handleShutter);
  server.on("/settings", handleSettings);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("Server at http://192.168.4.1");

  pinMode(BUTTON_PIN, INPUT);

  unsigned long lastBlink = millis();
  bool          blinkOn   = true;
  solidLED(true);

  while (true) {
    server.handleClient();

    if (millis() - lastBlink >= AP_BLINK_MS) {
      lastBlink = millis();
      blinkOn   = !blinkOn;
      solidLED(blinkOn);
    }

    if (digitalRead(BUTTON_PIN) == LOW) {
      delay(30);
      if (digitalRead(BUTTON_PIN) == LOW) {
        unsigned long held = measureButtonHold();
        if (held >= HOLD_MIN_MS && held <= HOLD_MAX_MS) {
          Serial.println("Long press -> exiting AP mode");
          solidLED(false);
          delay(80);
          flashLED(MODE_FLASH_COUNT);

          server.stop();
          WiFi.softAPdisconnect(true);
          delay(300);

          rtcMode = 0;
          solidLED(false);
          Serial.println("Going to deep sleep (capture mode)...");
          delay(300);
          esp_sleep_enable_ext0_wakeup(BUTTON_PIN, 0);
          esp_deep_sleep_start();
        }
      }
    }
  }
}

// =====================================================================
//  WEB: ROOT → redirect to gallery
// =====================================================================
void handleRoot() {
  server.sendHeader("Location", "/gallery", true);
  server.send(302, "text/plain", "");
}

// =====================================================================
//  WEB: GALLERY (thumbnail grid)
// =====================================================================
void handleGallery() { server.send(200, "text/html", buildGalleryPage()); }

String buildGalleryPage() {
  // Collect file list
  String fileJson = "[";
  int    cnt      = 0;
  File   dir      = SD_MMC.open("/photos");
  if (dir) {
    File f = dir.openNextFile();
    while (f) {
      String name = String(f.name());
      if (name.endsWith(".jpg") || name.endsWith(".JPG")) {
        int slash    = name.lastIndexOf('/');
        String fname = (slash >= 0) ? name.substring(slash + 1) : name;
        if (cnt > 0) fileJson += ",";
        fileJson += "{\"n\":\"" + fname + "\",\"s\":" + String(f.size()/1024) + "}";
        cnt++;
      }
      f = dir.openNextFile();
    }
    dir.close();
  }
  fileJson += "]";

  String pg;
  pg.reserve(8000);
  pg = F("<!DOCTYPE html><html lang='en'><head>"
    "<meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Snapshot</title>"
    "<link href='https://fonts.googleapis.com/css2?family=Press+Start+2P&family=Share+Tech+Mono&display=swap' rel='stylesheet'>"
    "<style>"
    "*{box-sizing:border-box;margin:0;padding:0}"
    ":root{--td:#085048;--tl:#1da896;--o:#e8610a;--c:#f5f0e8;--d:#0d1a18}"
    "body{background:var(--d);color:var(--c);font-family:'Share Tech Mono',monospace}"
    "nav{background:var(--td);border-bottom:3px solid var(--tl);height:52px;"
        "display:flex;align-items:center;justify-content:space-between;padding:0 1.2rem;"
        "position:sticky;top:0;z-index:9}"
    ".logo{font-family:'Press Start 2P',monospace;font-size:11px;letter-spacing:2px}"
    ".nact{display:flex;gap:8px;align-items:center}"
    ".badge{background:var(--o);padding:4px 9px;font-family:'Press Start 2P',monospace;font-size:7px}"
    ".nb{background:transparent;border:2px solid var(--tl);color:var(--tl);"
        "padding:5px 10px;font-family:'Press Start 2P',monospace;font-size:7px;cursor:pointer}"
    ".nb:hover{background:var(--td)}"
    ".nb.sh{background:var(--o);border-color:var(--o);color:#fff}"
    ".nb.sh:hover{opacity:.85}"
    ".in{padding:1.4rem;max-width:960px;margin:0 auto}"
    ".hd{display:flex;align-items:center;justify-content:space-between;"
        "margin-bottom:1rem;flex-wrap:wrap;gap:6px}"
    ".hd h1{font-family:'Press Start 2P',monospace;font-size:10px;color:var(--tl);letter-spacing:2px}"
    ".hd span{font-size:11px;color:#8ab8b4}"
    ".gr{display:grid;grid-template-columns:repeat(auto-fill,minmax(145px,1fr));gap:10px}"
    ".th{background:#0a1f1c;border:2px solid var(--td);padding:0;"
        "cursor:pointer;transition:.15s;overflow:hidden;aspect-ratio:4/3;"
        "display:flex;align-items:center;justify-content:center;position:relative}"
    ".th:hover{border-color:var(--o);transform:translateY(-3px)}"
    ".th img{width:100%;height:100%;object-fit:cover;display:block}"
    ".th .ov{position:absolute;bottom:0;left:0;right:0;background:rgba(0,0,0,.55);"
        "padding:4px 6px;display:flex;justify-content:space-between;font-size:9px;"
        "color:var(--c);opacity:0;transition:.15s}"
    ".th:hover .ov{opacity:1}"
    ".th .ic{font-size:28px}"
    ".em{text-align:center;padding:4rem 1rem;font-size:12px;color:#8ab8b4;"
        "line-height:2;border:2px dashed var(--td)}"
    /* Settings modal */
    ".modal{display:none;position:fixed;inset:0;background:rgba(0,0,0,.7);z-index:50;"
        "align-items:center;justify-content:center}"
    ".modal.open{display:flex}"
    ".mbox{background:#0d1f1c;border:3px solid var(--tl);padding:1.5rem;width:320px;max-width:92vw}"
    ".mt{font-family:'Press Start 2P',monospace;font-size:9px;color:var(--o);margin-bottom:1rem}"
    ".mrow{display:flex;flex-direction:column;gap:4px;margin-bottom:1rem}"
    ".mlb{font-size:11px;color:#8ab8b4;display:flex;justify-content:space-between}"
    "select,input[type=range]{width:100%;background:var(--td);color:var(--c);"
        "border:2px solid var(--tl);padding:5px;font-family:'Share Tech Mono',monospace;font-size:11px}"
    ".mbt{display:flex;gap:8px;margin-top:.5rem}"
    ".mb{flex:1;padding:8px;font-family:'Press Start 2P',monospace;font-size:7px;cursor:pointer;"
        "border:2px solid var(--tl);background:transparent;color:var(--tl)}"
    ".mb:hover{background:var(--td)}"
    ".mb.sv{background:var(--o);border-color:var(--o);color:#fff}"
    ".mb.sv:hover{opacity:.85}"
    /* shutter toast */
    ".toast{position:fixed;bottom:1.5rem;left:50%;transform:translateX(-50%);"
        "background:var(--o);color:#fff;font-family:'Press Start 2P',monospace;font-size:9px;"
        "padding:10px 20px;opacity:0;transition:opacity .3s;pointer-events:none;z-index:99}"
    ".toast.show{opacity:1}"
    "</style></head><body>"
    "<nav>"
    "<span class='logo'>SNAPSHOT</span>"
    "<div class='nact'>"
    "<button class='nb sh' onclick='shutter()'>📷 CAPTURE</button>"
    "<button class='nb' onclick='openSettings()'>⚙ SETTINGS</button>"
    "<span class='badge'>AP MODE</span>"
    "</div></nav>"
    "<div class='in'>"
    "<div class='hd'><h1>// GALLERY</h1><span id='cnt'></span></div>"
    "<div class='gr' id='gr'></div>"
    "</div>"
    "<div class='toast' id='toast'></div>"
    /* Settings Modal */
    "<div class='modal' id='smod'>"
    "<div class='mbox'>"
    "<div class='mt'>// CAMERA SETTINGS</div>"
    "<div class='mrow'>"
    "<div class='mlb'><span>JPEG Quality</span><span id='qlb'></span></div>"
    "<input type='range' id='ql' min='1' max='63' value='10' "
        "oninput=\"document.getElementById('qlb').textContent=this.value+' ('+qLabel(this.value)+')'\">"
    "<div style='display:flex;justify-content:space-between;font-size:9px;color:#8ab8b4;margin-top:2px'>"
    "<span>Best</span><span>Good</span><span>Fast</span></div>"
    "</div>"
    "<div class='mrow'>"
    "<div class='mlb'><span>Frame Size</span><span></span></div>"
    "<select id='fs'>"
    "<option value='5'>320x240  (QVGA)</option>"
    "<option value='8'>640x480  (VGA)</option>"
    "<option value='9'>800x600  (SVGA)</option>"
    "<option value='10'>1024x768 (XGA)</option>"
    "<option value='12'>1280x1024 (SXGA)</option>"
    "<option value='13' selected>1600x1200 (UXGA) ★</option>"
    "</select>"
    "</div>"
    "<div class='mbt'>"
    "<button class='mb' onclick='closeSettings()'>CANCEL</button>"
    "<button class='mb sv' onclick='saveSettings()'>SAVE</button>"
    "</div>"
    "</div></div>"
    "<script>\n"
    "const FILES=");
  pg += fileJson;
  pg += F(";\n"
    "const gr=document.getElementById('gr');\n"
    "document.getElementById('cnt').textContent=FILES.length+' photo(s)';\n"
    "if(FILES.length===0){\n"
    "  gr.innerHTML=\"<div class='em'>No photos yet.<br>Press CAPTURE or the button!</div>\";\n"
    "}else{\n"
    "  FILES.forEach((f,i)=>{\n"
    "    const d=document.createElement('div');\n"
    "    d.className='th';\n"
    "    d.innerHTML=`<img src='/photo?f=${encodeURIComponent(f.n)}&raw=1&thumb=1' loading='lazy'>`\n"
    "      +`<div class='ov'><span>${f.n}</span><span>${f.s} KB</span></div>`;\n"
    "    d.onclick=()=>location.href='/viewer?f='+encodeURIComponent(f.n)+'&i='+i;\n"
    "    gr.appendChild(d);\n"
    "  });\n"
    "}\n"
    /* Settings helpers */
    "function qLabel(v){\n"
    "  v=+v;\n"
    "  if(v<=10)return'Best';\n"
    "  if(v<=20)return'High';\n"
    "  if(v<=35)return'Good';\n"
    "  if(v<=50)return'Fair';\n"
    "  return'Low';\n"
    "}\n"
    "let curQ=10,curF=13;\n"
    "function openSettings(){\n"
    "  fetch('/settings').then(r=>r.json()).then(d=>{\n"
    "    curQ=d.q;curF=d.f;\n"
    "    const ql=document.getElementById('ql');\n"
    "    ql.value=d.q;\n"
    "    document.getElementById('qlb').textContent=d.q+' ('+qLabel(d.q)+')';\n"
    "    document.getElementById('fs').value=d.f;\n"
    "    document.getElementById('smod').classList.add('open');\n"
    "  });\n"
    "}\n"
    "function closeSettings(){document.getElementById('smod').classList.remove('open');}\n"
    "function saveSettings(){\n"
    "  const q=document.getElementById('ql').value;\n"
    "  const f=document.getElementById('fs').value;\n"
    "  fetch('/settings?q='+q+'&f='+f).then(r=>r.text()).then(()=>{\n"
    "    closeSettings();\n"
    "    showToast('Settings saved!');\n"
    "  });\n"
    "}\n"
    /* Remote shutter */
    "function shutter(){\n"
    "  showToast('Capturing...');\n"
    "  fetch('/shutter').then(r=>r.text()).then(t=>{\n"
    "    showToast(t);\n"
    "    setTimeout(()=>location.reload(),1200);\n"
    "  }).catch(()=>showToast('Error!'));\n"
    "}\n"
    "function showToast(msg){\n"
    "  const t=document.getElementById('toast');\n"
    "  t.textContent=msg;t.classList.add('show');\n"
    "  setTimeout(()=>t.classList.remove('show'),2000);\n"
    "}\n"
    "</script></body></html>");
  return pg;
}

// =====================================================================
//  WEB: VIEWER (lightbox with prev/next + edit button)
// =====================================================================
void handleViewer() {
  if (!server.hasArg("f")) { server.send(400,"text/plain","Missing f"); return; }
  String fn = server.arg("f");
  server.send(200, "text/html", buildViewerPage(fn));
}

String buildViewerPage(String fn) {
  // Build file list JSON for navigation
  String fileJson = "[";
  int cnt = 0;
  File dir = SD_MMC.open("/photos");
  if (dir) {
    File f = dir.openNextFile();
    while (f) {
      String name = String(f.name());
      if (name.endsWith(".jpg") || name.endsWith(".JPG")) {
        int slash    = name.lastIndexOf('/');
        String fname = (slash >= 0) ? name.substring(slash + 1) : name;
        if (cnt > 0) fileJson += ",";
        fileJson += "\"" + fname + "\"";
        cnt++;
      }
      f = dir.openNextFile();
    }
    dir.close();
  }
  fileJson += "]";

  String h;
  h.reserve(5000);
  h = F("<!DOCTYPE html><html lang='en'><head>"
    "<meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Viewer</title>"
    "<link href='https://fonts.googleapis.com/css2?family=Press+Start+2P&family=Share+Tech+Mono&display=swap' rel='stylesheet'>"
    "<style>"
    "*{box-sizing:border-box;margin:0;padding:0}"
    ":root{--td:#085048;--tl:#1da896;--o:#e8610a;--c:#f5f0e8;--d:#0d1a18}"
    "body{background:#000;color:var(--c);font-family:'Share Tech Mono',monospace;"
        "height:100vh;display:flex;flex-direction:column;overflow:hidden}"
    "nav{background:rgba(8,80,72,.9);border-bottom:2px solid var(--tl);height:48px;"
        "display:flex;align-items:center;justify-content:space-between;padding:0 1rem;"
        "flex-shrink:0;backdrop-filter:blur(4px)}"
    ".logo{font-family:'Press Start 2P',monospace;font-size:9px;letter-spacing:1px}"
    ".nacts{display:flex;gap:6px}"
    ".nb{background:transparent;border:2px solid var(--tl);color:var(--tl);"
        "padding:5px 10px;font-family:'Press Start 2P',monospace;font-size:7px;cursor:pointer}"
    ".nb:hover{background:var(--td)}"
    ".nb.ed{background:var(--o);border-color:var(--o);color:#fff}"
    ".nb.ed:hover{opacity:.85}"
    ".vw{flex:1;display:flex;align-items:center;justify-content:center;position:relative;overflow:hidden}"
    ".vw img{max-width:100%;max-height:100%;object-fit:contain;user-select:none;display:block}"
    ".arr{position:absolute;top:50%;transform:translateY(-50%);"
        "background:rgba(8,80,72,.7);border:2px solid var(--tl);color:var(--tl);"
        "font-family:'Press Start 2P',monospace;font-size:14px;"
        "width:44px;height:60px;cursor:pointer;display:flex;align-items:center;"
        "justify-content:center;transition:.15s;z-index:5}"
    ".arr:hover{background:var(--td)}"
    ".arr.l{left:8px}"
    ".arr.r{right:8px}"
    ".arr:disabled{opacity:.25;cursor:default}"
    ".ft{background:rgba(8,80,72,.9);border-top:2px solid var(--tl);padding:8px 1rem;"
        "display:flex;align-items:center;justify-content:space-between;flex-shrink:0}"
    ".fi{font-size:10px;color:#8ab8b4}"
    ".fc{font-size:10px;color:var(--c)}"
    ".spin{position:absolute;font-size:24px;animation:sp 1s linear infinite}"
    "@keyframes sp{from{transform:rotate(0)}to{transform:rotate(360deg)}}"
    "</style></head><body>"
    "<nav>"
    "<span class='logo'>SNAPSHOT</span>"
    "<div class='nacts'>"
    "<button class='nb' onclick='goGallery()'>← GALLERY</button>"
    "<button class='nb ed' id='editbtn' onclick='goEdit()'>✏ EDIT</button>"
    "</div></nav>"
    "<div class='vw' id='vw'>"
    "<div class='spin' id='sp'>⟳</div>"
    "<img id='img' style='display:none' onload='loaded()' ondragstart='return false'>"
    "<button class='arr l' id='bl' onclick='nav(-1)'>◀</button>"
    "<button class='arr r' id='br' onclick='nav(1)'>▶</button>"
    "</div>"
    "<div class='ft'>"
    "<span class='fi' id='fname'></span>"
    "<span class='fc' id='fpos'></span>"
    "</div>"
    "<script>\n"
    "const FILES=");
  h += fileJson;
  h += F(";\n"
    "const INIT='");
  h += fn;
  h += F("';\n"
    "let idx=Math.max(0,FILES.indexOf(INIT));\n"
    "function show(){\n"
    "  const f=FILES[idx];\n"
    "  document.getElementById('sp').style.display='block';\n"
    "  const img=document.getElementById('img');\n"
    "  img.style.display='none';\n"
    "  img.src='/photo?f='+encodeURIComponent(f)+'&raw=1&t='+Date.now();\n"
    "  document.getElementById('fname').textContent=f;\n"
    "  document.getElementById('fpos').textContent=(idx+1)+' / '+FILES.length;\n"
    "  document.getElementById('bl').disabled=idx===0;\n"
    "  document.getElementById('br').disabled=idx===FILES.length-1;\n"
    "  history.replaceState(null,'','/viewer?f='+encodeURIComponent(f)+'&i='+idx);\n"
    "}\n"
    "function loaded(){\n"
    "  document.getElementById('sp').style.display='none';\n"
    "  document.getElementById('img').style.display='block';\n"
    "}\n"
    "function nav(d){\n"
    "  const n=idx+d;\n"
    "  if(n<0||n>=FILES.length)return;\n"
    "  idx=n;show();\n"
    "}\n"
    "function goEdit(){\n"
    "  location.href='/photo?f='+encodeURIComponent(FILES[idx]);\n"
    "}\n"
    "function goGallery(){location.href='/gallery';}\n"
    /* Keyboard navigation */
    "document.addEventListener('keydown',e=>{\n"
    "  if(e.key==='ArrowLeft')nav(-1);\n"
    "  else if(e.key==='ArrowRight')nav(1);\n"
    "  else if(e.key==='Escape')goGallery();\n"
    "});\n"
    /* Touch/swipe */
    "let tx=0;\n"
    "document.getElementById('vw').addEventListener('touchstart',e=>{\n"
    "  tx=e.changedTouches[0].clientX;\n"
    "},{passive:true});\n"
    "document.getElementById('vw').addEventListener('touchend',e=>{\n"
    "  const dx=e.changedTouches[0].clientX-tx;\n"
    "  if(Math.abs(dx)>50){nav(dx<0?1:-1);}\n"
    "},{passive:true});\n"
    "show();\n"
    "</script></body></html>");
  return h;
}

// =====================================================================
//  WEB: PHOTO (editor or raw JPEG)
// =====================================================================
void handlePhoto() {
  if (!server.hasArg("f")) { server.send(400,"text/plain","Missing f"); return; }
  String fn = server.arg("f");
  if (server.hasArg("raw")) { serveJpeg("/photos/" + fn); return; }
  server.send(200, "text/html", buildEditorPage(fn));
}

// =====================================================================
//  WEB: REMOTE SHUTTER  GET /shutter
// =====================================================================
void handleShutter() {
  if (!camReady) {
    server.send(503, "text/plain", "Camera not ready");
    return;
  }
  if (!sdReady) {
    server.send(503, "text/plain", "SD card not ready");
    return;
  }
  takeAndSavePhoto();
  flashLED(1, CAPTURE_FLASH_MS, CAPTURE_FLASH_MS);
  server.send(200, "text/plain", "Captured image" + String(pictureCount) + ".jpg");
}

// =====================================================================
//  WEB: SETTINGS  GET /settings          → returns JSON {q, f, qname, fname}
//                 GET /settings?q=X&f=Y  → saves, returns "OK"
// =====================================================================
void handleSettings() {
  if (server.hasArg("q") && server.hasArg("f")) {
    // Save
    uint8_t q = (uint8_t)constrain(server.arg("q").toInt(), 1, 63);
    uint8_t f = (uint8_t)constrain(server.arg("f").toInt(), 0, (int)FRAMESIZE_QSXGA);
    jpegQuality = q;
    frameSize   = f;
    EEPROM.write(ADDR_JPEG_QUALITY, q);
    EEPROM.write(ADDR_FRAME_SIZE,   f);
    EEPROM.commit();
    // Re-init camera with new settings
    esp_camera_deinit();
    camReady = false;
    delay(100);
    configESPCamera();
    server.send(200, "text/plain", "OK");
  } else {
    // Return current settings as JSON
    String j = "{\"q\":" + String(jpegQuality) +
               ",\"f\":"  + String(frameSize)   +
               ",\"fn\":\"" + getFrameSizeName(frameSize) + "\"}";
    server.send(200, "application/json", j);
  }
}

// =====================================================================
//  WEB: EDITOR PAGE  (back button now returns to viewer)
// =====================================================================
String buildEditorPage(String fn) {
  String h;
  h.reserve(6000);
  h = F("<!DOCTYPE html><html lang='en'><head>"
    "<meta charset='UTF-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Editor</title>"
    "<link href='https://fonts.googleapis.com/css2?family=Press+Start+2P&family=Share+Tech+Mono&display=swap' rel='stylesheet'>"
    "<style>"
    "*{box-sizing:border-box;margin:0;padding:0}"
    ":root{--td:#085048;--tl:#1da896;--o:#e8610a;--c:#f5f0e8;--d:#0d1a18}"
    "body{background:var(--d);color:var(--c);font-family:'Share Tech Mono',monospace}"
    "nav{background:var(--td);border-bottom:3px solid var(--tl);height:50px;"
        "display:flex;align-items:center;justify-content:space-between;padding:0 1rem}"
    ".logo{font-family:'Press Start 2P',monospace;font-size:10px}"
    ".bk{background:transparent;border:2px solid var(--tl);color:var(--tl);"
        "padding:5px 10px;font-family:'Press Start 2P',monospace;font-size:7px;cursor:pointer}"
    ".bk:hover{background:var(--td)}"
    ".wr{display:grid;grid-template-columns:1fr 225px;min-height:calc(100vh - 50px)}"
    ".ca{background:#0a1512;display:flex;align-items:center;justify-content:center;padding:1rem}"
    "canvas{max-width:100%;max-height:calc(100vh - 90px);border:2px solid var(--td)}"
    ".pn{background:#0d1f1c;border-left:3px solid var(--tl);padding:1rem;"
        "display:flex;flex-direction:column;gap:11px;overflow-y:auto}"
    ".pt{font-family:'Press Start 2P',monospace;font-size:7px;color:var(--o);letter-spacing:1px}"
    ".sr{display:flex;flex-direction:column;gap:4px}"
    ".sl{display:flex;justify-content:space-between;font-size:10px;color:#8ab8b4}"
    ".sl span:last-child{color:var(--c)}"
    "input[type=range]{width:100%;height:4px;background:var(--td);outline:none;"
      "border:none;-webkit-appearance:none;cursor:pointer}"
    "input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:13px;height:13px;"
      "background:var(--o);border:2px solid var(--c);cursor:pointer}"
    ".fg{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}"
    ".fp{background:var(--td);border:2px solid var(--td);padding:6px 2px;text-align:center;"
        "font-family:'Press Start 2P',monospace;font-size:6px;color:#8ab8b4;cursor:pointer;transition:.1s}"
    ".fp:hover,.fp.on{border-color:var(--o);color:var(--o)}"
    ".br{display:flex;flex-direction:column;gap:7px;margin-top:auto}"
    ".ab{background:transparent;border:2px solid var(--tl);color:var(--tl);padding:8px;"
        "font-family:'Press Start 2P',monospace;font-size:7px;cursor:pointer;transition:.1s}"
    ".ab:hover{background:var(--td)}"
    ".ab.pr{background:var(--o);border-color:var(--o);color:var(--c)}"
    ".ab.dr{border-color:#d04040;color:#d04040}"
    ".ab.dr:hover{background:#2a0a0a}"
    ".fn{font-size:10px;color:#8ab8b4;word-break:break-all}"
    "@media(max-width:560px){.wr{grid-template-columns:1fr}.pn{border-left:none;border-top:3px solid var(--tl)}}"
    "</style></head><body>"
    "<nav><span class='logo'>EDITOR</span>"
    "<button class='bk' id='backbtn'>← BACK</button></nav>"
    "<div class='wr'>"
    "<div class='ca'><canvas id='cv'></canvas></div>"
    "<div class='pn'>"
    "<div class='pt'>// FILE</div><div class='fn' id='fn'></div>"
    "<div class='pt'>// ADJUST</div>"
    "<div class='sr'><div class='sl'><span>Brightness</span><span id='lb'>0</span></div>"
    "<input type='range' id='br' min='-100' max='100' value='0' oninput=\"lbl('lb',this.value);go()\"></div>"
    "<div class='sr'><div class='sl'><span>Contrast</span><span id='lc'>0</span></div>"
    "<input type='range' id='co' min='-100' max='100' value='0' oninput=\"lbl('lc',this.value);go()\"></div>"
    "<div class='sr'><div class='sl'><span>Saturation</span><span id='ls'>0</span></div>"
    "<input type='range' id='sa' min='-100' max='100' value='0' oninput=\"lbl('ls',this.value);go()\"></div>"
    "<div class='sr'><div class='sl'><span>Vignette</span><span id='lv'>0%</span></div>"
    "<input type='range' id='vi' min='0' max='100' value='0' oninput=\"lbl('lv',this.value+'%');go()\"></div>"
    "<div class='pt'>// FILTERS</div>"
    "<div class='fg'>"
    "<div class='fp on' onclick=\"sf('none',this)\">NONE</div>"
    "<div class='fp'    onclick=\"sf('retro',this)\">RETRO</div>"
    "<div class='fp'    onclick=\"sf('bw',this)\">B&W</div>"
    "<div class='fp'    onclick=\"sf('warm',this)\">WARM</div>"
    "<div class='fp'    onclick=\"sf('cool',this)\">COOL</div>"
    "<div class='fp'    onclick=\"sf('faded',this)\">FADED</div>"
    "</div>"
    "<div class='br'>"
    "<button class='ab'    onclick='rst()'>↺ RESET</button>"
    "<button class='ab pr' onclick='dl()'>⬇ DOWNLOAD</button>"
    "<button class='ab dr' onclick='del()'>🗑 DELETE</button>"
    "</div></div></div>"
    "<script>\n"
    "const FN='");
  h += fn;
  h += F("';\n"
    // Back goes to viewer so user can continue browsing
    "document.getElementById('backbtn').onclick=()=>{\n"
    "  location.href='/viewer?f='+encodeURIComponent(FN);\n"
    "};\n"
    "document.getElementById('fn').textContent=FN;\n"
    "const cv=document.getElementById('cv'),ctx=cv.getContext('2d');\n"
    "let orig=null,filt='none';\n"
    "const img=new Image();\n"
    "img.crossOrigin='anonymous';\n"
    "img.onload=()=>{\n"
    "  cv.width=img.naturalWidth;cv.height=img.naturalHeight;\n"
    "  ctx.drawImage(img,0,0);\n"
    "  orig=ctx.getImageData(0,0,cv.width,cv.height);\n"
    "  go();\n"
    "};\n"
    "img.src='/photo?f='+encodeURIComponent(FN)+'&raw=1';\n"
    "function lbl(id,v){document.getElementById(id).textContent=v;}\n"
    "function sf(n,el){\n"
    "  document.querySelectorAll('.fp').forEach(p=>p.classList.remove('on'));\n"
    "  el.classList.add('on');filt=n;go();\n"
    "}\n"
    "function rst(){\n"
    "  ['br','co','sa','vi'].forEach(id=>document.getElementById(id).value=0);\n"
    "  lbl('lb',0);lbl('lc',0);lbl('ls',0);lbl('lv','0%');\n"
    "  document.querySelectorAll('.fp').forEach(p=>p.classList.remove('on'));\n"
    "  document.querySelector('.fp').classList.add('on');\n"
    "  filt='none';go();\n"
    "}\n"
    "function go(){\n"
    "  if(!orig)return;\n"
    "  const br=+document.getElementById('br').value;\n"
    "  const co=+document.getElementById('co').value;\n"
    "  const sa=+document.getElementById('sa').value;\n"
    "  const vi=+document.getElementById('vi').value;\n"
    "  const d=new Uint8ClampedArray(orig.data);\n"
    "  const cf=(259*(co+255))/(255*(259-co));\n"
    "  for(let i=0;i<d.length;i+=4){\n"
    "    let r=d[i],g=d[i+1],b=d[i+2];\n"
    "    if(filt==='retro'){r=r*.9+40;g=g*.85+20;b=b*.6;}\n"
    "    else if(filt==='bw'){const gr=.299*r+.587*g+.114*b;r=g=b=gr;}\n"
    "    else if(filt==='warm'){r=Math.min(255,r+30);b=Math.max(0,b-20);}\n"
    "    else if(filt==='cool'){b=Math.min(255,b+30);r=Math.max(0,r-20);}\n"
    "    else if(filt==='faded'){r=r*.8+30;g=g*.8+30;b=b*.8+30;}\n"
    "    r+=br;g+=br;b+=br;\n"
    "    r=cf*(r-128)+128;g=cf*(g-128)+128;b=cf*(b-128)+128;\n"
    "    if(sa!==0){const gr=.299*r+.587*g+.114*b,sf2=1+sa/100;\n"
    "      r=gr+sf2*(r-gr);g=gr+sf2*(g-gr);b=gr+sf2*(b-gr);}\n"
    "    d[i]=Math.max(0,Math.min(255,r));\n"
    "    d[i+1]=Math.max(0,Math.min(255,g));\n"
    "    d[i+2]=Math.max(0,Math.min(255,b));\n"
    "  }\n"
    "  ctx.putImageData(new ImageData(d,cv.width,cv.height),0,0);\n"
    "  if(vi>0){\n"
    "    const g2=ctx.createRadialGradient(cv.width/2,cv.height/2,0,cv.width/2,cv.height/2,\n"
    "      Math.sqrt(cv.width**2+cv.height**2)/2);\n"
    "    g2.addColorStop(.4,'rgba(0,0,0,0)');\n"
    "    g2.addColorStop(1,'rgba(0,0,0,'+vi/100+')');\n"
    "    ctx.fillStyle=g2;ctx.fillRect(0,0,cv.width,cv.height);\n"
    "  }\n"
    "}\n"
    "function dl(){\n"
    "  const a=document.createElement('a');\n"
    "  a.download='snapshot_'+FN;\n"
    "  a.href=cv.toDataURL('image/jpeg',.92);\n"
    "  a.click();\n"
    "}\n"
    "function del(){\n"
    "  if(!confirm('Delete '+FN+' from SD?'))return;\n"
    "  fetch('/delete?f='+encodeURIComponent(FN))\n"
    "    .then(r=>r.text())\n"
    "    .then(t=>{alert(t);location.href='/gallery';});\n"
    "}\n"
    "</script></body></html>");
  return h;
}

// =====================================================================
//  WEB: DELETE
// =====================================================================
void handleDelete() {
  if (!server.hasArg("f")) { server.send(400,"text/plain","Missing f"); return; }
  String path = "/photos/" + server.arg("f");
  if (SD_MMC.remove(path)) {
    Serial.printf("Deleted: %s\n", path.c_str());
    server.send(200, "text/plain", "Deleted " + server.arg("f"));
  } else {
    server.send(500, "text/plain", "Delete failed");
  }
}

// =====================================================================
//  WEB: SERVE JPEG
// =====================================================================
void serveJpeg(String path) {
  File f = SD_MMC.open(path);
  if (!f) { server.send(404, "text/plain", "Not found: " + path); return; }
  server.streamFile(f, "image/jpeg");
  f.close();
}

// =====================================================================
//  WEB: 404
// =====================================================================
void handleNotFound() {
  server.send(404, "text/plain", "404 - " + server.uri());
}
