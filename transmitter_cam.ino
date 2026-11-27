/*
  =============================================================================
  TRANSMITTER v3: ESP32-CAM - Web viewer + TFT stream + Google Drive + SAVED PHOTOS
  Board: AI-Thinker ESP32-CAM   (Tools > PSRAM: Enabled)
  Fixes in v3: bigger drive task stack, static buffers, reliable Drive upload
  with HTTP status check and detailed serial logging.

  VERTICAL VIEW: set ROTATE_MODE below
     0 = no rotation (landscape 320x240)
     1 = rotate only the browser live view (photos / TFT stay 320x240)
     2 = rotate in firmware (stream + photos + Drive become 240x320)
  =============================================================================
*/

#include "esp_camera.h"
#include "img_converters.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <WiFiClientSecure.h>
#include "mbedtls/base64.h"
#include <FS.h>
#include <SD_MMC.h>
#include <LittleFS.h>
#include <Preferences.h>

// ---------------------------- Rotation ---------------------------------------
#define ROTATE_MODE   2     // 0 = none, 1 = web page only, 2 = firmware
#define ROTATE_DIR    -1      // 1 = clockwise, -1 = counter-clockwise (flip if upside down)

// ---------------------------- Wi-Fi ------------------------------------------
#define USE_AP_MODE false

#if USE_AP_MODE
  const char* AP_SSID = "ESP32_CAM_STREAM";
  const char* AP_PASS = "12345678";
#else
const char* WIFI_SSID = "Grapes";
const char* WIFI_PASS = "disease identification";
#endif

#define MDNS_NAME   "espcam"

// ---------------------------- Google Drive -----------------------------------
// DRIVE_ID must be the DEPLOYMENT ID of the Apps Script web app (starts with AKfycb...)
#define DRIVE_HOST  "script.google.com"
#define DRIVE_ID    "AKfycbyIKg2_kE2Tg-TGh_c_PAFR9X1jZF2xQZb1istphovF9ivIDhiL2BgIAjv5pHAPD25R"   

// "AKfycbxL7zfBIHfX9DPGdsmcX5HPw0VcYSI-4QtVV7zTyfKMKmuYiwPKXMTnZ_L12h-mzVAn"   //old id
#define DRIVE_KEY   "AK001"

// ---------------------------- Tuning -----------------------------------------
#define FORCE_RGB565      true      // must stay true if ROTATE_MODE == 2
#define XCLK_RGB_HZ       10000000
#define XCLK_JPEG_HZ      20000000
#define JPEG_QUALITY_HW   12
#define JPEG_QUALITY_SW   80
#define STREAM_PORT       81
#define PHOTO_PORT        82
#define MAX_PHOTOS        300     // max photos kept (oldest deleted automatically)
#define INDEX_CAP         500     // must be >= MAX_PHOTOS
#define MAX_PHOTO_BYTES   120000
#define MAX_CSV_BYTES     60000    // vibration CSV sent by the receiver (2500 rows ~ 22 KB)
#define DRIVE_STACK_SIZE  20480
#define VIB_UDP_PORT      83      // receiver sends live vibration here
#define VIB_FRESH_MS      2000    // vibration data older than this is ignored

// ---------------------------- AI-Thinker pins --------------------------------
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
#define FLASH_LED_PIN      4

WebServer server(80);
WebServer streamServer(STREAM_PORT);
WiFiServer photoServer(PHOTO_PORT);
Preferences prefs;

// Forward declaration
void handleStream();

struct DriveJob {
  uint32_t id;
  uint32_t vib;
  char status[20];
  char name[40];     // base name, e.g. image_001  -> image_001.jpg + image_001_vib.csv
  bool hasCsv;
};

bool isRgbSensor = true;
volatile bool swapBytes = false;
bool flashState = false;
uint16_t sensorPID = 0;

SemaphoreHandle_t frameMutex;
uint8_t* latestJpg = NULL;
size_t   latestLen = 0;
uint32_t latestId  = 0;
volatile uint32_t lastClientMs = 0;

QueueHandle_t driveQueue;

fs::FS*  store = NULL;
bool     usingSD = false;
uint32_t photoIds[INDEX_CAP];
int      photoCount = 0;
uint32_t photoSeq = 0;

// Live vibration received from the TFT receiver over UDP
WiFiUDP  vibUdp;
uint32_t rxVib   = 0;
char     rxStatus[20] = "NORMAL";
uint32_t rxVibMs = 0;     // millis() when last packet arrived (0 = never)

void pollVibUdp() {
  int sz = vibUdp.parsePacket();
  while (sz > 0) {
    char b[64];
    int n = vibUdp.read(b, sizeof(b) - 1);
    if (n <= 0) break;
    b[n] = 0;
    char* comma = strchr(b, ',');
    if (comma) {
      *comma = 0;
      rxVib = (uint32_t)strtoul(b, NULL, 10);
      strncpy(rxStatus, comma + 1, sizeof(rxStatus) - 1);
      rxStatus[sizeof(rxStatus) - 1] = 0;
      for (char* p = rxStatus; *p; p++) if (*p == '\r' || *p == '\n') { *p = 0; break; }
      rxVibMs = millis();
    }
    sz = vibUdp.parsePacket();
  }
}

// Returns true if the receiver's data is fresh
bool getLiveVib(uint32_t* v, char* st, size_t stLen) {
  pollVibUdp();
  if (rxVibMs != 0 && millis() - rxVibMs < VIB_FRESH_MS) {
    *v = rxVib;
    strncpy(st, rxStatus, stLen - 1);
    st[stLen - 1] = 0;
    return true;
  }
  *v = 0;
  strncpy(st, "MANUAL", stLen - 1);
  st[stLen - 1] = 0;
  return false;
}

// Buffers for Drive upload (static so they do NOT use task stack)
static uint8_t       driveInBuf[1536];     // 1536 is divisible by 3 -> clean base64 chunks
static unsigned char driveOutBuf[2100];    // 1536 bytes -> 2048 base64 chars

// ---------------------------- Web page ---------------------------------------
// The page is sent in 3 parts so the stream-container CSS can be swapped
// depending on ROTATE_MODE.
const char INDEX_HEAD[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32-CAM Live Stream</title>
  <style>
    * { box-sizing:border-box; margin:0; padding:0; font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif; }
    body { background:#0b0f19; color:#f1f5f9; display:flex; flex-direction:column; align-items:center; min-height:100vh; padding:16px; }
    .header { width:100%; max-width:680px; display:flex; justify-content:space-between; align-items:center;
              padding:12px 18px; background:#151d30; border:1px solid #222f4c; border-radius:12px; margin-bottom:14px; }
    .header h1 { font-size:1.15rem; color:#38bdf8; font-weight:700; }
    .badge { font-size:0.8rem; padding:4px 10px; background:#10b981; color:#fff; border-radius:20px; font-weight:600; }
    .controls { width:100%; max-width:680px; display:grid; grid-template-columns:1fr 1fr; gap:10px; margin-top:14px; }
    .btn { padding:12px 6px; border:none; border-radius:10px; font-size:0.9rem; font-weight:600; cursor:pointer; }
    .btn-led  { background:#eab308; color:#000; }
    .btn-snap { background:#3b82f6; color:#fff; }
    .btn-swap { background:#a855f7; color:#fff; }
    .btn-gal  { background:#10b981; color:#fff; text-decoration:none; text-align:center; display:block; }
    .msg { margin-top:12px; min-height:20px; font-size:0.9rem; color:#facc15; text-align:center; }
    .footer { margin-top:18px; font-size:0.8rem; color:#64748b; text-align:center; }
)rawliteral";

// Normal landscape view
const char CSS_LANDSCAPE[] PROGMEM = R"rawliteral(
    .stream-container { width:100%; max-width:680px; background:#000; border-radius:14px; overflow:hidden;
              border:2px solid #1e293b; display:flex; justify-content:center; align-items:center; min-height:240px; }
    #streamView { width:100%; height:auto; display:block; }
)rawliteral";

// Vertical (portrait) view: image is rotated 90 degrees inside a 3:4 box
const char CSS_PORTRAIT_CW[] PROGMEM = R"rawliteral(
    .stream-container { width:100%; max-width:400px; aspect-ratio:3/4; position:relative; background:#000;
              border-radius:14px; overflow:hidden; border:2px solid #1e293b; margin:0 auto; }
    #streamView { position:absolute; top:50%; left:50%; width:133.333%; height:75%;
              transform:translate(-50%,-50%) rotate(90deg); }
)rawliteral";

const char CSS_PORTRAIT_CCW[] PROGMEM = R"rawliteral(
    .stream-container { width:100%; max-width:400px; aspect-ratio:3/4; position:relative; background:#000;
              border-radius:14px; overflow:hidden; border:2px solid #1e293b; margin:0 auto; }
    #streamView { position:absolute; top:50%; left:50%; width:133.333%; height:75%;
              transform:translate(-50%,-50%) rotate(-90deg); }
)rawliteral";

// Firmware already rotated the frames: just show a 3:4 portrait box
const char CSS_PORTRAIT_NATIVE[] PROGMEM = R"rawliteral(
    .stream-container { width:100%; max-width:400px; background:#000; border-radius:14px; overflow:hidden;
              border:2px solid #1e293b; display:flex; justify-content:center; align-items:center; min-height:240px; margin:0 auto; }
    #streamView { width:100%; height:auto; display:block; }
)rawliteral";

const char INDEX_TAIL[] PROGMEM = R"rawliteral(
  </style>
</head>
<body>
  <div class="header">
    <h1>ESP32-CAM LIVE STREAM</h1>
    <span class="badge" id="fpsBadge">STREAMING</span>
  </div>
  <div class="stream-container"><img id="streamView" src="/capture" alt="Live Camera Feed"></div>
  <div class="controls">
    <button class="btn btn-led"  onclick="toggleLed()">Flash LED</button>
    <button class="btn btn-snap" onclick="takePhoto()">Take Photo</button>
    <button class="btn btn-swap" onclick="swapColors()">Swap Colors</button>
    <a class="btn btn-gal" href="/gallery">Photo Gallery</a>
  </div>
  <div class="msg" id="msg"></div>
  <div class="footer">Photos with vibration data are saved and sent to Google Drive</div>
  <script>
    const img = document.getElementById('streamView');
    const badge = document.getElementById('fpsBadge');
    const msg = document.getElementById('msg');
    let frames = 0, last = Date.now();
    function refreshFrame() {
      const n = new Image();
      n.onload = () => {
        img.src = n.src; frames++;
        const now = Date.now();
        if (now - last >= 1000) { badge.textContent = frames + ' FPS'; frames = 0; last = now; }
        requestAnimationFrame(refreshFrame);
      };
      n.onerror = () => setTimeout(refreshFrame, 300);
      n.src = '/capture?t=' + Date.now();
    }
    window.onload = refreshFrame;
    function toggleLed()  { fetch('/led'); }
    function swapColors() { fetch('/swap').then(r => r.text()).then(t => { badge.textContent = t; }); }
    function takePhoto() {
      msg.textContent = 'Saving photo...';
      fetch('/take').then(r => r.text()).then(t => {
        msg.textContent = t;
        setTimeout(() => { msg.textContent = ''; }, 4000);
      }).catch(() => { msg.textContent = 'Failed - try again'; });
    }
  </script>
</body>
</html>
)rawliteral";

// ---------------------------- Camera task ------------------------------------
void swapRgb565(camera_fb_t* fb) {
  uint8_t* p = fb->buf;
  for (size_t i = 0; i + 1 < fb->len; i += 2) {
    uint8_t t = p[i]; p[i] = p[i + 1]; p[i + 1] = t;
  }
}

uint8_t* allocPhoto(size_t n);   // forward declaration

#if ROTATE_MODE == 2
static uint8_t* rotBuf = NULL;
static size_t   rotBufSize = 0;

// Rotate an RGB565 frame by 90 degrees. dir = 1 clockwise, -1 counter-clockwise.
// Output size is h x w (width and height swapped).
void rotate90RGB565(const uint8_t* src, uint8_t* dst, int w, int h, int dir) {
  const uint16_t* s = (const uint16_t*)src;
  uint16_t* d = (uint16_t*)dst;
  if (dir >= 0) {
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++)
        d[x * h + (h - 1 - y)] = s[y * w + x];
  } else {
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++)
        d[(w - 1 - x) * h + y] = s[y * w + x];
  }
}
#endif

void cameraTask(void* arg) {
  for (;;) {
    if (millis() - lastClientMs > 3000) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }

    uint8_t* j = NULL;
    size_t jl = 0;
    bool ok = false;

    if (isRgbSensor) {
      if (swapBytes) swapRgb565(fb);
#if ROTATE_MODE == 2
      size_t need = (size_t)fb->width * fb->height * 2;
      if (!rotBuf || rotBufSize < need) {
        if (rotBuf) free(rotBuf);
        rotBuf = allocPhoto(need);
        rotBufSize = rotBuf ? need : 0;
      }
      if (rotBuf) {
        rotate90RGB565(fb->buf, rotBuf, fb->width, fb->height, ROTATE_DIR);
        // width and height are swapped after rotation
        ok = fmt2jpg(rotBuf, need, fb->height, fb->width,
                     PIXFORMAT_RGB565, JPEG_QUALITY_SW, &j, &jl);
      } else {
        ok = frame2jpg(fb, JPEG_QUALITY_SW, &j, &jl);   // fallback: no rotation
      }
#else
      ok = frame2jpg(fb, JPEG_QUALITY_SW, &j, &jl);
#endif
    } else {
      j = (uint8_t*)malloc(fb->len);
      if (j) { memcpy(j, fb->buf, fb->len); jl = fb->len; ok = true; }
    }
    esp_camera_fb_return(fb);

    if (ok && j) {
      xSemaphoreTake(frameMutex, portMAX_DELAY);
      uint8_t* old = latestJpg;
      latestJpg = j;
      latestLen = jl;
      latestId++;
      xSemaphoreGive(frameMutex);
      if (old) free(old);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

bool getFrame(uint32_t afterId, uint8_t** buf, size_t* cap, size_t* len, uint32_t* id) {
  lastClientMs = millis();
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    xSemaphoreTake(frameMutex, portMAX_DELAY);
    if (latestJpg && latestId != afterId) {
      if (latestLen > *cap) {
        free(*buf);
        *cap = latestLen + 4096;
        *buf = (uint8_t*)malloc(*cap);
        if (!*buf) { *cap = 0; xSemaphoreGive(frameMutex); return false; }
      }
      memcpy(*buf, latestJpg, latestLen);
      *len = latestLen;
      *id = latestId;
      xSemaphoreGive(frameMutex);
      return true;
    }
    xSemaphoreGive(frameMutex);
    lastClientMs = millis();
    delay(5);
  }
  return false;
}

// ---------------------------- Photo storage ----------------------------------
uint8_t* allocPhoto(size_t n) {
  uint8_t* p = NULL;
  if (psramFound()) p = (uint8_t*)ps_malloc(n);
  if (!p) p = (uint8_t*)malloc(n);
  return p;
}

String photoPath(uint32_t id) {
  return "/photos/" + String(id) + ".jpg";
}

String vibPath(uint32_t id) {
  return "/photos/" + String(id) + ".vib";
}

String csvPath(uint32_t id) {
  return "/photos/" + String(id) + ".csv";
}

void readPhotoVib(uint32_t id, uint32_t* outVib, char* outStatus, size_t maxLen) {
  *outVib = 0;
  strncpy(outStatus, "NORMAL", maxLen - 1);
  outStatus[maxLen - 1] = 0;
  if (!store) return;
  String vp = vibPath(id);
  if (store->exists(vp)) {
    File fv = store->open(vp, FILE_READ);
    if (fv) {
      String s = fv.readString();
      fv.close();
      int comma = s.indexOf(',');
      if (comma >= 0) {
        *outVib = (uint32_t)s.substring(0, comma).toInt();
        strncpy(outStatus, s.substring(comma + 1).c_str(), maxLen - 1);
        outStatus[maxLen - 1] = 0;
      } else {
        *outVib = (uint32_t)s.toInt();
      }
    }
  }
}

void deleteOldest() {
  if (photoCount <= 0 || !store) return;
  store->remove(photoPath(photoIds[0]));
  store->remove(vibPath(photoIds[0]));
  store->remove(csvPath(photoIds[0]));
  for (int i = 1; i < photoCount; i++) photoIds[i - 1] = photoIds[i];
  photoCount--;
}

bool deletePhotoId(uint32_t id) {
  if (!store) return false;
  for (int i = 0; i < photoCount; i++) {
    if (photoIds[i] == id) {
      store->remove(photoPath(id));
      store->remove(vibPath(id));
      store->remove(csvPath(id));
      for (int k = i + 1; k < photoCount; k++) photoIds[k - 1] = photoIds[k];
      photoCount--;
      return true;
    }
  }
  return false;
}

bool photoExists(uint32_t id) {
  for (int i = 0; i < photoCount; i++) if (photoIds[i] == id) return true;
  return false;
}

void initStorage() {
  prefs.begin("camstore", false);

  if (SD_MMC.begin("/sdcard", true) && SD_MMC.cardType() != CARD_NONE) {
    store = &SD_MMC;
    usingSD = true;
    Serial.printf("[OK] Storage: SD card (%llu MB)\n", SD_MMC.cardSize() / (1024ULL * 1024ULL));
  } else {
    SD_MMC.end();
    if (LittleFS.begin(true)) {
      store = &LittleFS;
      usingSD = false;
      Serial.println("[OK] Storage: internal flash (LittleFS)");
    } else {
      Serial.println("[ERROR] No SD card and no flash partition!");
      return;
    }
  }

  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);
  flashState = false;

  if (!store->exists("/photos")) store->mkdir("/photos");

  photoCount = 0;
  File dir = store->open("/photos");
  if (dir && dir.isDirectory()) {
    File f = dir.openNextFile();
    while (f && photoCount < INDEX_CAP) {
      String n = String(f.name());
      if (n.endsWith(".jpg")) {
        int s = n.lastIndexOf('/');
        if (s >= 0) n = n.substring(s + 1);
        uint32_t id = (uint32_t)strtoul(n.c_str(), NULL, 10);
        if (id > 0) photoIds[photoCount++] = id;
      }
      f = dir.openNextFile();
    }
  }
  dir.close();

  for (int i = 1; i < photoCount; i++) {
    uint32_t v = photoIds[i];
    int j = i - 1;
    while (j >= 0 && photoIds[j] > v) { photoIds[j + 1] = photoIds[j]; j--; }
    photoIds[j + 1] = v;
  }
  while (photoCount > MAX_PHOTOS) deleteOldest();

  photoSeq = prefs.getUInt("seq", 0);
  if (photoCount > 0 && photoIds[photoCount - 1] > photoSeq) photoSeq = photoIds[photoCount - 1];

  Serial.printf("[OK] %d saved photo(s) found, next id #%u\n", photoCount, (unsigned)(photoSeq + 1));
}

// ---------------------------- Google Drive upload ----------------------------
// Apps Script answers the POST with a 302 redirect. The script's real answer
// ("OK" / "ERR ...") is only visible after following that redirect with a GET.
static bool driveFollowRedirect(const String& location) {
  int hs = location.indexOf("://");
  if (hs < 0) return false;
  hs += 3;
  int pe = location.indexOf('/', hs);
  if (pe < 0) return false;
  String host  = location.substring(hs, pe);
  String rpath = location.substring(pe);

  WiFiClientSecure c2;
  c2.setInsecure();
  c2.setTimeout(25);
  if (!c2.connect(host.c_str(), 443)) {
    Serial.println("[DRIVE] redirect connect failed");
    return false;
  }
  c2.printf("GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", rpath.c_str(), host.c_str());

  uint32_t t0 = millis();
  while (!c2.available() && c2.connected() && millis() - t0 < 30000) delay(50);

  String st = c2.readStringUntil('\n');
  st.trim();
  while (c2.connected() || c2.available()) {          // skip headers
    String h = c2.readStringUntil('\n');
    h.trim();
    if (h.length() == 0) break;
  }
  String body = "";
  uint32_t t1 = millis();
  while ((c2.connected() || c2.available()) && body.length() < 300 && millis() - t1 < 10000) {
    if (c2.available()) body += (char)c2.read();
    else delay(5);
  }
  c2.stop();
  body.trim();
  Serial.printf("[DRIVE] script said: %s\n", body.c_str());

  return body.indexOf("OK") >= 0 && body.indexOf("ERR") < 0 && body.indexOf("<html") < 0;
}

// Sends one file from SD/flash to the Apps Script.
//   b64 = true  -> base64 (photos)      b64 = false -> raw text (CSV)
bool driveSend(const String& fpath, const char* driveName, const char* type,
               uint32_t vib, const char* status, bool b64) {
  if (WiFi.status() != WL_CONNECTED || !store) {
    Serial.println("[DRIVE] No WiFi or no storage");
    return false;
  }

  File f = store->open(fpath, FILE_READ);
  if (!f) {
    Serial.printf("[DRIVE] Error: file %s not found\n", fpath.c_str());
    return false;
  }
  size_t fileLen = f.size();
  if (fileLen == 0) { f.close(); Serial.println("[DRIVE] Empty file"); return false; }

  Serial.printf("[DRIVE] Sending %s (%s), heap %u, largest block %u\n", driveName, type,
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());

  WiFiClientSecure cl;
  cl.setInsecure();
  cl.setTimeout(25);   // seconds

  if (!cl.connect(DRIVE_HOST, 443)) {
    Serial.println("[DRIVE] HTTPS connection to Google failed!");
    f.close();
    return false;
  }

  size_t bodyLen = b64 ? ((fileLen + 2) / 3) * 4 : fileLen;

  cl.printf("POST /macros/s/%s/exec?key=%s&type=%s&name=%s&vibration=%u&status=%s HTTP/1.1\r\n"
            "Host: %s\r\n"
            "Content-Type: text/plain\r\n"
            "Content-Length: %u\r\n"
            "Connection: close\r\n\r\n",
            DRIVE_ID, DRIVE_KEY, type, driveName, (unsigned)vib, status,
            DRIVE_HOST, (unsigned)bodyLen);

  size_t totalSent = 0;
  while (f.available()) {
    size_t n = 0;                       // fill buffer so chunks are multiples of 3 bytes
    while (n < sizeof(driveInBuf) && f.available()) {
      int r = f.read(driveInBuf + n, sizeof(driveInBuf) - n);
      if (r <= 0) break;
      n += r;
    }
    if (n == 0) break;

    const uint8_t* out = driveInBuf;
    size_t olen = n;
    if (b64) {
      int rc = mbedtls_base64_encode(driveOutBuf, sizeof(driveOutBuf), &olen, driveInBuf, n);
      if (rc != 0) {
        Serial.printf("[DRIVE] base64 error %d\n", rc);
        cl.stop(); f.close();
        return false;
      }
      out = driveOutBuf;
    }

    size_t off = 0;
    while (off < olen) {
      size_t w = cl.write(out + off, olen - off);
      if (w == 0) {
        Serial.println("[DRIVE] Socket write failed");
        cl.stop(); f.close();
        return false;
      }
      off += w;
    }
    totalSent += olen;
  }
  f.close();
  Serial.printf("[DRIVE] Sent %u/%u bytes\n", (unsigned)totalSent, (unsigned)bodyLen);

  // Reply headers
  uint32_t t0 = millis();
  while (!cl.available() && cl.connected() && millis() - t0 < 30000) delay(50);

  String st = cl.readStringUntil('\n');
  st.trim();
  Serial.printf("[DRIVE] reply: %s\n", st.c_str());

  String location = "";
  while (cl.connected() || cl.available()) {
    String h = cl.readStringUntil('\n');
    h.trim();
    if (h.length() == 0) break;
    if (h.startsWith("Location:") || h.startsWith("location:")) {
      location = h.substring(9);
      location.trim();
    }
  }
  cl.stop();

  if (st.indexOf(" 302") < 0 || location.length() == 0) {
    Serial.println("[DRIVE] No redirect from Google - check deployment / access");
    return false;
  }
  return driveFollowRedirect(location);
}

bool driveSendRetry(const String& fpath, const char* driveName, const char* type,
                    uint32_t vib, const char* status, bool b64) {
  for (int t = 0; t < 3; t++) {
    if (t > 0) {
      Serial.printf("[DRIVE] retry %d for %s\n", t, driveName);
      vTaskDelay(pdMS_TO_TICKS(2000));
    }
    if (driveSend(fpath, driveName, type, vib, status, b64)) return true;
  }
  return false;
}

void driveTask(void* arg) {
  for (;;) {
    DriveJob j;
    if (xQueueReceive(driveQueue, &j, portMAX_DELAY) == pdTRUE) {
      char fn[64];

      snprintf(fn, sizeof(fn), "%s.jpg", j.name);
      bool okP = driveSendRetry(photoPath(j.id), fn, "photo", j.vib, j.status, true);
      Serial.printf("[DRIVE] %s %s\n", fn, okP ? "uploaded" : "FAILED");

      if (j.hasCsv) {
        snprintf(fn, sizeof(fn), "%s_vib.csv", j.name);
        bool okC = driveSendRetry(csvPath(j.id), fn, "csv", j.vib, j.status, false);
        Serial.printf("[DRIVE] %s %s\n", fn, okC ? "uploaded" : "FAILED");
      }
    }
  }
}

// name: base name for Drive (e.g. "image_001"); NULL/"" -> photo_<id>
// csv/csvLen: optional vibration CSV saved next to the photo
int saveNewPhoto(const uint8_t* data, size_t len, uint32_t* outId,
                 uint32_t vib = 0, const char* status = "NORMAL",
                 const char* name = NULL, const uint8_t* csv = NULL, size_t csvLen = 0) {
  if (!store) return -1;

  while (photoCount >= MAX_PHOTOS) deleteOldest();
  if (!usingSD) {
    while (photoCount > 0 && (LittleFS.totalBytes() - LittleFS.usedBytes()) < len + csvLen + 8192) deleteOldest();
  }

  uint32_t id = ++photoSeq;
  prefs.putUInt("seq", photoSeq);

  String path = photoPath(id);
  File f = store->open(path, FILE_WRITE);
  if (!f) return -2;
  size_t w = f.write(data, len);
  f.close();
  if (w != len) { store->remove(path); return -3; }

  // Companion vibration file (used by the gallery)
  String vp = vibPath(id);
  File fv = store->open(vp, FILE_WRITE);
  if (fv) {
    fv.printf("%u,%s", (unsigned)vib, status);
    fv.close();
  }

  // Waveform CSV from the receiver
  bool csvSaved = false;
  if (csv && csvLen > 0) {
    File fc = store->open(csvPath(id), FILE_WRITE);
    if (fc) {
      csvSaved = (fc.write(csv, csvLen) == csvLen);
      fc.close();
    }
    if (!csvSaved) Serial.println("[CSV] could not save CSV file");
  }

  photoIds[photoCount++] = id;
  if (outId) *outId = id;

  // Queue for Google Drive
  DriveJob job;
  memset(&job, 0, sizeof(job));
  job.id  = id;
  job.vib = vib;
  strncpy(job.status, status, sizeof(job.status) - 1);
  if (name && name[0]) strncpy(job.name, name, sizeof(job.name) - 1);
  else snprintf(job.name, sizeof(job.name), "photo_%u", (unsigned)id);
  job.hasCsv = csvSaved;
  if (xQueueSend(driveQueue, &job, 0) != pdTRUE) {
    Serial.println("[DRIVE] Queue full - photo saved locally only");
  }

  Serial.printf("[PHOTO] saved #%u as %s (Vib: %u, %s, %u bytes, csv=%s), total %d\n",
                (unsigned)id, job.name, (unsigned)vib, status, (unsigned)len,
                csvSaved ? "yes" : "no", photoCount);
  return photoCount;
}

// ---------------------------- Handlers (port 80) -----------------------------
void handleRoot() {
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  server.sendContent_P(INDEX_HEAD);
#if ROTATE_MODE == 1
  #if ROTATE_DIR >= 0
    server.sendContent_P(CSS_PORTRAIT_CW);
  #else
    server.sendContent_P(CSS_PORTRAIT_CCW);
  #endif
#elif ROTATE_MODE == 2
  server.sendContent_P(CSS_PORTRAIT_NATIVE);
#else
  server.sendContent_P(CSS_LANDSCAPE);
#endif
  server.sendContent_P(INDEX_TAIL);
  server.sendContent("");
}

void handleLed() {
  flashState = !flashState;
  digitalWrite(FLASH_LED_PIN, flashState ? HIGH : LOW);
  server.send(200, "text/plain", flashState ? "LED_ON" : "LED_OFF");
}

void handleSwap() {
  swapBytes = !swapBytes;
  server.send(200, "text/plain", swapBytes ? "SWAP ON" : "SWAP OFF");
}

void handleInfo() {
  char msg[400];
  pollVibUdp();
  String ip =
#if USE_AP_MODE
    WiFi.softAPIP().toString();
#else
    WiFi.localIP().toString();
#endif
  snprintf(msg, sizeof(msg), "IP=%s PID=0x%04X mode=%s swap=%d psram=%d freeHeap=%u frames=%u storage=%s photos=%d vib=%u vibStatus=%s vibAgeMs=%d",
           ip.c_str(), sensorPID, isRgbSensor ? "RGB565->JPEG" : "HW JPEG", (int)swapBytes,
           (int)psramFound(), (unsigned)ESP.getFreeHeap(), (unsigned)latestId,
           store ? (usingSD ? "SD" : "FLASH") : "NONE", photoCount,
           (unsigned)rxVib, rxStatus, rxVibMs ? (int)(millis() - rxVibMs) : -1);
  server.send(200, "text/plain", msg);
}

void handleCapture() {
  uint8_t* buf = NULL; size_t cap = 0, len = 0; uint32_t id = 0;
  if (!getFrame(0, &buf, &cap, &len, &id)) {
    free(buf);
    server.send(503, "text/plain", "No frame yet");
    return;
  }
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send_P(200, "image/jpeg", (const char*)buf, len);
  free(buf);
}

void handleTake() {
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  uint8_t* buf = NULL; size_t cap = 0, len = 0; uint32_t id = 0;
  if (!getFrame(0, &buf, &cap, &len, &id)) {
    free(buf);
    server.send(503, "text/plain", "No camera frame - try again");
    return;
  }
  uint32_t pid = 0;
  uint32_t liveVib = 0;
  char liveStat[20];
  bool fresh = getLiveVib(&liveVib, liveStat, sizeof(liveStat));
  int n = saveNewPhoto(buf, len, &pid, liveVib, liveStat);
  free(buf);
  if (n < 0) { server.send(500, "text/plain", "Save failed"); return; }
  char m[120];
  if (fresh)
    snprintf(m, sizeof(m), "Saved photo #%u (%d/%d) Vib: %u %s - uploading to Drive",
             (unsigned)pid, n, MAX_PHOTOS, (unsigned)liveVib, liveStat);
  else
    snprintf(m, sizeof(m), "Saved photo #%u (%d/%d) - NO vibration data from receiver", (unsigned)pid, n, MAX_PHOTOS);
  server.send(200, "text/plain", m);
}

const char GALLERY_HEAD[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32-CAM Photos</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif}
  body{background:#0b0f19;color:#f1f5f9;padding:16px}
  .top{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px;margin-bottom:16px}
  h1{font-size:1.1rem;color:#38bdf8}
  .top a{color:#fff;background:#3b82f6;padding:8px 12px;border-radius:8px;text-decoration:none;font-size:.85rem;margin-left:6px}
  .grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(180px,1fr));gap:14px}
  figure{background:#151d30;border:1px solid #222f4c;border-radius:10px;overflow:hidden;display:flex;flex-direction:column}
  figure img{width:100%;display:block;background:#000}
  .vib-badge{padding:6px 10px;font-size:.8rem;font-weight:700;display:flex;justify-content:space-between;align-items:center;background:#0f172a;border-bottom:1px solid #222f4c}
  .vib-val{color:#38bdf8}
  .badge-norm{color:#22c55e}
  .badge-mod{color:#eab308}
  .badge-high{color:#ef4444}
  figcaption{padding:8px;font-size:.8rem;color:#94a3b8;display:flex;justify-content:space-between;gap:8px;margin-top:auto}
  figcaption a{color:#38bdf8;text-decoration:none}
  figcaption a.del{color:#f87171}
  .empty{color:#64748b;padding:30px 0;text-align:center}
</style></head><body>
)rawliteral";

void handleGallery() {
  char buf[850];
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  server.sendContent_P(GALLERY_HEAD);

  snprintf(buf, sizeof(buf),
    "<div class='top'><h1>Saved Photos (%d / %d) - %s</h1><div>"
    "<a href='/'>Live</a></div></div>",
    photoCount, MAX_PHOTOS, store ? (usingSD ? "SD card" : "Flash") : "NO STORAGE");
  server.sendContent(buf);

  if (photoCount == 0)
    server.sendContent("<p class='empty'>No photos yet. Capture from TFT receiver or web page.</p>");

  server.sendContent("<div class='grid'>");
  for (int i = photoCount - 1; i >= 0; i--) {
    unsigned id = photoIds[i];
    uint32_t pVib = 0;
    char pStat[20] = "NORMAL";
    readPhotoVib(id, &pVib, pStat, sizeof(pStat));

    const char* badgeClass = "badge-norm";
    if (strcmp(pStat, "HIGH_ALERT") == 0) badgeClass = "badge-high";
    else if (strcmp(pStat, "MODERATE") == 0) badgeClass = "badge-mod";

    snprintf(buf, sizeof(buf),
      "<figure>"
      "<div class='vib-badge'><span class='vib-val'>Vib: %u</span><span class='%s'>%s</span></div>"
      "<a href='/photo?id=%u' target='_blank'><img loading='lazy' src='/photo?id=%u'></a>"
      "<figcaption><span>#%u</span>"
      "<a href='/photo?id=%u' download='photo_%u.jpg'>Download</a>"
      "<a class='del' href='/delete?id=%u' onclick=\"return confirm('Delete photo #%u?')\">Delete</a>"
      "</figcaption></figure>",
      (unsigned)pVib, badgeClass, pStat, id, id, id, id, id, id, id);
    server.sendContent(buf);
  }
  server.sendContent("</div>");

  // Auto-refresh: poll /count every 3 s and reload only when photos change
  snprintf(buf, sizeof(buf),
    "<script>var cur='%d,%u';"
    "setInterval(function(){fetch('/count',{cache:'no-store'}).then(function(r){return r.text();})"
    ".then(function(t){if(t!==cur){location.reload();}}).catch(function(){});},3000);"
    "</script></body></html>",
    photoCount, (unsigned)(photoCount > 0 ? photoIds[photoCount - 1] : 0));
  server.sendContent(buf);
  server.sendContent("");
}

void handleCount() {
  char m[32];
  snprintf(m, sizeof(m), "%d,%u", photoCount, (unsigned)(photoCount > 0 ? photoIds[photoCount - 1] : 0));
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send(200, "text/plain", m);
}

void handlePhoto() {
  if (!store || !server.hasArg("id")) { server.send(404, "text/plain", "Photo not found"); return; }
  uint32_t id = (uint32_t)server.arg("id").toInt();
  if (!photoExists(id)) { server.send(404, "text/plain", "Photo not found"); return; }
  File f = store->open(photoPath(id), FILE_READ);
  if (!f) { server.send(404, "text/plain", "Photo not found"); return; }
  server.sendHeader("Cache-Control", "max-age=86400");
  server.streamFile(f, "image/jpeg");
  f.close();
}

void handleDelete() {
  if (server.hasArg("id")) deletePhotoId((uint32_t)server.arg("id").toInt());
  server.sendHeader("Location", "/gallery");
  server.send(303, "text/plain", "");
}

// ---------------------------- Photo upload from TFT (port 82) ----------------
void sendSimple(WiFiClient& c, int code, const char* body) {
  c.printf("HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %u\r\nConnection: close\r\n\r\n%s",
           code, code == 200 ? "OK" : "ERROR", (unsigned)strlen(body), body);
  c.flush();
}

void handlePhotoUpload(WiFiClient& c) {
  c.setTimeout(4000);
  int contentLen = -1;
  int csvLen = 0;
  uint32_t recVib = 0;
  char recStatus[20] = "NORMAL";
  char imgName[32] = "";

  uint32_t t0 = millis();
  while ((c.connected() || c.available()) && millis() - t0 < 4000) {
    String line = c.readStringUntil('\n');
    line.trim();

    int vIdx = line.indexOf("vibration=");
    if (vIdx >= 0) recVib = (uint32_t)line.substring(vIdx + 10).toInt();

    int sIdx = line.indexOf("status=");
    if (sIdx >= 0) {
      int endPos = line.indexOf(' ', sIdx);
      String s = (endPos > 0) ? line.substring(sIdx + 7, endPos) : line.substring(sIdx + 7);
      s.trim();
      strncpy(recStatus, s.c_str(), sizeof(recStatus) - 1);
      recStatus[sizeof(recStatus) - 1] = 0;
    }
    if (line.startsWith("X-Vibration-Intensity:")) recVib = (uint32_t)line.substring(22).toInt();
    if (line.startsWith("X-Vibration-Status:")) {
      String s = line.substring(19);
      s.trim();
      strncpy(recStatus, s.c_str(), sizeof(recStatus) - 1);
      recStatus[sizeof(recStatus) - 1] = 0;
    }
    if (line.startsWith("X-Csv-Length:")) csvLen = line.substring(13).toInt();
    if (line.startsWith("X-Image-Name:")) {
      String s = line.substring(13);
      s.trim();
      int k = 0;
      for (size_t i = 0; i < s.length() && k < (int)sizeof(imgName) - 1; i++) {
        char ch = s[i];
        if (isalnum((unsigned char)ch) || ch == '_' || ch == '-') imgName[k++] = ch;   // safe file name
      }
      imgName[k] = 0;
    }
    if (line.startsWith("Content-Length:"))       contentLen = line.substring(15).toInt();
    if (line.length() == 0) break;
  }
  if (contentLen <= 0 || contentLen > MAX_PHOTO_BYTES) { sendSimple(c, 400, "BAD_LENGTH"); return; }

  uint8_t* buf = allocPhoto(contentLen);
  if (!buf) { sendSimple(c, 507, "NO_MEMORY"); return; }

  size_t got = 0;
  uint32_t last = millis();
  while (got < (size_t)contentLen && (c.connected() || c.available()) && millis() - last < 4000) {
    int n = c.available();
    if (n > 0) {
      size_t want = contentLen - got;
      if ((size_t)n < want) want = n;
      int r = c.read(buf + got, want);
      if (r > 0) { got += r; last = millis(); }
    } else {
      delay(1);
    }
  }

  if (got != (size_t)contentLen || buf[0] != 0xFF || buf[1] != 0xD8) {
    free(buf);
    sendSimple(c, 400, "BAD_DATA");
    return;
  }

  // The vibration CSV follows the JPEG bytes on the same connection
  uint8_t* csvBuf = NULL;
  if (csvLen > 0 && csvLen <= MAX_CSV_BYTES) {
    csvBuf = allocPhoto(csvLen);
    if (csvBuf) {
      size_t cg = 0;
      uint32_t lc = millis();
      while (cg < (size_t)csvLen && (c.connected() || c.available()) && millis() - lc < 4000) {
        int n = c.available();
        if (n > 0) {
          size_t want = csvLen - cg;
          if ((size_t)n < want) want = n;
          int r = c.read(csvBuf + cg, want);
          if (r > 0) { cg += r; lc = millis(); }
        } else {
          delay(1);
        }
      }
      if (cg != (size_t)csvLen) { free(csvBuf); csvBuf = NULL; csvLen = 0; Serial.println("[CSV] incomplete, skipped"); }
    } else {
      csvLen = 0;
    }
  } else {
    csvLen = 0;
  }

  int n = saveNewPhoto(buf, got, NULL, recVib, recStatus, imgName, csvBuf, (size_t)csvLen);
  free(buf);
  if (csvBuf) free(csvBuf);
  if (n < 0) { sendSimple(c, 500, "SAVE_FAILED"); return; }

  char resp[24];
  snprintf(resp, sizeof(resp), "STORED:%d", n);
  sendSimple(c, 200, resp);
}

// ---------------------------- Stream (port 81) -------------------------------
void handleStream() {
  WiFiClient client = streamServer.client();
  client.setNoDelay(true);
  client.print("HTTP/1.1 200 OK\r\n"
               "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
               "Access-Control-Allow-Origin: *\r\n"
               "Connection: close\r\n\r\n");

  uint8_t* buf = NULL; size_t cap = 0, len = 0; uint32_t id = 0;

  while (client.connected()) {
    if (!getFrame(id, &buf, &cap, &len, &id)) { delay(10); continue; }

    client.printf("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)len);
    size_t sent = client.write(buf, len);
    client.print("\r\n");
    if (sent != len) break;
    delay(1);
  }
  free(buf);
}

void streamTask(void* arg) {
  for (;;) {
    streamServer.handleClient();
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// ---------------------------- Camera init ------------------------------------
camera_config_t baseConfig() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk  = XCLK_GPIO_NUM;
  c.pin_pclk  = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href  = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn  = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.frame_size = FRAMESIZE_QVGA;
  c.grab_mode  = CAMERA_GRAB_WHEN_EMPTY;
  return c;
}

bool initCamera() {
  bool psram = psramFound();
  Serial.println(psram ? "[OK] PSRAM found" : "[WARN] No PSRAM - using small frames");

  camera_config_t c;
#if !FORCE_RGB565
  c = baseConfig();
  c.pixel_format = PIXFORMAT_JPEG;
  c.xclk_freq_hz = XCLK_JPEG_HZ;
  c.jpeg_quality = JPEG_QUALITY_HW;
  c.fb_count     = psram ? 2 : 1;
  c.fb_location  = psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  if (esp_camera_init(&c) == ESP_OK) {
    isRgbSensor = false;
    Serial.println("[OK] Camera ready: hardware JPEG mode");
    return true;
  }
  esp_camera_deinit();
  delay(100);
  Serial.println("[INFO] JPEG not supported by sensor, using RGB565 mode");
#endif

  c = baseConfig();
  c.pixel_format = PIXFORMAT_RGB565;
  c.xclk_freq_hz = XCLK_RGB_HZ;
  c.jpeg_quality = 12;
  c.fb_count     = psram ? 2 : 1;
  c.fb_location  = psram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  if (!psram) c.frame_size = FRAMESIZE_QQVGA;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[ERROR] Camera init failed: 0x%x\n", err);
    return false;
  }
  isRgbSensor = true;
  Serial.println("[OK] Camera ready: RGB565 -> JPEG mode");
  return true;
}

// ---------------------------- Setup / loop -----------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== ESP32-CAM Live Video Streamer v3 ===");
  Serial.printf("[INFO] ROTATE_MODE=%d ROTATE_DIR=%d\n", ROTATE_MODE, ROTATE_DIR);

  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  if (!initCamera()) {
    Serial.println("Check camera ribbon cable and power supply.");
    while (true) delay(1000);
  }

  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    sensorPID = s->id.PID;
    Serial.printf("[INFO] Sensor PID: 0x%04X\n", sensorPID);
  }

  initStorage();

#if USE_AP_MODE
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  Serial.print("[OK] Hotspot: "); Serial.println(AP_SSID);
  Serial.print("     Web page : http://"); Serial.println(WiFi.softAPIP());
#else
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to hotspot");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  WiFi.setSleep(false);
  Serial.print("\n[OK] IP: "); Serial.println(WiFi.localIP());
  Serial.print("     Web page : http://"); Serial.println(WiFi.localIP());
#endif

  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("[OK] mDNS: http://" MDNS_NAME ".local");
  }

  frameMutex = xSemaphoreCreateMutex();
  driveQueue = xQueueCreate(10, sizeof(DriveJob));

  server.on("/",        HTTP_GET, handleRoot);
  server.on("/capture", HTTP_GET, handleCapture);
  server.on("/take",    HTTP_GET, handleTake);
  server.on("/led",     HTTP_GET, handleLed);
  server.on("/swap",    HTTP_GET, handleSwap);
  server.on("/info",    HTTP_GET, handleInfo);
  server.on("/gallery", HTTP_GET, handleGallery);
  server.on("/count",   HTTP_GET, handleCount);
  server.on("/photo",   HTTP_GET, handlePhoto);
  server.on("/delete",  HTTP_GET, handleDelete);
  server.begin();
  photoServer.begin();
  vibUdp.begin(VIB_UDP_PORT);

  streamServer.on("/stream", HTTP_GET, handleStream);
  streamServer.begin();

  lastClientMs = millis();
  xTaskCreatePinnedToCore(cameraTask, "cam",    8192,             NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(streamTask, "stream", 8192,             NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(driveTask,  "drive",  DRIVE_STACK_SIZE, NULL, 1, NULL, 0);

  Serial.println("[OK] Servers started");
}

void loop() {
  server.handleClient();
  pollVibUdp();

  WiFiClient pc = photoServer.available();
  if (pc) {
    handlePhotoUpload(pc);
    pc.stop();
  }
  delay(2);
}


