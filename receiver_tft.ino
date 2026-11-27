/*
  =============================================================================
  RECEIVER v3 (Waveform workflow): ESP32 + SPI TFT + Vibration Sensor (GPIO 22)
  Workflow (matches assignment document):
    STEP 1  Live stream (+ live vibration badge + live mini waveform strip)
    STEP 2  Tap GPIO16 -> frozen photo       (TAP: proceed | HOLD: delete)
    STEP 3  Vibration measurement screen     (TAP: start 10s | HOLD: cancel)
    STEP 4  10 s recording, live waveform, 100 samples x 100 ms
    STEP 5  Review screen                    (TAP: send | HOLD: delete)
    STEP 6A Send photo to ESP32-CAM port 82  | 6B Delete all
  Photo + waveform CSV are sent together to the ESP32-CAM (port 82), which
  uploads image_NNN.jpg and image_NNN_vib.csv to Google Drive.
  =============================================================================
*/

#include <WiFi.h>
#include <ESPmDNS.h>
#include <SPI.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <TJpg_Decoder.h>
#include <WiFiUdp.h>
#include "esp_timer.h"

#define VIB_UDP_PORT        83

// ---------------------------- Settings ---------------------------------------
#define INVERT_DISPLAY      false
#define PHOTO_BTN_PIN       16
#define BOOT_BTN_PIN        0
#define VIBRATION_PIN       22
#define HOLD_TO_DELETE_MS   1200

// 0: Portrait 90 CW | 1: Portrait 90 CCW | 2: Landscape | 3: Landscape 180 | 4: Portrait 240x320
#define DISPLAY_MODE        4

// ---- Vibration tuning ----
#define VIB_WINDOW_MS       100
#define VIB_MIN_GAP_US      150
#define VIB_PEAK_HOLD_MS    3000
#define VIB_RING            1024        // power of 2
#define VIB_THRESH_HIGH     70
#define VIB_THRESH_MOD      20

// ---- Recording ----
#define REC_SAMPLES         2500        // 2500 x 4 ms = 10 s
#define REC_STEP_MS         4
#define REC_PER_100MS       (100 / REC_STEP_MS)                          // samples per 100 ms (25)
#define SAMPLE_FULL         ((REC_STEP_MS * 1000) / VIB_MIN_GAP_US + 1)  // max edges possible in one sample

// ---- Live mini waveform on the stream screen ----
#define WAVE_HIST           80          // 80 samples x 3 px = 240 px
#define MINI_H              36

const char* WIFI_SSID = "Grapes";
const char* WIFI_PASS = "disease identification";

const char* CAM_MDNS  = "espcam";
const char* CAM_IP_OVERRIDE = "";
IPAddress   camIP;

const int   STREAM_PORT = 81;
const int   UPLOAD_PORT = 82;
const char* CAM_PATH    = "/stream";

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

const size_t MAX_JPG_SIZE = 50000;
uint8_t* jpgBuffer = nullptr;
size_t   photoLen  = 0;

uint8_t  colorMode = 0;
bool     swapOn = true;
bool     rbSwapOn = false;
uint32_t frameCount = 0, lastFpsTime = 0, currentFps = 0;
static uint16_t rot_bitmap[256];

// ------------------------- Vibration Sensor Logic ---------------------------
volatile uint32_t vibTs[VIB_RING];
volatile uint16_t vibHead = 0;
volatile uint32_t vibTotal = 0;
volatile uint32_t lastEdgeUs = 0;

volatile uint32_t currentVibIntensity = 0;   // edges in last 100 ms (sliding)
volatile uint32_t peakVibIntensity    = 0;
volatile uint32_t peakAtMs            = 0;

// Rolling history of non-overlapping 100 ms buckets (for live mini waveform)
volatile uint8_t  waveHist[WAVE_HIST];
volatile uint8_t  waveHead = 0;

// Recorded data (Step 4)
uint8_t  samples[REC_SAMPLES];
volatile uint32_t recPeak = 0;               // peak of the 100 ms sliding window (same as live badge)
uint32_t recPeak4 = 0, recAvg = 0, recEvents = 0; // recPeak4 = max edges in one 4 ms sample
bool     haveRecording = false;

// Image counter (persistent)
uint32_t imageCounter = 1;

void IRAM_ATTR vibISR() {
  uint32_t t = (uint32_t)esp_timer_get_time();
  if ((uint32_t)(t - lastEdgeUs) < VIB_MIN_GAP_US) return;
  lastEdgeUs = t;
  vibTs[vibHead] = t;
  vibHead = (vibHead + 1) & (VIB_RING - 1);
  vibTotal++;
}

void vibTask(void* arg) {
  uint32_t lastBucketMs = millis();
  uint32_t lastBucketTotal = vibTotal;
  for (;;) {
    uint32_t nowUs = (uint32_t)esp_timer_get_time();
    uint32_t nowMs = millis();
    uint16_t head  = vibHead;
    uint32_t total = vibTotal;

    uint32_t avail = (total < VIB_RING) ? total : VIB_RING;
    uint32_t cnt = 0;
    for (uint32_t k = 1; k <= avail; k++) {
      uint32_t ts = vibTs[(head - k) & (VIB_RING - 1)];
      if ((uint32_t)(nowUs - ts) > (uint32_t)VIB_WINDOW_MS * 1000UL) break;
      cnt++;
    }
    currentVibIntensity = cnt;

    // peak hold
    if (cnt > peakVibIntensity) { peakVibIntensity = cnt; peakAtMs = nowMs; }
    else if (nowMs - peakAtMs > VIB_PEAK_HOLD_MS) { peakVibIntensity = cnt; peakAtMs = nowMs; }

    // 100 ms bucket history for live waveform
    if (nowMs - lastBucketMs >= 100) {
      uint32_t d = total - lastBucketTotal;
      waveHist[waveHead] = (d > 255) ? 255 : (uint8_t)d;
      waveHead = (waveHead + 1) % WAVE_HIST;
      lastBucketMs = nowMs;
      lastBucketTotal = total;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

const char* getVibStatus(unsigned long val) {
  if (val > VIB_THRESH_HIGH) return "HIGH_ALERT";
  if (val > VIB_THRESH_MOD)  return "MODERATE";
  return "NORMAL";
}

uint16_t getVibColor(unsigned long val) {
  if (val > VIB_THRESH_HIGH) return TFT_RED;
  if (val > VIB_THRESH_MOD)  return TFT_YELLOW;
  return TFT_GREEN;
}

// Live vibration to ESP32-CAM (for photos taken from the web page)
void vibSendTask(void* arg) {
  WiFiUDP udp;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED && (uint32_t)camIP != 0) {
      uint32_t pk = peakVibIntensity;
      udp.beginPacket(camIP, VIB_UDP_PORT);
      udp.printf("%u,%s", (unsigned)pk, getVibStatus(pk));
      udp.endPacket();
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ---------------------------- Buttons ----------------------------------------
struct Btn {
  uint8_t pin;
  bool last;
  uint32_t t;

  bool readClick() {
    bool now = digitalRead(pin);
    bool clicked = false;
    if (last == HIGH && now == LOW && millis() - t > 250) {
      clicked = true;
      t = millis();
    }
    last = now;
    if (clicked) {
      uint32_t w = millis();
      while (digitalRead(pin) == LOW && millis() - w < 1000) delay(5);
      last = HIGH;
    }
    return clicked;
  }
};

Btn photoBtn = { PHOTO_BTN_PIN, HIGH, 0 };
Btn bootBtn  = { BOOT_BTN_PIN,  HIGH, 0 };

bool btnClicked(struct Btn& b) { return b.readClick(); }

// Blocks until the photo button is pressed.
// Returns 1 = short tap, 2 = hold (>= 1.2 s).
int waitTapOrHold(const char* holdMsg, uint16_t holdCol) {
  while (digitalRead(PHOTO_BTN_PIN) == LOW) delay(10);   // wait for release first
  delay(100);
  for (;;) {
    if (digitalRead(PHOTO_BTN_PIN) == LOW) {
      delay(30);
      if (digitalRead(PHOTO_BTN_PIN) == LOW) {
        uint32_t t0 = millis();
        bool warned = false;
        while (digitalRead(PHOTO_BTN_PIN) == LOW) {
          uint32_t e = millis() - t0;
          if (e >= HOLD_TO_DELETE_MS) {
            while (digitalRead(PHOTO_BTN_PIN) == LOW) delay(10);
            delay(100);
            return 2;
          }
          if (e >= 500 && !warned) { banner(holdMsg, holdCol); warned = true; }
          delay(10);
        }
        delay(100);
        return 1;
      }
    }
    delay(10);
  }
}

// ---------------------------- Colour mode ------------------------------------
void applyMode() {
  swapOn   = (colorMode == 0 || colorMode == 2);
  rbSwapOn = (colorMode >= 2);
  tft.setSwapBytes(swapOn);
}

void cycleMode() {
  colorMode = (colorMode + 1) % 4;
  applyMode();
  prefs.putUChar("mode", colorMode);
}

static inline uint16_t rbSwap(uint16_t v) {
  return ((v & 0x1F) << 11) | (v & 0x07E0) | (v >> 11);
}

// ---------------------------- JPEG block callback ----------------------------
bool tft_output(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t* bitmap) {
  if (rbSwapOn) {
    for (int i = 0; i < w * h; i++) bitmap[i] = rbSwap(bitmap[i]);
  }
#if (DISPLAY_MODE == 0)
  for (int r = 0; r < h; r++)
    for (int c = 0; c < w; c++)
      rot_bitmap[c * h + ((h - 1) - r)] = bitmap[r * w + c];
  tft.pushImage(240 - y - h, x, h, w, rot_bitmap);
  return 1;
#elif (DISPLAY_MODE == 1)
  for (int r = 0; r < h; r++)
    for (int c = 0; c < w; c++)
      rot_bitmap[((w - 1) - c) * h + r] = bitmap[r * w + c];
  tft.pushImage(y, 320 - x - w, h, w, rot_bitmap);
  return 1;
#else
  if (y >= tft.height()) return 0;
  tft.pushImage(x, y, w, h, bitmap);
  return 1;
#endif
}

// ---------------------------- Screen helpers ---------------------------------
void showStatus(const char* title, const char* msg, uint16_t color) {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, tft.width(), 30, TFT_NAVY);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.drawCentreString(title, tft.width() / 2, 7, 2);
  tft.setTextColor(color, TFT_BLACK);
  tft.drawCentreString(msg, tft.width() / 2, tft.height() / 2 - 10, 2);
}

void banner(const char* msg, uint16_t color) {
  int h = 22;
  tft.fillRect(0, tft.height() - h, tft.width(), h, TFT_BLACK);
  tft.setTextColor(color, TFT_BLACK);
  tft.drawCentreString(msg, tft.width() / 2, tft.height() - h + 3, 2);
}

void drawTitle(const char* t) {
  int W = tft.width();
  tft.fillRect(0, 0, W, 30, TFT_NAVY);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.drawCentreString(t, W / 2, 7, 2);
}

void drawBadge() {
  tft.fillRect(4, 4, 115, 16, TFT_BLACK);
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.drawString(String(currentFps) + " FPS | V:" + String((unsigned long)currentVibIntensity), 6, 6, 2);
}

// Real-time waveform strip drawn over the bottom of the live video
void drawMiniWave() {
  int W = tft.width(), H = tft.height();
  int y0 = H - MINI_H;
  tft.fillRect(0, y0, W, MINI_H, TFT_BLACK);
  uint8_t head = waveHead;
  for (int i = 0; i < WAVE_HIST; i++) {
    uint8_t v = waveHist[(head + i) % WAVE_HIST];
    int h = map(constrain((int)v, 0, 100), 0, 100, 0, MINI_H - 2);
    if (h < 1 && v > 0) h = 1;
    if (h > 0) tft.fillRect(i * 3, y0 + MINI_H - 1 - h, 2, h, getVibColor(v));
  }
}

// ---- Waveform graph (shared by recording + review) ----
// 200 px wide: each pixel column shows the max of ~12.5 samples (4 ms each)
#define GX 20
#define GW 200
int gY = 110, gH = 160;

void drawGraphFrame(int gy, int gh) {
  gY = gy; gH = gh;
  tft.fillRect(GX - 2, gY - 2, GW + 4, gH + 4, TFT_BLACK);
  tft.drawRect(GX - 1, gY - 1, GW + 2, gH + 2, TFT_WHITE);
  int full = SAMPLE_FULL * REC_PER_100MS;          // full scale in "per 100 ms" units
  int yMod  = gY + gH - map(VIB_THRESH_MOD,  0, full, 0, gH);
  int yHigh = gY + gH - map(VIB_THRESH_HIGH, 0, full, 0, gH);
  for (int x = GX; x < GX + GW; x += 6) {
    tft.drawFastHLine(x, yMod,  3, TFT_DARKGREY);
    tft.drawFastHLine(x, yHigh, 3, TFT_DARKGREY);
  }
}

// v = edges counted in one 4 ms sample
void drawGraphCol(int col, uint8_t v) {
  int h = map(constrain((int)v, 0, SAMPLE_FULL), 0, SAMPLE_FULL, 0, gH);
  if (h < 1 && v > 0) h = 1;
  if (h > 0) tft.drawFastVLine(GX + col, gY + gH - h, h, getVibColor((unsigned long)v * REC_PER_100MS));
}

// ---------------------------- Colour test screen -----------------------------
void drawColorBars() {
  struct Bar { uint16_t c; const char* name; };
  const Bar bars[] = {
    { 0xF800, "RED" }, { 0x07E0, "GREEN" }, { 0x001F, "BLUE" },
    { 0xFFE0, "YELLOW" }, { 0x8410, "GRAY" }, { 0xFFFF, "WHITE" }
  };
  static uint16_t line[320];
  int W = tft.width(), H = tft.height();
  const int top = 36, labelW = 70;
  int barH = (H - top) / 6;
  int bw = W - labelW;

  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, W, top, TFT_NAVY);
  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.drawString("COLOUR TEST   M" + String(colorMode + 1), 6, 3, 2);
  tft.drawString("BOOT btn = next mode", 6, 19, 2);

  for (int b = 0; b < 6; b++) {
    int y0 = top + b * barH;
    uint16_t col = rbSwapOn ? rbSwap(bars[b].c) : bars[b].c;
    for (int i = 0; i < bw; i++) line[i] = col;
    for (int yy = 0; yy < barH; yy++) tft.pushImage(labelW, y0 + yy, bw, 1, line);
    tft.fillRect(0, y0, labelW, barH, TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(bars[b].name, 4, y0 + barH / 2 - 8, 2);
  }
}

void colorTest() {
  drawColorBars();
  uint32_t until = millis() + 4000;
  while (millis() < until) {
    if (btnClicked(bootBtn)) {
      cycleMode();
      drawColorBars();
      until = millis() + 4000;
    }
    delay(10);
  }
}

// ---------------------------- Find camera ------------------------------------
bool resolveCam() {
  if (strlen(CAM_IP_OVERRIDE)) return camIP.fromString(CAM_IP_OVERRIDE);
  IPAddress ip = MDNS.queryHost(CAM_MDNS, 3000);
  if ((uint32_t)ip == 0) return false;
  camIP = ip;
  return true;
}

// ----------------- Upload Photo + Vibration to ESP32-CAM ---------------------
int uploadPhotoAndVibration(unsigned long vibVal, const char* statusStr,
                            const String& imgName, const String& csv) {
  if ((uint32_t)camIP == 0 && !resolveCam()) return -1;

  WiFiClient up;
  if (!up.connect(camIP, UPLOAD_PORT, 4000)) return -1;
  up.setTimeout(6000);

  up.printf("POST /upload?vibration=%lu&status=%s HTTP/1.1\r\n"
            "Host: %s\r\n"
            "Content-Type: image/jpeg\r\n"
            "Content-Length: %u\r\n"
            "X-Vibration-Intensity: %lu\r\n"
            "X-Vibration-Status: %s\r\n"
            "X-Image-Name: %s\r\n"
            "X-Csv-Length: %u\r\n"
            "Connection: close\r\n\r\n",
            vibVal, statusStr,
            camIP.toString().c_str(),
            (unsigned)photoLen,
            vibVal, statusStr,
            imgName.c_str(),
            (unsigned)csv.length());

  size_t sent = 0;
  while (sent < photoLen) {
    size_t chunk = photoLen - sent;
    if (chunk > 1024) chunk = 1024;
    size_t w = up.write(jpgBuffer + sent, chunk);
    if (w == 0) { up.stop(); return -2; }
    sent += w;
  }

  // CSV bytes follow the JPEG bytes on the same connection
  const uint8_t* cb = (const uint8_t*)csv.c_str();
  size_t csent = 0, clen = csv.length();
  while (csent < clen) {
    size_t chunk = clen - csent;
    if (chunk > 1024) chunk = 1024;
    size_t w = up.write(cb + csent, chunk);
    if (w == 0) { up.stop(); return -2; }
    csent += w;
  }

  String resp;
  uint32_t t0 = millis();
  while (millis() - t0 < 5000 && (up.connected() || up.available())) {
    if (up.available()) {
      resp += (char)up.read();
      if (resp.length() > 300) break;
    } else {
      delay(2);
    }
  }
  up.stop();

  int p = resp.indexOf("STORED:");
  if (p < 0) return 1;
  return resp.substring(p + 7).toInt();
}

// ------------------------ Waveform CSV (per document) ------------------------
String buildFileBase() {
  char b[64];
  snprintf(b, sizeof(b), "image_%03u", (unsigned)imageCounter);
  return String(b);
}

String buildWaveformCsv() {
  String s;
  s.reserve(32000);
  s += "peak_100ms,"   + String(recPeak) + "\n";       // sliding 100 ms window (matches thresholds)
  s += "peak_4ms,"     + String(recPeak4) + "\n";
  s += "avg_100ms,"    + String(recAvg) + "\n";
  s += "total_events," + String(recEvents) + "\n";
  s += "status,"       + String(getVibStatus(recPeak)) + "\n";
  s += "duration_ms,"  + String(REC_SAMPLES * REC_STEP_MS) + "\n";
  s += "sample_ms,"    + String(REC_STEP_MS) + "\n";
  s += "\n";
  s += "time_ms,intensity\n";                           // intensity = edges counted in that 4 ms
  char row[20];
  for (int i = 0; i < REC_SAMPLES; i++) {
    snprintf(row, sizeof(row), "%u,%u\n", (unsigned)(i * REC_STEP_MS), (unsigned)samples[i]);
    s += row;
  }
  return s;
}

// --------------------------- STEP 4: Recording -------------------------------
// Sampling runs in its own task so TFT drawing can never delay a 4 ms sample.
volatile int  recIdx = 0;
volatile bool recRunning = false;

void recTask(void* arg) {
  TickType_t period = pdMS_TO_TICKS(REC_STEP_MS);
  if (period < 1) period = 1;
  TickType_t last = xTaskGetTickCount();
  uint32_t prev = vibTotal;
  for (int i = 0; i < REC_SAMPLES; i++) {
    vTaskDelayUntil(&last, period);
    uint32_t cur = vibTotal;
    uint32_t d = cur - prev;
    prev = cur;
    samples[i] = (d > 255) ? 255 : (uint8_t)d;
    uint32_t cv = currentVibIntensity;
    if (cv > recPeak) recPeak = cv;
    recIdx = i + 1;
  }
  recRunning = false;
  vTaskDelete(NULL);
}

void recordVibration() {
  tft.fillScreen(TFT_BLACK);
  drawTitle("RECORDING VIBRATION...");
  drawGraphFrame(115, 165);
  banner("RECORDING - DO NOT TOUCH", TFT_CYAN);

  memset(samples, 0, sizeof(samples));
  static uint8_t colMax[GW];
  memset(colMax, 0, sizeof(colMax));
  recPeak = 0; recPeak4 = 0; recEvents = 0;
  recIdx = 0;
  recRunning = true;

  uint32_t startMs = millis();
  xTaskCreatePinnedToCore(recTask, "rec", 3072, NULL, 3, NULL, 0);

  int drawn = 0;
  uint32_t lastTxt = 0;
  const int32_t totalMs = (int32_t)REC_SAMPLES * REC_STEP_MS;

  while (recRunning || drawn < recIdx) {
    int idx = recIdx;
    while (drawn < idx) {                       // graph fills left -> right
      uint8_t v = samples[drawn];
      int col = (int)((int32_t)drawn * GW / REC_SAMPLES);
      if (v > colMax[col]) { colMax[col] = v; drawGraphCol(col, v); }
      drawn++;
    }
    if (millis() - lastTxt >= 100) {            // live text refresh
      lastTxt = millis();
      int32_t left = totalMs - (int32_t)(millis() - startMs);
      if (left < 0) left = 0;
      uint32_t live = currentVibIntensity;
      uint32_t pk = recPeak;
      tft.setTextColor(TFT_CYAN, TFT_BLACK);
      tft.drawString("Time left: " + String(left / 1000.0, 1) + " s   ", 10, 40, 2);
      tft.setTextColor(getVibColor(live), TFT_BLACK);
      tft.drawString("Current: " + String(live) + "    ", 10, 62, 2);
      tft.setTextColor(getVibColor(pk), TFT_BLACK);
      tft.drawString("Peak: " + String(pk) + "    ", 10, 84, 2);
    }
    delay(2);
  }

  uint32_t sum = 0;
  for (int i = 0; i < REC_SAMPLES; i++) {
    sum += samples[i];
    if (samples[i] > recPeak4) recPeak4 = samples[i];
  }
  recEvents = sum;
  recAvg = (sum * REC_PER_100MS) / REC_SAMPLES;      // average edges per 100 ms
  haveRecording = true;
  Serial.printf("[REC] done peak100=%u peak4=%u avg100=%u events=%u\n",
                (unsigned)recPeak, (unsigned)recPeak4, (unsigned)recAvg, (unsigned)recEvents);
}

// --------------------------- STEP 3 / STEP 5 screens -------------------------
void drawMeasureScreen() {
  int W = tft.width();
  tft.fillScreen(TFT_BLACK);
  drawTitle("VIBRATION MEASUREMENT");
  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.drawCentreString("Photo captured", W / 2, 70, 2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString(String(photoLen / 1024.0, 1) + " KB", W / 2, 95, 4);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawCentreString("Next: record 10 s", W / 2, 150, 2);
  tft.drawCentreString("of vibration data", W / 2, 172, 2);
  tft.setTextColor(TFT_SILVER, TFT_BLACK);
  tft.drawCentreString("TAP: Start 10s Recording", W / 2, 230, 2);
  tft.drawCentreString("HOLD: Cancel and Delete", W / 2, 252, 2);
  banner("TAP: RECORD | HOLD: CANCEL", TFT_YELLOW);
}

void drawReviewScreen() {
  int W = tft.width();
  uint16_t col = getVibColor(recPeak);
  tft.fillScreen(TFT_BLACK);
  drawTitle("CAPTURE COMPLETE");
  drawGraphFrame(40, 140);
  for (int col = 0; col < GW; col++) {
    int i0 = (int)((int32_t)col * REC_SAMPLES / GW);
    int i1 = (int)((int32_t)(col + 1) * REC_SAMPLES / GW);
    uint8_t m = 0;
    for (int i = i0; i < i1 && i < REC_SAMPLES; i++) if (samples[i] > m) m = samples[i];
    drawGraphCol(col, m);
  }

  tft.setTextColor(col, TFT_BLACK);
  tft.drawString("Peak: " + String(recPeak) + "  " + getVibStatus(recPeak), 10, 198, 2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Avg: " + String(recAvg) + " / 100ms", 10, 220, 2);
  tft.drawString("Total events: " + String(recEvents), 10, 242, 2);
  tft.setTextColor(TFT_SILVER, TFT_BLACK);
  tft.drawString("Next file: image_" + String(imageCounter), 10, 264, 2);
  banner("TAP: SEND | HOLD: DELETE", TFT_YELLOW);
}

// --------------------------- Whole STEP 2 -> STEP 6 flow ---------------------
void freezeAndSend() {
  // ===== STEP 2: frozen photo =====
  TJpgDec.drawJpg(0, 0, jpgBuffer, photoLen);
  banner("TAP: PROCEED | HOLD: DELETE", TFT_YELLOW);
  if (waitTapOrHold("HOLD TO DELETE...", TFT_ORANGE) == 2) {
    banner("PHOTO DELETED", TFT_RED);
    photoLen = 0; delay(800); return;
  }

  // ===== STEP 3: vibration measurement screen =====
  drawMeasureScreen();
  if (waitTapOrHold("HOLD TO CANCEL...", TFT_ORANGE) == 2) {
    banner("CANCELLED", TFT_RED);
    photoLen = 0; delay(800); return;
  }

  // ===== STEP 4: 10 s recording (cannot be interrupted) =====
  recordVibration();

  // ===== STEP 5: review =====
  drawReviewScreen();
  for (;;) {
    int act = waitTapOrHold("HOLD TO DELETE...", TFT_ORANGE);

    if (act == 2) {
      // ===== STEP 6B: delete all, counter NOT incremented =====
      photoLen = 0;
      memset(samples, 0, sizeof(samples));
      haveRecording = false;
      banner("DELETED", TFT_RED);
      delay(1000);
      return;
    }

    // ===== STEP 6A: send =====
    banner("SENDING...", TFT_CYAN);
    String base = buildFileBase();                 // image_001  -> image_001.jpg + image_001_vib.csv
    String csv  = buildWaveformCsv();
    Serial.println("[SEND] " + base + ".jpg  +  " + base + "_vib.csv");
    Serial.printf("[SEND] csv %u bytes\n", (unsigned)csv.length());

    int n = uploadPhotoAndVibration(recPeak, getVibStatus(recPeak), base, csv);
    if (n > 0) {
      imageCounter++;
      prefs.putUInt("imgcnt", imageCounter);       // never resets on reboot
      banner("SENT TO DRIVE", TFT_GREEN);
      photoLen = 0;
      haveRecording = false;
      delay(1500);
      return;
    }
    banner("UPLOAD FAILED - TAP RETRY", TFT_RED);
    delay(1200);
    banner("TAP: SEND | HOLD: DELETE", TFT_YELLOW);
  }
}

// ---------------------------- Stream reading ---------------------------------
bool readLine(WiFiClient& c, String& out, uint32_t timeoutMs) {
  out = "";
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (c.available()) {
      char ch = c.read();
      if (ch == '\r') continue;
      if (ch == '\n') return true;
      if (out.length() < 200) out += ch;
      t0 = millis();
    } else {
      if (!c.connected()) return false;
      delay(1);
    }
  }
  return false;
}

// STEP 1: live stream. Returns true when photo button tapped.
bool playStream(WiFiClient& client) {
  client.setTimeout(3000);
  frameCount = 0;
  lastFpsTime = millis();
  String line;

  while (client.connected()) {
    int contentLen = -1;
    while (true) {
      if (!readLine(client, line, 4000)) return false;
      if (line.startsWith("Content-Length:")) contentLen = line.substring(15).toInt();
      if (line.length() == 0 && contentLen > 0) break;
    }

    if (contentLen > (int)MAX_JPG_SIZE) {
      int left = contentLen;
      while (left > 0 && client.connected()) {
        if (client.available()) { client.read(); left--; }
        else delay(1);
      }
      continue;
    }

    size_t got = client.readBytes(jpgBuffer, contentLen);
    if ((int)got != contentLen) return false;
    photoLen = got;

    TJpgDec.drawJpg(0, 0, jpgBuffer, got);

    frameCount++;
    uint32_t now = millis();
    if (now - lastFpsTime >= 1000) {
      currentFps = frameCount;
      frameCount = 0;
      lastFpsTime = now;
    }
    drawBadge();
    drawMiniWave();            // real-time vibration waveform

    if (btnClicked(bootBtn)) cycleMode();
    if (btnClicked(photoBtn)) return true;   // STEP 2 trigger
  }
  return false;
}

// ---------------------------- Setup / Loop -----------------------------------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== ESP32 Receiver v3 (waveform workflow) ===");

  pinMode(PHOTO_BTN_PIN, INPUT_PULLUP);
  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);

  pinMode(VIBRATION_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(VIBRATION_PIN), vibISR, CHANGE);
  xTaskCreatePinnedToCore(vibTask, "vib", 3072, NULL, 2, NULL, 0);

  prefs.begin("tftcam", false);
  colorMode = prefs.getUChar("mode", 0) % 4;
  imageCounter = prefs.getUInt("imgcnt", 1);

  jpgBuffer = (uint8_t*)malloc(MAX_JPG_SIZE);
  if (!jpgBuffer) {
    Serial.println("[ERROR] JPEG malloc failed");
    while (1) delay(1000);
  }

  tft.init();
  tft.invertDisplay(INVERT_DISPLAY);
#if (DISPLAY_MODE == 0 || DISPLAY_MODE == 1 || DISPLAY_MODE == 4)
  tft.setRotation(0);
  Serial.printf("TFT size: %d x %d\n", tft.width(), tft.height());

#elif (DISPLAY_MODE == 2)
  tft.setRotation(1);
  Serial.printf("TFT size: %d x %d\n", tft.width(), tft.height());

#else
  tft.setRotation(3);
  Serial.printf("TFT size: %d x %d\n", tft.width(), tft.height());
#endif
  tft.fillScreen(TFT_BLACK);
  Serial.printf("TFT size: %d x %d\n", tft.width(), tft.height());

  applyMode();


  TJpgDec.setJpgScale(1);
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(tft_output);

  colorTest();

  showStatus("ESP32 CAM VIEWER", "Connecting to Wi-Fi...", TFT_YELLOW);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    if (++attempts > 40) {
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      attempts = 0;
    }
  }

  Serial.println("\n[OK] Connected!");
  Serial.print("  Receiver IP: "); Serial.println(WiFi.localIP());

  xTaskCreatePinnedToCore(vibSendTask, "vibsend", 4096, NULL, 1, NULL, 0);

  MDNS.begin("espcam-tft");
  showStatus("ESP32 CAM VIEWER", "Finding camera...", TFT_GREEN);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    showStatus("CONNECTION LOST", "Reconnecting to Wi-Fi...", TFT_RED);
    WiFi.reconnect();
    delay(1000);
    return;
  }

  if ((uint32_t)camIP == 0 && !resolveCam()) {
    showStatus("FINDING CAMERA", "Looking for espcam.local...", TFT_ORANGE);
    delay(1000);
    return;
  }

  WiFiClient client;
  if (!client.connect(camIP, STREAM_PORT)) {
    showStatus("STREAM OFFLINE", "Waiting for ESP32-CAM...", TFT_ORANGE);
    camIP = IPAddress(0, 0, 0, 0);
    delay(1000);
    return;
  }

  client.printf("GET %s HTTP/1.1\r\nHost: %s\r\nConnection: keep-alive\r\n\r\n",
                CAM_PATH, camIP.toString().c_str());

  bool capture = playStream(client);
  client.stop();

  if (capture) {
    freezeAndSend();
  } else {
    delay(500);
  }
}