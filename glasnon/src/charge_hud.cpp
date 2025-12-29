#include "charge_hud.h"

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Adafruit_INA260.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeSans12pt7b.h>
#include <Wire.h>
#include <SPI.h>
#include <math.h>
#include "logo.h"
#include "i2c_utils.h"

namespace ChargeHud {

// ====== Piny TFT dla TS-ESP32-S3 (1.14" 240x135) ===========
constexpr int TFT_SCLK = 36;
constexpr int TFT_MOSI = 35;
constexpr int TFT_CS   = 7;
constexpr int TFT_DC   = 39;
constexpr int TFT_RST  = 40;
constexpr int TFT_BL   = 45;
constexpr int TFT_PWR  = 21;

// UWAGA: I2C używa globalnych PIN_I2C_SDA/PIN_I2C_SCL z vapglass.ino

// Rotacja TFT (0..3) – dopasuj do orientacji obudowy
constexpr uint8_t TFT_ROTATION = 3; // 180° obrót (1->3)

// ====== Parametry baterii / ładowania ======================
constexpr float BAT_CAPACITY_mAh              = 5000.0f;  // zmień pod realną celę
constexpr float MIN_EFFECTIVE_CHARGE_POWER_W  = 0.5f;     // poniżej = N/A

// ====== Kolory / styl ======================================
constexpr uint16_t C_BG        = ST77XX_BLACK;
constexpr uint16_t C_FRM       = 0x2945;
constexpr uint16_t C_TXT       = 0xFFFF;
constexpr uint16_t C_PULL_OFF  = 0x07E0; // zielony
constexpr uint16_t C_PULL_ON   = 0xF800; // czerwony
// Barwy zbliżone do logo Arduino (turkus)
constexpr uint16_t C_USB_PC       = 0x063A; // jaśniejszy turkus (#00C8D7)
constexpr uint16_t C_USB_PC_DARK  = 0x036D; // ciemniejszy odcień (#006D71)
constexpr uint16_t C_USB_CHG      = 0xFFE0; // żółty
constexpr uint16_t C_USB_CHG_GLOW = 0xFD20; // ciemniejszy złoty

struct ColorStop {
  float pct;
  uint8_t r;
  uint8_t g;
  uint8_t b;
};

constexpr ColorStop COLOR_STOPS[] = {
  {  0.0f, 168,   0,   0},
  { 10.0f, 255,   0,   0},
  { 30.0f, 255, 120,   0},
  { 50.0f, 255, 220,   0},
  { 70.0f, 120, 255,   0},
  { 85.0f,   0, 210,   0},
  {100.0f,   0, 160, 100}
};

static uint16_t rgbTo565(uint8_t r, uint8_t g, uint8_t b){
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

static uint16_t batteryColor(float pct){
  float c = constrain(pct, 0.0f, 100.0f);
  if (c <= COLOR_STOPS[0].pct){
    const auto &s = COLOR_STOPS[0];
    return rgbTo565(s.r, s.g, s.b);
  }
  constexpr size_t COUNT = sizeof(COLOR_STOPS)/sizeof(COLOR_STOPS[0]);
  for (size_t i = 0; i + 1 < COUNT; ++i){
    const auto &a = COLOR_STOPS[i];
    const auto &b = COLOR_STOPS[i+1];
    if (c <= b.pct){
      float span = b.pct - a.pct;
      float t = (span > 0.0001f) ? ((c - a.pct) / span) : 0.0f;
      uint8_t r  = (uint8_t)roundf(a.r + t * (b.r - a.r));
      uint8_t g  = (uint8_t)roundf(a.g + t * (b.g - a.g));
      uint8_t bl = (uint8_t)roundf(a.b + t * (b.b - a.b));
      return rgbTo565(r, g, bl);
    }
  }
  const auto &last = COLOR_STOPS[COUNT-1];
  return rgbTo565(last.r, last.g, last.b);
}

// ====== TFT i INA260 =======================================
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);
Adafruit_INA260  ina260;
bool inaPresentFlag = false;
bool hudReady = false;
static bool hudFlipped = false;
static float lastInaCurrentA = NAN;
static float lastInaPowerW   = NAN;
static bool  lastInaValid    = false;
static float hudBatteryCycles = 0.0f;
static uint32_t lastInaRetryMs = 0;

static GFXcanvas16 hudCanvas(240, 135); // pełny bufor ekranu (240x135)
static bool hudNeedsRedraw = false;

// ====== Layout bands (inside frame) ========================
constexpr int CONTENT_PAD      = 4;   // zostaw ramkę w spokoju
constexpr int TOP_TEXT_CLEAR_W = 112; // obszar na duży %
constexpr int TOP_TEXT_CLEAR_H = 24;
constexpr int MID_BAND_Y       = 38;
constexpr int MID_BAND_H       = 40;
constexpr int BOTTOM_BAND_Y    = 86;  // tuż pod linią podziału (85)

// ====== Layout helpers =====================================
static void drawFrame();
static void drawTop(GFXcanvas16 &gfx, float pct, bool pull, float voltage);
static void drawVoltage(GFXcanvas16 &gfx, float v, float tempOrTtf, bool pull, float pct, bool charging);
static void drawBottom(GFXcanvas16 &gfx, float current_A, float power_W, int32_t t1_sec,
                       bool charging, bool full, float readyTargetPct, float socPct,
                       int sessionsLeft, float avgSessionDuration_s, int pullElapsedSec, float ttnsiSec);
static void drawBatteryIcon(int x, int y, int w, int h, float pct);
static void drawBatteryIconCanvas(GFXcanvas16 &gfx, int x, int y, int w, int h, float pct);
static void drawUsbIndicator(GFXcanvas16 &gfx, UsbIndicator usb);
static void drawSessionsInfo(GFXcanvas16 &gfx, int sessionsDone);
static int32_t estimateSecondsToFirstSession(float socPct, float power_W, float targetSocPct);
static void renderChargeHud(float socPct, float voltage, bool charging,
                            bool full, float current_A, float power_W,
                            int32_t t1_sec, float ttfSec, bool pull,
                            float readyTargetPct, UsbIndicator usb,
                            int sessionsLeft, float avgSessionDuration_s,
                            int sessionsDone, int pullElapsedSec, float tempC, float ttnsiSec);
static void applyRotation();
static void drawBootSplash();
static void drawLogo(GFXcanvas16 &gfx, bool rotate90 = true);
static bool initIna260();

// ===========================================================
static bool initIna260() {
  if (!ina260.begin(INA260_I2CADDR_DEFAULT, &Wire)) {
    i2cRecoverBus();
    if (!ina260.begin(INA260_I2CADDR_DEFAULT, &Wire)) {
      lastInaValid = false;
      return false;
    }
  }
  // Delikatne uśrednianie po stronie układu, żeby wyświetlane A/W były stabilniejsze
  ina260.setAveragingCount(INA260_COUNT_16);
  ina260.setCurrentConversionTime(INA260_TIME_1_1_ms);
  ina260.setVoltageConversionTime(INA260_TIME_1_1_ms);
  lastInaValid = false;
  return true;
}

// ===========================================================
bool init() {
  // Zasilanie TFT + podświetlenie
  pinMode(TFT_PWR, OUTPUT);
  digitalWrite(TFT_PWR, HIGH);
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW); // start z wygaszonym BL, włączymy po narysowaniu pierwszej klatki

  // I2C (korzystamy z globalnego Wire skonfigurowanego w .ino)
  // INA260 (opcjonalnie)
  inaPresentFlag = initIna260();

  // SPI + TFT
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, TFT_CS);
  tft.init(135, 240);          // 1.14" 240x135
  tft.setRotation(TFT_ROTATION);
  tft.setTextWrap(false);
  tft.fillScreen(C_BG);
  drawBootSplash();            // rysuj splash do bufora + wyślij, ale bez BL
  digitalWrite(TFT_BL, HIGH);  // dopiero teraz podświetlenie – ekran już gotowy

  hudReady = true;
  hudNeedsRedraw = true;
  return true;
}

bool inaPresent() {
  return inaPresentFlag;
}

bool latestIna(float &currentA, float &powerW) {
  if (!inaPresentFlag || !lastInaValid) return false;
  currentA = lastInaCurrentA;
  powerW   = lastInaPowerW;
  return true;
}

void powerOff() {
  // Wyłącz podświetlenie w pierwszej kolejności
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, LOW);

  // Jeśli HUD był zainicjalizowany – prześlij komendy SLEEP/DISPOFF
  if (hudReady) {
    tft.enableDisplay(false); // komenda DISPOFF
    // Brak setSleep w tej wersji biblioteki – samo DISPOFF + odcięcie PWR wystarczy
  }

  // Odłącz zasilanie panelu (jeśli sterowane osobnym pinem)
  pinMode(TFT_PWR, OUTPUT);
  digitalWrite(TFT_PWR, LOW);
}

static void applyRotation() {
  uint8_t rot = hudFlipped ? ((TFT_ROTATION + 2) % 4) : TFT_ROTATION;
  tft.setRotation(rot);
}

void setFlipped(bool flipped) {
  if (!hudReady) return;
  if (hudFlipped == flipped) return;
  hudFlipped = flipped;
  applyRotation();
  // Szybki flip bez ponownej kompozycji: wyślij bieżący bufor w nowej rotacji
  tft.drawRGBBitmap(0, 0, hudCanvas.getBuffer(), hudCanvas.width(), hudCanvas.height());
  hudNeedsRedraw = true;
}

void update(const HudContext &ctx) {
  if (!hudReady) return;

  hudBatteryCycles = ctx.batteryCycles;

  static uint32_t lastUpdateMs = 0;
  static float ttfDisplaySec   = NAN; // wygładzony TTF do wyświetlania
  static float ttnsiDisplaySec = NAN; // wygładzony TTNSI (+1 session) do wyświetlania
  uint32_t now = millis();
  if (hudNeedsRedraw) {
    lastUpdateMs = 0;      // wymuś natychmiastowe odświeżenie po flipie
    hudNeedsRedraw = false;
  } else if (now - lastUpdateMs < 200) {
    return; // odświeżanie ~5 Hz
  }
  lastUpdateMs = now;

  // Retry INA260 init cyklicznie jeśli nie złapało przy starcie (np. rail wstawał wolno)
  if (!inaPresentFlag) {
    const uint32_t INA_RETRY_MS = 500;
    if (now - lastInaRetryMs >= INA_RETRY_MS) {
      lastInaRetryMs = now;
      inaPresentFlag = initIna260();
    }
  }

  // Jeśli mamy INA260 i nie podano prądu/mocy – czytaj z czujnika
  float currentA = ctx.currentA;
  float powerW   = ctx.powerW;
  if (inaPresentFlag && (!isfinite(currentA) || !isfinite(powerW))) {
    float mA = ina260.readCurrent();
    float mW = ina260.readPower();
    currentA = mA / 1000.0f;
    powerW   = mW / 1000.0f;
  }
  if (inaPresentFlag && isfinite(currentA) && isfinite(powerW)) {
    // lekkie wygładzenie, żeby szpilki I2C/INA nie migały na HUD
    static float emaA = NAN;
    static float emaW = NAN;
    const float ALPHA = 0.3f;
    if (!isfinite(emaA) || !isfinite(emaW)) {
      emaA = currentA;
      emaW = powerW;
    } else {
      emaA += ALPHA * (currentA - emaA);
      emaW += ALPHA * (powerW - emaW);
    }
    currentA = emaA;
    powerW   = emaW;
    lastInaCurrentA = currentA;
    lastInaPowerW   = powerW;
    lastInaValid    = true;
  } else {
    lastInaValid = false;
    lastInaCurrentA = NAN;
    lastInaPowerW   = NAN;
  }

  // ETA – czas do „pierwszej sesji” na podstawie mocy ładowania
  int32_t t1_sec = -1;
  if (ctx.charging && !ctx.full && isfinite(powerW) &&
      powerW > MIN_EFFECTIVE_CHARGE_POWER_W && isfinite(ctx.readyTargetPct)) {
    t1_sec = estimateSecondsToFirstSession(ctx.socPct, powerW, ctx.readyTargetPct);
  } else if (ctx.full || (isfinite(ctx.readyTargetPct) && ctx.socPct >= ctx.readyTargetPct)) {
    t1_sec = 0;
  }

  // Wygładzanie TTF: lekkie uspokojenie sekund (większy deadband, łagodniejszy krok)
  float ttfForHud = NAN;
  if (ctx.charging && isfinite(ctx.ttfSec) && ctx.ttfSec > 0.0f) {
    if (!isfinite(ttfDisplaySec)) {
      ttfDisplaySec = ctx.ttfSec;
    } else {
      float diff = ctx.ttfSec - ttfDisplaySec;
      const float SNAP_THRESH = 30.0f; // duża zmiana – pokaż od razu
      const float DEADBAND    = 5.0f;  // odfiltruj drobne wahania
      if (fabsf(diff) >= SNAP_THRESH) {
        ttfDisplaySec = ctx.ttfSec;
      } else if (fabsf(diff) > DEADBAND) {
        ttfDisplaySec += diff * 0.25f; // łagodniejsze dobieganie
      }
    }
    ttfForHud = ttfDisplaySec;
  } else {
    ttfDisplaySec = NAN;
  }

  // Wygładzanie TTNSI (czas do kolejnej pełnej sesji) – ten sam lżejszy filtr
  float ttnsiForHud = NAN;
  if (ctx.charging && isfinite(ctx.ttnsiSec) && ctx.ttnsiSec > 0.0f) {
    if (!isfinite(ttnsiDisplaySec)) {
      ttnsiDisplaySec = ctx.ttnsiSec;
    } else {
      float diff = ctx.ttnsiSec - ttnsiDisplaySec;
      const float SNAP_THRESH = 30.0f;
      const float DEADBAND    = 5.0f;
      if (fabsf(diff) >= SNAP_THRESH) {
        ttnsiDisplaySec = ctx.ttnsiSec;
      } else if (fabsf(diff) > DEADBAND) {
        ttnsiDisplaySec += diff * 0.25f;
      }
    }
    ttnsiForHud = ttnsiDisplaySec;
  } else {
    ttnsiDisplaySec = NAN;
  }

  renderChargeHud(ctx.socPct, ctx.voltage, ctx.charging, ctx.full,
                  currentA, powerW, t1_sec, ttfForHud, ctx.pull,
                  ctx.readyTargetPct, ctx.usb, ctx.sessionsLeft,
                  ctx.avgSessionDuration_s, ctx.sessionsDone,
                  ctx.pullElapsedSec, ctx.tempC, ttnsiForHud);
}

// ===========================================================
// RENDERING
// ===========================================================
static void drawFrame() {
  hudCanvas.drawRoundRect(0, 0, hudCanvas.width(), hudCanvas.height(), 6, C_FRM);
  hudCanvas.drawLine(0, 32, hudCanvas.width(), 32, C_FRM);
  hudCanvas.drawLine(0, 85, hudCanvas.width(), 85, C_FRM);
}

static void drawBatteryIcon(int x, int y, int w, int h, float pct) {
  // Wyczyszczenie wnętrza, żeby „cofnąć” wypełnienie gdy SOC spada
  tft.fillRect(x, y, w + 6, h, C_BG); // +6 na konektor

  uint16_t col = batteryColor(pct);
  tft.drawRect(x, y, w, h, C_FRM);
  tft.drawRect(x + w, y + (h/3), 4, h/3, C_FRM); // „konektor”

  int fillW = (int)((w - 4) * (constrain(pct, 0.0f, 100.0f) / 100.0f));
  tft.fillRect(x + 2, y + 2, max(fillW,0), h - 4, col);
}

static void drawBatteryIconCanvas(GFXcanvas16 &gfx, int x, int y, int w, int h, float pct) {
  gfx.fillRect(x, y, w + 6, h, C_BG);
  uint16_t col = batteryColor(pct);
  gfx.drawRect(x, y, w, h, C_FRM);
  gfx.drawRect(x + w, y + (h/3), 4, h/3, C_FRM);
  int fillW = (int)((w - 4) * (constrain(pct, 0.0f, 100.0f) / 100.0f));
  gfx.fillRect(x + 2, y + 2, max(fillW,0), h - 4, col);

  // Napis "cycle: x.x" na środku baterii
  float shownCycles = hudBatteryCycles;
  if (shownCycles < 0.0f) shownCycles = 0.0f;
  if (shownCycles > 9999.9f) shownCycles = 9999.9f;

  char buf[24];
  snprintf(buf, sizeof(buf), "cycle: %.1f", shownCycles);

  gfx.setFont(NULL);
  gfx.setTextSize(1);

  int16_t x1, y1;
  uint16_t wTxt, hTxt;
  gfx.getTextBounds(buf, 0, 0, &x1, &y1, &wTxt, &hTxt);

  // Wyśrodkuj w prostokącie baterii; lekko do góry dla lepszej czytelności
  int16_t textX = x + (w - (int)wTxt) / 2;
  int16_t textY = y + (h + hTxt) / 2 - 8; // jeszcze wyżej

  // Czarny kontur 2 px
  gfx.setTextColor(C_BG);
  gfx.setCursor(textX - 1, textY);
  gfx.print(buf);
  gfx.setCursor(textX + 1, textY);
  gfx.print(buf);
  gfx.setCursor(textX, textY - 1);
  gfx.print(buf);
  gfx.setCursor(textX, textY + 1);
  gfx.print(buf);
  // druga warstwa konturu
  gfx.setCursor(textX - 2, textY);
  gfx.print(buf);
  gfx.setCursor(textX + 2, textY);
  gfx.print(buf);
  gfx.setCursor(textX, textY - 2);
  gfx.print(buf);
  gfx.setCursor(textX, textY + 2);
  gfx.print(buf);

  // Właściwy biały tekst
  gfx.setTextColor(C_TXT);
  gfx.setCursor(textX, textY);
  gfx.print(buf);
}

static void drawTop(GFXcanvas16 &gfx, float pct, bool pull, float voltage) {
  gfx.setFont(&FreeSans9pt7b);
  uint16_t colPct = batteryColor(pct);
  gfx.setTextColor(colPct, C_BG);

  char bufPct[16];
  snprintf(bufPct, sizeof(bufPct), "%3.0f%%", pct);

  char bufV[16];
  snprintf(bufV, sizeof(bufV), "%.2f V", voltage);

  // Wysokość referencyjna na bazie "100%"
  int16_t x1, y1;
  uint16_t wCommon, hCommon;
  gfx.getTextBounds("100%", 0, 0, &x1, &y1, &wCommon, &hCommon);
  int16_t yBase = CONTENT_PAD + (TOP_TEXT_CLEAR_H - hCommon) / 2 - y1;

  // % na lewo (zawsze, bez klepsydry)
  int16_t xPct = CONTENT_PAD;
  gfx.setCursor(xPct, yBase);
  gfx.print(bufPct);

  // Napięcie w stałej pozycji, żeby nie skakało
  int16_t xV = xPct + 55;
  gfx.setCursor(xV, yBase);
  gfx.print(bufV);

  // ikona baterii po prawej
  drawBatteryIconCanvas(gfx, 120, 6, 104, 20, pct);
}

// Wspólna funkcja: jeśli charging=true, interpretujemy tempOrTtf jako czas; w przeciwnym razie jako temp
static void drawVoltage(GFXcanvas16 &gfx, float v, float tempOrTtf, bool pull, float pct, bool charging) {
  (void)v;
  (void)pct;

  // kółko pull po lewej w środkowym pasie
  const int radius = 10;
  int16_t cy = MID_BAND_Y + (MID_BAND_H / 2);
  const int usbBlockPad = CONTENT_PAD;
  int16_t cx = usbBlockPad + radius;
  gfx.fillCircle(cx, cy, radius, pull ? C_PULL_ON : C_PULL_OFF);

  gfx.setTextColor(C_TXT);

  if (charging) {
    // Tekst TTF w centrum
    char bufNum[16];
    if (isfinite(tempOrTtf) && tempOrTtf > 0.0f) {
      int totalSec = (int)(tempOrTtf + 0.5f);
      int hours = totalSec / 3600;
      int minutes = (totalSec % 3600) / 60;
      if (hours > 0) {
        snprintf(bufNum, sizeof(bufNum), "%dh %02dm", hours, minutes);
      } else {
        if (minutes < 1) minutes = 1;
        snprintf(bufNum, sizeof(bufNum), "%d min", minutes);
      }
    } else {
      snprintf(bufNum, sizeof(bufNum), "--");
    }

    const char* label = "TTF";
    gfx.setFont(&FreeSans12pt7b);
    int16_t x1, y1; uint16_t wNum, hNum;
    gfx.getTextBounds(bufNum, 0, 0, &x1, &y1, &wNum, &hNum);

    gfx.setFont(&FreeSans9pt7b);
    int16_t lx1, ly1; uint16_t lw, lh;
    gfx.getTextBounds(label, 0, 0, &lx1, &ly1, &lw, &lh);

    const int labelGap = 6;
    uint16_t totalW = wNum + labelGap + lw;
    int16_t xStart = (hudCanvas.width() - (int)totalW) / 2;
    int16_t yBase  = MID_BAND_Y + (MID_BAND_H - hNum) / 2 - y1 - 5;

    gfx.setFont(&FreeSans12pt7b);
    gfx.setCursor(xStart, yBase);
    gfx.print(bufNum);

    gfx.setFont(&FreeSans9pt7b);
    gfx.setCursor(xStart + wNum + labelGap, yBase);
    gfx.print(label);
  } else {
    // Wyświetlanie temperatury jak wcześniej
    float tempC = tempOrTtf;
    char bufNum[12];
    if (isfinite(tempC)) {
      snprintf(bufNum, sizeof(bufNum), "%.0f", tempC);
    } else {
      snprintf(bufNum, sizeof(bufNum), "--");
    }

    gfx.setFont(&FreeSans12pt7b);
    int16_t x1, y1;
    uint16_t wNum, hNum;
    gfx.getTextBounds(bufNum, 0, 0, &x1, &y1, &wNum, &hNum);

    const int gapSpace = 4; // odstęp między liczbą a sufiksem °
    uint16_t totalW = wNum + gapSpace + 14; // 14 px na "°C" małą czcionką

    int16_t xStart = (hudCanvas.width() - totalW) / 2;
    int16_t yBase  = MID_BAND_Y + (MID_BAND_H - hNum) / 2 - y1 - 5; // lekkie podniesienie temperatury

    // liczba
    gfx.setCursor(xStart, yBase);
    gfx.print(bufNum);
    // delikatne pogrubienie: druga odbitka przesunięta o 1 px
    gfx.setCursor(xStart + 1, yBase);
    gfx.print(bufNum);
    // sufiks °C: kropka + litera C
    const int degR = 4;
    const int gap = 3;
    int16_t cxDeg = xStart + wNum + gapSpace + degR + 2; // odsunięcie o 2 px od liczby
    int16_t cyDeg = yBase + y1 + hNum / 2 - 1;
    gfx.fillCircle(cxDeg, cyDeg, degR, C_TXT);
    gfx.fillCircle(cxDeg, cyDeg, 2, C_BG); // czarne wnętrze

    gfx.setFont(&FreeSans9pt7b);
    gfx.setTextColor(C_TXT);
    int16_t xC = xStart + wNum + gapSpace + 2 * degR + gap + 2;
    int16_t yC = cyDeg + 9;
    gfx.setCursor(xC, yC);
    gfx.print("C");
    gfx.setFont(&FreeSans12pt7b); // przywróć dużą czcionkę
  }
}

static void drawBottom(GFXcanvas16 &gfx, float current_A, float power_W, int32_t t1_sec,
                       bool charging, bool full, float readyTargetPct, float socPct,
                       int sessionsLeft, float avgSessionDuration_s, int pullElapsedSec, float ttnsiSec) {
  gfx.setFont(&FreeSans9pt7b);

  char l1[40];
  bool negDir = false;
  bool valuesValid = isfinite(current_A) && isfinite(power_W);
  if (valuesValid) {
    float dispA = fabsf(current_A);
    float dispW = fabsf(power_W);
    snprintf(l1, sizeof(l1), "A=%.2f  W=%.2f", dispA, dispW);
    // domyślnie kolory po znaku prądu/mocy
    negDir = (current_A < 0.0f) || (power_W < 0.0f);
  } else {
    snprintf(l1, sizeof(l1), "A/W: N/A");
  }
  // Ładowarka zawsze wymusza czerwony (nawet jeśli czujnik odwraca znak)
  if (charging) {
    negDir = true;
  }

  char l2Left[32];
  if (sessionsLeft >= 0) {
    snprintf(l2Left, sizeof(l2Left), "SESSION LEFT: %d", sessionsLeft);
  } else {
    snprintf(l2Left, sizeof(l2Left), "SESSION LEFT: N/A");
  }
  char l2Right[16] = {0};
  if (charging && isfinite(ttnsiSec) && ttnsiSec > 0.0f) {
    int totalSec = (int)(ttnsiSec + 0.5f);
    snprintf(l2Right, sizeof(l2Right), "+1 %ds", max(totalSec, 1));
  } else if (pullElapsedSec >= 0) {
    if (pullElapsedSec >= 60) {
      int m = pullElapsedSec / 60;
      int s = pullElapsedSec % 60;
      snprintf(l2Right, sizeof(l2Right), "+%d:%02d", m, s);
    } else {
      snprintf(l2Right, sizeof(l2Right), "+%ds", pullElapsedSec);
    }
  }

  // Wyraźny kolor linii A/W: tło lekko zabarwione + tekst w mocnym kolorze
  uint16_t bgLine = C_BG;
  uint16_t fgLine = C_TXT;
  if (valuesValid) {
    if (negDir) {
      bgLine = 0x0320; // delikatne zielone tło
      fgLine = 0x07E0; // jasny zielony tekst
    } else {
      bgLine = 0x6000; // delikatne czerwone tło
      fgLine = 0xFCA0; // jasny czerwony tekst
    }
  }

  // Oblicz rozmiar tekstu, żeby tło nie wchodziło na SESSION LEFT
  int16_t x1, y1;
  uint16_t w1, h1;
  gfx.getTextBounds(l1, 0, 0, &x1, &y1, &w1, &h1);
  const int pad = 3;
  const int line1Y = BOTTOM_BAND_Y + 18; // baseline dla A/W
  int rectY = line1Y + y1 - pad;
  int rectH = h1 + 2 * pad;
  if (rectY < 0) rectY = 0;

  gfx.fillRect(2, rectY, gfx.width() - 4, rectH, bgLine);
  gfx.setTextColor(fgLine, bgLine);
  gfx.setCursor(10, line1Y);
  gfx.print(l1);

  // Linia z SESSION LEFT poniżej, tło neutralne
  int16_t x2, y2;
  uint16_t w2, h2;
  gfx.getTextBounds(l2Left, 0, 0, &x2, &y2, &w2, &h2);
  int16_t xRight, yRight; uint16_t wRight = 0, hRight = 0;
  if (l2Right[0]) {
    // Monospace w standardowym rozmiarze, by zgrać wysokość z SESSION LEFT
    gfx.setFont(NULL);
    gfx.setTextSize(1);
    gfx.getTextBounds(l2Right, 0, 0, &xRight, &yRight, &wRight, &hRight);
    gfx.setFont(&FreeSans9pt7b); // wróć do głównej czcionki dla reszty
    gfx.setTextSize(1);
    h2 = max(h2, hRight); // uwzględnij wysokość dodatkowego tekstu
  }
  const int line2Y = line1Y + h1 + 8; // odstęp żeby tła się nie nachodziły
  int rectY2 = line2Y + y2 - pad;
  int rectH2 = h2 + 2 * pad;
  gfx.fillRect(2, rectY2, gfx.width() - 4, rectH2, C_BG);
  // Kolor SESSION LEFT zależny od wartości
  uint16_t mainCol = C_TXT;
  uint16_t outlineCol = C_TXT;
  if (sessionsLeft >= 0) {
    if (sessionsLeft > 6) {
      mainCol = 0x07E0; // zielony
      outlineCol = 0x03A0; // ciemniejszy zielony
    } else if (sessionsLeft >= 3) {
      mainCol = 0xFD20; // pomarańcz
      outlineCol = 0xCA00; // ciemniejszy pomarańcz
    } else {
      mainCol = 0xF800; // czerwony
      outlineCol = 0x7800; // ciemniejszy czerwony
    }
  }
  gfx.setTextColor(outlineCol, C_BG);
  gfx.setCursor(10 - 1, line2Y);
  gfx.print(l2Left);
  gfx.setCursor(10 + 1, line2Y);
  gfx.print(l2Left);
  gfx.setCursor(10, line2Y - 1);
  gfx.print(l2Left);
  gfx.setCursor(10, line2Y + 1);
  gfx.print(l2Left);
  gfx.setTextColor(mainCol, C_BG);
  gfx.setCursor(10, line2Y);
  gfx.print(l2Left);
  if (l2Right[0]) {
    int16_t xRightDraw = gfx.width() - (int)wRight - 10;
    gfx.setTextColor(C_TXT, C_BG);
    gfx.setFont(NULL);
    gfx.setTextSize(1);
    gfx.setCursor(xRightDraw, line2Y - 5); // lekko w górę (2 px wyżej niż wcześniej)
    gfx.print(l2Right);
    gfx.setFont(&FreeSans9pt7b); // przywróć czcionkę główną
    gfx.setTextSize(1);
  }
}

static void drawSessionsInfo(GFXcanvas16 &gfx, int sessionsDone) {
  if (sessionsDone < 0) return;
  char buf[32];
  float grams = sessionsDone * 0.25f;
  snprintf(buf, sizeof(buf), "It's cooked: %d (%.1fg)", sessionsDone, grams);
  gfx.setFont(NULL); // mała czcionka wbudowana
  gfx.setTextSize(1);
  gfx.setTextColor(C_TXT, C_BG);

  int16_t x1, y1;
  uint16_t wTxt, hTxt;
  gfx.getTextBounds(buf, 0, 0, &x1, &y1, &wTxt, &hTxt);

  const int pad = 2;
  int x = (gfx.width() - (int)wTxt) / 2;
  int y = MID_BAND_Y + MID_BAND_H - 6; // niżej w środkowym pasie, z dala od temp
  gfx.fillRect(x - pad, y - hTxt - pad, wTxt + 2 * pad + 2, hTxt + 2 * pad + 2, C_BG);

  // Minimalne powiększenie: kilka odbitek z offsetem (~1.5x wizualnie)
  gfx.setCursor(x, y);
  gfx.print(buf);
  gfx.setCursor(x + 1, y);
  gfx.print(buf);
  gfx.setCursor(x, y + 1);
  gfx.print(buf);
  gfx.setCursor(x + 1, y + 1);
  gfx.print(buf);
}

static void drawUsbIndicator(GFXcanvas16 &gfx, UsbIndicator usb) {
  // Obszar czyszczenia po prawej, w pasie temperatury
  const int w = 40;
  const int h = MID_BAND_H;
  const int x = gfx.width() - w - CONTENT_PAD;
  const int y = MID_BAND_Y;
  gfx.fillRect(x - 2, y, w + 4, h, C_BG);

  if (usb == UsbIndicator::None) {
    return;
  }

  int cx = x + w / 2;
  int cy = y + h / 2;

  if (usb == UsbIndicator::Pc) {
    // Pastylka z napisem PC
    gfx.fillRoundRect(x, cy - 10, 34, 20, 6, C_USB_PC_DARK);
    gfx.fillRoundRect(x + 2, cy - 8, 30, 16, 5, C_USB_PC);
    gfx.setFont(&FreeSans9pt7b);
    gfx.setTextColor(C_BG, C_USB_PC);
    int16_t x1, y1; uint16_t wTxt, hTxt;
    gfx.getTextBounds("PC", 0, 0, &x1, &y1, &wTxt, &hTxt);
    int16_t tx = x + (34 - wTxt) / 2;
    int16_t ty = cy + hTxt / 2;
    gfx.setCursor(tx, ty);
    gfx.print("PC");
  } else if (usb == UsbIndicator::Charger) {
    // Glow + wtyczka + błyskawica
    gfx.fillRoundRect(x - 1, cy - 12, 36, 24, 7, C_USB_CHG_GLOW);
    gfx.fillRoundRect(x + 1, cy - 10, 32, 20, 6, C_USB_CHG);
    // Wtyczka
    gfx.fillRect(x + 6, cy - 6, 10, 12, C_BG);
    gfx.fillRect(x + 8, cy - 4, 6, 8, C_USB_CHG_GLOW);
    gfx.fillRect(x + 10, cy - 10, 2, 4, C_BG);
    gfx.fillRect(x + 10, cy + 6, 2, 4, C_BG);
    // Błyskawica
    int16_t lx = x + 18;
    int16_t ly = cy - 8;
    gfx.fillTriangle(lx, ly, lx + 10, ly + 8, lx + 4, ly + 8, C_BG);
    gfx.fillTriangle(lx + 8, ly + 2, lx + 2, ly + 12, lx + 12, ly + 12, C_BG);
  }
}

static int32_t estimateSecondsToFirstSession(float socPct, float power_W, float targetSocPct) {
  // pobór energii do podbicia SOC do SOC_TARGET_FIRST_SESSION
  float targetDeltaPct = max(0.0f, targetSocPct - socPct);
  // Wh potrzebne = (mAh * Vnominal / 1000) * (delta%/100)
  float needed_Wh = (BAT_CAPACITY_mAh * 0.001f * 3.7f) * (targetDeltaPct / 100.0f);
  if (power_W <= 0.01f) return -1;
  float hours = needed_Wh / power_W;
  int32_t sec = (int32_t)(hours * 3600.0f + 0.5f);
  if (sec < 0) sec = 0;
  return sec;
}

static void renderChargeHud(float socPct, float voltage, bool charging,
                            bool full, float current_A, float power_W,
                            int32_t t1_sec, float ttfSec, bool pull,
                            float readyTargetPct, UsbIndicator usb,
                            int sessionsLeft, float avgSessionDuration_s,
                            int sessionsDone, int pullElapsedSec, float tempC, float ttnsiSec) {
  hudCanvas.fillScreen(C_BG);
  drawFrame();
  drawTop(hudCanvas, socPct, pull, voltage);
  // w trybie charge pokazujemy TTF, poza charge – temperaturę
  if (charging) {
    drawVoltage(hudCanvas, voltage, ttfSec, pull, socPct, true);
  } else {
    drawVoltage(hudCanvas, voltage, tempC, pull, socPct, false);
  }
  drawBottom(hudCanvas, current_A, power_W, t1_sec, charging, full, readyTargetPct, socPct,
             sessionsLeft, avgSessionDuration_s, pullElapsedSec, ttnsiSec);
  drawSessionsInfo(hudCanvas, sessionsDone);
  drawUsbIndicator(hudCanvas, usb);
  tft.drawRGBBitmap(0, 0, hudCanvas.getBuffer(), hudCanvas.width(), hudCanvas.height());
}

static void drawBootSplash() {
  hudCanvas.fillScreen(C_BG);
  drawLogo(hudCanvas, false); // sam logo, bez ramek i bez rotacji
  tft.drawRGBBitmap(0, 0, hudCanvas.getBuffer(), hudCanvas.width(), hudCanvas.height());
}

static void drawLogo(GFXcanvas16 &gfx, bool rotate90) {
  const int w = BIKE_LOGO_W;
  const int h = BIKE_LOGO_H;
  // Przy obrocie 90° kwadrat zostaje kwadratem, więc centrowanie jest identyczne
  int x0 = (gfx.width() - h) / 2;
  int y0 = (gfx.height() - w) / 2;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      uint16_t c = pgm_read_word(&BIKE_LOGO[y * w + x]);
      if (c == 0x0000) continue; // traktuj czarne jako przezroczyste
      int dx = x;
      int dy = y;
      if (rotate90) {
        dx = h - 1 - y;
        dy = x;
      }
      gfx.drawPixel(x0 + dx, y0 + dy, c);
    }
  }
}

} // namespace ChargeHud
