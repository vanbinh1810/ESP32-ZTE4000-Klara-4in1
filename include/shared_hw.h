#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <TFT_eSPI.h>

// ================= CAU HINH PHAN CUNG CHUNG ESP32-2432S028R (CYD 2.8") =================
static const int SCREEN_W = 320;
static const int SCREEN_H = 240;

#define XPT2046_MOSI  32
#define XPT2046_MISO  39
#define XPT2046_CLK   25
#define XPT2046_CS    33
#define XPT2046_IRQ   36
#define TFT_BL_PIN    21
#define BOOT_BTN_PIN   0
#define FAN_PWM_PIN   26

constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((uint16_t)(r & 0xF8) << 8) | ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
}

// Bang mau tuong phan cao (OLED Slate) giup nhin ro duoi anh den xuong
namespace UiCol {
  static constexpr uint16_t BG         = rgb565(8, 13, 24);
  static constexpr uint16_t HEADER     = rgb565(14, 26, 52);
  static constexpr uint16_t CARD       = rgb565(18, 28, 48);
  static constexpr uint16_t CARD2      = rgb565(28, 42, 68);
  static constexpr uint16_t BORDER     = rgb565(64, 94, 140);
  static constexpr uint16_t NAV_IDLE   = rgb565(22, 32, 52);
  static constexpr uint16_t TEXT       = 0xFFFF;
  static constexpr uint16_t MUTED      = rgb565(180, 200, 226);
  static constexpr uint16_t CYAN       = rgb565(32, 218, 255);
  static constexpr uint16_t YELLOW     = rgb565(255, 210, 24);
  static constexpr uint16_t GREEN_TXT  = rgb565(40, 236, 132);
  static constexpr uint16_t RED_TXT    = rgb565(255, 92, 108);
  static constexpr uint16_t ORANGE_TXT = rgb565(255, 168, 38);

  static constexpr uint16_t BTN_BLUE   = rgb565(24, 102, 220);
  static constexpr uint16_t BTN_GREEN  = rgb565(12, 148, 82);
  static constexpr uint16_t BTN_RED    = rgb565(208, 38, 56);
  static constexpr uint16_t BTN_ORANGE = rgb565(212, 98, 12);
  static constexpr uint16_t BTN_TEAL   = rgb565(12, 132, 142);
  static constexpr uint16_t BTN_PURPLE = rgb565(112, 50, 192);
  static constexpr uint16_t BTN_GRAY   = rgb565(52, 68, 94);
}

enum BootTarget : uint8_t {
  BOOT_DEFAULT    = 0,
  BOOT_ZTE        = 1,
  BOOT_LINGBO     = 2,
  BOOT_PACKB      = 3,
  BOOT_MAKITA     = 4,
  BOOT_FORCE_MENU = 0xFE
};

extern TFT_eSPI tft;
extern Preferences prefs;

// ================= HELPER VE NUT BAM TO RO & CARD SACH SE =================
inline void uiDrawCard(int x, int y, int w, int h, uint16_t fill = UiCol::CARD, uint16_t border = UiCol::BORDER) {
  tft.fillRoundRect(x, y, w, h, 6, fill);
  tft.drawRoundRect(x, y, w, h, 6, border);
}

inline void uiDrawBtn(int x, int y, int w, int h, uint16_t bg, const char* txt, uint8_t font = 2, uint16_t fg = UiCol::TEXT, uint16_t border = 0xFFFF) {
  tft.fillRoundRect(x, y, w, h, 6, bg);
  tft.drawRoundRect(x, y, w, h, 6, border);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(fg, bg);
  tft.drawString(txt, x + w / 2, y + h / 2, font);
}

inline void uiDrawBtn2Line(int x, int y, int w, int h, uint16_t bg, const char* line1, const char* line2, uint16_t border = 0xFFFF) {
  tft.fillRoundRect(x, y, w, h, 7, bg);
  tft.drawRoundRect(x, y, w, h, 7, border);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(UiCol::TEXT, bg);
  tft.drawString(line1, x + w / 2, y + h / 2 - 9, 2);
  tft.setTextColor(UiCol::YELLOW, bg);
  tft.drawString(line2, x + w / 2, y + h / 2 + 10, 2);
}

inline bool inBox(int x, int y, int bx, int by, int bw, int bh) {
  return (x >= bx && x <= (bx + bw) && y >= by && y <= (by + bh));
}

// ============================================================================
//  DRIVER CAM UNG XPT2046 BIT-BANG CHUAN CYD 2.8" (CHONG NHAY DUP, TU NHAN TRUC)
// ============================================================================
namespace CydTouch {
  static bool     calValid     = false;
  static bool     swapXY       = false;
  static int      calX1        = 200;
  static int      calX2        = 3800;
  static int      calY1        = 240;
  static int      calY2        = 3800;

  static bool     wasDown      = false;
  static bool     waitLiftOnly = false;
  static uint32_t releaseSince = 0;
  static uint32_t pressStartMs = 0;
  static uint32_t lastRepeatMs = 0;
  static int      lastX        = 0;
  static int      lastY        = 0;

  inline void initPins() {
    pinMode(XPT2046_CS, OUTPUT);
    pinMode(XPT2046_CLK, OUTPUT);
    pinMode(XPT2046_MOSI, OUTPUT);
    pinMode(XPT2046_MISO, INPUT);
    pinMode(XPT2046_IRQ, INPUT);
    digitalWrite(XPT2046_CS, HIGH);
    digitalWrite(XPT2046_CLK, LOW);
    digitalWrite(XPT2046_MOSI, LOW);
  }

  inline uint16_t readRaw12(uint8_t cmd) {
    uint16_t val = 0;
    digitalWrite(XPT2046_CS, LOW);
    delayMicroseconds(1);
    for (int i = 7; i >= 0; --i) {
      digitalWrite(XPT2046_MOSI, (cmd >> i) & 1);
      digitalWrite(XPT2046_CLK, HIGH);
      delayMicroseconds(2);
      digitalWrite(XPT2046_CLK, LOW);
      delayMicroseconds(1);
    }
    digitalWrite(XPT2046_MOSI, LOW);
    digitalWrite(XPT2046_CLK, HIGH);
    delayMicroseconds(2);
    digitalWrite(XPT2046_CLK, LOW);
    delayMicroseconds(2);

    for (int i = 11; i >= 0; --i) {
      digitalWrite(XPT2046_CLK, HIGH);
      delayMicroseconds(2);
      if (digitalRead(XPT2046_MISO)) val |= (1U << i);
      digitalWrite(XPT2046_CLK, LOW);
      delayMicroseconds(1);
    }
    for (int i = 0; i < 4; ++i) {
      digitalWrite(XPT2046_CLK, HIGH);
      delayMicroseconds(1);
      digitalWrite(XPT2046_CLK, LOW);
      delayMicroseconds(1);
    }
    digitalWrite(XPT2046_CS, HIGH);
    return val;
  }

  inline void sort3(int* a) {
    if (a[1] < a[0]) { int t = a[0]; a[0] = a[1]; a[1] = t; }
    if (a[2] < a[1]) { int t = a[1]; a[1] = a[2]; a[2] = t; }
    if (a[1] < a[0]) { int t = a[0]; a[0] = a[1]; a[1] = t; }
  }

  inline bool isPressed() {
    uint16_t z1 = readRaw12(0xB1);
    uint16_t z2 = readRaw12(0xC1);
    int z = (int)z1 + 4095 - (int)z2;
    if (z1 > 25 && z > 170) return true;
    readRaw12(0x80);
    return false;
  }

  inline bool getRawPoint(int& rawX, int& rawY) {
    if (!isPressed()) return false;
    delayMicroseconds(600);
    if (!isPressed()) return false;

    readRaw12(0xD1);
    readRaw12(0x91);

    int xs[3], ys[3];
    for (int i = 0; i < 3; ++i) {
      xs[i] = (int)readRaw12(0xD1);
      ys[i] = (int)readRaw12(0x91);
    }
    readRaw12(0x80);

    sort3(xs);
    sort3(ys);

    if (abs(xs[2] - xs[0]) > 180 || abs(ys[2] - ys[0]) > 180) return false;
    rawX = xs[1];
    rawY = ys[1];
    if (rawX < 40 || rawX > 4060 || rawY < 40 || rawY > 4060) return false;
    return true;
  }

  inline bool getScreenPoint(int& outX, int& outY) {
    int rawX = 0, rawY = 0;
    if (!getRawPoint(rawX, rawY)) return false;
    int ax = swapXY ? rawY : rawX;
    int ay = swapXY ? rawX : rawY;
    if (calX1 == calX2) calX2 = calX1 + 1;
    if (calY1 == calY2) calY2 = calY1 + 1;
    if (calValid) {
      outX = constrain(map(ax, calX1, calX2, 24, 296), 0, SCREEN_W - 1);
      outY = constrain(map(ay, calY1, calY2, 24, 216), 0, SCREEN_H - 1);
    } else {
      outX = constrain(map(ax, 220, 3800, 0, SCREEN_W - 1), 0, SCREEN_W - 1);
      outY = constrain(map(ay, 240, 3800, 0, SCREEN_H - 1), 0, SCREEN_H - 1);
    }
    return true;
  }

  // Khoa khong cho lan cham hien tai dinh sang man hinh moi khi chuyen trang / che do
  inline void lockUntilRelease() {
    wasDown = true;
    waitLiftOnly = true;
    releaseSince = 0;
  }

  // Tra ve true DUNG 1 LAN khi vua cham xuong (hoac lap lai muot neu allowRepeat=true khi giu >=480ms)
  inline bool pollTap(int& outX, int& outY, bool allowRepeat = false) {
    int sx = 0, sy = 0;
    if (getScreenPoint(sx, sy)) {
      releaseSince = 0;
      uint32_t now = millis();
      if (!wasDown) {
        // Doc xac nhan lan 2 cach 12ms de loai nhieu diem dau
        delay(12);
        int sx2 = 0, sy2 = 0;
        if (!getScreenPoint(sx2, sy2)) return false;
        if (abs(sx2 - sx) > 18 || abs(sy2 - sy) > 18) return false;
        wasDown      = true;
        waitLiftOnly = false;
        pressStartMs = now;
        lastRepeatMs = now;
        lastX = (sx + sx2) / 2;
        lastY = (sy + sy2) / 2;
        outX  = lastX;
        outY  = lastY;
        return true;
      }
      lastX = sx;
      lastY = sy;
      if (!waitLiftOnly && allowRepeat && (now - pressStartMs >= 480) && (now - lastRepeatMs >= 135)) {
        lastRepeatMs = now;
        outX = lastX;
        outY = lastY;
        return true;
      }
      return false;
    } else {
      if (wasDown) {
        if (releaseSince == 0) releaseSince = millis();
        else if (millis() - releaseSince >= 75) {
          wasDown      = false;
          waitLiftOnly = false;
          releaseSince = 0;
        }
      }
      return false;
    }
  }

  inline void loadCalibration() {
    prefs.begin("evtool", true);
    if (prefs.getBool("cal_v124", false)) {
      calValid = true;
      swapXY   = prefs.getBool("c4_sw", false);
      calX1    = prefs.getInt("c4_x1", 200);
      calX2    = prefs.getInt("c4_x2", 3800);
      calY1    = prefs.getInt("c4_y1", 240);
      calY2    = prefs.getInt("c4_y2", 3800);
      prefs.end();
      return;
    }
    prefs.end();

    // Tu dong ke thua cau hinh cam ung da luu san tren mach (namespace binh_ebike neu co!)
    prefs.begin("binh_ebike", true);
    if (prefs.getBool("cal_v124", false)) {
      calValid = true;
      swapXY   = prefs.getBool("c4_sw", false);
      calX1    = prefs.getInt("c4_x1", 200);
      calX2    = prefs.getInt("c4_x2", 3800);
      calY1    = prefs.getInt("c4_y1", 240);
      calY2    = prefs.getInt("c4_y2", 3800);
      prefs.end();
      // Dong bo luon sang evtool
      prefs.begin("evtool", false);
      prefs.putBool("cal_v124", true);
      prefs.putBool("c4_sw", swapXY);
      prefs.putInt("c4_x1", calX1);
      prefs.putInt("c4_x2", calX2);
      prefs.putInt("c4_y1", calY1);
      prefs.putInt("c4_y2", calY2);
      prefs.end();
      return;
    }
    prefs.end();
  }

  inline void saveCalibration() {
    const char* nsList[2] = { "evtool", "binh_ebike" };
    for (int i = 0; i < 2; i++) {
      prefs.begin(nsList[i], false);
      prefs.putBool("cal_v124", true);
      prefs.putBool("c4_sw", swapXY);
      prefs.putInt("c4_x1", calX1);
      prefs.putInt("c4_x2", calX2);
      prefs.putInt("c4_y1", calY1);
      prefs.putInt("c4_y2", calY2);
      prefs.end();
    }
  }

  inline bool waitTapRawTarget(int targetX, int targetY, const char* stepTitle, int& outRx, int& outRy, void (*bgPump)() = nullptr) {
    tft.fillScreen(UiCol::BG);
    uiDrawCard(16, 68, 288, 104, UiCol::CARD, UiCol::CYAN);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString("CAN CHINH CAM UNG (3 DIEM)", 160, 92, 2);
    tft.setTextColor(UiCol::TEXT, UiCol::CARD);
    tft.drawString(stepTitle, 160, 120, 2);
    tft.setTextColor(UiCol::MUTED, UiCol::CARD);
    tft.drawString("Cham chinh giua tam hinh tron xanh", 160, 146, 2);

    tft.drawCircle(targetX, targetY, 13, UiCol::CYAN);
    tft.drawFastHLine(targetX - 18, targetY, 37, UiCol::CYAN);
    tft.drawFastVLine(targetX, targetY - 18, 37, UiCol::CYAN);
    tft.fillCircle(targetX, targetY, 4, UiCol::YELLOW);

    while (isPressed()) { if (bgPump) bgPump(); delay(20); }
    delay(160);

    uint32_t t0 = millis();
    int rx = 0, ry = 0;
    while (!getRawPoint(rx, ry)) {
      if (bgPump) bgPump();
      if (millis() - t0 > 20000UL) return false;
      delay(15);
    }
    outRx = rx;
    outRy = ry;

    tft.fillCircle(targetX, targetY, 11, UiCol::GREEN_TXT);
    while (isPressed()) { if (bgPump) bgPump(); delay(20); }
    delay(200);
    return true;
  }

  inline bool runCalibration(void (*bgPump)() = nullptr) {
    digitalWrite(TFT_BL_PIN, HIGH);
    int rx1 = 0, ry1 = 0, rx2 = 0, ry2 = 0, rx3 = 0, ry3 = 0;
    if (!waitTapRawTarget(24,  24,  "Buoc 1/3: Goc TREN - TRAI", rx1, ry1, bgPump)) { lockUntilRelease(); return false; }
    if (!waitTapRawTarget(296, 24,  "Buoc 2/3: Goc TREN - PHAI", rx2, ry2, bgPump)) { lockUntilRelease(); return false; }
    if (!waitTapRawTarget(24,  216, "Buoc 3/3: Goc DUOI - TRAI", rx3, ry3, bgPump)) { lockUntilRelease(); return false; }

    if (abs(rx2 - rx1) >= abs(ry2 - ry1)) {
      swapXY = false;
      calX1 = rx1; calX2 = rx2;
      calY1 = ry1; calY2 = ry3;
    } else {
      swapXY = true;
      calX1 = ry1; calX2 = ry2;
      calY1 = rx1; calY2 = rx3;
    }
    if (abs(calX2 - calX1) > 400 && abs(calY2 - calY1) > 400) {
      calValid = true;
      saveCalibration();
      tft.fillScreen(UiCol::BG);
      uiDrawCard(30, 84, 260, 72, UiCol::BTN_GREEN, 0xFFFF);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(UiCol::TEXT, UiCol::BTN_GREEN);
      tft.drawString("DA LUU CAN CHINH CAM UNG!", 160, 120, 2);
      delay(650);
      lockUntilRelease();
      return true;
    }
    lockUntilRelease();
    return false;
  }
}

// ================= QUAN LY CHUYEN CHE DO QUA NVS =================
inline void requestBootTarget(BootTarget target) {
  prefs.begin("evtool", false);
  prefs.putUChar("nextMode", (uint8_t)target);
  prefs.end();
}

inline BootTarget readAndClearBootTarget() {
  prefs.begin("evtool", false);
  uint8_t v = prefs.getUChar("nextMode", (uint8_t)BOOT_DEFAULT);
  if (v != (uint8_t)BOOT_DEFAULT) {
    prefs.putUChar("nextMode", (uint8_t)BOOT_DEFAULT);
  }
  prefs.end();
  return (BootTarget)v;
}

inline bool getAutoBootZte() {
  prefs.begin("evtool", true);
  bool v = prefs.getBool("autoZte", false);
  prefs.end();
  return v;
}

inline void setAutoBootZte(bool en) {
  prefs.begin("evtool", false);
  prefs.putBool("autoZte", en);
  prefs.end();
}

inline void rebootToTarget(BootTarget target) {
  requestBootTarget(target);
  delay(40);
  ESP.restart();
}
