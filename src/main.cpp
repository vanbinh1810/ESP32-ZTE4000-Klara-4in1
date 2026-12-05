/*
 * ============================================================================
 *  FIRMWARE TICH HOP 4-TRONG-1 CHO ESP32-2432S028R (CYD 2.8" ILI9341 & ST7789)
 *  Binh Ebike Hue : 0869924488
 * ============================================================================
 *  Ket hop tron ven 2 phan mem tren 1 mach ESP32 2.8" duy nhat:
 *    1) Bo Dieu Khien Sac ZTE ZXD4000 + JK BMS BLE + Web LAN + 4G MQTT + OTA
 *    2) Mo Toc & Tinh Chinh IC LingBo FOC (UART 9600/19200, 19 file .foc san)
 *    3) Chan Doan & Live BMS Pin VinFast Pack B / LFP (CAN 500K/250K UDS)
 *    4) Doc Cell/Chu Ky, Reset Loi & Test LED Pin Makita 18V LXT (1-Wire OBI)
 *
 *  Dac diem kien truc & giao dien v4.1:
 *    - Giao dien TFT_eSPI tuong phan cao (OLED Slate), nut bam lon (34-96px),
 *      phan trang ro rang, khong dung thanh cuon nho kho cham.
 *    - Driver cam ung CydTouch XPT2046 bit-bang 12-bit: tu nhan truc swapXY,
 *      ke thua cau hinh cam ung co san tren mach, chong nhay dup khi chuyen trang.
 *    - Co lap RAM theo che do: Che do Sac ZTE danh tron >100 KB Heap cho
 *      Wi-Fi + NimBLE + TLS OTA; Che do Menu & Cong cu EV tat Wi-Fi/BLE de
 *      chuyen qua lai tuc thi (<10ms) va xung 1-Wire Makita chinh xac micro-giay.
 *    - Cong CN1 (GPIO 22 & GPIO 27) ho tro dao chan 22 <-> 27 ngay tren man hinh.
 * ============================================================================
 */

#include <Arduino.h>
#include <esp_system.h>
#include "shared_hw.h"
#include "zte_mode.h"
#include "ev_tools_mode.h"

TFT_eSPI tft = TFT_eSPI();
Preferences prefs;

static bool g_runningZte = false;

void setup() {
  Serial.begin(115200);

  // Khoa an toan chan Quat PWM (GPIO 26) o muc LOW khi khong o che do Sac ZTE
  pinMode(FAN_PWM_PIN, OUTPUT);
  digitalWrite(FAN_PWM_PIN, LOW);

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, HIGH);

  CydTouch::initPins();
  CydTouch::loadCalibration();

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(UiCol::BG);

  bool forceMenuByBtn = false;
  if (digitalRead(BOOT_BTN_PIN) == LOW) {
    uint32_t t0 = millis();
    while (digitalRead(BOOT_BTN_PIN) == LOW && (millis() - t0 < 900)) {
      delay(20);
    }
    if (millis() - t0 >= 850) {
      CydTouch::runCalibration();
      forceMenuByBtn = true;
    } else if (millis() - t0 >= 120) {
      forceMenuByBtn = true; // Bam nhanh nut BOOT luc bat nguon -> vao thang Menu 4-in-1
    }
  }

  BootTarget target = readAndClearBootTarget();
  esp_reset_reason_t rst = esp_reset_reason();
  bool crashedLastBoot = (rst == ESP_RST_PANIC || rst == ESP_RST_INT_WDT ||
                          rst == ESP_RST_TASK_WDT || rst == ESP_RST_WDT);

  if (forceMenuByBtn || crashedLastBoot) {
    target = BOOT_FORCE_MENU;
  } else if (target == BOOT_DEFAULT) {
    target = getAutoBootZte() ? BOOT_ZTE : BOOT_FORCE_MENU;
  }

  Serial.printf("[BOOT] rst=%d target=%d calValid=%d swapXY=%d cal=(%d..%d, %d..%d)\n",
                (int)rst, (int)target, (int)CydTouch::calValid, (int)CydTouch::swapXY,
                CydTouch::calX1, CydTouch::calX2, CydTouch::calY1, CydTouch::calY2);

  if (target == BOOT_ZTE) {
    g_runningZte = true;
    ZteApp::setupZteMode();
  } else {
    g_runningZte = false;
    EvTools::setupEvTools(target);
  }
}

void loop() {
  if (g_runningZte) {
    ZteApp::loopZteMode();
  } else {
    EvTools::loopEvTools();
  }
}
