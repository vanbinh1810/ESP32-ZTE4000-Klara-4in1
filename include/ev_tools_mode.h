#pragma once

#include <Arduino.h>
#include <esp_system.h>
#include "driver/twai.h"
#include "driver/gpio.h"
#include "foc_presets.h"
#include "shared_hw.h"

namespace EvTools {

#define EV_PIN_27  27
#define EV_PIN_22  22

enum ToolMode {
  TMODE_MENU   = 0,
  TMODE_LINGBO = 1,
  TMODE_PACKB  = 2,
  TMODE_MAKITA = 3
};

static ToolMode g_tmode = TMODE_MENU;
static HardwareSerial LingBoSerial(2);

static bool   lb_pinSwap = false; // false: TX=27, RX=22 | true: TX=22, RX=27
static bool   pb_pinSwap = false; // false: CTX=27, CRX=22 | true: CTX=22, CRX=27
static String g_statusMsg = "San sang";
static uint16_t g_statusCol = UiCol::YELLOW;

static void loadToolPinPrefs() {
  prefs.begin("evtool", true);
  lb_pinSwap = prefs.getBool("lbSwap", false);
  pb_pinSwap = prefs.getBool("pbSwap", false);
  prefs.end();
}

static void saveToolPinPrefs() {
  prefs.begin("evtool", false);
  prefs.putBool("lbSwap", lb_pinSwap);
  prefs.putBool("pbSwap", pb_pinSwap);
  prefs.end();
}

static void drawToolTopBar() {
  tft.fillRect(0, 0, SCREEN_W, 25, UiCol::HEADER);
  tft.drawFastHLine(0, 24, SCREEN_W, UiCol::BORDER);
  tft.setTextDatum(ML_DATUM);
  tft.setTextPadding(310);
  tft.setTextColor(g_statusCol, UiCol::HEADER);
  tft.drawString(g_statusMsg, 6, 12, 2);
  tft.setTextPadding(0);
}

static void setStatus(const char *msg, uint16_t col = UiCol::YELLOW) {
  Serial.println(msg);
  g_statusMsg = msg;
  g_statusCol = col;
  if (g_tmode != TMODE_MENU) {
    drawToolTopBar();
  }
}

static void drawToolBottomNav(uint8_t activeIdx, const char* t0, const char* t1, const char* t2) {
  tft.fillRect(0, 203, SCREEN_W, 37, UiCol::BG);
  const char* labels[3] = { t0, t1, t2 };
  for (int i = 0; i < 3; i++) {
    int x = 2 + i * 80;
    uint16_t bg = (activeIdx == i) ? UiCol::BTN_BLUE : UiCol::NAV_IDLE;
    uint16_t bd = (activeIdx == i) ? UiCol::CYAN : UiCol::BORDER;
    uiDrawBtn(x, 204, 77, 35, bg, labels[i], 2, UiCol::TEXT, bd);
  }
  uiDrawBtn(242, 204, 76, 35, UiCol::BTN_ORANGE, "MENU", 2, UiCol::TEXT, 0xFFFF);
}

static void drawMainMenu();

// ============================================================================
//  CHE DO 2: MO TOC & CHINH IC LINGBO FOC (GIAO DIEN NUT LON, PHAN TRANG RO)
// ============================================================================
#define LB_START_BYTE       0x66
#define LB_CMD_ECHO         0x02
#define LB_CMD_STORE_OK     0x03
#define LB_CMD_STORE_ERR    0x04
#define LB_CMD_READ_B0      0x10
#define LB_CMD_READ_B1      0x14
#define LB_CMD_READ_B2      0x18
#define LB_CMD_WRITE_B0     0x20
#define LB_CMD_WRITE_B1     0x24
#define LB_CMD_WRITE_B2     0x28
#define LB_CMD_CONNECT_V121 0x40
#define LB_CMD_LCDMETERS    0x42
#define LB_CMD_STORE_FLASH  0x80

enum LbJobType { LB_JOB_NONE = 0, LB_JOB_READ_IC, LB_JOB_WRITE_RAM, LB_JOB_WRITE_FLASH };

static uint8_t   lb_tab          = 0; // 0: FILE, 1: CHINH, 2: LIVE
static uint8_t   lb_filePage     = 0; // 3 file / trang -> 7 trang
static uint8_t   lb_tunePage     = 0; // 4 trang x 2-3 thong so to ro
static bool      lb_confirmModal = false;

static bool      lb_isV121       = true;
static uint32_t  lb_baud         = 9600;
static uint8_t   lb_focBuf[1024];
static uint8_t   lb_crcHi[256];
static uint8_t   lb_crcLo[256];
static bool      lb_livePoll     = false;
static uint32_t  lb_lastPollMs   = 0;
static uint8_t   lb_rxBuf[256];
static uint16_t  lb_rxLen        = 0;
static uint32_t  lb_lastRxByteMs = 0;
static uint8_t   lb_selIdx       = 0;
static String    lb_selName      = "";

static float     lb_liveVolt     = 0.0f;
static float     lb_liveCurr     = 0.0f;
static uint32_t  lb_liveRpm      = 0;
static uint8_t   lb_liveTemp     = 0;
static uint8_t   lb_liveErr      = 0;
static bool      lb_liveValid    = false;

static LbJobType lb_job          = LB_JOB_NONE;
static uint8_t   lb_jobStep      = 0;
static uint8_t   lb_jobRetries   = 0;
static uint32_t  lb_jobStepMs    = 0;
static bool      lb_jobAcked     = false;
static uint8_t   lb_expectCmd    = 0;
static uint8_t   lb_gotReadMask  = 0;
static bool      lb_gotAnyRx     = false;

// 10 thong so chinh IC
static int32_t   lb_pCurr   = 45;
static int32_t   lb_pPhase  = 400;
static int32_t   lb_pRpm    = 1000;
static int32_t   lb_pPoles  = 28;
static int32_t   lb_pSpdHi  = 115;
static int32_t   lb_pSpdMid = 61;
static int32_t   lb_pSpdLo  = 61;
static int32_t   lb_pEbs    = 30;
static int32_t   lb_pUv     = 420;
static int32_t   lb_pSoftUv = 440;

static void lb_openSerial() {
  int8_t txPin = lb_pinSwap ? EV_PIN_22 : EV_PIN_27;
  int8_t rxPin = lb_pinSwap ? EV_PIN_27 : EV_PIN_22;
  LingBoSerial.end();
  delay(10);
  LingBoSerial.begin(lb_baud, SERIAL_8N1, rxPin, txPin);
}

static void lb_initCRCTables() {
  for (uint16_t i = 0; i < 256; i++) {
    uint16_t crc = i;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
    lb_crcHi[i] = (uint8_t)(crc & 0xFF);
    lb_crcLo[i] = (uint8_t)((crc >> 8) & 0xFF);
  }
}

static void lb_calcCRC16(const uint8_t *buf, uint8_t len, uint8_t &hi, uint8_t &lo) {
  hi = 0xFF; lo = 0xFF;
  for (uint8_t i = 0; i < len; i++) {
    uint8_t idx = hi ^ buf[i];
    hi = lo ^ lb_crcHi[idx];
    lo = lb_crcLo[idx];
  }
}

static uint16_t lb_readU16(uint16_t o) {
  return ((uint16_t)lb_focBuf[o] << 8) | lb_focBuf[o + 1];
}

static void lb_writeU16(uint16_t o, uint16_t v) {
  lb_focBuf[o]     = (uint8_t)(v >> 8);
  lb_focBuf[o + 1] = (uint8_t)(v & 0xFF);
}

static void lb_bufToParams() {
  lb_pCurr   = constrain((int32_t)lb_readU16(0x20E), 10, 150);
  lb_pPhase  = constrain((int32_t)lb_readU16(0x210), 50, 600);
  lb_pRpm    = constrain((int32_t)lb_readU16(0x208), 100, 9000);
  lb_pPoles  = constrain((int32_t)lb_readU16(0x204), 2, 40);
  lb_pSpdHi  = constrain((int32_t)lb_readU16(0x105), 50, 160);
  lb_pSpdMid = constrain((int32_t)lb_focBuf[0x107],  20, 130);
  lb_pSpdLo  = constrain((int32_t)lb_focBuf[0x108],  15, 100);
  lb_pEbs    = constrain((int32_t)lb_readU16(0x112), 0, 80);
  lb_pUv     = constrain((int32_t)lb_readU16(0x114), 300, 850);
  lb_pSoftUv = constrain((int32_t)lb_readU16(0x116), 310, 880);
  if (lb_pSoftUv < lb_pUv + 10) lb_pSoftUv = lb_pUv + 10;
}

static void lb_paramsToBuf() {
  if (lb_pSoftUv < lb_pUv + 10) lb_pSoftUv = lb_pUv + 10;
  lb_writeU16(0x20E, (uint16_t)lb_pCurr);
  lb_writeU16(0x210, (uint16_t)lb_pPhase);
  lb_writeU16(0x208, (uint16_t)lb_pRpm);
  lb_writeU16(0x204, (uint16_t)lb_pPoles);
  lb_writeU16(0x105, (uint16_t)lb_pSpdHi);
  lb_focBuf[0x107] = (uint8_t)lb_pSpdMid;
  lb_focBuf[0x108] = (uint8_t)lb_pSpdLo;
  lb_writeU16(0x112, (uint16_t)lb_pEbs);
  lb_writeU16(0x114, (uint16_t)lb_pUv);
  lb_writeU16(0x116, (uint16_t)lb_pSoftUv);
}

static void lb_loadPreset(uint8_t idx) {
  if (idx >= FOC_PRESET_COUNT) return;
  lb_selIdx = idx;
  memcpy_P(lb_focBuf, FOC_PRESETS[idx].data, 1024);
  lb_selName = FOC_PRESETS[idx].name;
  lb_bufToParams();
}

static void lb_sendFrame(uint8_t cmd, const uint8_t *payload, uint8_t len) {
  uint8_t frame[260];
  uint16_t total = 0;
  if (lb_isV121) {
    uint8_t seed = (cmd == LB_CMD_CONNECT_V121 || cmd == LB_CMD_LCDMETERS)
                     ? 0x00 : (uint8_t)(esp_random() & 0xFF);
    frame[0] = LB_START_BYTE; frame[1] = cmd; frame[2] = len; frame[3] = seed;
    if (len > 0 && payload) memcpy(&frame[4], payload, len);
    uint8_t hi, lo;
    lb_calcCRC16(frame, (uint8_t)(len + 4), hi, lo);
    frame[len + 4] = hi;
    frame[len + 5] = lo;
    if (len > 0) {
      uint8_t key = lb_crcLo[lb_crcHi[seed]];
      for (uint8_t i = 0; i < len; i++) frame[4 + i] = (uint8_t)(frame[4 + i] + key);
    }
    total = len + 6;
  } else {
    frame[0] = LB_START_BYTE; frame[1] = cmd; frame[2] = len;
    if (len > 0 && payload) memcpy(&frame[3], payload, len);
    uint8_t sum = 0;
    for (uint16_t i = 0; i < len + 3; i++) sum = (uint8_t)(sum + frame[i]);
    frame[len + 3] = sum;
    total = len + 4;
  }
  LingBoSerial.write(frame, total);
  LingBoSerial.flush();
}

static const char *lb_faultStr(uint8_t st) {
  switch (st) {
    case 0: return "IC TOT (0 LOI)";
    case 1: return "LOI: KET DONG CO";
    case 2: return "LOI: TAY GA";
    case 3: return "LOI: HALL DONG CO";
    case 4: return "LOI: THAP AP (UV)";
    case 5: return "LOI: MOSFET";
    case 6: return "LOI: QUA NHIET IC";
    case 7: return "LOI: QUA DONG";
    case 8: return "LOI: QUA AP (OV)";
    default: return "LOI KHAC";
  }
}

static void lb_renderLiveValues();
static void lb_renderScreen();

static void lb_handlePacket(uint8_t cmd, const uint8_t *p, uint8_t len) {
  lb_gotAnyRx = true;
  if (cmd == LB_CMD_LCDMETERS && len >= 6) {
    uint16_t tsns = 0;
    if (len >= 11) {
      lb_liveVolt = (((uint16_t)p[7] << 8) | p[8]) / 10.0f;
      lb_liveCurr = (((uint16_t)p[9] << 8) | p[10]) / 10.0f;
      tsns        = ((uint16_t)p[2] << 8) | p[3];
      lb_liveTemp = p[1];
      lb_liveErr  = p[4];
      lb_liveValid = true;
    } else {
      tsns        = ((uint16_t)p[1] << 8) | p[2];
      lb_liveErr  = p[5];
      lb_liveValid = true;
    }
    lb_liveRpm = (tsns > 0 && tsns < 60000) ? (60000UL / tsns) : 0;
    if (lb_tab == 2 && !lb_confirmModal) lb_renderLiveValues();
    if (lb_job == LB_JOB_NONE) setStatus("LingBo Live OK!", UiCol::GREEN_TXT);
  } else if (cmd == LB_CMD_STORE_OK) {
    lb_job = LB_JOB_NONE;
    setStatus("LUU FLASH THANH CONG (0x03)!", UiCol::GREEN_TXT);
  } else if (cmd == LB_CMD_STORE_ERR) {
    lb_job = LB_JOB_NONE;
    setStatus("LOI LUU FLASH (0x04)!", UiCol::RED_TXT);
  } else if ((cmd == LB_CMD_READ_B0 || cmd == LB_CMD_READ_B1 || cmd == LB_CMD_READ_B2 ||
              cmd == 0x11 || cmd == 0x12) && len == 32) {
    uint16_t off = 0x000;
    if (cmd == LB_CMD_READ_B1 || cmd == 0x11) off = 0x100;
    else if (cmd == LB_CMD_READ_B2 || cmd == 0x12) off = 0x200;
    if (off == 0x000) lb_gotReadMask |= 0x01;
    else if (off == 0x100) lb_gotReadMask |= 0x02;
    else if (off == 0x200) lb_gotReadMask |= 0x04;
    memcpy(&lb_focBuf[off], p, 32);
    lb_selName = "<Du lieu doc tu IC>";
    lb_bufToParams();
    if (lb_expectCmd == cmd || (off == 0x100 && lb_expectCmd == LB_CMD_READ_B1) ||
        (off == 0x200 && lb_expectCmd == LB_CMD_READ_B2)) {
      lb_jobAcked = true;
    }
    char m[48];
    snprintf(m, sizeof(m), "Da doc khoi 0x%03X tu IC...", off);
    setStatus(m, UiCol::CYAN);
  } else if (cmd == LB_CMD_ECHO || cmd == LB_CMD_CONNECT_V121 ||
             cmd == LB_CMD_WRITE_B0 || cmd == LB_CMD_WRITE_B1 || cmd == LB_CMD_WRITE_B2) {
    if (lb_expectCmd == cmd) lb_jobAcked = true;
  }
}

static void lb_pollRx() {
  if (lb_rxLen > 0 && (millis() - lb_lastRxByteMs > 80)) lb_rxLen = 0;
  while (LingBoSerial.available()) {
    uint8_t b = (uint8_t)LingBoSerial.read();
    lb_lastRxByteMs = millis();
    if (lb_rxLen == 0 && b != LB_START_BYTE) continue;
    if (lb_rxLen < sizeof(lb_rxBuf)) lb_rxBuf[lb_rxLen++] = b;
    else { lb_rxLen = 0; continue; }

    if (lb_isV121 && lb_rxLen >= 6) {
      uint8_t plen = lb_rxBuf[2];
      if (plen > 64) { lb_rxLen = 0; continue; }
      if (lb_rxLen >= (uint16_t)plen + 6) {
        uint8_t plain[64], chk[70], hi, lo;
        uint8_t key = lb_crcLo[lb_crcHi[lb_rxBuf[3]]];
        for (uint8_t i = 0; i < plen; i++) plain[i] = (uint8_t)(lb_rxBuf[4 + i] - key);
        memcpy(chk, lb_rxBuf, 4);
        if (plen > 0) memcpy(&chk[4], plain, plen);
        lb_calcCRC16(chk, (uint8_t)(plen + 4), hi, lo);
        if (hi == lb_rxBuf[plen + 4] && lo == lb_rxBuf[plen + 5]) {
          lb_handlePacket(lb_rxBuf[1], plain, plen);
        } else setStatus("Loi CRC16 RX!", UiCol::RED_TXT);
        lb_rxLen = 0;
      }
    } else if (!lb_isV121 && lb_rxLen >= 4) {
      uint8_t plen = lb_rxBuf[2];
      if (plen > 64) { lb_rxLen = 0; continue; }
      if (lb_rxLen >= (uint16_t)plen + 4) {
        uint8_t sum = 0;
        for (uint16_t i = 0; i < (uint16_t)plen + 3; i++) sum = (uint8_t)(sum + lb_rxBuf[i]);
        if (sum == lb_rxBuf[plen + 3]) lb_handlePacket(lb_rxBuf[1], &lb_rxBuf[3], plen);
        else setStatus("Loi Sum8 RX!", UiCol::RED_TXT);
        lb_rxLen = 0;
      }
    }
  }
}

static void lb_startJob(LbJobType job) {
  if (lb_job != LB_JOB_NONE) { setStatus("Dang xu ly...", UiCol::ORANGE_TXT); return; }
  if (job == LB_JOB_WRITE_RAM || job == LB_JOB_WRITE_FLASH) lb_paramsToBuf();
  lb_job = job; lb_jobStep = 0; lb_jobRetries = 0;
  lb_jobAcked = false; lb_jobStepMs = 0; lb_expectCmd = 0;
  lb_gotReadMask = 0; lb_gotAnyRx = false;
}

static void lb_stepJob() {
  if (lb_job == LB_JOB_NONE) return;
  uint32_t now = millis();

  if (lb_job == LB_JOB_READ_IC) {
    static const uint8_t cmds[4] = { 0, LB_CMD_READ_B0, LB_CMD_READ_B1, LB_CMD_READ_B2 };
    if (lb_jobStepMs == 0) {
      uint8_t cmd = (lb_jobStep == 0) ? (lb_isV121 ? LB_CMD_CONNECT_V121 : LB_CMD_ECHO) : cmds[lb_jobStep];
      if (lb_jobRetries == 1) {
        if (lb_jobStep == 2) cmd = 0x11;
        else if (lb_jobStep == 3) cmd = 0x12;
      }
      lb_expectCmd = cmd; lb_jobAcked = false; lb_jobStepMs = now;
      lb_sendFrame(cmd, nullptr, 0);
      setStatus(lb_jobStep == 0 ? "Ket noi IC LingBo..." : "Dang doc du lieu IC...", UiCol::CYAN);
      return;
    }
    if (lb_jobAcked || (now - lb_jobStepMs >= 160)) {
      if (!lb_jobAcked && lb_jobStep > 0 && lb_jobRetries < 1) {
        lb_jobRetries++; lb_jobStepMs = 0; return;
      }
      lb_jobRetries = 0; lb_jobStep++; lb_jobStepMs = 0;
      if (lb_jobStep >= 4) {
        lb_job = LB_JOB_NONE;
        if (lb_gotReadMask == 0x07) {
          setStatus("DOC DU 3/3 KHOI TU IC OK!", UiCol::GREEN_TXT);
          lb_tab = 1;
          lb_renderScreen();
        } else if (lb_gotReadMask != 0) {
          setStatus("Chi doc duoc 1 phan (kiem tra day S1)!", UiCol::ORANGE_TXT);
        } else {
          setStatus("KHONG PHAN HOI! Kiem tra S1 / bam Dao TX-RX", UiCol::RED_TXT);
        }
      }
    }
    return;
  }

  static const uint8_t  wCmds[3] = { LB_CMD_WRITE_B0, LB_CMD_WRITE_B1, LB_CMD_WRITE_B2 };
  static const uint16_t wOffs[3] = { 0x000, 0x100, 0x200 };

  if (lb_jobStep == 0) {
    if (lb_jobStepMs == 0) {
      uint8_t cmd = lb_isV121 ? LB_CMD_CONNECT_V121 : LB_CMD_ECHO;
      lb_expectCmd = cmd; lb_jobAcked = false; lb_jobStepMs = now;
      lb_sendFrame(cmd, nullptr, 0);
      setStatus("Danh thuc IC LingBo...", UiCol::CYAN);
    } else if (lb_jobAcked || (now - lb_jobStepMs >= 100)) {
      lb_jobStep = 1; lb_jobStepMs = 0;
    }
  } else if (lb_jobStep >= 1 && lb_jobStep <= 3) {
    uint8_t idx = lb_jobStep - 1;
    if (lb_jobStepMs == 0) {
      lb_expectCmd = wCmds[idx]; lb_jobAcked = false; lb_jobStepMs = now;
      lb_sendFrame(wCmds[idx], &lb_focBuf[wOffs[idx]], 32);
      char m[48]; snprintf(m, sizeof(m), "Ghi RAM khoi %u/3...", idx + 1);
      setStatus(m, UiCol::CYAN);
    } else if (lb_jobAcked || (now - lb_jobStepMs >= 130)) {
      lb_jobStep++; lb_jobStepMs = 0;
      if (lb_job == LB_JOB_WRITE_RAM && lb_jobStep > 3) {
        lb_job = LB_JOB_NONE;
        setStatus(lb_gotAnyRx ? "GHI 3/3 KHOI RAM OK!" : "Da phat 3 khoi RAM (chua thay ACK)",
                  lb_gotAnyRx ? UiCol::GREEN_TXT : UiCol::ORANGE_TXT);
      }
    }
  } else if (lb_jobStep == 4) {
    if (lb_jobStepMs == 0) lb_jobStepMs = now;
    else if (now - lb_jobStepMs >= 180) {
      lb_expectCmd = LB_CMD_STORE_OK; lb_jobAcked = false;
      lb_jobStep = 5; lb_jobStepMs = now;
      lb_sendFrame(LB_CMD_STORE_FLASH, nullptr, 0);
      setStatus("Dang luu Flash vinh vien (0x80)...", UiCol::YELLOW);
    }
  } else if (lb_jobStep == 5) {
    if (now - lb_jobStepMs >= 650) {
      lb_job = LB_JOB_NONE;
      setStatus(lb_gotAnyRx ? "Da gui Luu Flash OK!" : "IC KHONG PHAN HOI! Kiem tra S1",
                lb_gotAnyRx ? UiCol::GREEN_TXT : UiCol::RED_TXT);
    }
  }
}

static void lb_drawTuneRow(int y, const char* label, const char* valStr) {
  uiDrawCard(6, y, 308, 40, UiCol::CARD, UiCol::BORDER);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::TEXT, UiCol::CARD);
  tft.drawString(label, 12, y + 20, 2);

  uiDrawBtn(142, y + 3, 46, 34, UiCol::BTN_GRAY, "-", 4, UiCol::TEXT, UiCol::BORDER);
  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(72);
  tft.setTextColor(UiCol::CYAN, UiCol::CARD);
  tft.drawString(valStr, 226, y + 20, 2);
  tft.setTextPadding(0);
  uiDrawBtn(264, y + 3, 46, 34, UiCol::BTN_BLUE, "+", 4, UiCol::TEXT, UiCol::CYAN);
}

static void lb_renderLiveValues() {
  char b[36];
  uiDrawCard(6, 28, 150, 38, UiCol::CARD, UiCol::BORDER);
  uiDrawCard(164, 28, 150, 38, UiCol::CARD, UiCol::BORDER);
  uiDrawCard(6, 70, 150, 38, UiCol::CARD, UiCol::BORDER);
  uiDrawCard(164, 70, 150, 38, UiCol::CARD, UiCol::BORDER);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::MUTED, UiCol::CARD);
  tft.drawString("AP:", 12, 47, 2);
  tft.drawString("DONG:", 170, 47, 2);
  tft.drawString("RPM:", 12, 89, 2);
  tft.drawString("NHIET:", 170, 89, 2);

  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(UiCol::GREEN_TXT, UiCol::CARD);
  if (lb_liveValid) snprintf(b, sizeof(b), "%.1f V", lb_liveVolt); else snprintf(b, sizeof(b), "--.- V");
  tft.drawString(b, 148, 47, 2);

  tft.setTextColor(UiCol::CYAN, UiCol::CARD);
  if (lb_liveValid) snprintf(b, sizeof(b), "%.1f A", lb_liveCurr); else snprintf(b, sizeof(b), "--.- A");
  tft.drawString(b, 306, 47, 2);

  tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
  if (lb_liveValid) snprintf(b, sizeof(b), "%lu", (unsigned long)lb_liveRpm); else snprintf(b, sizeof(b), "---");
  tft.drawString(b, 148, 89, 2);

  tft.setTextColor(UiCol::TEXT, UiCol::CARD);
  if (lb_liveValid) snprintf(b, sizeof(b), "%u C", lb_liveTemp); else snprintf(b, sizeof(b), "-- C");
  tft.drawString(b, 306, 89, 2);

  uint16_t stBg = (!lb_liveValid) ? UiCol::CARD2 : (lb_liveErr == 0 ? UiCol::BTN_GREEN : UiCol::BTN_RED);
  uiDrawCard(6, 111, 308, 24, stBg, UiCol::BORDER);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(UiCol::TEXT, stBg);
  tft.drawString(lb_liveValid ? lb_faultStr(lb_liveErr) : "TRANG THAI: CHO DOC TU IC", 160, 123, 2);
}

static void lb_renderScreen() {
  tft.fillRect(0, 25, SCREEN_W, 178, UiCol::BG);
  drawToolTopBar();
  drawToolBottomNav(lb_tab, "FILE", "CHINH", "LIVE");

  if (lb_confirmModal) {
    uiDrawCard(10, 32, 300, 164, UiCol::CARD, UiCol::RED_TXT);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString("XAC NHAN LUU VINH VIEN VAO IC?", 160, 52, 2);
    tft.setTextColor(UiCol::TEXT, UiCol::CARD);
    tft.drawString(lb_selName.substring(0, 28), 160, 78, 2);
    char inf[56];
    snprintf(inf, sizeof(inf), "Dong: %ldA | Max: %ld RPM | UV: %.1fV",
             (long)lb_pCurr, (long)lb_pRpm, lb_pUv / 10.0f);
    tft.setTextColor(UiCol::CYAN, UiCol::CARD);
    tft.drawString(inf, 160, 104, 2);

    uiDrawBtn(20,  134, 132, 50, UiCol::BTN_GRAY, "HUY BO", 2);
    uiDrawBtn(168, 134, 132, 50, UiCol::BTN_RED,  "LUU FLASH!", 2);
    return;
  }

  if (lb_tab == 0) {
    // 3 file .foc moi trang, cao 32px, chu Font 2 cuc ro
    uint8_t totalPages = (FOC_PRESET_COUNT + 2) / 3;
    uint8_t base = lb_filePage * 3;
    for (uint8_t r = 0; r < 3; r++) {
      uint8_t idx = base + r;
      int y = 28 + r * 35;
      if (idx < FOC_PRESET_COUNT) {
        bool sel = (idx == lb_selIdx);
        uint16_t bg = sel ? UiCol::BTN_GREEN : UiCol::CARD;
        uint16_t bd = sel ? UiCol::YELLOW : UiCol::BORDER;
        uiDrawCard(6, y, 308, 32, bg, bd);
        tft.setTextDatum(ML_DATUM);
        tft.setTextColor(UiCol::TEXT, bg);
        char nm[36];
        snprintf(nm, sizeof(nm), "%s%u. %s", sel ? "> " : "", idx + 1, FOC_PRESETS[idx].name);
        tft.drawString(nm, 12, y + 16, 2);
      }
    }

    char sum[64];
    snprintf(sum, sizeof(sum), "%ldA | Pha %ldA | %ld RPM | UV %.1fV",
             (long)lb_pCurr, (long)lb_pPhase, (long)lb_pRpm, lb_pUv / 10.0f);
    uiDrawCard(6, 134, 308, 24, UiCol::CARD2, UiCol::BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::CYAN, UiCol::CARD2);
    tft.drawString(sum, 160, 146, 2);

    char pgLbl[16];
    snprintf(pgLbl, sizeof(pgLbl), "%u/%u >", lb_filePage + 1, totalPages);
    uiDrawBtn(6,   162, 56, 38, UiCol::BTN_GRAY, "<",      4);
    uiDrawBtn(66,  162, 66, 38, UiCol::BTN_GRAY, pgLbl,    2);
    uiDrawBtn(136, 162, 86, 38, UiCol::BTN_BLUE, "GHI RAM",2);
    uiDrawBtn(226, 162, 88, 38, UiCol::BTN_RED,  "FLASH",  2);
  }
  else if (lb_tab == 1) {
    char v0[20], v1[20], v2[20];
    if (lb_tunePage == 0) {
      snprintf(v0, sizeof(v0), "%ld A", (long)lb_pCurr);
      snprintf(v1, sizeof(v1), "%ld A", (long)lb_pPhase);
      snprintf(v2, sizeof(v2), "%ld",   (long)lb_pRpm);
      lb_drawTuneRow(28,  "Dong tong", v0);
      lb_drawTuneRow(71,  "Dong pha",  v1);
      lb_drawTuneRow(114, "Max RPM",   v2);
    } else if (lb_tunePage == 1) {
      snprintf(v0, sizeof(v0), "%ld %%", (long)lb_pSpdHi);
      snprintf(v1, sizeof(v1), "%ld %%", (long)lb_pSpdMid);
      snprintf(v2, sizeof(v2), "%ld %%", (long)lb_pSpdLo);
      lb_drawTuneRow(28,  "Toc Cao",   v0);
      lb_drawTuneRow(71,  "Toc Trung", v1);
      lb_drawTuneRow(114, "Toc Thap",  v2);
    } else if (lb_tunePage == 2) {
      snprintf(v0, sizeof(v0), "%.1f V", lb_pUv / 10.0f);
      snprintf(v1, sizeof(v1), "%.1f V", lb_pSoftUv / 10.0f);
      snprintf(v2, sizeof(v2), "%ld A",  (long)lb_pEbs);
      lb_drawTuneRow(28,  "Cat UV",    v0);
      lb_drawTuneRow(71,  "Hoi UV",    v1);
      lb_drawTuneRow(114, "Phanh EBS", v2);
    } else {
      snprintf(v0, sizeof(v0), "%ld cap", (long)lb_pPoles);
      lb_drawTuneRow(28, "Cap cuc PP", v0);
      uiDrawCard(6, 74, 308, 80, UiCol::CARD, UiCol::BORDER);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
      tft.drawString("FILE DANG CHINH:", 160, 94, 2);
      tft.setTextColor(UiCol::TEXT, UiCol::CARD);
      tft.drawString(lb_selName.substring(0, 30), 160, 118, 2);
      tft.setTextColor(UiCol::MUTED, UiCol::CARD);
      tft.drawString("Giu nut - / + de tang giam nhanh", 160, 140, 2);
    }

    char pg[16];
    snprintf(pg, sizeof(pg), "%u/4 >", lb_tunePage + 1);
    uiDrawBtn(6,   160, 56, 39, UiCol::BTN_GRAY, "<",       4);
    uiDrawBtn(66,  160, 66, 39, UiCol::BTN_GRAY, pg,        2);
    uiDrawBtn(136, 160, 86, 39, UiCol::BTN_BLUE, "GHI RAM", 2);
    uiDrawBtn(226, 160, 88, 39, UiCol::BTN_RED,  "FLASH",   2);
  }
  else {
    lb_renderLiveValues();
    uiDrawBtn(6,   138, 98,  30, UiCol::BTN_BLUE, "DOC IC", 2);
    uiDrawBtn(108, 138, 102, 30, lb_livePoll ? UiCol::BTN_GREEN : UiCol::BTN_GRAY, lb_livePoll ? "LIVE: ON" : "LIVE: OFF", 2);
    uiDrawBtn(214, 138, 100, 30, UiCol::BTN_PURPLE, lb_isV121 ? "v121 CRC" : "Gen2 Sum", 2);

    uiDrawBtn(6,   171, 98,  29, UiCol::BTN_GRAY, lb_baud == 9600 ? "9600 bps" : "19200", 2);
    uiDrawBtn(108, 171, 108, 29, UiCol::BTN_TEAL, lb_pinSwap ? "TX22/RX27" : "TX27/RX22", 2);
    uiDrawBtn(220, 171, 94,  29, UiCol::BTN_ORANGE, "PING", 2);
  }
}

static void lb_adjustParam(uint8_t row, int dir) {
  if (lb_tunePage == 0) {
    if (row == 0) lb_pCurr  = constrain(lb_pCurr  + dir * 1,  10, 150);
    if (row == 1) lb_pPhase = constrain(lb_pPhase + dir * 10, 50, 600);
    if (row == 2) lb_pRpm   = constrain(lb_pRpm   + dir * 25, 100, 9000);
  } else if (lb_tunePage == 1) {
    if (row == 0) lb_pSpdHi  = constrain(lb_pSpdHi  + dir * 5, 50, 160);
    if (row == 1) lb_pSpdMid = constrain(lb_pSpdMid + dir * 5, 20, 130);
    if (row == 2) lb_pSpdLo  = constrain(lb_pSpdLo  + dir * 5, 15, 100);
  } else if (lb_tunePage == 2) {
    if (row == 0) { lb_pUv = constrain(lb_pUv + dir * 5, 300, 850); if (lb_pSoftUv < lb_pUv + 10) lb_pSoftUv = lb_pUv + 10; }
    if (row == 1) { lb_pSoftUv = constrain(lb_pSoftUv + dir * 5, lb_pUv + 10, 880); }
    if (row == 2) lb_pEbs = constrain(lb_pEbs + dir * 2, 0, 80);
  } else {
    if (row == 0) lb_pPoles = constrain(lb_pPoles + dir * 1, 2, 40);
  }
  lb_paramsToBuf();
  lb_renderScreen();
}

static void lb_handleTouch(int x, int y, bool isRepeat) {
  if (lb_confirmModal) {
    if (isRepeat) return;
    if (inBox(x, y, 20, 134, 132, 50)) {
      lb_confirmModal = false;
      CydTouch::lockUntilRelease();
      lb_renderScreen();
    } else if (inBox(x, y, 168, 134, 132, 50)) {
      lb_confirmModal = false;
      CydTouch::lockUntilRelease();
      lb_renderScreen();
      lb_startJob(LB_JOB_WRITE_FLASH);
    }
    return;
  }

  if (y >= 203) {
    if (isRepeat) return;
    CydTouch::lockUntilRelease();
    if (x >= 240) {
      LingBoSerial.end();
      drawMainMenu();
      return;
    }
    uint8_t nt = (x < 81) ? 0 : (x < 161 ? 1 : 2);
    if (nt != lb_tab) { lb_tab = nt; lb_renderScreen(); }
    return;
  }

  if (lb_tab == 0) {
    if (isRepeat) return;
    uint8_t totalPages = (FOC_PRESET_COUNT + 2) / 3;
    for (uint8_t r = 0; r < 3; r++) {
      int ry = 28 + r * 35;
      uint8_t idx = lb_filePage * 3 + r;
      if (idx < FOC_PRESET_COUNT && inBox(x, y, 6, ry, 308, 32)) {
        lb_loadPreset(idx);
        char m[56]; snprintf(m, sizeof(m), "Chon: %s", FOC_PRESETS[idx].name);
        setStatus(m, UiCol::YELLOW);
        lb_renderScreen();
        return;
      }
    }
    if (y >= 160 && y <= 201) {
      if (x <= 64) { lb_filePage = (lb_filePage + totalPages - 1) % totalPages; lb_renderScreen(); }
      else if (x <= 133) { lb_filePage = (lb_filePage + 1) % totalPages; lb_renderScreen(); }
      else if (x <= 223) { lb_startJob(LB_JOB_WRITE_RAM); }
      else { CydTouch::lockUntilRelease(); lb_confirmModal = true; lb_renderScreen(); }
    }
  }
  else if (lb_tab == 1) {
    uint8_t maxRows = (lb_tunePage == 3) ? 1 : 3;
    for (uint8_t r = 0; r < maxRows; r++) {
      int ry = 28 + r * 43;
      if (inBox(x, y, 138, ry, 54, 40)) { lb_adjustParam(r, -1); return; }
      if (inBox(x, y, 260, ry, 54, 40)) { lb_adjustParam(r, +1); return; }
    }
    if (!isRepeat && y >= 158 && y <= 201) {
      if (x <= 64) { lb_tunePage = (lb_tunePage + 3) % 4; lb_renderScreen(); }
      else if (x <= 133) { lb_tunePage = (lb_tunePage + 1) % 4; lb_renderScreen(); }
      else if (x <= 223) { lb_startJob(LB_JOB_WRITE_RAM); }
      else { CydTouch::lockUntilRelease(); lb_confirmModal = true; lb_renderScreen(); }
    }
  }
  else {
    if (isRepeat) return;
    if (inBox(x, y, 6, 138, 98, 30)) {
      lb_startJob(LB_JOB_READ_IC);
    } else if (inBox(x, y, 108, 138, 102, 30)) {
      lb_livePoll = !lb_livePoll;
      setStatus(lb_livePoll ? "Dang doc Live (0x42)..." : "Da tat doc Live", UiCol::CYAN);
      lb_renderScreen();
    } else if (inBox(x, y, 214, 138, 100, 30)) {
      lb_isV121 = !lb_isV121;
      setStatus(lb_isV121 ? "Chuan: v121 CRC16" : "Chuan: Gen2 Sum8", UiCol::YELLOW);
      lb_renderScreen();
    } else if (inBox(x, y, 6, 171, 98, 29)) {
      lb_baud = (lb_baud == 9600) ? 19200 : 9600;
      LingBoSerial.updateBaudRate(lb_baud);
      setStatus(lb_baud == 9600 ? "UART Baud: 9600" : "UART Baud: 19200", UiCol::YELLOW);
      lb_renderScreen();
    } else if (inBox(x, y, 108, 171, 108, 29)) {
      lb_pinSwap = !lb_pinSwap;
      saveToolPinPrefs();
      lb_openSerial();
      setStatus(lb_pinSwap ? "Da dao: TX=G22, RX=G27" : "Chuan: TX=G27, RX=G22", UiCol::CYAN);
      lb_renderScreen();
    } else if (inBox(x, y, 220, 171, 94, 29)) {
      lb_sendFrame(lb_isV121 ? LB_CMD_CONNECT_V121 : LB_CMD_ECHO, nullptr, 0);
      setStatus("Da gui Ping Echo!", UiCol::CYAN);
    }
  }
}

static void startLingBoMode() {
  g_tmode = TMODE_LINGBO;
  loadToolPinPrefs();
  lb_initCRCTables();
  lb_job = LB_JOB_NONE;
  lb_livePoll = false;
  lb_liveValid = false;
  lb_confirmModal = false;
  lb_tab = 0;
  lb_rxLen = 0;
  lb_openSerial();
  lb_loadPreset(0);
  g_statusMsg = lb_pinSwap ? "LingBo UART (TX22/RX27)" : "LingBo UART (TX27/RX22)";
  g_statusCol = UiCol::YELLOW;
  CydTouch::lockUntilRelease();
  lb_renderScreen();
}

// ============================================================================
//  CHE DO 3: PIN VINFAST PACK B / LFP (GIAO DIEN TO RO, CHIA TRANG CELL)
// ============================================================================
struct PbProfile {
  const char *label;
  uint32_t txId;
  uint32_t rxId;
  bool     extAddr;
  uint8_t  txTa;
  uint8_t  rxTa;
};

static const PbProfile PB_PROFILES[4] = {
  { "PackB 6F1", 0x6F1, 0x6E2, false, 0x00, 0x00 },
  { "LFP 006",   0x006, 0x002, true,  0x02, 0x06 },
  { "OBD 7E0",   0x7E0, 0x7E8, false, 0x00, 0x00 },
  { "All 7DF",   0x7DF, 0x7E8, false, 0x00, 0x00 }
};

enum PbJobType { PB_JOB_NONE = 0, PB_JOB_READ_DTC, PB_JOB_CLEAR_DTC, PB_JOB_READ_INFO };

static uint8_t     pb_tab          = 0; // 0: DTC, 1: LIVE, 2: INFO
static uint8_t     pb_cellPage     = 0; // 0: C01..C12, 1: C13..C22
static bool        pb_showSniff    = false;

static bool        pb_canReady     = false;
static bool        pb_baud250k     = false;
static uint8_t     pb_profIdx      = 0;
static bool        pb_keepAlive    = false;
static uint32_t    pb_lastTpMs     = 0;
static uint32_t    pb_lastCanChkMs = 0;

static uint8_t     pb_isoBuf[512];
static uint16_t    pb_isoExp       = 0;
static uint16_t    pb_isoGot       = 0;
static bool        pb_isoAct       = false;
static uint32_t    pb_isoStartMs   = 0;

static PbJobType   pb_job          = PB_JOB_NONE;
static uint8_t     pb_jobStep      = 0;
static uint32_t    pb_jobStepMs    = 0;
static bool        pb_jobGotRsp    = false;
static uint8_t     pb_jobLastNrc   = 0;
static bool        pb_jobFallback  = false;
static bool        pb_jobAnyRx     = false;

static uint32_t    pb_lastLiveUiMs = 0;
static uint32_t    pb_lastBmsRxMs  = 0;
static bool        pb_bmsAlive     = false;
static bool        pb_charging     = false;
static float       pb_packV        = 0.0f;
static float       pb_packI        = 0.0f;
static uint8_t     pb_soc          = 0;
static float       pb_cells[22]    = {0};
static bool        pb_has311       = false;

static String      pb_dtcLines[5];
static uint8_t     pb_dtcLineCnt   = 0;
static String      pb_infoLines[5];
static uint8_t     pb_infoLineCnt  = 0;
static String      pb_sniffLines[6];
static uint8_t     pb_sniffCnt     = 0;

static void pb_renderScreen();
static void pb_renderLiveDynamic();

static void pb_pushSniff(const char* dir, uint32_t id, const uint8_t* d, uint8_t dlc) {
  char ln[48];
  int p = snprintf(ln, sizeof(ln), "%s %03lX:", dir, (unsigned long)id);
  for (uint8_t i = 0; i < dlc && i < 8; i++) p += snprintf(ln + p, sizeof(ln) - p, " %02X", d[i]);
  for (int i = 5; i > 0; i--) pb_sniffLines[i] = pb_sniffLines[i - 1];
  pb_sniffLines[0] = String(ln);
  if (pb_sniffCnt < 6) pb_sniffCnt++;
}

static bool pb_isRxStuckLow(gpio_num_t rxP) {
  pinMode((int)rxP, INPUT_PULLUP);
  delayMicroseconds(300);
  for (int i = 0; i < 6; i++) {
    if (digitalRead((int)rxP) == HIGH) return false;
    delayMicroseconds(500);
  }
  return true;
}

static void pb_uninstallCan() {
  if (!pb_canReady) return;
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK && st.state == TWAI_STATE_RUNNING) twai_stop();
  twai_driver_uninstall();
  pb_canReady = false;
}

static bool pb_initCan(bool use250k) {
  pb_uninstallCan();
  pb_baud250k = use250k;
  gpio_num_t txP = pb_pinSwap ? (gpio_num_t)EV_PIN_22 : (gpio_num_t)EV_PIN_27;
  gpio_num_t rxP = pb_pinSwap ? (gpio_num_t)EV_PIN_27 : (gpio_num_t)EV_PIN_22;
  if (pb_isRxStuckLow(rxP)) return false;

  twai_general_config_t gc = TWAI_GENERAL_CONFIG_DEFAULT(txP, rxP, TWAI_MODE_NORMAL);
  gc.tx_queue_len = 4;
  gc.rx_queue_len = 16;
  twai_timing_config_t tc = use250k ? (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS()
                                    : (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t fc = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&gc, &tc, &fc) == ESP_OK) {
    gpio_pullup_en(rxP);
    gpio_pulldown_dis(rxP);
    delayMicroseconds(200);
    if (twai_start() == ESP_OK) pb_canReady = true;
    else twai_driver_uninstall();
  }
  return pb_canReady;
}

static bool pb_sendRaw(uint32_t id, const uint8_t *d, uint8_t dlc) {
  if (!pb_canReady) { setStatus("CAN chua san sang (kiem tra CRX)!", UiCol::RED_TXT); return false; }
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK || st.state != TWAI_STATE_RUNNING || st.msgs_to_tx >= 2) {
    setStatus("Chua co ACK tren CAN (kiem tra day/dao CN1)", UiCol::ORANGE_TXT);
    return false;
  }
  twai_message_t m = {};
  m.identifier = id;
  m.data_length_code = dlc;
  if (!pb_bmsAlive && !pb_jobAnyRx) m.ss = 1;
  memcpy(m.data, d, dlc);
  if (twai_transmit(&m, pdMS_TO_TICKS(25)) == ESP_OK) {
    pb_pushSniff("TX", id, d, dlc);
    return true;
  }
  return false;
}

static void pb_sendSF(const uint8_t *p, uint8_t n) {
  const PbProfile &prof = PB_PROFILES[pb_profIdx];
  uint8_t f[8] = {0};
  uint8_t dlc = 8;
  if (prof.extAddr) {
    if (n > 6) n = 6;
    f[0] = prof.txTa; f[1] = n & 0x0F;
    memcpy(&f[2], p, n);
    dlc = (uint8_t)(n + 2);
  } else {
    if (n > 7) n = 7;
    f[0] = n & 0x0F;
    memcpy(&f[1], p, n);
  }
  pb_sendRaw(prof.txId, f, dlc);
}

static void pb_sendFC() {
  const PbProfile &prof = PB_PROFILES[pb_profIdx];
  if (prof.extAddr) {
    const uint8_t fc[4] = { prof.txTa, 0x30, 0x00, 0x05 };
    pb_sendRaw(prof.txId, fc, 4);
  } else {
    const uint8_t fc[8] = { 0x30, 0x00, 0x05, 0, 0, 0, 0, 0 };
    pb_sendRaw(prof.txId, fc, 8);
  }
}

static void pb_handleUds(uint32_t rxId, const uint8_t *d, uint16_t len) {
  (void)rxId;
  if (!len) return;
  uint8_t sid = d[0];
  pb_jobGotRsp = true; pb_jobAnyRx = true; pb_jobLastNrc = 0;

  if (sid == 0x7F && len >= 3) {
    pb_jobLastNrc = d[2];
    if (d[2] == 0x78) { pb_jobGotRsp = false; setStatus("BMS dang xu ly...", UiCol::CYAN); return; }
    char m[48]; snprintf(m, sizeof(m), "BMS tu choi 0x%02X (NRC 0x%02X)", d[1], d[2]);
    setStatus(m, UiCol::ORANGE_TXT);
  } else if (sid == 0x50 && len >= 2) {
    pb_keepAlive = (d[1] != 0x01);
  } else if (sid == 0x54) {
    pb_job = PB_JOB_NONE;
    pb_dtcLines[0] = "DA XOA LOI DTC THANH CONG!";
    pb_dtcLines[1] = "Bam 'DOC LOI' de kiem tra lai.";
    pb_dtcLineCnt = 2;
    setStatus("XOA LOI THANH CONG (0x54)!", UiCol::GREEN_TXT);
    if (pb_tab == 0) pb_renderScreen();
  } else if (sid == 0x51) {
    setStatus("BMS dang Reset (0x51)!", UiCol::GREEN_TXT);
  } else if (sid == 0x59 && len >= 3 && d[1] == 0x02) {
    pb_job = PB_JOB_NONE;
    uint16_t cnt = (len - 3) / 4;
    if (cnt == 0) {
      pb_dtcLines[0] = "KHONG CO MA LOI NAO (0 DTC)!";
      pb_dtcLines[1] = "He thong BMS hoat dong tot.";
      pb_dtcLineCnt = 2;
      setStatus("Pin TOT: 0 ma loi DTC!", UiCol::GREEN_TXT);
    } else {
      static const char pfx[4] = { 'P', 'C', 'B', 'U' };
      pb_dtcLineCnt = 0;
      for (uint16_t i = 0; i < cnt && pb_dtcLineCnt < 5; i++) {
        uint16_t o = 3 + i * 4;
        uint8_t b0 = d[o], b1 = d[o + 1], b2 = d[o + 2], st = d[o + 3];
        char ln[40];
        snprintf(ln, sizeof(ln), "%u) %c%u%X%02X-%02X  [St:0x%02X]",
                 i + 1, pfx[(b0 >> 6) & 3], (b0 >> 4) & 3, b0 & 0xF, b1, b2, st);
        pb_dtcLines[pb_dtcLineCnt++] = String(ln);
      }
      char h[40]; snprintf(h, sizeof(h), "Phat hien %u ma loi DTC!", cnt);
      setStatus(h, UiCol::RED_TXT);
    }
    if (pb_tab == 0) pb_renderScreen();
  } else if (sid == 0x62 && len >= 3) {
    uint16_t did = ((uint16_t)d[1] << 8) | d[2];
    const char* tag = (did == 0xF190) ? "VIN: " : (did == 0xF18C ? "SER: " : (did == 0xF191 ? "HW:  " : "SW:  "));
    String v = String(tag);
    for (uint16_t i = 3; i < len && v.length() < 30; i++) {
      if (d[i] >= 32 && d[i] <= 126) v += (char)d[i];
      else { char x[5]; snprintf(x, sizeof(x), "%02X", d[i]); v += x; }
    }
    if (pb_infoLineCnt < 5) pb_infoLines[pb_infoLineCnt++] = v;
    if (pb_tab == 2 && !pb_showSniff) pb_renderScreen();
  }
}

static void pb_decodeBmsTelemetry(const twai_message_t &rx) {
  uint32_t id = rx.identifier;
  const uint8_t *d = rx.data;
  uint8_t dlc = rx.data_length_code;
  if (id == 0x303 && dlc >= 2) {
    pb_bmsAlive = true; pb_lastBmsRxMs = millis(); pb_charging = (d[1] == 0x30);
  } else if (id == 0x309 && dlc >= 4) {
    pb_bmsAlive = true; pb_lastBmsRxMs = millis();
    pb_packV = ((((uint16_t)d[2] << 8) | d[3]) / 1000.0f) * 2.0f;
    if (dlc >= 8) pb_packI = ((int16_t)(((uint16_t)d[6] << 8) | d[7])) / 10.0f;
  } else if (id == 0x322 && dlc >= 2) {
    pb_soc = (uint8_t)(((uint16_t)d[0] + (uint16_t)d[1]) / 2);
  } else if (id >= 0x310 && id <= 0x31B && dlc >= 4) {
    if (id == 0x311) pb_has311 = true;
    if (id == 0x310 && pb_has311) return;
    int base = (id == 0x310) ? 0 : (int)(id - 0x311) * 4;
    for (int i = 0; i + 1 < dlc; i += 2) {
      int ci = base + i / 2;
      if (ci < 22) {
        uint16_t raw = ((uint16_t)d[i] << 8) | d[i + 1];
        if (raw > 0x2000 && raw < 0xB500) pb_cells[ci] = raw / 10000.0f;
      }
    }
  }
}

static void pb_pollRx() {
  uint32_t now = millis();
  if (now - pb_lastCanChkMs >= 600) {
    pb_lastCanChkMs = now;
    if (!pb_canReady) {
      pb_initCan(pb_baud250k);
    } else {
      twai_status_info_t st;
      if (twai_get_status_info(&st) == ESP_OK &&
          (st.state == TWAI_STATE_BUS_OFF || st.state == TWAI_STATE_STOPPED)) {
        pb_initCan(pb_baud250k);
      }
    }
  }

  if (!pb_canReady) return;
  if (pb_isoAct && (now - pb_isoStartMs > 600)) pb_isoAct = false;

  const PbProfile &prof = PB_PROFILES[pb_profIdx];
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    pb_decodeBmsTelemetry(rx);
    bool isDiag = (rx.identifier == prof.rxId) ||
                  (rx.identifier >= 0x6E0 && rx.identifier <= 0x6FF && rx.identifier != prof.txId) ||
                  (rx.identifier >= 0x7E8 && rx.identifier <= 0x7EF) ||
                  (rx.identifier == 0x002);
    if (isDiag) pb_pushSniff("RX", rx.identifier, rx.data, rx.data_length_code);
    if (!isDiag || rx.data_length_code < 2) continue;

    bool useExt = (rx.identifier == 0x002) || prof.extAddr;
    if (useExt && prof.extAddr && rx.data[0] != prof.rxTa) continue;
    uint8_t off = useExt ? 1 : 0;
    if (rx.data_length_code <= off) continue;

    uint8_t pci = rx.data[off] >> 4;
    if (pci == 0x0) {
      uint8_t sz = rx.data[off] & 0x0F;
      uint8_t maxSf = (uint8_t)(rx.data_length_code - off - 1);
      if (sz > 0 && sz <= maxSf) { pb_isoAct = false; pb_handleUds(rx.identifier, &rx.data[off + 1], sz); }
    } else if (pci == 0x1 && rx.data_length_code >= off + 3) {
      pb_isoExp = (((uint16_t)(rx.data[off] & 0x0F)) << 8) | rx.data[off + 1];
      if (pb_isoExp > sizeof(pb_isoBuf)) pb_isoExp = sizeof(pb_isoBuf);
      uint8_t initBytes = min((uint8_t)pb_isoExp, (uint8_t)(rx.data_length_code - off - 2));
      pb_isoGot = initBytes;
      memcpy(pb_isoBuf, &rx.data[off + 2], initBytes);
      pb_isoAct = true; pb_isoStartMs = now;
      pb_sendFC();
    } else if (pci == 0x2 && pb_isoAct) {
      uint8_t avail = (uint8_t)(rx.data_length_code - off - 1);
      uint16_t cp = min((uint16_t)(pb_isoExp - pb_isoGot), (uint16_t)avail);
      memcpy(&pb_isoBuf[pb_isoGot], &rx.data[off + 1], cp);
      pb_isoGot += cp;
      if (pb_isoGot >= pb_isoExp) { pb_isoAct = false; pb_handleUds(rx.identifier, pb_isoBuf, pb_isoExp); }
    }
  }

  if (pb_keepAlive && (now - pb_lastTpMs >= 2000)) {
    pb_lastTpMs = now;
    const uint8_t tp[2] = { 0x3E, 0x80 };
    pb_sendSF(tp, 2);
  }

  if (pb_bmsAlive && (now - pb_lastBmsRxMs > 3000)) pb_bmsAlive = false;
  if (pb_tab == 1 && (now - pb_lastLiveUiMs >= 350)) {
    pb_lastLiveUiMs = now;
    pb_renderLiveDynamic();
  }
}

static void pb_startJob(PbJobType job) {
  if (!pb_canReady) { setStatus("CAN chua san sang!", UiCol::RED_TXT); return; }
  pb_job = job; pb_jobStep = 0; pb_jobStepMs = 0;
  pb_jobGotRsp = false; pb_jobLastNrc = 0; pb_jobFallback = false; pb_jobAnyRx = false;
  if (job == PB_JOB_READ_INFO) pb_infoLineCnt = 0;
}

static void pb_stepJob() {
  if (pb_job == PB_JOB_NONE) return;
  uint32_t now = millis();

  if (pb_job == PB_JOB_READ_DTC || pb_job == PB_JOB_CLEAR_DTC) {
    if (pb_jobStep == 0) {
      if (pb_jobStepMs == 0) {
        pb_jobGotRsp = false; pb_jobStepMs = now;
        const uint8_t s[2] = { 0x10, 0x03 };
        pb_sendSF(s, 2);
        setStatus("Mo phien chan doan UDS...", UiCol::CYAN);
      } else if (pb_jobGotRsp || (now - pb_jobStepMs >= 100)) {
        pb_jobStep = 1; pb_jobStepMs = 0;
      }
    } else if (pb_jobStep == 1) {
      if (pb_jobStepMs == 0) {
        pb_jobGotRsp = false; pb_jobLastNrc = 0; pb_jobStepMs = now;
        if (pb_job == PB_JOB_READ_DTC) { const uint8_t r[3] = { 0x19, 0x02, 0xFF }; pb_sendSF(r, 3); }
        else { const uint8_t c[4] = { 0x14, 0xFF, 0xFF, 0xFF }; pb_sendSF(c, 4); }
      } else if (pb_jobGotRsp && pb_jobLastNrc != 0 && !pb_jobFallback) {
        if (pb_job == PB_JOB_READ_DTC && (pb_jobLastNrc == 0x12 || pb_jobLastNrc == 0x31)) {
          pb_jobFallback = true; pb_jobGotRsp = false; pb_jobLastNrc = 0; pb_jobStepMs = now;
          const uint8_t r2[3] = { 0x19, 0x02, 0x08 }; pb_sendSF(r2, 3);
        } else if (pb_job == PB_JOB_CLEAR_DTC && pb_jobLastNrc == 0x13) {
          pb_jobFallback = true; pb_jobGotRsp = false; pb_jobLastNrc = 0; pb_jobStepMs = now;
          const uint8_t c2[3] = { 0x14, 0xFF, 0xFF }; pb_sendSF(c2, 3);
        } else pb_job = PB_JOB_NONE;
      } else if (!pb_isoAct && (now - pb_jobStepMs >= 800)) {
        pb_job = PB_JOB_NONE;
        if (!pb_jobAnyRx) {
          pb_dtcLines[0] = "BMS KHONG PHAN HOI!";
          pb_dtcLines[1] = "-> Thu doi ID (6F1 / LFP 006)";
          pb_dtcLines[2] = "-> Hoac bam Dao chan TX27/22";
          pb_dtcLineCnt = 3;
          setStatus("Khong phan hoi! Doi ID hoac Dao chan CN1", UiCol::RED_TXT);
          if (pb_tab == 0) pb_renderScreen();
        }
      }
    }
  } else if (pb_job == PB_JOB_READ_INFO) {
    static const uint16_t dids[4] = { 0xF190, 0xF18C, 0xF191, 0xF189 };
    if (pb_jobStep >= 4) {
      pb_job = PB_JOB_NONE;
      setStatus(pb_jobAnyRx ? "Da doc xong VIN/Serial!" : "Khong phan hoi DID!",
                pb_jobAnyRx ? UiCol::GREEN_TXT : UiCol::RED_TXT);
      if (pb_tab == 2) pb_renderScreen();
      return;
    }
    if (pb_jobStepMs == 0) {
      pb_jobGotRsp = false; pb_jobStepMs = now;
      uint8_t q[3] = { 0x22, (uint8_t)(dids[pb_jobStep] >> 8), (uint8_t)(dids[pb_jobStep] & 0xFF) };
      pb_sendSF(q, 3);
    } else if (pb_jobGotRsp || (now - pb_jobStepMs >= 240)) {
      pb_jobStep++; pb_jobStepMs = 0;
    }
  }
}

static void pb_renderLiveDynamic() {
  float mn = 9.9f, mx = 0.0f;
  int validCnt = 0;
  for (int i = 0; i < 22; i++) {
    if (pb_cells[i] > 1.0f && pb_cells[i] < 5.0f) {
      validCnt++;
      if (pb_cells[i] < mn) mn = pb_cells[i];
      if (pb_cells[i] > mx) mx = pb_cells[i];
    }
  }
  float deltaMv = (validCnt > 0 && mx >= mn) ? (mx - mn) * 1000.0f : 0.0f;

  uiDrawCard(6, 28, 308, 44, UiCol::CARD, pb_bmsAlive ? UiCol::GREEN_TXT : UiCol::BORDER);
  char b[56];
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(pb_bmsAlive ? UiCol::GREEN_TXT : UiCol::YELLOW, UiCol::CARD);
  snprintf(b, sizeof(b), "%d%%", pb_soc);
  tft.drawString(b, 12, 50, 4);

  tft.setTextColor(UiCol::TEXT, UiCol::CARD);
  snprintf(b, sizeof(b), "%.2fV  %.1fA  dV:%.0fmV", pb_packV, pb_packI, deltaMv);
  tft.drawString(b, 86, 41, 2);

  tft.setTextColor(UiCol::CYAN, UiCol::CARD);
  snprintf(b, sizeof(b), "BMS: %s | %s | Cham o duoi doi trang",
           pb_bmsAlive ? "ONLINE" : "CHO...", pb_charging ? "DANG SAC" : "XA/CHO");
  tft.drawString(b, 86, 61, 1);

  uiDrawCard(6, 76, 308, 122, UiCol::CARD, UiCol::BORDER);
  int startIdx = pb_cellPage * 12;
  for (int i = 0; i < 12; i++) {
    int ci = startIdx + i;
    if (ci >= 22) break;
    int col = i % 3;
    int row = i / 3;
    int x = 12 + col * 101;
    int y = 92 + row * 28;
    float cv = pb_cells[ci];
    uint16_t cCol = UiCol::TEXT;
    if (validCnt > 1 && deltaMv >= 3.0f && cv > 1.0f) {
      if (fabs(cv - mx) < 0.0006f) cCol = UiCol::RED_TXT;
      else if (fabs(cv - mn) < 0.0006f) cCol = UiCol::CYAN;
    }
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(cCol, UiCol::CARD);
    if (cv > 1.0f) snprintf(b, sizeof(b), "C%02d:%.3f", ci + 1, cv);
    else snprintf(b, sizeof(b), "C%02d: --  ", ci + 1);
    tft.drawString(b, x, y, 2);
  }
}

static void pb_renderScreen() {
  tft.fillRect(0, 25, SCREEN_W, 178, UiCol::BG);
  drawToolTopBar();
  drawToolBottomNav(pb_tab, "LOI DTC", "LIVE", "INFO");

  if (pb_tab == 0) {
    uiDrawCard(6, 28, 308, 90, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    if (pb_dtcLineCnt == 0) {
      tft.setTextColor(UiCol::MUTED, UiCol::CARD);
      tft.drawString("Noi SN65HVD230 vao Pin Pack B / LFP", 14, 54, 2);
      tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
      tft.drawString("Bam 'DOC LOI' hoac 'XOA LOI' o duoi", 14, 82, 2);
    } else {
      for (uint8_t i = 0; i < pb_dtcLineCnt && i < 4; i++) {
        uint16_t col = (pb_dtcLines[0].startsWith("KHONG") || pb_dtcLines[0].startsWith("DA XOA"))
                         ? UiCol::GREEN_TXT : UiCol::TEXT;
        tft.setTextColor(col, UiCol::CARD);
        tft.drawString(pb_dtcLines[i], 12, 42 + i * 20, 2);
      }
    }

    uiDrawBtn(6,   122, 98,  38, UiCol::BTN_BLUE,   "DOC LOI",   2);
    uiDrawBtn(109, 122, 98,  38, UiCol::BTN_RED,    "XOA LOI",   2);
    uiDrawBtn(212, 122, 102, 38, UiCol::BTN_ORANGE, "RESET BMS", 2);

    uiDrawBtn(6,   164, 112, 35, UiCol::BTN_PURPLE, PB_PROFILES[pb_profIdx].label, 2);
    uiDrawBtn(122, 164, 88,  35, UiCol::BTN_GRAY,   pb_baud250k ? "CAN:250K" : "CAN:500K", 2);
    uiDrawBtn(214, 164, 100, 35, UiCol::BTN_TEAL,   pb_pinSwap ? "TX22/RX27" : "TX27/RX22", 2);
  }
  else if (pb_tab == 1) {
    pb_renderLiveDynamic();
  }
  else {
    uiDrawCard(6, 28, 308, 128, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    if (!pb_showSniff) {
      if (pb_infoLineCnt == 0) {
        tft.setTextColor(UiCol::MUTED, UiCol::CARD);
        tft.drawString("Bam 'DOC VIN / INFO' de doc so khung,", 12, 66, 2);
        tft.drawString("Serial pin, phien ban HW & SW BMS.", 12, 92, 2);
      } else {
        for (uint8_t i = 0; i < pb_infoLineCnt && i < 5; i++) {
          tft.setTextColor(i == 0 ? UiCol::YELLOW : UiCol::TEXT, UiCol::CARD);
          tft.drawString(pb_infoLines[i], 12, 44 + i * 23, 2);
        }
      }
    } else {
      if (pb_sniffCnt == 0) {
        tft.setTextColor(UiCol::MUTED, UiCol::CARD);
        tft.drawString("Chua co khung CAN chan doan...", 12, 82, 2);
      } else {
        for (uint8_t i = 0; i < pb_sniffCnt && i < 6; i++) {
          tft.setTextColor(i == 0 ? UiCol::GREEN_TXT : UiCol::MUTED, UiCol::CARD);
          tft.drawString(pb_sniffLines[i], 10, 40 + i * 19, 1);
        }
      }
    }
    uiDrawBtn(6,   160, 150, 38, UiCol::BTN_BLUE, "DOC VIN / INFO", 2);
    uiDrawBtn(164, 160, 150, 38, UiCol::BTN_TEAL, pb_showSniff ? "XEM THONG TIN" : "XEM LOG CAN", 2);
  }
}

static void pb_handleTouch(int x, int y, bool isRepeat) {
  if (isRepeat) return;
  if (y >= 203) {
    CydTouch::lockUntilRelease();
    if (x >= 240) {
      pb_uninstallCan();
      drawMainMenu();
      return;
    }
    uint8_t nt = (x < 81) ? 0 : (x < 161 ? 1 : 2);
    if (nt != pb_tab) { pb_tab = nt; pb_renderScreen(); }
    return;
  }

  if (pb_tab == 0) {
    if (inBox(x, y, 6, 122, 98, 38)) pb_startJob(PB_JOB_READ_DTC);
    else if (inBox(x, y, 109, 122, 98, 38)) pb_startJob(PB_JOB_CLEAR_DTC);
    else if (inBox(x, y, 212, 122, 102, 38)) { const uint8_t r[2] = { 0x11, 0x01 }; pb_sendSF(r, 2); }
    else if (inBox(x, y, 6, 164, 112, 35)) {
      pb_profIdx = (pb_profIdx + 1) % 4;
      setStatus(PB_PROFILES[pb_profIdx].label, UiCol::YELLOW);
      pb_renderScreen();
    } else if (inBox(x, y, 122, 164, 88, 35)) {
      pb_initCan(!pb_baud250k);
      setStatus(pb_baud250k ? "Da doi CAN 250 kbps" : "Da doi CAN 500 kbps", UiCol::CYAN);
      pb_renderScreen();
    } else if (inBox(x, y, 214, 164, 100, 35)) {
      pb_pinSwap = !pb_pinSwap;
      saveToolPinPrefs();
      pb_initCan(pb_baud250k);
      setStatus(pb_pinSwap ? "Chuan ZTE: CTX=22, CRX=27" : "Chuan Klara: CTX=27, CRX=22", UiCol::CYAN);
      pb_renderScreen();
    }
  }
  else if (pb_tab == 1) {
    pb_cellPage = (pb_cellPage + 1) % 2;
    pb_renderLiveDynamic();
  }
  else {
    if (inBox(x, y, 6, 160, 150, 38)) { pb_showSniff = false; pb_startJob(PB_JOB_READ_INFO); pb_renderScreen(); }
    else if (inBox(x, y, 164, 160, 150, 38)) { pb_showSniff = !pb_showSniff; pb_renderScreen(); }
  }
}

static void startPackBMode() {
  g_tmode = TMODE_PACKB;
  loadToolPinPrefs();
  pb_tab = 0; pb_cellPage = 0; pb_showSniff = false;
  pb_job = PB_JOB_NONE; pb_isoAct = false; pb_bmsAlive = false; pb_has311 = false;
  pb_dtcLineCnt = 0; pb_infoLineCnt = 0; pb_sniffCnt = 0;
  memset(pb_cells, 0, sizeof(pb_cells));
  bool ok = pb_initCan(false);
  g_statusMsg = ok ? (pb_pinSwap ? "VinFast CAN (CTX22/CRX27)" : "VinFast CAN (CTX27/CRX22)")
                   : "CAN cho tin hieu (kiem tra CN1)";
  g_statusCol = ok ? UiCol::GREEN_TXT : UiCol::YELLOW;
  CydTouch::lockUntilRelease();
  pb_renderScreen();
}

// ============================================================================
//  CHE DO 4: PIN MAKITA 18V LXT (ONE-WIRE OBI — GIAO DIEN NUT LON RO NET)
// ============================================================================
static portMUX_TYPE mk_mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t  mk_tab      = 0; // 0: DOC PIN, 1: HEX, 2: SO DO
static bool     mk_hasData  = false;
static bool     mk_isLocked = false;
static uint8_t  mk_stCode   = 0;
static uint8_t  mk_errFlags = 0;
static String   mk_model    = "---";
static float    mk_capAh    = 0.0f;
static uint16_t mk_cycles   = 0;
static float    mk_packV    = 0.0f;
static float    mk_deltaMv  = 0.0f;
static float    mk_cells[5] = {0};
static float    mk_tCell    = 0.0f;
static float    mk_tMos     = 0.0f;
static uint8_t  mk_rom[8]   = {0};
static uint8_t  mk_msg[32]  = {0};

static void mk_renderScreen();

static uint8_t mk_nibbleSwap(uint8_t b) { return (uint8_t)((b >> 4) | (b << 4)); }

static bool mk_owReset() {
  digitalWrite(EV_PIN_27, HIGH);
  uint8_t retries = 125;
  while (digitalRead(EV_PIN_27) == LOW) { if (--retries == 0) return false; delayMicroseconds(2); }
  portENTER_CRITICAL(&mk_mux);
  digitalWrite(EV_PIN_27, LOW);
  portEXIT_CRITICAL(&mk_mux);
  delayMicroseconds(750);
  portENTER_CRITICAL(&mk_mux);
  digitalWrite(EV_PIN_27, HIGH);
  delayMicroseconds(70);
  bool present = (digitalRead(EV_PIN_27) == LOW);
  portEXIT_CRITICAL(&mk_mux);
  delayMicroseconds(410);
  return present;
}

static void mk_owWriteBit(uint8_t bit) {
  portENTER_CRITICAL(&mk_mux);
  digitalWrite(EV_PIN_27, LOW);
  if (bit) {
    delayMicroseconds(12); digitalWrite(EV_PIN_27, HIGH); portEXIT_CRITICAL(&mk_mux); delayMicroseconds(120);
  } else {
    delayMicroseconds(100); digitalWrite(EV_PIN_27, HIGH); portEXIT_CRITICAL(&mk_mux); delayMicroseconds(30);
  }
}

static uint8_t mk_owReadBit() {
  portENTER_CRITICAL(&mk_mux);
  digitalWrite(EV_PIN_27, LOW); delayMicroseconds(10);
  digitalWrite(EV_PIN_27, HIGH); delayMicroseconds(10);
  uint8_t v = digitalRead(EV_PIN_27) ? 1 : 0;
  portEXIT_CRITICAL(&mk_mux);
  delayMicroseconds(55);
  return v;
}

static void mk_owWriteByte(uint8_t val) { for (uint8_t i = 0; i < 8; i++) mk_owWriteBit((val >> i) & 1); }

static uint8_t mk_owReadByte() {
  uint8_t val = 0;
  for (uint8_t i = 0; i < 8; i++) if (mk_owReadBit()) val |= (1U << i);
  return val;
}

static bool mk_cmdCC(const uint8_t *cmd, uint8_t cmdLen, uint8_t *rsp, uint8_t rspLen) {
  bool pres = mk_owReset();
  delayMicroseconds(400);
  mk_owWriteByte(0xCC);
  for (uint8_t i = 0; i < cmdLen && cmd; i++) { mk_owWriteByte(cmd[i]); delayMicroseconds(90); }
  for (uint8_t i = 0; i < rspLen && rsp; i++) { rsp[i] = mk_owReadByte(); delayMicroseconds(90); }
  return pres;
}

static bool mk_cmd33(const uint8_t *cmd, uint8_t cmdLen, uint8_t romOut[8], uint8_t *rsp, uint8_t rspLen) {
  bool pres = mk_owReset();
  delayMicroseconds(400);
  mk_owWriteByte(0x33);
  for (uint8_t i = 0; i < 8; i++) { uint8_t r = mk_owReadByte(); if (romOut) romOut[i] = r; delayMicroseconds(90); }
  for (uint8_t i = 0; i < cmdLen && cmd; i++) { mk_owWriteByte(cmd[i]); delayMicroseconds(90); }
  for (uint8_t i = 0; i < rspLen && rsp; i++) { rsp[i] = mk_owReadByte(); delayMicroseconds(90); }
  return pres;
}

static void mk_readBattery() {
  setStatus("Dang danh thuc BMS Makita...", UiCol::CYAN);
  digitalWrite(EV_PIN_22, HIGH);
  delay(350);

  uint8_t blk[29] = {0};
  const uint8_t cmdReadStatic[2] = { 0xAA, 0x00 };
  mk_cmd33(cmdReadStatic, 2, mk_rom, mk_msg, sizeof(mk_msg));

  bool allFF = true, all00 = true;
  for (int i = 0; i < 8; i++) {
    if (mk_rom[i] != 0xFF) allFF = false;
    if (mk_rom[i] != 0x00) all00 = false;
  }

  if (allFF || all00) {
    digitalWrite(EV_PIN_22, LOW);
    mk_hasData = false;
    setStatus("KHONG THAY PIN! Kiem tra G27(+4.7k), G22, GND", UiCol::RED_TXT);
    mk_renderScreen();
    return;
  }

  char modelName[12] = "Makita";
  bool isF0513 = false;
  uint8_t mdlRsp[16] = {0};
  const uint8_t cmdMdl[2] = { 0xDC, 0x0C };
  mk_cmdCC(cmdMdl, 2, mdlRsp, sizeof(mdlRsp));
  if (mdlRsp[0] >= 0x20 && mdlRsp[0] <= 0x7E) {
    memcpy(modelName, mdlRsp, 7); modelName[7] = '\0';
  } else {
    const uint8_t cmdWakeF[1] = { 0x99 };
    mk_cmdCC(cmdWakeF, 1, nullptr, 0);
    delay(100);
    mk_owReset(); delayMicroseconds(400);
    mk_owWriteByte(0x31); delayMicroseconds(90);
    uint8_t m0 = mk_owReadByte(); delayMicroseconds(90);
    uint8_t m1 = mk_owReadByte();
    const uint8_t cmdClr[2] = { 0xF0, 0x00 };
    mk_cmdCC(cmdClr, 2, nullptr, 0);
    if (!(m0 == 0xFF && m1 == 0xFF) && !(m0 == 0x00 && m1 == 0x00)) {
      isF0513 = true;
      snprintf(modelName, sizeof(modelName), "BL%02X%02X", m1, m0);
    }
  }

  mk_packV = 0.0f; mk_tCell = 0.0f; mk_tMos = 0.0f;
  if (!isF0513) {
    const uint8_t cmdDyn[4] = { 0xD7, 0x00, 0x00, 0xFF };
    mk_cmdCC(cmdDyn, 4, blk, sizeof(blk));
    mk_packV = (((uint16_t)blk[1] << 8) | blk[0]) / 1000.0f;
    for (int i = 0; i < 5; i++) {
      uint16_t mv = ((uint16_t)blk[i * 2 + 3] << 8) | blk[i * 2 + 2];
      mk_cells[i] = (mv > 500 && mv < 5000) ? (mv / 1000.0f) : 0.0f;
    }
    mk_tCell = (int16_t)(((uint16_t)blk[15] << 8) | blk[14]) / 100.0f;
    mk_tMos  = (int16_t)(((uint16_t)blk[17] << 8) | blk[16]) / 100.0f;
    digitalWrite(EV_PIN_22, LOW);
  } else {
    digitalWrite(EV_PIN_22, LOW); delay(40);
    auto execF0513 = [&](const uint8_t *c, uint8_t clen, uint8_t *r, uint8_t rlen) {
      digitalWrite(EV_PIN_22, HIGH); delay(350);
      mk_cmdCC(c, clen, r, rlen);
      digitalWrite(EV_PIN_22, LOW); delay(40);
    };
    const uint8_t clr[2] = { 0xF0, 0x00 };
    execF0513(clr, 2, nullptr, 0); execF0513(clr, 2, nullptr, 0);
    uint8_t rsp2[2] = {0};
    for (int i = 0; i < 5; i++) {
      uint8_t c = (uint8_t)(0x31 + i);
      execF0513(&c, 1, rsp2, 2);
      uint16_t mv = ((uint16_t)rsp2[1] << 8) | rsp2[0];
      mk_cells[i] = (mv > 500 && mv < 5000) ? (mv / 1000.0f) : 0.0f;
      mk_packV += mk_cells[i];
    }
    const uint8_t ct = 0x52;
    execF0513(&ct, 1, rsp2, 2);
    mk_tCell = (int16_t)(((uint16_t)rsp2[1] << 8) | rsp2[0]) / 100.0f;
  }

  mk_model    = String(modelName);
  mk_stCode   = mk_msg[19];
  mk_errFlags = mk_msg[20];
  mk_isLocked = (mk_errFlags & 0x0F) != 0;
  mk_cycles   = (((uint16_t)mk_nibbleSwap(mk_msg[26]) << 8) | mk_nibbleSwap(mk_msg[27])) & 0x0FFF;
  mk_capAh    = mk_nibbleSwap(mk_msg[16]) / 10.0f;

  float minV = 9.9f, maxV = 0.0f;
  for (int i = 0; i < 5; i++) {
    if (mk_cells[i] > 0.5f && mk_cells[i] < minV) minV = mk_cells[i];
    if (mk_cells[i] > maxV) maxV = mk_cells[i];
  }
  mk_deltaMv = (maxV >= minV && minV < 9.0f) ? (maxV - minV) * 1000.0f : 0.0f;
  mk_hasData = true;
  setStatus("Da doc pin Makita thanh cong!", UiCol::GREEN_TXT);
  mk_renderScreen();
}

static void mk_quickResetError() {
  setStatus("Dang gui lenh Reset Loi (DA 04)...", UiCol::YELLOW);
  digitalWrite(EV_PIN_22, HIGH);
  delay(350);
  uint8_t rom[8], rsp[9];
  const uint8_t cmdTest[3]  = { 0xD9, 0x96, 0xA5 };
  const uint8_t cmdClear[2] = { 0xDA, 0x04 };
  for (int attempt = 0; attempt < 2; attempt++) {
    mk_cmd33(cmdTest, 3, rom, rsp, sizeof(rsp)); delay(20);
    mk_cmd33(cmdClear, 2, rom, rsp, sizeof(rsp)); delay(50);
  }
  digitalWrite(EV_PIN_22, LOW);
  delay(150);
  mk_readBattery();
}

static void mk_testLed() {
  setStatus("Dang nhay thu den LED tren pin...", UiCol::CYAN);
  digitalWrite(EV_PIN_22, HIGH);
  delay(350);
  uint8_t rom[8], rsp[9];
  const uint8_t cmdTest[3]   = { 0xD9, 0x96, 0xA5 };
  const uint8_t cmdLedOn[2]  = { 0xDA, 0x31 };
  const uint8_t cmdLedOff[2] = { 0xDA, 0x34 };
  mk_cmd33(cmdTest, 3, rom, rsp, sizeof(rsp));
  mk_cmd33(cmdLedOn, 2, rom, rsp, sizeof(rsp));
  delay(800);
  mk_cmd33(cmdLedOff, 2, rom, rsp, sizeof(rsp));
  digitalWrite(EV_PIN_22, LOW);
  setStatus("Da Test LED xong!", UiCol::GREEN_TXT);
}

static void mk_renderScreen() {
  tft.fillRect(0, 25, SCREEN_W, 178, UiCol::BG);
  drawToolTopBar();
  drawToolBottomNav(mk_tab, "DOC PIN", "MA HEX", "SO DO");

  if (mk_tab == 0) {
    char b[64];
    uint16_t stBg = !mk_hasData ? UiCol::CARD2 : (mk_isLocked ? UiCol::BTN_RED : UiCol::BTN_GREEN);
    uiDrawCard(6, 28, 308, 28, stBg, 0xFFFF);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::TEXT, stBg);
    if (!mk_hasData) tft.drawString("GAN PIN MAKITA ROI BAM 'DOC PIN'", 160, 42, 2);
    else {
      snprintf(b, sizeof(b), "%s (Flag:0x%02X St:0x%02X)",
               mk_isLocked ? "LOCKED - DANG KHOA LOI" : "UNLOCKED - PIN TOT", mk_errFlags, mk_stCode);
      tft.drawString(b, 160, 42, 2);
    }

    uiDrawCard(6, 59, 308, 44, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    if (mk_hasData) snprintf(b, sizeof(b), "%s | %.1fAh | Chu ky: %u", mk_model.c_str(), mk_capAh, mk_cycles);
    else snprintf(b, sizeof(b), "Model: --- | Dung luong: --Ah | Chu ky: --");
    tft.drawString(b, 12, 71, 2);

    tft.setTextColor(UiCol::CYAN, UiCol::CARD);
    if (mk_hasData) snprintf(b, sizeof(b), "Ap tong: %.2fV (Lech %.0fmV) | T:%.1fC", mk_packV, mk_deltaMv, mk_tCell);
    else snprintf(b, sizeof(b), "Ap tong: --.--V | Lech: --mV | Nhiet: --C");
    tft.drawString(b, 12, 91, 2);

    uiDrawCard(6, 106, 308, 50, UiCol::CARD, UiCol::BORDER);
    tft.setTextColor(UiCol::TEXT, UiCol::CARD);
    if (mk_hasData) {
      snprintf(b, sizeof(b), "C1:%.3fV  C2:%.3fV  C3:%.3fV", mk_cells[0], mk_cells[1], mk_cells[2]);
      tft.drawString(b, 12, 120, 2);
      snprintf(b, sizeof(b), "C4:%.3fV  C5:%.3fV", mk_cells[3], mk_cells[4]);
      tft.drawString(b, 12, 141, 2);
    } else {
      tft.setTextColor(UiCol::MUTED, UiCol::CARD);
      tft.drawString("C1: -.---V   C2: -.---V   C3: -.---V", 12, 120, 2);
      tft.drawString("C4: -.---V   C5: -.---V", 12, 141, 2);
    }

    uiDrawBtn(6,   160, 98,  39, UiCol::BTN_BLUE, "DOC PIN",   2);
    uiDrawBtn(109, 160, 102, 39, UiCol::BTN_RED,  "RESET LOI", 2);
    uiDrawBtn(216, 160, 98,  39, UiCol::BTN_TEAL, "TEST LED",  2);
  }
  else if (mk_tab == 1) {
    uiDrawCard(6, 28, 308, 170, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    char ln[64];
    int p = snprintf(ln, sizeof(ln), "ROM: ");
    for (int i = 0; i < 8; i++) p += snprintf(ln + p, sizeof(ln) - p, "%02X ", mk_rom[i]);
    tft.drawString(ln, 12, 46, 2);

    tft.setTextColor(UiCol::TEXT, UiCol::CARD);
    for (int r = 0; r < 4; r++) {
      p = snprintf(ln, sizeof(ln), "%02X: ", r * 8);
      for (int c = 0; c < 8; c++) p += snprintf(ln + p, sizeof(ln) - p, "%02X ", mk_msg[r * 8 + c]);
      tft.drawString(ln, 12, 76 + r * 26, 2);
    }
  }
  else {
    uiDrawCard(6, 28, 308, 170, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString("SO DO NOI PIN MAKITA 18V (CONG CN1):", 12, 48, 2);
    tft.setTextColor(UiCol::CYAN, UiCol::CARD);
    tft.drawString("1) GPIO 27 <-> Chan 2 (DATA)", 12, 78, 2);
    tft.setTextColor(UiCol::ORANGE_TXT, UiCol::CARD);
    tft.drawString("   * Bat buoc tro 4.7k keo len 3.3V!", 12, 102, 2);
    tft.setTextColor(UiCol::GREEN_TXT, UiCol::CARD);
    tft.drawString("2) GPIO 22 --> Chan 6 (ENABLE)", 12, 128, 2);
    tft.setTextColor(UiCol::TEXT, UiCol::CARD);
    tft.drawString("3) GND     <-> Am pin Makita (GND)", 12, 154, 2);
    tft.setTextColor(UiCol::RED_TXT, UiCol::CARD);
    tft.drawString("KHONG dua 18V vao chan ESP32!", 12, 180, 2);
  }
}

static void mk_handleTouch(int x, int y, bool isRepeat) {
  if (isRepeat) return;
  if (y >= 203) {
    CydTouch::lockUntilRelease();
    if (x >= 240) {
      pinMode(EV_PIN_27, INPUT);
      pinMode(EV_PIN_22, INPUT);
      drawMainMenu();
      return;
    }
    uint8_t nt = (x < 81) ? 0 : (x < 161 ? 1 : 2);
    if (nt != mk_tab) { mk_tab = nt; mk_renderScreen(); }
    return;
  }

  if (mk_tab == 0) {
    if (inBox(x, y, 6, 160, 98, 39)) mk_readBattery();
    else if (inBox(x, y, 109, 160, 102, 39)) mk_quickResetError();
    else if (inBox(x, y, 216, 160, 98, 39)) mk_testLed();
  }
}

static void startMakitaMode() {
  g_tmode = TMODE_MAKITA;
  mk_tab = 0;
  mk_hasData = false;
  pinMode(EV_PIN_27, OUTPUT_OPEN_DRAIN);
  digitalWrite(EV_PIN_27, HIGH);
  pinMode(EV_PIN_22, OUTPUT);
  digitalWrite(EV_PIN_22, LOW);
  g_statusMsg = "Makita 18V OBI (G27:Data+4.7k, G22:EN)";
  g_statusCol = UiCol::YELLOW;
  CydTouch::lockUntilRelease();
  mk_renderScreen();
}

// ============================================================================
//  MAN HINH MENU CHINH 4-TRONG-1 (THE DO HOA + ICON TRUC QUAN DE NHIN)
// ============================================================================
static void drawMenuIcon(int idx, int cx, int cy, uint16_t accent) {
  if (idx == 0) {
    // Icon Bo sac + Tia set
    tft.drawRoundRect(cx - 12, cy - 12, 24, 24, 5, accent);
    tft.fillTriangle(cx + 2, cy - 9, cx - 6, cy + 1, cx + 1, cy + 1, UiCol::YELLOW);
    tft.fillTriangle(cx - 1, cy - 1, cx + 6, cy - 1, cx - 2, cy + 9, UiCol::YELLOW);
  } else if (idx == 1) {
    // Icon Dong ho toc do IC FOC
    tft.drawCircle(cx, cy + 2, 12, accent);
    tft.drawLine(cx, cy + 2, cx + 8, cy - 5, UiCol::YELLOW);
    tft.fillCircle(cx, cy + 2, 3, UiCol::TEXT);
  } else if (idx == 2) {
    // Icon Pin xe dien VinFast
    tft.drawRoundRect(cx - 12, cy - 8, 22, 16, 3, accent);
    tft.fillRect(cx + 10, cy - 4, 3, 8, accent);
    tft.fillRect(cx - 9, cy - 5, 5, 10, UiCol::GREEN_TXT);
    tft.fillRect(cx - 2, cy - 5, 5, 10, UiCol::GREEN_TXT);
  } else {
    // Icon Pin truot Makita 18V
    tft.drawRoundRect(cx - 12, cy - 6, 24, 15, 3, accent);
    tft.fillRect(cx - 7, cy - 10, 14, 4, UiCol::YELLOW);
    tft.fillRect(cx - 8, cy - 1, 4, 6, UiCol::CYAN);
    tft.fillRect(cx - 2, cy - 1, 4, 6, UiCol::CYAN);
    tft.fillRect(cx + 4, cy - 1, 4, 6, UiCol::CYAN);
  }
}

static void drawMainTile(int idx, int x, int y, int w, int h, uint16_t hdrBg, uint16_t border,
                         const char* title, const char* sub1, const char* sub2) {
  tft.fillRoundRect(x, y, w, h, 8, UiCol::CARD);
  tft.fillRoundRect(x, y, w, 28, 8, hdrBg);
  tft.fillRect(x, y + 20, w, 8, hdrBg);
  tft.drawRoundRect(x, y, w, h, 8, border);

  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(UiCol::TEXT, hdrBg);
  tft.drawString(title, x + w / 2, y + 14, 2);

  drawMenuIcon(idx, x + 22, y + 61, border);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
  tft.drawString(sub1, x + 40, y + 50, 2);
  tft.setTextColor(UiCol::MUTED, UiCol::CARD);
  tft.drawString(sub2, x + 40, y + 73, 2);
}

static void drawMainMenu() {
  g_tmode = TMODE_MENU;
  CydTouch::lockUntilRelease();
  tft.fillScreen(UiCol::BG);

  // Thanh dau 34px ro rang
  tft.fillRect(0, 0, SCREEN_W, 34, UiCol::HEADER);
  tft.drawFastHLine(0, 33, SCREEN_W, UiCol::BORDER);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::YELLOW, UiCol::HEADER);
  tft.drawString("4-IN-1 BINH EBIKE", 8, 17, 2);

  bool autoZte = getAutoBootZte();
  uiDrawBtn(150, 3, 94, 28, autoZte ? UiCol::BTN_GREEN : UiCol::BTN_GRAY,
            autoZte ? "KD:SAC ZTE" : "KD:MENU", 2, UiCol::TEXT, UiCol::CYAN);
  uiDrawBtn(248, 3, 68, 28, UiCol::BTN_BLUE, "CAN CAM", 2, UiCol::TEXT, 0xFFFF);

  // Luoi 2x2 the do hoa truc quan (151 x 96 px moi o)
  drawMainTile(0, 6,   38, 151, 96, UiCol::BTN_ORANGE, UiCol::YELLOW,
               "SAC ZTE 4000", "JK BMS + 4G", "42-58V 75A");

  drawMainTile(1, 163, 38, 151, 96, UiCol::BTN_BLUE, UiCol::CYAN,
               "MO TOC LINGBO", "19 File .FOC", "Klara / Pega");

  drawMainTile(2, 6,   139, 151, 96, UiCol::BTN_GREEN, UiCol::GREEN_TXT,
               "PIN VINFAST", "Pack B / LFP", "Doc/Xoa Loi");

  drawMainTile(3, 163, 139, 151, 96, UiCol::BTN_PURPLE, UiCol::CYAN,
               "PIN MAKITA 18V", "1-Wire OBI", "Cell & Reset");
}

static void handleMenuTouch(int x, int y, bool isRepeat) {
  if (isRepeat) return;
  if (y <= 34) {
    if (inBox(x, y, 148, 0, 98, 34)) {
      bool next = !getAutoBootZte();
      setAutoBootZte(next);
      drawMainMenu();
      return;
    }
    if (inBox(x, y, 246, 0, 74, 34)) {
      CydTouch::runCalibration();
      drawMainMenu();
      return;
    }
    return;
  }

  if (inBox(x, y, 6, 38, 151, 96)) {
    CydTouch::lockUntilRelease();
    rebootToTarget(BOOT_ZTE);
  } else if (inBox(x, y, 163, 38, 151, 96)) {
    startLingBoMode();
  } else if (inBox(x, y, 6, 139, 151, 96)) {
    startPackBMode();
  } else if (inBox(x, y, 163, 139, 151, 96)) {
    startMakitaMode();
  }
}

// ===================== ENTRY POINTS =====================
inline void setupEvTools(BootTarget target) {
  if (target == BOOT_LINGBO) startLingBoMode();
  else if (target == BOOT_PACKB) startPackBMode();
  else if (target == BOOT_MAKITA) startMakitaMode();
  else drawMainMenu();
}

inline void loopEvTools() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "INFO?") {
      Serial.printf("MODE=%d HEAP=%u CAL=%d SWAP=%d X=%d..%d Y=%d..%d\n",
                    (int)g_tmode, (unsigned)ESP.getFreeHeap(),
                    (int)CydTouch::calValid, (int)CydTouch::swapXY,
                    CydTouch::calX1, CydTouch::calX2, CydTouch::calY1, CydTouch::calY2);
    } else if (cmd == "ZTE") {
      rebootToTarget(BOOT_ZTE);
    } else if (cmd == "LINGBO") {
      if (g_tmode == TMODE_PACKB) pb_uninstallCan();
      startLingBoMode();
      Serial.println("OK_LINGBO");
    } else if (cmd == "PACKB") {
      if (g_tmode == TMODE_LINGBO) Serial2.end();
      startPackBMode();
      Serial.println("OK_PACKB");
    } else if (cmd == "MAKITA") {
      if (g_tmode == TMODE_LINGBO) Serial2.end();
      if (g_tmode == TMODE_PACKB) pb_uninstallCan();
      startMakitaMode();
      Serial.println("OK_MAKITA");
    } else if (cmd == "MENU") {
      if (g_tmode == TMODE_LINGBO) Serial2.end();
      if (g_tmode == TMODE_PACKB) pb_uninstallCan();
      drawMainMenu();
      Serial.println("OK_MENU");
    }
  }

  int tx = 0, ty = 0;
  bool allowRep = (g_tmode == TMODE_LINGBO && lb_tab == 1 && !lb_confirmModal);
  if (CydTouch::pollTap(tx, ty, allowRep)) {
    bool isRep = (CydTouch::lastRepeatMs != CydTouch::pressStartMs);
    if (g_tmode == TMODE_MENU) handleMenuTouch(tx, ty, isRep);
    else if (g_tmode == TMODE_LINGBO) lb_handleTouch(tx, ty, isRep);
    else if (g_tmode == TMODE_PACKB)  pb_handleTouch(tx, ty, isRep);
    else if (g_tmode == TMODE_MAKITA) mk_handleTouch(tx, ty, isRep);
  }

  // Giu nut BOOT 3 giay de can chinh cam ung bat cu luc nao
  static uint32_t bootHoldMs = 0;
  if (digitalRead(BOOT_BTN_PIN) == LOW) {
    if (bootHoldMs == 0) bootHoldMs = millis();
    else if (millis() - bootHoldMs >= 3000) {
      bootHoldMs = 0;
      CydTouch::runCalibration();
      if (g_tmode == TMODE_MENU) drawMainMenu();
      else if (g_tmode == TMODE_LINGBO) lb_renderScreen();
      else if (g_tmode == TMODE_PACKB) pb_renderScreen();
      else mk_renderScreen();
    }
  } else bootHoldMs = 0;

  if (g_tmode == TMODE_LINGBO) {
    lb_pollRx();
    lb_stepJob();
    if (lb_livePoll && lb_job == LB_JOB_NONE && (millis() - lb_lastPollMs >= 400)) {
      lb_lastPollMs = millis();
      lb_sendFrame(LB_CMD_LCDMETERS, nullptr, 0);
    }
  } else if (g_tmode == TMODE_PACKB) {
    pb_pollRx();
    pb_stepJob();
  }
  delay(8);
}

} // namespace EvTools
