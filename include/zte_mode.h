#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WebServer.h>
#include <NimBLEDevice.h>
#include "driver/twai.h"
#include "driver/gpio.h"
#include <WiFiClientSecure.h>
#include <HTTPUpdate.h>
#include <Update.h>
#include "esp_ota_ops.h"
#include <PubSubClient.h>
#include "mbedtls/md.h"
#include "shared_hw.h"

namespace ZteApp {

// ================= CAU HINH UPDATE ONLINE (OTA TU GITHUB) =================
#define FW_VERSION "v4.0-4in1"
#ifdef ST7789_DRIVER
  static const char* DEFAULT_OTA_URL = "https://vanbinh1810.github.io/ESP32-ZTE4000-Klara-4in1/firmware/st7789/firmware.bin";
#else
  static const char* DEFAULT_OTA_URL = "https://vanbinh1810.github.io/ESP32-ZTE4000-Klara-4in1/firmware/ili9341/firmware.bin";
#endif
static bool   otaPending = false;
static String otaUrl     = "";

// ================= CAU HINH MQTT CLOUD (DIEU KHIEN TU XA QUA 4G) =================
static WiFiClient   mqttNetClient;
static PubSubClient mqttClient(mqttNetClient);
static String   mqttHost      = "broker.emqx.io";
static int      mqttPort      = 1883;
static String   mqttKey       = "";
static String   mqttSecret    = "";
static String   mqttUser      = "";
static String   mqttPass      = "";
static bool     mqttOnline    = false;
static uint32_t mqttSeq       = 1000;
static uint32_t lastMqttRetry = 0;
static uint32_t lastMqttPub   = 0;
static bool     forceMqttPub  = false;

// ================= WI-FI DU PHONG (AP) & BAO MAT WEB LAN =================
#define DEFAULT_PASS "Binh2026"
#define AP_WIFI_PASS DEFAULT_PASS
#define SHOP_INFO    "Binh Ebike Hue : 0869924488"
static const char* AP_SSID = "ZXD4000_Charger";
static const char* AP_PASS = AP_WIFI_PASS;
static String   webPw         = DEFAULT_PASS;
static bool     apMode        = false;
static uint32_t credUntilMs   = 0;

// ================= QUAT PWM =================
#define FAN_PWM_CH    0
#define FAN_PWM_FREQ  25000
#define FAN_PWM_RES   8

static WebServer server(80);

// ================= 5 TAB GIAO DIEN + NUT MENU 4-IN-1 =================
enum ScreenTab { TAB_MAIN = 0, TAB_BMS = 1, TAB_SETTINGS = 2, TAB_HISTORY = 3, TAB_CAN = 4 };
static ScreenTab currentTab = TAB_MAIN;
static bool mainUiDirty = true;
static uint32_t menuExitConfirmUntil = 0;

// ================= BIEN CAN & SAC =================
static int canBaudIdx = 0;
static const char* canBaudLabels[3] = { "500K", "125K", "250K" };
static bool     canPinSwap     = false; // false: CTX=22, CRX=27 (chuan ZTE) | true: CTX=27, CRX=22 (chuan Klara)
static bool     canInstalled   = false;
static uint32_t canBusOffCount = 0;
static uint32_t canTxErr       = 0;
static uint32_t canRxErr       = 0;

static String wifiSsid = "";
static String wifiPass = "";

static float setVoltage       = 54.6f;
static float setCurrent       = 15.0f;
static float activeCmdCurrent = 5.0f;
static float cutoffCurrent    = 1.5f;
static bool  autoCutoffEn     = true;
static int   targetSoc        = 100;
static int   maxChargeHours   = 0;
static float cellLimit        = 4.25f;
static float packTempLimit    = 55.0f;
static bool  thermalDerating  = false;
static bool  fanAutoMode      = true;
static int   fanManualPct     = 50;
static int   fanCurrentPct    = 50;

static bool     isCharging      = false;
static bool     chargeCompleted = false;
static String   lastStopReason  = "";
static bool     canOnline       = false;
static uint8_t  moduleAddr      = 0x00;

static float actualVoltage = 0.0f;
static float actualCurrent = 0.0f;
static float actualPower   = 0.0f;
static float actualTemp    = 25.0f;

static float    sessionAh       = 0.0f;
static float    sessionWh       = 0.0f;
static uint32_t sessionStartMs  = 0;
static uint32_t sessionDuration = 0;
static uint32_t lowCurrStartMs  = 0;
static uint32_t socCutStartMs   = 0;
static uint32_t canLostSinceMs  = 0;
static uint32_t noLoadStartMs   = 0;

#define MAX_HISTORY 10
struct ChargeRecord {
  uint32_t cycleNo;
  float    ah;
  float    wh;
  uint32_t durationSec;
  bool     fullCutoff;
};
static uint32_t     totalCycles = 0;
static float        totalKwh    = 0.0f;
static ChargeRecord history[MAX_HISTORY];
static String       historyNote[MAX_HISTORY];
static int          historyCount = 0;

#define MAX_CAN_LOG 7
struct CanLogEntry {
  uint32_t id;
  uint8_t  dlc;
  uint8_t  data[8];
};
static CanLogEntry canLogs[MAX_CAN_LOG];
static int         canLogCount  = 0;
static bool        canLogPaused = false;
static bool        canLogDirty  = false;

// ================= BIEN JK BMS (BLE) =================
static NimBLEClient*               jkClient     = nullptr;
static NimBLERemoteCharacteristic* jkWriteChar  = nullptr;
static NimBLERemoteCharacteristic* jkNotifyChar = nullptr;

static String  jkMac               = "";
static uint8_t jkAddrType          = 0;
static String  jkName              = "Chua ket noi";
static String  jkLastErr           = "";
static bool    jkConnected         = false;
static bool    jk32sMode           = true;
static bool    jkAutoConnectPaused = false;
static bool    jkNeedScan          = false;
static bool    jkDataDirty         = false;

static bool    reqConnectBle       = false;
static bool    bleConnectingNow    = false;
static String  reqConnectMac       = "";
static uint8_t reqConnectType      = 0;
static String  reqConnectName      = "";

#define MAX_BLE_LIST 16
struct BleDevInfo {
  String  name;
  String  mac;
  uint8_t addrType;
  int     rssi;
  bool    isJk;
};
static BleDevInfo bleList[MAX_BLE_LIST];
static int        bleListCount      = 0;
static bool       bleScanRunning    = false;
static bool       bleScanReqWeb     = false;
static bool       jkAutoScanConnect = false;

#define MAX_SAVED_BMS 8
struct SavedBms {
  char    name[20];
  char    mac[18];
  uint8_t addrType;
  bool    is32s;
};
static SavedBms savedBms[MAX_SAVED_BMS];
static int      savedBmsCount = 0;
static int      activeBmsIdx  = -1;
static int      reqSwitchBms  = -1;

#define MAX_BMS_PICK 16
struct BmsPickEntry {
  String  name;
  String  mac;
  uint8_t addrType;
  int     rssi;     // -127 neu la pin da luu nhung chua quet thay
  bool    isJk;
  bool    isSaved;
};
static BmsPickEntry bmsPick[MAX_BMS_PICK];
static int          bmsPickCount = 0;
static int          bmsListPage  = 0;
static bool         bmsShowList  = false;
static bool         show4gModal  = false;

static uint8_t  jkBuf[340];
static uint16_t jkBufLen    = 0;
static uint32_t jkLastRxMs  = 0;

static float    jkCells[32]   = {0};
static uint8_t  jkCellNum[32] = {0};
static uint8_t  jkCellCount   = 0;
static float    jkMinCell     = 0.0f;
static float    jkMaxCell     = 0.0f;
static uint8_t  jkMinPos      = 0;
static uint8_t  jkMaxPos      = 0;
static float    jkDeltaMv     = 0.0f;
static float    jkPackV       = 0.0f;
static float    jkPackI       = 0.0f;
static int      jkSoc         = 0;
static float    jkRemAh       = 0.0f;
static float    jkCapAh       = 0.0f;
static float    jkMosTemp     = 0.0f;
static float    jkTemp1       = 0.0f;
static float    jkTemp2       = 0.0f;
static float    jkBalI        = 0.0f;
static bool     jkChgMos      = false;
static bool     jkDisMos      = false;

static uint32_t lastRxTime    = 0;
static uint32_t lastTxTime    = 0;
static uint32_t lastEnergyMs  = 0;

static const int sleepPresets[5] = { 0, 30, 60, 120, 300 };
static const char* sleepLabels[5] = { "OFF", "30s", "1p", "2p", "5p" };
static int      sleepPresetIdx  = 3;
static bool     screenAsleep    = false;
static uint32_t lastActivityMs  = 0;
static int      bmsCellPage     = 0;
static int      settingsPage    = 0;
static uint32_t bootHoldStartMs = 0;

// ================= TIEN ICH CHUOI & MAT MA =================
static String randomToken(int n) {
  static const char A[] = "abcdefghjkmnpqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  String s;
  s.reserve(n + 1);
  for (int i = 0; i < n; i++) s += A[esp_random() % (sizeof(A) - 1)];
  return s;
}

static String defaultDeviceKey() {
  uint64_t mac = ESP.getEfuseMac();
  char buf[24];
  snprintf(buf, sizeof(buf), "zxd_%04x%04x",
           (unsigned)((mac >> 16) & 0xFFFF), (unsigned)((mac >> 32) & 0xFFFF));
  return String(buf);
}

static String jsonEsc(const String& in) {
  String out;
  out.reserve(in.length() + 4);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if ((uint8_t)c >= 0x20) out += c;
  }
  return out;
}

static String hmacSha256Hex(const String& key, const String& data) {
  uint8_t out[32];
  mbedtls_md_context_t ctx;
  mbedtls_md_init(&ctx);
  mbedtls_md_setup(&ctx, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1);
  mbedtls_md_hmac_starts(&ctx, (const unsigned char*)key.c_str(), key.length());
  mbedtls_md_hmac_update(&ctx, (const unsigned char*)data.c_str(), data.length());
  mbedtls_md_hmac_finish(&ctx, out);
  mbedtls_md_free(&ctx);
  char hex[65];
  for (int i = 0; i < 32; i++) snprintf(hex + i * 2, 3, "%02x", out[i]);
  hex[64] = '\0';
  return String(hex);
}

// ================= NVS FLASH =================
static void loadSettingsAndHistory() {
  prefs.begin("zxd4000", false);
  wifiSsid       = prefs.getString("wSsid", "");
  wifiPass       = prefs.getString("wPass", "");
  mqttHost       = prefs.getString("mHost", "broker.emqx.io");
  mqttPort       = prefs.getInt("mPort", 1883);
  mqttKey        = prefs.getString("mKey", "");
  if (mqttKey.length() < 6 || mqttKey == "zxd4000_vanbinh1810") {
    mqttKey = defaultDeviceKey();
    prefs.putString("mKey", mqttKey);
  }
  mqttSecret     = prefs.getString("mSec", DEFAULT_PASS);
  webPw          = prefs.getString("wPw", DEFAULT_PASS);
  if (prefs.getInt("pwVer", 0) < 4) {
    mqttSecret = DEFAULT_PASS;
    webPw      = DEFAULT_PASS;
    prefs.putString("mSec", mqttSecret);
    prefs.putString("wPw", webPw);
    prefs.putInt("pwVer", 4);
  }
  if (mqttSecret.length() < 6) {
    mqttSecret = DEFAULT_PASS;
    prefs.putString("mSec", mqttSecret);
  }
  mqttUser       = prefs.getString("mUser", "");
  mqttPass       = prefs.getString("mPass", "");
  jkMac          = prefs.getString("jkMac", "");
  jkAddrType     = prefs.getUChar("jkType", 0);
  jk32sMode      = prefs.getBool("jk32s", true);
  canBaudIdx     = constrain(prefs.getInt("canBaud", 0), 0, 2);
  canPinSwap     = prefs.getBool("cSwap", false);
  sleepPresetIdx = constrain(prefs.getInt("slpIdx", 3), 0, 4);
  setVoltage     = constrain(prefs.getFloat("setV", 54.6f), 42.0f, 58.5f);
  setCurrent     = constrain(prefs.getFloat("setI", 15.0f), 5.0f, 75.0f);
  cutoffCurrent  = constrain(prefs.getFloat("cutI", 1.5f), 0.5f, 15.0f);
  autoCutoffEn   = prefs.getBool("autoCut", true);
  targetSoc      = constrain(prefs.getInt("socCut", 100), 50, 100);
  maxChargeHours = constrain(prefs.getInt("maxH", 0), 0, 14);
  cellLimit      = constrain(prefs.getFloat("cellLim", 4.25f), 3.40f, 4.35f);
  packTempLimit  = constrain(prefs.getFloat("pTmpLim", 55.0f), 40.0f, 70.0f);
  fanAutoMode    = prefs.getBool("fanAuto", true);
  fanManualPct   = constrain(prefs.getInt("fanPct", 50), 0, 100);
  totalCycles    = prefs.getUInt("cycles", 0);
  totalKwh       = prefs.getFloat("totKwh", 0.0f);
  historyCount   = constrain(prefs.getInt("hCount", 0), 0, MAX_HISTORY);
  savedBmsCount  = constrain(prefs.getInt("bmsCnt", 0), 0, MAX_SAVED_BMS);
  activeBmsIdx   = prefs.getInt("bmsIdx", -1);

  for (int i = 0; i < savedBmsCount; i++) {
    char k[12]; snprintf(k, sizeof(k), "bms_%d", i);
    if (prefs.getBytesLength(k) == sizeof(SavedBms)) {
      prefs.getBytes(k, &savedBms[i], sizeof(SavedBms));
    }
    if (jkMac.length() >= 11 && String(savedBms[i].mac).equalsIgnoreCase(jkMac)) {
      activeBmsIdx = i;
      jkName = String(savedBms[i].name);
    }
  }

  int validHist = 0;
  for (int i = 0; i < historyCount; i++) {
    char key[12], nkey[12];
    snprintf(key, sizeof(key), "rec_%d", i);
    snprintf(nkey, sizeof(nkey), "rn_%d", i);
    if (prefs.getBytesLength(key) == sizeof(ChargeRecord)) {
      prefs.getBytes(key, &history[validHist], sizeof(ChargeRecord));
      historyNote[validHist] = prefs.getString(nkey, history[validHist].fullCutoff ? "DAY" : "DUNG");
      validHist++;
    }
  }
  historyCount = validHist;
  prefs.end();
}

static void saveSettings() {
  prefs.begin("zxd4000", false);
  prefs.putInt("canBaud", canBaudIdx);
  prefs.putBool("cSwap", canPinSwap);
  prefs.putInt("slpIdx", sleepPresetIdx);
  prefs.putBool("jk32s", jk32sMode);
  prefs.putFloat("setV", setVoltage);
  prefs.putFloat("setI", setCurrent);
  prefs.putFloat("cutI", cutoffCurrent);
  prefs.putBool("autoCut", autoCutoffEn);
  prefs.putInt("socCut", targetSoc);
  prefs.putInt("maxH", maxChargeHours);
  prefs.putFloat("cellLim", cellLimit);
  prefs.putFloat("pTmpLim", packTempLimit);
  prefs.putBool("fanAuto", fanAutoMode);
  prefs.putInt("fanPct", fanManualPct);
  prefs.end();
}

static void persistSavedBms() {
  prefs.begin("zxd4000", false);
  prefs.putInt("bmsCnt", savedBmsCount);
  prefs.putInt("bmsIdx", activeBmsIdx);
  for (int i = 0; i < savedBmsCount; i++) {
    char k[12]; snprintf(k, sizeof(k), "bms_%d", i);
    prefs.putBytes(k, &savedBms[i], sizeof(SavedBms));
  }
  prefs.end();
}

static int upsertSavedBms(const String& name, const String& mac, uint8_t addrType, bool is32s) {
  String macUp = mac; macUp.toUpperCase();
  for (int i = 0; i < savedBmsCount; i++) {
    if (String(savedBms[i].mac).equalsIgnoreCase(macUp)) {
      if (name.length() > 0) strncpy(savedBms[i].name, name.c_str(), 19);
      savedBms[i].name[19] = '\0';
      savedBms[i].addrType = addrType;
      savedBms[i].is32s    = is32s;
      activeBmsIdx = i;
      persistSavedBms();
      return i;
    }
  }
  int slot = (savedBmsCount < MAX_SAVED_BMS) ? savedBmsCount++ : (MAX_SAVED_BMS - 1);
  String finalName = name.length() > 0 ? name : ("JK_" + macUp.substring(max(0, (int)macUp.length() - 5)));
  strncpy(savedBms[slot].name, finalName.c_str(), 19); savedBms[slot].name[19] = '\0';
  strncpy(savedBms[slot].mac,  macUp.c_str(), 17);     savedBms[slot].mac[17]  = '\0';
  savedBms[slot].addrType = addrType;
  savedBms[slot].is32s    = is32s;
  activeBmsIdx = slot;
  persistSavedBms();
  return slot;
}

static void deleteSavedBms(int idx) {
  if (idx < 0 || idx >= savedBmsCount) return;
  for (int i = idx; i < savedBmsCount - 1; i++) savedBms[i] = savedBms[i + 1];
  savedBmsCount--;
  if (activeBmsIdx == idx) activeBmsIdx = -1;
  else if (activeBmsIdx > idx) activeBmsIdx--;
  persistSavedBms();
}

static void saveJkMac() {
  prefs.begin("zxd4000", false);
  prefs.putString("jkMac", jkMac);
  prefs.putUChar("jkType", jkAddrType);
  prefs.end();
}

static void saveChargeCycle(bool reachedFull, const String& note) {
  if (sessionDuration < 15 && sessionWh < 1.0f) return;
  totalCycles++;
  totalKwh += (sessionWh / 1000.0f);
  for (int i = MAX_HISTORY - 1; i > 0; i--) {
    history[i]     = history[i - 1];
    historyNote[i] = historyNote[i - 1];
  }
  history[0]     = { totalCycles, sessionAh, sessionWh, sessionDuration, reachedFull };
  historyNote[0] = note.length() > 0 ? note : String(reachedFull ? "DAY" : "DUNG");
  if (historyCount < MAX_HISTORY) historyCount++;

  prefs.begin("zxd4000", false);
  prefs.putUInt("cycles", totalCycles);
  prefs.putFloat("totKwh", totalKwh);
  prefs.putInt("hCount", historyCount);
  for (int i = 0; i < historyCount; i++) {
    char key[12], nkey[12];
    snprintf(key, sizeof(key), "rec_%d", i);
    snprintf(nkey, sizeof(nkey), "rn_%d", i);
    prefs.putBytes(key, &history[i], sizeof(ChargeRecord));
    prefs.putString(nkey, historyNote[i]);
  }
  prefs.end();
}

static void clearHistory() {
  totalCycles = 0; totalKwh = 0.0f; historyCount = 0;
  prefs.begin("zxd4000", false);
  prefs.putUInt("cycles", 0);
  prefs.putFloat("totKwh", 0.0f);
  prefs.putInt("hCount", 0);
  prefs.end();
}

static void pumpCanRx();
static void renderCurrentTab();
static void drawHeaderAndTabs();

// ================= JK BMS BLE DECODER =================
static uint16_t jkU16(const uint8_t* d, int i) { return (uint16_t)d[i] | ((uint16_t)d[i + 1] << 8); }
static uint32_t jkU32(const uint8_t* d, int i) { return (uint32_t)jkU16(d, i) | ((uint32_t)jkU16(d, i + 2) << 16); }

static void decodeJkCellInfo(const uint8_t* d) {
  float sum24 = 0.0f;
  for (int i = 0; i < 24; i++) {
    float cv = jkU16(d, 6 + i * 2) * 0.001f;
    if (cv > 0.5f && cv < 5.0f) sum24 += cv;
  }
  if (sum24 > 10.0f) {
    int offCur = jk32sMode ? 32 : 0;
    int offAlt = jk32sMode ? 0 : 32;
    float pvCur = jkU32(d, 118 + offCur) * 0.001f;
    uint8_t socCur = d[141 + offCur];
    float pvAlt = jkU32(d, 118 + offAlt) * 0.001f;
    uint8_t socAlt = d[141 + offAlt];
    if ((pvCur < sum24 * 0.6f || pvCur > sum24 * 1.6f || socCur > 100) &&
        (pvAlt >= sum24 * 0.85f && pvAlt <= sum24 * 1.45f && socAlt <= 100)) {
      jk32sMode = !jk32sMode;
      if (activeBmsIdx >= 0 && activeBmsIdx < savedBmsCount) {
        savedBms[activeBmsIdx].is32s = jk32sMode;
      }
    }
  }

  int maxCells = jk32sMode ? 32 : 24;
  int off      = jk32sMode ? 32 : 0;

  uint8_t cnt = 0;
  float minV = 99.0f, maxV = 0.0f;
  uint8_t minP = 0, maxP = 0;

  for (int i = 0; i < maxCells; i++) {
    float cv = jkU16(d, 6 + i * 2) * 0.001f;
    if (cv > 0.5f && cv < 5.0f && cnt < 32) {
      jkCells[cnt]   = cv;
      jkCellNum[cnt] = i + 1;
      cnt++;
      if (cv < minV) { minV = cv; minP = cnt; }
      if (cv > maxV) { maxV = cv; maxP = cnt; }
    }
  }
  jkCellCount = cnt;
  jkMinCell   = (cnt > 0) ? minV : 0.0f;
  jkMaxCell   = (cnt > 0) ? maxV : 0.0f;
  jkMinPos    = minP;
  jkMaxPos    = maxP;
  jkDeltaMv   = (cnt > 0) ? (maxV - minV) * 1000.0f : 0.0f;

  jkPackV   = jkU32(d, 118 + off) * 0.001f;
  jkPackI   = (int32_t)jkU32(d, 126 + off) * 0.001f;
  jkTemp1   = (int16_t)jkU16(d, 130 + off) * 0.1f;
  jkTemp2   = (int16_t)jkU16(d, 132 + off) * 0.1f;
  jkMosTemp = (int16_t)jkU16(d, jk32sMode ? (112 + off) : (134 + off)) * 0.1f;
  jkBalI    = (int16_t)jkU16(d, 138 + off) * 0.001f;
  jkSoc     = constrain((int)d[141 + off], 0, 100);
  jkRemAh   = jkU32(d, 142 + off) * 0.001f;
  jkCapAh   = jkU32(d, 146 + off) * 0.001f;
  jkChgMos  = (d[166 + off] != 0);
  jkDisMos  = (d[167 + off] != 0);

  jkLastRxMs  = millis();
  jkDataDirty = true;
}

static void jkSendCmdTo(NimBLERemoteCharacteristic* chr, uint8_t cmd) {
  if (!chr) return;
  uint8_t frame[20] = {0};
  frame[0] = 0xAA; frame[1] = 0x55; frame[2] = 0x90; frame[3] = 0xEB;
  frame[4] = cmd;  frame[5] = 0x00;
  uint8_t sum = 0;
  for (int i = 0; i < 19; i++) sum += frame[i];
  frame[19] = sum;
  bool needResp = !chr->canWriteNoResponse();
  chr->writeValue(frame, 20, needResp);
}

static void jbdSendPoll(NimBLERemoteCharacteristic* chr, uint8_t reg) {
  if (!chr) return;
  // reg = 0x03 (Basic Info) hoac 0x04 (Cell Voltages) chuan JBD / Xiaoxiang BMS
  uint16_t chk = 0x10000U - reg;
  uint8_t frame[7] = { 0xDD, 0xA5, reg, 0x00, (uint8_t)(chk >> 8), (uint8_t)(chk & 0xFF), 0x77 };
  bool needResp = !chr->canWriteNoResponse();
  chr->writeValue(frame, 7, needResp);
}

static NimBLERemoteCharacteristic* jkWriteAltChar = nullptr;
static NimBLERemoteCharacteristic* jbdWriteChar   = nullptr;
static bool     bmsIsJbd        = false;
static uint8_t  jbdBuf[160]     = {0};
static uint16_t jbdBufLen       = 0;
static volatile uint32_t jkRxByteCount = 0;
static volatile bool     jkGotFrame03  = false;
static uint8_t  jkDbgBytes[16] = {0};
static uint8_t  jkDbgLen       = 0;
static uint8_t  jkHdrWin[4]    = {0};

static void decodeJbdFrame(const uint8_t* f, uint16_t totalLen) {
  if (totalLen < 7 || f[0] != 0xDD || f[totalLen - 1] != 0x77) return;
  uint8_t cmd    = f[1];
  uint8_t status = f[2];
  uint8_t dLen   = f[3];
  if (status != 0x00 || (uint16_t)(dLen + 7) != totalLen) return;

  uint16_t sum = status + dLen;
  for (uint8_t i = 0; i < dLen; i++) sum += f[4 + i];
  uint16_t calcChk = (uint16_t)(0x10000U - (sum & 0xFFFFU));
  uint16_t rxChk   = ((uint16_t)f[4 + dLen] << 8) | f[5 + dLen];
  if (calcChk != rxChk) return;

  const uint8_t* p = f + 4;
  bmsIsJbd = true;
  if (cmd == 0x03 && dLen >= 23) {
    jkPackV  = (((uint16_t)p[0] << 8) | p[1]) * 0.01f;
    jkPackI  = ((int16_t)(((uint16_t)p[2] << 8) | p[3])) * 0.01f;
    jkRemAh  = (((uint16_t)p[4] << 8) | p[5]) * 0.01f;
    jkCapAh  = (((uint16_t)p[6] << 8) | p[7]) * 0.01f;
    jkSoc    = constrain((int)p[19], 0, 100);
    jkChgMos = (p[20] & 0x01) != 0;
    jkDisMos = (p[20] & 0x02) != 0;
    uint8_t ntcCnt = p[22];
    if (ntcCnt >= 1 && dLen >= 25) jkTemp1 = ((int)(((uint16_t)p[23] << 8) | p[24]) - 2731) * 0.1f;
    if (ntcCnt >= 2 && dLen >= 27) jkTemp2 = ((int)(((uint16_t)p[25] << 8) | p[26]) - 2731) * 0.1f;
    else jkTemp2 = jkTemp1;
    jkMosTemp = max(jkTemp1, jkTemp2);
    jkLastRxMs  = millis();
    jkDataDirty = true;
  } else if (cmd == 0x04 && dLen >= 4) {
    int nCells = min((int)(dLen / 2), 32);
    uint8_t cnt = 0;
    float minV = 99.0f, maxV = 0.0f;
    uint8_t minP = 0, maxP = 0;
    for (int i = 0; i < nCells; i++) {
      float cv = (((uint16_t)p[i * 2] << 8) | p[i * 2 + 1]) * 0.001f;
      if (cv > 0.5f && cv < 5.0f && cnt < 32) {
        jkCells[cnt]   = cv;
        jkCellNum[cnt] = i + 1;
        cnt++;
        if (cv < minV) { minV = cv; minP = cnt; }
        if (cv > maxV) { maxV = cv; maxP = cnt; }
      }
    }
    jkCellCount = cnt;
    jkMinCell   = (cnt > 0) ? minV : 0.0f;
    jkMaxCell   = (cnt > 0) ? maxV : 0.0f;
    jkMinPos    = minP;
    jkMaxPos    = maxP;
    jkDeltaMv   = (cnt > 0) ? (maxV - minV) * 1000.0f : 0.0f;
    jkLastRxMs  = millis();
    jkDataDirty = true;
  }
}

static void jkSendCmd(uint8_t cmd) {
  jkSendCmdTo(jkWriteChar, cmd);
}

static void jkNotifyCallback(NimBLERemoteCharacteristic* pChr, uint8_t* pData, size_t len, bool isNotify) {
  (void)pChr; (void)isNotify;
  for (size_t k = 0; k < len; k++) {
    uint8_t b = pData[k];
    if (jkDbgLen < 16) jkDbgBytes[jkDbgLen++] = b;
    jkRxByteCount++;

    // 1) Bo ghep khung JK BMS (55 AA EB 90 ... 300 bytes)
    jkHdrWin[0] = jkHdrWin[1];
    jkHdrWin[1] = jkHdrWin[2];
    jkHdrWin[2] = jkHdrWin[3];
    jkHdrWin[3] = b;

    if (jkHdrWin[0] == 0x55 && jkHdrWin[1] == 0xAA && jkHdrWin[2] == 0xEB && jkHdrWin[3] == 0x90) {
      jkBuf[0] = 0x55; jkBuf[1] = 0xAA; jkBuf[2] = 0xEB; jkBuf[3] = 0x90;
      jkBufLen = 4;
    } else if (jkBufLen >= 4 && jkBufLen < sizeof(jkBuf)) {
      jkBuf[jkBufLen++] = b;
      if (jkBufLen == 300) {
        uint8_t crc = 0;
        for (int i = 0; i < 299; i++) crc += jkBuf[i];
        if (crc == jkBuf[299]) {
          bmsIsJbd   = false;
          jkLastRxMs = millis();
          if (jkBuf[4] == 0x03) jkGotFrame03 = true;
          else if (jkBuf[4] == 0x02) decodeJkCellInfo(jkBuf);
        }
        jkBufLen = 0;
      }
    }

    // 2) Bo ghep khung JBD / Xiaoxiang Smart BMS (DD <03|04> 00 <len> ... 77)
    if (jbdBufLen == 0) {
      if (b == 0xDD) jbdBuf[jbdBufLen++] = 0xDD;
    } else if (jbdBufLen == 1) {
      if (b == 0x03 || b == 0x04) jbdBuf[jbdBufLen++] = b;
      else if (b == 0xDD) { jbdBuf[0] = 0xDD; jbdBufLen = 1; }
      else jbdBufLen = 0;
    } else if (jbdBufLen < sizeof(jbdBuf)) {
      jbdBuf[jbdBufLen++] = b;
      if (jbdBufLen >= 4) {
        uint16_t expLen = (uint16_t)jbdBuf[3] + 7;
        if (expLen > sizeof(jbdBuf)) {
          jbdBufLen = 0;
        } else if (jbdBufLen == expLen) {
          decodeJbdFrame(jbdBuf, jbdBufLen);
          jbdBufLen = 0;
        }
      }
    } else {
      jbdBufLen = 0;
    }
  }
}

static void disconnectJkBms(bool pauseAutoReconnect) {
  jkAutoConnectPaused = pauseAutoReconnect;
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    delay(150);
  }
  jkConnected    = false;
  jkWriteChar    = nullptr;
  jkWriteAltChar = nullptr;
  jbdWriteChar   = nullptr;
  jkNotifyChar   = nullptr;
  if (pauseAutoReconnect) {
    jkLastErr = "Da ngat BLE (nhuong App DT)";
  }
}

static void rebuildBmsPickList() {
  bmsPickCount = 0;
  bool savedDirty = false;

  // 1. Dua cac JK BMS quet duoc truc tiep (da sap xep song manh -> yeu) len dau danh sach
  for (int i = 0; i < bleListCount && bmsPickCount < MAX_BMS_PICK; i++) {
    if (!bleList[i].isJk) continue;
    String dName = bleList[i].name;
    bool isSaved = false;
    for (int s = 0; s < savedBmsCount; s++) {
      if (String(savedBms[s].mac).equalsIgnoreCase(bleList[i].mac)) {
        isSaved = true;
        if (dName == "(Khong ten)" && strlen(savedBms[s].name) > 0) {
          dName = String(savedBms[s].name);
        } else if (dName != "(Khong ten)" && dName.length() > 0 &&
                   (strchr(savedBms[s].name, ':') != nullptr || strlen(savedBms[s].name) == 0)) {
          strncpy(savedBms[s].name, dName.c_str(), 19);
          savedBms[s].name[19] = '\0';
          savedDirty = true;
        }
        if (jkMac.equalsIgnoreCase(bleList[i].mac) && dName != "(Khong ten)") {
          jkName = dName;
        }
        break;
      }
    }
    bmsPick[bmsPickCount++] = { dName, bleList[i].mac, bleList[i].addrType, bleList[i].rssi, true, isSaved };
  }
  if (savedDirty) persistSavedBms();

  // 2. Bo sung cac pin da luu trong bo nho nhung tam thoi chua phat song trong lan quet vua roi
  for (int s = 0; s < savedBmsCount && bmsPickCount < MAX_BMS_PICK; s++) {
    bool exists = false;
    for (int p = 0; p < bmsPickCount; p++) {
      if (bmsPick[p].mac.equalsIgnoreCase(savedBms[s].mac)) { exists = true; break; }
    }
    if (!exists) {
      bmsPick[bmsPickCount++] = {
        String(savedBms[s].name), String(savedBms[s].mac), savedBms[s].addrType, -127, true, true
      };
    }
  }

  // 3. Cac thiet bi BLE co ten khac (phong truong hop BMS doi ten an UUID 0xFFE0)
  for (int i = 0; i < bleListCount && bmsPickCount < MAX_BMS_PICK; i++) {
    if (bleList[i].isJk || bleList[i].name == "(Khong ten)") continue;
    bmsPick[bmsPickCount++] = { bleList[i].name, bleList[i].mac, bleList[i].addrType, bleList[i].rssi, false, false };
  }
}

static bool connectJkBmsByMac(const String& mac, uint8_t addrType) {
  bleConnectingNow = true;
  jkLastErr = "";
  if (mac.length() < 11) {
    jkLastErr = "MAC khong hop le";
    bleConnectingNow = false;
    return false;
  }

  NimBLEDevice::getScan()->stop();
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    delay(200);
  }
  if (!jkClient) {
    jkClient = NimBLEDevice::createClient();
  }
  jkClient->setConnectTimeout(4);

  // Xoa du lieu cu de khong hien nham thong so cua pin truoc do
  jkCellCount   = 0;
  jkPackV       = 0.0f;
  jkPackI       = 0.0f;
  jkSoc         = 0;
  jkDeltaMv     = 0.0f;
  jkBufLen      = 0;
  jbdBufLen     = 0;
  bmsIsJbd      = false;
  jkGotFrame03  = false;
  jkDbgLen      = 0;
  jkRxByteCount = 0;
  memset(jkHdrWin, 0, sizeof(jkHdrWin));

  pumpCanRx();
  NimBLEAddress addr(mac.c_str(), addrType);
  if (!jkClient->connect(addr)) {
    pumpCanRx();
    NimBLEAddress addrAlt(mac.c_str(), addrType == 0 ? 1 : 0);
    if (!jkClient->connect(addrAlt)) {
      jkConnected = false;
      jkLastErr = "Khong ket noi duoc (dua gan pin & tat App DT)";
      bleConnectingNow = false;
      return false;
    }
  }
  pumpCanRx();

  NimBLERemoteService* pSvcJk  = jkClient->getService(NimBLEUUID((uint16_t)0xFFE0));
  NimBLERemoteService* pSvcJbd = jkClient->getService(NimBLEUUID((uint16_t)0xFF00));
  if (!pSvcJk && !pSvcJbd) {
    disconnectJkBms(false);
    jkLastErr = "Thiet bi khong co dich vu BMS (FFE0/FF00)";
    bleConnectingNow = false;
    return false;
  }

  jkWriteChar    = nullptr;
  jkWriteAltChar = nullptr;
  jbdWriteChar   = nullptr;
  jkNotifyChar   = nullptr;

  auto subCharacteristic = [](NimBLERemoteCharacteristic* c) {
    // QUAN TRONG: Ghi CCCD 0x2902 voi response=true theo chuan Bluetooth SIG (bat buoc cho chip Barrot 28:D4:1E!)
    if (!c->subscribe(true, jkNotifyCallback, true)) {
      c->subscribe(true, jkNotifyCallback, false);
    }
  };

  if (pSvcJk) {
    auto* chars = pSvcJk->getCharacteristics(true);
    NimBLERemoteCharacteristic* dedicatedWrite = nullptr;
    NimBLERemoteCharacteristic* sharedWrite    = nullptr;
    for (auto* c : *chars) {
      bool canN = c->canNotify();
      bool canW = (c->canWriteNoResponse() || c->canWrite());
      if (canN) {
        subCharacteristic(c);
        if (!jkNotifyChar) jkNotifyChar = c;
      }
      if (canW) {
        if (!canN && !dedicatedWrite) dedicatedWrite = c;
        else if (!sharedWrite) sharedWrite = c;
        else if (!dedicatedWrite) dedicatedWrite = c;
      }
    }
    // Uu tien kenh sharedWrite (Notify+Write 0xFFE1 = UART truyen thang JK BMS); kenh dedicatedWrite tren 28:D4:1E la cong AT
    if (sharedWrite) {
      jkWriteChar    = sharedWrite;
      jkWriteAltChar = dedicatedWrite;
    } else {
      jkWriteChar    = dedicatedWrite;
      jkWriteAltChar = nullptr;
    }
  }

  if (pSvcJbd) {
    auto* charsJ = pSvcJbd->getCharacteristics(true);
    NimBLEUUID uFF02((uint16_t)0xFF02);
    for (auto* c : *charsJ) {
      if (c->canNotify()) {
        subCharacteristic(c);
        if (!jkNotifyChar) jkNotifyChar = c;
      }
      if ((c->canWriteNoResponse() || c->canWrite()) && (c->getUUID().equals(uFF02) || !jbdWriteChar)) {
        jbdWriteChar = c;
      }
    }
  }

  if (!jkNotifyChar || (!jkWriteChar && !jbdWriteChar)) {
    disconnectJkBms(false);
    jkLastErr = "Khong tim thay kenh du lieu BMS";
    bleConnectingNow = false;
    return false;
  }

  delay(200);
  pumpCanRx();

  auto runJkHandshake = [](NimBLERemoteCharacteristic* wChr) {
    if (!wChr) return;
    jkGotFrame03 = false;
    jkSendCmdTo(wChr, 0x97);
    // Cho khung 0x03 (Device Info 300 byte) hoan tat truoc khi gui 0x96 (~450-550ms) de khong xung dot UART tren chip 28:D4:1E
    for (int i = 0; i < 11 && !jkGotFrame03 && jkCellCount == 0; i++) {
      delay(50);
      pumpCanRx();
    }
    delay(60);
    jkSendCmdTo(wChr, 0x96);
    for (int i = 0; i < 20 && jkCellCount == 0; i++) {
      delay(50);
      pumpCanRx();
    }
  };

  if (jkWriteChar) {
    runJkHandshake(jkWriteChar);
    if (jkCellCount == 0 && jkWriteAltChar != nullptr) {
      NimBLERemoteCharacteristic* tmp = jkWriteChar;
      jkWriteChar    = jkWriteAltChar;
      jkWriteAltChar = tmp;
      runJkHandshake(jkWriteChar);
    }
  }
  if (jkCellCount == 0 && jbdWriteChar != nullptr) {
    jbdSendPoll(jbdWriteChar, 0x03);
    delay(200);
    jbdSendPoll(jbdWriteChar, 0x04);
    for (int i = 0; i < 10 && jkCellCount == 0; i++) {
      delay(50);
      pumpCanRx();
    }
  }

  Serial.printf("[BMS] %s FFE0=%d FF00=%d altW=%d jbd=%d rx=%lu cells=%u V=%.2f SOC=%d hex=",
                mac.c_str(), pSvcJk ? 1 : 0, pSvcJbd ? 1 : 0, jkWriteAltChar ? 1 : 0, (int)bmsIsJbd,
                (unsigned long)jkRxByteCount, (unsigned)jkCellCount, jkPackV, jkSoc);
  for (int i = 0; i < jkDbgLen; i++) Serial.printf("%02X", jkDbgBytes[i]);
  Serial.println();

  jkConnected         = true;
  jkAutoConnectPaused = false;
  jkLastRxMs          = millis();
  bleConnectingNow    = false;
  return true;
}

static bool isLikelyJkDevice(NimBLEAdvertisedDevice& dev, const String& name, const String& mac) {
  if (dev.isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0))) return true;
  if (dev.isAdvertisingService(NimBLEUUID((uint16_t)0xFF00))) return true;
  String low = name;
  low.toLowerCase();
  if (low.startsWith("jk") || low.indexOf("jk-") >= 0 || low.indexOf("jk_") >= 0 || low.indexOf("jkbms") >= 0) return true;
  std::string mfg = dev.getManufacturerData();
  if (mfg.size() >= 2 && (uint8_t)mfg[0] == 0x65 && (uint8_t)mfg[1] == 0x0B) return true;
  for (int s = 0; s < savedBmsCount; s++) {
    if (String(savedBms[s].mac).equalsIgnoreCase(mac)) return true;
  }
  return false;
}

static void scanBleDevicesToList() {
  bleScanRunning = true;
  if (jkClient && jkClient->isConnected()) {
    jkClient->disconnect();
    delay(150);
  }
  jkConnected = false;
  bleListCount = 0;
  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->stop();
  pScan->clearResults();
  pScan->setActiveScan(true);
  pScan->setInterval(96);
  pScan->setWindow(64);
  pScan->setDuplicateFilter(true);
  NimBLEScanResults results = pScan->start(4, false);
  pumpCanRx();

  for (int i = 0; i < results.getCount() && bleListCount < MAX_BLE_LIST; i++) {
    NimBLEAdvertisedDevice dev = results.getDevice(i);
    String name = dev.getName().c_str();
    name.trim();
    String mac  = dev.getAddress().toString().c_str();
    bool isJk   = isLikelyJkDevice(dev, name, mac);

    bleList[bleListCount].name     = (name.length() > 0) ? name : "(Khong ten)";
    bleList[bleListCount].mac      = mac;
    bleList[bleListCount].addrType = dev.getAddress().getType();
    bleList[bleListCount].rssi     = dev.getRSSI();
    bleList[bleListCount].isJk     = isJk;
    bleListCount++;
  }

  // Sap xep: JK BMS len dau va uu tien song manh nhat (RSSI lon nhat, vd -65 > -92)
  for (int i = 0; i < bleListCount - 1; i++) {
    for (int j = i + 1; j < bleListCount; j++) {
      bool swapIt = false;
      if (!bleList[i].isJk && bleList[j].isJk) swapIt = true;
      else if (bleList[i].isJk == bleList[j].isJk && bleList[j].rssi > bleList[i].rssi) swapIt = true;
      if (swapIt) {
        BleDevInfo tmp = bleList[i];
        bleList[i] = bleList[j];
        bleList[j] = tmp;
      }
    }
  }

  pScan->clearResults();
  rebuildBmsPickList();
  bleScanRunning = false;
}

static bool scanAndConnectStrongestJk() {
  jkAutoConnectPaused = false;
  scanBleDevicesToList();
  for (int i = 0; i < bleListCount; i++) {
    if (bleList[i].isJk) {
      jkMac      = bleList[i].mac;
      jkAddrType = bleList[i].addrType;
      jkName     = bleList[i].name != "(Khong ten)" ? bleList[i].name : jkMac;
      saveJkMac();
      upsertSavedBms(jkName, jkMac, jkAddrType, jk32sMode);
      return connectJkBmsByMac(jkMac, jkAddrType);
    }
  }
  jkLastErr = "Khong tim thay pin JK BMS nao gan day";
  return false;
}

// ================= QUAT PWM =================
static void initFanPWM() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcAttach(FAN_PWM_PIN, FAN_PWM_FREQ, FAN_PWM_RES);
#else
  ledcSetup(FAN_PWM_CH, FAN_PWM_FREQ, FAN_PWM_RES);
  ledcAttachPin(FAN_PWM_PIN, FAN_PWM_CH);
#endif
}

static void updateFanSpeed() {
  if (fanAutoMode) {
    float refTemp = canOnline ? actualTemp : 25.0f;
    if (jkConnected && (millis() - jkLastRxMs < 10000UL) && jkMosTemp > refTemp && jkMosTemp < 120.0f) {
      refTemp = jkMosTemp;
    }
    if (!isCharging && refTemp < 36.0f) fanCurrentPct = 0;
    else if (refTemp <= 35.0f) fanCurrentPct = 30;
    else if (refTemp >= 60.0f) fanCurrentPct = 100;
    else fanCurrentPct = (int)(30 + (refTemp - 35.0f) * (70.0f / 25.0f));
  } else {
    fanCurrentPct = constrain(fanManualPct, 0, 100);
  }
  uint32_t duty = map(fanCurrentPct, 0, 100, 0, 255);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  ledcWrite(FAN_PWM_PIN, duty);
#else
  ledcWrite(FAN_PWM_CH, duty);
#endif
}

// ================= CAN BUS ZTE ZXD4000 & HO TRO DAO CHAN CN1 =================
static bool isCanRxPinStuckLow(gpio_num_t rxPin) {
  pinMode((int)rxPin, INPUT_PULLUP);
  delayMicroseconds(300);
  for (int i = 0; i < 6; i++) {
    if (digitalRead((int)rxPin) == HIGH) return false;
    delayMicroseconds(500);
  }
  return true;
}

static void uninstallCAN() {
  if (!canInstalled) return;
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) {
    if (st.state == TWAI_STATE_RUNNING) {
      twai_stop();
    } else if (st.state == TWAI_STATE_RECOVERING) {
      delay(30);
      twai_stop();
    }
  }
  twai_driver_uninstall();
  canInstalled = false;
  canOnline = false;
}

static void initCAN(int baudIndex) {
  uninstallCAN();
  canBaudIdx = constrain(baudIndex, 0, 2);
  gpio_num_t txPin = canPinSwap ? GPIO_NUM_27 : GPIO_NUM_22;
  gpio_num_t rxPin = canPinSwap ? GPIO_NUM_22 : GPIO_NUM_27;

  // Neu chan CRX dang bi keo cung xuong GND (chua cam mach hoac cham mass), hoan khoi dong TWAI de tranh bao loi ngat
  if (isCanRxPinStuckLow(rxPin)) {
    canOnline = false;
    return;
  }

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(txPin, rxPin, TWAI_MODE_NORMAL);
  g_config.tx_queue_len = 4;
  g_config.rx_queue_len = 16;
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  if (canBaudIdx == 1) t_config = TWAI_TIMING_CONFIG_125KBITS();
  else if (canBaudIdx == 2) t_config = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    // QUAN TRONG: twai_driver_install dat rx_io = GPIO_FLOATING; bat lai PULLUP de tranh nhieu tren ESP32-D0WD-V3 khi de ho chan CN1!
    gpio_pullup_en(rxPin);
    gpio_pulldown_dis(rxPin);
    delayMicroseconds(200);
    if (twai_start() == ESP_OK) {
      canInstalled = true;
    } else {
      twai_driver_uninstall();
    }
  }
  canOnline = false;
}

static bool safeCanTransmit(twai_message_t& txMsg) {
  if (!canInstalled) return false;
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return false;
  if (st.state != TWAI_STATE_RUNNING) return false;
  // Khong xep chong khung TX khi bus chua co thiet bi ACK (tranh tran hang doi & loi twai.c:184 tren IDF 4.4)
  if (!canOnline && st.msgs_to_tx > 0) return false;
  if (st.msgs_to_tx >= 3) return false;
  if (!canOnline) txMsg.ss = 1; // Single-shot khi dang do tim ZXD4000 (khong treo lap vo han khi chua cam SN65HVD230)
  return (twai_transmit(&txMsg, pdMS_TO_TICKS(15)) == ESP_OK);
}

static void checkCanHealth() {
  if (!canInstalled) {
    gpio_num_t rxPin = canPinSwap ? GPIO_NUM_22 : GPIO_NUM_27;
    if (!isCanRxPinStuckLow(rxPin)) {
      initCAN(canBaudIdx);
    }
    return;
  }
  twai_status_info_t st;
  if (twai_get_status_info(&st) == ESP_OK) {
    canTxErr = st.tx_error_counter;
    canRxErr = st.rx_error_counter;
    if (st.state == TWAI_STATE_BUS_OFF || st.state == TWAI_STATE_STOPPED) {
      if (st.state == TWAI_STATE_BUS_OFF) canBusOffCount++;
      // Khoi tao lai driver sach 100% thay vi twai_initiate_recovery() de tranh assert tx_msg_count < 0 tren ESP32 V3
      initCAN(canBaudIdx);
    }
  }
}

static void pushCanLog(const twai_message_t& msg) {
  if (canLogPaused) return;
  for (int i = MAX_CAN_LOG - 1; i > 0; i--) canLogs[i] = canLogs[i - 1];
  canLogs[0].id  = msg.identifier;
  canLogs[0].dlc = min((uint8_t)8, msg.data_length_code);
  memcpy(canLogs[0].data, msg.data, canLogs[0].dlc);
  if (canLogCount < MAX_CAN_LOG) canLogCount++;
  canLogDirty = true;
}

static void sendZteVoltageCurrent(float voltage, float current, bool saveOffline = false) {
  if (!canInstalled) return;
  voltage = constrain(voltage, 42.0f, 58.5f);
  current = constrain(current, 5.0f, 75.0f);
  uint16_t vRaw = (uint16_t)roundf(voltage * 10.0f);
  uint16_t iRaw = (uint16_t)roundf(current * 10.0f);

  twai_message_t txMsg = {};
  txMsg.identifier = saveOffline ? 0x12780022 : 0x12780020;
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = saveOffline ? 0x22 : 0x20;
  txMsg.data[2] = 0x02;
  txMsg.data[3] = 0x58;
  txMsg.data[4] = (vRaw >> 8) & 0xFF;
  txMsg.data[5] = vRaw & 0xFF;
  txMsg.data[6] = (iRaw >> 8) & 0xFF;
  txMsg.data[7] = iRaw & 0xFF;
  safeCanTransmit(txMsg);
}

static void sendZtePowerState(bool enableOutput) {
  if (!canInstalled) return;
  twai_message_t txMsg = {};
  txMsg.identifier = 0x12780030 | ((uint32_t)moduleAddr << 8);
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = 0x30;
  txMsg.data[2] = enableOutput ? 0x01 : 0x00;
  txMsg.data[3] = enableOutput ? 0x10 : 0x00;
  safeCanTransmit(txMsg);
}

static void pollZteTelemetry() {
  if (!canInstalled) return;
  twai_message_t txMsg = {};
  txMsg.identifier = 0x1A780012 | ((uint32_t)moduleAddr << 8);
  txMsg.extd = 1;
  txMsg.data_length_code = 8;
  txMsg.data[0] = 0x78;
  txMsg.data[1] = 0x10;
  safeCanTransmit(txMsg);
}

static void decodeZteFrame(const twai_message_t& rxMsg) {
  if (!rxMsg.extd || rxMsg.data_length_code < 8) return;
  if ((rxMsg.identifier & 0xFF00FF00) == 0x1A007800) moduleAddr = (rxMsg.identifier >> 16) & 0xFF;
  if ((rxMsg.identifier & 0xFF00FFFF) == 0x1A007810 && rxMsg.data[1] == 0x42) {
    actualVoltage = (((uint16_t)rxMsg.data[2] << 8) | rxMsg.data[3]) / 10.0f;
    actualCurrent = (((uint16_t)rxMsg.data[4] << 8) | rxMsg.data[5]) / 10.0f;
    actualPower   = actualVoltage * actualCurrent;
    actualTemp    = ((int16_t)(((uint16_t)rxMsg.data[6] << 8) | rxMsg.data[7])) / 10.0f;
  }
}

static void pumpCanRx() {
  if (!canInstalled) return;
  twai_message_t rxMsg;
  while (twai_receive(&rxMsg, 0) == ESP_OK) {
    lastRxTime = millis();
    if (!canOnline) {
      canOnline = true;
      if (!screenAsleep) drawHeaderAndTabs();
    }
    pushCanLog(rxMsg);
    decodeZteFrame(rxMsg);
  }
}

// ================= LOGIC SAC, KHOI DONG MEM, GIAM DONG NHIET & BAO VE =================
static float computeEffectiveCurrent() {
  float maxAllowed = setCurrent;
  thermalDerating = false;

  if (canOnline && actualTemp > 62.0f) {
    float factor = constrain(1.0f - (actualTemp - 62.0f) * (0.60f / 11.0f), 0.35f, 1.0f);
    maxAllowed = min(maxAllowed, max(5.0f, setCurrent * factor));
    thermalDerating = true;
  }

  bool jkFresh = jkConnected && (millis() - jkLastRxMs < 10000UL) && jkPackV > 1.0f;
  if (jkFresh) {
    float btMax = -99.0f;
    if (jkTemp1 > -30.0f && jkTemp1 < 125.0f) btMax = max(btMax, jkTemp1);
    if (jkTemp2 > -30.0f && jkTemp2 < 125.0f) btMax = max(btMax, jkTemp2);
    float warnTemp = packTempLimit - 8.0f;
    if (btMax > warnTemp) {
      float factor = constrain(1.0f - (btMax - warnTemp) * (0.60f / 7.0f), 0.35f, 1.0f);
      maxAllowed = min(maxAllowed, max(5.0f, setCurrent * factor));
      thermalDerating = true;
    }
  }

  if (activeCmdCurrent < maxAllowed) {
    activeCmdCurrent = min(maxAllowed, activeCmdCurrent + 5.0f);
  } else {
    activeCmdCurrent = maxAllowed;
  }
  return activeCmdCurrent;
}

static int computeEtaMinutes() {
  if (!isCharging || !jkConnected || (millis() - jkLastRxMs > 12000UL)) return -1;
  if (jkCapAh < 1.0f || jkCapAh > 1200.0f || jkSoc >= targetSoc) return 0;
  float chgI = (jkPackI > 0.3f) ? jkPackI : actualCurrent;
  if (chgI < 0.3f) return -1;
  float needAh = ((float)(targetSoc - jkSoc) / 100.0f) * jkCapAh;
  float mins   = (needAh / chgI) * 60.0f + (targetSoc >= 98 ? 10.0f : 2.0f);
  return constrain((int)roundf(mins), 1, 1440);
}

static void startCharging() {
  lastStopReason   = "";
  isCharging       = true;
  chargeCompleted  = false;
  thermalDerating  = false;
  activeCmdCurrent = min(setCurrent, 5.0f);
  sessionAh        = 0.0f;
  sessionWh        = 0.0f;
  sessionDuration  = 0;
  sessionStartMs   = millis();
  lastEnergyMs     = millis();
  lowCurrStartMs   = 0;
  socCutStartMs    = 0;
  canLostSinceMs   = 0;
  noLoadStartMs    = 0;
  mainUiDirty      = true;
  forceMqttPub     = true;
  sendZteVoltageCurrent(setVoltage, activeCmdCurrent, false);
  sendZtePowerState(true);
}

static void stopCharging(bool reachedFull, const char* reason = "") {
  String why = (reason && reason[0]) ? String(reason) : String(reachedFull ? "DAY - TU NGAT" : "NGUOI DUNG DUNG");
  if (isCharging) saveChargeCycle(reachedFull, why);
  isCharging       = false;
  chargeCompleted  = reachedFull;
  thermalDerating  = false;
  activeCmdCurrent = 5.0f;
  lowCurrStartMs   = 0;
  socCutStartMs    = 0;
  canLostSinceMs   = 0;
  noLoadStartMs    = 0;
  lastStopReason   = why;
  mainUiDirty      = true;
  forceMqttPub     = true;
  sendZtePowerState(false);
  sendZtePowerState(false);
}

// Chuyen an toan tu che do Sac ZTE sang Menu / Cong cu khac (ngat ngo ra ZXD4000 truoc khi reboot)
static void safeSwitchBootMode(BootTarget target, const char* reason) {
  if (isCharging) {
    stopCharging(false, reason);
  }
  for (int i = 0; i < 3; i++) {
    sendZtePowerState(false);
    delay(25);
  }
  if (mqttClient.connected()) mqttClient.disconnect();
  disconnectJkBms(false);
  rebootToTarget(target);
}

static void updateChargingLogic() {
  if (!isCharging) return;
  uint32_t now = millis();
  float dtHours = (now - lastEnergyMs) / 3600000.0f;
  lastEnergyMs = now;
  sessionDuration = (now - sessionStartMs) / 1000;

  if (canOnline && dtHours > 0.0f && dtHours < 0.05f) {
    sessionAh += actualCurrent * dtHours;
    sessionWh += actualPower * dtHours;
  }

  bool jkFresh = jkConnected && (now - jkLastRxMs < 10000UL) && jkPackV > 1.0f;

  static uint8_t  ovCellHits  = 0;
  static uint8_t  otZxdHits   = 0;
  static uint8_t  otBmsHits   = 0;
  static uint32_t chgMosOffMs = 0;

  if (!canOnline) {
    if (canLostSinceMs == 0) canLostSinceMs = now;
    else if (now - canLostSinceMs >= 15000UL) {
      stopCharging(false, "MAT TIN HIEU CAN (>15S)");
      return;
    }
  } else {
    canLostSinceMs = 0;
  }

  if (canOnline && actualTemp >= 75.0f && actualTemp < 150.0f) {
    if (++otZxdHits >= 3) { otZxdHits = 0; stopCharging(false, "QUA NHIET ZXD4000 (>=75C)"); return; }
  } else otZxdHits = 0;

  if (jkFresh && jkMaxCell >= cellLimit) {
    if (++ovCellHits >= 3) { ovCellHits = 0; stopCharging(false, "BAO VE QUA AP CELL"); return; }
  } else ovCellHits = 0;

  if (jkFresh) {
    float bt1 = (jkTemp1 > -30.0f && jkTemp1 < 125.0f) ? jkTemp1 : 25.0f;
    float bt2 = (jkTemp2 > -30.0f && jkTemp2 < 125.0f) ? jkTemp2 : 25.0f;
    float mT  = (jkMosTemp > -30.0f && jkMosTemp < 135.0f) ? jkMosTemp : 25.0f;
    if (mT >= 85.0f || max(bt1, bt2) >= packTempLimit) {
      if (++otBmsHits >= 3) { otBmsHits = 0; stopCharging(false, "QUA NHIET PIN / BMS"); return; }
    } else otBmsHits = 0;
  } else otBmsHits = 0;

  if (jkFresh && !jkChgMos && sessionDuration >= 15) {
    if (chgMosOffMs == 0) chgMosOffMs = now;
    else if (now - chgMosOffMs >= 8000UL) {
      chgMosOffMs = 0;
      bool nearFull = (jkSoc >= min(targetSoc, 95));
      stopCharging(nearFull, nearFull ? "BMS NGAT MOS (PIN DAY)" : "BMS DONG MOS SAC");
      return;
    }
  } else chgMosOffMs = 0;

  uint32_t limitSec = (maxChargeHours > 0 ? (uint32_t)maxChargeHours : 14UL) * 3600UL;
  if (sessionDuration >= limitSec) {
    stopCharging(false, maxChargeHours > 0 ? "HET HEN GIO SAC" : "QUA GIO AN TOAN (14H)");
    return;
  }

  if (targetSoc < 100 && jkFresh && sessionDuration >= 15) {
    if (jkSoc >= targetSoc) {
      if (socCutStartMs == 0) socCutStartMs = now;
      else if (now - socCutStartMs >= 10000UL) {
        stopCharging(true, "DAT SOC MUC TIEU");
        return;
      }
    } else socCutStartMs = 0;
  } else socCutStartMs = 0;

  if (canOnline && actualCurrent < 0.2f && sessionAh < 0.03f && (!jkFresh || jkSoc < 95)) {
    if (noLoadStartMs == 0) noLoadStartMs = now;
    else if (now - noLoadStartMs >= 300000UL) {
      stopCharging(false, "CHUA CAM PIN / KHONG TAI");
      return;
    }
  } else noLoadStartMs = 0;

  if (autoCutoffEn && sessionDuration >= 30) {
    bool chargedEnough = (sessionAh >= 0.05f) || (jkFresh && jkSoc >= 95);
    bool byCan = (canOnline && chargedEnough && actualVoltage >= (setVoltage - 0.3f) && actualCurrent <= cutoffCurrent);
    bool byBms = (jkFresh && jkSoc >= 100 && fabs(jkPackI) <= cutoffCurrent);
    if (byCan || byBms) {
      if (lowCurrStartMs == 0) lowCurrStartMs = now;
      else if (now - lowCurrStartMs >= 30000UL) stopCharging(true, "SAC DAY - TU NGAT");
    } else {
      lowCurrStartMs = 0;
    }
  }
}

// ================= GIAO DIEN MAN HINH 2.8" TRUC QUAN, CO DANH SACH CHON PIN JK BMS =================
static void setScreenPower(bool on) {
  screenAsleep = !on;
  digitalWrite(TFT_BL_PIN, on ? HIGH : LOW);
  if (on) lastActivityMs = millis();
}

static void runTouchCalibration() {
  setScreenPower(true);
  CydTouch::runCalibration(pumpCanRx);
  saveSettings();
  lastActivityMs = millis();
  renderCurrentTab();
}

static void drawStatusPill(int x, int y, int w, int h, uint16_t bg, const char* txt, uint16_t fg = UiCol::TEXT) {
  tft.fillRoundRect(x, y, w, h, 4, bg);
  tft.drawRoundRect(x, y, w, h, 4, UiCol::BORDER);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(fg, bg);
  tft.drawString(txt, x + w / 2, y + h / 2, 2);
}

static void drawSignalBars(int x, int bottomY, int rssi) {
  int bars = 0;
  uint16_t col = UiCol::MUTED;
  if (rssi > -120) {
    if (rssi >= -72)      { bars = 4; col = UiCol::GREEN_TXT; }
    else if (rssi >= -82) { bars = 3; col = UiCol::GREEN_TXT; }
    else if (rssi >= -90) { bars = 2; col = UiCol::YELLOW; }
    else                  { bars = 1; col = UiCol::ORANGE_TXT; }
  }
  for (int b = 0; b < 4; b++) {
    int bh = 5 + b * 4;
    int bx = x + b * 4;
    uint16_t c = (b < bars) ? col : UiCol::CARD2;
    tft.fillRect(bx, bottomY - bh, 3, bh, c);
  }
}

static void drawBatteryGaugeIcon(int x, int y, int w, int h, int soc) {
  soc = constrain(soc, 0, 100);
  uint16_t fillCol = (soc >= 50) ? UiCol::BTN_GREEN : (soc >= 20 ? UiCol::BTN_ORANGE : UiCol::BTN_RED);
  uint16_t bdCol   = (soc >= 50) ? UiCol::GREEN_TXT : (soc >= 20 ? UiCol::YELLOW : UiCol::RED_TXT);
  tft.fillRoundRect(x, y, w, h, 5, rgb565(10, 18, 32));
  tft.drawRoundRect(x, y, w, h, 5, bdCol);
  tft.fillRoundRect(x + w, y + h / 2 - 6, 4, 12, 2, bdCol); // Cuc duong pin
  int fw = ((w - 6) * soc) / 100;
  if (fw > 0) tft.fillRoundRect(x + 3, y + 3, fw, h - 6, 3, fillCol);
  char sb[10];
  snprintf(sb, sizeof(sb), "%d%%", soc);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(UiCol::TEXT);
  tft.drawString(sb, x + w / 2, y + h / 2 + 1, 2);
}

static void drawHeaderAndTabs() {
  tft.fillRect(0, 0, SCREEN_W, 25, UiCol::HEADER);
  tft.drawFastHLine(0, 24, SCREEN_W, UiCol::BORDER);

  // Cham tron trang thai Wi-Fi + IP ro net
  tft.fillCircle(9, 12, 4, apMode ? UiCol::YELLOW : UiCol::GREEN_TXT);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(apMode ? UiCol::YELLOW : UiCol::TEXT, UiCol::HEADER);
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  tft.drawString(ipStr, 17, 12, 2);

  drawStatusPill(164, 3, 36, 19, mqttOnline ? UiCol::BTN_GREEN : UiCol::CARD2,
                 "4G", mqttOnline ? UiCol::TEXT : UiCol::MUTED);

  char bmsBadge[12];
  uint16_t bmsBg = UiCol::CARD2;
  uint16_t bmsFg = UiCol::MUTED;
  if (jkConnected) {
    snprintf(bmsBadge, sizeof(bmsBadge), "%d%%", jkSoc);
    bmsBg = UiCol::BTN_GREEN;
    bmsFg = UiCol::TEXT;
  } else if (jkAutoConnectPaused) {
    snprintf(bmsBadge, sizeof(bmsBadge), "NGAT");
    bmsBg = UiCol::BTN_RED;
    bmsFg = UiCol::TEXT;
  } else {
    snprintf(bmsBadge, sizeof(bmsBadge), "BMS");
  }
  drawStatusPill(203, 3, 55, 19, bmsBg, bmsBadge, bmsFg);

  drawStatusPill(261, 3, 55, 19, canOnline ? UiCol::BTN_GREEN : UiCol::CARD2,
                 canOnline ? canBaudLabels[canBaudIdx] : "CAN--",
                 canOnline ? UiCol::TEXT : UiCol::MUTED);

  tft.fillRect(0, 204, SCREEN_W, 36, UiCol::BG);
  tft.drawFastHLine(0, 204, SCREEN_W, UiCol::BORDER);

  bool confirmExit = (menuExitConfirmUntil > millis());
  const char* labels[5] = { "SAC", "BMS", "CAI", "LSU", "CAN" };
  for (int i = 0; i < 5; i++) {
    int bx = 2 + i * 53;
    bool act = ((int)currentTab == i);
    uiDrawBtn(bx, 206, 50, 32, act ? UiCol::BTN_BLUE : UiCol::NAV_IDLE,
              labels[i], 2, UiCol::TEXT, act ? (uint16_t)0xFFFF : UiCol::BORDER);
    if (act) tft.fillRect(bx + 6, 206, 38, 3, UiCol::CYAN);
  }
  uiDrawBtn(267, 206, 51, 32, confirmExit ? UiCol::BTN_RED : UiCol::BTN_ORANGE,
            confirmExit ? "THOAT" : "MENU", 2, UiCol::TEXT, 0xFFFF);
}

static void drawMainDynamic() {
  char buf[64];

  // 3 o thong so thuc o hang tren
  tft.setTextDatum(MC_DATUM);
  tft.setTextPadding(90);
  tft.setTextColor(canOnline ? UiCol::GREEN_TXT : UiCol::MUTED, UiCol::CARD);
  snprintf(buf, sizeof(buf), "%.1fV", actualVoltage);
  tft.drawString(buf, 54, 57, 4);

  tft.setTextColor(canOnline ? UiCol::CYAN : UiCol::MUTED, UiCol::CARD);
  snprintf(buf, sizeof(buf), "%.1fA", actualCurrent);
  tft.drawString(buf, 158, 57, 4);

  tft.setTextPadding(96);
  tft.setTextColor(actualTemp >= 62.0f ? UiCol::RED_TXT : UiCol::YELLOW, UiCol::CARD);
  snprintf(buf, sizeof(buf), "%.0fW | %.0fC", actualPower, actualTemp);
  tft.drawString(buf, 264, 56, 2);
  tft.setTextPadding(0);

  // Thanh PIN do hoa truc quan (cham vao nhay sang tab BMS de chon pin!)
  if (jkConnected) {
    uint16_t barBorder = (jkSoc >= 25) ? UiCol::GREEN_TXT : UiCol::YELLOW;
    tft.fillRoundRect(4, 75, 312, 22, 5, rgb565(10, 22, 38));
    int fillW = map(constrain(jkSoc, 0, 100), 0, 100, 0, 308);
    if (fillW > 0) {
      uint16_t fillC = (jkSoc >= 45) ? rgb565(12, 118, 66) : (jkSoc >= 20 ? rgb565(140, 88, 10) : rgb565(148, 28, 38));
      tft.fillRoundRect(6, 77, fillW, 18, 4, fillC);
    }
    tft.drawRoundRect(4, 75, 312, 22, 5, barBorder);
    String shortPin = jkName.substring(0, 11);
    snprintf(buf, sizeof(buf), "%s: %d%% | %.2fV | dV:%.0fmV",
             shortPin.c_str(), jkSoc, jkPackV, jkDeltaMv);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::TEXT);
    tft.drawString(buf, 160, 86, 2);
  } else {
    uiDrawCard(4, 75, 312, 22, UiCol::CARD, UiCol::YELLOW);
    tft.setTextDatum(MC_DATUM);
    if (isCharging || sessionWh >= 1.0f) {
      tft.setTextColor(UiCol::CYAN, UiCol::CARD);
      snprintf(buf, sizeof(buf), "Nap: %.2fAh (%.0fWh) | TG:%02lu:%02lu | Q:%d%%",
               sessionAh, sessionWh, (unsigned long)(sessionDuration / 60),
               (unsigned long)(sessionDuration % 60), fanCurrentPct);
      tft.drawString(buf, 160, 86, 2);
    } else {
      tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
      tft.drawString("Chua chon Pin JK -> Cham day de QUET PIN", 160, 86, 2);
    }
  }

  if (mainUiDirty) {
    mainUiDirty = false;
    uiDrawCard(59, 100, 98, 38, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    snprintf(buf, sizeof(buf), "%.1fV", setVoltage);
    tft.drawString(buf, 108, 120, 4);

    uiDrawCard(59, 142, 98, 38, UiCol::CARD, UiCol::BORDER);
    tft.setTextColor(UiCol::CYAN, UiCol::CARD);
    snprintf(buf, sizeof(buf), "%.1fA", setCurrent);
    tft.drawString(buf, 108, 162, 4);

    if (isCharging) {
      uiDrawBtn2Line(214, 100, 102, 80, UiCol::BTN_RED, "DUNG SAC", "DANG CHAY");
    } else if (chargeCompleted) {
      uiDrawBtn2Line(214, 100, 102, 80, UiCol::BTN_GREEN, "DA DAY!", "SAC LAI");
    } else {
      uiDrawBtn2Line(214, 100, 102, 80, UiCol::BTN_GREEN, "BAT SAC", "SAN SANG");
    }
  }

  tft.fillRect(2, 183, 316, 19, UiCol::BG);
  tft.setTextDatum(MC_DATUM);
  if (menuExitConfirmUntil > millis()) {
    tft.setTextColor(UiCol::RED_TXT, UiCol::BG);
    tft.drawString("Bam 'THOAT' lan nua de dung & ve Menu!", 160, 192, 2);
  } else if (chargeCompleted) {
    tft.setTextColor(UiCol::GREEN_TXT, UiCol::BG);
    snprintf(buf, sizeof(buf), "HOAN TAT: %s", lastStopReason.substring(0, 24).c_str());
    tft.drawString(buf, 160, 192, 2);
  } else if (isCharging) {
    if (thermalDerating) {
      tft.setTextColor(UiCol::ORANGE_TXT, UiCol::BG);
      snprintf(buf, sizeof(buf), "GIAM DONG BAO VE NHIET -> %.1fA", activeCmdCurrent);
    } else {
      tft.setTextColor(UiCol::YELLOW, UiCol::BG);
      snprintf(buf, sizeof(buf), "DANG SAC | SOC:%d%% | Cat:%s %.1fA",
               targetSoc, autoCutoffEn ? "ON" : "OFF", cutoffCurrent);
    }
    tft.drawString(buf, 160, 192, 2);
  } else if (lastStopReason.length() > 0) {
    tft.setTextColor(UiCol::ORANGE_TXT, UiCol::BG);
    snprintf(buf, sizeof(buf), "DUNG: %s", lastStopReason.substring(0, 28).c_str());
    tft.drawString(buf, 160, 192, 2);
  } else {
    tft.setTextColor(UiCol::MUTED, UiCol::BG);
    snprintf(buf, sizeof(buf), "Quat:%d%% | Bao ve Cell:%.2fV | MENU: 4-in-1", fanCurrentPct, cellLimit);
    tft.drawString(buf, 160, 192, 2);
  }
}

static void drawBmsPickerList() {
  rebuildBmsPickList();
  tft.fillRect(0, 60, SCREEN_W, 143, UiCol::BG);

  if (bleScanRunning) {
    uiDrawCard(10, 74, 300, 108, UiCol::CARD, UiCol::CYAN);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString("DANG QUET BLUETOOTH JK BMS...", 160, 110, 2);
    tft.setTextColor(UiCol::MUTED, UiCol::CARD);
    tft.drawString("Cho ~3-4 giay de tim tat ca pin gan day", 160, 142, 2);
    return;
  }

  if (bmsPickCount == 0) {
    uiDrawCard(8, 68, 304, 124, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString("Chua co pin JK BMS trong danh sach", 160, 106, 2);
    tft.setTextColor(UiCol::TEXT, UiCol::CARD);
    tft.drawString("Bam nut 'QUET PIN' mau xanh o tren!", 160, 136, 2);
    if (jkLastErr.length() > 0) {
      tft.setTextColor(UiCol::ORANGE_TXT, UiCol::CARD);
      tft.drawString(jkLastErr.substring(0, 36), 160, 164, 2);
    }
    return;
  }

  int totalPages = max(1, (bmsPickCount + 3) / 4);
  if (bmsListPage >= totalPages) bmsListPage = 0;
  int startIdx = bmsListPage * 4;

  for (int r = 0; r < 4; r++) {
    int idx = startIdx + r;
    if (idx >= bmsPickCount) break;
    const BmsPickEntry& it = bmsPick[idx];
    int ry = 61 + r * 29;
    bool isAct = jkConnected && it.mac.equalsIgnoreCase(jkMac);

    uint16_t rowBg = isAct ? rgb565(10, 56, 40) : UiCol::CARD;
    uint16_t rowBd = isAct ? UiCol::GREEN_TXT : (it.isJk ? UiCol::BORDER : UiCol::BTN_GRAY);
    tft.fillRoundRect(4, ry, 312, 27, 5, rowBg);
    tft.drawRoundRect(4, ry, 312, 27, 5, rowBd);

    drawSignalBars(10, ry + 22, it.rssi);

    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(it.isJk ? UiCol::TEXT : UiCol::MUTED, rowBg);
    String dispName = it.name.substring(0, 17);
    tft.drawString(dispName, 29, ry + 13, 2);

    char rssiTxt[16];
    if (it.rssi > -120) snprintf(rssiTxt, sizeof(rssiTxt), "%ddB", it.rssi);
    else snprintf(rssiTxt, sizeof(rssiTxt), "Da luu");
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(it.rssi >= -80 ? UiCol::GREEN_TXT : UiCol::MUTED, rowBg);
    tft.drawString(rssiTxt, 234, ry + 13, 2);

    uiDrawBtn(239, ry + 3, 73, 21,
              isAct ? UiCol::BTN_GREEN : UiCol::BTN_BLUE,
              isAct ? "DANG NOI" : "CHON >", 2, UiCol::TEXT,
              isAct ? UiCol::GREEN_TXT : UiCol::CYAN);
  }

  // Thanh phan trang hoac thong bao ket noi o day y=179..202
  uiDrawBtn(4,   179, 68, 23, totalPages > 1 ? UiCol::BTN_GRAY : UiCol::NAV_IDLE, "< TRUOC", 2);
  uiDrawBtn(248, 179, 68, 23, totalPages > 1 ? UiCol::BTN_GRAY : UiCol::NAV_IDLE, "TIEP >",  2);
  tft.setTextDatum(MC_DATUM);
  char pgBuf[40];
  if (jkLastErr.length() > 0 && !jkConnected) {
    tft.setTextColor(UiCol::ORANGE_TXT, UiCol::BG);
    snprintf(pgBuf, sizeof(pgBuf), "%s", jkLastErr.substring(0, 22).c_str());
  } else {
    tft.setTextColor(UiCol::YELLOW, UiCol::BG);
    snprintf(pgBuf, sizeof(pgBuf), "Trang %d/%d (%d pin)", bmsListPage + 1, totalPages, bmsPickCount);
  }
  tft.drawString(pgBuf, 160, 190, 2);
}

static void drawBmsDynamic() {
  if (bmsShowList || !jkConnected) {
    drawBmsPickerList();
    jkDataDirty = false;
    return;
  }

  char buf[56];
  tft.fillRect(0, 60, SCREEN_W, 143, UiCol::BG);

  int totalCells = min((int)jkCellCount, 32);
  int totalPages = max(1, (totalCells + 11) / 12);
  if (bmsCellPage >= totalPages) bmsCellPage = 0;

  // Khung tong quan Pin + Bieu tuong dung luong truc quan
  uiDrawCard(4, 61, 312, 46, UiCol::CARD, UiCol::GREEN_TXT);
  drawBatteryGaugeIcon(9, 66, 58, 36, jkSoc);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
  String shortName = jkName.substring(0, 11);
  tft.drawString(shortName, 76, 73, 2);

  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(UiCol::TEXT, UiCol::CARD);
  snprintf(buf, sizeof(buf), "%.2fV  %+.1fA", jkPackV, jkPackI);
  tft.drawString(buf, 310, 73, 2);

  tft.setTextDatum(ML_DATUM);
  uint16_t dvCol = (jkDeltaMv < 15.0f) ? UiCol::GREEN_TXT : (jkDeltaMv < 40.0f ? UiCol::YELLOW : UiCol::RED_TXT);
  tft.setTextColor(dvCol, UiCol::CARD);
  snprintf(buf, sizeof(buf), "dV:%.0fmV", jkDeltaMv);
  tft.drawString(buf, 76, 95, 2);

  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(UiCol::CYAN, UiCol::CARD);
  snprintf(buf, sizeof(buf), "T:%.0fC MOS:%.0fC [%d/%d]",
           jkTemp1, jkMosTemp, bmsCellPage + 1, totalPages);
  tft.drawString(buf, 310, 95, 2);

  // Luoi 12 o cell bo goc truc quan (3 cot x 4 hang)
  if (totalCells == 0) {
    uiDrawCard(4, 110, 312, 91, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString("Dang doc dien ap cac cell tu JK BMS...", 160, 155, 2);
  } else {
    int startIdx = bmsCellPage * 12;
    for (int i = 0; i < 12; i++) {
      int idx = startIdx + i;
      if (idx >= totalCells) break;
      int col = i % 3;
      int row = i / 3;
      int cx = 4 + col * 105;
      int cy = 110 + row * 23;

      bool isMax = (jkDeltaMv >= 2.0f && (idx + 1) == jkMaxPos);
      bool isMin = (jkDeltaMv >= 2.0f && (idx + 1) == jkMinPos);
      uint16_t cBg = isMax ? rgb565(64, 16, 26) : (isMin ? rgb565(12, 48, 70) : UiCol::CARD);
      uint16_t cBd = isMax ? UiCol::RED_TXT : (isMin ? UiCol::CYAN : UiCol::BORDER);
      uint16_t vFg = isMax ? UiCol::RED_TXT : (isMin ? UiCol::CYAN : UiCol::TEXT);

      tft.fillRoundRect(cx, cy, 102, 21, 4, cBg);
      tft.drawRoundRect(cx, cy, 102, 21, 4, cBd);

      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(UiCol::MUTED, cBg);
      snprintf(buf, sizeof(buf), "%02d", jkCellNum[idx]);
      tft.drawString(buf, cx + 5, cy + 10, 2);

      tft.setTextDatum(MR_DATUM);
      tft.setTextColor(vFg, cBg);
      snprintf(buf, sizeof(buf), "%.3fV", jkCells[idx]);
      tft.drawString(buf, cx + 97, cy + 10, 2);
    }
  }
  jkDataDirty = false;
}

static void drawBmsTab() {
  rebuildBmsPickList();
  tft.fillRect(0, 25, SCREEN_W, 179, UiCol::BG);
  uiDrawBtn(4,   27, 92, 31, UiCol::BTN_BLUE, "QUET PIN", 2);

  char modeLbl[20];
  if (bmsShowList || !jkConnected) {
    snprintf(modeLbl, sizeof(modeLbl), "XEM CELL");
    uiDrawBtn(100, 27, 98, 31, jkConnected ? UiCol::BTN_GREEN : UiCol::BTN_GRAY, modeLbl, 2);
  } else {
    snprintf(modeLbl, sizeof(modeLbl), "DS PIN(%d)", bmsPickCount);
    uiDrawBtn(100, 27, 98, 31, UiCol::BTN_TEAL, modeLbl, 2);
  }

  uiDrawBtn(202, 27, 68, 31, jkAutoConnectPaused ? UiCol::BTN_TEAL : UiCol::BTN_RED,
            jkAutoConnectPaused ? "MO BLE" : "NHA BLE", 2);
  uiDrawBtn(274, 27, 42, 31, UiCol::BTN_PURPLE, jk32sMode ? "32S" : "24S", 2);
  drawBmsDynamic();
}

static void draw4gInfoModal() {
  tft.fillRect(0, 25, SCREEN_W, 179, UiCol::BG);
  uiDrawCard(8, 30, 304, 168, UiCol::CARD, UiCol::CYAN);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
  tft.drawString("THONG TIN KET NOI WEB & 4G", 160, 46, 2);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::TEXT, UiCol::CARD);
  String ipStr = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  tft.drawString("Web IP:  http://" + ipStr, 18, 74, 2);
  tft.setTextColor(UiCol::GREEN_TXT, UiCol::CARD);
  tft.drawString("4G Key:  " + mqttKey, 18, 98, 2);
  tft.setTextColor(UiCol::CYAN, UiCol::CARD);
  tft.drawString("Ma ky:   " + mqttSecret, 18, 122, 2);
  tft.setTextColor(UiCol::MUTED, UiCol::CARD);
  tft.drawString("TK Web:  admin / " + (webPw.length() ? webPw : "(Mo)"), 18, 146, 2);

  uiDrawBtn(80, 162, 160, 30, UiCol::BTN_BLUE, "DONG BANG NAY", 2);
}

static void drawSettingsTab() {
  if (show4gModal) {
    draw4gInfoModal();
    return;
  }
  tft.fillRect(0, 25, SCREEN_W, 179, UiCol::BG);
  char buf[36];

  if (settingsPage == 0) {
    uiDrawBtn(4,   29, 101, 36, UiCol::BTN_TEAL, "13S 54.6V", 2);
    uiDrawBtn(109, 29, 101, 36, UiCol::BTN_TEAL, "14S 58.5V", 2);
    uiDrawBtn(214, 29, 102, 36, UiCol::BTN_TEAL, "16S LFP",   2);

    uiDrawCard(4, 71, 312, 36, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    snprintf(buf, sizeof(buf), "Cat: %.1fA", cutoffCurrent);
    tft.drawString(buf, 10, 89, 2);
    uiDrawBtn(136, 73, 52, 32, UiCol::BTN_GRAY, "-", 2);
    uiDrawBtn(192, 73, 52, 32, UiCol::BTN_GRAY, "+", 2);
    uiDrawBtn(248, 73, 64, 32, autoCutoffEn ? UiCol::BTN_GREEN : UiCol::BTN_RED,
              autoCutoffEn ? "ON" : "OFF", 2);

    uiDrawCard(4, 113, 312, 36, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(UiCol::GREEN_TXT, UiCol::CARD);
    snprintf(buf, sizeof(buf), "SOC: %d%%", targetSoc);
    tft.drawString(buf, 10, 131, 2);
    uiDrawBtn(136, 115, 52, 32, UiCol::BTN_GRAY, "-", 2);
    uiDrawBtn(192, 115, 52, 32, UiCol::BTN_GRAY, "+", 2);
    char tmrLbl[12];
    if (maxChargeHours == 0) snprintf(tmrLbl, sizeof(tmrLbl), "14h");
    else snprintf(tmrLbl, sizeof(tmrLbl), "%dh", maxChargeHours);
    uiDrawBtn(248, 115, 64, 32, UiCol::BTN_PURPLE, tmrLbl, 2);

    uiDrawBtn(4,   156, 152, 38, UiCol::BTN_GREEN, "LUU CAI DAT",  2);
    uiDrawBtn(162, 156, 154, 38, UiCol::BTN_BLUE,  "TRANG 2/2 >>", 2);
  } else {
    uiDrawCard(4, 29, 312, 36, UiCol::CARD, UiCol::BORDER);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(UiCol::CYAN, UiCol::CARD);
    snprintf(buf, sizeof(buf), "Quat: %d%%", fanCurrentPct);
    tft.drawString(buf, 10, 47, 2);
    uiDrawBtn(136, 31, 52, 32, UiCol::BTN_GRAY, "-", 2);
    uiDrawBtn(192, 31, 52, 32, UiCol::BTN_GRAY, "+", 2);
    uiDrawBtn(248, 31, 64, 32, fanAutoMode ? UiCol::BTN_BLUE : UiCol::BTN_ORANGE,
              fanAutoMode ? "AUTO" : "TAY", 2);

    char clBtn[18], slpBtn[18];
    snprintf(clBtn,  sizeof(clBtn),  "CELL:%.2f", cellLimit);
    snprintf(slpBtn, sizeof(slpBtn), "NGHI:%s", sleepLabels[sleepPresetIdx]);
    bool autoZ = getAutoBootZte();
    uiDrawBtn(4,   71, 101, 36, UiCol::BTN_PURPLE, clBtn,  2);
    uiDrawBtn(109, 71, 101, 36, UiCol::BTN_TEAL,   slpBtn, 2);
    uiDrawBtn(214, 71, 102, 36, autoZ ? UiCol::BTN_GREEN : UiCol::BTN_GRAY,
              autoZ ? "KD:SAC ZTE" : "KD:MENU", 2);

    uiDrawBtn(4,   113, 76, 36, UiCol::BTN_BLUE,   "CAN CAM", 2);
    uiDrawBtn(84,  113, 74, 36, UiCol::BTN_RED,    "TAT MAN", 2);
    uiDrawBtn(162, 113, 76, 36, UiCol::BTN_TEAL,   "MA 4G",   2);
    uiDrawBtn(242, 113, 74, 36, UiCol::BTN_ORANGE, "OTA",     2);

    uiDrawBtn(4,   156, 152, 38, UiCol::BTN_BLUE,  "<< TRANG 1/2", 2);
    uiDrawBtn(162, 156, 154, 38, UiCol::BTN_GREEN, "LUU CAI DAT",  2);
  }
}

static void drawHistoryTab() {
  tft.fillRect(0, 25, SCREEN_W, 179, UiCol::BG);
  char buf[56];

  uiDrawCard(4, 28, 206, 34, UiCol::CARD, UiCol::BORDER);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
  snprintf(buf, sizeof(buf), "Tong:%lu | %.2fkWh", (unsigned long)totalCycles, totalKwh);
  tft.drawString(buf, 10, 45, 2);
  uiDrawBtn(214, 28, 102, 34, UiCol::BTN_RED, "XOA L.SU", 2);

  uiDrawCard(4, 66, 312, 134, UiCol::CARD, UiCol::BORDER);
  if (historyCount == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::MUTED, UiCol::CARD);
    tft.drawString("Chua co lich su chu ky sac", 160, 132, 2);
  } else {
    int showN = min(historyCount, 5);
    for (int i = 0; i < showN; i++) {
      int y = 81 + i * 24;
      snprintf(buf, sizeof(buf), "#%lu: %.1fAh %.0fWh %lup [%s]",
               (unsigned long)history[i].cycleNo, history[i].ah, history[i].wh,
               (unsigned long)(history[i].durationSec / 60),
               historyNote[i].substring(0, 9).c_str());
      tft.setTextDatum(ML_DATUM);
      tft.setTextColor(history[i].fullCutoff ? UiCol::GREEN_TXT : UiCol::TEXT, UiCol::CARD);
      tft.drawString(buf, 10, y, 2);
    }
  }
}

static void drawCanLogList() {
  uiDrawCard(4, 66, 312, 134, UiCol::CARD, UiCol::BORDER);
  if (canLogCount == 0) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
    tft.drawString(canPinSwap ? "Dang nghe CAN (CTX=27, CRX=22)" : "Dang nghe CAN (CTX=22, CRX=27)", 160, 116, 2);
    char info[56];
    snprintf(info, sizeof(info), "TXErr:%lu | RXErr:%lu | BusOff:%lu",
             (unsigned long)canTxErr, (unsigned long)canRxErr, (unsigned long)canBusOffCount);
    tft.setTextColor(UiCol::MUTED, UiCol::CARD);
    tft.drawString(info, 160, 146, 2);
    return;
  }
  tft.setTextDatum(ML_DATUM);
  char line[56];
  for (int i = 0; i < canLogCount && i < 6; i++) {
    int y = 80 + i * 19;
    int pos = snprintf(line, sizeof(line), "%08lX:", (unsigned long)canLogs[i].id);
    for (int b = 0; b < canLogs[i].dlc; b++) pos += snprintf(line + pos, sizeof(line) - pos, " %02X", canLogs[i].data[b]);
    tft.setTextColor(i == 0 ? UiCol::GREEN_TXT : UiCol::MUTED, UiCol::CARD);
    tft.drawString(line, 10, y, 1);
  }
  canLogDirty = false;
}

static void drawCanTab() {
  tft.fillRect(0, 25, SCREEN_W, 179, UiCol::BG);
  uiDrawBtn(4,   28, 74, 34, UiCol::BTN_PURPLE, canBaudLabels[canBaudIdx], 2);
  uiDrawBtn(82,  28, 90, 34, UiCol::BTN_TEAL,   canPinSwap ? "CN1:27/22" : "CN1:22/27", 2);
  uiDrawBtn(176, 28, 72, 34, canLogPaused ? UiCol::BTN_GREEN : UiCol::BTN_ORANGE,
            canLogPaused ? "CHAY" : "DUNG", 2);
  uiDrawBtn(252, 28, 64, 34, UiCol::BTN_RED, "XOA", 2);
  drawCanLogList();
}

static void renderCurrentTab() {
  mainUiDirty = true;
  drawHeaderAndTabs();
  if (currentTab == TAB_MAIN) {
    tft.fillRect(0, 25, SCREEN_W, 179, UiCol::BG);
    uiDrawCard(4,   27, 100, 45, UiCol::CARD, UiCol::BORDER);
    tft.fillRect(10, 27, 88, 3, UiCol::GREEN_TXT);
    uiDrawCard(108, 27, 100, 45, UiCol::CARD, UiCol::BORDER);
    tft.fillRect(114, 27, 88, 3, UiCol::CYAN);
    uiDrawCard(212, 27, 104, 45, UiCol::CARD, UiCol::BORDER);
    tft.fillRect(218, 27, 92, 3, UiCol::YELLOW);

    tft.setTextColor(UiCol::MUTED, UiCol::CARD);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("DIEN AP RA",    54,  36, 1);
    tft.drawString("DONG THUC",     158, 36, 1);
    tft.drawString("CS & NHIET DO", 264, 36, 1);

    uiDrawBtn(4,   100, 52, 38, UiCol::CARD2,    "-0.5", 2);
    uiDrawBtn(160, 100, 50, 38, UiCol::BTN_BLUE, "+0.5", 2);
    uiDrawBtn(4,   142, 52, 38, UiCol::CARD2,    "-1A",  2);
    uiDrawBtn(160, 142, 50, 38, UiCol::BTN_BLUE, "+1A",  2);
    drawMainDynamic();
  } else if (currentTab == TAB_BMS) {
    drawBmsTab();
  } else if (currentTab == TAB_SETTINGS) {
    drawSettingsTab();
  } else if (currentTab == TAB_HISTORY) {
    drawHistoryTab();
  } else {
    drawCanTab();
  }
}

// ================= CAM UNG CHONG NHAY DUP & CHON PIN TRUC QUAN =================
static void handleTouch() {
  int x = 0, y = 0;
  if (!CydTouch::pollTap(x, y, true)) return;
  bool isRepeat = (CydTouch::lastRepeatMs != CydTouch::pressStartMs);
  lastActivityMs = millis();

  if (screenAsleep) {
    CydTouch::lockUntilRelease();
    setScreenPower(true);
    renderCurrentTab();
    return;
  }

  // Thanh tab duoi cung y >= 204
  if (y >= 204) {
    if (isRepeat) return;
    CydTouch::lockUntilRelease();
    show4gModal = false;
    if (x >= 266) {
      if (!isCharging || menuExitConfirmUntil > millis()) {
        safeSwitchBootMode(BOOT_FORCE_MENU, "CHUYEN VE MENU");
      } else {
        menuExitConfirmUntil = millis() + 4000UL;
        drawHeaderAndTabs();
        if (currentTab == TAB_MAIN) drawMainDynamic();
      }
      return;
    }
    menuExitConfirmUntil = 0;
    ScreenTab nextTab = currentTab;
    if (x < 54) nextTab = TAB_MAIN;
    else if (x < 107) nextTab = TAB_BMS;
    else if (x < 160) nextTab = TAB_SETTINGS;
    else if (x < 213) nextTab = TAB_HISTORY;
    else nextTab = TAB_CAN;
    if (nextTab != currentTab) {
      currentTab = nextTab;
      if (currentTab == TAB_BMS && !jkConnected) bmsShowList = true;
      renderCurrentTab();
    } else {
      drawHeaderAndTabs();
    }
    return;
  }

  if (currentTab == TAB_MAIN) {
    bool changedVI = false;
    if (!isRepeat && inBox(x, y, 4, 74, 312, 24)) {
      CydTouch::lockUntilRelease();
      currentTab = TAB_BMS;
      if (!jkConnected) bmsShowList = true;
      renderCurrentTab();
      return;
    }
    if (inBox(x, y, 4, 100, 52, 38))        { setVoltage = max(42.0f, setVoltage - 0.5f); mainUiDirty = true; changedVI = true; }
    else if (inBox(x, y, 160, 100, 50, 38)) { setVoltage = min(58.5f, setVoltage + 0.5f); mainUiDirty = true; changedVI = true; }
    else if (inBox(x, y, 4, 142, 52, 38))   { setCurrent = max(5.0f,  setCurrent - 1.0f); mainUiDirty = true; changedVI = true; }
    else if (inBox(x, y, 160, 142, 50, 38)) { setCurrent = min(75.0f, setCurrent + 1.0f); mainUiDirty = true; changedVI = true; }
    else if (!isRepeat && inBox(x, y, 214, 100, 102, 80)) {
      CydTouch::lockUntilRelease();
      if (isCharging) stopCharging(false, "DUNG TREN MAN HINH");
      else startCharging();
    } else {
      return;
    }
    if (changedVI && isCharging) sendZteVoltageCurrent(setVoltage, computeEffectiveCurrent(), false);
    drawMainDynamic();
  }
  else if (currentTab == TAB_BMS) {
    if (isRepeat) return;
    CydTouch::lockUntilRelease();

    // Hang nut tren cung y = 25..59
    if (y >= 25 && y <= 59) {
      if (x <= 98) {
        bmsShowList = true;
        bmsListPage = 0;
        jkAutoConnectPaused = false;
        bleScanRunning = true;
        uiDrawBtn(4, 27, 92, 31, UiCol::BTN_ORANGE, "DANG QUET", 2);
        drawBmsPickerList();
        jkNeedScan = true;
      } else if (x <= 200) {
        if (bmsShowList) {
          if (jkConnected) bmsShowList = false;
        } else {
          bmsShowList = true;
        }
        drawBmsTab();
      } else if (x <= 272) {
        if (jkAutoConnectPaused) {
          jkAutoConnectPaused = false;
          jkLastErr = "Dang ket noi lai...";
          if (jkMac.length() >= 11) {
            reqConnectMac  = jkMac;
            reqConnectType = jkAddrType;
            reqConnectName = jkName;
            reqConnectBle  = true;
          }
        } else {
          disconnectJkBms(true);
        }
        drawHeaderAndTabs();
        drawBmsTab();
      } else {
        jk32sMode = !jk32sMode;
        if (activeBmsIdx >= 0 && activeBmsIdx < savedBmsCount) {
          savedBms[activeBmsIdx].is32s = jk32sMode;
          persistSavedBms();
        }
        saveSettings();
        drawBmsTab();
      }
      return;
    }

    // Khu vuc danh sach chon Pin JK BMS (4 dong to + chuyen trang)
    if (bmsShowList || !jkConnected) {
      rebuildBmsPickList();
      int totalPages = max(1, (bmsPickCount + 3) / 4);
      if (y >= 178) {
        if (x <= 80 && totalPages > 1) {
          bmsListPage = (bmsListPage - 1 + totalPages) % totalPages;
          drawBmsPickerList();
        } else if (x >= 240 && totalPages > 1) {
          bmsListPage = (bmsListPage + 1) % totalPages;
          drawBmsPickerList();
        }
        return;
      }
      if (y >= 61 && y <= 177 && bmsPickCount > 0) {
        int row = (y - 61) / 29;
        int idx = bmsListPage * 4 + row;
        if (row >= 0 && row < 4 && idx < bmsPickCount) {
          const BmsPickEntry& sel = bmsPick[idx];
          int ry = 61 + row * 29;
          uiDrawBtn(4, ry, 312, 27, UiCol::BTN_ORANGE, ("DANG NOI: " + sel.name.substring(0, 16)).c_str(), 2);

          jkMac               = sel.mac;
          jkAddrType          = sel.addrType;
          jkName              = (sel.name != "(Khong ten)" && sel.name.length() > 0) ? sel.name : sel.mac;
          jkAutoConnectPaused = false;
          saveJkMac();
          upsertSavedBms(jkName, jkMac, jkAddrType, jk32sMode);

          reqConnectMac  = jkMac;
          reqConnectType = jkAddrType;
          reqConnectName = jkName;
          reqConnectBle  = true;
        }
      }
      return;
    }

    // Dang xem Cell Live -> cham vung duoi de lat trang cell 1..12 / 13..24 / 25..32
    if (jkConnected && y >= 61) {
      int totalCells = min((int)jkCellCount, 32);
      int totalPages = max(1, (totalCells + 11) / 12);
      bmsCellPage = (bmsCellPage + 1) % totalPages;
      drawBmsDynamic();
    }
  }
  else if (currentTab == TAB_SETTINGS) {
    if (show4gModal) {
      if (!isRepeat) {
        show4gModal = false;
        CydTouch::lockUntilRelease();
        drawSettingsTab();
      }
      return;
    }
    if (settingsPage == 0) {
      if (!isRepeat && y >= 27 && y <= 66) {
        CydTouch::lockUntilRelease();
        if (x <= 106)      { setVoltage = 54.6f; setCurrent = 15.0f; cellLimit = 4.25f; }
        else if (x <= 212) { setVoltage = 58.5f; setCurrent = 15.0f; cellLimit = 4.25f; }
        else               { setVoltage = 58.4f; setCurrent = 20.0f; cellLimit = 3.68f; }
        saveSettings();
        currentTab = TAB_MAIN;
        renderCurrentTab();
        return;
      }
      if (y >= 71 && y <= 107) {
        if (inBox(x, y, 136, 71, 54, 36))      cutoffCurrent = max(0.5f, cutoffCurrent - 0.5f);
        else if (inBox(x, y, 192, 71, 54, 36)) cutoffCurrent = min(15.0f, cutoffCurrent + 0.5f);
        else if (!isRepeat && x >= 248)        autoCutoffEn = !autoCutoffEn;
        else return;
        drawSettingsTab();
      } else if (y >= 113 && y <= 149) {
        if (inBox(x, y, 136, 113, 54, 36))      targetSoc = max(50, targetSoc - 5);
        else if (inBox(x, y, 192, 113, 54, 36)) targetSoc = min(100, targetSoc + 5);
        else if (!isRepeat && x >= 248) {
          const int hSteps[5] = { 0, 3, 5, 8, 12 };
          int nxt = 0;
          for (int i = 0; i < 5; i++) if (maxChargeHours == hSteps[i]) { nxt = hSteps[(i + 1) % 5]; break; }
          maxChargeHours = nxt;
        } else return;
        drawSettingsTab();
      } else if (!isRepeat && y >= 154 && y <= 198) {
        CydTouch::lockUntilRelease();
        if (x < 159) {
          saveSettings();
          uiDrawBtn(4, 156, 152, 38, UiCol::BTN_BLUE, "DA LUU OK!", 2);
          delay(220);
          drawSettingsTab();
        } else {
          settingsPage = 1;
          drawSettingsTab();
        }
      }
    } else {
      if (y >= 29 && y <= 65) {
        if (inBox(x, y, 136, 29, 54, 36))      { fanAutoMode = false; fanManualPct = max(0, fanManualPct - 10); }
        else if (inBox(x, y, 192, 29, 54, 36)) { fanAutoMode = false; fanManualPct = min(100, fanManualPct + 10); }
        else if (!isRepeat && x >= 248)        fanAutoMode = !fanAutoMode;
        else return;
        updateFanSpeed();
        drawSettingsTab();
      } else if (!isRepeat && y >= 71 && y <= 107) {
        if (x <= 106) {
          const float clPresets[4] = { 3.65f, 3.70f, 4.20f, 4.25f };
          int ni = 3;
          for (int i = 0; i < 4; i++) if (fabs(cellLimit - clPresets[i]) < 0.03f) { ni = (i + 1) % 4; break; }
          cellLimit = clPresets[ni];
          saveSettings();
        } else if (x <= 212) {
          sleepPresetIdx = (sleepPresetIdx + 1) % 5;
          saveSettings();
        } else {
          setAutoBootZte(!getAutoBootZte());
        }
        drawSettingsTab();
      } else if (!isRepeat && y >= 113 && y <= 149) {
        CydTouch::lockUntilRelease();
        if (x <= 82) {
          runTouchCalibration();
        } else if (x <= 160) {
          setScreenPower(false);
        } else if (x <= 240) {
          show4gModal = true;
          drawSettingsTab();
        } else {
          if (WiFi.status() != WL_CONNECTED) {
            uiDrawBtn(242, 113, 74, 36, UiCol::BTN_RED, "NO WIFI", 2);
            delay(900);
            drawSettingsTab();
          } else {
            uiDrawBtn(242, 113, 74, 36, UiCol::BTN_BLUE, "OTA...", 2);
            otaUrl = String(DEFAULT_OTA_URL);
            otaPending = true;
          }
        }
      } else if (!isRepeat && y >= 154 && y <= 198) {
        CydTouch::lockUntilRelease();
        if (x < 159) {
          settingsPage = 0;
          drawSettingsTab();
        } else {
          saveSettings();
          uiDrawBtn(162, 156, 154, 38, UiCol::BTN_BLUE, "DA LUU OK!", 2);
          delay(220);
          drawSettingsTab();
        }
      }
    }
  }
  else if (currentTab == TAB_HISTORY) {
    if (!isRepeat && inBox(x, y, 214, 28, 102, 34)) {
      CydTouch::lockUntilRelease();
      clearHistory();
      drawHistoryTab();
    }
  }
  else if (currentTab == TAB_CAN) {
    if (!isRepeat && y >= 27 && y <= 63) {
      if (x <= 80)       { initCAN((canBaudIdx + 1) % 3); saveSettings(); canLogCount = 0; drawHeaderAndTabs(); drawCanTab(); }
      else if (x <= 174) { canPinSwap = !canPinSwap; initCAN(canBaudIdx); saveSettings(); canLogCount = 0; drawHeaderAndTabs(); drawCanTab(); }
      else if (x <= 250) { canLogPaused = !canLogPaused; drawCanTab(); }
      else               { canLogCount = 0; drawCanLogList(); }
    }
  }
}

// ================= WEB UI NOI BO (LAN / AP) TICH HOP CHUYEN CHE DO 4-IN-1 =================
static const char WEB_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ZXD4000 + JK BMS + EV Tool 4-in-1</title>
<style>
  *{box-sizing:border-box}
  body{font-family:system-ui,-apple-system,sans-serif;background:#0f172a;color:#f8fafc;margin:0;padding:12px;max-width:560px;margin-inline:auto}
  .card{background:#1e293b;border:1px solid #334155;border-radius:14px;padding:14px;margin-bottom:12px;box-shadow:0 6px 18px rgba(0,0,0,.25)}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .cells{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px;font-size:12px}
  .cell{background:#0f172a;border:1px solid #1e293b;padding:6px 4px;border-radius:7px;text-align:center}
  .val{font-size:21px;font-weight:700;color:#34d399}
  .lbl{font-size:12px;color:#94a3b8}
  button{padding:10px 12px;border:none;border-radius:9px;font-weight:600;cursor:pointer;color:#fff;background:#2563eb;transition:opacity .15s}
  button:active{opacity:.8}
  .btn-on{background:linear-gradient(135deg,#10b981,#059669);width:100%;font-size:16px;padding:13px}
  .btn-off{background:linear-gradient(135deg,#ef4444,#dc2626);width:100%;font-size:16px;padding:13px}
  input,select{width:100%;padding:8px 10px;border-radius:8px;border:1px solid #334155;background:#0f172a;color:#fff}
  .row{display:flex;gap:8px;align-items:center;margin-top:8px}
  .badge{font-size:11px;padding:3px 9px;border-radius:999px;background:#334155;font-weight:600}
  pre{background:#090d16;padding:10px;border-radius:8px;font-size:11px;color:#86efac;overflow-x:auto;margin:6px 0 0;min-height:64px}
  .alert{background:#451a03;border:1px solid #f59e0b;color:#fde68a;padding:8px 10px;border-radius:8px;font-size:12px;margin-top:8px;display:none}
</style>
</head>
<body>
  <div style="text-align:center;background:linear-gradient(90deg,#f59e0b,#ef4444);color:#fff;font-weight:700;font-size:16px;padding:9px;border-radius:10px;margin-bottom:10px">🛵 Bình Ebike Huế : <a href="tel:0869924488" style="color:#fff">0869924488</a></div>
  <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:10px">
    <div>
      <h3 style="margin:0;color:#38bdf8">⚡ ZXD4000 + JK BMS <small id="topVer" style="color:#94a3b8;font-size:12px">v4.0-4in1</small></h3>
      <div class="lbl" id="netInfo">Đang tải trạng thái...</div>
    </div>
    <span id="can" class="badge">CAN --</span>
  </div>

  <div class="card" style="border-color:#0284c7">
    <div style="display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:6px">
      <strong>🧰 Chuyển nhanh Công cụ 4-in-1 trên màn hình 2.8"</strong>
      <label class="lbl" style="display:flex;align-items:center;gap:5px"><input type="checkbox" id="chkAutoZte" style="width:auto" onchange="setAutoBoot(this.checked)"> Bật nguồn vào thẳng Sạc ZTE</label>
    </div>
    <div class="row">
      <button style="flex:1;background:#d97706;font-size:12px" onclick="switchMode('menu')">📋 Menu 4-in-1</button>
      <button style="flex:1;background:#2563eb;font-size:12px" onclick="switchMode('lingbo')">🚀 LingBo .foc</button>
      <button style="flex:1;background:#059669;font-size:12px" onclick="switchMode('packb')">🔋 VinFast CAN</button>
      <button style="flex:1;background:#0d9488;font-size:12px" onclick="switchMode('makita')">🔧 Makita 18V</button>
    </div>
  </div>

  <div class="card grid">
    <div><div class="lbl">NGUỒN ZXD4000</div><div class="val" id="v">0.0V · 0.0A</div></div>
    <div><div class="lbl">CÔNG SUẤT / NHIỆT</div><div class="val" style="color:#fbbf24" id="w">0W · 0°C</div></div>
    <div><div class="lbl">PHIÊN NÀY</div><div id="e" style="font-weight:600">0.00 Ah / 0 Wh</div></div>
    <div><div class="lbl">TỔNG TÍCH LŨY</div><div id="c" style="font-weight:600">0 chu kỳ</div></div>
  </div>

  <div class="card">
    <button id="pwrBtn" class="btn-on" onclick="toggleCharge()">⚡ BẬT SẠC</button>
    <div id="st" style="text-align:center;margin-top:7px;font-size:13px;color:#fbbf24"></div>
    <div id="derateBox" class="alert"></div>
  </div>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center;gap:6px;flex-wrap:wrap">
      <strong>🔋 JK BMS (<span id="bmsSt">Chưa nối</span>)</strong>
      <div style="display:flex;gap:6px">
        <button id="btnBleOff" style="padding:6px 9px;font-size:12px;background:#475569" onclick="toggleBleHold()">Nhường App ĐT</button>
        <button id="btnScanBle" style="padding:6px 10px;font-size:12px" onclick="scanBms()">Quét BLE</button>
      </div>
    </div>
    <div id="savedBmsBox" style="margin-top:8px"></div>
    <div class="row">
      <input id="inBmsName" type="text" placeholder="Tên pin (vd: Pin Xe 1)" style="flex:1">
      <input id="inMac" type="text" placeholder="MAC (C8:47:8C:...)" style="flex:1.3">
      <button style="white-space:nowrap;background:#0284c7" onclick="connectManualMac()">Lưu &amp; Nối</button>
    </div>
    <div id="bleListBox" style="margin-top:8px"></div>
    <div class="grid" style="margin-top:8px">
      <div><div class="lbl">SOC / ÁP PIN / DÒNG</div><div class="val" style="color:#38bdf8;font-size:18px" id="bmsMain">--%</div></div>
      <div><div class="lbl">LỆCH ÁP / NHIỆT BMS</div><div class="val" style="color:#a78bfa;font-size:18px" id="bmsSub">-- mV</div></div>
    </div>
    <div class="lbl" id="bmsExtra" style="margin-top:4px"></div>
    <div class="cells" id="cellGrid"></div>
  </div>

  <div class="card">
    <strong>⚙️ Cài đặt sạc & Bảo vệ an toàn</strong>
    <div class="row">
      <div style="flex:1"><div class="lbl">Điện áp sạc (42–58.5V)</div><input id="inV" type="number" step="0.1" min="42" max="58.5" value="54.6"></div>
      <div style="flex:1"><div class="lbl">Dòng sạc (5–75A)</div><input id="inI" type="number" step="0.5" min="5" max="75" value="15"></div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Tốc độ CAN</div><select id="inBaud"><option value="0">500 kbps</option><option value="1">125 kbps</option><option value="2">250 kbps</option></select></div>
      <div style="flex:1"><div class="lbl">Chân CAN cổng CN1</div><select id="inCswap"><option value="0">CTX=22 / CRX=27 (ZTE)</option><option value="1">CTX=27 / CRX=22 (Klara)</option></select></div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Mức SOC dừng (%)</div><input id="inSoc" type="number" step="5" min="50" max="100" value="100"></div>
      <div style="flex:1"><div class="lbl">Dòng cắt đầy (A)</div><input id="inCut" type="number" step="0.5" min="0.5" max="15" value="1.5"></div>
      <div style="flex:1"><div class="lbl">Hẹn giờ tối đa</div>
        <select id="inMaxH"><option value="0">Bảo vệ 14h</option><option value="2">2 giờ</option><option value="4">4 giờ</option><option value="6">6 giờ</option><option value="8">8 giờ</option><option value="10">10 giờ</option><option value="12">12 giờ</option></select>
      </div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Áp cell tối đa (V)</div><input id="inCl" type="number" step="0.01" min="3.40" max="4.35" value="4.25"></div>
      <div style="flex:1"><div class="lbl">Nhiệt pin tối đa (°C)</div><input id="inPtl" type="number" step="1" min="40" max="70" value="55"></div>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Quạt tay: <b id="fLbl">50%</b></div><input id="inFan" type="range" min="0" max="100" value="50" oninput="fLbl.innerText=this.value+'%'"></div>
    </div>
    <div class="row">
      <label style="flex:1"><input type="checkbox" id="chkCut" checked style="width:auto"> Tự ngắt khi đầy</label>
      <label style="flex:1"><input type="checkbox" id="chkFan" checked style="width:auto"> Quạt tự động</label>
    </div>
    <div class="row">
      <div style="flex:1"><div class="lbl">Nghỉ màn hình</div><select id="inSlp"><option value="0">Luôn sáng</option><option value="1">30 giây</option><option value="2">1 phút</option><option value="3">2 phút</option><option value="4">5 phút</option></select></div>
      <div style="flex:1"><div class="lbl">Màn hình 2.8"</div><button style="width:100%;background:#6366f1" onclick="toggleScr()">BẬT / TẮT MÀN</button></div>
    </div>
    <div class="row"><button style="width:100%" onclick="applyCfg()">💾 ÁP DỤNG & LƯU FLASH</button></div>
    <div class="row">
      <button style="flex:1;background:#475569" onclick="preset(54.6,15,4.25)">13S Li-ion</button>
      <button style="flex:1;background:#475569" onclick="preset(58.5,15,4.25)">14S Li-ion</button>
      <button style="flex:1;background:#475569" onclick="preset(58.4,20,3.68)">16S LFP</button>
    </div>
    <div class="row">
      <button style="width:100%;background:#0f766e;font-size:12px" onclick="saveOfflineDef()">🛡️ Lưu V/A hiện tại làm mặc định Offline an toàn cho ZXD4000</button>
    </div>
  </div>

  <div class="card">
    <strong>🌐 Điều khiển 4G từ xa (Bảo mật chữ ký HMAC-SHA256)</strong>
    <div class="lbl" style="margin-top:4px">Mã thiết bị (Topic) & Khóa ký lệnh bí mật:</div>
    <div class="row">
      <input id="inMkey" type="text" placeholder="Mã thiết bị">
      <button style="white-space:nowrap;background:#475569" onclick="regenMqtt()">Tạo mới</button>
    </div>
    <div class="row">
      <input id="inMsec" type="text" placeholder="Khóa bí mật ký lệnh (tối thiểu 6 ký tự)">
    </div>
    <div class="row">
      <button style="flex:1;background:#0284c7" onclick="saveMqtt()">Lưu Mã 4G</button>
      <button style="flex:1;background:#059669" onclick="openRemote4G()">📲 Mở trang 4G (Tự điền)</button>
    </div>
  </div>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <strong>📊 Lịch sử chu kỳ sạc</strong>
      <button style="padding:5px 10px;font-size:12px;background:#475569" onclick="exportCsv()">Tải CSV</button>
    </div>
    <div id="hist" style="font-size:13px;margin-top:8px"></div>
  </div>

  <div class="card">
    <div class="lbl">Khung CAN ZXD4000 gần nhất</div>
    <pre id="canLog">Đang chờ tín hiệu CAN...</pre>
  </div>

  <div class="card">
    <strong>📶 Wi-Fi & Khóa bảo vệ Web LAN</strong>
    <div class="row"><input id="wSsid" type="text" placeholder="Tên Wi-Fi nhà"><input id="wPass" type="password" placeholder="Mật khẩu Wi-Fi"></div>
    <div class="row"><button style="width:100%;background:#059669" onclick="saveWifi()">LƯU WI-FI & KHỞI ĐỘNG LẠI</button></div>
    <div class="lbl" style="margin-top:10px">Mật khẩu khóa trang Web LAN (user: <b>admin</b>, để trống nếu muốn mở nhanh):</div>
    <div class="row">
      <input id="inWebPw" type="password" placeholder="Mật khẩu Web LAN (tùy chọn)">
      <button style="white-space:nowrap;background:#475569" onclick="saveWebPw()">Lưu khóa</button>
    </div>
  </div>

  <div class="card">
    <div class="lbl">☁️ Cập nhật OTA — Bản <b id="fwVer">v4.0-4in1</b> · RAM trống: <b id="ramKb">--</b> KB · Phân vùng OTA: <b id="otaSt">--</b></div>
    <div class="row"><input id="otaIn" type="text" placeholder="Link firmware.bin"></div>
    <div class="row"><button style="width:100%;background:#d97706" onclick="startOta()">☁️ CẬP NHẬT ONLINE TỪ LINK</button></div>
    <div class="lbl" style="margin-top:10px">Hoặc nạp trực tiếp file <code>firmware.bin</code> từ máy:</div>
    <form method="POST" action="/api/upload_ota" enctype="multipart/form-data" class="row">
      <input type="file" name="update" accept=".bin" required>
      <button type="submit" style="white-space:nowrap;background:#7c3aed">Nạp .bin</button>
    </form>
  </div>

<script>
let charging = false, blePaused = false, firstLoad = true, histCache = [];
const REMOTE_BASE = 'https://vanbinh1810.github.io/ESP32-ZTE4000-Klara-4in1/remote.html';

function fmtDur(s){
  let h = Math.floor(s/3600), m = Math.floor((s%3600)/60), sec = s%60;
  return h > 0 ? `${h}h${String(m).padStart(2,'0')}p` : `${m}p${String(sec).padStart(2,'0')}s`;
}

async function switchMode(m){
  if(!confirm('Ngắt sạc an toàn và chuyển màn hình 2.8" sang chế độ: ' + m.toUpperCase() + '?')) return;
  await fetch('/api/mode?m=' + m);
  alert('ESP32 đã chuyển sang chế độ ' + m.toUpperCase() + ' trên màn hình cảm ứng 2.8"!');
}

async function setAutoBoot(en){
  await fetch('/api/autoboot?zte=' + (en ? 1 : 0));
}

async function poll(){
  try{
    let d = await (await fetch('/api/status')).json();
    topVer.innerText = d.ver;
    netInfo.innerText = (d.ap ? 'Chế độ phát AP: ' : 'Wi-Fi LAN: ') + d.ip + ' · 4G MQTT: ' + (d.mOk ? 'Online' : 'Offline');
    v.innerText = d.v.toFixed(1)+'V · '+d.i.toFixed(1)+'A';
    w.innerText = Math.round(d.w)+'W · '+d.t.toFixed(1)+'°C';
    e.innerText = d.ah.toFixed(2)+' Ah / '+Math.round(d.wh)+' Wh ('+fmtDur(d.dur)+')';
    c.innerText = d.cyc+' chu kỳ ('+d.kwh.toFixed(2)+' kWh)';
    can.innerText = (d.can ? '● CAN OK ' : '● MẤT CAN ') + d.baudLbl;
    can.style.background = d.can ? '#065f46' : '#7f1d1d';
    charging = d.chg;
    blePaused = d.bleOff;
    btnBleOff.innerText = blePaused ? 'Bật lại BLE' : 'Nhường App ĐT';
    btnBleOff.style.background = blePaused ? '#059669' : '#475569';
    pwrBtn.className = charging ? 'btn-off' : 'btn-on';
    pwrBtn.innerText = charging ? '🛑 DỪNG SẠC NGAY' : '⚡ BẬT SẠC';

    let etaTxt = (d.chg && d.eta > 0) ? ` · Dự kiến đầy ~${d.eta} phút` : '';
    st.innerText = d.full
      ? ('✅ HOÀN TẤT: ' + (d.why || 'ĐÃ ĐẦY & TỰ NGẮT'))
      : (charging ? ('Đang sạc (Lệnh: '+d.cmdI.toFixed(1)+'A · Mục tiêu '+d.socCut+'%)'+etaTxt)
                  : ('Đang chờ' + (d.why ? ' — ' + d.why : '')));

    if(d.chg && d.derate){
      derateBox.style.display = 'block';
      derateBox.innerText = `⚠️ Đang tự động giảm dòng xuống ${d.cmdI.toFixed(1)}A để bảo vệ nhiệt độ!`;
    } else {
      derateBox.style.display = 'none';
    }

    bmsSt.innerText = d.jk ? (`Đã nối · ${d.jk32s?'32S':'24S'}`) : (d.bleBusy ? 'Đang nối...' : (d.bleOff ? 'Tạm tắt BLE' : 'Chưa nối'));
    if(d.jk){
      bmsMain.innerText = d.soc+'% · '+d.bv.toFixed(2)+'V · '+d.bi.toFixed(1)+'A';
      bmsSub.innerText = Math.round(d.dv)+'mV · MOS '+d.bmt.toFixed(0)+'°C';
      bmsExtra.innerText = `Nhiệt pin: ${d.bt1.toFixed(1)}°C / ${d.bt2.toFixed(1)}°C · Còn lại: ${d.remAh.toFixed(1)}/${d.capAh.toFixed(0)}Ah · MOS Sạc:${d.cmos?'ON':'OFF'} Xả:${d.dmos?'ON':'OFF'}`;
      let minC = Math.min(...d.cells), maxC = Math.max(...d.cells), hi = (maxC - minC) >= 0.002, html='';
      d.cells.forEach((cv,idx)=>{
        let col = hi ? (cv===maxC ? '#f87171' : (cv===minC ? '#38bdf8' : '#f8fafc')) : '#f8fafc';
        html += `<div class="cell" style="color:${col}">C${idx+1}<br><b>${cv.toFixed(3)}V</b></div>`;
      });
      cellGrid.innerHTML = html;
    } else {
      bmsExtra.innerText = d.jkErr || '';
    }

    if(firstLoad){
      firstLoad = false;
      inV.value = d.setV; inI.value = d.setI; inCut.value = d.cutI;
      inSoc.value = d.socCut; inMaxH.value = d.maxH;
      inCl.value = d.cl.toFixed(2); inPtl.value = d.ptl.toFixed(0);
      inFan.value = d.fanMan; fLbl.innerText = d.fanMan+'%';
      chkCut.checked = d.autoCut; chkFan.checked = d.fanAuto;
      inBaud.value = d.baud; inCswap.value = d.cSwap ? '1' : '0'; inSlp.value = d.slp;
      chkAutoZte.checked = !!d.autoZte;
      otaIn.value = d.otaUrl; fwVer.innerText = d.ver;
      inMkey.value = d.mKey; inMsec.value = d.mSec;
    }
    ramKb.innerText = d.ram;
    otaSt.innerText = d.otaOk ? 'Sẵn sàng' : 'Chưa có';
    let txt = await (await fetch('/api/canlog')).text();
    if(txt.trim()) canLog.innerText = txt;
  }catch(err){}
}

async function toggleCharge(){ await fetch('/api/power?on='+(charging?0:1)); poll(); loadHist(); }
async function toggleScr(){ await fetch('/api/screen'); }
async function toggleBleHold(){
  await fetch('/api/bms_disconnect?resume='+(blePaused?1:0));
  setTimeout(()=>{ poll(); loadSavedBms(); }, 400);
}

async function scanBms(){
  btnScanBle.disabled = true;
  btnScanBle.innerText = 'Đang quét...';
  bleListBox.innerHTML = '<div class="lbl">Đang quét Bluetooth 5 giây...</div>';
  try{
    await fetch('/api/ble_scan');
    setTimeout(async () => {
      try{
        let r = await (await fetch('/api/ble_list')).json();
        if(!r.list || !r.list.length){
          bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">Không tìm thấy BLE. Hãy tắt hẳn app JK trên điện thoại hoặc nhập MAC ở trên!</div>';
        } else {
          let h = '';
          r.list.forEach(d => {
            let tag = d.jk ? '<span style="color:#34d399;font-weight:bold">[JK BMS] </span>' : '';
            h += `<div style="display:flex;justify-content:space-between;align-items:center;background:#0f172a;padding:8px 10px;border-radius:8px;margin-top:6px;font-size:12px">
              <div>${tag}<b>${d.name}</b><br><span style="color:#9ca3af">${d.mac} · ${d.rssi} dBm</span></div>
              <button style="padding:6px 10px;font-size:12px;background:#10b981" onclick="connectBle('${d.mac}',${d.type},'${encodeURIComponent(d.name)}')">Kết nối</button>
            </div>`;
          });
          bleListBox.innerHTML = h;
        }
      }catch(e){ bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">Lỗi tải danh sách BLE!</div>'; }
      btnScanBle.disabled = false;
      btnScanBle.innerText = 'Quét BLE';
    }, 5800);
  }catch(e){
    btnScanBle.disabled = false;
    btnScanBle.innerText = 'Quét BLE';
  }
}

function connectManualMac(){
  let m = inMac.value.trim().toUpperCase();
  let nm = inBmsName.value.trim() || ('Pin_' + m.slice(-5));
  if(m.length < 17) return alert('Nhập đúng định dạng MAC 17 ký tự, ví dụ: C8:47:8C:12:34:56');
  connectBle(m, 0, encodeURIComponent(nm));
}

async function waitBleResult(){
  for(let i=0;i<10;i++){
    await new Promise(r=>setTimeout(r,1000));
    let st = await (await fetch('/api/status')).json();
    if(st.jk){
      bleListBox.innerHTML = '<div class="lbl" style="color:#34d399">✅ Đã kết nối JK BMS thành công!</div>';
      loadSavedBms(); poll(); return;
    }
    if(!st.bleBusy && st.jkErr){
      bleListBox.innerHTML = '<div class="lbl" style="color:#f87171">' + st.jkErr + '</div>';
      loadSavedBms(); return;
    }
  }
}

async function loadSavedBms(){
  try{
    let r = await (await fetch('/api/bms_saved')).json();
    if(!r.items || !r.items.length){
      savedBmsBox.innerHTML = '<div class="lbl">Chưa lưu BMS nào — bấm Quét BLE hoặc nhập địa chỉ MAC.</div>';
      return;
    }
    let h = '<div class="lbl">Danh sách pin đã lưu:</div>';
    r.items.forEach((b, idx) => {
      let active = (idx === r.active && r.connected);
      h += `<div style="display:flex;justify-content:space-between;align-items:center;background:#0f172a;padding:7px 9px;border-radius:8px;margin-top:5px;font-size:12px;border:1px solid ${active?'#10b981':'#334155'}">
        <div><b>${b.name}</b> <span style="color:#94a3b8">(${b.is32s?'32S':'24S'})</span><br><span style="color:#9ca3af">${b.mac}</span></div>
        <div style="display:flex;gap:6px">
          <button style="padding:6px 10px;font-size:12px;background:${active?'#059669':'#2563eb'}" onclick="selectSavedBms(${idx})">${active?'Đang nối':'Kết nối'}</button>
          <button style="padding:6px 9px;font-size:12px;background:#dc2626" onclick="delSavedBms(${idx})">×</button>
        </div>
      </div>`;
    });
    savedBmsBox.innerHTML = h;
  }catch(e){}
}

async function selectSavedBms(idx){
  bleListBox.innerHTML = '<div class="lbl" style="color:#fbbf24">Đang kết nối sang BMS #' + (idx+1) + '...</div>';
  await fetch('/api/bms_select?idx=' + idx);
  await waitBleResult();
}

async function delSavedBms(idx){
  if(!confirm('Xóa BMS này khỏi danh sách đã lưu?')) return;
  await fetch('/api/bms_del?idx=' + idx);
  loadSavedBms();
}

async function connectBle(mac, type, name){
  bleListBox.innerHTML = '<div class="lbl" style="color:#fbbf24">Đang kết nối tới ' + mac + '...</div>';
  await fetch(`/api/ble_connect?mac=${encodeURIComponent(mac)}&type=${type}&name=${name}`);
  await waitBleResult();
}

async function applyCfg(){
  let q = `v=${inV.value}&i=${inI.value}&cut=${inCut.value}&ac=${chkCut.checked?1:0}&fa=${chkFan.checked?1:0}&fp=${inFan.value}&b=${inBaud.value}&cs=${inCswap.value}&slp=${inSlp.value}&cl=${inCl.value}&soc=${inSoc.value}&mh=${inMaxH.value}&ptl=${inPtl.value}`;
  await fetch('/api/set?'+q);
  alert('Đã lưu cài đặt vào Flash!');
  poll();
}

function preset(vv,ii,cl){ inV.value=vv; inI.value=ii; if(cl) inCl.value=cl; applyCfg(); }

async function saveOfflineDef(){
  if(!confirm(`Ghi mức ${inV.value}V / ${inI.value}A vào EEPROM mặc định Offline của nguồn ZXD4000?`)) return;
  let r = await (await fetch(`/api/save_offline?v=${inV.value}&i=${inI.value}`)).text();
  alert(r === 'OK' ? 'Đã gửi khung lưu mặc định Offline (0x12780022) tới ZXD4000!' : r);
}

async function saveMqtt(){
  if(inMkey.value.trim().length < 6 || inMsec.value.trim().length < 6) return alert('Mã thiết bị >= 6 ký tự và Khóa bí mật >= 6 ký tự!');
  await fetch('/api/mqtt?k='+encodeURIComponent(inMkey.value.trim())+'&s='+encodeURIComponent(inMsec.value.trim()));
  alert('Đã lưu Mã thiết bị & Khóa bảo mật 4G!');
}

async function regenMqtt(){
  if(!confirm('Tạo ngẫu nhiên Mã thiết bị & Khóa ký 4G mới?')) return;
  let d = await (await fetch('/api/mqtt?regen=1')).json();
  inMkey.value = d.k; inMsec.value = d.s;
  alert('Đã tạo mã mới! Bấm "Mở trang 4G (Tự điền)" để lưu sang điện thoại.');
}

function openRemote4G(){
  let url = `${REMOTE_BASE}#key=${encodeURIComponent(inMkey.value.trim())}&sec=${encodeURIComponent(inMsec.value.trim())}`;
  window.open(url, '_blank');
}

async function saveWebPw(){
  await fetch('/api/webauth?pw='+encodeURIComponent(inWebPw.value));
  alert(inWebPw.value ? 'Đã bật khóa mật khẩu Web LAN (tài khoản: admin)!' : 'Đã tắt mật khẩu Web LAN!');
}

async function startOta(){
  if(!confirm('Tải firmware mới từ link và tự khởi động lại?')) return;
  let r = await (await fetch('/api/ota?url='+encodeURIComponent(otaIn.value))).text();
  alert(r === 'OK' ? 'ESP32 đang tải & cập nhật (~30 giây). Vui lòng đợi mạch tự khởi động lại!' : r);
}

async function saveWifi(){
  if(!wSsid.value) return alert('Nhập tên Wi-Fi!');
  await fetch('/api/wifi?s='+encodeURIComponent(wSsid.value)+'&p='+encodeURIComponent(wPass.value));
  alert('Đã lưu Wi-Fi! ESP32 đang khởi động lại...');
}

async function loadHist(){
  try{
    let r = await (await fetch('/api/history')).json();
    histCache = r.items || [];
    if(!histCache.length){
      hist.innerHTML = `<span class="lbl">Chưa có chu kỳ sạc nào. Tổng tích lũy: ${r.total} chu kỳ / ${r.kwh} kWh</span>`;
      return;
    }
    hist.innerHTML = `<div class="lbl" style="margin-bottom:4px">Tổng ${r.total} chu kỳ · ${r.kwh} kWh</div>` + histCache.map(h =>
      `<div style="display:flex;justify-content:space-between;gap:6px;border-top:1px solid #334155;padding:5px 0;font-size:12px">
        <b>#${h.n}</b><span>${h.ah}Ah · ${h.wh}Wh</span><span>${h.min}p</span>
        <span style="color:${h.full?'#34d399':'#fbbf24'}">${h.note|| (h.full?'ĐẦY':'DỪNG')}</span>
      </div>`).join('');
  }catch(e){}
}

function exportCsv(){
  if(!histCache.length) return alert('Chưa có dữ liệu lịch sử!');
  let csv = 'Chu_ky,Ah,Wh,Phut,Trang_thai,Ghi_chu\n' + histCache.map(h => `${h.n},${h.ah},${h.wh},${h.min},${h.full?'DAY':'DUNG'},"${h.note||''}"`).join('\n');
  let a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv], {type:'text/csv;charset=utf-8'}));
  a.download = 'lich_su_sac_zxd4000.csv';
  a.click();
}

setInterval(poll, 1200); poll(); loadSavedBms(); loadHist(); setInterval(loadHist, 20000);
</script>
</body></html>
)rawliteral";

// ================= TAO JSON TRANG THAI (LAN & MQTT) =================
static String buildStatusJson(bool forMqtt = false) {
  String cellsJson = "[";
  int n = min((int)jkCellCount, 32);
  for (int i = 0; i < n; i++) {
    if (i > 0) cellsJson += ",";
    cellsJson += String(jkCells[i], 3);
  }
  cellsJson += "]";

  String bmsNamesJson = "[";
  for (int i = 0; i < savedBmsCount; i++) {
    if (i > 0) bmsNamesJson += ",";
    bmsNamesJson += "\"" + jsonEsc(String(savedBms[i].name)) + "\"";
  }
  bmsNamesJson += "]";

  String ipStr = forMqtt ? "" : ((WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString());
  String safeWhy = jsonEsc(lastStopReason);
  String safeErr = jsonEsc(jkLastErr);
  String safeKey = forMqtt ? "" : jsonEsc(mqttKey);
  String safeSec = forMqtt ? "" : jsonEsc(mqttSecret);
  const char* otaU = forMqtt ? "" : DEFAULT_OTA_URL;

  char head[1340];
  snprintf(head, sizeof(head),
    "{\"v\":%.1f,\"i\":%.1f,\"w\":%.1f,\"t\":%.1f,\"ah\":%.2f,\"wh\":%.1f,\"dur\":%lu,"
    "\"cyc\":%lu,\"kwh\":%.2f,\"can\":%s,\"busOff\":%lu,\"chg\":%s,\"full\":%s,\"why\":\"%s\","
    "\"setV\":%.1f,\"setI\":%.1f,\"cmdI\":%.1f,\"derate\":%s,\"cutI\":%.1f,\"autoCut\":%s,"
    "\"socCut\":%d,\"maxH\":%d,\"cl\":%.2f,\"ptl\":%.1f,"
    "\"fan\":%d,\"fanAuto\":%s,\"fanMan\":%d,\"baud\":%d,\"baudLbl\":\"%s\",\"cSwap\":%s,\"autoZte\":%s,"
    "\"jk\":%s,\"jk32s\":%s,\"bleBusy\":%s,\"bleOff\":%s,\"jkErr\":\"%s\","
    "\"soc\":%d,\"bv\":%.2f,\"bi\":%.1f,\"dv\":%.0f,\"bmt\":%.1f,\"bt1\":%.1f,\"bt2\":%.1f,"
    "\"remAh\":%.1f,\"capAh\":%.1f,\"cmos\":%s,\"dmos\":%s,\"eta\":%d,"
    "\"slp\":%d,\"scr\":%s,\"ver\":\"%s\",\"ip\":\"%s\",\"ap\":%s,"
    "\"otaUrl\":\"%s\",\"mKey\":\"%s\",\"mSec\":\"%s\",\"mOk\":%s,\"seq\":%lu,"
    "\"ram\":%u,\"otaOk\":%s,\"bmsAct\":%d,\"bmsNames\":",
    actualVoltage, actualCurrent, actualPower, actualTemp, sessionAh, sessionWh, (unsigned long)sessionDuration,
    (unsigned long)totalCycles, totalKwh,
    canOnline ? "true" : "false", (unsigned long)canBusOffCount,
    isCharging ? "true" : "false", chargeCompleted ? "true" : "false", safeWhy.c_str(),
    setVoltage, setCurrent, isCharging ? activeCmdCurrent : setCurrent, thermalDerating ? "true" : "false",
    cutoffCurrent, autoCutoffEn ? "true" : "false",
    targetSoc, maxChargeHours, cellLimit, packTempLimit,
    fanCurrentPct, fanAutoMode ? "true" : "false", fanManualPct,
    canBaudIdx, canBaudLabels[canBaudIdx], canPinSwap ? "true" : "false", getAutoBootZte() ? "true" : "false",
    jkConnected ? "true" : "false", jk32sMode ? "true" : "false",
    (bleScanRunning || bleConnectingNow || reqConnectBle || reqSwitchBms >= 0) ? "true" : "false",
    jkAutoConnectPaused ? "true" : "false", safeErr.c_str(),
    jkSoc, jkPackV, jkPackI, jkDeltaMv, jkMosTemp, jkTemp1, jkTemp2,
    jkRemAh, jkCapAh, jkChgMos ? "true" : "false", jkDisMos ? "true" : "false", computeEtaMinutes(),
    sleepPresetIdx, screenAsleep ? "false" : "true", FW_VERSION, ipStr.c_str(), apMode ? "true" : "false",
    otaU, safeKey.c_str(), safeSec.c_str(), mqttOnline ? "true" : "false", (unsigned long)mqttSeq,
    (unsigned)(ESP.getFreeHeap() / 1024),
    (esp_ota_get_next_update_partition(NULL) != NULL) ? "true" : "false",
    activeBmsIdx
  );

  String out;
  out.reserve(strlen(head) + bmsNamesJson.length() + cellsJson.length() + 16);
  out += head;
  out += bmsNamesJson;
  out += ",\"cells\":";
  out += cellsJson;
  out += "}";
  return out;
}

// ================= XAC THUC HMAC-SHA256 & MQTT CALLBACK =================
static bool verifyMqttCommand(const String& cmd, uint32_t seq, String sig) {
  if (mqttSecret.length() < 6 || sig.length() != 64) return false;
  uint32_t delta = seq - mqttSeq;
  if (delta == 0 || delta > 64) return false;
  sig.toLowerCase();
  String expected = hmacSha256Hex(mqttSecret, cmd + "|" + String(seq));
  uint8_t diff = 0;
  for (int i = 0; i < 64; i++) diff |= (uint8_t)(expected[i] ^ sig[i]);
  if (diff != 0) return false;
  mqttSeq = seq;
  return true;
}

static void mqttCallback(char* topic, byte* payload, unsigned int length) {
  (void)topic;
  String raw;
  raw.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) raw += (char)payload[i];
  raw.trim();

  String cmd = raw, sig = "";
  uint32_t seq = 0;
  int p1 = raw.indexOf('|');
  if (p1 > 0) {
    cmd = raw.substring(0, p1);
    int p2 = raw.indexOf('|', p1 + 1);
    if (p2 > p1) {
      seq = (uint32_t)strtoul(raw.substring(p1 + 1, p2).c_str(), nullptr, 10);
      sig = raw.substring(p2 + 1);
    }
  }

  bool authed = verifyMqttCommand(cmd, seq, sig);
  if (!authed && cmd != "power=0") {
    forceMqttPub = true;
    return;
  }

  if (cmd == "power=1") {
    startCharging();
    if (!screenAsleep) renderCurrentTab();
  } else if (cmd == "power=0") {
    stopCharging(false, authed ? "DUNG TU XA 4G" : "DUNG KHAN 4G");
    if (!screenAsleep) renderCurrentTab();
  } else if (cmd == "mode=menu") {
    safeSwitchBootMode(BOOT_FORCE_MENU, "VE MENU TU 4G");
  } else if (cmd == "mode=lingbo") {
    safeSwitchBootMode(BOOT_LINGBO, "MO LINGBO TU 4G");
  } else if (cmd == "mode=packb") {
    safeSwitchBootMode(BOOT_PACKB, "MO PACKB TU 4G");
  } else if (cmd == "mode=makita") {
    safeSwitchBootMode(BOOT_MAKITA, "MO MAKITA TU 4G");
  } else if (cmd == "screen=toggle") {
    setScreenPower(screenAsleep);
    if (!screenAsleep) renderCurrentTab();
  } else if (cmd == "ble_scan") {
    jkAutoConnectPaused = false;
    jkAutoScanConnect   = true;
    jkNeedScan          = true;
  } else if (cmd == "ble_off") {
    if (jkAutoConnectPaused) {
      jkAutoConnectPaused = false;
      if (jkMac.length() >= 11) {
        reqConnectMac = jkMac; reqConnectType = jkAddrType; reqConnectName = jkName;
        reqConnectBle = true;
      }
    } else {
      disconnectJkBms(true);
    }
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
  } else if (cmd.startsWith("bms_sel=")) {
    int idx = cmd.substring(8).toInt();
    if (idx >= 0 && idx < savedBmsCount) {
      jkAutoConnectPaused = false;
      reqSwitchBms = idx;
    }
  } else if (cmd == "save_offline=1") {
    sendZteVoltageCurrent(setVoltage, setCurrent, true);
  } else if (cmd == "ota=1") {
    otaUrl = String(DEFAULT_OTA_URL);
    otaPending = true;
  } else if (cmd.startsWith("set=")) {
    String s = cmd.substring(4);
    float vals[9] = {
      setVoltage, setCurrent, cutoffCurrent,
      autoCutoffEn ? 1.0f : 0.0f, fanAutoMode ? 1.0f : 0.0f, (float)fanManualPct,
      (float)targetSoc, (float)maxChargeHours, cellLimit
    };
    int idx = 0, start = 0;
    for (int i = 0; i <= (int)s.length() && idx < 9; i++) {
      if (i == (int)s.length() || s[i] == ',') {
        if (i > start) vals[idx] = s.substring(start, i).toFloat();
        idx++;
        start = i + 1;
      }
    }
    setVoltage     = constrain(vals[0], 42.0f, 58.5f);
    setCurrent     = constrain(vals[1], 5.0f, 75.0f);
    cutoffCurrent  = constrain(vals[2], 0.5f, 15.0f);
    autoCutoffEn   = (vals[3] >= 0.5f);
    fanAutoMode    = (vals[4] >= 0.5f);
    fanManualPct   = constrain((int)vals[5], 0, 100);
    targetSoc      = constrain((int)vals[6], 50, 100);
    maxChargeHours = constrain((int)vals[7], 0, 14);
    cellLimit      = constrain(vals[8], 3.40f, 4.35f);
    saveSettings();
    updateFanSpeed();
    mainUiDirty = true;
    if (isCharging) sendZteVoltageCurrent(setVoltage, computeEffectiveCurrent(), false);
    if (!screenAsleep) renderCurrentTab();
  }
  forceMqttPub = true;
}

static void handleMqttLoop() {
  if (WiFi.status() != WL_CONNECTED || mqttHost.length() < 3 || mqttKey.length() < 6) {
    mqttOnline = false;
    return;
  }
  if (!mqttClient.connected()) {
    mqttOnline = false;
    if (millis() - lastMqttRetry >= 5000) {
      lastMqttRetry = millis();
      mqttClient.setServer(mqttHost.c_str(), mqttPort);
      mqttClient.setCallback(mqttCallback);
      String cid = "ZXD_" + String((uint32_t)ESP.getEfuseMac(), HEX) + "_" + String(millis() & 0xFFF, HEX);
      bool ok = (mqttUser.length() > 0)
        ? mqttClient.connect(cid.c_str(), mqttUser.c_str(), mqttPass.c_str())
        : mqttClient.connect(cid.c_str());
      if (ok) {
        mqttOnline = true;
        String cmdTopic = "zxd4000/" + mqttKey + "/cmd";
        mqttClient.subscribe(cmdTopic.c_str());
        forceMqttPub = true;
        if (!screenAsleep) drawHeaderAndTabs();
      }
    }
  } else {
    mqttOnline = true;
    mqttClient.loop();
    if (forceMqttPub || millis() - lastMqttPub >= 2000) {
      forceMqttPub = false;
      lastMqttPub  = millis();
      String stTopic = "zxd4000/" + mqttKey + "/status";
      String payload = buildStatusJson(true);
      mqttClient.publish(stTopic.c_str(), payload.c_str());
    }
  }
}

// ================= WEB SERVER & XAC THUC TUY CHON =================
static bool checkWebAuth() {
  if (webPw.length() == 0) return true;
  if (server.authenticate("admin", webPw.c_str())) return true;
  server.requestAuthentication(BASIC_AUTH, "ZXD4000 Smart Charger 4-in-1");
  return false;
}

static void initWebServer() {
  WiFi.persistent(false);
  WiFi.setHostname("zxd4000-charger");

  if (wifiSsid.length() > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(200);
  }
  if (WiFi.status() != WL_CONNECTED) {
    apMode = true;
    WiFi.mode(wifiSsid.length() > 0 ? WIFI_AP_STA : WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  } else {
    apMode = false;
    MDNS.begin("zxd4000");
  }

  server.on("/", []() {
    if (!checkWebAuth()) return;
    server.send_P(200, "text/html", WEB_HTML);
  });

  server.on("/api/status", []() {
    if (!checkWebAuth()) return;
    server.send(200, "application/json", buildStatusJson(false));
  });

  server.on("/api/autoboot", []() {
    if (!checkWebAuth()) return;
    bool en = server.hasArg("zte") && server.arg("zte") == "1";
    setAutoBootZte(en);
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/mode", []() {
    if (!checkWebAuth()) return;
    String m = server.hasArg("m") ? server.arg("m") : "menu";
    BootTarget t = BOOT_FORCE_MENU;
    if (m == "lingbo") t = BOOT_LINGBO;
    else if (m == "packb") t = BOOT_PACKB;
    else if (m == "makita") t = BOOT_MAKITA;
    server.send(200, "text/plain", "OK");
    delay(150);
    safeSwitchBootMode(t, "CHUYEN CHE DO WEB");
  });

  server.on("/api/history", []() {
    if (!checkWebAuth()) return;
    String j = "{\"total\":" + String((unsigned long)totalCycles) + ",\"kwh\":" + String(totalKwh, 2) + ",\"items\":[";
    for (int i = 0; i < historyCount; i++) {
      if (i > 0) j += ",";
      j += "{\"n\":" + String((unsigned long)history[i].cycleNo) +
           ",\"ah\":" + String(history[i].ah, 2) +
           ",\"wh\":" + String(history[i].wh, 0) +
           ",\"min\":" + String((unsigned long)(history[i].durationSec / 60)) +
           ",\"full\":" + String(history[i].fullCutoff ? "true" : "false") +
           ",\"note\":\"" + jsonEsc(historyNote[i]) + "\"}";
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  server.on("/api/screen", []() {
    if (!checkWebAuth()) return;
    setScreenPower(screenAsleep);
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", screenAsleep ? "OFF" : "ON");
  });

  server.on("/api/ble_scan", []() {
    if (!checkWebAuth()) return;
    jkAutoConnectPaused = false;
    bleScanReqWeb = true;
    server.send(200, "text/plain", "STARTED");
  });

  server.on("/api/ble_list", []() {
    if (!checkWebAuth()) return;
    String json = "{\"running\":" + String(bleScanRunning ? "true" : "false") + ",\"list\":[";
    for (int i = 0; i < bleListCount; i++) {
      if (i > 0) json += ",";
      json += "{\"name\":\"" + jsonEsc(bleList[i].name) + "\",\"mac\":\"" + jsonEsc(bleList[i].mac) +
              "\",\"type\":" + String(bleList[i].addrType) +
              ",\"rssi\":" + String(bleList[i].rssi) +
              ",\"jk\":" + String(bleList[i].isJk ? "true" : "false") + "}";
    }
    json += "]}";
    server.send(200, "application/json", json);
  });

  server.on("/api/bms_saved", []() {
    if (!checkWebAuth()) return;
    String j = "{\"active\":" + String(activeBmsIdx) + ",\"connected\":" + String(jkConnected ? "true" : "false") + ",\"items\":[";
    for (int i = 0; i < savedBmsCount; i++) {
      if (i > 0) j += ",";
      j += "{\"name\":\"" + jsonEsc(String(savedBms[i].name)) + "\",\"mac\":\"" + jsonEsc(String(savedBms[i].mac)) +
           "\",\"type\":" + String(savedBms[i].addrType) +
           ",\"is32s\":" + String(savedBms[i].is32s ? "true" : "false") + "}";
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  server.on("/api/bms_select", []() {
    if (!checkWebAuth()) return;
    int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
    if (idx < 0 || idx >= savedBmsCount) { server.send(400, "text/plain", "FAIL: Sai vi tri BMS"); return; }
    jkAutoConnectPaused = false;
    reqSwitchBms = idx;
    server.send(200, "text/plain", "QUEUED");
  });

  server.on("/api/bms_disconnect", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("resume") && server.arg("resume") == "1") {
      jkAutoConnectPaused = false;
      if (jkMac.length() >= 11) {
        reqConnectMac = jkMac; reqConnectType = jkAddrType; reqConnectName = jkName;
        reqConnectBle = true;
      }
    } else {
      disconnectJkBms(true);
    }
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/bms_del", []() {
    if (!checkWebAuth()) return;
    int idx = server.hasArg("idx") ? server.arg("idx").toInt() : -1;
    deleteSavedBms(idx);
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/ble_connect", []() {
    if (!checkWebAuth()) return;
    if (!server.hasArg("mac")) { server.send(400, "text/plain", "FAIL"); return; }
    jkMac      = server.arg("mac");
    jkAddrType = server.hasArg("type") ? (uint8_t)server.arg("type").toInt() : 0;
    jkName     = server.hasArg("name") ? server.arg("name") : jkMac;
    saveJkMac();
    upsertSavedBms(jkName, jkMac, jkAddrType, jk32sMode);
    jkAutoConnectPaused = false;
    reqConnectMac  = jkMac;
    reqConnectType = jkAddrType;
    reqConnectName = jkName;
    reqConnectBle  = true;
    server.send(200, "text/plain", "QUEUED");
  });

  server.on("/api/canlog", []() {
    if (!checkWebAuth()) return;
    String out = "";
    char hdr[84];
    snprintf(hdr, sizeof(hdr), "# State:%s | Pin:%s | TXErr:%lu | RXErr:%lu | BusOff:%lu\n",
             canOnline ? "ONLINE" : "OFFLINE",
             canPinSwap ? "CTX27/CRX22" : "CTX22/CRX27",
             (unsigned long)canTxErr, (unsigned long)canRxErr, (unsigned long)canBusOffCount);
    out += hdr;
    char line[64];
    for (int i = 0; i < canLogCount; i++) {
      int pos = snprintf(line, sizeof(line), "0x%08lX [%d]:", (unsigned long)canLogs[i].id, canLogs[i].dlc);
      for (int b = 0; b < canLogs[i].dlc; b++) pos += snprintf(line + pos, sizeof(line) - pos, " %02X", canLogs[i].data[b]);
      out += String(line) + "\n";
    }
    server.send(200, "text/plain", out);
  });

  server.on("/api/power", []() {
    if (!checkWebAuth()) return;
    if (server.arg("on") == "1") startCharging();
    else stopCharging(false, "DUNG TU WEB LAN");
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/save_offline", []() {
    if (!checkWebAuth()) return;
    float v = server.hasArg("v") ? constrain(server.arg("v").toFloat(), 42.0f, 58.5f) : setVoltage;
    float i = server.hasArg("i") ? constrain(server.arg("i").toFloat(), 5.0f, 75.0f)  : setCurrent;
    sendZteVoltageCurrent(v, i, true);
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/set", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("v"))   setVoltage     = constrain(server.arg("v").toFloat(), 42.0f, 58.5f);
    if (server.hasArg("i"))   setCurrent     = constrain(server.arg("i").toFloat(), 5.0f, 75.0f);
    if (server.hasArg("cut")) cutoffCurrent  = constrain(server.arg("cut").toFloat(), 0.5f, 15.0f);
    if (server.hasArg("ac"))  autoCutoffEn   = (server.arg("ac") == "1");
    if (server.hasArg("fa"))  fanAutoMode    = (server.arg("fa") == "1");
    if (server.hasArg("fp"))  fanManualPct   = constrain(server.arg("fp").toInt(), 0, 100);
    if (server.hasArg("slp")) sleepPresetIdx = constrain(server.arg("slp").toInt(), 0, 4);
    if (server.hasArg("cl"))  cellLimit      = constrain(server.arg("cl").toFloat(), 3.40f, 4.35f);
    if (server.hasArg("soc")) targetSoc      = constrain(server.arg("soc").toInt(), 50, 100);
    if (server.hasArg("mh"))  maxChargeHours = constrain(server.arg("mh").toInt(), 0, 14);
    if (server.hasArg("ptl")) packTempLimit  = constrain(server.arg("ptl").toFloat(), 40.0f, 70.0f);

    bool reinitCan = false;
    if (server.hasArg("b")) {
      int nb = constrain(server.arg("b").toInt(), 0, 2);
      if (nb != canBaudIdx) { canBaudIdx = nb; reinitCan = true; }
    }
    if (server.hasArg("cs")) {
      bool ncs = (server.arg("cs") == "1");
      if (ncs != canPinSwap) { canPinSwap = ncs; reinitCan = true; }
    }
    if (reinitCan) { initCAN(canBaudIdx); canLogCount = 0; }

    saveSettings();
    updateFanSpeed();
    mainUiDirty  = true;
    forceMqttPub = true;
    if (isCharging) sendZteVoltageCurrent(setVoltage, computeEffectiveCurrent(), false);
    if (!screenAsleep) renderCurrentTab();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/upload_ota", HTTP_POST, []() {
    if (!checkWebAuth()) return;
    bool ok = !Update.hasError() && Update.isFinished();
    server.send(200, "text/plain", ok ? "OK! Dang khoi dong lai ESP32..." : "LOI NAP FILE .BIN!");
    if (ok) {
      requestBootTarget(BOOT_ZTE);
      delay(400);
      ESP.restart();
    }
  }, []() {
    static bool otaUploadAllowed = false;
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      otaUploadAllowed = (webPw.length() == 0 || server.authenticate("admin", webPw.c_str()));
      if (!otaUploadAllowed) return;
      if (isCharging) stopCharging(false, "NAP FIRMWARE");
      if (mqttClient.connected()) mqttClient.disconnect();
      disconnectJkBms(false);
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaUploadAllowed = false;
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (otaUploadAllowed && Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        otaUploadAllowed = false;
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (otaUploadAllowed) {
        if (!Update.end(true)) otaUploadAllowed = false;
      } else {
        Update.abort();
      }
    }
  });

  server.on("/api/ota", []() {
    if (!checkWebAuth()) return;
    if (esp_ota_get_next_update_partition(NULL) == NULL) {
      server.send(200, "text/plain", "Loi: Mach chua co phan vung OTA. Can nap qua USB 1 lan voi min_spiffs.csv!");
      return;
    }
    if (WiFi.status() != WL_CONNECTED) {
      server.send(200, "text/plain", "Loi: Hay ket noi ESP32 vao Wi-Fi nha co Internet truoc!");
      return;
    }
    otaUrl = server.hasArg("url") && server.arg("url").length() > 10 ? server.arg("url") : String(DEFAULT_OTA_URL);
    otaPending = true;
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/mqtt", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("regen")) {
      mqttKey    = "zxd_" + randomToken(10);
      mqttSecret = randomToken(14);
      prefs.begin("zxd4000", false);
      prefs.putString("mKey", mqttKey);
      prefs.putString("mSec", mqttSecret);
      prefs.end();
      if (mqttClient.connected()) mqttClient.disconnect();
      server.send(200, "application/json", "{\"k\":\"" + jsonEsc(mqttKey) + "\",\"s\":\"" + jsonEsc(mqttSecret) + "\"}");
      return;
    }
    if (server.hasArg("k") && server.arg("k").length() >= 6) {
      mqttKey = server.arg("k");
      prefs.begin("zxd4000", false);
      prefs.putString("mKey", mqttKey);
      if (server.hasArg("s") && server.arg("s").length() >= 6) {
        mqttSecret = server.arg("s");
        prefs.putString("mSec", mqttSecret);
      }
      prefs.end();
      if (mqttClient.connected()) mqttClient.disconnect();
      server.send(200, "text/plain", "OK");
    } else server.send(400, "text/plain", "ERR");
  });

  server.on("/api/webauth", []() {
    if (!checkWebAuth()) return;
    webPw = server.hasArg("pw") ? server.arg("pw") : "";
    webPw.trim();
    prefs.begin("zxd4000", false);
    prefs.putString("wPw", webPw);
    prefs.end();
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/wifi", []() {
    if (!checkWebAuth()) return;
    if (server.hasArg("s")) {
      prefs.begin("zxd4000", false);
      prefs.putString("wSsid", server.arg("s"));
      prefs.putString("wPass", server.arg("p"));
      prefs.end();
      requestBootTarget(BOOT_ZTE);
      server.send(200, "text/plain", "OK");
      delay(400);
      ESP.restart();
    } else server.send(400, "text/plain", "Missing SSID");
  });

  server.begin();
}

// ================= CAP NHAT FIRMWARE ONLINE (HTTPS OTA) =================
static void performOnlineOta(const String& url) {
  if (WiFi.status() != WL_CONNECTED) return;

  if (isCharging) stopCharging(false, "CAP NHAT OTA");
  else sendZtePowerState(false);

  if (esp_ota_get_next_update_partition(NULL) == NULL) {
    setScreenPower(true);
    tft.fillScreen(TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("CHUA CO PHAN VUNG OTA!", 160, 95, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString("Nap qua USB Chrome 1 lan (min_spiffs)", 160, 125, 1);
    delay(4000);
    renderCurrentTab();
    return;
  }

  if (mqttClient.connected()) mqttClient.disconnect();
  server.stop();
  disconnectJkBms(false);
  NimBLEDevice::deinit(true);
  delay(250);

  setScreenPower(true);
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawString("DANG TAI FIRMWARE OTA...", 160, 95, 2);
  char ramBuf[36];
  snprintf(ramBuf, sizeof(ramBuf), "RAM trong: %u KB", (unsigned)(ESP.getFreeHeap() / 1024));
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString(ramBuf, 160, 125, 1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("Khong tat nguon ESP32!", 160, 145, 1);

  requestBootTarget(BOOT_ZTE);

  WiFiClientSecure client;
  client.setInsecure();
  client.setTimeout(15000);
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(true);

  t_httpUpdate_return ret = httpUpdate.update(client, url);
  if (ret != HTTP_UPDATE_OK) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString("CAP NHAT THAT BAI!", 160, 95, 2);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(httpUpdate.getLastErrorString().c_str(), 160, 125, 1);
    delay(4000);
    ESP.restart();
  }
}

// ================= GIAO TIEP SERIAL HO TRO KY THUAT =================
static void handleSerial() {
  if (!Serial.available()) return;
  String l = Serial.readStringUntil('\n');
  l.trim();
  if (l == "INFO?" || l == "WEBPW?") {
    Serial.println("FW=" + String(FW_VERSION));
    Serial.println("IP=" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : WiFi.softAPIP().toString()));
    Serial.println("MQTTKEY=" + mqttKey);
    Serial.println("MQTTSECRET=" + mqttSecret);
    Serial.println("WEBPW=" + (webPw.length() ? webPw : "(open)"));
  } else if (l == "WEBPW CLEAR") {
    webPw = "";
    prefs.begin("zxd4000", false); prefs.putString("wPw", ""); prefs.end();
    Serial.println("WEBPW_CLEARED");
  } else if (l == "BLESCAN") {
    currentTab  = TAB_BMS;
    bmsShowList = true;
    bmsListPage = 0;
    bleScanRunning = true;
    if (!screenAsleep) renderCurrentTab();
    scanBleDevicesToList();
    Serial.printf("BMS_PICK_COUNT=%d\n", bmsPickCount);
    for (int i = 0; i < bmsPickCount; i++) {
      Serial.printf("  [%d] name=%s mac=%s rssi=%d jk=%d saved=%d\n",
                    i, bmsPick[i].name.c_str(), bmsPick[i].mac.c_str(),
                    bmsPick[i].rssi, (int)bmsPick[i].isJk, (int)bmsPick[i].isSaved);
    }
    if (!screenAsleep) renderCurrentTab();
  } else if (l == "TAB SAC") {
    currentTab = TAB_MAIN;
    if (!screenAsleep) renderCurrentTab();
    Serial.println("OK_TAB_SAC");
  } else if (l == "MENU") {
    safeSwitchBootMode(BOOT_FORCE_MENU, "LENH SERIAL");
  }
}

// ================= ENTRY POINTS CHO CHE DO SAC ZTE =================
inline void setupZteMode() {
  setScreenPower(true);
  mqttSeq = (esp_random() & 0x3FFFFFFFUL) + 1000UL;
  loadSettingsAndHistory();

  tft.fillScreen(UiCol::BG);
  uiDrawCard(16, 56, 288, 128, UiCol::CARD, UiCol::CYAN);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(UiCol::YELLOW, UiCol::CARD);
  tft.drawString(SHOP_INFO, 160, 84, 2);
  tft.setTextColor(UiCol::CYAN, UiCol::CARD);
  tft.drawString("SAC ZTE ZXD4000 + JK BMS " FW_VERSION, 160, 114, 2);
  tft.setTextColor(UiCol::MUTED, UiCol::CARD);
  tft.drawString("Dang khoi dong Wi-Fi, CAN & BLE...", 160, 146, 2);

  NimBLEDevice::init("ZXD4000_CYD");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(517);

  initFanPWM();
  mqttClient.setBufferSize(2048);
  initWebServer();
  initCAN(canBaudIdx); // Khoi dong CAN SAU khi Wi-Fi xong de khong tich luy ngat RX FIFO khi cho mang!

  updateFanSpeed();
  CydTouch::lockUntilRelease();
  renderCurrentTab();
}

inline void loopZteMode() {
  handleSerial();
  server.handleClient();
  handleMqttLoop();
  if (otaPending) { otaPending = false; delay(250); performOnlineOta(otaUrl); }
  handleTouch();

  if (credUntilMs && millis() > credUntilMs) {
    credUntilMs = 0;
    if (!screenAsleep) renderCurrentTab();
  }

  if (menuExitConfirmUntil && millis() > menuExitConfirmUntil) {
    menuExitConfirmUntil = 0;
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_MAIN) drawMainDynamic();
    }
  }

  // Tu dong noi lai Wi-Fi nha
  {
    static uint32_t lastWifiCheck = 0;
    static uint32_t wifiLostSince = 0;
    if (wifiSsid.length() > 0 && millis() - lastWifiCheck >= 5000UL) {
      lastWifiCheck = millis();
      if (WiFi.status() == WL_CONNECTED) {
        wifiLostSince = 0;
        if (apMode) {
          apMode = false;
          WiFi.softAPdisconnect(true);
          WiFi.mode(WIFI_STA);
          MDNS.begin("zxd4000");
          if (!screenAsleep) drawHeaderAndTabs();
        }
      } else {
        if (wifiLostSince == 0) wifiLostSince = millis();
        if (apMode) {
          if (millis() - wifiLostSince >= 60000UL && WiFi.softAPgetStationNum() == 0 && !bleScanRunning) {
            wifiLostSince = millis();
            WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
          }
        } else if (millis() - wifiLostSince >= 30000UL) {
          if (millis() - wifiLostSince >= 180000UL && !isCharging) {
            apMode = true;
            WiFi.mode(WIFI_AP_STA);
            WiFi.softAP(AP_SSID, AP_PASS);
            if (!screenAsleep) drawHeaderAndTabs();
          } else {
            WiFi.reconnect();
          }
        }
      }
    }
  }

  // Giu nut BOOT (IO0) 3 giay de can chinh cam ung bat cu luc nao
  if (digitalRead(BOOT_BTN_PIN) == LOW) {
    if (bootHoldStartMs == 0) bootHoldStartMs = millis();
    else if (millis() - bootHoldStartMs >= 3000) {
      bootHoldStartMs = 0;
      runTouchCalibration();
    }
  } else {
    bootHoldStartMs = 0;
  }

  if (!screenAsleep && sleepPresets[sleepPresetIdx] > 0) {
    if (millis() - lastActivityMs >= (uint32_t)sleepPresets[sleepPresetIdx] * 1000UL) {
      setScreenPower(false);
    }
  }

  if (bleScanReqWeb) {
    bleScanReqWeb = false;
    scanBleDevicesToList();
    if (!screenAsleep && currentTab == TAB_BMS) drawBmsTab();
  }

  if (reqConnectBle) {
    reqConnectBle = false;
    bool ok = connectJkBmsByMac(reqConnectMac, reqConnectType);
    if (ok) {
      bmsShowList = false; // Ket noi thanh cong -> tu dong mo man hinh xem Cell truc quan!
    }
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
      else if (currentTab == TAB_MAIN) drawMainDynamic();
    }
  }

  if (reqSwitchBms >= 0 && reqSwitchBms < savedBmsCount) {
    int idx = reqSwitchBms;
    reqSwitchBms = -1;
    activeBmsIdx = idx;
    jkMac        = String(savedBms[idx].mac);
    jkAddrType   = savedBms[idx].addrType;
    jkName       = String(savedBms[idx].name);
    jk32sMode    = savedBms[idx].is32s;
    saveJkMac();
    persistSavedBms();
    bool ok = connectJkBmsByMac(jkMac, jkAddrType);
    if (ok) bmsShowList = false;
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
      else if (currentTab == TAB_MAIN) drawMainDynamic();
    }
  }

  if (jkNeedScan) {
    jkNeedScan = false;
    if (jkAutoScanConnect) {
      jkAutoScanConnect = false;
      bool ok = scanAndConnectStrongestJk();
      if (ok) bmsShowList = false;
    } else {
      // Quet tu nut QUET PIN tren man hinh -> hien Danh Sach Pin JK de nguoi dung tu chon!
      scanBleDevicesToList();
      bmsShowList = true;
    }
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
  }

  {
    static uint32_t jkRetryAt = 3500;
    static uint8_t  jkFails   = 0;
    if (jkConnected) {
      jkFails = 0;
    } else if (!jkAutoConnectPaused && jkMac.length() >= 11 &&
               !(currentTab == TAB_BMS && bmsShowList) &&
               !jkNeedScan && !bleScanRunning && !reqConnectBle && reqSwitchBms < 0 &&
               millis() > jkRetryAt) {
      bool ok = connectJkBmsByMac(jkMac, jkAddrType);
      if (ok) jkFails = 0;
      else if (jkFails < 4) jkFails++;
      jkRetryAt = millis() + 25000UL * (1UL << jkFails);
      if (!screenAsleep) {
        drawHeaderAndTabs();
        if (currentTab == TAB_BMS) drawBmsTab();
        else if (currentTab == TAB_MAIN) drawMainDynamic();
      }
    }
  }

  {
    static uint32_t lastJkKick = 0;
    static bool     jbdToggle  = false;
    uint32_t now = millis();
    if (jkConnected) {
      if (bmsIsJbd && jbdWriteChar && now - lastJkKick >= 1400UL) {
        lastJkKick = now;
        jbdToggle = !jbdToggle;
        jbdSendPoll(jbdWriteChar, jbdToggle ? 0x03 : 0x04);
      } else if (!bmsIsJbd && ((jkPackV < 1.0f && now - lastJkKick >= 2500UL) ||
                               (now - jkLastRxMs >= 4500UL && now - lastJkKick >= 3000UL))) {
        lastJkKick = now;
        jkSendCmd(0x96);
      }
    }
  }

  if (jkConnected && (!jkClient || !jkClient->isConnected() || millis() - jkLastRxMs > 15000UL)) {
    disconnectJkBms(false);
    if (!screenAsleep) {
      drawHeaderAndTabs();
      if (currentTab == TAB_BMS) drawBmsTab();
    }
  }

  if (!screenAsleep && currentTab == TAB_BMS && jkDataDirty) {
    drawBmsDynamic();
  }

  pumpCanRx();

  if (canOnline && millis() - lastRxTime > 3500UL) {
    canOnline     = false;
    actualVoltage = 0.0f;
    actualCurrent = 0.0f;
    actualPower   = 0.0f;
    if (!screenAsleep) drawHeaderAndTabs();
  }
  if (!screenAsleep && currentTab == TAB_CAN && canLogDirty) drawCanLogList();

  if (millis() - lastTxTime >= 1000UL) {
    lastTxTime = millis();
    checkCanHealth();
    if (!canOnline && actualTemp > 26.0f) actualTemp = max(25.0f, actualTemp - 0.5f);

    if (isCharging) {
      float effI = computeEffectiveCurrent();
      sendZteVoltageCurrent(setVoltage, effI, false);
      sendZtePowerState(true);
      pollZteTelemetry();
    } else if (canOnline) {
      sendZtePowerState(false);
      pollZteTelemetry();
    } else {
      // Khi chua thay ZXD4000 tren CAN, chi gui 1 khung do tim Single-Shot moi giay
      pollZteTelemetry();
    }
    updateChargingLogic();
    updateFanSpeed();
    if (!screenAsleep && currentTab == TAB_MAIN) drawMainDynamic();
  }
}

} // namespace ZteApp
