/*
  ╔════════════════════════════════════════╗
  ║      Nesso N1 Air Pressure Sensor      ║
  ║       HAT ENV-III (QMP6988+SHT30)      ║
  ║         Arduino Nesso N1 board         ║
  ╚════════════════════════════════════════╝

  Board:      Arduino Nesso N1
  Zigbee:     ENABLED — Zigbee ED (end device)
  Partition:  Nesso N1 with OTA (4MB Custom)
  Zigbee Mode (Tools): Zigbee ED (end device)

  Confirmed working pattern (v2.6.4 two-bus architecture):
    - M5Unified for display (NOT M5GFX)
    - TWO independent I2C controllers, no pin swapping ever:
        Wire  (HP I2C) — permanently on GPIO10/8: PI4IOE expanders, FT6336U
                         touch, IMU, PMIC. M5.In_I2C.release() in setup()
                         routes ALL M5Unified internal I2C through Wire.
        Wire1 (LP I2C) — silicon-fixed to GPIO6/7 = HAT connector pins 5/3:
                         ENV-III sensors (QMP6988 + SHT30).
    - repairWire() is GONE. The old design time-shared one HP controller
      between D3/D1 and GPIO10/8 with Wire.end()/begin() before every read,
      clobbering M5Unified's separate In_I2C driver and corrupting PI4IOE
      expander reads → phantom button presses → spontaneous reboots.
    - Buttons read via M5.BtnA/BtnB with HARDWARE-TRUTH confirmation
      (v2.6.8 per-bit rule): the button's own bit on the PI4IOE5V6408 at
      0x43 (reg 0x0F; Front = bit 0, Side = bit 1, active low) must read
      LOW on >=3 of 4 direct reads spanning ~120ms, in addition to sustained
      M5Unified press state. Long presses are additionally gated on >=2 of 3
      direct reads (v2.6.9 confirmHeld) so an I2C bus outage can never fire
      WiFi mode or factory reset. Failed I2C reads count as "not pressed".
      Background (v2.6.6 field data): phantoms passed pure M5Unified-state
      confirmation with zero rejections, all BtnA — M5Unified latches a
      false pressed state during I2C bus outages.

  Display modes (Front Button short press cycles):
    0 = Normal: header + pressure + temp + humidity + footer
    1 = Large:  pressure only
    2 = Large:  temperature only
    3 = Large:  humidity only
    4 = Large:  cycling pressure/temp/humidity with dot indicator

  Front Button:  short press = cycle display mode; long press = WiFi/OTA mode
  Side Button:   short press = reboot; long press = factory reset & re-pair
  Hubitat EP12:  On command = enter WiFi mode

  WiFi mode: Zigbee OFF, WiFi ON, web server at http://<device-ip>
    - Set temperature / humidity / pressure offsets
    - Upload OTA firmware
    - View live sensor readings and device info
  Offsets saved to NVS, applied to display and Zigbee reports.
*/

#ifndef ZIGBEE_MODE_ED
  #error "Select Tools -> Zigbee Mode -> Zigbee ED (end device)"
#endif

#include <M5Unified.h>
#include "M5UnitENV.h"
#include <math.h>
#include "Zigbee.h"
#include "esp_zigbee_core.h"
#include "esp_partition.h"              // Direct partition access for Zigbee NVS recovery
#include "esp_coexist.h"
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ElegantOTA.h>
#include <Update.h>
#include "secrets.h"

// ── Version & device name ────────────────────────────────────────────────────
#define VERSION      "2.6.11 N1"  
#define DEVICE_NAME "Nesso N1 Air Pressure"

// ── DEEP_DEBUG ───────────────────────────────────────────────────────────────
#define DEEP_DEBUG  false //true = some serial monitor output is enabled or disabled for testing purposes

// ── Hardware ────────────────────────────────────────────────────────────────

//── disableInterruptWDT ──────────────────────────────────────────────────────
// Disables the Interrupt Watchdog Timer (TG1_WDT_HPSYS) via the ESP-IDF HAL.
//
// ⚠ KNOWN UNFIXABLE BUG — ESP32-C6 802.15.4 ISR / RISC-V GP register corruption
//   The 802.15.4 ISR in ESP-IDF 5.x violates the RISC-V calling convention by
//   failing to save/restore the GP (global pointer) register. When the ISR fires
//   during a Zigbee TX, GP is left NULL on return, causing a load access fault.
//   The device self-recovers via zbBeginOK crash detection. Disabling the
//   interrupt WDT prevents a secondary TG1_WDT_HPSYS reset from firing during
//   the same ISR run. The IDF re-enables TG1_WDT internally, so this must be
//   called continuously from loop().
//   Safety: the Task WDT (TWDT) still monitors FreeRTOS tasks normally.
extern "C" {
#include "hal/wdt_hal.h"
}
static void disableInterruptWDT() {
  wdt_hal_context_t ctx;
  wdt_hal_init(&ctx, WDT_MWDT1, MWDT_LL_DEFAULT_CLK_PRESCALER, false);
  wdt_hal_write_protect_disable(&ctx);
  wdt_hal_disable(&ctx);
  wdt_hal_write_protect_enable(&ctx);
}

//── checkZigbeeBeginOK ───────────────────────────────────────────────────────
// TG1_WDT_HPSYS can fire inside Zigbee.begin() when the 802.15.4 radio is in a
// bad state. On ESP32-C6 this is misreported as ESP_RST_POWERON (ROM bug), so
// reset-reason tracking cannot catch it. Instead: zbBeginOK = false at boot
// start, true immediately after Zigbee.begin() returns. If false on boot →
// crashed inside Zigbee.begin() → add 5s delay. After 5 consecutive failures,
// erase Zigbee NVS partitions and restart (re-pair with Hubitat required).
static void checkZigbeeBeginOK() {
  Preferences prefs;  // local instance — global preferences not yet declared at this point
  prefs.begin("zb-state", false);
  bool zbBeginOK  = prefs.getBool("zbBeginOK", true); // true default: no penalty on first flash
  prefs.putBool("zbBeginOK", false);                  // cleared now; set true after Zigbee.begin()
  int crashCount  = prefs.getInt("crashes", 0);
  if (!zbBeginOK) {
    crashCount++;
    prefs.putInt("crashes", crashCount);
    Serial.printf("[Boot] Zigbee.begin() crashed last boot — crash count: %d\n", crashCount);
    if (crashCount >= 5) {
      Serial.println("[Boot] 5 consecutive crashes — erasing Zigbee NVS partitions.");
      const char* zbParts[] = {"zb_storage", "zb_nvram", "zb_fct"};
      for (const char* name : zbParts) {
        const esp_partition_t* p = esp_partition_find_first(
            ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, name);
        if (p) { esp_partition_erase_range(p, 0, p->size);
                 Serial.printf("[Boot] Erased: %s\n", name); }
      }
      prefs.putInt("crashes", 0);
      prefs.putBool("zbBeginOK", true);
      prefs.end();
      Serial.println("[Boot] Zigbee NVS cleared — re-pair with Hubitat required.");
      delay(500); ESP.restart();
    }
    Serial.println("[Boot] Waiting 5s before Zigbee init to let radio settle.");
    delay(5000);
  } else {
    if (crashCount > 0) {
      Serial.printf("[Boot] Clean boot — resetting crash counter (was %d).\n", crashCount);
      prefs.putInt("crashes", 0);
    }
  }
  prefs.end();
}
#define DISPLAY_W              240
#define DISPLAY_H              135
// Buttons read via M5.BtnA (front) and M5.BtnB (side) — no pin defines needed
#define BUZZER_PIN             11           // G11 passive buzzer
#define BUTTON_HOLD_MS         3000UL       // Long-press threshold
#define BEEP_FREQ              2730         // Hz
#define BEEP_MS                150          // ms

// ── Timing ────────────────────────────────────────────────────────────────────
#define SENSOR_READ_MS         60000UL
#define LARGE_ALT_MS           10000UL      //10 seconds
#define TOUCH_HOLD_MS          3000UL   
#define TOUCH_I2C_ADDR         0x38   
#define PRESSURE_ENDPOINT      10           // EP10: Basic cluster carrier (firmware version)
#define RAW_ENDPOINT           11           // EP11: raw pressure (0.1 hPa units)
#define WIFI_ENDPOINT          12
#define TEMP_ENDPOINT          13
#define PRESSURE_ENCODED_MIN   3000
#define PRESSURE_ENCODED_MAX   12000
#define ZIGBEE_RECONNECT_MS    300000UL

// ── Settings ──────────────────────────────────────────────────────────────────
#define USE_FAHRENHEIT   true

// ── Globals ───────────────────────────────────────────────────────────────────
SHT3X   sht3x;
QMP6988 qmp;

bool     envIIIActive         = false;
bool     displayingDeviceInfo = false;      //True while Device Info overlay shown
bool     lastReadValid        = false;
uint16_t lastRaw              = 0;
float    lastDisplayTemp      = 0.0f;
float    lastHumidityRH       = NAN;
int      displayMode          = 0;
uint8_t  altPhase             = 0;
ulong    lastReadMs           = UINT32_MAX - SENSOR_READ_MS + 1;
ulong    goodReadings         = 0;
ulong    badReadings          = 0;
ulong    sht30BadReads        = 0;

// ── Sensor offsets (loaded from NVS at boot, editable via web UI) ────────────
float    offsetTempF          = 0.0f;       // Applied to display temp in °F
float    offsetHumidRH        = 0.0f;       // Applied to humidity %RH, clamped 0-100
float    offsetPressHpa       = 0.0f;       // Applied to pressure in hPa

// ── Zigbee ────────────────────────────────────────────────────────────────────
static const char ZB_MANUFACTURER[] = "Arduino";
static String zbModelString = String("AirPressureSensor_v") + VERSION;
ZigbeeIlluminanceSensor zbPressure(PRESSURE_ENDPOINT);
ZigbeeIlluminanceSensor zbRaw(RAW_ENDPOINT);
ZigbeeLight             zbWiFiSwitch(WIFI_ENDPOINT);
ZigbeeTempSensor        zbTemp(TEMP_ENDPOINT);
Preferences             preferences;

void loadOffsets() {
  preferences.begin("offsets", true);
  offsetTempF    = preferences.getFloat("tempF",    0.0f);
  offsetHumidRH  = preferences.getFloat("humidRH",  0.0f);
  offsetPressHpa = preferences.getFloat("pressHpa", 0.0f);
  preferences.end();
  Serial.println("Sensor offsets loaded from NVS:");
  Serial.printf("  Temperature : %+.1f %s\n", offsetTempF, tempUnit());
  Serial.printf("  Humidity    : %+.1f %%RH\n", offsetHumidRH);
  Serial.printf("  Pressure    : %+.1f hPa\n", offsetPressHpa);
  if (offsetTempF == 0.0f && offsetHumidRH == 0.0f && offsetPressHpa == 0.0f)
    Serial.println("  (all offsets are zero)");
}

void saveOffsets() {
  offsetTempF    = constrain(offsetTempF,    -50.0f, 50.0f);
  offsetHumidRH  = constrain(offsetHumidRH,  -50.0f, 50.0f);
  offsetPressHpa = constrain(offsetPressHpa, -50.0f, 50.0f);
  preferences.begin("offsets", false);
  preferences.putFloat("tempF",    offsetTempF);
  preferences.putFloat("humidRH",  offsetHumidRH);
  preferences.putFloat("pressHpa", offsetPressHpa);
  preferences.end();
  if (abs(offsetTempF) > 20.0f)
    Serial.printf("[WARN] Large temp offset: %+.1f %s\n", offsetTempF, tempUnit());
  if (abs(offsetPressHpa) > 10.0f)
    Serial.printf("[WARN] Large pressure offset: %+.1f hPa\n", offsetPressHpa);
}

static ulong zigbeeDisconnectedSince = 0;
bool  newReadingAvailable = false;
ulong lastAltSwitch       = 0;

// ── Chip ID & device naming ─────────────────────────────────────────────────
String getChipIdString() {
  char buf[20];
  snprintf(buf, sizeof(buf), "0x%016llX", ESP.getEfuseMac());
  return String(buf);
}

struct DeviceMapping { uint64_t chipId; const char* name; };
const DeviceMapping deviceMappings[] = {
  {0x141850FEFF818C58ULL, "Nesso N1 Air Pressure"},
  {0xCCA7C4FEFFEEF648ULL, "Nesso N1 Air Sensor"},
  //Add more: prepend "0x" and append "ULL" to the Chip ID from the banner
};

String getDeviceName() {
  uint64_t chipId = ESP.getEfuseMac();
  for (int i = 0; i < (int)(sizeof(deviceMappings)/sizeof(deviceMappings[0])); i++) {
    if (deviceMappings[i].chipId == chipId) return String(deviceMappings[i].name);
  }
  // Fallback: DEVICE_NAME + last 4 hex digits of chip ID
  return String(DEVICE_NAME) + " " + String((uint16_t)(chipId & 0xFFFF), HEX);
}

// ── I2C architecture (repairWire() removed) ──────────────────────────────────
// The ESP32-C6 has two I2C controllers and this sketch now uses both:
//   Wire  (HP I2C) : GPIO10/8 system bus — expanders/touch/IMU/PMIC.
//                    M5.In_I2C.release() makes M5Unified use Wire directly.
//   Wire1 (LP I2C) : GPIO6/7 (silicon-fixed) = the HAT connector's I2C pins,
//                    driving the ENV-III (QMP6988 + SHT30) exclusively.
// Each peripheral keeps its bus forever, so the old repairWire() pin-swap —
// the source of corrupted expander reads / phantom button reboots — is gone.
// Do NOT reintroduce Wire.end()/Wire.begin() calls in steady-state code.

// ── Temperature helpers ───────────────────────────────────────────────────────
float toDisplayTemp(float c) {
  return USE_FAHRENHEIT ? c * 9.0f / 5.0f + 32.0f : c;
}
const char* tempUnit() { return USE_FAHRENHEIT ? "F" : "C"; }

// ── Buzzer ────────────────────────────────────────────────────────────────────
void beepOnce()  { tone(BUZZER_PIN, BEEP_FREQ, BEEP_MS); }
void beepTwice() {
  beepOnce();
  delay(300);
  beepOnce();
}

// ── Display helpers ───────────────────────────────────────────────────────────
String formatPressure(uint16_t deciHpa) { return String(deciHpa / 10.0f, 1); }
String formatHumidity() {
  if (!envIIIActive || isnan(lastHumidityRH)) return "--";
  return String(lastHumidityRH, 1);
}

void drawLargeNumber(const String& val, const String& unit, uint16_t color) {
  M5.Display.fillScreen(TFT_BLACK);
  if (!lastReadValid) {
    M5.Display.setFont(&fonts::Font4);
    M5.Display.setTextColor(TFT_WHITE);
    const char* msg = "Waiting...";
    int32_t tw = M5.Display.textWidth(msg);
    M5.Display.setCursor((DISPLAY_W - tw) / 2, (DISPLAY_H - M5.Display.fontHeight()) / 2);
    M5.Display.print(msg);
    return;
  }
  M5.Display.setFont(&fonts::Font6);
  int32_t valW   = M5.Display.textWidth(val);
  int32_t valH   = M5.Display.fontHeight();
  M5.Display.setFont(&fonts::Font4);
  int32_t unitW  = unit.length() > 0 ? M5.Display.textWidth(unit) : 0;
  int32_t unitH  = M5.Display.fontHeight();
  int32_t gap    = unit.length() > 0 ? 4 : 0;
  int32_t startX = (DISPLAY_W - (valW + gap + unitW)) / 2;
  int32_t startY = (DISPLAY_H - valH) / 2;
  M5.Display.setFont(&fonts::Font6);
  M5.Display.setTextColor(color);
  M5.Display.setCursor(startX, startY);
  M5.Display.print(val);
  if (unit.length() > 0) {
    M5.Display.setFont(&fonts::Font4);
    M5.Display.setCursor(startX + valW + gap, startY + 6 + (valH - unitH) / 2);
    M5.Display.print(unit);
  }
}

void drawCycleHeader(uint8_t activePhase) {
  const int r = 5, y = 10, sp = 22, cx = DISPLAY_W / 2;
  const int xs[3] = { cx - sp, cx, cx + sp };
  const uint16_t cols[3] = { TFT_GREEN, TFT_ORANGE, TFT_CYAN };
  uint8_t active = activePhase % 3;
  M5.Display.fillRect(0, 0, DISPLAY_W, 22, TFT_BLACK);
  for (uint8_t i = 0; i < 3; i++) {
    M5.Display.fillCircle(xs[i], y, r, TFT_BLACK);
    if (i == active) M5.Display.fillCircle(xs[i], y, r, cols[i]);
    else { M5.Display.drawCircle(xs[i], y, r, cols[i]); M5.Display.drawCircle(xs[i], y, r-1, cols[i]); }
  }
}

void drawPressureScreen() {
  if (displayMode == 1) { drawLargeNumber(formatPressure(lastRaw), "hPa", TFT_GREEN); return; }
  if (displayMode == 2) { drawLargeNumber(String(lastDisplayTemp,1), tempUnit(), TFT_ORANGE); return; }
  if (displayMode == 3) { drawLargeNumber(formatHumidity(), "%RH",
    (!envIIIActive||isnan(lastHumidityRH))?TFT_YELLOW:TFT_CYAN); return; }
  if (displayMode == 4) {
    switch (altPhase % 3) {
      case 1: drawLargeNumber(String(lastDisplayTemp,1), tempUnit(), TFT_ORANGE); break;
      case 2: drawLargeNumber(formatHumidity(), "%RH",
        (!envIIIActive||isnan(lastHumidityRH))?TFT_YELLOW:TFT_CYAN); break;
      default: drawLargeNumber(formatPressure(lastRaw), "hPa", TFT_GREEN); break;
    }
    if (lastReadValid) drawCycleHeader(altPhase);
    return;
  }
  // Mode 0 — Normal layout
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.fillRect(0, 0, DISPLAY_W, 22, M5.Display.color565(0, 50, 100));
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.setCursor(4, 3);
  M5.Display.print("Air Pressure");
  String ver = "v" VERSION;
  int32_t vw = M5.Display.textWidth(ver);
  M5.Display.setCursor(DISPLAY_W - vw - 4, 3);
  M5.Display.print(ver);
  if (lastReadValid) {
    M5.Display.setFont(&fonts::Font4);
    bool showH = envIIIActive && !isnan(lastHumidityRH);
    int pY = showH ? 24 : 37, tY = showH ? 54 : 77;
    M5.Display.setTextColor(TFT_GREEN);
    String s = formatPressure(lastRaw) + " hPa";
    int32_t tw = M5.Display.textWidth(s);
    M5.Display.setCursor((DISPLAY_W-tw)/2, pY); M5.Display.print(s);
    M5.Display.setTextColor(TFT_ORANGE);
    s = String(lastDisplayTemp,1) + " " + tempUnit();
    tw = M5.Display.textWidth(s);
    M5.Display.setCursor((DISPLAY_W-tw)/2, tY); M5.Display.print(s);
    if (showH) {
      M5.Display.setTextColor(TFT_CYAN);
      s = formatHumidity() + " %RH";
      tw = M5.Display.textWidth(s);
      M5.Display.setCursor((DISPLAY_W-tw)/2, 84); M5.Display.print(s);
    }
  } else {
    M5.Display.setFont(&fonts::Font4);
    M5.Display.setTextColor(TFT_YELLOW);
    const char* msg = "Waiting for reading...";
    int32_t tw = M5.Display.textWidth(msg);
    M5.Display.setCursor((DISPLAY_W-tw)/2, 60); M5.Display.print(msg);
  }
  M5.Display.fillRect(0, 114, DISPLAY_W, 21, M5.Display.color565(20, 20, 20));
  M5.Display.setFont(&fonts::Font2);
  bool zbConn = Zigbee.connected();
  M5.Display.setTextColor(zbConn ? TFT_WHITE : TFT_RED);
  M5.Display.setCursor(4, 117);
  M5.Display.print(zbConn ? "Zigbee OK" : "No Zigbee");
  M5.Display.setTextColor(goodReadings > 0 ? M5.Display.color565(0,200,0) : M5.Display.color565(140,140,140));
  M5.Display.setCursor(155, 117);
  M5.Display.printf("G:%lu B:%lu", goodReadings, badReadings);
}

void drawStatusScreen(const char* l1, const char* l2="", const char* l3="", uint16_t color=TFT_WHITE) {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.fillRect(0, 0, DISPLAY_W, 22, M5.Display.color565(0,50,100));
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.setCursor(4, 3);
  M5.Display.printf("Air Pressure v%s", VERSION);
  const char* lines[] = {l1, l2, l3};
  int yPos[] = {35, 65, 95};
  for (int i = 0; i < 3; i++) {
    if (lines[i] && lines[i][0]) {
      M5.Display.setFont(&fonts::Font2);
      M5.Display.setTextColor(i==0 ? color : M5.Display.color565(180,180,180));
      int32_t tw = M5.Display.textWidth(lines[i]);
      M5.Display.setCursor((DISPLAY_W-tw)/2, yPos[i]);
      M5.Display.print(lines[i]);
    }
  }
  M5.Display.fillRect(0, 114, DISPLAY_W, 21, M5.Display.color565(20,20,20));
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.setCursor(4, 117);
  M5.Display.setTextColor(Zigbee.connected() ? M5.Display.color565(0,200,0) : M5.Display.color565(200,80,0));
  M5.Display.print(Zigbee.connected() ? "Zigbee OK" : "No Zigbee");
}

// ── Startup banner ────────────────────────────────────────────────────────────
// ── printVersion: centres text between ║ ║ borders ─────────────────────────
void printVersion(int lineLength, const char* prefix,
                  const char* printText, const char* suffix) {
  if (!prefix)    prefix    = "";
  if (!printText) printText = "";
  if (!suffix)    suffix    = "";
  int content  = strlen(prefix) + strlen(printText) + strlen(suffix);
  int padding  = lineLength - content;
  int lpad     = padding / 2;  if (lpad < 0) lpad = 0;
  int rpad     = padding - lpad; if (rpad < 0) rpad = 0;
  Serial.printf("\u2551%*s%s%s%s%*s\u2551\n", lpad,"", prefix,printText,suffix, rpad,"");
}

void printBanner() {
  const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char mon[4] = {__DATE__[0],__DATE__[1],__DATE__[2],0};
  int mm = (strstr(months,mon)-months)/3+1;
  int dd = atoi(__DATE__+4), yy = atoi(__DATE__+7);
  char compiled[20];
  snprintf(compiled,sizeof(compiled),"%04d-%02d-%02d_%c%c:%c%c",
           yy,mm,dd,__TIME__[0],__TIME__[1],__TIME__[3],__TIME__[4]);
  Serial.println();
  Serial.println("╔════════════════════════════════════════╗");
  printVersion(40, "Nesso N1 Air Pressure Sensor", "", "");
  printVersion(40, "HAT ENV-III (QMP6988+SHT30)", "", "");
  printVersion(40, "Arduino Nesso N1 board", "", "");
  printVersion(40, "Version ", VERSION, "");
  printVersion(40, "Compiled : ", compiled, "");
  printVersion(40, "Device : ", getDeviceName().c_str(), "");
  printVersion(40, "Chip ID : ", getChipIdString().c_str(), "");
  {
    int  batLevel  = max(0, (int)M5.Power.getBatteryLevel());
    int  batMv     = M5.Power.getBatteryVoltage();
    bool charging  = (M5.Power.isCharging() == m5::Power_Class::is_charging_t::is_charging);
    char batBuf[32];
    snprintf(batBuf, sizeof(batBuf), "%d%%  %dmV  %s",
             batLevel, batMv, charging ? "Charging" : "On battery");
    printVersion(40, "Battery : ", batBuf, "");
  }
  // Safety: zbModelString must be <=32 chars or setManufacturerAndModel() fails silently
  if (zbModelString.length() > 32) {
    Serial.printf("[WARN] zbModelString too long (%d chars, max 32) — truncating.\n",
                  (int)zbModelString.length());
    zbModelString = zbModelString.substring(0, 32);
  }
  Serial.println("╚════════════════════════════════════════╝\n");
}

// ── Touch support ────────────────────────────────────────────────────────────
// FT6336U touch controller lives on the system Wire bus (GPIO 10/8), where
// Wire now sits permanently — read it directly, no bus restore needed.
bool isScreenTouched() {
  Wire.beginTransmission(TOUCH_I2C_ADDR);
  Wire.write(0x02);  // TD_STATUS register
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)TOUCH_I2C_ADDR, (uint8_t)1) != 1) return false;
  uint8_t tc = Wire.read() & 0x0F;
  return (tc > 0 && tc <= 2);
}

void drawDeviceInfoScreen() {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.fillRect(0, 0, DISPLAY_W, 22, M5.Display.color565(0, 80, 60));
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_WHITE);
  const char* hdr = "Device Info";
  int32_t hw = M5.Display.textWidth(hdr);
  M5.Display.setCursor((DISPLAY_W - hw) / 2, 3);
  M5.Display.print(hdr);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(M5.Display.color565(150, 150, 255));
  String devName = getDeviceName();
  int32_t tw = M5.Display.textWidth(devName.c_str());
  M5.Display.setCursor((DISPLAY_W - tw) / 2, 32);
  M5.Display.print(devName);
  M5.Display.setTextColor(TFT_CYAN);
  String chipId = getChipIdString();
  tw = M5.Display.textWidth(chipId.c_str());
  M5.Display.setCursor((DISPLAY_W - tw) / 2, 60);
  M5.Display.print(chipId);
  // Row 3: version + battery on one line — "v. 2.6.0 N1 / batt. 87%"
  M5.Display.setTextColor(TFT_YELLOW);
  {
    int batLvl = max(0, (int)M5.Power.getBatteryLevel());
    bool chrg  = (M5.Power.isCharging() == m5::Power_Class::is_charging_t::is_charging);
    String row3 = String("v. ") + VERSION + " / batt. " + String(batLvl) + "%" + (chrg ? "+" : "");
    tw = M5.Display.textWidth(row3.c_str());
    // Scale down if too wide for display
    if (tw > DISPLAY_W - 8) {
      M5.Display.setFont(&fonts::Font2);
      tw = M5.Display.textWidth(row3.c_str());
    }
    M5.Display.setCursor((DISPLAY_W - tw) / 2, 88);
    M5.Display.print(row3);
  }
  M5.Display.fillRect(0, 114, DISPLAY_W, 21, M5.Display.color565(20, 20, 20));
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(M5.Display.color565(160, 160, 160));
  const char* hint = "Tap to return";
  tw = M5.Display.textWidth(hint);
  M5.Display.setCursor((DISPLAY_W - tw) / 2, 117);
  M5.Display.print(hint);
}

// Hold >=TOUCH_HOLD_MS: show Device Info overlay (beep twice)
// Tap while overlay shown: dismiss and return to pressure screen (beep once)
void checkTouchToggle() {
  static ulong lastPoll    = 0;
  static ulong lastAction  = 0;
  static ulong touchStart  = 0;
  static bool  wasTouched  = false;
  static bool  holdFired   = false;
  ulong now = millis();
  if (now - lastPoll < 75) return;
  lastPoll = now;
  bool touched = isScreenTouched();
  if (touched && !wasTouched)  { touchStart = now; holdFired = false; }
  if (touched && !holdFired && (now - touchStart >= TOUCH_HOLD_MS)) {
    holdFired = true; lastAction = now;
    displayingDeviceInfo = true;
    beepTwice();
    Serial.println("Touch hold — showing Device Info");
    drawDeviceInfoScreen();
  }
  if (!touched && wasTouched && !holdFired && (now - lastAction >= 800)) {
    lastAction = now;
    if (displayingDeviceInfo) {
      displayingDeviceInfo = false;
      beepOnce();
      Serial.println("Device Info dismissed");
      drawPressureScreen();
    }
  }
  wasTouched = touched;
}

// ── Zigbee connection tracker ─────────────────────────────────────────────────
bool updateZigbeeStatus() {
  static bool lastConnected = false;
  bool conn = Zigbee.connected();
  if (conn && !lastConnected)
    Serial.println("\n*** CONNECTED TO ZIGBEE NETWORK! ***\n");
  lastConnected = conn;
  return conn;
}

void checkZigbeeWatchdog() {
  if (!Zigbee.connected()) {
    if (zigbeeDisconnectedSince == 0) {
      zigbeeDisconnectedSince = millis();
      Serial.println("[Zigbee] Lost connection — watchdog started...");
    } else if (millis() - zigbeeDisconnectedSince > ZIGBEE_RECONNECT_MS) {
      Serial.println("[Zigbee] Disconnected too long — rebooting...");
      delay(500);
      ESP.restart();
    }
  } else {
    zigbeeDisconnectedSince = 0;
  }
}

// ── Sensor read + Zigbee report ───────────────────────────────────────────────
void handlePressureMeasurement(bool isConnected) {
  ulong now  = millis();
  if (now - lastReadMs < SENSOR_READ_MS) return;
  lastReadMs = now;

  bool  qmpOK    = qmp.update();   // ENV-III on Wire1 (LP I2C) — no bus prep needed
  float tempC    = qmp.cTemp;
  float humidity = NAN;
  bool  shtOK    = false;

  if (envIIIActive) {
    if (sht3x.update()) {
      tempC    = sht3x.cTemp;
      humidity = sht3x.humidity;
      shtOK    = !isnan(humidity) && humidity >= 0.0f && humidity <= 100.0f;
    } else {
      sht30BadReads++;
      Serial.printf("SHT30 update failed; using QMP6988 temp (bad reads: %lu)\n", sht30BadReads);
    }
  }

  if (qmpOK && qmp.pressure > 30000.0f && qmp.pressure < 120000.0f) {
    goodReadings++;
    // Apply offsets — display and Zigbee both use corrected values
    float corrTempC     = tempC + offsetTempF / 1.8f;
    float corrHumidity  = shtOK ? constrain(humidity + offsetHumidRH, 0.0f, 100.0f) : NAN;
    float corrPressHpa  = (qmp.pressure / 100.0f) + offsetPressHpa;
    float corrPressPa   = corrPressHpa * 100.0f;
    uint16_t corrRawEnc = (uint16_t)constrain(round(corrPressPa / 10.0f),
                          (float)PRESSURE_ENCODED_MIN, (float)PRESSURE_ENCODED_MAX);
    lastRaw             = corrRawEnc;
    lastDisplayTemp     = toDisplayTemp(corrTempC);
    lastHumidityRH      = shtOK ? corrHumidity : (envIIIActive ? lastHumidityRH : NAN);
    lastReadValid       = true;
    newReadingAvailable = true;

    if (!DEEP_DEBUG)  { // Periodic data line — suppressed in testing mode
      if (isConnected) {
        // EP10 zbPressure: Basic cluster only (firmware version). No illuminance data sent.
        zbRaw.setIlluminance(corrRawEnc);
        zbTemp.setTemperature(corrTempC);
        if (envIIIActive && shtOK) zbTemp.setHumidity(corrHumidity);
        float sht_f = shtOK ? sht3x.cTemp * 9.0f/5.0f + 32.0f : NAN; // NaN if SHT30 failed
        float qmp_f = qmp.cTemp * 9.0f/5.0f + 32.0f;
        if (envIIIActive) {
          int batLvl = max(0, (int)M5.Power.getBatteryLevel());
          bool chrg  = (M5.Power.isCharging() == m5::Power_Class::is_charging_t::is_charging);
          if (shtOK) {
            Serial.printf("Pressure: %.1f hPa | SHT Temperature: %.1f °%s | QMP Temperature: %.1f °%s | Diff: %+.1f °%s | Humidity: %.1f %%RH | Battery: %d%%%s | Reported Good: %lu\n",
                          corrPressHpa, sht_f, tempUnit(), qmp_f, tempUnit(), qmp_f-sht_f, tempUnit(),
                          corrHumidity, batLvl, chrg ? "+" : "", goodReadings);
          } else {
            Serial.printf("Pressure: %.1f hPa | QMP Temperature: %.1f °%s (SHT30 fail) | Battery: %d%%%s | Good: %lu\n",
                          corrPressHpa, qmp_f, tempUnit(), batLvl, chrg ? "+" : "", goodReadings);
          }
        } else {
          Serial.printf("Pressure: %.1f hPa | Temperature: %.1f °%s | Reported Good:%lu\n",
                        corrPressHpa, lastDisplayTemp, tempUnit(), goodReadings);
        }
      } else {
        Serial.printf("Pressure: %.1f hPa | Temperature: %.1f °%s | Not connected Good:%lu\n",
                      corrPressHpa, lastDisplayTemp, tempUnit(), goodReadings);
      }
    }  //end if (!DEEP_DEBUG)
  } else {
    badReadings++;
    if (!DEEP_DEBUG) { // Periodic data line — suppressed in testing mode
      Serial.printf("Bad read (Pressure = %.1f) Good:%lu Bad:%lu\n", qmp.pressure, goodReadings, badReadings);
    }  //end if (!DEEP_DEBUG)
  }
}

// ── Button handling ───────────────────────────────────────────────────────────
// Buttons are on the PI4IOE I2C expander — digitalRead() does NOT work.
// Use M5.update() + M5.BtnA/BtnB. M5.update() reads the expander through Wire
// (GPIO10/8), which Wire owns permanently — no bus repair needed or allowed.

//── Raw PI4IOE5V6408 access — hardware ground truth for button confirmation ──
//  Both Nesso N1 buttons live on the PI4IOE5V6408 expander at 0x43 (register
//  0x0F = Input Status), active low — mapping proven by v2.12.6 field capture
//  (2026-06-11 11:06): Front/BtnA = bit0 (idle 0x03 → 0x02 pressed),
//  Side/BtnB = bit1 (idle 0x03 → 0x01 pressed). The 0x44 expander never moves.
//
//  PHANTOM MECHANISM (captured 2026-06-11 11:09:48): the I2C bus periodically
//  faults for hundreds of ms (~430ms observed; almost certainly the C6
//  802.15.4 radio colliding with I2C — the same documented platform bug this
//  sketch already works around during commissioning). During the outage, ALL
//  expander reads fail, and M5Unified latches a false "BtnA pressed" state.
//  Pure M5Unified-state confirmation can therefore never catch these.
//
//  CONFIRMATION RULE: a short press is accepted only if the button's own bit
//  reads LOW (physically pressed) on at least 3 of 4 direct hardware reads.
//  Failed I2C reads count as no evidence — a faulted bus can never trigger
//  an action. This is immune to both latched library state and garbage reads.
#define EXP_ADDR_BTN     0x43
#define EXP_ADDR_AUX     0x44      //No buttons here (logged at baseline only)
#define EXP_REG_IN       0x0F      //PI4IOE5V6408 Input Status register
#define BTN_FRONT_MASK   0x01      //BtnA: 0x43 bit0, active low
#define BTN_SIDE_MASK    0x02      //BtnB: 0x43 bit1, active low

int readExpanderRaw(uint8_t addr) {        //Returns 0..255, or -1 on I2C error
  Wire.beginTransmission(addr);
  Wire.write(EXP_REG_IN);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)addr, 1) != 1) return -1;
  return Wire.read();
}

void captureButtonBaseline() {             //Log idle state + sanity-check bit mapping
  int a = readExpanderRaw(EXP_ADDR_BTN);
  int b = readExpanderRaw(EXP_ADDR_AUX);
  if (DEEP_DEBUG)
    Serial.printf("[Button] Expander idle: 0x43=0x%02X 0x44=0x%02X (expect 0x43 bits 0+1 high)\n", a, b);
  if (a >= 0 && ((a & (BTN_FRONT_MASK | BTN_SIDE_MASK)) != (BTN_FRONT_MASK | BTN_SIDE_MASK)))
    Serial.println("[Button] WARNING: button bits NOT high at idle — bit mapping may differ on this unit; short presses may be rejected!");
}

//Glitch guard v4 — per-bit hardware-truth confirmation (see block comment above).
bool confirmPressed(m5::Button_Class &btn, const char* name, uint8_t btnMask) {
  int hwHits = 0, readErrs = 0;
  for (int i = 1; i <= 4; i++) {
    delay(30);
    M5.update();
    int a = readExpanderRaw(EXP_ADDR_BTN);
    bool m5state = btn.isPressed();
    if (a < 0) readErrs++;
    else if (((uint8_t)a & btnMask) == 0) hwHits++;     //Active low: bit low = physically pressed
    if (DEEP_DEBUG)
      Serial.printf("[Button] %s confirm %d/4: M5:%d  0x43:0x%02X  hw:%s\n",
                    name, i, (int)m5state, a,
                    (a < 0) ? "READ-ERR" : ((((uint8_t)a & btnMask) == 0) ? "pressed" : "idle"));
    if (!m5state) {
      if (DEEP_DEBUG)
        Serial.printf("\n[Button] Phantom %s press REJECTED (M5 state released at re-poll %d/4)\n", name, i);
      return false;
    }
  }
  if (hwHits >= 3) return true;
  if (DEEP_DEBUG) {
    if (readErrs == 4)
      Serial.printf("\n[Button] Phantom %s press REJECTED — I2C bus fault during confirmation (all 4 expander reads failed); M5Unified latched a false pressed state during the outage\n", name);
    else
      Serial.printf("\n[Button] Phantom %s press REJECTED — button bit not asserted in hardware (hw pressed %d/4, read errors %d/4)\n", name, hwHits, readErrs);
  }
  return false;
}

//Long-press gate — hardware truth for destructive long-press actions.
//pressedFor() trusts M5Unified's latched state. Field data (v2.12.7,
//2026-06-11 13:33-17:43): five I2C bus outages of 740ms+ during which
//M5Unified held a false "BtnA pressed" the whole time. An outage lasting
//longer than the hold threshold would fire the UNGUARDED long-press paths —
//WiFi/OTA mode, or worse, FACTORY RESET (unpairing the device). So every
//long-press action now also requires the button's bit to read LOW on >=2 of
//3 direct hardware reads. A genuinely held button passes instantly; a dead
//bus cannot. Rejection logging is throttled — during a long outage this gate
//is re-tested every loop, and one line per 2s is plenty.
bool confirmHeld(const char* name, uint8_t btnMask) {
  int hwHits = 0;
  for (int i = 0; i < 3; i++) {
    int a = readExpanderRaw(EXP_ADDR_BTN);
    if (a >= 0 && (((uint8_t)a & btnMask) == 0)) hwHits++;   //Active low
    delay(10);
  }
  if (hwHits >= 2) return true;
  static ulong lastRejectLog = 0;
  if (DEEP_DEBUG && millis() - lastRejectLog > 2000) {
    lastRejectLog = millis();
    Serial.printf("\n[Button] Phantom %s LONG press REJECTED — button bit not asserted in hardware (hw pressed %d/3)\n", name, hwHits);
  }
  return false;
}

// ── Reboot helpers (v2.6.11 refactor) ─────────────────────────────────────────
// Consolidates the wifiRequested-flag + restart sequence previously inlined at
// eight call sites (incl. the Hubitat EP12 lambda). delayMs gives web responses / serial output / status
// screens time to flush before the restart. Both helpers also zero the
// wifiRetries counter, fixing a pre-existing wart where a stale retry count
// could carry into a later WiFi session and cause a premature give-up.
// NOT used by the factory-reset paths (their esp_zb_* call sequence between
// flag write and restart doesn't fit) or the WiFi-retry path (which preserves
// a specific wifiRetries value).
void doRebootToZigbee(uint32_t delayMs) {
  preferences.begin("radio-mode", false);
  preferences.putBool("wifiRequested", false);   //Normal Zigbee mode on next boot
  preferences.putInt("wifiRetries", 0);
  preferences.end();
  delay(delayMs);
  ESP.restart();
}

void doRebootToWiFi(uint32_t delayMs) {
  preferences.begin("radio-mode", false);
  preferences.putBool("wifiRequested", true);    //runWiFiOnlyMode() on next boot
  preferences.putInt("wifiRetries", 0);          //Fresh session: full retry budget
  preferences.end();
  delay(delayMs);
  ESP.restart();
}

void checkButtons() {
  M5.update();

  // Front Button (BtnA) — short press: cycle mode; long press: WiFi/OTA mode
  if (M5.BtnA.pressedFor(BUTTON_HOLD_MS) && confirmHeld("Front", BTN_FRONT_MASK)) {
    beepTwice();
    Serial.println("Front Button long press — entering WiFi/OTA mode...");
    drawStatusScreen("Entering WiFi mode...", "Starting web server", "& OTA upload", TFT_CYAN);
    doRebootToWiFi(500); 
    return;
  }
  if (M5.BtnA.wasPressed() && !M5.BtnA.pressedFor(BUTTON_HOLD_MS)) {
    if (!confirmPressed(M5.BtnA, "Front", BTN_FRONT_MASK)) return;  // I2C glitch — ignore
    beepOnce();
    displayMode = (displayMode + 1) % 5;
    if (displayMode == 4) { altPhase = 0; lastAltSwitch = 0; }
    Serial.printf("Front Button — display mode → %d\n", displayMode);
    drawPressureScreen();
  }

  if (M5.BtnB.pressedFor(BUTTON_HOLD_MS) && confirmHeld("Side", BTN_SIDE_MASK)) {
    beepTwice();
    Serial.println("Side Button long press — factory reset...");
    drawStatusScreen("Factory Reset", "Erasing Zigbee NVS...", "Will reboot", TFT_RED);
    // Disconnect from Zigbee first — esp_zb_factory_reset() can hang
    // indefinitely if called while actively connected to the network.
    esp_zb_bdb_reset_via_local_action();
    delay(200);
    esp_zb_factory_reset();
    delay(1000); ESP.restart();
    return;  // esp_zb_factory_reset() should reboot; belt-and-suspenders
  }
  // Guard 1: wasPressed() returns true for long presses too — only act on short press
  // Guard 2: confirm with a re-poll — do NOT reboot on a single (possibly glitched) read
  if (M5.BtnB.wasPressed() && !M5.BtnB.pressedFor(BUTTON_HOLD_MS)) {
    if (!confirmPressed(M5.BtnB, "Side", BTN_SIDE_MASK)) return;   // I2C glitch — ignore
    beepOnce();
    Serial.println("Side Button — rebooting...");
    drawStatusScreen("Rebooting...", "", "", TFT_CYAN);
    doRebootToZigbee(500);
  }
}

// ── WiFi / web server mode ────────────────────────────────────────────────────
// Entered via: Front Button long press or Hubitat EP12 On command.
// Zigbee is NOT started in this mode. WiFi connects, web server runs until reboot.
// Credentials from secrets.h. Offsets saved to NVS and applied immediately on reboot.

WebServer webServer(80);

String buildPage() {
  String ip = WiFi.localIP().toString();

  // Refresh a corrected P/T/H reading for the page when possible.
  // ENV-III is on its own Wire1 (LP I2C) bus — read directly.
  if (qmp.update() && qmp.pressure > 30000.0f) {
    bool  shtOK = envIIIActive && sht3x.update();
    float tempC = shtOK ? sht3x.cTemp    : qmp.cTemp;
    float hum   = shtOK ? sht3x.humidity : NAN;
    lastRaw         = (uint16_t)round(((qmp.pressure / 100.0f) + offsetPressHpa) * 10.0f);
    lastDisplayTemp = toDisplayTemp(tempC + offsetTempF / 1.8f);
    lastHumidityRH  = isnan(hum) ? NAN : constrain(hum + offsetHumidRH, 0.0f, 100.0f);
    lastReadValid   = true;
  }

  String pressureStr = lastReadValid ? (String(lastRaw / 10.0f, 1) + " hPa") : "--";
  String tempStr     = lastReadValid ? (String(lastDisplayTemp, 1) + " &deg;" + String(tempUnit())) : "--";
  String humidStr    = (lastReadValid && envIIIActive && !isnan(lastHumidityRH)) ?
                         (String(lastHumidityRH, 1) + " %RH") : "--";

  int rssi = WiFi.RSSI();
  String rssiColor =
    rssi >= -70 ? "#2a7a2a" :   // Green — Good/Excellent
    rssi >= -80 ? "#b35c00" :   // Amber — Fair
                  "#cc2200";    // Red   — Poor

  int  batLvl = max(0, (int)M5.Power.getBatteryLevel());
  int  batMv  = M5.Power.getBatteryVoltage();
  bool chrg   = (M5.Power.isCharging() == m5::Power_Class::is_charging_t::is_charging);
  String batStr = String(batLvl) + "% (" + String(batMv) + " mV) " +
                  (chrg ? "&#x26A1; Charging" : "On battery");

  String pg = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  pg += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  pg += "<title>Nesso N1 ENV III Sensor</title>";
  pg += "<style>";
  pg += "body{font-family:sans-serif;max-width:640px;margin:2em auto;padding:0 1em;}";
  pg += "table{border-collapse:collapse;width:100%;}";
  pg += "td{padding:4px 8px;border-bottom:1px solid #eee;}";
  pg += "td:first-child{color:#666;width:40%;}";
  pg += "h2{border-bottom:2px solid #333;padding-bottom:.3em;}";
  pg += ".btn{display:inline-flex;align-items:center;margin:.3em .2em;padding:.5em 1em;background:#0066cc;";
  pg += "color:#fff;text-decoration:none;border:none;border-radius:4px;cursor:pointer;font-size:1em;line-height:1;white-space:nowrap;}";
  pg += ".btn-red{background:#cc2200;}";
  pg += "input[type=number]{width:7em;padding:.35em;border:1px solid #ccc;border-radius:4px;font-size:1em;}";
  pg += ".hint{color:#777;font-size:.88em;line-height:1.35;}";
  pg += ".banner{padding:.6em 1em;border-radius:4px;margin:1em 0;font-weight:bold;}";
  pg += ".banner-err{background:#ffeaea;color:#cc2200;}";
  pg += ".banner-warn{background:#fff3cd;color:#856404;}";
  pg += "</style></head><body>";

  pg += "<h2>&#127777; Environmental Sensor " VERSION "</h2>";

  pg += "<h3>Live Readings</h3><table>";
  pg += "<tr><td>Pressure</td><td>" + pressureStr + "</td></tr>";
  pg += "<tr><td>Temperature</td><td>" + tempStr + "</td></tr>";
  pg += "<tr><td>Humidity</td><td>" + humidStr + "</td></tr>";
  pg += "</table>";

  pg += "<h3>Device Status</h3><table>";
  pg += "<tr><td>Device Name</td><td>" + getDeviceName() + "</td></tr>";
  pg += "<tr><td>Mode</td><td><b>WiFi / OTA</b> (Zigbee OFF)</td></tr>";
  pg += "<tr><td>IP Address</td><td>" + ip + "</td></tr>";
  pg += "<tr><td>WiFi RSSI</td><td style='color:" + rssiColor + ";font-weight:bold;'>" +
        String(rssi) + " dBm</td></tr>";
  pg += "<tr><td>WiFi Channel</td><td>" + String(WiFi.channel()) + "</td></tr>";
  pg += "<tr><td>WiFi MAC</td><td>" + WiFi.macAddress() + "</td></tr>";
  pg += "</table>";

  if (rssi < -80) {
    pg += "<div class='banner banner-err'>&#10060; Weak signal (" + String(rssi) +
          " dBm) &mdash; OTA upload will very likely fail. Move the device closer to the access point before uploading.</div>";
  } else if (rssi < -70) {
    pg += "<div class='banner banner-warn'>&#9888; Fair signal (" + String(rssi) +
          " dBm) &mdash; OTA upload may be unreliable. If the upload fails, try again or move closer to the access point.</div>";
  }

  pg += "<h3>Device Info</h3><table>";
  pg += "<tr><td>Chip ID</td><td>" + getChipIdString() + "</td></tr>";
  pg += "<tr><td>Version</td><td>v" VERSION "</td></tr>";
  pg += "<tr><td>Sensor Mode</td><td>" +
        String(envIIIActive ? "ENV-III (P+T+H)" : "QMP6988 only (P+T)") + "</td></tr>";
  pg += "<tr><td>Battery</td><td>" + batStr + "</td></tr>";
  pg += "</table>";

  pg += "<h3>Sensor Offsets</h3>";
  pg += "<p class='hint'>Offsets are saved in NVS and applied to both the display and Zigbee reports.</p>";
  pg += "<form method='POST' action='/offsets'><table>";
  pg += "<tr><td>Temp Offset (&deg;" + String(tempUnit()) + ")</td>";
  pg += "<td><input type='number' name='toff' step='0.1' value='" + String(offsetTempF, 1) + "'></td></tr>";
  pg += "<tr><td>Humidity Offset (%RH)</td>";
  pg += "<td><input type='number' name='hoff' step='0.1' value='" + String(offsetHumidRH, 1) + "'></td></tr>";
  pg += "<tr><td>Pressure Offset (hPa)</td>";
  pg += "<td><input type='number' name='poff' step='0.1' value='" + String(offsetPressHpa, 1) + "'></td></tr>";
  pg += "</table><button class='btn' type='submit'>&#128190; Save Offsets</button></form>";

  pg += "<h3>Actions</h3>";
  pg += "<a class='btn' href='/update'>&#8593; Upload OTA Firmware</a>";
  pg += "<a class='btn btn-red' href='/reboot' onclick=\"return confirm('Return to Zigbee mode now?')\">&#8634; Return to Zigbee Mode</a>";
  pg += "<p class='hint'>Returning to Zigbee mode turns WiFi off.</p>";
  pg += "</body></html>";
  return pg;
}

void startWiFiMode() {
  Serial.println("\n*** WIFI / OTA MODE ***");
  Serial.println("Current offsets (effective on return to Zigbee):");
  Serial.printf("  Temperature : %+.1f %s\n", offsetTempF, tempUnit());
  Serial.printf("  Humidity    : %+.1f %%RH\n", offsetHumidRH);
  Serial.printf("  Pressure    : %+.1f hPa\n", offsetPressHpa);
  drawStatusScreen("WiFi Mode", "Connecting...", WIFI_SSID, TFT_CYAN);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  // Retry WiFi up to 3 times before giving up and returning to Zigbee mode
  preferences.begin("radio-mode", true);
  int wifiRetries = preferences.getInt("wifiRetries", 0);
  preferences.end();

  Serial.printf("Connecting to WiFi (%s)...\n", WIFI_SSID);
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 60) {
    delay(500); Serial.print("."); attempts++;
  }

  if (WiFi.status() != WL_CONNECTED) {
    wifiRetries++;
    if (wifiRetries < 3) {
      Serial.printf("\nERROR: WiFi failed. Retry %d of 3 — rebooting in 5s...\n", wifiRetries);
      drawStatusScreen("WiFi Failed", ("Retry " + String(wifiRetries) + " of 3").c_str(), "Rebooting...", TFT_RED);
      preferences.begin("radio-mode", false);
      preferences.putBool("wifiRequested", true);  // Keep flag — retry on next boot
      preferences.putInt("wifiRetries", wifiRetries);
      preferences.end();
      delay(5000);
      ESP.restart();
    } else {
      Serial.printf("\nERROR: WiFi failed after %d attempts — returning to Zigbee mode.\n", wifiRetries);
      drawStatusScreen("WiFi Failed", "Returning to Zigbee", "Rebooting...", TFT_RED);
      doRebootToZigbee(3000);  // Give up: clears wifiRequested + wifiRetries
    }
  }
  // Connected — clear retry counter
  preferences.begin("radio-mode", false);
  preferences.putInt("wifiRetries", 0);
  preferences.end();

  String ip = WiFi.localIP().toString();
  WiFi.setSleep(false);  // Must be disabled — sleep drops TCP packets mid-OTA upload
  uint64_t chipID = ESP.getEfuseMac();
  Serial.println("\n*** WiFi Connected Successfully! ***");
  Serial.printf("\tIP address   : %s\n", ip.c_str());
  Serial.printf("\tGateway      : %s\n", WiFi.gatewayIP().toString().c_str());
  Serial.printf("\tSubnet       : %s\n", WiFi.subnetMask().toString().c_str());
  Serial.printf("\tDevice ID    : %s\n", getChipIdString().c_str());
  Serial.printf("\tZigbee MAC   : %02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X\n",
    (uint8_t)(chipID>>0),(uint8_t)(chipID>>8),(uint8_t)(chipID>>16),(uint8_t)(chipID>>24),
    (uint8_t)(chipID>>32),(uint8_t)(chipID>>40),(uint8_t)(chipID>>48),(uint8_t)(chipID>>56));
  Serial.printf("\tWiFi MAC     : %s\n", WiFi.macAddress().c_str());
  Serial.printf("\tWiFi DNS     : %s\n", WiFi.dnsIP().toString().c_str());
  Serial.printf("\tWiFi RSSI    : %d dBm\n", WiFi.RSSI());
  Serial.printf("\tWiFi Channel : %d\n", WiFi.channel());
  Serial.printf("\tControl panel: http://%s/\n", ip.c_str());
  Serial.println();
  drawStatusScreen("WiFi Connected", ip.c_str(), ("http://" + ip).c_str(), TFT_GREEN);

  // Take one sensor reading so the web page shows live data (ENV-III on Wire1)
  if (qmp.update() && qmp.pressure > 30000.0f) {
    bool  shtOK = envIIIActive && sht3x.update();
    float tempC = shtOK ? sht3x.cTemp    : qmp.cTemp;
    float hum   = shtOK ? sht3x.humidity : NAN;
    lastRaw         = (uint16_t)round(((qmp.pressure/100.0f) + offsetPressHpa) * 10.0f);
    lastDisplayTemp = toDisplayTemp(tempC + offsetTempF/1.8f);
    lastHumidityRH  = isnan(hum) ? NAN : constrain(hum + offsetHumidRH, 0.0f, 100.0f);
    lastReadValid   = true;
  }

  // Web server routes
  webServer.on("/", HTTP_GET, []() {
    webServer.send(200, "text/html", buildPage());
  });

  webServer.on("/offsets", HTTP_POST, []() {
    if (webServer.hasArg("toff")) offsetTempF    = webServer.arg("toff").toFloat();
    if (webServer.hasArg("hoff")) offsetHumidRH  = webServer.arg("hoff").toFloat();
    if (webServer.hasArg("poff")) offsetPressHpa = webServer.arg("poff").toFloat();
    saveOffsets();
    Serial.printf("[Web] Offsets saved: T:%+.1f F  H:%+.1f %%RH  P:%+.1f hPa\n",
                  offsetTempF, offsetHumidRH, offsetPressHpa);
    String redirect = "<html><head><meta charset='utf-8'><meta http-equiv='refresh' content='1;url=/'>"
                      "<style>body{font-family:sans-serif;max-width:640px;margin:2em auto;padding:0 1em;}"
                      ".box{padding:1em;border:1px solid #ddd;border-radius:4px;}</style>"
                      "</head><body><div class='box'><h3>Offsets saved</h3>"
                      "<p>Returning to the control page...</p></div></body></html>";
    webServer.send(200, "text/html", redirect);
  });

  webServer.on("/offsets", HTTP_GET, []() {
    webServer.sendHeader("Location", "/");
    webServer.send(303, "text/plain", "Redirecting to control page...");
  });

  webServer.on("/reboot", HTTP_GET, []() {
    webServer.send(200, "text/html",
      "<html><head><meta charset='utf-8'><meta http-equiv='refresh' content='3;url=/'>"
      "<style>body{font-family:sans-serif;max-width:640px;margin:2em auto;padding:0 1em;}"
      ".box{padding:1em;border:1px solid #ddd;border-radius:4px;}</style>"
      "</head><body><div class='box'><h3>Rebooting to Zigbee mode...</h3>"
      "<p>WiFi will be off after restart.</p></div></body></html>");
    Serial.println("[Web] Rebooting to Zigbee. Saved offsets:");
    Serial.printf("  Temperature : %+.1f %s\n", offsetTempF, tempUnit());
    Serial.printf("  Humidity    : %+.1f %%RH\n", offsetHumidRH);
    Serial.printf("  Pressure    : %+.1f hPa\n", offsetPressHpa);
    doRebootToZigbee(1000);
  });

  ElegantOTA.begin(&webServer, "", OTA_PASSWORD);
  ElegantOTA.onStart([]() { Serial.println("[OTA] Upload started"); });
  ElegantOTA.onEnd([](bool success) {
    Serial.printf("[OTA] Upload %s\n", success ? "OK — rebooting to Zigbee" : "FAILED — will retry");
    if (success) {
      // Successful upload: clear flag so reboot returns to Zigbee mode
      preferences.begin("radio-mode", false);
      preferences.putBool("wifiRequested", false);
      preferences.end();
    }
    // On failure: flag stays set, ElegantOTA auto-reboots, next boot retries WiFi
  });

  webServer.begin();
  Serial.println("[Web] Server started at http://" + ip);

  // Display IP on screen
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.fillRect(0, 0, DISPLAY_W, 22, M5.Display.color565(0, 80, 60));
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_WHITE);
  M5.Display.setCursor(4, 3);
  M5.Display.print("WiFi Mode — " VERSION);
  M5.Display.setFont(&fonts::Font4);
  M5.Display.setTextColor(TFT_CYAN);
  int32_t tw = M5.Display.textWidth(ip);
  M5.Display.setCursor((DISPLAY_W - tw) / 2, 35);
  M5.Display.print(ip);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(M5.Display.color565(180,180,180));
  String hint = "http://" + ip;
  tw = M5.Display.textWidth(hint);
  M5.Display.setCursor((DISPLAY_W - tw) / 2, 75);
  M5.Display.print(hint);
  M5.Display.setTextColor(M5.Display.color565(160,160,160));
  M5.Display.setCursor(4, 117);
  M5.Display.print("Front btn = reboot to Zigbee");

  // WiFi mode loop — handles web requests until reboot or timeout
  const ulong WIFI_TIMEOUT_MS = 15UL * 60UL * 1000UL;  // 15 minutes
  ulong modeStart = millis();
  static ulong lastMinutePrint = 0;

  while (true) {
    webServer.handleClient();
    ElegantOTA.loop();

    // Print remaining time every minute
    if (millis() - lastMinutePrint >= 60000) {
      lastMinutePrint = millis();
      ulong remaining = (WIFI_TIMEOUT_MS - min(millis() - modeStart, WIFI_TIMEOUT_MS)) / 60000;
      Serial.printf("[WiFi] Session timeout in %lu min. Front Button or /reboot to exit.\n", remaining);
    }

    // Session timeout — reboot to Zigbee automatically
    if (millis() - modeStart >= WIFI_TIMEOUT_MS) {
      Serial.println("[WiFi] Session timeout — rebooting to Zigbee mode.");
      drawStatusScreen("WiFi Timeout", "Returning to Zigbee", "Rebooting...", TFT_YELLOW);
      doRebootToZigbee(2000);
    }

    //── Button handling in WiFi mode ──────────────────────────────────────
    // M5.update() reads the PI4IOE expander through Wire (GPIO10/8, permanent).
    M5.update();

    // Side Button short press → reboot to Zigbee (confirmed — ignore I2C glitches)
    if (M5.BtnB.wasPressed() && !M5.BtnB.pressedFor(BUTTON_HOLD_MS)
        && confirmPressed(M5.BtnB, "Side(WiFi)", BTN_SIDE_MASK)) {
      beepOnce();
      Serial.println("[WiFi] Side Button — rebooting to Zigbee. Saved offsets:");
      Serial.printf("  Temperature : %+.1f %s\n", offsetTempF, tempUnit());
      Serial.printf("  Humidity    : %+.1f %%RH\n", offsetHumidRH);
      Serial.printf("  Pressure    : %+.1f hPa\n", offsetPressHpa);
      doRebootToZigbee(500);
    }

    // Side Button long press → factory reset
    if (M5.BtnB.pressedFor(BUTTON_HOLD_MS) && confirmHeld("Side(WiFi)", BTN_SIDE_MASK)) {
      beepTwice();
      Serial.println("[WiFi] Side Button long press — factory reset...");
      drawStatusScreen("FACTORY RESET", "Resetting Zigbee...", "Restarting.", TFT_RED);
      preferences.begin("radio-mode", false);
      preferences.putBool("wifiRequested", false);
      preferences.end();
      delay(1000);
      esp_zb_bdb_reset_via_local_action();
      delay(200);
      esp_zb_factory_reset();
      delay(1000); ESP.restart();
      return;
    }

    // Front Button long press → reboot to Zigbee
    if (M5.BtnA.pressedFor(BUTTON_HOLD_MS) && confirmHeld("Front(WiFi)", BTN_FRONT_MASK)) {
      beepTwice();
      Serial.println("[WiFi] Front Button long press — rebooting to Zigbee. Saved offsets:");
      Serial.printf("  Temperature : %+.1f %s\n", offsetTempF, tempUnit());
      Serial.printf("  Humidity    : %+.1f %%RH\n", offsetHumidRH);
      Serial.printf("  Pressure    : %+.1f hPa\n", offsetPressHpa);
      doRebootToZigbee(500);
    }

    delay(2);
  }
}

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  { ulong _t = millis(); while (!Serial && millis() - _t < 2000) delay(10); }
  delay(500);

  auto cfg = M5.config();
  M5.begin(cfg);

  //── Two-bus I2C setup (CRITICAL — phantom button fix) ────────────────────
  //  Release M5Unified's raw In_I2C driver so ALL its internal-device traffic
  //  (PI4IOE expanders, FT6336U touch, IMU, PMIC) goes through Arduino Wire,
  //  then park Wire permanently on the GPIO10/8 system bus. The ENV-III HAT
  //  gets its own controller: Wire1 (LP I2C, silicon-fixed to GPIO6/7, which
  //  are exactly the HAT connector's I2C pins). No pin swapping anywhere.
  M5.In_I2C.release();
  Wire.begin(10, 8, 400000U);    // System bus — permanent
  M5.Display.setRotation(1);
  M5.Display.setBrightness(200);
  M5.Power.setBatteryCharge(true);   // Enable battery charging

  printBanner();
  checkZigbeeBeginOK();  // Detect Zigbee.begin() crash loops; adds delay/erases NVS if needed
  
  loadOffsets();

  if (DEEP_DEBUG) {
    Serial.println("\nDEEP_DEBUG ON — periodic sensor data lines suppressed.");
    Serial.println("Log shows only: boot, buttons, phantom rejections, bad reads, warnings, errors.\n");
  }

  drawStatusScreen("Initializing...", "HAT ENV-III", "", TFT_CYAN);

  delay(200);   // Let the HAT sensors power up before first Wire1 contact

  drawStatusScreen("Initializing...", "QMP6988 sensor", "", TFT_CYAN);
  if (!qmp.begin(&Wire1, QMP6988_SLAVE_ADDRESS_L, D3, D1, 400000U)) {
    Serial.println("\nQMP6988 not found!");
    drawStatusScreen("ERROR", "QMP6988 not found", "Check HAT connector", TFT_RED);
    while (1) delay(1);
  }
  Serial.println("\nQMP6988 OK");

  drawStatusScreen("Initializing...", "SHT30 sensor", "ENV-III optional", TFT_CYAN);
  if (sht3x.begin(&Wire1, SHT3X_I2C_ADDR, D3, D1, 400000U)) {
    envIIIActive = true;
    Serial.println("SHT30 OK — ENV-III mode");
  } else {
    Serial.println("SHT30 not found — BPS-only mode");
  }

  Serial.printf("Mode: %s\n", envIIIActive ? "ENV-III (pressure+temp+humidity)" : "BPS-only (pressure+temp)");

  // ── Check for WiFi/OTA mode request ──────────────────────────────────────
  // Entry paths: Front Button long press or Hubitat EP12 On command.
  // Power-cycle trick removed — Nesso N1 has a battery and never truly
  // power-cycles when USB is unplugged.
  {
    esp_reset_reason_t r = esp_reset_reason();
    Serial.printf("\n[Boot] Reset reason: %d (%s)\n", r,
      r==ESP_RST_POWERON?"Power-on":r==ESP_RST_SW?"Software reset":
      r==ESP_RST_PANIC?"Crash/panic":r==ESP_RST_WDT?"Watchdog":
      r==ESP_RST_BROWNOUT?"Brownout":r==11?"USB reset":"Other");
  }
  preferences.begin("radio-mode", true);
  bool wifiReq = preferences.getBool("wifiRequested", false);
  preferences.end();
  Serial.printf("\nWiFi mode flag: %s\n",
    wifiReq ? "SET — entering WiFi/OTA mode" : "not set");
  if (wifiReq) {
    // Do NOT clear wifiRequested here — startWiFiMode() manages it:
    // cleared on intentional exit (/reboot, Front Button, timeout)
    // or on successful OTA upload. If a failed OTA reboots, the flag
    // remains set so the next boot re-enters WiFi mode for retry.
    Serial.println("[Boot] Entering WiFi/OTA mode...");
    startWiFiMode();  // Does not return
  }
  Serial.println("Normal Zigbee operation mode...");

  // ── Zigbee init ───────────────────────────────────────────────────────────
  Serial.println("Configuring Zigbee endpoints...");
  drawStatusScreen("Starting Zigbee...", "Configuring...", "", TFT_CYAN);

  zbPressure.setManufacturerAndModel(  ZB_MANUFACTURER, zbModelString.c_str());
  zbRaw.setManufacturerAndModel(       ZB_MANUFACTURER, zbModelString.c_str());
  zbTemp.setManufacturerAndModel(      ZB_MANUFACTURER, zbModelString.c_str());
  zbWiFiSwitch.setManufacturerAndModel(ZB_MANUFACTURER, zbModelString.c_str());
  zbPressure.setMinMaxValue(PRESSURE_ENCODED_MIN, PRESSURE_ENCODED_MAX); zbPressure.setTolerance(2);
  zbRaw.setMinMaxValue(PRESSURE_ENCODED_MIN, PRESSURE_ENCODED_MAX);      zbRaw.setTolerance(1);
  zbTemp.setMinMaxValue(-40.0, 85.0);                                    zbTemp.setTolerance(0.5);
  if (envIIIActive) zbTemp.addHumiditySensor(0.0, 100.0, 1.0);

  zbWiFiSwitch.onLightChange([](bool on) {
    if (on) {
      Serial.println("WiFi mode requested via Zigbee — rebooting...");
      doRebootToWiFi(1000);
    }
  });

  Zigbee.addEndpoint(&zbPressure);
  Zigbee.addEndpoint(&zbRaw);
  Zigbee.addEndpoint(&zbTemp);
  Zigbee.addEndpoint(&zbWiFiSwitch);

  esp_zb_secur_link_key_exchange_required_set(false);
  esp_coex_preference_set(ESP_COEX_PREFER_BT);
  disableInterruptWDT();  // Disable before Zigbee.begin() — re-enabled by IDF internally
  Serial.println("Starting Zigbee (End Device mode)...");
  drawStatusScreen("Starting Zigbee...", "Connecting...", "", TFT_CYAN);
  Zigbee.begin();

  // Mark Zigbee.begin() as successful — clears the crash-detection flag
  preferences.begin("zb-state", false);
  preferences.putBool("zbBeginOK", true);
  preferences.end();

  bool quickConnect = false;
  for (int i = 0; i < 100; i++) {
    Serial.print("."); delay(100); yield(); vTaskDelay(1);
    if (Zigbee.connected()) { quickConnect = true; break; }
  }
  esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
  disableInterruptWDT();  // Re-disable — Zigbee.begin() internally re-enables TG1_WDT
  Serial.println("\nZigbee started successfully!");

  // Post-Zigbee sensor reinit — Zigbee.begin()'s peripheral manager may deinit
  // I2C. One-time boot recovery: re-assert Wire on the system bus, then
  // re-begin the ENV-III on Wire1 (begin() re-inits the LP controller itself).
  Serial.println("\nReinitialising sensors post-Zigbee...");
  Wire.begin(10, 8, 400000U); delay(50);
  if (qmp.begin(&Wire1, QMP6988_SLAVE_ADDRESS_L, D3, D1, 400000U))
    Serial.println("  QMP6988 reinit OK.");
  else
    Serial.println("  QMP6988 reinit FAILED!");
  if (envIIIActive) {
    if (sht3x.begin(&Wire1, SHT3X_I2C_ADDR, D3, D1, 400000U)) {
      Serial.println("  SHT30 reinit OK.");
    } else {
      Serial.println("  SHT30 reinit FAILED — BPS-only mode.");
      envIIIActive = false;
    }
  }

  // Capture the buttons-released expander baseline for hardware-truth
  // press confirmation (see confirmPressed). Must run with no buttons held.
  captureButtonBaseline();

  if (quickConnect) {
    Serial.println("\nZigbee already commissioned — reconnected!");
    drawStatusScreen("Zigbee Connected", getDeviceName().c_str(), "v. " VERSION, TFT_GREEN);
  } else {
    Serial.println("\nPut Hubitat in Zigbee pairing mode now!");
    drawStatusScreen("Waiting for Zigbee", "Put Hubitat in", "pairing mode now!", TFT_YELLOW);
  }

  WiFi.mode(WIFI_OFF);
  Serial.println("WiFi OFF. Zigbee-only mode active.\n========================================");
}


// ── Loop ──────────────────────────────────────────────────────────────────────
void loop() {
  // Re-disable interrupt WDT on every iteration — IDF re-enables it during Zigbee operation.
  // See disableInterruptWDT() comment for the known-bug context.
  disableInterruptWDT();

  ulong now = millis();
  checkZigbeeWatchdog();
  bool isConnected = updateZigbeeStatus();
  handlePressureMeasurement(isConnected);

  // Refresh display when new reading arrives
  if (newReadingAvailable && !displayingDeviceInfo) {
    newReadingAvailable = false;
    drawPressureScreen();
  }

  // Mode 4 alternating display
  if (displayMode == 4 && lastReadValid && !displayingDeviceInfo) {
    if (lastAltSwitch == 0) { lastAltSwitch = now; }
    else if (now - lastAltSwitch >= LARGE_ALT_MS) {
      altPhase = (altPhase + 1) % 3;
      lastAltSwitch = now;
      drawPressureScreen();
    }
  }

  checkTouchToggle();
  checkButtons();

  vTaskDelay(1);
  yield();
}
