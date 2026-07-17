# Nesso N1 Air Pressure Sensor — User Guide

## Version 2.6.11 N1 · Driver v3.2

---

## Overview

This sketch turns an **Arduino Nesso N1** (ESP32-C6) fitted with an **M5Stack HAT ENV-III** (QMP6988 barometric pressure sensor + SHT30 temperature/humidity sensor) into a Zigbee end device that reports to **Hubitat**.

Live readings are shown on the Nesso N1's built-in 1.14″ LCD with five display modes, touchscreen device info overlay, and buzzer feedback. A built-in web server (active in WiFi mode only) lets you set sensor calibration offsets and upload OTA firmware without needing to reflash via USB.

**Key features:**
- Zigbee pressure reporting to Hubitat via two endpoints: EP10 (Basic cluster / firmware version carrier) and EP11 (raw pressure in 0.1 hPa units)
- Zigbee temperature + optional humidity reporting via EP13
- Hubitat EP12 WiFi mode switch — trigger WiFi/OTA mode without physical access
- Web UI for sensor offsets (temperature °F, humidity %RH, pressure hPa) saved to NVS
- OTA firmware upload via ElegantOTA at `/update`, protected by the `OTA_PASSWORD` from `secrets.h`
- Five live display modes cycling via Front Button
- Touchscreen Device Info overlay (hold 3 s)
- Battery level shown in banner, Device Info overlay, and sensor output
- Per-device friendly name lookup table
- Zigbee watchdog reboots after 5 min disconnected
- Zigbee crash detection with automatic self-recovery — after 5 consecutive `Zigbee.begin()` crashes the Zigbee NVS partitions are erased automatically (re-pair required)
- Interrupt-WDT workaround for the known ESP32-C6 802.15.4 ISR bug
- Two-bus I²C architecture — system devices on `Wire` (HP I²C), HAT sensors on `Wire1` (LP I²C); no bus sharing or pin swapping
- Hardware-confirmed button presses — immune to the phantom presses/reboots caused by C6 radio/I²C bus faults (see Troubleshooting)
- `DEEP_DEBUG` compile-time switch for quiet diagnostic logging during testing

---

## Hardware

| Component | Details |
|-----------|---------|
| **Board** | Arduino Nesso N1 (ESP32-C6 @ 160 MHz, 16 MB Flash, built-in 1.14″ LCD, battery) |
| **Pressure sensor** | QMP6988 (HAT ENV-III) — 300–1200 hPa, ±0.1 hPa typical |
| **Temp/humidity sensor** | SHT30 (HAT ENV-III) — −40 to +85 °C, 0–100 %RH |
| **Sensor connection** | HAT connector — SDA on D3 (GPIO 6), SCL on D1 (GPIO 7), driven by the dedicated LP I²C controller (`Wire1`) |
| **Hub** | Hubitat C-7 / C-8 / C-8 Pro via Zigbee |

> **Important I²C note (architecture changed in 2.6.4):** The ESP32-C6 has two I²C controllers and the sketch uses both — there is no bus sharing or pin swapping. The **system bus** (`Wire`, GPIO 10/8 — display, touch, expanders, PMIC, fuel gauge) is owned permanently by Arduino `Wire`; `M5.In_I2C.release()` is called at startup so M5Unified routes all of its internal-device traffic through `Wire` as well, giving one driver per bus. The **HAT bus** (`Wire1`, the LP I²C controller, silicon-fixed to GPIO 6/7 — exactly the HAT connector's I²C pins) drives the QMP6988 + SHT30 exclusively. The old single-controller `repairWire()` pin-swap pattern (≤ 2.6.3) is **gone**: re-initialising `Wire` mid-flight clobbered M5Unified's separate I²C driver and corrupted PI4IOE expander reads, producing phantom button presses and spontaneous reboots. Do not reintroduce `Wire.end()`/`Wire.begin()` calls in steady-state code.

---

## Arduino IDE Settings

| Setting | Value |
|---------|-------|
| **Board** | Arduino Nesso N1 |
| **Zigbee Mode** | **Zigbee ED (end device)** — check before every compile |
| **Partition Scheme** | Nesso N1 with OTA (4 MB Custom) |
| **Erase All Flash** | **Enabled** for initial flash and re-pairing; **Disabled** for all subsequent updates |

> The sketch has a compile-time `#error` guard that fires if Zigbee ED mode is not selected. Check this setting after every Arduino IDE restart — it can reset silently.

---

## Required Libraries

| Library | Source |
|---------|--------|
| `M5Unified` | Arduino Library Manager |
| `M5Unit-ENV` (M5Stack) | Arduino Library Manager |
| `ElegantOTA` | Arduino Library Manager |
| `Zigbee.h` | Included with ESP32 Arduino core |
| `esp_zigbee_core.h` | Included with ESP32 Arduino core |
| `esp_coexist.h` | Included with ESP32 Arduino core |

---

## Project Files

| File | Description |
|------|-------------|
| `N1_ENV_III_HAT_Sensor.ino` | Main sketch |
| `secrets.h` | WiFi credentials + OTA password — **not committed to source control** |
| `Zigbee_Barometric_Pressure_Sensor_Driver_v3_2.groovy` | Hubitat driver |

### secrets.h

Create this file in the same folder as the `.ino`:

```cpp
#define WIFI_SSID     "your_wifi_ssid"
#define WIFI_PASSWORD "your_wifi_password"
#define OTA_PASSWORD  "your_ota_password"   // Can be empty string ""
```

`OTA_PASSWORD` is passed to ElegantOTA and is required at the `/update` page when non-empty.

---

## Radio Architecture

WiFi and Zigbee never run simultaneously on the ESP32-C6. The device enforces strict mutual exclusivity:

| Mode | Zigbee | WiFi | Purpose |
|------|--------|------|---------|
| **Zigbee** (normal) | ✅ | ❌ | Sensor reporting to Hubitat |
| **WiFi / OTA** | ❌ | ✅ | Offset configuration + firmware upload |

The device always boots into Zigbee mode unless the `wifiRequested` NVS flag is set.

---

## Operating Modes

### Zigbee Mode (Normal Operation)

Default mode on every boot. The device:
- Reads QMP6988 + SHT30 every 60 seconds
- Reports corrected pressure, temperature, and humidity to Hubitat via Zigbee
- Monitors connection; reboots to force rejoin if disconnected > 5 minutes
- Keeps WiFi OFF

If the SHT30 is absent (or fails its post-Zigbee reinit), the device drops to **BPS-only mode**: pressure and QMP6988 temperature only, no humidity.

### WiFi / OTA Mode

Entered via any of three paths (see [Entering WiFi Mode](#entering-wifi-mode)).
Zigbee is never started. WiFi connects, web server runs for up to 15 minutes then auto-reboots to Zigbee.

The web page at `http://[DEVICE_IP]/` provides:
- Live sensor readings
- Sensor offset controls (saved to NVS)
- Device info (chip ID, version, sensor mode, IP, RSSI, battery)
- OTA firmware upload link
- Return to Zigbee button

The device screen shows the IP address while in WiFi mode, with a footer reminder that the Front Button exits back to Zigbee.

---

## Entering WiFi Mode

### Method 1 — Front Button long press (3 s)
Hold the Front Button from Zigbee mode. Device reboots into WiFi mode.

### Method 2 — Hubitat EP12 command
In Hubitat, click **Enable WiFi Mode** on the device page. The device reboots into WiFi mode.

### Method 3 — WiFi retry (automatic)
If a previous WiFi session ended due to a failed OTA upload, the `wifiRequested` flag remains set and the next reboot automatically re-enters WiFi mode for retry.

> The power-cycle OTA trick from earlier versions has been removed. The Nesso N1 has a built-in battery — unplugging USB does not power-cycle the device.

---

## WiFi Mode — Web Interface

Navigate to `http://[DEVICE_IP]/` after WiFi connects.

### Endpoints

| Endpoint | Method | Purpose | Reboots? |
|----------|--------|---------|---------|
| `/` | GET | Main page — readings, offsets, device info, actions | No |
| `/offsets` | POST | Save sensor offsets to NVS | No (redirects to `/`) |
| `/update` | GET | ElegantOTA firmware upload interface (password-protected when `OTA_PASSWORD` is set) | After upload |
| `/reboot` | GET | Return to Zigbee mode (asks for confirmation) | **Yes** |

The main page color-codes WiFi RSSI and shows a warning banner when the signal is weak enough to threaten OTA reliability (caution below −70 dBm, error below −80 dBm).

### Physical buttons in WiFi mode

| Button | Action | Effect |
|--------|--------|--------|
| **Side Button** | Short press | Reboot back to Zigbee mode |
| **Side Button** | Hold 3 s | Factory reset — erases Zigbee pairing, reboots |
| **Front Button** | Hold 3 s | Reboot back to Zigbee mode |

### WiFi retry behaviour

The sketch retries WiFi connection up to 3 times (30 s each attempt) before giving up and rebooting to Zigbee mode. The retry count is tracked in NVS so retries persist across reboots.

### Session timeout

WiFi mode exits automatically after **15 minutes** with a reboot to Zigbee. Remaining time is printed to the Serial Monitor every minute.

### OTA upload behaviour

- **Successful upload** → `wifiRequested` flag cleared → device reboots to Zigbee mode
- **Failed upload** → `wifiRequested` flag left set → device reboots → re-enters WiFi mode automatically for retry
- Use **Return to Zigbee Mode** on the web page (or a Side Button short press) to exit WiFi mode without uploading

---

## Sensor Offsets

Offsets are stored in NVS (survive reboots and OTA updates), loaded at every boot, and applied to **both the display and Zigbee reports** before transmission to Hubitat.

| Offset | Unit | Notes |
|--------|------|-------|
| Temperature | °F | Applied after °C→°F conversion; `-2.0` subtracts 2 °F from displayed and reported temperature |
| Humidity | %RH | Applied to raw reading; result clamped 0–100 %RH |
| Pressure | hPa | Applied to raw QMP6988 reading in hPa |

Offsets are set via the web UI at `/offsets` in WiFi mode. They are printed to the Serial Monitor at every boot, on WiFi mode entry, and on every return to Zigbee (web, button, or timeout).

Sanity limits: all offsets are clamped to ±50 on save. Values > ±20 °F or > ±10 hPa generate a `[WARN]` Serial Monitor message.

### Calibration Layers

The two offset systems are independent **by design**, each with a distinct role:

- **NVS offsets (firmware) = factory / sensor calibration.** Use these to correct a sensor's *intrinsic* error — the QMP6988 or SHT30 reading consistently high or low against a reference instrument. Stored in the device's NVS, they travel with the hardware: the correction remains valid wherever the unit is later deployed, and it is reflected everywhere the device speaks — the on-device LCD, the Serial Monitor, and the Zigbee reports.

- **Driver offsets (Hubitat preferences, v3.2) = installation / environment calibration.** Use these to compensate for the *deployment*, not the sensor — mounting near a wall, above a heat source, in a stagnant corner. They belong to the installation: move the device and the placement correction no longer applies, but the hardware correction (NVS) still does.

The convention: correct sensor-intrinsic error at the firmware layer; correct placement effects at the driver layer. Both layers are observable, so corrections never stack invisibly — the boot banner prints the NVS offsets every boot (including an explicit "(all offsets are zero)" line when clean), and the driver logs raw → corrected whenever its offsets are nonzero.

---

## Zigbee Endpoints

| EP | Type | Description |
|----|------|-------------|
| **10** | `ZigbeeIlluminanceSensor` | Basic cluster carrier — firmware version string only; no illuminance data sent |
| **11** | `ZigbeeIlluminanceSensor` | Raw pressure in 0.1 hPa units (e.g. 10033 = 1003.3 hPa) |
| **12** | `ZigbeeLight` (On/Off) | WiFi mode switch — On command triggers WiFi/OTA reboot |
| **13** | `ZigbeeTempSensor` | Temperature (°C, standard ZCL encoding) + optional humidity (%RH) when SHT30 is present |

**Pressure encoding:** QMP6988 reports in Pascals. The hPa offset is applied, then divide by 10 → deci-hPa → uint16, clamped to 3000–12000 (300.0–1200.0 hPa). Example: 100,330 Pa → 10033. The driver decodes this back to hPa.

**Model string:** `AirPressureSensor_v2.6.11 N1` — carried on the EP10 Basic cluster, decoded by the driver into the `firmwareVersion` attribute. Must stay ≤ 32 characters; currently 28, leaving 4 characters of headroom. The sketch checks at boot (in the banner routine, before Zigbee endpoint configuration) and truncates with a `[WARN]` if exceeded — a guard present since v2.5.9.

---

## Display Modes

Cycle with a **short press of the Front Button** (0 → 1 → 2 → 3 → 4 → 0).

| Mode | Description |
|------|-------------|
| **0** | Normal: blue header (title + version) · pressure (green) · temperature (orange) · humidity (cyan, ENV-III only) · dark footer (Zigbee status + good/bad read counts). In BPS-only mode the two rows are re-centred |
| **1** | Large pressure only (Font6 + "hPa") |
| **2** | Large temperature only (Font6 + unit) |
| **3** | Large humidity only (Font6 + "%RH"), yellow if SHT30 unavailable |
| **4** | Cycling: pressure / temperature / humidity alternating every 10 s with three-dot phase indicator |

In modes 1–4 the value uses Font6 with the unit in Font4, baseline-centred. **"Waiting..."** is shown until the first valid reading arrives.

**Footer** (mode 0): "Zigbee OK" in white / "No Zigbee" in red when not connected.

---

## Touch Controls

| Gesture | Effect |
|---------|--------|
| Hold screen ≥ 3 s | Show Device Info overlay (teal header, device name, chip ID, version + battery %) |
| Tap while overlay shown | Dismiss overlay, return to pressure screen |

---

## Physical Button Controls

| Button | Action | Effect |
|--------|--------|--------|
| **Front Button** | Short press | Cycle display mode |
| **Front Button** | Hold 3 s | Enter WiFi/OTA mode (double beep, reboots) |
| **Side Button** | Short press | Reboot (single beep) |
| **Side Button** | Hold 3 s | Factory reset — erases Zigbee pairing, reboots; re-pair with Hubitat required (double beep) |

(For button behavior while in WiFi mode, see [WiFi Mode — Web Interface](#wifi-mode--web-interface).)

> **Press confirmation:** Short presses are hardware-confirmed over ~120 ms (4 direct reads of the button's bit on the PI4IOE expander), so press firmly — an extremely quick flick may be ignored. Long presses are additionally hardware-gated before acting. This protects against phantom presses caused by I²C bus faults (see [Troubleshooting](#troubleshooting)).

---

## Serial Monitor Output

Baud rate: **115200**

### Startup banner
```
╔════════════════════════════════════════╗
║     Nesso N1 Air Pressure Sensor       ║
║      HAT ENV-III (QMP6988+SHT30)       ║
║         Arduino Nesso N1 board         ║
║          Version 2.6.11 N1             ║
║   Compiled  : 2026-06-09_14:32         ║
║   Device    : Nesso N1 Air Pressure    ║
║   Chip ID   : 0x141850FEFF818C58       ║
║   Battery   : 87%  3924mV  Charging    ║
╚════════════════════════════════════════╝
```

### Normal sensor output (ENV-III mode)
```
Pressure: 1011.2 hPa | SHT Temperature: 80.2 °F | QMP Temperature: 82.5 °F | Diff: +2.3 °F | Humidity: 34.8 %RH | Battery: 87%+ | Reported Good: 5
```

### Normal sensor output (BPS-only mode)
```
Pressure: 1011.2 hPa | Temperature: 80.2 °F | Reported Good:5
```

### DEEP_DEBUG diagnostic mode

Set `#define DEEP_DEBUG  true` to enter testing mode: the periodic sensor data lines above are suppressed, and the button-confirmation diagnostics are enabled instead — per-poll confirm traces, the boot-time expander idle baseline, and phantom-rejection messages such as:

```
[Button] Front confirm 1/4: M5:1  0x43:0x02  hw:pressed
[Button] Phantom Front press REJECTED — I2C bus fault during confirmation (all 4 expander reads failed); M5Unified latched a false pressed state during the outage
```

With `DEEP_DEBUG false` (production default) the data stream is restored and all `[Button]` diagnostics are silent — phantom presses are still rejected, just without narration. A quiet diagnostic log in testing mode means a healthy device.

### Startup flags
```
[Boot] Reset reason: 1 (Power-on)
WiFi mode flag: not set
Normal Zigbee operation mode...
Sensor offsets loaded from NVS:
  Temperature : +0.0 F
  Humidity    : +0.0 %RH
  Pressure    : +0.0 hPa
  (all offsets are zero)
```

### Crash-recovery messages

If the previous boot crashed inside `Zigbee.begin()`, the boot log shows the crash counter and a 5-second settle delay; after 5 consecutive crashes it reports erasing the Zigbee NVS partitions (see [Troubleshooting](#troubleshooting)).

---

## Device Naming

Add entries to `deviceMappings[]` in the sketch to give each board a friendly name:

```cpp
const DeviceMapping deviceMappings[] = {
  {0x141850FEFF818C58ULL, "Nesso N1 Air Pressure"},
  {0xCCA7C4FEFFEEF648ULL, "Nesso N1 Air Sensor"},
  // Add more: prepend "0x" and append "ULL" to the Chip ID from the banner
};
```

Unrecognised boards fall back to `"Nesso N1 Air Pressure XXXX"` where `XXXX` is the last 4 hex digits of the chip ID. The name appears in the Serial Monitor banner, the Nesso N1 display Device Info overlay, and the web page.

---

## Hubitat Driver (v3.2)

### Attributes

| Attribute | Description |
|-----------|-------------|
| `pressure` | Station pressure in the selected display unit |
| `slpPressure` | Sea-level equivalent pressure (QNH) — requires elevation to be configured |
| `Selected Display` | Same as `pressure` — useful as a dashboard tile |
| `Pressure Summary` | All-units breakdown: Pa / hPa / inHg / mmHg / psi |
| `SLP Summary` | All-units SLP plus station pressure, elevation, and temperature used |
| `temperature` | Temperature in the selected display unit (°C or °F) |
| `Temperature Summary` | Temperature in both °C and °F |
| `humidity` | Relative humidity %RH (ENV-III mode only) |
| `Humidity Summary` | `xx.x %RH` (ENV-III mode only) |
| `firmwareVersion` | Decoded from Zigbee Basic cluster model string |
| `healthStatus` | `online` / `offline` |
| `lastCheckin` | Timestamp of most recent Zigbee message |

### Preferences

| Preference | Default | Description |
|------------|---------|-------------|
| Pressure Display Units | hPa | Pa / hPa / inHg / mmHg / psi |
| Pressure Offset (hPa) | 0.0 | Correction applied inside Hubitat to received pressure value |
| Temperature Offset (°F or °C) | 0.0 | Applied in your selected display unit after unit conversion |
| Humidity Offset (%RH) | 0.0 | Applied to received humidity; clamped 0–100 %RH |
| Station Elevation (feet) | 0.0 | Used to compute sea-level pressure; 0 = disabled |
| Pressure Min/Max Report Interval | 60 / 300 s | Zigbee reporting interval |
| Pressure Report Delta | 1 (0.1 hPa) | Minimum change to trigger a Zigbee pressure report |
| Temp Min/Max Report Interval | 60 / 300 s | Zigbee temperature reporting interval |
| Temp Report Delta | 5 (0.5 °C) | Minimum change to trigger a Zigbee temperature report |
| Health Timeout | 30 min | Minutes before marking offline |
| Temperature Display Units | F | `C` or `F` |
| Enable debug logging | true | Auto-disables after 30 minutes |

### Commands

| Command | Effect |
|---------|--------|
| **Enable WiFi Mode** | Sends On to EP12; device reboots into WiFi/OTA mode |
| **Refresh** | Requests current readings immediately |
| **Configure** | Re-pushes reporting config, re-reads firmware version |

### Fingerprints

The driver matches on `inClusters: "0000,0003,0400,0402,0006"` with manufacturer `"Espressif"` or `"Arduino"`, covering both BPS-only and ENV-III variants.

---

## First-Time Pairing

1. Set **Erase All Flash: Enabled** in Arduino IDE Tools before flashing
2. Flash the sketch with Zigbee ED mode selected
3. In Hubitat: **Zigbee → Add Device**
4. Power on the Nesso N1 — it will display "Waiting for Zigbee / Put Hubitat in pairing mode now!"
5. Wait for pairing to complete in Hubitat
6. Set **Erase All Flash: Disabled** for all subsequent flashes — this preserves the Zigbee NVS pairing data and the saved sensor offsets

> **Pairing tip:** If the device is difficult to pair, try: delete the old device in Hubitat, rebuild the Zigbee network twice in Hubitat, then pair while attempting to avoid Zigbee repeaters (pair close to the hub).

---

## Key Configurable Constants

| Constant | Default | Description |
|----------|---------|-------------|
| `VERSION` | `"2.6.11 N1"` | Firmware version string — update when changing the sketch |
| `DEEP_DEBUG` | `false` | `true` = testing mode: suppress periodic data lines, enable button-confirmation diagnostics |
| `USE_FAHRENHEIT` | `true` | `true` = °F, `false` = °C for display and serial output |
| `SENSOR_READ_MS` | `60000` | Sensor read interval in milliseconds |
| `LARGE_ALT_MS` | `10000` | Mode 4: milliseconds between metric alternations (10 s) |
| `TOUCH_HOLD_MS` | `3000` | Milliseconds of screen hold to trigger Device Info overlay |
| `BUTTON_HOLD_MS` | `3000` | Milliseconds of button hold to trigger long-press action |
| `ZIGBEE_RECONNECT_MS` | `300000` | Milliseconds disconnected before watchdog reboot (5 min) |
| `BEEP_FREQ` | `2730` | Buzzer frequency in Hz |

---

## Troubleshooting

### Sensor Not Found / Bad Readings After Zigbee Starts

The Zigbee radio peripheral manager deinits the I²C bus during `Zigbee.begin()`. The sketch re-asserts `Wire` on the system pins and re-runs both sensors' `begin()` on `Wire1` immediately after `Zigbee.begin()`. If you see "QMP6988 reinit FAILED" in the Serial Monitor, an I²C timing issue occurred — try adding a longer `delay()` before the reinit call. If the **SHT30** reinit fails, the device automatically drops to BPS-only mode (pressure + QMP temperature, no humidity) for that session.

### Phantom Button Presses / Spontaneous Reboots (fixed in 2.6.4–2.6.9)

Versions ≤ 2.6.3 suffered spontaneous reboots and uncommanded display-mode changes that the log attributed to button presses nobody made. Field investigation (June 2026, on the sibling BME688 air-sensor sketch) established the full causal chain:

1. The ESP32-C6's 802.15.4 radio periodically kills the I²C bus for 700 ms or more (observed roughly hourly on a heavily-trafficked bus, rarely on a quiet one).
2. During the outage, M5Unified's PI4IOE expander reads fail and the library latches a false "BtnA pressed" state for the duration.
3. Any code trusting M5Unified's button state then executes the corresponding action — historically a phantom reboot (Side) or mode change (Front). An outage outlasting `BUTTON_HOLD_MS` could even have fired the long-press actions (WiFi mode / factory reset).

The fix is layered: the two-bus I²C architecture removes the self-inflicted bus corruption (the old `repairWire()` pin swapping); short presses require the button's own bit (Front = 0x43 bit 0, Side = 0x43 bit 1, active low) to read physically low on ≥ 3 of 4 direct expander reads spanning ~120 ms; and long presses additionally require ≥ 2 of 3 direct reads before acting. Failed I²C reads count as "not pressed", so a dead bus can never trigger any action. Set `DEEP_DEBUG true` to watch rejections happen; each `REJECTED — I2C bus fault` line is a documented bus outage that harmed nothing. If a unit logs the boot-time warning that its button bits are not high at idle, its expander bit mapping differs and the masks need revisiting.

### Device Reboots Repeatedly at Startup / Suddenly Needs Re-Pairing

The ESP32-C6 802.15.4 ISR in ESP-IDF 5.x has a known register-corruption bug that can crash the device during a Zigbee transmit; the ESP32-C6 ROM misreports this crash as a power-on reset. The sketch detects crashes inside `Zigbee.begin()` using a `zbBeginOK` NVS flag:

1. After a detected crash it waits 5 seconds before retrying Zigbee init.
2. After **5 consecutive crashes** it erases the Zigbee NVS partitions (`zb_storage`, `zb_nvram`, `zb_fct`) and restarts — the device will then need re-pairing with Hubitat.

This is the intended self-recovery path. The interrupt watchdog is also kept disabled (re-asserted every loop iteration, since the IDF re-enables it) to prevent a secondary watchdog reset during the same ISR run; the Task WDT still monitors FreeRTOS tasks normally.

### Firmware Version Shows "unknown" in Hubitat

1. Verify `zbModelString` is ≤ 32 characters — the banner prints a `[WARN]` and truncates if it is not
2. Click **Configure** on the Hubitat device page to re-read the Basic cluster
3. If still missing, try a factory reset (Side Button hold 3 s) and re-pair

### Device Won't Enter WiFi Mode

- Check the Serial Monitor for `WiFi mode flag: SET` at boot
- Verify driver is sending EP12 On — check Hubitat logs for the Zigbee command
- Use Front Button long press (3 s) as an alternative that does not require Zigbee

### WiFi Fails to Connect

- Check credentials in `secrets.h`
- Ensure network is **2.4 GHz** — ESP32-C6 does not support 5 GHz
- The device retries up to 3 times (30 s each); after 3 failures it reboots to Zigbee mode and clears the flag

### OTA Upload Fails or Is Unreliable

- Check the RSSI banner on the web page — uploads commonly fail below about −80 dBm; move the device closer to the access point
- A failed upload reboots back into WiFi mode automatically for another attempt
- If `OTA_PASSWORD` is set in `secrets.h`, the `/update` page requires it

### Zigbee Disconnects Frequently

- Move device closer to the Hubitat hub or a Zigbee router/repeater
- Check for 2.4 GHz interference (microwave, cordless phones, dense WiFi)
- The 5-minute watchdog reboot should handle transient disconnects automatically

### Zigbee Mode Resets in Arduino IDE

The **Tools → Zigbee Mode → Zigbee ED** setting can reset silently after IDE restarts. The compile-time `#error` guard catches this immediately. Check the setting before every compile.

### Display Is Black

Do not call `pinMode(LED_BUILTIN, OUTPUT)` anywhere. `LED_BUILTIN` on the Nesso N1 is a PI4IOE I²C expander pin; calling `pinMode()` on it disrupts the expander and kills the display backlight.

### Temperature Reads Too High

The QMP6988 is pressed against the Nesso N1 processor and typically reads ~2–3 °F warmer than ambient. The SHT30 (facing outward through the HAT vents) is the more accurate ambient reading and is used for display and Zigbee reports in ENV-III mode. Use the Temperature Offset in the web UI to apply a small correction if needed.

---

## Specifications

**QMP6988 pressure sensor:**
- Range: 300–1200 hPa
- Temperature range: −40 to +85 °C
- I²C address: 0x70

**SHT30 humidity/temperature sensor:**
- Temperature range: −40 to +125 °C, ±0.2 °C typical
- Humidity range: 0–100 %RH, ±2% typical
- I²C address: 0x44

**Connectivity:**
- Zigbee: End Device (does not route)
- WiFi: 2.4 GHz 802.11 b/g/n (active only in WiFi/OTA mode)
- Web server: port 80 (active only in WiFi/OTA mode)

**Power:**
- USB-C powered with built-in battery backup
- Battery charging enabled at boot via `M5.Power.setBatteryCharge(true)`

---

## Changelog

| Version | Changes |
|---------|---------|
| 2.6.11 N1 | `doRebootToZigbee()` / `doRebootToWiFi()` helpers replace 8 inline flag+restart sequences (buttons, web `/reboot`, session timeout, WiFi-retry give-up, Hubitat EP12); both helpers clear stale `wifiRetries` so a new WiFi session always gets a full retry budget; header button-guard docs updated to the per-bit rule |
| 2.6.10 N1 | Production build: `DEEP_DEBUG` defaults to `false`; all `[Button]` diagnostic prints gated behind `DEEP_DEBUG` |
| 2.6.9 N1 | Long-press actions hardware-gated (`confirmHeld`) — an I²C bus outage can no longer trigger WiFi mode or factory reset |
| 2.6.8 N1 | Per-bit hardware button confirmation (0x43 bit 0 = Front, bit 1 = Side, active low); rejection messages distinguish bus fault from state divergence |
| 2.6.7 N1 | Hardware-truth button confirmation: raw PI4IOE input-register reads compared against a boot-time idle baseline, with full instrumentation logging |
| 2.6.6 N1 | `DEEP_DEBUG` switch to suppress periodic sensor data lines during phantom-press testing |
| 2.6.5 N1 | Button confirmation hardened to 4 re-polls / 120 ms sustained press, with rejection logging |
| 2.6.4 N1 | **Two-bus I²C architecture** — `Wire` permanently on GPIO 10/8 with `M5.In_I2C.release()`; ENV-III moved to `Wire1` (LP I²C, GPIO 6/7); `repairWire()` removed entirely; short-press confirmation added. Fixes phantom button presses / spontaneous reboots |
| 2.6.3 N1 | Zigbee.begin() crash detection with NVS self-recovery (auto-erase after 5 crashes); interrupt-WDT workaround for the ESP32-C6 802.15.4 ISR bug; OTA password enforcement on `/update`; physical button controls in WiFi mode (Side short = exit, Side long = factory reset, Front long = exit); mode-4 cycle interval 5 s → 10 s; sketch renamed to `N1_ENV_III_HAT_Sensor.ino` |
| 2.6.0 N1 | WiFi/OTA mode with offset web UI; battery support; five display modes; touch Device Info overlay; WiFi retry logic; 15-min session timeout; EQP removed |
| 2.5.9 N1 | Power-cycle OTA removed (battery present); zbModelString guard; loadOffsets detailed SM output; saveOffsets sanity clamps; Serial CDC wait |
| 2.5.8 N1 | Initial WiFi/OTA mode with ElegantOTA; secrets.h; sensor offsets stored in NVS |
| 2.5.7 N1 | Zigbee re-added after M5Unified/Wire fix; touch; device naming; printVersion banner |
| 2.5.6 N1 | Working M5Unified + Wire on D3/D1 + repairWire() pattern established |

---

*Sketch: N1_ENV_III_HAT_Sensor.ino v2.6.11 N1*
*Driver: Zigbee_Barometric_Pressure_Sensor_Driver_v3_2.groovy*
*Hardware: Arduino Nesso N1 + M5Stack HAT ENV-III*
*Development environment: Arduino IDE 2.x, ESP32 Arduino Core 3.3.x*
