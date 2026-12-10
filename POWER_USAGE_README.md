# Pocket Node — Power Budget, Current Draw & BD140 Usage Guide

This document details the estimated current draw of every peripheral defined in [`include/pins.h`](include/pins.h) and defines the operating limits required to run the **Pocket Node (`ESP32-S3-DevKitC-1-N16R8`)** reliably when using a **`BD140` PNP BJT** soft-latch power switch instead of an `AOD403` / `AO3401A` P-MOSFET.

* **Hardware Pinout Reference:** [`include/pins.h`](include/pins.h)
* **Master Assembly & Wiring Guide:** [`README.md`](README.md)

---

## 1. Component-by-Component Current Breakdown

All current figures below are referenced to the switched `+5V_SYS` rail (including modules powered through the ESP32-S3 DevKitC-1 onboard `3.3 V` regulator).

| Component / Subsystem | Pin / Address (`pins.h`) | Idle / Standby | Typical Active | Peak Draw |
| :--- | :--- | :--- | :--- | :--- |
| **ESP32-S3-DevKitC-1-N16R8** (MCU, 16 MB Flash, 8 MB PSRAM, USB-UART, LDO) | Core | ~45 – 60 mA | ~60 – 140 mA (Wi-Fi/BLE on) | **~300 – 350 mA** (Wi-Fi TX) |
| **Onboard WS2812 RGB LED** | `PIN_RGB_LED = 48` (`RGB_LED_COUNT = 1`) | ~1 mA (off) | ~10 – 20 mA | **~50 mA** (full white) |
| **ILI9341 2.8" TFT + `BC547` Backlight** | `PIN_TFT_BL = 7` (5 kHz PWM, 8-bit) | ~10 mA (BL off) | ~50 – 80 mA | **~100 mA** (100% PWM) |
| **MicroSD Card Module** | `PIN_SD_CS = 6` (`SPI3`) | ~1 – 2 mA | ~30 – 60 mA (read/write) | **~80 – 100 mA** (write peak) |
| **LoRa Transceiver (`SX1278` / `RA-02`)** | `PIN_LORA_CS = 15`, `DIO0/1/2` | ~1 µA (sleep) / ~12 mA (RX) | ~12 mA (RX) | **~120 mA** (TX @ +20 dBm) |
| **MAX98357A 3W Class-D Audio Amp** | `PIN_DAC_SD = 46`, `PIN_I2S_DIN = 47` | ~0.015 µA (`audioAmpMute()`) | ~150 – 300 mA (moderate volume) | **~600 – 700 mA** (3 W @ 5 V) |
| **INMP441 / SPH0645 MEMS Mic** | `PIN_MIC_SD = 5` (`I2S`) | ~1.4 mA | ~1.4 mA | ~1.5 mA |
| **PCF8575 16-Bit Keypad Expander** | `I2C_ADDR_KEYPAD = 0x20` | ~0.5 mA | ~1 – 2 mA | ~5 mA |
| **RDA5807M FM Radio Tuner** | `I2C_ADDR_RADIO = 0x10` | < 10 µA (standby) | ~20 mA (FM active) | ~25 mA |
| **NEO-6M GPS Module** | `PIN_GPS_RX = 39`, `PIN_GPS_TX = 40` | ~40 mA (tracking) | ~45 mA | **~67 mA** (acquisition) |
| **Battery Voltage Divider (`100 kΩ / 100 kΩ`)** | `PIN_BATTERY_ADC = 4` | ~0.02 mA | ~0.02 mA | ~0.02 mA |

---

## 2. Total System Current Summary (`+5V_SYS`)

| Operating Scenario | Modules Active | Total `+5V_SYS` Draw | Total Power Bank Draw (with `BD140` ~40 mA base) |
| :--- | :--- | :--- | :--- |
| **Typical Screen-On Idle** | ESP32 (no Wi-Fi), TFT @ 50–60% BL, GPS tracking, LoRa RX, Audio muted, FM off | **~180 – 230 mA** | **~220 – 270 mA** |
| **LoRa TX Burst (Safe Mode)** | Idle UI + SX1278 TX (+20 dBm), Audio muted, Wi-Fi off | **~280 – 340 mA** | **~320 – 380 mA** |
| **Voice / Chime Playback (Safe Mode)** | Idle UI + MAX98357A @ 25–35% volume, LoRa idle/sleep, Wi-Fi off | **~260 – 350 mA** | **~300 – 390 mA** |
| **Heavy Concurrent Use** | Wi-Fi active + LoRa TX + TFT + GPS + SD write + FM + moderate audio | **~550 – 750 mA** | Exceeds `BD140` (`R7=100 Ω`) saturation |
| **Worst-Case Simultaneous Peak** | Wi-Fi TX + LoRa TX + loud 3W speaker + SD write + TFT 100% + GPS | **~1.0 A – 1.4 A** | Causes brownout / sag on `BD140` |

---

## 3. `BD140` Power Switch Limits & Required Circuit Values

When replacing the `AOD403` / `AO3401A` P-MOSFET with a **`BD140` PNP BJT** (`TO-126`: Pin 1 = `E`, Pin 2 = `C`, Pin 3 = `B`) and **`BC547`** (`Q2`) latch transistor:

* **Required Component Adjustments:**
  * `R7` (**New**, `100 Ω`, `1/4 W`) in series with `BD140` Base (Pin 3) → sets base drive to **~40 mA** and prevents shorting `E–B` to `GND`.
  * `R8` (`10 kΩ` → **`1 kΩ`**) on `BC547` Base (`GPIO45`) → supplies **~2.5 mA** so `BC547` can cleanly sink ~40 mA.
  * `R4` (`100 kΩ` → **`10 kΩ`**) across `BD140` `E–B` → shunts leakage for reliable turn-off.
  * `D1`, `D2` → use **`1N5819` Schottky diodes** for low forward voltage drop (`~0.35 V`).
* **Maximum Safe Continuous Load (`+5V_SYS`):** **`≤ 400 – 450 mA`**
  * Keeps `BD140` in deep saturation ($I_C / I_B \le 10$, $V_{CE(\text{sat})} \approx 0.15\text{V} – 0.30\text{V}$).
  * `+5V_SYS` sits around **`4.65 V – 4.85 V`** (sufficient headroom for the DevKitC-1 `3.3 V` LDO).
  * Above `~500 mA`, `BD140` drops out of saturation, causing `+5V_SYS` to sag and potentially triggering ESP32-S3 or SD card brownout resets.

---

## 4. Usage Rules & Firmware Limitations for Failure-Free Operation

Follow these guidelines in firmware and daily operation so current stays safely inside the **`≤ 400–450 mA`** budget:

1. **Time-Multiplex High-Power Subsystems (Never Run Together):**
   * Never transmit **LoRa TX**, **Wi-Fi TX**, **SD card writes**, and **MAX98357A speaker audio** simultaneously.
   * Always call `audioAmpMute()` (`PIN_DAC_SD = LOW`) before initiating a LoRa packet transmit, Wi-Fi connection/upload, or MicroSD write.

2. **Keep `MAX98357A` Muted by Default & Cap Volume (`PIN_DAC_SD = 46`):**
   * Keep `audioAmpMute()` active at boot and whenever audio playback finishes.
   * When unmuted via `audioAmpUnmute()`, **limit software PCM volume to `25–35%`** and prefer an **`8 Ω` speaker** (keeps audio draw around `~80–150 mA` instead of `600–700 mA`).

3. **Cap TFT Backlight Brightness (`PIN_TFT_BL = 7`):**
   * Limit LEDC PWM duty cycle (`0–255`) to **`128–165` (`50–65%`)** max for normal viewing (saves `~30–40 mA`).
   * Auto-dim to **`40–50` (`15–20%`)** after 15–30 seconds of user inactivity.

4. **Keep Wi-Fi Off Unless Syncing:**
   * Keep Wi-Fi powered down during normal LoRa/GPS/FM operation.
   * When Wi-Fi is required, lower TX power (e.g. `WiFi.setTxPower(WIFI_POWER_11dBm)`) to reduce TX current spikes from `~350 mA` down to `~180 mA`.

5. **Limit RGB LED Brightness (`PIN_RGB_LED = 48`):**
   * Keep NeoPixel brightness capped at **`20–40 / 255`** and avoid full white `(255, 255, 255)` (saves up to `~40 mA`).

6. **Sleep Unused Peripherals:**
   * **FM Radio (`RDA5807M`):** Disable via I2C (`0x10`) whenever the FM app is closed (`~20 mA` saved).
   * **LoRa (`SX1278`):** Use Sleep or CAD (`PIN_LORA_DIO1`) when idle instead of continuous RX (`~12 mA` saved).
   * **GPS (`NEO-6M`):** Put into software power-save/standby when location updates are not actively needed (`~40 mA` saved).

7. **Hardware Decoupling & Power Bank Keep-Alive:**
   * Keep a **`220 µF – 470 µF` electrolytic + `100 nF` ceramic capacitor** on `+5V_SYS` near the ESP32-S3 `5V` pin to absorb short transient spikes.
   * **Minimum Load Sweet Spot:** Most power banks auto-shut off below `~60–80 mA`. In idle UI mode (`~180 mA` load + `~40 mA` `BD140` base = `~220 mA`), the power bank stays awake continuously without overloading `BD140`.

---

## 5. Software Current Estimation & Overload Warning (Zero Extra Hardware)

Without an external current sensor (`INA219`), `PIN_BATTERY_ADC` (`GPIO 4`) alone only measures battery voltage (`BAT+`), not exact `+5V_SYS` current. To warn the user and prevent sudden brownout resets using **no additional hardware**, track active peripheral states in firmware:

### A. Live Software Power-Budget Estimator
Maintain a running `estimatedCurrent_mA` total whenever modules are toggled or PWM duty changes:

| State / Module Flag | Estimated Draw Added (`mA`) |
| :--- | :--- |
| **ESP32-S3 Base System** | `60 mA` |
| **ILI9341 TFT + Backlight** (`PIN_TFT_BL = 7`) | `10 mA + (backlightDuty / 255.0) * 80 mA` |
| **NEO-6M GPS** (`gpsEnabled`) | `+45 mA` (active) |
| **SX1278 LoRa** (`loraTx` / `loraRx`) | `+120 mA` (during TX) / `+12 mA` (RX) |
| **MAX98357A Speaker** (`PIN_DAC_SD == HIGH`) | `+150 mA` (capped 25–35% vol) |
| **Wi-Fi Radio** (`wifiEnabled`) | `+180 mA` (TX-limited 11 dBm) |
| **RDA5807M FM Radio** (`fmEnabled`) | `+20 mA` |
| **MicroSD Write Burst** (`sdWriting`) | `+50 mA` |
| **WS2812 RGB LED** (`PIN_RGB_LED = 48`) | `+(rgbBrightness / 255.0) * 30 mA` |

### B. Warning & Auto-Shed Thresholds (Paired with `PIN_BATTERY_ADC`)
1. **Pre-Action Warning (`estimatedCurrent_mA > 380 mA`):**
   * Warn the user on the ILI9341 TFT (and/or pulse `PIN_RGB_LED` amber) **before** enabling another heavy load, prompting them to mute audio or turn off Wi-Fi/FM.
2. **Auto-Shed Protection (`estimatedCurrent_mA > 430 mA` or `V_BAT < 3.35 V` under load):**
   * Automatically call `audioAmpMute()` (`PIN_DAC_SD = LOW`), dim `PIN_TFT_BL` (`duty <= 64`), or disable Wi-Fi/FM to keep `BD140` in saturation and prevent a sudden brownout reset.

---

## 6. Upgrading Beyond 450 mA (Optional)

If you want to run **full-volume 3 W audio + Wi-Fi + LoRa TX simultaneously** (`> 500 mA` up to `1.4 A`) without software throttling:
* **Recommended:** Use the original **`AOD403` or `AO3401A` P-MOSFET** (near-zero voltage drop, no `40 mA` base current loss).
* **BJT Workaround (if stuck with `BD140`):** Replace `Q2` (`BC547`, 100 mA max) with **`BC337` or `2N2222A`** and lower `R7` from `100 Ω` to **`47 Ω` (`1/2 W`)** (~`85 mA` base current, supports up to `~1 A` load with higher heat and voltage drop).
