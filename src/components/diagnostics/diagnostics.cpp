#include "diagnostics.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/lora/lora_radio.h"
#include "components/voice/voice.h"
#include "components/wifi_audio/wifi_audio.h"

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>
#include "ESP_I2S.h"

namespace {
    enum DiagStatus : uint8_t {
        STATUS_PASS = 0,
        STATUS_WARN,
        STATUS_FAIL,
        STATUS_INFO
    };

    struct DiagSummary {
        int passCount = 0;
        int warnCount = 0;
        int failCount = 0;
        int infoCount = 0;
    };

    // Cached component statuses for the 2-column (6x2) TFT dashboard (Green = ok, Red = !ok)
    ComponentStatusItem dashItems[12] = {
        {"ESP32/PSRAM", false, "INIT"},
        {"ILI9341 TFT", false, "INIT"},
        {"LoRa RA-02",  false, "INIT"},
        {"INMP441 Mic", false, "INIT"},
        {"MAX98357A",   false, "OFF"},
        {"WiFi RX AP",  false, "INIT"},
        {"MicroSD",     false, "INIT"},
        {"I2C Bus",     false, "INIT"},
        {"PCF8575 Key", false, "INIT"},
        {"NEO-6M GPS",  false, "INIT"},
        {"Battery ADC", false, "INIT"},
        {"Soft-Latch",  false, "INIT"},
    };
    bool gpsPassiveOpen = false;
    uint32_t lastGpsByteMs = 0;
    uint32_t lastMicActiveMs = 0;
    uint32_t lastDashUpdateMs = 0;
    bool dashWasAsleep = false;

    bool probeSoftLatchWired()
    {
        pinMode(PIN_POWER_BTN, INPUT_PULLUP);
        delayMicroseconds(50);
        if (digitalRead(PIN_POWER_BTN) == LOW) {
            return true; // Switch actively pressed
        }
        // Check if external 10k pull-up (R6) keeps GPIO 38 HIGH against ~45k internal pull-down
        pinMode(PIN_POWER_BTN, INPUT_PULLDOWN);
        delayMicroseconds(200);
        bool extPullupPresent = (digitalRead(PIN_POWER_BTN) == HIGH);
        pinMode(PIN_POWER_BTN, INPUT_PULLUP);
        delayMicroseconds(50);
        return extPullupPresent;
    }

    const char *statusTag(DiagStatus st)
    {
        switch (st) {
            case STATUS_PASS: return "PASS";
            case STATUS_WARN: return "WARN";
            case STATUS_FAIL: return "FAIL";
            default:          return "INFO";
        }
    }

    void recordStatus(DiagSummary &s, DiagStatus st)
    {
        switch (st) {
            case STATUS_PASS: s.passCount++; break;
            case STATUS_WARN: s.warnCount++; break;
            case STATUS_FAIL: s.failCount++; break;
            default:          s.infoCount++; break;
        }
    }

    void printLine(DiagSummary &s, const char *component, const char *pins, DiagStatus st, const char *detail)
    {
        recordStatus(s, st);
        Serial.printf("  [%-4s] %-22s | %-28s | %s\n", statusTag(st), component, pins, detail);
    }

    DiagStatus probeDisplay(char *detail, size_t len)
    {
        uint8_t rdMode = 0, rdPix = 0, rdDiag = 0;
        bool ok = displaySelfCheck(&rdMode, &rdPix, &rdDiag);
        if (ok) {
            snprintf(detail, len, "ILI9341 OK (MODE=0x%02X PIX=0x%02X DIAG=0x%02X)", rdMode, rdPix, rdDiag);
            return STATUS_PASS;
        }
        snprintf(detail, len, "No SPI readback (MODE=0x%02X PIX=0x%02X) - check MISO:%d or screen", rdMode, rdPix, PIN_TFT_MISO);
        return STATUS_WARN;
    }

    DiagStatus probeMicroSd(char *detail, size_t len)
    {
        // Keep LoRa deselected & idle while probing MicroSD on shared SPI3 bus
        loraPauseForSpiBus(true);

        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);

        // Reuse the already-initialized SPI3 bus (never re-call spi.begin() with a different CS)
        SPIClass &spi3 = loraGetSpiBus();

        bool mounted = SD.begin(PIN_SD_CS, spi3, 4000000);
        if (mounted) {
            uint8_t ctype = SD.cardType();
            const char *typeStr = "UNKNOWN";
            if (ctype == CARD_MMC)       typeStr = "MMC";
            else if (ctype == CARD_SD)   typeStr = "SDSC";
            else if (ctype == CARD_SDHC) typeStr = "SDHC";

            uint64_t sizeMB = SD.cardSize() / (1024ULL * 1024ULL);
            if (ctype == CARD_NONE) {
                snprintf(detail, len, "Reader OK but NO SD card inserted");
                SD.end();
                digitalWrite(PIN_SD_CS, HIGH);
                loraPauseForSpiBus(false);
                return STATUS_WARN;
            }
            snprintf(detail, len, "Mounted %s (%llu MB)", typeStr, sizeMB);
            SD.end();
            digitalWrite(PIN_SD_CS, HIGH);
            loraPauseForSpiBus(false);
            return STATUS_PASS;
        }

        digitalWrite(PIN_SD_CS, HIGH);
        loraPauseForSpiBus(false);
        snprintf(detail, len, "Not detected (check SCK:%d MOSI:%d MISO:%d CS:%d & card)",
                 PIN_SD_SCK, PIN_SD_MOSI, PIN_SD_MISO, PIN_SD_CS);
        return STATUS_FAIL;
    }

    DiagStatus probeLora(char *detail, size_t len)
    {
        bool ready = loraIsReady();
        int d0 = digitalRead(PIN_LORA_DIO0);
        int d1 = digitalRead(PIN_LORA_DIO1);

        if (ready && loraIsTxOk()) {
            snprintf(detail, len, "SX1278 433MHz OK (DIO0=%d, DIO1=%d)", d0, d1);
            return STATUS_PASS;
        }
        if (ready && !loraIsTxOk()) {
            snprintf(detail, len, "SPI OK but TX failed (DIO0=%d) - check 3.3V power/antenna/SPI3", d0);
            return STATUS_FAIL;
        }
        snprintf(detail, len, "Not detected on SPI3 (CS:%d RST:%d DIO0:%d DIO1:%d)",
                 PIN_LORA_CS, PIN_LORA_RST, PIN_LORA_DIO0, PIN_LORA_DIO1);
        return STATUS_FAIL;
    }

    DiagStatus probeInmp441Mic(char *detail, size_t len)
    {
        if (!voiceIsRunning()) {
            snprintf(detail, len, "Checked live after voiceInit() -> watch [MIC] rawPeak (>0 = OK, 0 = unwired)");
            return STATUS_INFO;
        }

        int32_t peak = voiceGetLastRawPeak();
        for (int w = 0; w < 8 && peak == 0; w++) {
            delay(15);
            peak = voiceGetLastRawPeak();
        }
        if (peak > 0) {
            snprintf(detail, len, "Streaming via ESP-SR OK (rawPeak=%ld)", (long)peak);
            return STATUS_PASS;
        }
        snprintf(detail, len, "rawPeak=0 (stuck/unwired - check BCLK:%d LRC:%d SD:%d L/R=GND 3.3V)",
                 PIN_I2S_BCLK, PIN_I2S_LRC, PIN_MIC_SD);
        return STATUS_FAIL;
    }

    void scanI2cDevices(DiagSummary &s)
    {
        pinMode(PIN_I2C_SDA, INPUT);
        pinMode(PIN_I2C_SCL, INPUT);
        delay(2);
        int sdaIdle = digitalRead(PIN_I2C_SDA);
        int sclIdle = digitalRead(PIN_I2C_SCL);

        if (sdaIdle == LOW || sclIdle == LOW) {
            char detail[128];
            snprintf(detail, sizeof(detail), "Bus stuck LOW (SDA=%d SCL=%d) - check pull-ups/short", sdaIdle, sclIdle);
            printLine(s, "I2C Bus Pull-ups", "SDA:1 SCL:2", STATUS_FAIL, detail);
            printLine(s, "PCF8575 Keypad", "I2C 0x20", STATUS_FAIL, "Skipped (I2C bus stuck LOW)");
            dashItems[7].ok = false; snprintf(dashItems[7].status, sizeof(dashItems[7].status), "STUCK LOW");
            dashItems[8].ok = false; snprintf(dashItems[8].status, sizeof(dashItems[8].status), "FAIL");
            return;
        }

        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
        Wire.setTimeOut(50);

        bool foundKeypad = false;
        uint8_t foundAddrs[16];
        int foundCount = 0;

        for (uint8_t addr = 1; addr < 127; addr++) {
            Wire.beginTransmission(addr);
            uint8_t err = Wire.endTransmission();
            if (err == 0) {
                if (foundCount < 16) foundAddrs[foundCount++] = addr;
                if (addr == I2C_ADDR_KEYPAD) foundKeypad = true;
            }
        }

        char busDetail[128];
        if (foundCount == 0) {
            snprintf(busDetail, sizeof(busDetail), "Idle HIGH, 0 devices responded");
            printLine(s, "I2C Bus Scan", "SDA:1 SCL:2", STATUS_WARN, busDetail);
            dashItems[7].ok = false;
            snprintf(dashItems[7].status, sizeof(dashItems[7].status), "0 DEV");
        } else {
            int pos = snprintf(busDetail, sizeof(busDetail), "Found %d dev:", foundCount);
            for (int i = 0; i < foundCount && pos < (int)sizeof(busDetail) - 8; i++) {
                pos += snprintf(busDetail + pos, sizeof(busDetail) - pos, " 0x%02X", foundAddrs[i]);
            }
            printLine(s, "I2C Bus Scan", "SDA:1 SCL:2", STATUS_PASS, busDetail);
            dashItems[7].ok = true;
            snprintf(dashItems[7].status, sizeof(dashItems[7].status), "%d DEV OK", foundCount);
        }

        if (foundKeypad) {
            uint8_t rx = Wire.requestFrom((uint8_t)I2C_ADDR_KEYPAD, (uint8_t)2);
            if (rx == 2) {
                uint8_t lo = Wire.read();
                uint8_t hi = Wire.read();
                char kp[96];
                snprintf(kp, sizeof(kp), "ACK at 0x%02X (Port=0x%02X%02X)", I2C_ADDR_KEYPAD, hi, lo);
                printLine(s, "PCF8575 Keypad", "SDA:1 SCL:2 (0x20)", STATUS_PASS, kp);
                dashItems[8].ok = true;
                snprintf(dashItems[8].status, sizeof(dashItems[8].status), "OK 0x20");
            } else {
                printLine(s, "PCF8575 Keypad", "SDA:1 SCL:2 (0x20)", STATUS_WARN, "ACK write OK, read failed");
                dashItems[8].ok = false;
                snprintf(dashItems[8].status, sizeof(dashItems[8].status), "RD ERR");
            }
        } else {
            printLine(s, "PCF8575 Keypad", "SDA:1 SCL:2 (0x20)", STATUS_FAIL, "No ACK at 0x20 (check VCC/GND/SDA/SCL)");
            dashItems[8].ok = false;
            snprintf(dashItems[8].status, sizeof(dashItems[8].status), "NO ACK");
        }
    }

    bool tryGpsListen(int rxPin, int txPin, uint32_t baud, uint32_t waitMs,
                      int &totalBytes, int &printableBytes, bool &sawDollar,
                      char *nmeaSnippet, size_t snipCap)
    {
        totalBytes = 0;
        printableBytes = 0;
        sawDollar = false;
        nmeaSnippet[0] = '\0';
        int snipIdx = 0;
        bool capturing = false;

        Serial2.begin(baud, SERIAL_8N1, rxPin, txPin);
        delay(15);
        while (Serial2.available()) Serial2.read();

        uint32_t startMs = millis();
        while (millis() - startMs < waitMs) {
            while (Serial2.available()) {
                int c = Serial2.read();
                if (c < 0) break;
                totalBytes++;
                if (c >= 32 && c <= 126) printableBytes++;
                if (c == '$') {
                    sawDollar = true;
                    if (snipIdx == 0) capturing = true;
                }
                if (capturing && snipIdx < (int)snipCap - 1) {
                    if (c == '\r' || c == '\n') {
                        capturing = false;
                    } else {
                        nmeaSnippet[snipIdx++] = (char)c;
                        nmeaSnippet[snipIdx] = '\0';
                    }
                }
            }
            delay(5);
        }
        Serial2.end();
        return sawDollar;
    }

    DiagStatus probeGpsUart(char *detail, size_t len)
    {
        if (gpsPassiveOpen) {
            Serial2.end();
            gpsPassiveOpen = false;
        }

        // Brief pull-down check reveals whether an external powered UART TX is idling HIGH (3.3V)
        pinMode(PIN_GPS_RX, INPUT_PULLDOWN);
        pinMode(PIN_GPS_TX, INPUT_PULLDOWN);
        delay(2);
        int idle39 = digitalRead(PIN_GPS_RX);
        int idle40 = digitalRead(PIN_GPS_TX);
        pinMode(PIN_GPS_RX, INPUT);
        pinMode(PIN_GPS_TX, INPUT);

        int totalBytes = 0, printableBytes = 0;
        bool sawDollar = false;
        char snip[44] = {0};

        // 1. Primary configured pins: RX=39, TX=40 @ 9600 baud (1.3s covers 1 Hz NMEA burst)
        if (tryGpsListen(PIN_GPS_RX, PIN_GPS_TX, GPS_BAUD_RATE, 1300, totalBytes, printableBytes, sawDollar, snip, sizeof(snip))) {
            snprintf(detail, len, "NMEA active (%dB): %s", totalBytes, snip);
            return STATUS_PASS;
        }
        if (totalBytes > 0) {
            snprintf(detail, len, "Got %dB (%d ASCII) on GPIO%d @9600 without '$' - check baud", totalBytes, printableBytes, PIN_GPS_RX);
            return STATUS_WARN;
        }

        // 2. Check alternate baud rates (38400 / 115200) on GPIO39 in case module is pre-configured
        const uint32_t altBauds[] = {38400, 115200};
        for (uint32_t b : altBauds) {
            if (tryGpsListen(PIN_GPS_RX, PIN_GPS_TX, b, 1100, totalBytes, printableBytes, sawDollar, snip, sizeof(snip))) {
                snprintf(detail, len, "NMEA found at %lu baud on GPIO%d (%s)", (unsigned long)b, PIN_GPS_RX, snip);
                return STATUS_WARN;
            }
        }

        // 3. Check if GPS TX was swapped onto PIN_GPS_TX (GPIO 40)
        if (tryGpsListen(PIN_GPS_TX, PIN_GPS_RX, GPS_BAUD_RATE, 1150, totalBytes, printableBytes, sawDollar, snip, sizeof(snip))) {
            snprintf(detail, len, "SWAPPED WIRES! GPS TX is on GPIO%d (move to GPIO%d): %s", PIN_GPS_TX, PIN_GPS_RX, snip);
            return STATUS_WARN;
        }

        snprintf(detail, len, "0 bytes (Idle GPIO39=%d GPIO40=%d) - check GPS TX->39, 5V/3.3V VCC & GND", idle39, idle40);
        return STATUS_FAIL;
    }

    DiagStatus probeBatteryAdc(char *detail, size_t len)
    {
        analogReadResolution(12);
        uint32_t sumMv = 0;
        for (int i = 0; i < 16; i++) {
            sumMv += analogReadMilliVolts(PIN_BATTERY_ADC);
            delay(2);
        }
        float vAdc = (sumMv / 16.0f) / 1000.0f;
        float vBat = vAdc * 2.0f; // 100k / 100k voltage divider

        if (vAdc < 0.20f) {
            snprintf(detail, len, "V_ADC=%.2fV (V_BAT=%.2fV) - divider missing/shorted", vAdc, vBat);
            return STATUS_FAIL;
        }
        if (vBat >= 2.50f && vBat <= 4.45f) {
            snprintf(detail, len, "V_ADC=%.2fV -> V_BAT=%.2fV (divider OK)", vAdc, vBat);
            return STATUS_PASS;
        }
        snprintf(detail, len, "V_ADC=%.2fV -> V_BAT=%.2fV (outside 2.5-4.45V range)", vAdc, vBat);
        return STATUS_WARN;
    }

    void playSoftTestBeep()
    {
        if (voiceIsRunning()) {
            voicePlayBeep(880, 150);
            return;
        }

        I2SClass spk;
        spk.setPins(PIN_I2S_BCLK, PIN_I2S_LRC, PIN_I2S_DIN, -1);
        if (!spk.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
            Serial.println("[BEEP] ERROR: Failed to init I2S TX for MAX98357A.");
            return;
        }

        audioAmpUnmute();
        delay(10);

        // Soft 880 Hz stereo tone (~12% amplitude to stay well inside BD140 current limit)
        constexpr int SAMPLES = 2400; // 150 ms @ 16 kHz
        int16_t frame[2];
        for (int i = 0; i < SAMPLES; i++) {
            int16_t val = (int16_t)(3800.0f * sinf(2.0f * 3.1415926f * 880.0f * (float)i / 16000.0f));
            frame[0] = val;
            frame[1] = val;
            spk.write((uint8_t *)frame, sizeof(frame));
        }

        audioAmpMute();
        spk.end();
        Serial.println("[BEEP] Played soft 880 Hz (150 ms) tone on MAX98357A -> muted back.");
    }

    void printGpioSnapshot()
    {
        pinMode(PIN_PTT, INPUT_PULLUP);
        pinMode(PIN_POWER_BTN, INPUT_PULLUP);
        Serial.println("\n--- Live GPIO Pin Snapshot ---");
        Serial.printf("  GPIO %-2d (PIN_POWER_BTN)   : %s\n", PIN_POWER_BTN, digitalRead(PIN_POWER_BTN) == LOW ? "LOW (PRESSED)" : "HIGH (Idle)");
        Serial.printf("  GPIO %-2d (PIN_POWER_LATCH) : %s\n", PIN_POWER_LATCH, digitalRead(PIN_POWER_LATCH) == HIGH ? "HIGH (Latched ON)" : "LOW (OFF)");
        Serial.printf("  GPIO %-2d (PIN_PTT)         : %s\n", PIN_PTT, digitalRead(PIN_PTT) == LOW ? "LOW (PRESSED)" : "HIGH (Idle)");
        Serial.printf("  GPIO %-2d (PIN_DAC_SD)      : %s\n", PIN_DAC_SD, digitalRead(PIN_DAC_SD) == HIGH ? "HIGH (Unmuted)" : "LOW (Muted)");
        Serial.printf("  GPIO %-2d (PIN_LORA_DIO0)   : %d\n", PIN_LORA_DIO0, digitalRead(PIN_LORA_DIO0));
        Serial.printf("  GPIO %-2d (PIN_LORA_DIO1)   : %d\n", PIN_LORA_DIO1, digitalRead(PIN_LORA_DIO1));
        Serial.printf("  GPIO %-2d (PIN_BATTERY_ADC) : %u mV (V_BAT ~ %.2fV)\n",
                      PIN_BATTERY_ADC, analogReadMilliVolts(PIN_BATTERY_ADC),
                      (analogReadMilliVolts(PIN_BATTERY_ADC) * 2.0f) / 1000.0f);
        Serial.println("------------------------------\n");
    }
}

void diagnosticsRunActive4()
{
    DiagSummary summary;
    char detail[128];

    Serial.println();
    Serial.println("====================================================================================");
    Serial.println("         POCKET NODE — ACTIVE 4 COMPONENTS CHECK (ESP32 + DISPLAY + LORA + MIC)");
    Serial.println("====================================================================================");

    if (psramFound()) {
        snprintf(detail, sizeof(detail), "Flash=%uMB | PSRAM=%uMB (%uB free)",
                 (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
                 (unsigned)(ESP.getPsramSize() / (1024 * 1024)),
                 (unsigned)ESP.getFreePsram());
        printLine(summary, "1. ESP32-S3 Core", "QIO/OPI + WiFi RX", STATUS_PASS, detail);
    } else {
        printLine(summary, "1. ESP32-S3 Core", "Internal OPI", STATUS_FAIL, "PSRAM missing!");
    }

    DiagStatus dispSt = probeDisplay(detail, sizeof(detail));
    char dispWithBl[140];
    snprintf(dispWithBl, sizeof(dispWithBl), "%s | BL=%u%%", detail, displayGetBrightnessPct());
    printLine(summary, "2. ILI9341 + BL", "SCK:12 MOSI:11 MISO:13 BL:7", dispSt, dispWithBl);

    DiagStatus loraSt = probeLora(detail, sizeof(detail));
    char loraWithId[140];
    snprintf(loraWithId, sizeof(loraWithId), "%s | %s | Online=%d", loraGetSelfId(), detail, loraGetOnlineCount());
    printLine(summary, "3. LoRa RA-02", "CS:15 RST:14 DIO0:21 PTT:0", loraSt, loraWithId);

    DiagStatus micSt = probeInmp441Mic(detail, sizeof(detail));
    printLine(summary, "4. INMP441 Mic", "BCLK:42 LRC:41 SD:5", micSt, detail);

    snprintf(detail, sizeof(detail), "Full-duplex DAC (Vol=%u%%). Boot chime + 'beep' cmd", voiceGetSpeakerVolume());
    printLine(summary, "5. MAX98357A DAC", "DIN:47 SD:46 (I2S0 TX)", voiceIsRunning() ? STATUS_PASS : STATUS_INFO, detail);

    pinMode(PIN_POWER_BTN, INPUT_PULLUP);
    pinMode(PIN_PTT, INPUT_PULLUP);
    snprintf(detail, sizeof(detail), "SW1(GPIO%d)=%s (Tap=Brightness, Hold3s=OFF) | PTT(GPIO%d)=%s",
             PIN_POWER_BTN, digitalRead(PIN_POWER_BTN) == LOW ? "LOW" : "HIGH",
             PIN_PTT, digitalRead(PIN_PTT) == LOW ? "LOW" : "HIGH");
    printLine(summary, "Controls (SW1/PTT)", "BTN:38 LATCH:45 PTT:0", STATUS_PASS, detail);

    Serial.println("------------------------------------------------------------------------------------");
    Serial.printf(" SUMMARY: PASS=%d | WARN=%d | FAIL=%d | INFO=%d\n",
                  summary.passCount, summary.warnCount, summary.failCount, summary.infoCount);
    Serial.println(" Commands: 'send <txt>' | 'bl <0-100>' | 'active' | 'diag' (all pins) | 'help'");
    Serial.println("====================================================================================\n");
}

void diagnosticsRunAll()
{
    DiagSummary summary;
    char detail[128];

    Serial.println();
    Serial.println("====================================================================================");
    Serial.println("             POCKET NODE — FULL HARDWARE & PIN CONNECTIVITY CHECK");
    Serial.println("====================================================================================");

    // 1. Flash & PSRAM
    if (psramFound()) {
        snprintf(detail, sizeof(detail), "Flash=%uMB | PSRAM=%uMB (%uB free)",
                 (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
                 (unsigned)(ESP.getPsramSize() / (1024 * 1024)),
                 (unsigned)ESP.getFreePsram());
        printLine(summary, "ESP32-S3 Flash/PSRAM", "Internal QIO/OPI", STATUS_PASS, detail);
        dashItems[0].ok = true;
        snprintf(dashItems[0].status, sizeof(dashItems[0].status), "%uM/%uM OK",
                 (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
                 (unsigned)(ESP.getPsramSize() / (1024 * 1024)));
    } else {
        printLine(summary, "ESP32-S3 Flash/PSRAM", "Internal OPI", STATUS_FAIL, "PSRAM missing! Check board_build.psram_type=opi");
        dashItems[0].ok = false;
        snprintf(dashItems[0].status, sizeof(dashItems[0].status), "NO PSRAM");
    }

    // 2. ILI9341 TFT Display
    DiagStatus dispSt = probeDisplay(detail, sizeof(detail));
    printLine(summary, "ILI9341 TFT Display", "SCK:12 MOSI:11 MISO:13 CS:10", dispSt, detail);
    dashItems[1].ok = (dispSt == STATUS_PASS);
    snprintf(dashItems[1].status, sizeof(dashItems[1].status), dispSt == STATUS_PASS ? "OK" : "NO MISO");

    // 3. MicroSD Card (SPI3)
    DiagStatus sdSt = probeMicroSd(detail, sizeof(detail));
    printLine(summary, "MicroSD Card (SPI3)", "SCK:18 MOSI:17 MISO:16 CS:6", sdSt, detail);
    dashItems[6].ok = (sdSt == STATUS_PASS);
    snprintf(dashItems[6].status, sizeof(dashItems[6].status),
             sdSt == STATUS_PASS ? "OK" : (sdSt == STATUS_WARN ? "NO CARD" : "FAIL"));

    // 4. LoRa RA-02 / SX1278 (SPI3)
    DiagStatus loraSt = probeLora(detail, sizeof(detail));
    printLine(summary, "LoRa RA-02 (SX1278)", "CS:15 RST:14 DIO0:21 DIO1:3", loraSt, detail);
    dashItems[2].ok = (loraSt == STATUS_PASS);
    snprintf(dashItems[2].status, sizeof(dashItems[2].status), loraSt == STATUS_PASS ? "OK" : "TX/SPI?");

    // 5. I2C Bus + PCF8575
    scanI2cDevices(summary);

    // 6. NEO-6M GPS (UART)
    DiagStatus gpsSt = probeGpsUart(detail, sizeof(detail));
    printLine(summary, "NEO-6M GPS (UART)", "RX:39 TX:40 (9600)", gpsSt, detail);
    dashItems[9].ok = (gpsSt == STATUS_PASS);
    if (gpsSt == STATUS_PASS) {
        lastGpsByteMs = millis();
        snprintf(dashItems[9].status, sizeof(dashItems[9].status), "OK NMEA");
    } else {
        snprintf(dashItems[9].status, sizeof(dashItems[9].status), gpsSt == STATUS_WARN ? "BAUD/SWP" : "NO DATA");
    }

    // 7. INMP441 I2S MEMS Mic
    DiagStatus micSt = probeInmp441Mic(detail, sizeof(detail));
    printLine(summary, "INMP441 MEMS Mic", "BCLK:42 LRC:41 SD:5", micSt, detail);
    dashItems[3].ok = (micSt == STATUS_PASS);
    snprintf(dashItems[3].status, sizeof(dashItems[3].status), micSt == STATUS_PASS ? "OK" : "NO SIG");

    // 8. MAX98357A Speaker Amp (Write-only I2S0 TX — no hardware readback pin)
    snprintf(detail, sizeof(detail), "I2S0 TX active (DIN:%d SD:%d Vol:%u%%, write-only - type 'beep' to test)",
             PIN_I2S_DIN, PIN_DAC_SD, voiceGetSpeakerVolume());
    printLine(summary, "MAX98357A Speaker", "BCLK:42 LRC:41 DIN:47 SD:46", voiceIsRunning() ? STATUS_PASS : STATUS_FAIL, detail);
    dashItems[4].ok = voiceIsRunning();
    snprintf(dashItems[4].status, sizeof(dashItems[4].status),
             voiceIsRunning() ? "I2S ON %u%%" : "OFF", voiceGetSpeakerVolume());

    // 9. Battery ADC
    DiagStatus batSt = probeBatteryAdc(detail, sizeof(detail));
    printLine(summary, "Battery ADC (2:1)", "ADC:4 (100k/100k)", batSt, detail);
    dashItems[10].ok = (batSt == STATUS_PASS);
    snprintf(dashItems[10].status, sizeof(dashItems[10].status), batSt == STATUS_PASS ? "OK" : "NO BAT");

    // 10. Soft-Latch Circuit (external R6 10k pull-up probe), PTT & RGB LED
    bool latchWired = probeSoftLatchWired();
    int pBtn = digitalRead(PIN_POWER_BTN);
    int pLatch = digitalRead(PIN_POWER_LATCH);
    pinMode(PIN_PTT, INPUT_PULLUP);
    int pPtt = digitalRead(PIN_PTT);

    snprintf(detail, sizeof(detail), "%s (BTN:38=%s, LATCH:45=%s)",
             latchWired ? "External R6 pull-up detected" : "Not wired (no ext R6 on GPIO 38)",
             pBtn == LOW ? "LOW" : "HIGH", pLatch == HIGH ? "HIGH" : "LOW");
    printLine(summary, "Soft-Latch Power", "BTN:38 LATCH:45", latchWired ? STATUS_PASS : STATUS_FAIL, detail);
    dashItems[11].ok = latchWired;
    snprintf(dashItems[11].status, sizeof(dashItems[11].status), latchWired ? "WIRED ON" : "NOT WIRE");

    snprintf(detail, sizeof(detail), "PTT=%s (Press button -> should read LOW)",
             pPtt == LOW ? "LOW(PRESSED)" : "HIGH(Idle)");
    printLine(summary, "PTT Button", "GPIO:0 (INPUT_PULLUP)", STATUS_PASS, detail);

    printLine(summary, "WS2812 RGB LED", "GPIO:48 (1 LED)", STATUS_INFO, "Visual check: LED lit green/amber on boot");

    Serial.println("------------------------------------------------------------------------------------");
    Serial.printf(" SUMMARY: PASS=%d | WARN=%d | FAIL=%d | INFO/MANUAL=%d\n",
                  summary.passCount, summary.warnCount, summary.failCount, summary.infoCount);
    Serial.println(" Commands: 'diag' (re-test all) | 'i2c' | 'gps' | 'gpio' | 'beep' | 'help'");
    Serial.println("====================================================================================\n");

    diagnosticsUpdateDashboard(false, true);
}

void diagnosticsUpdateDashboard(bool isDisplayAsleep, bool forceRedraw)
{
    if (!gpsPassiveOpen) {
        Serial2.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
        gpsPassiveOpen = true;
    }
    while (Serial2.available()) {
        int c = Serial2.read();
        if (c == '$') {
            lastGpsByteMs = millis();
        }
    }

    if (isDisplayAsleep) {
        dashWasAsleep = true;
        return;
    }
    if (dashWasAsleep) {
        dashWasAsleep = false;
        forceRedraw = true;
    }

    uint32_t now = millis();
    if (!forceRedraw && (now - lastDashUpdateMs < 400)) {
        return;
    }
    lastDashUpdateMs = now;

    // Refresh live non-blocking peripherals
    dashItems[2].ok = loraIsTxOk();
    if (!loraIsReady()) {
        snprintf(dashItems[2].status, sizeof(dashItems[2].status), "FAIL");
    } else if (!loraIsTxOk()) {
        snprintf(dashItems[2].status, sizeof(dashItems[2].status), "TX FAIL");
    } else {
        snprintf(dashItems[2].status, sizeof(dashItems[2].status), "OK P:%d", loraGetOnlineCount());
    }

    int32_t rawPk = voiceGetLastRawPeak();
    if (rawPk > 0) lastMicActiveMs = now;
    bool micOk = voiceIsRunning() && (rawPk > 0 || (lastMicActiveMs > 0 && now - lastMicActiveMs < 5000));
    dashItems[3].ok = micOk;
    if (micOk) {
        snprintf(dashItems[3].status, sizeof(dashItems[3].status), "OK %ld", (long)rawPk);
    } else {
        snprintf(dashItems[3].status, sizeof(dashItems[3].status), "NO SIG");
    }

    dashItems[4].ok = voiceIsRunning();
    snprintf(dashItems[4].status, sizeof(dashItems[4].status),
             voiceIsRunning() ? "I2S ON %u%%" : "OFF", voiceGetSpeakerVolume());

    dashItems[5].ok = true;
    snprintf(dashItems[5].status, sizeof(dashItems[5].status), "AP %u cl", wifiAudioClientCount());

    bool gpsLiveOk = (lastGpsByteMs > 0 && (now - lastGpsByteMs < 4000));
    dashItems[9].ok = gpsLiveOk;
    if (gpsLiveOk) {
        snprintf(dashItems[9].status, sizeof(dashItems[9].status), "OK NMEA");
    } else if (strncmp(dashItems[9].status, "OK", 2) == 0) {
        snprintf(dashItems[9].status, sizeof(dashItems[9].status), "LOST");
    }

    float vBat = (analogReadMilliVolts(PIN_BATTERY_ADC) * 2.0f) / 1000.0f;
    dashItems[10].ok = (vBat >= 2.50f && vBat <= 4.45f);
    snprintf(dashItems[10].status, sizeof(dashItems[10].status), "%.2fV", vBat);

    bool latchWired = probeSoftLatchWired();
    dashItems[11].ok = latchWired;
    snprintf(dashItems[11].status, sizeof(dashItems[11].status), latchWired ? "WIRED ON" : "NOT WIRE");

    displayShowComponentGrid(loraGetSelfId(), displayGetBrightnessPct(), dashItems, 12, forceRedraw);
}

void diagnosticsHandleSerial()
{
    static char cmdBuf[32];
    static size_t cmdLen = 0;

    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r' || c == '\n') {
            if (cmdLen == 0) continue;
            cmdBuf[cmdLen] = '\0';
            cmdLen = 0;

            String rawCmd(cmdBuf);
            rawCmd.trim();
            String cmd = rawCmd;
            cmd.toLowerCase();

            if (cmd == "active") {
                diagnosticsRunActive4();
            } else if (cmd == "diag" || cmd == "test") {
                diagnosticsRunAll();
            } else if (cmd.startsWith("send ")) {
                String msg = rawCmd.substring(5);
                msg.trim();
                if (msg.length() > 0) {
                    if (!loraSendText(msg.c_str())) {
                        Serial.println("[LORA] Cannot send: LoRa not ready.");
                    }
                } else {
                    Serial.println("[LORA] Usage: send <message>");
                }
            } else if (cmd == "peers") {
                loraPrintPeers();
            } else if (cmd.startsWith("bl ")) {
                int pct = rawCmd.substring(3).toInt();
                if (pct < 0) pct = 0;
                if (pct > 100) pct = 100;
                if (pct == 0) {
                    displaySleep();
                    Serial.println("[DISPLAY] Brightness -> 0% (Sleep)");
                } else {
                    displayWake();
                    displaySetBrightnessPct((uint8_t)pct);
                    diagnosticsUpdateDashboard(false, true);
                    displayShowLoraStatus(loraGetSelfId(), loraGetOnlineCount(), "RX", (uint8_t)pct);
                    Serial.printf("[DISPLAY] Brightness -> %d%%\n", pct);
                }
            } else if (cmd == "i2c") {
                DiagSummary dummy;
                Serial.println("\n--- I2C Bus Scan ---");
                scanI2cDevices(dummy);
                Serial.println();
                diagnosticsUpdateDashboard(false, false);
            } else if (cmd == "gps") {
                char detail[128];
                DiagStatus st = probeGpsUart(detail, sizeof(detail));
                dashItems[9].ok = (st == STATUS_PASS);
                if (st == STATUS_PASS) {
                    lastGpsByteMs = millis();
                    snprintf(dashItems[9].status, sizeof(dashItems[9].status), "OK NMEA");
                } else {
                    snprintf(dashItems[9].status, sizeof(dashItems[9].status), st == STATUS_WARN ? "BAUD/SWP" : "NO DATA");
                }
                Serial.printf("\n[GPS] [%s] %s\n\n", statusTag(st), detail);
                diagnosticsUpdateDashboard(false, false);
            } else if (cmd == "gpio") {
                printGpioSnapshot();
            } else if (cmd == "beep") {
                playSoftTestBeep();
            } else if (cmd == "voicetest") {
                constexpr size_t TEST_SAMPLES = 8000; // 1.0s @ 8 kHz
                int16_t *pcm = (int16_t *)malloc(TEST_SAMPLES * sizeof(int16_t));
                if (!pcm) {
                    Serial.println("[VOICETEST] Out of RAM");
                } else {
                    for (size_t i = 0; i < TEST_SAMPLES; i++) {
                        float f = (i < 4000) ? 523.25f : 783.99f; // C5 -> G5 chime
                        pcm[i] = (int16_t)(18000.0f * sinf(2.0f * 3.1415926f * f * (float)i / 8000.0f));
                    }
                    Serial.println("[VOICETEST] Sending 1.0s synthetic 523->784Hz ADPCM chime over LoRa...");
                    loraSendVoicePcm8k(pcm, TEST_SAMPLES);
                    free(pcm);
                }
            } else if (cmd.startsWith("vol ")) {
                int v = rawCmd.substring(4).toInt();
                voiceSetSpeakerVolume((uint8_t)v);
                Serial.printf("[SPEAKER] MAX98357A volume -> %u%%\n", voiceGetSpeakerVolume());
                voicePlayBeep(1046, 90);
            } else if (cmd == "help" || cmd == "?") {
                Serial.println("\nCommands:");
                Serial.println("  send <txt> -> Send text/data packet over 433 MHz LoRa");
                Serial.println("  peers      -> Show self device ID & online LoRa devices");
                Serial.println("  bl <0-100> -> Set TFT display brightness percentage");
                Serial.println("  vol <5-100>-> Set MAX98357A speaker volume & test chime");
                Serial.println("  beep       -> Play test chime on MAX98357A speaker");
                Serial.println("  voicetest  -> Send a 1s test tone over LoRa ADPCM to peer's Wi-Fi & DAC");
                Serial.println("  active     -> Check the 4 active components (ESP32, Display, LoRa, Mic)");
                Serial.println("  diag       -> Run full 12-component pin connectivity scan");
                Serial.println("  i2c / gps / gpio -> Individual peripheral checks\n");
            } else {
                Serial.printf("[DIAG] Unknown command '%s' (type 'help')\n", cmd.c_str());
            }
        } else if (cmdLen < sizeof(cmdBuf) - 1) {
            cmdBuf[cmdLen++] = c;
        }
    }
}
