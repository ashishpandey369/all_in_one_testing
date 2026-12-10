#include "diagnostics.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/lora/lora_radio.h"
#include "components/voice/voice.h"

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
        pinMode(PIN_LORA_DIO0, INPUT);
        pinMode(PIN_LORA_DIO1, INPUT);
        int d0 = digitalRead(PIN_LORA_DIO0);
        int d1 = digitalRead(PIN_LORA_DIO1);

        if (ready) {
            snprintf(detail, len, "SX1278 433MHz OK (DIO0=%d, DIO1=%d)", d0, d1);
            return STATUS_PASS;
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
            printLine(s, "RDA5807M FM Radio", "I2C 0x10", STATUS_FAIL, "Skipped (I2C bus stuck LOW)");
            return;
        }

        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
        Wire.setTimeOut(50);

        bool foundKeypad = false;
        bool foundRadio  = false;
        uint8_t foundAddrs[16];
        int foundCount = 0;

        for (uint8_t addr = 1; addr < 127; addr++) {
            Wire.beginTransmission(addr);
            uint8_t err = Wire.endTransmission();
            if (err == 0) {
                if (foundCount < 16) foundAddrs[foundCount++] = addr;
                if (addr == I2C_ADDR_KEYPAD) foundKeypad = true;
                if (addr == I2C_ADDR_RADIO || addr == 0x11) foundRadio = true;
            }
        }

        char busDetail[128];
        if (foundCount == 0) {
            snprintf(busDetail, sizeof(busDetail), "Idle HIGH, 0 devices responded");
            printLine(s, "I2C Bus Scan", "SDA:1 SCL:2", STATUS_WARN, busDetail);
        } else {
            int pos = snprintf(busDetail, sizeof(busDetail), "Found %d dev:", foundCount);
            for (int i = 0; i < foundCount && pos < (int)sizeof(busDetail) - 8; i++) {
                pos += snprintf(busDetail + pos, sizeof(busDetail) - pos, " 0x%02X", foundAddrs[i]);
            }
            printLine(s, "I2C Bus Scan", "SDA:1 SCL:2", STATUS_PASS, busDetail);
        }

        if (foundKeypad) {
            uint8_t rx = Wire.requestFrom((uint8_t)I2C_ADDR_KEYPAD, (uint8_t)2);
            if (rx == 2) {
                uint8_t lo = Wire.read();
                uint8_t hi = Wire.read();
                char kp[96];
                snprintf(kp, sizeof(kp), "ACK at 0x%02X (Port=0x%02X%02X)", I2C_ADDR_KEYPAD, hi, lo);
                printLine(s, "PCF8575 Keypad", "SDA:1 SCL:2 (0x20)", STATUS_PASS, kp);
            } else {
                printLine(s, "PCF8575 Keypad", "SDA:1 SCL:2 (0x20)", STATUS_WARN, "ACK write OK, read failed");
            }
        } else {
            printLine(s, "PCF8575 Keypad", "SDA:1 SCL:2 (0x20)", STATUS_FAIL, "No ACK at 0x20 (check VCC/GND/SDA/SCL)");
        }

        if (foundRadio) {
            printLine(s, "RDA5807M FM Radio", "SDA:1 SCL:2 (0x10)", STATUS_PASS, "ACK detected on FM tuner address");
        } else {
            printLine(s, "RDA5807M FM Radio", "SDA:1 SCL:2 (0x10)", STATUS_FAIL, "No ACK at 0x10/0x11 (check 3.3V/GND/SDA/SCL)");
        }
    }

    DiagStatus probeGpsUart(char *detail, size_t len)
    {
        Serial2.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
        delay(20);
        while (Serial2.available()) Serial2.read(); // Flush stale bytes

        uint32_t startMs = millis();
        int totalBytes = 0;
        int printableBytes = 0;
        bool sawDollar = false;
        char nmeaSnippet[44] = {0};
        int snipIdx = 0;
        bool capturing = false;

        // NEO-6M emits NMEA burst once every 1000 ms
        while (millis() - startMs < 1300) {
            while (Serial2.available()) {
                int c = Serial2.read();
                if (c < 0) break;
                totalBytes++;
                if (c >= 32 && c <= 126) printableBytes++;
                if (c == '$') {
                    sawDollar = true;
                    if (snipIdx == 0) capturing = true;
                }
                if (capturing && snipIdx < (int)sizeof(nmeaSnippet) - 1) {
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

        if (sawDollar) {
            snprintf(detail, len, "NMEA active (%dB): %s", totalBytes, nmeaSnippet);
            return STATUS_PASS;
        }
        if (totalBytes > 0) {
            snprintf(detail, len, "Got %dB (%d ASCII) without '$' - check 9600 baud", totalBytes, printableBytes);
            return STATUS_WARN;
        }
        snprintf(detail, len, "0 bytes in 1.3s (check GPS TX->GPIO%d, VCC, GND)", PIN_GPS_RX);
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
            Serial.println("[BEEP] Cannot test speaker while voice engine owns I2S0 clocks (BCLK=42, LRC=41).");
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
    } else {
        printLine(summary, "ESP32-S3 Flash/PSRAM", "Internal OPI", STATUS_FAIL, "PSRAM missing! Check board_build.psram_type=opi");
    }

    // 2. ILI9341 TFT Display
    DiagStatus dispSt = probeDisplay(detail, sizeof(detail));
    printLine(summary, "ILI9341 TFT Display", "SCK:12 MOSI:11 MISO:13 CS:10", dispSt, detail);

    // 3. MicroSD Card (SPI3)
    DiagStatus sdSt = probeMicroSd(detail, sizeof(detail));
    printLine(summary, "MicroSD Card (SPI3)", "SCK:18 MOSI:17 MISO:16 CS:6", sdSt, detail);

    // 4. LoRa RA-02 / SX1278 (SPI3)
    DiagStatus loraSt = probeLora(detail, sizeof(detail));
    printLine(summary, "LoRa RA-02 (SX1278)", "CS:15 RST:14 DIO0:21 DIO1:3", loraSt, detail);

    // 5. I2C Bus + PCF8575 + RDA5807M
    scanI2cDevices(summary);

    // 6. NEO-6M GPS (UART)
    DiagStatus gpsSt = probeGpsUart(detail, sizeof(detail));
    printLine(summary, "NEO-6M GPS (UART)", "RX:39 TX:40 (9600)", gpsSt, detail);

    // 7. INMP441 I2S MEMS Mic
    DiagStatus micSt = probeInmp441Mic(detail, sizeof(detail));
    printLine(summary, "INMP441 MEMS Mic", "BCLK:42 LRC:41 SD:5", micSt, detail);

    // 8. MAX98357A Speaker Amp (Write-only I2S DAC)
    snprintf(detail, sizeof(detail), "Write-only DAC (SD:%d=%s). Type 'beep' if pre-voice",
             PIN_DAC_SD, digitalRead(PIN_DAC_SD) == HIGH ? "HIGH" : "LOW");
    printLine(summary, "MAX98357A Speaker", "BCLK:42 LRC:41 DIN:47 SD:46", STATUS_INFO, detail);

    // 9. Battery ADC
    DiagStatus batSt = probeBatteryAdc(detail, sizeof(detail));
    printLine(summary, "Battery ADC (2:1)", "ADC:4 (100k/100k)", batSt, detail);

    // 10. Power Switch, PTT & RGB LED
    pinMode(PIN_POWER_BTN, INPUT_PULLUP);
    pinMode(PIN_PTT, INPUT_PULLUP);
    int pBtn = digitalRead(PIN_POWER_BTN);
    int pLatch = digitalRead(PIN_POWER_LATCH);
    int pPtt = digitalRead(PIN_PTT);

    snprintf(detail, sizeof(detail), "BTN=%s | LATCH=%s (Check 3s hold)",
             pBtn == LOW ? "LOW" : "HIGH", pLatch == HIGH ? "HIGH" : "LOW");
    printLine(summary, "Soft-Latch Power", "BTN:38 LATCH:45", (pLatch == HIGH) ? STATUS_PASS : STATUS_WARN, detail);

    snprintf(detail, sizeof(detail), "PTT=%s (Press button -> should read LOW)",
             pPtt == LOW ? "LOW(PRESSED)" : "HIGH(Idle)");
    printLine(summary, "PTT Button", "GPIO:0 (INPUT_PULLUP)", STATUS_PASS, detail);

    printLine(summary, "WS2812 RGB LED", "GPIO:48 (1 LED)", STATUS_INFO, "Visual check: LED lit green/amber on boot");

    Serial.println("------------------------------------------------------------------------------------");
    Serial.printf(" SUMMARY: PASS=%d | WARN=%d | FAIL=%d | INFO/MANUAL=%d\n",
                  summary.passCount, summary.warnCount, summary.failCount, summary.infoCount);
    Serial.println(" Commands: 'diag' (re-test all) | 'i2c' | 'gps' | 'gpio' | 'beep' | 'help'");
    Serial.println("====================================================================================\n");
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
                    displayShowLoraStatus(loraGetSelfId(), loraGetOnlineCount(), "RX", (uint8_t)pct);
                    Serial.printf("[DISPLAY] Brightness -> %d%%\n", pct);
                }
            } else if (cmd == "i2c") {
                DiagSummary dummy;
                Serial.println("\n--- I2C Bus Scan ---");
                scanI2cDevices(dummy);
                Serial.println();
            } else if (cmd == "gps") {
                char detail[128];
                DiagStatus st = probeGpsUart(detail, sizeof(detail));
                Serial.printf("\n[GPS] [%s] %s\n\n", statusTag(st), detail);
            } else if (cmd == "gpio") {
                printGpioSnapshot();
            } else if (cmd == "beep") {
                playSoftTestBeep();
            } else if (cmd == "help" || cmd == "?") {
                Serial.println("\nCommands:");
                Serial.println("  send <txt> -> Send text/data packet over 433 MHz LoRa");
                Serial.println("  peers      -> Show self device ID & online LoRa devices");
                Serial.println("  bl <0-100> -> Set TFT display brightness percentage");
                Serial.println("  active     -> Check the 4 active components (ESP32, Display, LoRa, Mic)");
                Serial.println("  diag       -> Run full 12-component pin connectivity scan");
                Serial.println("  i2c / gps / gpio / beep -> Individual peripheral checks\n");
            } else {
                Serial.printf("[DIAG] Unknown command '%s' (type 'help')\n", cmd.c_str());
            }
        } else if (cmdLen < sizeof(cmdBuf) - 1) {
            cmdBuf[cmdLen++] = c;
        }
    }
}
