#include "display.h"
#include "pins.h"

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>

#if defined(USE_ST7789)
#include <Adafruit_ST7789.h>
#else
#include <Adafruit_ILI9341.h>
#endif

namespace
{
// Standard 16-bit 565 RGB Color definitions
constexpr uint16_t COLOR_BLACK    = 0x0000;
constexpr uint16_t COLOR_WHITE    = 0xFFFF;
constexpr uint16_t COLOR_RED      = 0xF800;
constexpr uint16_t COLOR_GREEN    = 0x07E0;
constexpr uint16_t COLOR_BLUE     = 0x001F;
constexpr uint16_t COLOR_YELLOW   = 0xFFE0;
constexpr uint16_t COLOR_CYAN     = 0x07FF;
constexpr uint16_t COLOR_MAGENTA  = 0xF81F;
constexpr uint16_t COLOR_NAVY     = 0x000F;
constexpr uint16_t COLOR_DARKGRAY = 0x39E7;

#if defined(USE_ST7789)
Adafruit_ST7789 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
#else
Adafruit_ILI9341 tft(PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
#endif

uint8_t currentBrightnessPct = 65; // Safe default (65%) avoids USB/BD140 brownouts
}

void backlightInit()
{
    // Setup LEDC PWM pin for BC547 backlight control (Arduino-ESP32 v3 API)
    ledcAttach(PIN_TFT_BL, TFT_PWM_FREQ, TFT_PWM_RES);
    displaySetBrightnessPct(65);
}

void setBacklight(uint8_t brightness)
{
    ledcWrite(PIN_TFT_BL, brightness);
    currentBrightnessPct = (uint8_t)(((uint16_t)brightness * 100U + 127U) / 255U);
}

void displaySetBrightnessPct(uint8_t pct)
{
    if (pct > 100) pct = 100;
    currentBrightnessPct = pct;
    uint8_t pwm = (uint8_t)(((uint16_t)pct * 255U) / 100U);
    ledcWrite(PIN_TFT_BL, pwm);
}

uint8_t displayGetBrightnessPct()
{
    return currentBrightnessPct;
}

void displaySleep()
{
    // 1. Cut backlight immediately via BC547
    ledcWrite(PIN_TFT_BL, 0);

    // 2. Send sleep command to ILI9341 controller (drops controller power to ~10 µA)
#if !defined(USE_ST7789)
    tft.sendCommand(ILI9341_SLPIN);
#else
    tft.sendCommand(0x10); // ST7789 Sleep In
#endif
    delay(5);
}

void displayWake()
{
    // 1. Send sleep out command to controller
#if !defined(USE_ST7789)
    tft.sendCommand(ILI9341_SLPOUT);
#else
    tft.sendCommand(0x11); // ST7789 Sleep Out
#endif
    delay(120); // Required by datasheet for voltage booster stabilization

    // 2. Restore configured brightness percentage
    if (currentBrightnessPct == 0) {
        currentBrightnessPct = 65;
    }
    displaySetBrightnessPct(currentBrightnessPct);
}

void displayInit()
{
    // Hardware reset pulse: forces the ILI9341 to fully clear its registers
    pinMode(PIN_TFT_RST, OUTPUT);
    digitalWrite(PIN_TFT_RST, HIGH);
    delay(20);
    digitalWrite(PIN_TFT_RST, LOW);
    delay(100);
    digitalWrite(PIN_TFT_RST, HIGH);
    delay(150);

    // Initialize SPI bus on ESP32-S3 pins
    SPI.begin(PIN_TFT_SCK, PIN_TFT_MISO, PIN_TFT_MOSI, -1);

#if defined(USE_ST7789)
    Serial.println("[DISPLAY] Initializing with ST7789 driver (240x320)...");
    tft.init(240, 320);
    tft.setRotation(3);
#else
    Serial.println("[DISPLAY] Initializing with ILI9341 driver (240x320)...");
    tft.begin(16000000); // 16 MHz
    tft.setRotation(3);
#endif

    tft.fillScreen(COLOR_BLACK);
    backlightInit();
}

void displayFill(uint16_t color)
{
    tft.fillScreen(color);
}

void displayPrintDiagnostics()
{
    Serial.println("\n--- Display SPI Diagnostics ---");
#if defined(USE_ST7789)
    Serial.println("Driver active: ST7789 (Adafruit_ST7789)");
#else
    Serial.println("Driver active: ILI9341 (Adafruit_ILI9341)");
    uint8_t x = tft.readcommand8(ILI9341_RDMODE);
    Serial.print("Display Power Mode: 0x"); Serial.println(x, HEX);
    x = tft.readcommand8(ILI9341_RDMADCTL);
    Serial.print("MADCTL Mode:        0x"); Serial.println(x, HEX);
    x = tft.readcommand8(ILI9341_RDPIXFMT);
    Serial.print("Pixel Format:       0x"); Serial.println(x, HEX);
    x = tft.readcommand8(ILI9341_RDIMGFMT);
    Serial.print("Image Format:       0x"); Serial.println(x, HEX);
    x = tft.readcommand8(ILI9341_RDSELFDIAG);
    Serial.print("Self Diagnostic:    0x"); Serial.println(x, HEX);
#endif
    Serial.print("Assigned Pins from pins.h: SCK="); Serial.print(PIN_TFT_SCK);
    Serial.print(", MOSI="); Serial.print(PIN_TFT_MOSI);
    Serial.print(", MISO="); Serial.print(PIN_TFT_MISO);
    Serial.print(", CS="); Serial.print(PIN_TFT_CS);
    Serial.print(", DC="); Serial.print(PIN_TFT_DC);
    Serial.print(", RST="); Serial.print(PIN_TFT_RST);
    Serial.print(", BL="); Serial.println(PIN_TFT_BL);
    Serial.println("--------------------------------\n");
}

bool displaySelfCheck(uint8_t *rdMode, uint8_t *rdPixFmt, uint8_t *rdSelfDiag)
{
#if defined(USE_ST7789)
    if (rdMode) *rdMode = 0;
    if (rdPixFmt) *rdPixFmt = 0;
    if (rdSelfDiag) *rdSelfDiag = 0;
    return true; // ST7789 3-wire/write-only modules often omit MISO readback
#else
    uint8_t mode = tft.readcommand8(ILI9341_RDMODE);
    uint8_t pix  = tft.readcommand8(ILI9341_RDPIXFMT);
    uint8_t diag = tft.readcommand8(ILI9341_RDSELFDIAG);

    if (rdMode) *rdMode = mode;
    if (rdPixFmt) *rdPixFmt = pix;
    if (rdSelfDiag) *rdSelfDiag = diag;

    // After tft.begin(), ILI9341 reports Pixel Format 0x55 (RGB565) and non-floating RDMODE
    return (pix == 0x55) || (mode != 0x00 && mode != 0xFF);
#endif
}

static void drawStatusScreen(const char *stateTitle, const char *detail, int pct, uint16_t bgColor, uint16_t cardColor)
{
    tft.fillScreen(bgColor);

    // Header banner
    tft.fillRect(10, 10, tft.width() - 20, 36, cardColor);
    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(2);
    tft.setCursor(20, 20);
    tft.print("BC547 BACKLIGHT TEST");

    // Center card
    tft.fillRoundRect(20, 56, tft.width() - 40, 160, 8, COLOR_DARKGRAY);
    tft.drawRoundRect(20, 56, tft.width() - 40, 160, 8, COLOR_WHITE);

    tft.setTextColor(COLOR_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(35, 75);
    tft.print(stateTitle);

    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(2);
    tft.setCursor(35, 110);
    tft.print(detail);

    // Big percentage display
    tft.setTextColor(COLOR_CYAN);
    tft.setTextSize(4);
    tft.setCursor(35, 150);
    tft.print(pct);
    tft.print("%");
}

void runBrightnessTransistorTest()
{
    const int pctSteps[]     = {100, 70, 50, 25, 10};
    const uint8_t pwmSteps[] = {255, 179, 128, 64, 26};

    for (int i = 0; i < 5; i++) {
        Serial.printf(">>> Brightness: %d%% for 3 seconds\n", pctSteps[i]);
        drawStatusScreen("BRIGHTNESS TEST", "Hold SW1 3s = Power OFF", pctSteps[i], COLOR_NAVY, COLOR_BLUE);
        setBacklight(pwmSteps[i]);
        delay(3000);
    }
}

void updateBrightnessTest(bool isAsleep)
{
    static const int pctSteps[]     = {100, 70, 50, 25, 10};
    static const uint8_t pwmSteps[] = {255, 179, 128, 64, 26};
    static const uint16_t cardColors[] = {COLOR_GREEN, COLOR_BLUE, COLOR_BLUE, COLOR_BLUE, COLOR_RED};

    static int stepIndex = 0;
    static uint32_t lastStepMs = 0;
    static bool initialized = false;
    static bool wasAsleep = false;

    if (isAsleep) {
        wasAsleep = true;
        return; // Do not update display or backlight while sleeping
    }

    uint32_t now = millis();

    // Immediately redraw & restore current brightness when waking from sleep or on first run
    if (!initialized || wasAsleep || (now - lastStepMs >= 3000)) {
        if (initialized && !wasAsleep) {
            stepIndex = (stepIndex + 1) % 5;
        }
        initialized = true;
        wasAsleep = false;
        lastStepMs = now;

        Serial.printf(">>> [BRIGHTNESS] %d%% (PWM %d/255) | Short-press SW1: Sleep/Wake | Hold 3s: OFF\n",
                      pctSteps[stepIndex], pwmSteps[stepIndex]);
        drawStatusScreen("BRIGHTNESS CYCLE", "Short SW1: Sleep/Wake", pctSteps[stepIndex], COLOR_NAVY, cardColors[stepIndex]);
        setBacklight(pwmSteps[stepIndex]);
    }
}

void displayShowHi()
{
    const char message[] = "HI";

    tft.fillScreen(COLOR_BLACK);
    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(4);

    int16_t x1 = 0;
    int16_t y1 = 0;
    uint16_t textWidth = 0;
    uint16_t textHeight = 0;

    tft.getTextBounds(message, 0, 0, &x1, &y1, &textWidth, &textHeight);

    const int16_t x = (tft.width() - textWidth) / 2 - x1;
    const int16_t y = (tft.height() - textHeight) / 2 - y1;

    tft.setCursor(x, y);
    tft.print(message);
}

void displayShowVoiceText(const char *detectedText, const char *statusText, uint8_t alertLevel)
{
    static uint8_t lastAlertLevel = 255;

    uint16_t bgColor     = COLOR_NAVY;
    uint16_t bannerColor = COLOR_BLUE;
    uint16_t borderColor = COLOR_CYAN;
    uint16_t titleColor  = COLOR_GREEN;

    if (alertLevel == 1) {
        bgColor     = COLOR_BLACK;
        bannerColor = COLOR_YELLOW;
        borderColor = COLOR_YELLOW;
        titleColor  = COLOR_YELLOW;
    } else if (alertLevel == 2) {
        bgColor     = COLOR_RED;
        bannerColor = COLOR_BLACK;
        borderColor = COLOR_WHITE;
        titleColor  = COLOR_RED;
    }

    // Only redraw the full background & frame when alertLevel changes (eliminates screen glitch/flicker)
    if (alertLevel != lastAlertLevel) {
        lastAlertLevel = alertLevel;
        tft.fillScreen(bgColor);

        tft.fillRect(10, 10, tft.width() - 20, 34, bannerColor);
        tft.setTextColor(alertLevel == 1 ? COLOR_BLACK : COLOR_WHITE);
        tft.setTextSize(2);
        tft.setCursor(18, 19);
        tft.print(alertLevel == 2 ? "!! EMERGENCY SOS !!" : "OFFLINE VOICE (ESP-SR)");

        tft.fillRoundRect(14, 88, tft.width() - 28, 132, 8, COLOR_DARKGRAY);
        tft.drawRoundRect(14, 88, tft.width() - 28, 132, 8, borderColor);

        tft.setTextColor(titleColor);
        tft.setTextSize(2);
        tft.setCursor(24, 104);
        tft.print(alertLevel == 2 ? "CONFIRMED:" : "Detected:");
    }

    // Update only the status line & result text area cleanly
    tft.fillRect(14, 54, tft.width() - 28, 26, bgColor);
    tft.setTextColor(alertLevel == 2 ? COLOR_WHITE : COLOR_YELLOW);
    tft.setTextSize(2);
    tft.setCursor(16, 58);
    tft.print(statusText ? statusText : "Listening...");

    tft.fillRect(22, 132, tft.width() - 44, 76, COLOR_DARKGRAY);
    tft.setTextColor(COLOR_WHITE);
    tft.setTextSize(2);
    tft.setCursor(24, 138);
    tft.print(detectedText && detectedText[0] ? detectedText : "Listening...");
}

void displayShowLoraStatus(const char *selfId, int onlineCount, const char *loraInfo, uint8_t brightnessPct)
{
    // Render compact status footer at bottom of screen without full-screen flicker
    tft.fillRect(10, 224, tft.width() - 20, 14, COLOR_NAVY);
    tft.setTextColor(onlineCount > 0 ? COLOR_GREEN : COLOR_CYAN);
    tft.setTextSize(1);
    tft.setCursor(14, 227);
    tft.printf("%s | Online:%d | BL:%u%% | %s",
               selfId ? selfId : "NODE",
               onlineCount,
               brightnessPct,
               loraInfo ? loraInfo : "RX");
}
