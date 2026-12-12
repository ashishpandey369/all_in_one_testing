#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>

// ==============================================================================
// DRIVER SELECTION FOR KMR-TM28028-SPI (240x320)
// ------------------------------------------------------------------------------
// Model: KMR-TM28028-SPI is an ILI9341-based display!
// ==============================================================================
#define USE_ILI9341
// #define USE_ST7789

// Core display functions
void displayInit();
void displayFill(uint16_t color);
void displayPrintDiagnostics();
bool displaySelfCheck(uint8_t *rdMode = nullptr, uint8_t *rdPixFmt = nullptr, uint8_t *rdSelfDiag = nullptr);
void displayShowHi();

// Backlight & Sleep Control via BC547 Transistor on GPIO 7
void backlightInit();
void setBacklight(uint8_t brightness);
void displaySetBrightnessPct(uint8_t pct);
uint8_t displayGetBrightnessPct();
void displaySleep();
void displayWake();

// Complete interactive test routine for BC547 brightness & sleep
void runBrightnessTransistorTest();

// Non-blocking brightness cycle (100% -> 70% -> 50% -> 25% -> 10%)
// Pauses automatically while the display is in sleep mode.
void updateBrightnessTest(bool isAsleep);

// Status item for the 2-column component dashboard
struct ComponentStatusItem {
    const char *name;
    bool ok;
    char status[14];
};

// Draw/refresh the 2-column green/red component status dashboard
void displayShowComponentGrid(const char *selfId, uint8_t brightnessPct,
                              const ComponentStatusItem *items, int count,
                              bool forceRedraw = false);

// Render offline ESP-SR voice recognition status and detected English words
// alertLevel: 0 = normal listening, 1 = pending confirmation (yellow/orange), 2 = confirmed SOS (red)
void displayShowVoiceText(const char *detectedText, const char *statusText, uint8_t alertLevel = 0);

// Update LoRa / Identity / Online Peer Count / Brightness banner on screen
void displayShowLoraStatus(const char *selfId, int onlineCount, const char *loraInfo, uint8_t brightnessPct);

#endif // DISPLAY_H
