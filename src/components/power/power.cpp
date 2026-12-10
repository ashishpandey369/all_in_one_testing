#include "power.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/lora/lora_radio.h"
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

namespace {
    Adafruit_NeoPixel statusLed(RGB_LED_COUNT, PIN_RGB_LED, NEO_GRB + NEO_KHZ800);

    bool isDisplayAsleep = false;
    bool waitForReleaseAfterBoot = false;
    bool btnWasPressed = false;
    uint32_t btnPressStartMs = 0;

    void setStatusColor(uint8_t r, uint8_t g, uint8_t b)
    {
        statusLed.setPixelColor(0, statusLed.Color(r, g, b));
        statusLed.show();
    }

    inline bool isPowerButtonPressed()
    {
        // SW1 pulls GPIO44 LOW through D2 when pressed
        return digitalRead(PIN_POWER_BTN) == LOW;
    }
}

void powerInit()
{
    // Keep latch OFF until 3-second hold is confirmed
    powerLatchOff();

    // Enable internal pull-up as a safety net alongside external 10k pull-up (R6)
    // so an unplugged/floating GPIO 38 never triggers a false 3s shutdown.
    pinMode(PIN_POWER_BTN, INPUT_PULLUP);

    statusLed.begin();
    statusLed.setBrightness(40);
    setStatusColor(0, 0, 0);

    // If button is NOT pressed at boot, the board was powered via USB-C for debugging
    if (!isPowerButtonPressed()) {
        powerLatchOn();
        setStatusColor(0, 40, 0); // Dim green: USB boot
        return;
    }

    // Button IS pressed: require continuous 3-second hold to latch power ON
    uint32_t startMs = millis();
    while (isPowerButtonPressed()) {
        uint32_t elapsed = millis() - startMs;

        if (elapsed >= POWER_HOLD_ON_MS) {
            powerLatchOn();
            setStatusColor(0, 255, 0); // Bright green: latched ON!
            waitForReleaseAfterBoot = true;
            return;
        }

        // Visual feedback while holding (pulsing amber)
        uint8_t pulse = (elapsed / 10) % 255;
        setStatusColor(pulse, pulse / 2, 0);
        delay(20);
    }

    // Released before 3 seconds: keep latch OFF.
    // On battery power, the circuit cuts power immediately when SW1 is released.
    setStatusColor(0, 0, 0);
    powerLatchOff();

    // If still powered (e.g., USB cable connected), wait in low-power halt
    while (true) {
        delay(100);
    }
}

void powerShutdown()
{
    Serial.println("[POWER] Shutting down (3s hold detected)...");

    // Indicate shutdown complete (solid red until user releases button)
    setStatusColor(255, 0, 0);

    audioAmpMute();
    displaySleep();

    // Release hardware latch (on battery, power cuts the instant SW1 is released)
    powerLatchOff();

    // Wait for the user to release SW1
    while (isPowerButtonPressed()) {
        delay(20);
    }

    // If still powered here, USB cable is supplying power.
    // Turn LED off and allow another 3s hold on SW1 to reboot (simulate power-on).
    setStatusColor(0, 0, 0);
    Serial.println("[POWER] Latched OFF. (On USB: hold SW1 3s to turn back ON)");

    while (true) {
        if (isPowerButtonPressed()) {
            uint32_t t0 = millis();
            while (isPowerButtonPressed()) {
                uint32_t elapsed = millis() - t0;
                if (elapsed >= POWER_HOLD_ON_MS) {
                    ESP.restart();
                }
                uint8_t pulse = (elapsed / 10) % 255;
                setStatusColor(pulse, pulse / 2, 0);
                delay(20);
            }
            setStatusColor(0, 0, 0);
        }
        delay(50);
    }
}

bool powerIsDisplayAsleep()
{
    return isDisplayAsleep;
}

void powerUpdate()
{
    static int lastRawBtn = -1;
    static const uint8_t blLevels[] = {65, 100, 35, 15, 0}; // 0 = Display Sleep
    static int blIdx = 0;

    int rawBtn = digitalRead(PIN_POWER_BTN);
    if (rawBtn != lastRawBtn) {
        lastRawBtn = rawBtn;
        Serial.printf("[POWER] SW1(GPIO %d) = %s\n",
                      PIN_POWER_BTN, rawBtn == LOW ? "PRESSED" : "RELEASED");
    }

    bool pressed = (rawBtn == LOW);

    // Ignore the initial boot hold until the user lets go of SW1
    if (waitForReleaseAfterBoot) {
        if (!pressed) {
            waitForReleaseAfterBoot = false;
            setStatusColor(0, 40, 0); // Back to idle green
        }
        return;
    }

    if (pressed && !btnWasPressed) {
        // Fresh button press
        btnWasPressed = true;
        btnPressStartMs = millis();
    } else if (pressed && btnWasPressed) {
        // Button is being held
        uint32_t heldMs = millis() - btnPressStartMs;

        if (heldMs >= POWER_HOLD_OFF_MS) {
            powerShutdown();
        } else if (heldMs > 300) {
            // Show red warning while holding towards 3s power-off
            setStatusColor(200, 30, 0);
        }
    } else if (!pressed && btnWasPressed) {
        // Button released before 3 seconds
        uint32_t heldMs = millis() - btnPressStartMs;
        btnWasPressed = false;

        if (heldMs >= POWER_DEBOUNCE_MS) {
            // Short press: cycle Display Brightness (65% -> 100% -> 35% -> 15% -> Sleep -> 65%)
            blIdx = (blIdx + 1) % 5;
            uint8_t nextPct = blLevels[blIdx];
            if (nextPct == 0) {
                isDisplayAsleep = true;
                displaySleep();
                setStatusColor(0, 0, 30); // Dim blue: screen sleeping
                Serial.println("[DISPLAY] Brightness -> 0% (Sleep)");
            } else {
                if (isDisplayAsleep) {
                    isDisplayAsleep = false;
                    displayWake();
                }
                displaySetBrightnessPct(nextPct);
                displayShowLoraStatus(loraGetSelfId(), loraGetOnlineCount(), "RX", nextPct);
                setStatusColor(0, 40, 0); // Dim green: active
                Serial.printf("[DISPLAY] Brightness -> %u%%\n", nextPct);
            }
        }
    }
}
