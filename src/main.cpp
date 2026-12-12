#include <Arduino.h>
#include <esp_system.h>
#include "pins.h"
#include "components/power/power.h"
#include "components/display/display.h"
#include "components/voice/voice.h"
#include "components/wifi_audio/wifi_audio.h"
#include "components/lora/lora_radio.h"
#include "components/diagnostics/diagnostics.h"

static bool voiceReady = false;

static const char *resetReasonStr(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:  return "POWERON";
        case ESP_RST_SW:       return "SW_RESET";
        case ESP_RST_PANIC:    return "PANIC";
        case ESP_RST_INT_WDT:  return "INT_WDT (TG1)";
        case ESP_RST_TASK_WDT: return "TASK_WDT";
        case ESP_RST_WDT:      return "WDT";
        case ESP_RST_BROWNOUT: return "BROWNOUT (LOW 5V/3.3V!)";
        default:               return "OTHER";
    }
}

void setup()
{
    // 1. Enforce 3-second hold to latch system power ON (must run first!)
    powerInit();

    // 2. Mute the MAX98357A audio amplifier immediately at boot
    audioAmpMute();

    Serial.begin(115200);
    uint32_t serialWaitStart = millis();
    while (!Serial && (millis() - serialWaitStart < 1500)) {
        delay(10);
    }
    delay(150);

    Serial.println();
    Serial.println("===============================================================");
    Serial.println("   POCKET NODE — ESP32-S3 N16R8 (4 ACTIVE COMPONENTS)");
    Serial.println("===============================================================");
    Serial.printf(" [RESET]     Reason: %s (%d)\n", resetReasonStr(esp_reset_reason()), (int)esp_reset_reason());
    Serial.printf(" [DEVICE ID] Auto Identity: %s (from eFuse MAC)\n", loraGetSelfId());
    Serial.printf(" [POWER]     BTN: GPIO %d  LATCH: GPIO %d (Tap=Brightness | Hold 3s=OFF)\n",
                  PIN_POWER_BTN, PIN_POWER_LATCH);
    Serial.printf(" [DISPLAY]   SCK:%d  MOSI:%d  MISO:%d  CS:%d  DC:%d  RST:%d  BL:%d (65%%)\n",
                  PIN_TFT_SCK, PIN_TFT_MOSI, PIN_TFT_MISO, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST, PIN_TFT_BL);
    Serial.printf(" [LORA]      CS:%d  RST:%d  DIO0:%d  DIO1:%d  PTT:GPIO %d\n",
                  PIN_LORA_CS, PIN_LORA_RST, PIN_LORA_DIO0, PIN_LORA_DIO1, PIN_PTT);
    Serial.printf(" [VOICE MIC] BCLK:%d  WS/LRC:%d  SD:%d (INMP441 -> LoRa Voice + ESP-SR)\n",
                  PIN_I2S_BCLK, PIN_I2S_LRC, PIN_MIC_SD);
    Serial.printf(" [PSRAM]     %s (%u bytes free)\n",
                  psramFound() ? "OK" : "MISSING", ESP.getFreePsram());
    Serial.println("===============================================================");

    // 3. Init active 4 components cleanly (Display @ 65% BL, LoRa, Wi-Fi LoRa-RX, Mic+ESP-SR)
    displayInit();
    displayPrintDiagnostics();

    loraInit();
    const char *wifiIp = wifiAudioInit();
    voiceReady = voiceInit();

    if (!voiceReady) {
        Serial.println("Voice init failed -> brightness test mode.");
    } else {
        voicePlayBeep(1046, 100); // Soft boot chime on MAX98357A so user hears DAC works
    }

    // 4. Probe all 14 components at boot and render the 2-column Green/Red status dashboard
    diagnosticsRunAll();
    char urlBuf[32];
    snprintf(urlBuf, sizeof(urlBuf), "http://%s", wifiIp);
    displayShowVoiceText(urlBuf, "BG Ready", 0);
    displayShowLoraStatus(loraGetSelfId(), loraGetOnlineCount(), loraIsReady() ? "RX" : "NoLoRa", displayGetBrightnessPct());
    Serial.flush();

    Serial.println("Controls:");
    Serial.println("  SW1 (GPIO 38) Short-Press -> Cycle TFT Brightness (65% -> 100% -> 35% -> 15% -> Sleep)");
    Serial.println("  SW1 (GPIO 38) Hold 3s     -> Power OFF");
    Serial.println("  PTT (GPIO 0)  Short Tap   -> Send LoRa Text Ping");
    Serial.println("  PTT (GPIO 0)  Hold & Talk -> Record INMP441 Mic & Send Voice over LoRa");
    Serial.printf("  Wi-Fi (http://%s)       -> Listen ONLY to LoRa RX (Audio + Data)\n", wifiIp);
}

void loop()
{
    powerUpdate();
    diagnosticsHandleSerial();
    wifiAudioUpdate();
    loraUpdate();
    if (voiceReady) {
        voiceUpdate(powerIsDisplayAsleep());
    }
    diagnosticsUpdateDashboard(powerIsDisplayAsleep());
    delay(1);
}
