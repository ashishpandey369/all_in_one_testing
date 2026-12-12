#ifndef WIFI_AUDIO_H
#define WIFI_AUDIO_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Start Wi-Fi (connects to local router or falls back to SoftAP "PocketNode-Audio")
 *        and start the HTTP + WebSocket LoRa RX Monitor (audio + data packets received via LoRa).
 * @return Pointer to static IP string (e.g. "192.168.4.1") to show on display.
 */
const char *wifiAudioInit();

/**
 * @brief Push decoded 16 kHz 16-bit mono PCM samples received OVER LORA into the Wi-Fi listener buffer.
 *        (Mic audio is NOT pushed directly to Wi-Fi.)
 */
void wifiAudioPushSamples(const int16_t *monoSamples, size_t sampleCount);

/**
 * @brief Queue a received LoRa text/data packet to show on connected Wi-Fi listener browsers.
 */
void wifiLoraPushRxText(const char *msg, float rssi, float snr);

/**
 * @brief Update self device ID & online LoRa peer count shown in the Wi-Fi monitor UI.
 */
void wifiLoraPushStatus(const char *selfId, int onlineCount, const char *peerList);

/**
 * @brief Clear ESP32 RX ring buffer and send CTRL:PRIME to browser BEFORE new burst samples arrive.
 */
void wifiLoraResetRxStream();

/**
 * @brief Send control command ("CTRL:PRIME" or "CTRL:PLAY") to mobile Wi-Fi audio player.
 */
void wifiLoraPushControl(const char *ctrl);

/**
 * @brief Handle HTTP + WebSocket clients (runs on Core 0 task).
 */
void wifiAudioUpdate();

/**
 * @brief Returns number of Wi-Fi listener clients currently connected.
 */
uint8_t wifiAudioClientCount();

#endif // WIFI_AUDIO_H
