#ifndef LORA_RADIO_H
#define LORA_RADIO_H

#include <stddef.h>
#include <stdint.h>

class SPIClass;

/**
 * @brief Initialize RA-02 (SX1278 433 MHz) on SPI3 with DIO0 + DIO1 interrupts
 *        and configure PTT button (GPIO 0).
 * @return true if SX1278 responded on SPI3, false if module is not connected.
 */
bool loraInit();

/**
 * @brief Poll RX interrupt flag, process incoming LoRa packets, and monitor PTT button.
 */
void loraUpdate();

/**
 * @brief Transmit a text/SOS packet over LoRa and immediately return to RX mode.
 */
bool loraSendText(const char *msg);

/**
 * @brief Transmit a binary voice/data frame over LoRa.
 */
bool loraSendBinary(const uint8_t *data, size_t len);

/**
 * @brief Compress 8 kHz 16-bit PCM into 4-bit IMA-ADPCM chunks and transmit over LoRa.
 */
bool loraSendVoicePcm8k(const int16_t *pcm8k, size_t sampleCount);

/**
 * @brief Returns true if RA-02 LoRa hardware initialized successfully.
 */
bool loraIsReady();

/**
 * @brief Returns false if the most recent LoRa TX timed out or failed.
 */
bool loraIsTxOk();

/**
 * @brief Returns this device's auto-generated unique ID (e.g., "NODE-CFF4") from eFuse MAC.
 */
const char *loraGetSelfId();

/**
 * @brief Returns number of other LoRa Pocket Nodes currently detected online (0, 1, ...).
 */
int loraGetOnlineCount();

/**
 * @brief Print self ID and all currently online peers to Serial Monitor.
 */
void loraPrintPeers();

/**
 * @brief Initialize shared SPI3 bus once (safe to call multiple times) and return it.
 */
SPIClass &loraGetSpiBus();

/**
 * @brief Temporarily put LoRa in standby & deselect CS while probing SD on SPI3.
 */
void loraPauseForSpiBus(bool pause);

#endif // LORA_RADIO_H
