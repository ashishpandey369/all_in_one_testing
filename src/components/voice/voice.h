#ifndef VOICE_H
#define VOICE_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Initialize INMP441 I2S microphone and Espressif offline ESP-SR engine.
 * @return true if ESP-SR initialized successfully, false otherwise.
 */
bool voiceInit();

/**
 * @brief Poll for newly recognized English voice commands and update the display.
 *        Safe to call from loop() alongside powerUpdate().
 */
void voiceUpdate(bool isDisplayAsleep);

/**
 * @brief Returns true if INMP441 + ESP-SR voice engine is active.
 */
bool voiceIsRunning();

/**
 * @brief Returns the most recent raw audio peak measured from INMP441.
 */
int32_t voiceGetLastRawPeak();

/**
 * @brief Start recording 8 kHz 4-bit IMA-ADPCM audio from INMP441 for LoRa TX (max ~4s).
 */
void voiceStartLoraRecord();

/**
 * @brief Stop recording and return pointer + byte count of recorded IMA-ADPCM buffer.
 */
const uint8_t *voiceStopLoraRecord(size_t *outBytes);

/**
 * @brief Returns true while PTT voice recording for LoRa is in progress.
 */
bool voiceIsRecordingForLora();

#endif // VOICE_H
