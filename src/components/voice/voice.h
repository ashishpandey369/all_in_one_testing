#ifndef VOICE_H
#define VOICE_H

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Initialize full-duplex I2S (INMP441 Mic RX + MAX98357A DAC TX on BCLK=42, LRC=41)
 *        and start Espressif offline ESP-SR + speaker playback task.
 * @return true if ESP-SR initialized successfully, false otherwise.
 */
bool voiceInit();

/**
 * @brief Poll for newly recognized English voice commands and update the display.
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
 * @brief Start recording 8 kHz 16-bit PCM from INMP441 for LoRa walkie-talkie TX (max 4s).
 */
void voiceStartLoraRecord();

/**
 * @brief Stop recording and return pointer + sample count of recorded 8 kHz PCM buffer.
 */
const int16_t *voiceStopLoraRecord(size_t *outSamples, int32_t *outRawPeak = nullptr);

/**
 * @brief Returns true if offline ESP-SR voice commands are active (false = direct I2S mic fallback).
 */
bool voiceIsEspSrActive();

/**
 * @brief Returns true while PTT voice recording for LoRa is in progress.
 */
bool voiceIsRecordingForLora();

/**
 * @brief Push decoded 16 kHz 16-bit mono PCM samples into the MAX98357A speaker buffer.
 */
void voicePushSpeakerSamples(const int16_t *pcm16k, size_t sampleCount);

/**
 * @brief Start draining buffered speaker samples to MAX98357A (unmutes GPIO 46 -> plays -> auto-mutes).
 */
void voiceStartSpeakerPlayback();

/**
 * @brief Play a soft chime on MAX98357A to verify DAC + speaker wiring (works anytime).
 */
void voicePlayBeep(uint16_t freqHz = 880, uint16_t durationMs = 120);

/**
 * @brief Set/get MAX98357A software volume percentage (10..100, default 35%).
 */
void voiceSetSpeakerVolume(uint8_t pct);
uint8_t voiceGetSpeakerVolume();

#endif // VOICE_H
