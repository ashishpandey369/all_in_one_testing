#include "voice.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/lora/lora_radio.h"

#include <Arduino.h>
#include <esp_partition.h>
#include "ESP_I2S.h"
#include "ESP_SR.h"

namespace {
    I2SClass i2sMic;

    // Software AGC + DC blocker for 32-bit INMP441 audio
    float agcGain = 4.0f;
    float dcPrevX = 0.0f;
    float dcPrevY = 0.0f;
    volatile int32_t lastRawPeak = 0;
    volatile int32_t lastBoostedPeak = 0;
    uint32_t lastMicLogMs = 0;
    int32_t i2sReadBuf[1024]; // Up to 512 stereo 32-bit frames (4096 bytes)

    // 8 kHz 4-bit IMA-ADPCM buffer for LoRa voice TX (~4 seconds @ 4 KB/s)
    constexpr size_t LORA_ADPCM_MAX_BYTES = 16000;
    uint8_t loraAdpcmBuf[LORA_ADPCM_MAX_BYTES];
    volatile bool recordingForLora = false;
    size_t adpcmWriteBytes = 0;
    bool adpcmHighNibble = false;
    uint8_t adpcmDecimToggle = 0;
    int32_t adpcmPred = 0;
    int adpcmStepIdx = 0;
    portMUX_TYPE recordMux = portMUX_INITIALIZER_UNLOCKED;

    const int8_t IMA_INDEX_TABLE[16] = {
        -1, -1, -1, -1, 2, 4, 6, 8,
        -1, -1, -1, -1, 2, 4, 6, 8
    };
    const uint16_t IMA_STEP_TABLE[89] = {
        7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
        50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230,
        253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
        1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327,
        3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487,
        12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
    };

    inline uint8_t imaEncodeSample(int16_t sample)
    {
        int32_t diff = (int32_t)sample - adpcmPred;
        uint8_t nibble = 0;
        if (diff < 0) {
            nibble = 8;
            diff = -diff;
        }
        int32_t step = IMA_STEP_TABLE[adpcmStepIdx];
        int32_t delta = step >> 3;
        if (diff >= step) { nibble |= 4; diff -= step; delta += step; }
        step >>= 1;
        if (diff >= step) { nibble |= 2; diff -= step; delta += step; }
        step >>= 1;
        if (diff >= step) { nibble |= 1; delta += step; }

        if (nibble & 8) adpcmPred -= delta;
        else            adpcmPred += delta;

        if (adpcmPred > 32767) adpcmPred = 32767;
        else if (adpcmPred < -32768) adpcmPred = -32768;

        adpcmStepIdx += IMA_INDEX_TABLE[nibble];
        if (adpcmStepIdx < 0) adpcmStepIdx = 0;
        else if (adpcmStepIdx > 88) adpcmStepIdx = 88;
        return nibble & 0x0F;
    }

    enum {
        SR_CMD_SOS = 0,
        SR_CMD_CANCEL,
        SR_CMD_TURN_ON_LIGHT,
        SR_CMD_TURN_OFF_LIGHT,
        SR_CMD_TURN_RED,
        SR_CMD_TURN_GREEN,
        SR_CMD_TURN_BLUE,
        SR_CMD_PLAY_MUSIC,
        SR_CMD_NEXT_SONG,
        SR_CMD_PAUSE_PLAYING,
        SR_CMD_START_FAN,
        SR_CMD_STOP_FAN,
        SR_CMD_GO_DARK,
    };

    // MultiNet English commands with verified phonemes + natural-speed & accent variants
    // Watch Serial Monitor to see which variant label matches your voice best!
    static const sr_cmd_t sr_commands[] = {
        {SR_CMD_SOS,            "Help me SOS (v1 std)",  "hfLP Mm fS b fS"},
        {SR_CMD_SOS,            "Help me SOS (v2 fast)", "hfLP Mm fSbfS"},
        {SR_CMD_SOS,            "Help me SOS (v3 aw)",   "hfLP Mm fS e S"},
        {SR_CMD_SOS,            "Help me SOS (v4 alt)",  "hfLP Mm aS b aS"},
        {SR_CMD_SOS,            "Help me SOS (v5 soft)", "hfLP Mm fS bZ"},
        {SR_CMD_CANCEL,         "Cancel",                "KaNScL"},
        {SR_CMD_TURN_ON_LIGHT,  "Turn On the Light",  "TkN nN jc LiT"},
        {SR_CMD_TURN_ON_LIGHT,  "Turn On Light",      "TkN nN LiT"},
        {SR_CMD_TURN_OFF_LIGHT, "Turn Off the Light", "TkN eF jc LiT"},
        {SR_CMD_TURN_OFF_LIGHT, "Turn Off Light",     "TkN eF LiT"},
        {SR_CMD_TURN_RED,       "Turn Red",           "TkN RfD"},
        {SR_CMD_TURN_GREEN,     "Turn Green",         "TkN GRmN"},
        {SR_CMD_TURN_BLUE,      "Turn Blue",          "TkN BLo"},
        {SR_CMD_PLAY_MUSIC,     "Play Music",         "PLd MYoZgK"},
        {SR_CMD_NEXT_SONG,      "Next Song",          "NfKST Sel"},
        {SR_CMD_PAUSE_PLAYING,  "Pause Playing",      "PeZ PLdgl"},
        {SR_CMD_START_FAN,      "Start fan",          "STnRT FaN"},
        {SR_CMD_STOP_FAN,       "Stop fan",           "STnP FaN"},
        {SR_CMD_GO_DARK,        "Go dark",            "Gb DnRK"},
    };

    constexpr uint32_t SOS_CONFIRM_WINDOW_MS = 10000;

    enum SosState : uint8_t {
        SOS_IDLE = 0,
        SOS_PENDING_CONFIRM = 1,
        SOS_TRIGGERED = 2,
    };

    volatile bool hasNewEvent = false;
    volatile bool voiceEngineRunning = false;
    volatile int pendingCmdId = -1;
    char pendingText[SR_CMD_STR_LEN_MAX] = {0};

    SosState sosState = SOS_IDLE;
    uint32_t sosDetectedMs = 0;

    // Read native 32-bit INMP441 frames, extract Left channel, remove DC offset, and apply AGC
    esp_err_t onMicFill(void *arg, void *out, size_t len, size_t *bytes_read, uint32_t timeout_ms)
    {
        size_t totalFrames = len / (2 * sizeof(int16_t));
        size_t outOffset = 0;
        int16_t *outSamples = (int16_t *)out;

        int32_t rawPeak = 0;
        int32_t boostedPeak = 0;

        while (outOffset < totalFrames) {
            size_t chunkFrames = totalFrames - outOffset;
            if (chunkFrames > 512) chunkFrames = 512;

            size_t bytesToRead = chunkFrames * 2 * sizeof(int32_t);
            i2sMic.setTimeout(timeout_ms);
            size_t readBytes = i2sMic.readBytes((char *)i2sReadBuf, bytesToRead);
            size_t gotFrames = readBytes / (2 * sizeof(int32_t));
            if (gotFrames == 0) break;

            // Pass 1: Extract Left channel (INMP441 L/R=GND) + DC blocker + measure peak
            for (size_t i = 0; i < gotFrames; i++) {
                // INMP441 sends 24-bit signed MSB-aligned in 32-bit slot; >> 15 maps to clean 16-bit range
                float x = (float)(i2sReadBuf[i * 2] >> 15);
                float y = x - dcPrevX + 0.995f * dcPrevY;
                dcPrevX = x;
                dcPrevY = y;

                int32_t clean = (int32_t)y;
                outSamples[(outOffset + i) * 2] = (int16_t)clean;
                int32_t ab = clean < 0 ? -clean : clean;
                if (ab > rawPeak) rawPeak = ab;
            }
            outOffset += gotFrames;
        }

        // Smooth AGC on clean DC-free signal
        float projected = rawPeak * agcGain;
        if (projected > 20000.0f && rawPeak > 0) {
            agcGain = 20000.0f / (float)rawPeak;
            if (agcGain < 1.0f) agcGain = 1.0f;
        } else if (rawPeak > 15 && projected < 10000.0f) {
            agcGain *= 1.08f;
            if (agcGain > 24.0f) agcGain = 24.0f;
        }

        // Pass 2: Apply AGC for ESP-SR, and optionally encode 8 kHz 4-bit ADPCM for LoRa PTT TX
        // (Mic audio is NO LONGER streamed directly over Wi-Fi)
        portENTER_CRITICAL(&recordMux);
        bool doRecord = recordingForLora;
        portEXIT_CRITICAL(&recordMux);

        for (size_t i = 0; i < outOffset; i++) {
            int32_t rawClean = outSamples[i * 2];

            if (doRecord) {
                adpcmDecimToggle ^= 1;
                if (adpcmDecimToggle == 0 && adpcmWriteBytes < LORA_ADPCM_MAX_BYTES) {
                    int32_t txSample = rawClean * 4;
                    if (txSample > 32767) txSample = 32767;
                    else if (txSample < -32768) txSample = -32768;

                    uint8_t nib = imaEncodeSample((int16_t)txSample);
                    if (!adpcmHighNibble) {
                        loraAdpcmBuf[adpcmWriteBytes] = nib;
                        adpcmHighNibble = true;
                    } else {
                        loraAdpcmBuf[adpcmWriteBytes] |= (uint8_t)(nib << 4);
                        adpcmWriteBytes++;
                        adpcmHighNibble = false;
                    }
                }
            }

            // AGC-boosted sample for ESP-SR keyword detection
            int32_t boosted = (int32_t)((float)rawClean * agcGain);
            if (boosted > 32767) boosted = 32767;
            else if (boosted < -32768) boosted = -32768;

            outSamples[i * 2]     = (int16_t)boosted;
            outSamples[i * 2 + 1] = 0;

            int32_t ab = boosted < 0 ? -boosted : boosted;
            if (ab > boostedPeak) boostedPeak = ab;
        }

        *bytes_read = outOffset * 2 * sizeof(int16_t);
        lastRawPeak = rawPeak;
        lastBoostedPeak = boostedPeak;
        return (esp_err_t)i2sMic.lastError();
    }

    void onSrEvent(void *arg, sr_event_t event, int command_id, int phrase_id)
    {
        switch (event) {
            case SR_EVENT_WAKEWORD:
            case SR_EVENT_WAKEWORD_CHANNEL:
                sr_set_mode(SR_MODE_COMMAND);
                break;

            case SR_EVENT_COMMAND:
                pendingCmdId = command_id;
                if (phrase_id >= 0 && phrase_id < (int)(sizeof(sr_commands) / sizeof(sr_cmd_t))) {
                    snprintf(pendingText, sizeof(pendingText), "%s", sr_commands[phrase_id].str);
                    Serial.printf("[VOICE] MATCHED phrase_id=%d | cmd_id=%d | label=\"%s\" | phoneme=\"%s\"\n",
                                  phrase_id, command_id, sr_commands[phrase_id].str, sr_commands[phrase_id].phoneme);
                } else {
                    snprintf(pendingText, sizeof(pendingText), "Command #%d", command_id);
                    Serial.printf("[VOICE] MATCHED phrase_id=%d | cmd_id=%d\n", phrase_id, command_id);
                }
                hasNewEvent = true;
                sr_set_mode(SR_MODE_COMMAND);
                break;

            case SR_EVENT_TIMEOUT:
                sr_set_mode(SR_MODE_COMMAND);
                break;

            default:
                break;
        }
    }
}

bool voiceInit()
{
    Serial.println("[VOICE] Initializing INMP441 I2S Mic (+18dB Gain) + Offline ESP-SR...");

    // Safety check: avoid LoadProhibited panic in ESP_SR if 'model' partition (0xD10000) is erased/empty
    const esp_partition_t *modelPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "model");
    if (!modelPart) {
        Serial.println("[VOICE] ERROR: 'model' partition missing! Check board_build.partitions = esp_sr_16.csv.");
        return false;
    }
    uint8_t hdr[16];
    if (esp_partition_read(modelPart, 0, hdr, sizeof(hdr)) == ESP_OK) {
        bool allErased = true;
        for (size_t i = 0; i < sizeof(hdr); i++) {
            if (hdr[i] != 0xFF) { allErased = false; break; }
        }
        if (allErased) {
            Serial.println("[VOICE] ERROR: 'model' partition at 0xD10000 is EMPTY! Flash srmodels.bin to 0xD10000.");
            return false;
        }
    }

    displayShowVoiceText("Listening...", "Starting Voice...", 0);

    i2sMic.setPins(PIN_I2S_BCLK, PIN_I2S_LRC, -1, PIN_MIC_SD);
    i2sMic.setTimeout(1000);

    // Native 32-bit I2S matches INMP441's 24-bit/32-bit frame format (fixes 32768 clipping)
    if (!i2sMic.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO)) {
        Serial.println("[VOICE] ERROR: Failed to start I2S Mic!");
        return false;
    }

    esp_err_t err = sr_start(
        onMicFill,
        nullptr,
        SR_CHANNELS_STEREO,
        SR_MODE_COMMAND,
        sr_commands,
        sizeof(sr_commands) / sizeof(sr_cmd_t),
        onSrEvent,
        nullptr
    );

    if (err != ESP_OK) {
        Serial.printf("[VOICE] ERROR: sr_start() failed (err=0x%x)! Flash srmodels.bin to 0xD10000.\n", err);
        return false;
    }

    Serial.println("[VOICE] Ready! Listening at normal speaking volume...");
    displayShowVoiceText("Listening...", "Ready", 0);
    voiceEngineRunning = true;
    return true;
}

bool voiceIsRunning()
{
    return voiceEngineRunning;
}

int32_t voiceGetLastRawPeak()
{
    return lastRawPeak;
}

void voiceStartLoraRecord()
{
    portENTER_CRITICAL(&recordMux);
    adpcmWriteBytes = 0;
    adpcmHighNibble = false;
    adpcmDecimToggle = 0;
    adpcmPred = 0;
    adpcmStepIdx = 0;
    recordingForLora = true;
    portEXIT_CRITICAL(&recordMux);
}

const uint8_t *voiceStopLoraRecord(size_t *outBytes)
{
    portENTER_CRITICAL(&recordMux);
    recordingForLora = false;
    if (adpcmHighNibble && adpcmWriteBytes < LORA_ADPCM_MAX_BYTES) {
        adpcmWriteBytes++;
        adpcmHighNibble = false;
    }
    size_t count = adpcmWriteBytes;
    portEXIT_CRITICAL(&recordMux);

    if (outBytes) *outBytes = count;
    return loraAdpcmBuf;
}

bool voiceIsRecordingForLora()
{
    return recordingForLora;
}

void voiceUpdate(bool isDisplayAsleep)
{
    if (millis() - lastMicLogMs >= 1500) {
        lastMicLogMs = millis();
        Serial.printf("[MIC] rawPeak=%ld | boostedPeak=%ld | gain=%.1fx\n",
                      (long)lastRawPeak, (long)lastBoostedPeak, agcGain);
    }

    if (sosState == SOS_PENDING_CONFIRM && (millis() - sosDetectedMs >= SOS_CONFIRM_WINDOW_MS)) {
        sosState = SOS_IDLE;
        Serial.println("[SOS] Confirmation timed out -> back to Listening.");
        if (!isDisplayAsleep) {
            displayShowVoiceText("Listening...", "SOS Timed Out", 0);
        }
    }

    if (!hasNewEvent) {
        return;
    }

    int cmdId = pendingCmdId;
    char textCopy[SR_CMD_STR_LEN_MAX];
    snprintf(textCopy, sizeof(textCopy), "%s", pendingText);
    hasNewEvent = false;

    if (cmdId == SR_CMD_CANCEL) {
        sosState = SOS_IDLE;
        Serial.println("[SOS] Cancelled.");
        if (!isDisplayAsleep) {
            displayShowVoiceText("Listening...", "Cancelled", 0);
        }
        return;
    }

    if (cmdId == SR_CMD_SOS) {
        if (sosState == SOS_IDLE) {
            sosState = SOS_PENDING_CONFIRM;
            sosDetectedMs = millis();
            Serial.println("[SOS] 'Help me SOS' DETECTED! Repeat within 10s to confirm.");
            if (!isDisplayAsleep) {
                displayShowVoiceText("SOS DETECTED!", "Say 'Help me SOS' again", 1);
            }
        } else if (sosState == SOS_PENDING_CONFIRM) {
            sosState = SOS_TRIGGERED;
            Serial.println("[SOS] >>> SOS CONFIRMED & TRIGGERED! <<<");
            loraSendText("SOS:EMERGENCY");
            if (!isDisplayAsleep) {
                displayShowVoiceText("SOS TRIGGERED!", "LoRa SOS Sent!", 2);
            }
        } else if (sosState == SOS_TRIGGERED) {
            if (!isDisplayAsleep) {
                displayShowVoiceText("SOS TRIGGERED!", "Say 'Cancel' to reset", 2);
            }
        }
        return;
    }

    if (sosState == SOS_PENDING_CONFIRM) {
        sosState = SOS_IDLE;
    }
    if (!isDisplayAsleep && sosState != SOS_TRIGGERED) {
        displayShowVoiceText(textCopy, "Listening...", 0);
    }
}
