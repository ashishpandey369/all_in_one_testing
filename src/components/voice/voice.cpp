#include "voice.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/lora/lora_radio.h"

#include <Arduino.h>
#include <math.h>
#include <esp_partition.h>
#include "driver/i2s_std.h"
#include "ESP_I2S.h"
#include "ESP_SR.h"

namespace {
    I2SClass i2sAudio; // Full-duplex I2S0: RX=INMP441 (GPIO 5), TX=MAX98357A (GPIO 47)

    // Software AGC + DC blocker for 32-bit INMP441 audio
    float agcGain = 4.0f;
    float dcPrevX = 0.0f;
    float dcPrevY = 0.0f;
    volatile int32_t lastRawPeak = 0;
    volatile int32_t lastBoostedPeak = 0;
    volatile int32_t recordRawPeak = 0;
    volatile bool useRightSlot = false;
    uint32_t lastMicLogMs = 0;
    int32_t i2sReadBuf[1024]; // Up to 512 stereo 32-bit frames

    // 8 kHz 16-bit PCM capture buffer for LoRa PTT walkie-talkie (~4 seconds = 32000 samples = 64 KB)
    constexpr size_t LORA_PCM_MAX_SAMPLES = 32000;
    int16_t *loraPcmBuf = nullptr;
    size_t loraPcmMaxCap = 0;
    volatile bool recordingForLora = false;
    size_t loraPcmCount = 0;
    uint8_t decimToggle = 0;
    int32_t decimPrevSample = 0;
    portMUX_TYPE recordMux = portMUX_INITIALIZER_UNLOCKED;

    // MAX98357A Speaker playback ring buffer (16 kHz mono, 65536 samples = ~4.1 seconds in PSRAM)
    constexpr size_t SPK_RING_CAP = 65536;
    int16_t *spkRing = nullptr;
    size_t spkRingCap = 0;
    volatile size_t spkHead = 0;
    volatile size_t spkTail = 0;
    volatile bool spkPlayArmed = false;
    volatile uint8_t spkVolumePct = 65; // 65% default for clear audible speaker output
    portMUX_TYPE spkMux = portMUX_INITIALIZER_UNLOCKED;
    TaskHandle_t spkTaskHandle = nullptr;
    TaskHandle_t micTaskHandle = nullptr;
    volatile bool espSrActive = false;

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

    static const sr_cmd_t sr_commands[] = {
        {SR_CMD_SOS,            "Help me SOS (v1 std)",  "hfLP Mm fS b fS"},
        {SR_CMD_SOS,            "Help me SOS (v2 fast)", "hfLP Mm fSbfS"},
        {SR_CMD_SOS,            "Help me SOS (v3 aw)",   "hfLP Mm fS e S"},
        {SR_CMD_SOS,            "Help me SOS (v4 alt)",  "hfLP Mm aS b aS"},
        {SR_CMD_SOS,            "Help me SOS (v5 soft)", "hfLP Mm fS bZ"},
        {SR_CMD_CANCEL,         "Cancel",                "KaNScL"},
        {SR_CMD_TURN_ON_LIGHT,  "Turn On the Light",     "TkN nN jc LiT"},
        {SR_CMD_TURN_ON_LIGHT,  "Turn On Light",         "TkN nN LiT"},
        {SR_CMD_TURN_OFF_LIGHT, "Turn Off the Light",    "TkN eF jc LiT"},
        {SR_CMD_TURN_OFF_LIGHT, "Turn Off Light",        "TkN eF LiT"},
        {SR_CMD_TURN_RED,       "Turn Red",              "TkN RfD"},
        {SR_CMD_TURN_GREEN,     "Turn Green",            "TkN GRmN"},
        {SR_CMD_TURN_BLUE,      "Turn Blue",             "TkN BLo"},
        {SR_CMD_PLAY_MUSIC,     "Play Music",            "PLd MYoZgK"},
        {SR_CMD_NEXT_SONG,      "Next Song",             "NfKST Sel"},
        {SR_CMD_PAUSE_PLAYING,  "Pause Playing",         "PeZ PLdgl"},
        {SR_CMD_START_FAN,      "Start fan",             "STnRT FaN"},
        {SR_CMD_STOP_FAN,       "Stop fan",              "STnP FaN"},
        {SR_CMD_GO_DARK,        "Go dark",               "Gb DnRK"},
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

    size_t spkAvail()
    {
        return (spkHead >= spkTail) ? (spkHead - spkTail) : (spkRingCap - spkTail + spkHead);
    }

    void speakerPlayTask(void *param)
    {
        static int32_t i2sTxFrames[256 * 2]; // 256 stereo 32-bit frames = 16 ms @ 16 kHz
        int16_t monoChunk[256];
        bool ampActive = false;

        for (;;) {
            if (!spkRing || !spkPlayArmed || recordingForLora) {
                if (ampActive) {
                    audioAmpMute();
                    ampActive = false;
                }
                vTaskDelay(pdMS_TO_TICKS(15));
                continue;
            }

            size_t count = 0;
            portENTER_CRITICAL(&spkMux);
            size_t avail = spkAvail();
            count = (avail > 256) ? 256 : avail;
            for (size_t i = 0; i < count; i++) {
                monoChunk[i] = spkRing[spkTail];
                spkTail = (spkTail + 1) % spkRingCap;
            }
            portEXIT_CRITICAL(&spkMux);

            if (count == 0) {
                // Flush >90ms TX DMA buffer with silence BEFORE muting MAX98357A (so short chimes/endings play fully!)
                if (ampActive) {
                    memset(i2sTxFrames, 0, sizeof(i2sTxFrames));
                    i2s_chan_handle_t tx = i2sAudio.txChan();
                    if (tx) {
                        for (int f = 0; f < 8; f++) { // 8 * 16ms = 128ms silence flush
                            size_t written = 0;
                            i2s_channel_write(tx, i2sTxFrames, sizeof(i2sTxFrames), &written, 200);
                        }
                    }
                    audioAmpMute();
                    ampActive = false;
                }
                spkPlayArmed = false;
                vTaskDelay(pdMS_TO_TICKS(15));
                continue;
            }

            if (!ampActive) {
                audioAmpUnmute();
                ampActive = true;
                // Wait for MAX98357A 15-30ms soft turn-on ramp while clocking 32ms of silence
                memset(i2sTxFrames, 0, sizeof(i2sTxFrames));
                i2s_chan_handle_t tx = i2sAudio.txChan();
                if (tx) {
                    for (int w = 0; w < 2; w++) {
                        size_t written = 0;
                        i2s_channel_write(tx, i2sTxFrames, sizeof(i2sTxFrames), &written, 200);
                    }
                }
            }

            int32_t vol = (int32_t)spkVolumePct;
            for (size_t i = 0; i < count; i++) {
                int32_t scaled = ((int32_t)monoChunk[i] * vol) / 100;
                if (scaled > 32767) scaled = 32767;
                else if (scaled < -32768) scaled = -32768;
                int32_t s32 = scaled << 16; // MSB-aligned in 32-bit slot for MAX98357A
                i2sTxFrames[i * 2]     = s32;
                i2sTxFrames[i * 2 + 1] = s32;
            }

            i2s_chan_handle_t tx = i2sAudio.txChan();
            if (tx) {
                size_t written = 0;
                i2s_channel_write(tx, i2sTxFrames, count * 2 * sizeof(int32_t), &written, 200);
            }
        }
    }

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
            i2sAudio.setTimeout(timeout_ms);
            size_t readBytes = i2sAudio.readBytes((char *)i2sReadBuf, bytesToRead);
            size_t gotFrames = readBytes / (2 * sizeof(int32_t));
            if (gotFrames == 0) break;

            for (size_t i = 0; i < gotFrames; i++) {
                int32_t sL = i2sReadBuf[i * 2] >> 15;
                int32_t sR = i2sReadBuf[i * 2 + 1] >> 15;
                int32_t aL = sL < 0 ? -sL : sL;
                int32_t aR = sR < 0 ? -sR : sR;
                if (!useRightSlot && aL < 8 && aR > 64) {
                    useRightSlot = true;
                } else if (useRightSlot && aR < 8 && aL > 64) {
                    useRightSlot = false;
                }

                float x = (float)(useRightSlot ? sR : sL);
                float y = x - dcPrevX + 0.995f * dcPrevY;
                dcPrevX = x;
                dcPrevY = y;

                int32_t clean = (int32_t)y;
                if (clean > 32767) clean = 32767;
                else if (clean < -32768) clean = -32768;

                outSamples[(outOffset + i) * 2] = (int16_t)clean;
                int32_t ab = clean < 0 ? -clean : clean;
                if (ab > rawPeak) rawPeak = ab;
            }
            outOffset += gotFrames;
        }

        float projected = rawPeak * agcGain;
        if (projected > 20000.0f && rawPeak > 0) {
            agcGain = 20000.0f / (float)rawPeak;
            if (agcGain < 1.0f) agcGain = 1.0f;
        } else if (rawPeak > 15 && projected < 10000.0f) {
            agcGain *= 1.08f;
            if (agcGain > 24.0f) agcGain = 24.0f;
        }

        portENTER_CRITICAL(&recordMux);
        bool doRecord = recordingForLora && (loraPcmBuf != nullptr);
        if (doRecord && rawPeak > recordRawPeak) {
            recordRawPeak = rawPeak;
        }
        portEXIT_CRITICAL(&recordMux);

        for (size_t i = 0; i < outOffset; i++) {
            int32_t rawClean = outSamples[i * 2];

            // Capture 8 kHz 16-bit PCM into PSRAM with 2-tap anti-alias filter + clean AGC
            if (doRecord) {
                decimToggle ^= 1;
                if (decimToggle == 1) {
                    decimPrevSample = rawClean;
                } else if (loraPcmCount < loraPcmMaxCap) {
                    int32_t avg = (decimPrevSample + rawClean) / 2;
                    float txGain = agcGain;
                    if (txGain < 2.5f) txGain = 2.5f;
                    if (txGain > 10.0f) txGain = 10.0f;
                    int32_t txSample = (int32_t)((float)avg * txGain);
                    if (txSample > 32767) txSample = 32767;
                    else if (txSample < -32768) txSample = -32768;
                    loraPcmBuf[loraPcmCount++] = (int16_t)txSample;
                }
            }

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
        return (esp_err_t)i2sAudio.lastError();
    }

    void micCaptureTask(void *param)
    {
        static int16_t dummyOut[512 * 2];
        for (;;) {
            size_t br = 0;
            onMicFill(nullptr, dummyOut, sizeof(dummyOut), &br, 250);
            if (br == 0) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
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
                    Serial.printf("[VOICE] MATCHED phrase_id=%d | cmd_id=%d | label=\"%s\"\n",
                                  phrase_id, command_id, sr_commands[phrase_id].str);
                } else {
                    snprintf(pendingText, sizeof(pendingText), "Command #%d", command_id);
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
    Serial.println("[VOICE] Initializing Full-Duplex I2S (INMP441 Mic + MAX98357A DAC)...");

    // Allocate PSRAM buffers for LoRa PTT capture & Speaker playback
    if (!loraPcmBuf) {
        size_t cap = psramFound() ? LORA_PCM_MAX_SAMPLES : 12000;
        loraPcmBuf = (int16_t *)(psramFound() ? ps_malloc(cap * sizeof(int16_t)) : malloc(cap * sizeof(int16_t)));
        if (loraPcmBuf) loraPcmMaxCap = cap;
    }
    if (!spkRing) {
        size_t cap = psramFound() ? SPK_RING_CAP : 16384;
        spkRing = (int16_t *)(psramFound() ? ps_malloc(cap * sizeof(int16_t)) : malloc(cap * sizeof(int16_t)));
        if (spkRing) spkRingCap = cap;
    }

    // Full-duplex I2S0: BCLK=42, WS/LRC=41, DOUT=47 (MAX98357A), DIN=5 (INMP441)
    i2sAudio.setPins(PIN_I2S_BCLK, PIN_I2S_LRC, PIN_I2S_DIN, PIN_MIC_SD);
    i2sAudio.setTimeout(1000);

    if (!i2sAudio.begin(I2S_MODE_STD, 16000, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO)) {
        Serial.println("[VOICE] ERROR: Failed to start Full-Duplex I2S0!");
        return false;
    }

    if (!spkTaskHandle) {
        xTaskCreatePinnedToCore(speakerPlayTask, "spk_tx", 4096, nullptr, 3, &spkTaskHandle, 1);
    }

    // Safety check: only start ESP_SR if 'model' partition (0xD10000) is programmed.
    // Otherwise run direct I2S Mic Capture so PTT LoRa Walkie-Talkie + Speaker still work 100%!
    bool canStartSr = false;
    const esp_partition_t *modelPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "model");
    if (!modelPart) {
        Serial.println("[VOICE WARN] 'model' partition missing -> Walkie-Talkie I2S only (no offline ESP-SR).");
    } else {
        uint8_t hdr[16];
        if (esp_partition_read(modelPart, 0, hdr, sizeof(hdr)) == ESP_OK) {
            bool allErased = true;
            for (size_t i = 0; i < sizeof(hdr); i++) {
                if (hdr[i] != 0xFF) { allErased = false; break; }
            }
            if (allErased) {
                Serial.println("[VOICE WARN] 'model' at 0xD10000 is empty -> Walkie-Talkie I2S only (no offline ESP-SR).");
            } else {
                canStartSr = true;
            }
        }
    }

    if (canStartSr) {
        displayShowVoiceText("Hold PTT to Talk", "Starting Voice...", 0);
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
        if (err == ESP_OK) {
            espSrActive = true;
            Serial.println("[VOICE] Ready! Full-duplex I2S + ESP-SR + MAX98357A speaker active.");
            displayShowVoiceText("Hold PTT to Talk", "Ready (SR+LoRa)", 0);
        } else {
            Serial.printf("[VOICE WARN] sr_start() failed (err=0x%x) -> falling back to direct I2S Mic Capture.\n", err);
        }
    }

    if (!espSrActive) {
        if (!micTaskHandle) {
            xTaskCreatePinnedToCore(micCaptureTask, "mic_rx", 4096, nullptr, 3, &micTaskHandle, 1);
        }
        Serial.println("[VOICE] Ready! Direct I2S Mic + MAX98357A Speaker active (PTT LoRa Walkie-Talkie).");
        displayShowVoiceText("Hold PTT to Talk", "Ready (I2S+LoRa)", 0);
    }

    voiceEngineRunning = true;
    return true;
}

bool voiceIsRunning()
{
    return voiceEngineRunning;
}

bool voiceIsEspSrActive()
{
    return espSrActive;
}

int32_t voiceGetLastRawPeak()
{
    return lastRawPeak;
}

void voiceStartLoraRecord()
{
    portENTER_CRITICAL(&spkMux);
    spkHead = 0;
    spkTail = 0;
    spkPlayArmed = false;
    portEXIT_CRITICAL(&spkMux);

    portENTER_CRITICAL(&recordMux);
    loraPcmCount = 0;
    decimToggle = 0;
    decimPrevSample = 0;
    recordRawPeak = 0;
    recordingForLora = true;
    portEXIT_CRITICAL(&recordMux);
}

const int16_t *voiceStopLoraRecord(size_t *outSamples, int32_t *outRawPeak)
{
    portENTER_CRITICAL(&recordMux);
    recordingForLora = false;
    size_t count = loraPcmCount;
    int32_t pk = recordRawPeak;
    portEXIT_CRITICAL(&recordMux);

    if (outSamples) *outSamples = count;
    if (outRawPeak) *outRawPeak = pk;
    return loraPcmBuf;
}

bool voiceIsRecordingForLora()
{
    return recordingForLora;
}

void voicePushSpeakerSamples(const int16_t *pcm16k, size_t sampleCount)
{
    if (!spkRing || !pcm16k || sampleCount == 0 || recordingForLora) {
        return;
    }
    portENTER_CRITICAL(&spkMux);
    for (size_t i = 0; i < sampleCount; i++) {
        size_t nextHead = (spkHead + 1) % spkRingCap;
        if (nextHead == spkTail) {
            spkTail = (spkTail + 1) % spkRingCap;
        }
        spkRing[spkHead] = pcm16k[i];
        spkHead = nextHead;
    }
    portEXIT_CRITICAL(&spkMux);
}

void voiceStartSpeakerPlayback()
{
    spkPlayArmed = true;
}

void voicePlayBeep(uint16_t freqHz, uint16_t durationMs)
{
    if (!spkRing || !i2sAudio.txChan()) {
        Serial.println("[SPEAKER] ERROR: I2S TX channel not ready.");
        return;
    }
    if (durationMs < 250) durationMs = 300;
    size_t samples = ((size_t)durationMs * 16000U) / 1000U;
    if (samples > 12000) samples = 12000;

    int16_t toneBuf[256];
    size_t generated = 0;
    while (generated < samples) {
        size_t chunk = samples - generated;
        if (chunk > 256) chunk = 256;
        for (size_t i = 0; i < chunk; i++) {
            float t = (float)(generated + i) / 16000.0f;
            toneBuf[i] = (int16_t)(26000.0f * sinf(2.0f * 3.1415926f * (float)freqHz * t));
        }
        voicePushSpeakerSamples(toneBuf, chunk);
        generated += chunk;
    }
    voiceStartSpeakerPlayback();
    Serial.printf("[SPEAKER] Playing %uHz chime (%ums, Vol=%u%%) on MAX98357A (DIN:%d SD:%d)\n",
                  freqHz, durationMs, spkVolumePct, PIN_I2S_DIN, PIN_DAC_SD);
}

void voiceSetSpeakerVolume(uint8_t pct)
{
    if (pct < 5) pct = 5;
    if (pct > 100) pct = 100;
    spkVolumePct = pct;
}

uint8_t voiceGetSpeakerVolume()
{
    return spkVolumePct;
}

void voiceUpdate(bool isDisplayAsleep)
{
    if (millis() - lastMicLogMs >= 1500) {
        lastMicLogMs = millis();
        Serial.printf("[MIC] rawPeak=%ld | boostedPeak=%ld | gain=%.1fx | Ch=%c | Online=%d\n",
                      (long)lastRawPeak, (long)lastBoostedPeak, agcGain,
                      useRightSlot ? 'R' : 'L', loraGetOnlineCount());
    }

    if (!espSrActive) {
        return;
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
