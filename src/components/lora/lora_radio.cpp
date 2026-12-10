#include "lora_radio.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/voice/voice.h"
#include "components/wifi_audio/wifi_audio.h"

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

namespace {
    SPIClass spiLora(HSPI);
    SX1278 radio = new Module(PIN_LORA_CS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1, spiLora);

    bool spi3Started = false;
    bool radioReady = false;
    volatile bool rxPacketFlag = false;

    // PTT tracking (short tap = send PING text; hold >= 250ms = record & send voice over LoRa)
    bool lastPttPressed = false;
    uint32_t pttPressStartMs = 0;
    uint8_t nextVoiceMsgId = 1;

    // IMA-ADPCM Decoder state for incoming LoRa voice packets
    uint8_t rxVoiceMsgId = 0;
    int32_t rxAdpcmPred = 0;
    int rxAdpcmStepIdx = 0;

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

    inline int16_t imaDecodeNibble(uint8_t nibble)
    {
        nibble &= 0x0F;
        int32_t step = IMA_STEP_TABLE[rxAdpcmStepIdx];
        int32_t delta = step >> 3;
        if (nibble & 4) delta += step;
        if (nibble & 2) delta += (step >> 1);
        if (nibble & 1) delta += (step >> 2);

        if (nibble & 8) rxAdpcmPred -= delta;
        else            rxAdpcmPred += delta;

        if (rxAdpcmPred > 32767) rxAdpcmPred = 32767;
        else if (rxAdpcmPred < -32768) rxAdpcmPred = -32768;

        rxAdpcmStepIdx += IMA_INDEX_TABLE[nibble];
        if (rxAdpcmStepIdx < 0) rxAdpcmStepIdx = 0;
        else if (rxAdpcmStepIdx > 88) rxAdpcmStepIdx = 88;
        return (int16_t)rxAdpcmPred;
    }

    void IRAM_ATTR onLoraDio0()
    {
        rxPacketFlag = true;
    }

    void ensureSpi3Started()
    {
        if (!spi3Started) {
            pinMode(PIN_SD_CS, OUTPUT);
            digitalWrite(PIN_SD_CS, HIGH);
            pinMode(PIN_LORA_CS, OUTPUT);
            digitalWrite(PIN_LORA_CS, HIGH);
            // Pass -1 for HW SS so LoRa (CS=15) and MicroSD (CS=6) share SPI3 safely
            spiLora.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, -1);
            spi3Started = true;
        }
    }

    void handleIncomingPacket()
    {
        size_t pktLen = radio.getPacketLength();
        if (pktLen == 0 || pktLen > 255) {
            radio.startReceive();
            return;
        }

        uint8_t rxBuf[256];
        int state = radio.readData(rxBuf, pktLen);
        float rssi = radio.getRSSI();
        float snr  = radio.getSNR();
        radio.startReceive();

        if (state != RADIOLIB_ERR_NONE) {
            return;
        }

        // Check for Voice-over-LoRa packet header: [0xA5, 0x5A, msgId, seqIdx, totalChunks]
        if (pktLen >= 6 && rxBuf[0] == 0xA5 && rxBuf[1] == 0x5A) {
            uint8_t msgId       = rxBuf[2];
            uint8_t seqIdx      = rxBuf[3];
            uint8_t totalChunks = rxBuf[4];
            size_t payloadLen   = pktLen - 5;

            if (seqIdx == 0 || msgId != rxVoiceMsgId) {
                rxVoiceMsgId = msgId;
                rxAdpcmPred = 0;
                rxAdpcmStepIdx = 0;
                char note[64];
                snprintf(note, sizeof(note), "Voice burst #%u (%u pkts)", msgId, totalChunks);
                wifiLoraPushRxText(note, rssi, snr);
            }

            // Decode 8 kHz ADPCM -> 16 kHz PCM (2x upsample) & push ONLY to Wi-Fi LoRa RX listener
            int16_t pcm16k[760];
            size_t outSamples = 0;
            int16_t prev = (int16_t)rxAdpcmPred;

            for (size_t i = 0; i < payloadLen && outSamples + 4 <= 760; i++) {
                uint8_t byteVal = rxBuf[5 + i];
                int16_t s0 = imaDecodeNibble(byteVal & 0x0F);
                pcm16k[outSamples++] = (int16_t)(((int32_t)prev + s0) / 2);
                pcm16k[outSamples++] = s0;

                int16_t s1 = imaDecodeNibble((byteVal >> 4) & 0x0F);
                pcm16k[outSamples++] = (int16_t)(((int32_t)s0 + s1) / 2);
                pcm16k[outSamples++] = s1;
                prev = s1;
            }
            wifiAudioPushSamples(pcm16k, outSamples);

            Serial.printf("[LORA RX AUDIO] msg=%u chunk=%u/%u (%uB) | RSSI: %.1f dBm | SNR: %.1f dB\n",
                          msgId, seqIdx + 1, totalChunks, (unsigned)payloadLen, rssi, snr);
            displayShowLoraStatus("RX Voice", "WiFi:Playing", displayGetBrightnessPct());
            return;
        }

        // Standard Text / Data / SOS Packet
        rxBuf[pktLen] = '\0';
        const char *textMsg = (const char *)rxBuf;
        Serial.printf("[LORA RX DATA] \"%s\" | RSSI: %.1f dBm | SNR: %.1f dB\n", textMsg, rssi, snr);

        // Forward received LoRa data to Wi-Fi RX monitor & TFT display
        wifiLoraPushRxText(textMsg, rssi, snr);
        displayShowVoiceText(textMsg, "LoRa RX Data", 0);
        displayShowLoraStatus("RX Data", "WiFi:Updated", displayGetBrightnessPct());
    }
}

bool loraInit()
{
    pinMode(PIN_PTT, INPUT_PULLUP);
    ensureSpi3Started();

    // Ensure shared SPI3 SD card CS is deselected before probing LoRa
    digitalWrite(PIN_SD_CS, HIGH);

    Serial.println("[LORA] Initializing RA-02 (SX1278 433 MHz) on SPI3...");
    // 433.0 MHz, 250 kHz BW, SF7, CR 4/5, SyncWord 0x12, 17 dBm, 8-symbol preamble
    int state = radio.begin(433.0, 250.0, 7, 5, 0x12, 17, 8);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LORA] Not detected (err=%d). Connect RA-02 on SPI3 when ready.\n", state);
        radioReady = false;
        return false;
    }

    radio.setCRC(true);
    radio.setPacketReceivedAction(onLoraDio0);

    state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LORA] startReceive failed (err=%d)\n", state);
        radioReady = false;
        return false;
    }

    radioReady = true;
    Serial.println("[LORA] Ready! 433.0 MHz | BW 250kHz | SF7 | RX listening...");
    return true;
}

bool loraSendText(const char *msg)
{
    if (!radioReady || !msg) {
        return false;
    }

    radio.clearPacketReceivedAction();
    int state = radio.transmit(msg);
    rxPacketFlag = false;
    radio.setPacketReceivedAction(onLoraDio0);
    radio.startReceive();

    if (state == RADIOLIB_ERR_NONE) {
        Serial.printf("[LORA TX DATA] Sent: \"%s\"\n", msg);
        displayShowLoraStatus("TX Data OK", "RX Listening", displayGetBrightnessPct());
        return true;
    }
    Serial.printf("[LORA TX DATA] Failed (err=%d)\n", state);
    return false;
}

bool loraSendBinary(const uint8_t *data, size_t len)
{
    if (!radioReady || !data || len == 0 || len > 255) {
        return false;
    }

    radio.clearPacketReceivedAction();
    int state = radio.transmit(const_cast<uint8_t *>(data), len);
    rxPacketFlag = false;
    radio.setPacketReceivedAction(onLoraDio0);
    radio.startReceive();

    return (state == RADIOLIB_ERR_NONE);
}

bool loraSendVoiceAdpcm(const uint8_t *adpcmData, size_t len)
{
    if (!radioReady || !adpcmData || len == 0) {
        return false;
    }

    constexpr size_t CHUNK_PAYLOAD = 180; // 180B ADPCM + 5B header = 185B per LoRa frame
    uint8_t totalChunks = (uint8_t)((len + CHUNK_PAYLOAD - 1) / CHUNK_PAYLOAD);
    uint8_t msgId = nextVoiceMsgId++;
    uint8_t pkt[5 + CHUNK_PAYLOAD];

    Serial.printf("[LORA TX VOICE] Sending %u bytes (%u packets, msgId=%u)...\n",
                  (unsigned)len, totalChunks, msgId);
    displayShowLoraStatus("TX Voice...", "Sending LoRa", displayGetBrightnessPct());

    radio.clearPacketReceivedAction();
    bool allOk = true;
    size_t offset = 0;

    for (uint8_t seq = 0; seq < totalChunks; seq++) {
        size_t chunkLen = len - offset;
        if (chunkLen > CHUNK_PAYLOAD) chunkLen = CHUNK_PAYLOAD;

        pkt[0] = 0xA5;
        pkt[1] = 0x5A;
        pkt[2] = msgId;
        pkt[3] = seq;
        pkt[4] = totalChunks;
        memcpy(&pkt[5], adpcmData + offset, chunkLen);

        int state = radio.transmit(pkt, 5 + chunkLen);
        if (state != RADIOLIB_ERR_NONE) {
            allOk = false;
            Serial.printf("[LORA TX VOICE] Chunk %u/%u failed (err=%d)\n", seq + 1, totalChunks, state);
            break;
        }
        offset += chunkLen;
        delay(2); // Yield cleanly between chunks
    }

    rxPacketFlag = false;
    radio.setPacketReceivedAction(onLoraDio0);
    radio.startReceive();

    Serial.printf("[LORA TX VOICE] %s -> back in RX mode.\n", allOk ? "Done" : "Aborted");
    displayShowLoraStatus(allOk ? "TX Voice OK" : "TX Failed", "RX Listening", displayGetBrightnessPct());
    return allOk;
}

void loraUpdate()
{
    if (!radioReady) {
        return;
    }

    if (rxPacketFlag) {
        rxPacketFlag = false;
        handleIncomingPacket();
    }

    // PTT button (GPIO 0):
    //   Hold >= 250 ms -> record INMP441 mic audio & send over LoRa on release
    //   Short tap (< 250 ms) -> send quick text data ping over LoRa
    bool pttPressed = (digitalRead(PIN_PTT) == LOW);
    if (pttPressed && !lastPttPressed) {
        pttPressStartMs = millis();
        voiceStartLoraRecord();
        Serial.println("[PTT] Pressed -> Recording mic for LoRa...");
        displayShowLoraStatus("PTT: REC...", "Hold=Voice", displayGetBrightnessPct());
    } else if (!pttPressed && lastPttPressed) {
        uint32_t heldMs = millis() - pttPressStartMs;
        size_t adpcmBytes = 0;
        const uint8_t *adpcmData = voiceStopLoraRecord(&adpcmBytes);

        if (heldMs < 250 || adpcmBytes < 40) {
            loraSendText("PING:POCKET_NODE");
        } else {
            loraSendVoiceAdpcm(adpcmData, adpcmBytes);
        }
    }
    lastPttPressed = pttPressed;
}

bool loraIsReady()
{
    return radioReady;
}

SPIClass &loraGetSpiBus()
{
    ensureSpi3Started();
    return spiLora;
}

void loraPauseForSpiBus(bool pause)
{
    pinMode(PIN_LORA_CS, OUTPUT);
    digitalWrite(PIN_LORA_CS, HIGH);
    if (!radioReady) {
        return;
    }
    if (pause) {
        radio.clearPacketReceivedAction();
        radio.standby();
    } else {
        rxPacketFlag = false;
        radio.setPacketReceivedAction(onLoraDio0);
        radio.startReceive();
    }
}
