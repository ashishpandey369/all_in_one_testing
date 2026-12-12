#include "lora_radio.h"
#include "pins.h"
#include "components/display/display.h"
#include "components/voice/voice.h"
#include "components/wifi_audio/wifi_audio.h"

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <esp_mac.h>

namespace {
    SPIClass spiLora(HSPI);
    SX1278 radio = new Module(PIN_LORA_CS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1, spiLora);

    bool spi3Started = false;
    bool radioReady = false;
    volatile bool rxPacketFlag = false;

    // Auto-generated unique device identity from silicon eFuse MAC
    bool idInitialized = false;
    uint16_t myShortId = 0;
    char myNodeId[16] = "NODE-0000";

    // Online peer tracking
    constexpr int MAX_PEERS = 8;
    constexpr uint32_t PEER_TIMEOUT_MS = 16000;
    struct LoRaPeer {
        bool active;
        uint16_t id;
        uint32_t lastSeenMs;
        float rssi;
        float snr;
    };
    LoRaPeer peers[MAX_PEERS] = {};
    int onlinePeerCount = 0;
    uint32_t nextHeartbeatMs = 0;
    uint32_t lastIrqPollMs = 0;
    uint32_t hbTxCount = 0;
    uint32_t hbRxCount = 0;
    uint32_t crcErrCount = 0;
    bool warnedDio0Missing = false;
    bool warnedDio0TxMissing = false;
    bool lastTxOk = true;

    // PTT tracking
    bool lastPttPressed = false;
    uint32_t pttPressStartMs = 0;
    uint8_t nextVoiceMsgId = 1;

    // IMA-ADPCM RX jitter buffer state for smooth MAX98357A speaker playback
    uint16_t rxVoiceSender = 0;
    uint8_t rxVoiceMsgId = 0;
    uint8_t rxVoiceTotalChunks = 0;
    uint8_t rxVoiceChunksGot = 0;
    bool rxVoicePlaybackStarted = false;
    uint32_t rxLastVoiceChunkMs = 0;
    int32_t rxLastSample16 = 0;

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

    inline uint8_t imaEncodeSample(int16_t sample, int32_t &pred, int &stepIdx)
    {
        int32_t diff = (int32_t)sample - pred;
        uint8_t nibble = 0;
        if (diff < 0) {
            nibble = 8;
            diff = -diff;
        }
        int32_t step = IMA_STEP_TABLE[stepIdx];
        int32_t delta = step >> 3;
        if (diff >= step) { nibble |= 4; diff -= step; delta += step; }
        step >>= 1;
        if (diff >= step) { nibble |= 2; diff -= step; delta += step; }
        step >>= 1;
        if (diff >= step) { nibble |= 1; delta += step; }

        if (nibble & 8) pred -= delta;
        else            pred += delta;

        if (pred > 32767) pred = 32767;
        else if (pred < -32768) pred = -32768;

        stepIdx += IMA_INDEX_TABLE[nibble];
        if (stepIdx < 0) stepIdx = 0;
        else if (stepIdx > 88) stepIdx = 88;
        return nibble & 0x0F;
    }

    inline int16_t imaDecodeNibble(uint8_t nibble, int32_t &pred, int &stepIdx)
    {
        nibble &= 0x0F;
        int32_t step = IMA_STEP_TABLE[stepIdx];
        int32_t delta = step >> 3;
        if (nibble & 4) delta += step;
        if (nibble & 2) delta += (step >> 1);
        if (nibble & 1) delta += (step >> 2);

        if (nibble & 8) pred -= delta;
        else            pred += delta;

        if (pred > 32767) pred = 32767;
        else if (pred < -32768) pred = -32768;

        stepIdx += IMA_INDEX_TABLE[nibble];
        if (stepIdx < 0) stepIdx = 0;
        else if (stepIdx > 88) stepIdx = 88;
        return (int16_t)pred;
    }

    void initSelfIdentity()
    {
        if (idInitialized) return;
        uint8_t mac[6] = {0};
        esp_read_mac(mac, ESP_MAC_WIFI_STA);
        myShortId = ((uint16_t)mac[4] << 8) | mac[5];
        if (myShortId == 0) myShortId = 0x0001;
        snprintf(myNodeId, sizeof(myNodeId), "NODE-%02X%02X", (myShortId >> 8) & 0xFF, myShortId & 0xFF);
        randomSeed((uint32_t)ESP.getEfuseMac() ^ micros());
        idInitialized = true;
    }

    void buildPeerListString(char *buf, size_t len)
    {
        if (onlinePeerCount == 0) {
            snprintf(buf, len, "None");
            return;
        }
        int pos = 0;
        for (int i = 0; i < MAX_PEERS; i++) {
            if (peers[i].active) {
                pos += snprintf(buf + pos, len - pos, "%sNODE-%04X", pos > 0 ? "," : "", peers[i].id);
                if (pos >= (int)len - 12) break;
            }
        }
    }

    void syncPeerUi(const char *statusLabel)
    {
        char peerList[96];
        buildPeerListString(peerList, sizeof(peerList));
        wifiLoraPushStatus(myNodeId, onlinePeerCount, peerList);
        displayShowLoraStatus(myNodeId, onlinePeerCount, statusLabel, displayGetBrightnessPct());
    }

    int countActivePeers()
    {
        int cnt = 0;
        for (int i = 0; i < MAX_PEERS; i++) {
            if (peers[i].active) cnt++;
        }
        return cnt;
    }

    void markPeerSeen(uint16_t peerId, float rssi, float snr)
    {
        if (peerId == 0 || peerId == myShortId) return;

        int emptyIdx = -1;
        int foundIdx = -1;
        for (int i = 0; i < MAX_PEERS; i++) {
            if (peers[i].active && peers[i].id == peerId) {
                foundIdx = i;
                break;
            }
            if (!peers[i].active && emptyIdx < 0) {
                emptyIdx = i;
            }
        }

        uint32_t now = millis();
        if (foundIdx >= 0) {
            peers[foundIdx].lastSeenMs = now;
            peers[foundIdx].rssi = rssi;
            peers[foundIdx].snr = snr;
            return;
        }

        if (emptyIdx >= 0) {
            peers[emptyIdx].active = true;
            peers[emptyIdx].id = peerId;
            peers[emptyIdx].lastSeenMs = now;
            peers[emptyIdx].rssi = rssi;
            peers[emptyIdx].snr = snr;
            onlinePeerCount = countActivePeers();
            Serial.printf("[LORA PEER] Device NODE-%04X ONLINE (RSSI %.1fdBm) -> Online Devices: %d\n",
                          peerId, rssi, onlinePeerCount);
            char msg[64];
            snprintf(msg, sizeof(msg), "Device NODE-%04X ONLINE (Online: %d)", peerId, onlinePeerCount);
            wifiLoraPushRxText(msg, rssi, snr);
            syncPeerUi("Peer Online");
        }
    }

    void pruneExpiredPeers()
    {
        uint32_t now = millis();
        bool changed = false;
        uint16_t lostId = 0;
        for (int i = 0; i < MAX_PEERS; i++) {
            if (peers[i].active && (now - peers[i].lastSeenMs > PEER_TIMEOUT_MS)) {
                peers[i].active = false;
                lostId = peers[i].id;
                changed = true;
            }
        }
        if (changed) {
            onlinePeerCount = countActivePeers();
            Serial.printf("[LORA PEER] Device NODE-%04X OFFLINE (timeout) -> Online Devices: %d\n",
                          lostId, onlinePeerCount);
            char msg[64];
            snprintf(msg, sizeof(msg), "Device NODE-%04X OFFLINE (Online: %d)", lostId, onlinePeerCount);
            wifiLoraPushRxText(msg, 0.0f, 0.0f);
            syncPeerUi("RX Ready");
        }
    }

    void IRAM_ATTR onLoraDio0()
    {
        rxPacketFlag = true;
    }

    int loraTransmitSafe(const uint8_t *data, size_t len)
    {
        int state = radio.startTransmit(const_cast<uint8_t *>(data), len);
        if (state != RADIOLIB_ERR_NONE) {
            lastTxOk = false;
            return state;
        }

        uint32_t toaMs = (uint32_t)(radio.getTimeOnAir(len) / 1000UL);
        uint32_t timeoutMs = 80 + toaMs * 3;
        if (timeoutMs < 200) timeoutMs = 200;

        uint32_t startMs = millis();
        uint32_t lastSpiPollMs = startMs;
        while ((millis() - startMs) < timeoutMs) {
            if (digitalRead(PIN_LORA_DIO0) == HIGH) {
                radio.finishTransmit();
                lastTxOk = true;
                return RADIOLIB_ERR_NONE;
            }
            if ((millis() - startMs) >= toaMs && (millis() - lastSpiPollMs >= 10)) {
                lastSpiPollMs = millis();
                if (radio.getIRQFlags() & 0x08) { // RADIOLIB_SX127X_FLAG_TX_DONE
                    if (!warnedDio0TxMissing) {
                        warnedDio0TxMissing = true;
                        Serial.println("[LORA WARN] TX done via SPI poll (DIO0 GPIO 21 stayed LOW - check DIO0 wire!)");
                    }
                    radio.finishTransmit();
                    lastTxOk = true;
                    return RADIOLIB_ERR_NONE;
                }
            }
            delay(1);
        }

        radio.finishTransmit();
        lastTxOk = false;
        return RADIOLIB_ERR_TX_TIMEOUT;
    }

    void handleIncomingPacket();

    void sendHeartbeatBeacon()
    {
        if (!radioReady || voiceIsRecordingForLora()) return;

        if (rxPacketFlag || (radio.getIRQFlags() & 0x40)) {
            rxPacketFlag = false;
            handleIncomingPacket();
        }

        uint8_t hb[4] = {
            0xA5, 0x5B,
            (uint8_t)((myShortId >> 8) & 0xFF),
            (uint8_t)(myShortId & 0xFF)
        };
        radio.clearPacketReceivedAction();
        int state = loraTransmitSafe(hb, sizeof(hb));
        if (state == RADIOLIB_ERR_NONE) {
            hbTxCount++;
        } else {
            Serial.printf("[LORA WARN] Heartbeat TX failed (err=%d) -> Check RA-02 3.3V power & SPI3/RST wires!\n", state);
        }
        rxPacketFlag = false;
        radio.setPacketReceivedAction(onLoraDio0);
        radio.startReceive();
    }

    void ensureSpi3Started()
    {
        if (!spi3Started) {
            pinMode(PIN_SD_CS, OUTPUT);
            digitalWrite(PIN_SD_CS, HIGH);
            pinMode(PIN_LORA_CS, OUTPUT);
            digitalWrite(PIN_LORA_CS, HIGH);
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

        // 1. Heartbeat packet: [0xA5, 0x5B, idHi, idLo]
        if (pktLen == 4 && rxBuf[0] == 0xA5 && rxBuf[1] == 0x5B) {
            uint16_t senderId = ((uint16_t)rxBuf[2] << 8) | rxBuf[3];
            if (senderId != myShortId) {
                hbRxCount++;
                markPeerSeen(senderId, rssi, snr);
            }
            return;
        }

        // 2. Walkie-Talkie Voice packet:
        //    [0xA5, 0x5A, idHi, idLo, msgId, seqIdx, totalChunks, predLo, predHi, stepIdx, ...ADPCM]
        if (pktLen >= 11 && rxBuf[0] == 0xA5 && rxBuf[1] == 0x5A) {
            uint16_t senderId   = ((uint16_t)rxBuf[2] << 8) | rxBuf[3];
            uint8_t msgId       = rxBuf[4];
            uint8_t seqIdx      = rxBuf[5];
            uint8_t totalChunks = rxBuf[6];
            int32_t pred        = (int16_t)(((uint16_t)rxBuf[8] << 8) | rxBuf[7]);
            int stepIdx         = (int)rxBuf[9];
            if (stepIdx > 88) stepIdx = 88;
            size_t payloadLen   = pktLen - 10;

            if (senderId == myShortId) return;
            markPeerSeen(senderId, rssi, snr);

            if (msgId != rxVoiceMsgId || senderId != rxVoiceSender ||
                (rxVoicePlaybackStarted && (millis() - rxLastVoiceChunkMs > 2500))) {
                rxVoiceSender = senderId;
                rxVoiceMsgId = msgId;
                rxVoiceTotalChunks = totalChunks;
                rxVoiceChunksGot = 0;
                rxVoicePlaybackStarted = false;
                rxLastSample16 = pred;

                char note[72];
                snprintf(note, sizeof(note), "Walkie-Talkie RX from NODE-%04X (%u pkts)", senderId, totalChunks);
                wifiLoraResetRxStream();
                wifiLoraPushRxText(note, rssi, snr);
                displayShowVoiceText("Voice RX...", note, 0);
                displayShowLoraStatus(myNodeId, onlinePeerCount, "Buffering RX", displayGetBrightnessPct());
            }

            // Decode 4-bit IMA-ADPCM (8 kHz) -> 16 kHz PCM (2x linear interpolation)
            int16_t pcm16k[760];
            size_t outSamples = 0;
            int32_t prev = rxLastSample16;

            for (size_t i = 0; i < payloadLen && outSamples + 4 <= 760; i++) {
                uint8_t byteVal = rxBuf[10 + i];
                int16_t s0 = imaDecodeNibble(byteVal & 0x0F, pred, stepIdx);
                pcm16k[outSamples++] = (int16_t)((prev + s0) / 2);
                pcm16k[outSamples++] = s0;

                int16_t s1 = imaDecodeNibble((byteVal >> 4) & 0x0F, pred, stepIdx);
                pcm16k[outSamples++] = (int16_t)(((int32_t)s0 + s1) / 2);
                pcm16k[outSamples++] = s1;
                prev = s1;
            }
            rxLastSample16 = prev;

            // Output to BOTH MAX98357A speaker DAC AND Wi-Fi LoRa-RX listener!
            voicePushSpeakerSamples(pcm16k, outSamples);
            wifiAudioPushSamples(pcm16k, outSamples);

            rxVoiceChunksGot++;
            rxLastVoiceChunkMs = millis();

            // Jitter-buffer ~75% of burst (or final chunk) before starting playback on MAX98357A & mobile Wi-Fi
            if (!rxVoicePlaybackStarted &&
                (rxVoiceChunksGot >= (totalChunks * 3 + 3) / 4 || (seqIdx + 1) >= totalChunks)) {
                rxVoicePlaybackStarted = true;
                voiceStartSpeakerPlayback();
                wifiLoraPushControl("CTRL:PLAY");
                displayShowLoraStatus(myNodeId, onlinePeerCount, "Playing RX", displayGetBrightnessPct());
            }

            Serial.printf("[LORA RX AUDIO] From NODE-%04X msg=%u chunk=%u/%u (%uB) | RSSI: %.1f dBm | SNR: %.1f dB\n",
                          senderId, msgId, seqIdx + 1, totalChunks, (unsigned)payloadLen, rssi, snr);
            return;
        }

        // 3. Framed Text/Data packet: [0xA5, 0x5C, idHi, idLo, ...text]
        const char *textMsg = nullptr;
        char formatted[260];
        if (pktLen >= 5 && rxBuf[0] == 0xA5 && rxBuf[1] == 0x5C) {
            uint16_t senderId = ((uint16_t)rxBuf[2] << 8) | rxBuf[3];
            if (senderId == myShortId) return;
            markPeerSeen(senderId, rssi, snr);
            rxBuf[pktLen] = '\0';
            snprintf(formatted, sizeof(formatted), "[NODE-%04X] %s", senderId, (const char *)(rxBuf + 4));
            textMsg = formatted;
        } else {
            rxBuf[pktLen] = '\0';
            textMsg = (const char *)rxBuf;
        }

        Serial.printf("[LORA RX DATA] %s | RSSI: %.1f dBm | SNR: %.1f dB\n", textMsg, rssi, snr);
        wifiLoraPushRxText(textMsg, rssi, snr);
        displayShowVoiceText(textMsg, "LoRa RX Data", 0);
        displayShowLoraStatus(myNodeId, onlinePeerCount, "RX Data", displayGetBrightnessPct());
    }
}

bool loraInit()
{
    initSelfIdentity();
    pinMode(PIN_PTT, INPUT_PULLUP);
    ensureSpi3Started();

    digitalWrite(PIN_SD_CS, HIGH);

    Serial.printf("[LORA] Self ID: %s | Initializing RA-02 (SX1278 433 MHz, 500kHz BW) on SPI3...\n", myNodeId);
    // 433.0 MHz, 500 kHz BW, SF7, CR 4/5, SyncWord 0x12, 17 dBm (high-speed walkie-talkie link)
    int state = radio.begin(433.0, 500.0, 7, 5, 0x12, 17, 8);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LORA] Not detected (err=%d). Connect RA-02 on SPI3 when ready.\n", state);
        radioReady = false;
        wifiLoraPushStatus(myNodeId, 0, "No LoRa");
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
    onlinePeerCount = 0;
    nextHeartbeatMs = millis() + 1000 + random(0, 900);
    wifiLoraPushStatus(myNodeId, 0, "None");
    Serial.printf("[LORA] Ready! %s | 433.0 MHz | BW 500kHz | Online Devices: 0\n", myNodeId);
    return true;
}

bool loraSendText(const char *msg)
{
    if (!radioReady || !msg) {
        return false;
    }

    size_t msgLen = strlen(msg);
    if (msgLen > 240) msgLen = 240;

    uint8_t pkt[4 + 240];
    pkt[0] = 0xA5;
    pkt[1] = 0x5C;
    pkt[2] = (uint8_t)((myShortId >> 8) & 0xFF);
    pkt[3] = (uint8_t)(myShortId & 0xFF);
    memcpy(&pkt[4], msg, msgLen);

    radio.clearPacketReceivedAction();
    int state = loraTransmitSafe(pkt, 4 + msgLen);
    rxPacketFlag = false;
    radio.setPacketReceivedAction(onLoraDio0);
    radio.startReceive();

    if (state == RADIOLIB_ERR_NONE) {
        Serial.printf("[LORA TX DATA] (%s) Sent: \"%s\"\n", myNodeId, msg);
        displayShowLoraStatus(myNodeId, onlinePeerCount, "TX Data", displayGetBrightnessPct());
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
    int state = loraTransmitSafe(data, len);
    rxPacketFlag = false;
    radio.setPacketReceivedAction(onLoraDio0);
    radio.startReceive();

    return (state == RADIOLIB_ERR_NONE);
}

bool loraSendVoicePcm8k(const int16_t *pcm8k, size_t sampleCount)
{
    if (!radioReady || !pcm8k || sampleCount == 0) {
        return false;
    }

    // 360 samples (45ms @ 8kHz) -> 180B 4-bit IMA-ADPCM + 10B header = 190B LoRa packet (8x compression!)
    constexpr size_t SAMPLES_PER_CHUNK = 360;
    uint8_t totalChunks = (uint8_t)((sampleCount + SAMPLES_PER_CHUNK - 1) / SAMPLES_PER_CHUNK);
    uint8_t msgId = nextVoiceMsgId++;
    uint8_t pkt[10 + (SAMPLES_PER_CHUNK / 2)];

    Serial.printf("[LORA TX VOICE] (%s) Compressing %u samples (%.2fs) -> %u ADPCM pkts (msgId=%u)...\n",
                  myNodeId, (unsigned)sampleCount, (float)sampleCount / 8000.0f, totalChunks, msgId);
    displayShowLoraStatus(myNodeId, onlinePeerCount, "TX Voice", displayGetBrightnessPct());

    radio.clearPacketReceivedAction();
    bool allOk = true;
    int32_t pred = 0;
    int stepIdx = 0;
    size_t sampleOffset = 0;

    for (uint8_t seq = 0; seq < totalChunks; seq++) {
        size_t chunkSamples = sampleCount - sampleOffset;
        if (chunkSamples > SAMPLES_PER_CHUNK) chunkSamples = SAMPLES_PER_CHUNK;
        if (chunkSamples & 1) chunkSamples--; // Keep even pair count per byte
        if (chunkSamples == 0) break;

        // Store exact ADPCM state in packet header so lost packets never corrupt following packets
        int16_t pred16 = (int16_t)pred;
        pkt[0] = 0xA5;
        pkt[1] = 0x5A;
        pkt[2] = (uint8_t)((myShortId >> 8) & 0xFF);
        pkt[3] = (uint8_t)(myShortId & 0xFF);
        pkt[4] = msgId;
        pkt[5] = seq;
        pkt[6] = totalChunks;
        pkt[7] = (uint8_t)(pred16 & 0xFF);
        pkt[8] = (uint8_t)((pred16 >> 8) & 0xFF);
        pkt[9] = (uint8_t)stepIdx;

        size_t adpcmBytes = chunkSamples / 2;
        for (size_t i = 0; i < adpcmBytes; i++) {
            uint8_t n0 = imaEncodeSample(pcm8k[sampleOffset + i * 2], pred, stepIdx);
            uint8_t n1 = imaEncodeSample(pcm8k[sampleOffset + i * 2 + 1], pred, stepIdx);
            pkt[10 + i] = (uint8_t)(n0 | (n1 << 4));
        }

        int state = loraTransmitSafe(pkt, 10 + adpcmBytes);
        if (state != RADIOLIB_ERR_NONE) {
            allOk = false;
            Serial.printf("[LORA TX VOICE] Chunk %u/%u failed (err=%d)\n", seq + 1, totalChunks, state);
            break;
        }
        sampleOffset += chunkSamples;
        delay(8);
    }

    rxPacketFlag = false;
    radio.setPacketReceivedAction(onLoraDio0);
    radio.startReceive();

    Serial.printf("[LORA TX VOICE] %s -> back in RX mode.\n", allOk ? "Done" : "Aborted");
    displayShowLoraStatus(myNodeId, onlinePeerCount, allOk ? "TX OK" : "TX Fail", displayGetBrightnessPct());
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
    } else if (millis() - lastIrqPollMs >= 10) {
        lastIrqPollMs = millis();
        uint16_t irq = radio.getIRQFlags();
        if (irq & 0x20) {
            crcErrCount++;
            radio.startReceive();
        } else if (irq & 0x40) {
            if (!warnedDio0Missing) {
                warnedDio0Missing = true;
                Serial.println("[LORA WARN] RX caught via SPI poll (DIO0 GPIO 21 ISR did not fire -> check DIO0 wire!)");
            }
            handleIncomingPacket();
        }
    }

    // Flush speaker & mobile Wi-Fi jitter buffer if tail packets stopped arriving for > 450 ms
    if (!rxVoicePlaybackStarted && rxVoiceChunksGot > 0 && (millis() - rxLastVoiceChunkMs >= 450)) {
        rxVoicePlaybackStarted = true;
        voiceStartSpeakerPlayback();
        wifiLoraPushControl("CTRL:PLAY");
        displayShowLoraStatus(myNodeId, onlinePeerCount, "Playing RX", displayGetBrightnessPct());
    }

    pruneExpiredPeers();

    if ((int32_t)(millis() - nextHeartbeatMs) >= 0) {
        sendHeartbeatBeacon();
        nextHeartbeatMs = millis() + 5000 + random(0, 1200);
    }

    bool pttPressed = (digitalRead(PIN_PTT) == LOW);
    if (pttPressed && !lastPttPressed) {
        pttPressStartMs = millis();
        voiceStartLoraRecord();
        Serial.println("[PTT] Pressed -> Recording mic for Walkie-Talkie LoRa TX...");
        displayShowLoraStatus(myNodeId, onlinePeerCount, "PTT REC", displayGetBrightnessPct());
    } else if (!pttPressed && lastPttPressed) {
        uint32_t heldMs = millis() - pttPressStartMs;
        size_t pcmSamples = 0;
        int32_t recPeak = 0;
        const int16_t *pcmData = voiceStopLoraRecord(&pcmSamples, &recPeak);

        Serial.printf("[PTT] Released (%lums) -> %u samples (8kHz), micRawPeak=%ld\n",
                      (unsigned long)heldMs, (unsigned)pcmSamples, (long)recPeak);

        if (heldMs < 250 || pcmSamples < 400) {
            loraSendText("PING");
        } else {
            if (recPeak < 12) {
                Serial.println("[PTT WARN] Mic peak near 0! Check INMP441 wiring (SD:5, BCLK:42, LRC:41, 3.3V, L/R)");
                displayShowVoiceText("Mic Signal = 0!", "Check INMP441 wiring", 1);
            }
            loraSendVoicePcm8k(pcmData, pcmSamples);
        }
    }
    lastPttPressed = pttPressed;
}

bool loraIsReady()
{
    return radioReady;
}

bool loraIsTxOk()
{
    return radioReady && lastTxOk;
}

const char *loraGetSelfId()
{
    initSelfIdentity();
    return myNodeId;
}

int loraGetOnlineCount()
{
    return onlinePeerCount;
}

void loraPrintPeers()
{
    initSelfIdentity();
    Serial.printf("\n[LORA PEERS] Self: %s | Online Devices: %d | HB_TX=%lu HB_RX=%lu CRC_ERR=%lu\n",
                  myNodeId, onlinePeerCount, (unsigned long)hbTxCount, (unsigned long)hbRxCount, (unsigned long)crcErrCount);
    for (int i = 0; i < MAX_PEERS; i++) {
        if (peers[i].active) {
            uint32_t ageSec = (millis() - peers[i].lastSeenMs) / 1000;
            Serial.printf("  - NODE-%04X | RSSI: %.1f dBm | SNR: %.1f dB | Last seen: %lus ago\n",
                          peers[i].id, peers[i].rssi, peers[i].snr, (unsigned long)ageSec);
        }
    }
    Serial.println();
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
