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

    // Online peer tracking (auto-detects other LoRa Pocket Nodes without hardcoded IDs)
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

    // PTT tracking (short tap = send PING text; hold >= 250ms = record & send voice over LoRa)
    bool lastPttPressed = false;
    uint32_t pttPressStartMs = 0;
    uint8_t nextVoiceMsgId = 1;

    // IMA-ADPCM Decoder state for incoming LoRa voice packets
    uint16_t rxVoiceSender = 0;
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

    void sendHeartbeatBeacon()
    {
        if (!radioReady || voiceIsRecordingForLora()) return;
        uint8_t hb[4] = {
            0xA5, 0x5B,
            (uint8_t)((myShortId >> 8) & 0xFF),
            (uint8_t)(myShortId & 0xFF)
        };
        radio.clearPacketReceivedAction();
        radio.transmit(hb, sizeof(hb));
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
            markPeerSeen(senderId, rssi, snr);
            return;
        }

        // 2. Voice-over-LoRa packet: [0xA5, 0x5A, idHi, idLo, msgId, seqIdx, totalChunks, adpcm...]
        if (pktLen >= 8 && rxBuf[0] == 0xA5 && rxBuf[1] == 0x5A) {
            uint16_t senderId   = ((uint16_t)rxBuf[2] << 8) | rxBuf[3];
            uint8_t msgId       = rxBuf[4];
            uint8_t seqIdx      = rxBuf[5];
            uint8_t totalChunks = rxBuf[6];
            size_t payloadLen   = pktLen - 7;

            if (senderId == myShortId) return;
            markPeerSeen(senderId, rssi, snr);

            if (seqIdx == 0 || msgId != rxVoiceMsgId || senderId != rxVoiceSender) {
                rxVoiceSender = senderId;
                rxVoiceMsgId = msgId;
                rxAdpcmPred = 0;
                rxAdpcmStepIdx = 0;
                char note[72];
                snprintf(note, sizeof(note), "Voice from NODE-%04X (burst #%u, %u pkts)",
                         senderId, msgId, totalChunks);
                wifiLoraPushRxText(note, rssi, snr);
            }

            int16_t pcm16k[760];
            size_t outSamples = 0;
            int16_t prev = (int16_t)rxAdpcmPred;

            for (size_t i = 0; i < payloadLen && outSamples + 4 <= 760; i++) {
                uint8_t byteVal = rxBuf[7 + i];
                int16_t s0 = imaDecodeNibble(byteVal & 0x0F);
                pcm16k[outSamples++] = (int16_t)(((int32_t)prev + s0) / 2);
                pcm16k[outSamples++] = s0;

                int16_t s1 = imaDecodeNibble((byteVal >> 4) & 0x0F);
                pcm16k[outSamples++] = (int16_t)(((int32_t)s0 + s1) / 2);
                pcm16k[outSamples++] = s1;
                prev = s1;
            }
            wifiAudioPushSamples(pcm16k, outSamples);

            Serial.printf("[LORA RX AUDIO] From NODE-%04X msg=%u chunk=%u/%u (%uB) | RSSI: %.1f dBm | SNR: %.1f dB\n",
                          senderId, msgId, seqIdx + 1, totalChunks, (unsigned)payloadLen, rssi, snr);
            displayShowLoraStatus(myNodeId, onlinePeerCount, "RX Voice", displayGetBrightnessPct());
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

    Serial.printf("[LORA] Self ID: %s | Initializing RA-02 (SX1278 433 MHz) on SPI3...\n", myNodeId);
    int state = radio.begin(433.0, 250.0, 7, 5, 0x12, 17, 8);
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
    Serial.printf("[LORA] Ready! %s | 433.0 MHz | Online Devices: 0\n", myNodeId);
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
    int state = radio.transmit(pkt, 4 + msgLen);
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

    constexpr size_t CHUNK_PAYLOAD = 180; // 180B ADPCM + 7B header = 187B per LoRa frame
    uint8_t totalChunks = (uint8_t)((len + CHUNK_PAYLOAD - 1) / CHUNK_PAYLOAD);
    uint8_t msgId = nextVoiceMsgId++;
    uint8_t pkt[7 + CHUNK_PAYLOAD];

    Serial.printf("[LORA TX VOICE] (%s) Sending %u bytes (%u packets, msgId=%u)...\n",
                  myNodeId, (unsigned)len, totalChunks, msgId);
    displayShowLoraStatus(myNodeId, onlinePeerCount, "TX Voice", displayGetBrightnessPct());

    radio.clearPacketReceivedAction();
    bool allOk = true;
    size_t offset = 0;

    for (uint8_t seq = 0; seq < totalChunks; seq++) {
        size_t chunkLen = len - offset;
        if (chunkLen > CHUNK_PAYLOAD) chunkLen = CHUNK_PAYLOAD;

        pkt[0] = 0xA5;
        pkt[1] = 0x5A;
        pkt[2] = (uint8_t)((myShortId >> 8) & 0xFF);
        pkt[3] = (uint8_t)(myShortId & 0xFF);
        pkt[4] = msgId;
        pkt[5] = seq;
        pkt[6] = totalChunks;
        memcpy(&pkt[7], adpcmData + offset, chunkLen);

        int state = radio.transmit(pkt, 7 + chunkLen);
        if (state != RADIOLIB_ERR_NONE) {
            allOk = false;
            Serial.printf("[LORA TX VOICE] Chunk %u/%u failed (err=%d)\n", seq + 1, totalChunks, state);
            break;
        }
        offset += chunkLen;
        delay(2);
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
        Serial.println("[PTT] Pressed -> Recording mic for LoRa...");
        displayShowLoraStatus(myNodeId, onlinePeerCount, "PTT REC", displayGetBrightnessPct());
    } else if (!pttPressed && lastPttPressed) {
        uint32_t heldMs = millis() - pttPressStartMs;
        size_t adpcmBytes = 0;
        const uint8_t *adpcmData = voiceStopLoraRecord(&adpcmBytes);

        if (heldMs < 250 || adpcmBytes < 40) {
            loraSendText("PING");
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
    Serial.printf("\n[LORA PEERS] Self: %s | Online Devices: %d\n", myNodeId, onlinePeerCount);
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
