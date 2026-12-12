#include "wifi_audio.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

namespace {
    const char *WIFI_SSID = "";
    const char *WIFI_PASS = "";

    const char *AP_SSID = "PocketNode-Audio";
    const char *AP_PASS = "12345678";

    WebServer httpServer(80);
    WebSocketsServer wsServer(81);

    char ipStr[24] = "0.0.0.0";
    volatile uint8_t connectedClients = 0;

    // 16 kHz mono ring buffer for LORA-RECEIVED audio only (65536 samples = ~4.1s in PSRAM)
    constexpr size_t RING_CAP_PSRAM = 65536;
    int16_t *ringBuf = nullptr;
    size_t ringCap = 0;
    volatile size_t ringHead = 0;
    volatile size_t ringTail = 0;
    volatile uint32_t lastPushMs = 0;
    portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

    // Text/Status/Control state -> Core 0 WebSocket broadcast
    char pendingRxText[240] = {0};
    volatile bool hasPendingRxText = false;
    char latestStatusLine[160] = "STATUS:NODE-????|0|None";
    volatile bool hasPendingStatus = false;
    volatile bool needPrimeBeforeAudio = false;
    volatile bool needPlayAfterFlush = false;
    portMUX_TYPE textMux = portMUX_INITIALIZER_UNLOCKED;

    constexpr size_t CHUNK_SAMPLES = 512;
    int16_t txChunk[CHUNK_SAMPLES];
    TaskHandle_t wifiTaskHandle = nullptr;

    const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Pocket Node — LoRa RX Listener</title>
  <style>
    body{font-family:system-ui,sans-serif;background:#0b1220;color:#e2e8f0;text-align:center;padding:20px 14px;margin:0}
    .card{max-width:460px;margin:auto;background:#162033;border-radius:16px;padding:22px;box-shadow:0 8px 24px rgba(0,0,0,.45)}
    h2{margin:0 0 6px;color:#38bdf8}
    p.sub{margin:0 0 12px;color:#94a3b8;font-size:14px}
    .pill{display:inline-block;padding:6px 12px;border-radius:999px;font-size:13px;font-weight:700;margin-bottom:14px;background:#1e293b;color:#cbd5e1}
    .pill.online{background:#064e3b;color:#6ee7b7}
    button{background:#22c55e;color:#052e16;border:none;border-radius:12px;padding:14px 24px;font-size:17px;font-weight:700;cursor:pointer;width:100%}
    button.stop{background:#ef4444;color:#fff}
    #status{margin-top:12px;color:#94a3b8;font-size:14px}
    .bar-bg{height:12px;background:#0f172a;border-radius:8px;margin-top:14px;overflow:hidden}
    #bar{height:100%;width:0%;background:#38bdf8;transition:width 40ms}
    #log{margin-top:16px;background:#0f172a;border-radius:10px;padding:12px;text-align:left;height:180px;overflow-y:auto;font-family:monospace;font-size:13px;color:#a5f3fc;border:1px solid #1e293b}
    .line{margin-bottom:6px;border-bottom:1px solid #1e293b;padding-bottom:4px}
  </style>
</head>
<body>
  <div class="card">
    <h2>Pocket Node — LoRa RX</h2>
    <p class="sub">Listening ONLY to packets &amp; voice received over 433 MHz LoRa</p>
    <div id="peerBadge" class="pill">Self: -- | Online Devices: 0</div>
    <button id="btn" onclick="toggle()">Connect &amp; Listen to LoRa RX</button>
    <button id="toneBtn" style="margin-top:8px;background:#334155;color:#e2e8f0;padding:10px;font-size:14px" onclick="testTone()">Test Phone Speaker</button>
    <div class="bar-bg"><div id="bar"></div></div>
    <div id="status">Disconnected</div>
    <div id="log"><div class="line">Waiting for LoRa RX packets...</div></div>
  </div>
  <script>
    let ws=null, ctx=null, node=null, running=false, playArmed=false;
    const IN_CAP=98304;
    const ring=new Float32Array(IN_CAP);
    let rHead=0, rTail=0, phase=0, lastS=0, rxFrames=0, emptyTicks=0;

    function avail(){ return (rHead>=rTail)?(rHead-rTail):(IN_CAP-rTail+rHead); }
    function addLog(txt){
      const el=document.getElementById('log');
      const d=document.createElement('div');
      d.className='line';
      d.textContent=new Date().toLocaleTimeString()+' — '+txt;
      el.prepend(d);
    }
    function updateBadge(raw){
      const parts=raw.slice(7).split('|');
      const selfId=parts[0]||'NODE';
      const cnt=parseInt(parts[1]||'0',10);
      const peers=parts[2]||'None';
      const b=document.getElementById('peerBadge');
      b.textContent='Self: '+selfId+' | Online Devices: '+cnt+(cnt>0?' ('+peers+')':'');
      b.className=cnt>0?'pill online':'pill';
    }
    function ensureCtx(){
      if(!ctx){ ctx=new (window.AudioContext||window.webkitAudioContext)(); }
      if(ctx.state==='suspended'){ ctx.resume(); }
    }
    function testTone(){
      ensureCtx();
      const osc=ctx.createOscillator();
      const g=ctx.createGain();
      osc.frequency.value=880;
      g.gain.value=0.18;
      osc.connect(g); g.connect(ctx.destination);
      osc.start(); osc.stop(ctx.currentTime+0.25);
      addLog('Local 880Hz phone speaker test played');
    }

    function toggle(){
      if(running){ stop(); return; }
      running=true; playArmed=false; rHead=0; rTail=0; phase=0; lastS=0; rxFrames=0; emptyTicks=0;
      const btn=document.getElementById('btn');
      btn.textContent='Disconnect'; btn.className='stop';
      ensureCtx();

      const ratio=16000/ctx.sampleRate;
      node=ctx.createScriptProcessor(2048, 1, 1);
      node.onaudioprocess=(e)=>{
        const out=e.outputBuffer.getChannelData(0);
        if(!playArmed){
          if(avail()>=24000){ playArmed=true; emptyTicks=0; }
          else { out.fill(0); return; }
        }
        if(avail()<64){
          out.fill(0);
          emptyTicks++;
          // Tolerate ~250ms of Wi-Fi jitter before dis-arming playback
          if(emptyTicks>6){
            playArmed=false;
            document.getElementById('bar').style.width='0%';
            if(ws && ws.readyState===1) document.getElementById('status').textContent='Connected — Listening for LoRa RX (frames:'+rxFrames+')';
          }
          return;
        }
        emptyTicks=0;
        for(let i=0;i<out.length;i++){
          phase+=ratio;
          while(phase>=1.0 && avail()>1){
            lastS=ring[rTail];
            rTail=(rTail+1)%IN_CAP;
            phase-=1.0;
          }
          const nextS=(avail()>0)?ring[rTail]:lastS;
          out[i]=lastS+(nextS-lastS)*Math.min(1,phase);
        }
      };
      node.connect(ctx.destination);

      ws=new WebSocket('ws://'+location.hostname+':81/');
      ws.binaryType='arraybuffer';
      ws.onopen=()=>{ document.getElementById('status').textContent='Connected — Listening for LoRa RX'; addLog('WebSocket connected'); };
      ws.onclose=()=>{ document.getElementById('status').textContent='Disconnected'; if(running) stop(); };
      ws.onmessage=(ev)=>{
        if(typeof ev.data === 'string'){
          if(ev.data.startsWith('STATUS:')){ updateBadge(ev.data); return; }
          if(ev.data==='CTRL:PRIME'){ playArmed=false; rHead=0; rTail=0; phase=0; lastS=0; emptyTicks=0; document.getElementById('status').textContent='Buffering LoRa Voice...'; return; }
          if(ev.data==='CTRL:PLAY'){ if(avail()>0){ playArmed=true; emptyTicks=0; document.getElementById('status').textContent='Playing LoRa Voice ('+Math.round(avail()/16)+'ms)'; } return; }
          addLog(ev.data);
          return;
        }
        const pcm=new Int16Array(ev.data);
        rxFrames++;
        let peak=0;
        for(let i=0;i<pcm.length;i++){
          const s=pcm[i]/32768.0;
          const nextH=(rHead+1)%IN_CAP;
          if(nextH===rTail) rTail=(rTail+1)%IN_CAP;
          ring[rHead]=s;
          rHead=nextH;
          const a=s<0?-s:s;
          if(a>peak) peak=a;
        }
        document.getElementById('bar').style.width=Math.min(100, Math.round(peak*140))+'%';
        if(!playArmed){
          document.getElementById('status').textContent='Buffering LoRa Voice ('+Math.round(avail()/16)+'ms | f='+rxFrames+')';
        }
      };
    }
    function stop(){
      running=false; playArmed=false;
      const btn=document.getElementById('btn');
      btn.textContent='Connect & Listen to LoRa RX'; btn.className='';
      if(ws){ ws.close(); ws=null; }
      if(node){ node.disconnect(); node=null; }
      if(ctx){ ctx.close(); ctx=null; }
      document.getElementById('bar').style.width='0%';
      document.getElementById('status').textContent='Disconnected';
    }
  </script>
</body>
</html>
)rawliteral";

    void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length)
    {
        switch (type) {
            case WStype_CONNECTED:
                connectedClients++;
                hasPendingStatus = true;
                Serial.printf("[WIFI RX] Listener #%u connected (%u total)\n", num, connectedClients);
                break;
            case WStype_DISCONNECTED:
                if (connectedClients > 0) connectedClients--;
                Serial.printf("[WIFI RX] Listener #%u disconnected (%u total)\n", num, connectedClients);
                break;
            default:
                break;
        }
    }

    void wifiStreamTask(void *param)
    {
        for (;;) {
            httpServer.handleClient();
            wsServer.loop();

            if (connectedClients > 0 && ringBuf != nullptr) {
                if (hasPendingStatus) {
                    char stCopy[160];
                    portENTER_CRITICAL(&textMux);
                    snprintf(stCopy, sizeof(stCopy), "%s", latestStatusLine);
                    hasPendingStatus = false;
                    portEXIT_CRITICAL(&textMux);
                    wsServer.broadcastTXT(stCopy);
                }

                if (hasPendingRxText) {
                    char msgCopy[240];
                    portENTER_CRITICAL(&textMux);
                    snprintf(msgCopy, sizeof(msgCopy), "%s", pendingRxText);
                    hasPendingRxText = false;
                    portEXIT_CRITICAL(&textMux);
                    wsServer.broadcastTXT(msgCopy);
                }

                // 1. ALWAYS send CTRL:PRIME BEFORE draining any binary PCM frames!
                if (needPrimeBeforeAudio) {
                    portENTER_CRITICAL(&textMux);
                    needPrimeBeforeAudio = false;
                    portEXIT_CRITICAL(&textMux);
                    wsServer.broadcastTXT("CTRL:PRIME");
                }

                // 2. Stream up to 2 chunks per tick so SoftAP TCP never overflows; flush <512 tail after 35ms
                for (int pass = 0; pass < 2; pass++) {
                    size_t sendCount = 0;
                    portENTER_CRITICAL(&ringMux);
                    size_t available = (ringHead >= ringTail) ? (ringHead - ringTail) : (ringCap - ringTail + ringHead);
                    bool flushTail = (available > 0 && available < CHUNK_SAMPLES && (millis() - lastPushMs >= 35));
                    if (available >= CHUNK_SAMPLES || flushTail) {
                        sendCount = (available > CHUNK_SAMPLES) ? CHUNK_SAMPLES : available;
                        for (size_t i = 0; i < sendCount; i++) {
                            txChunk[i] = ringBuf[ringTail];
                            ringTail = (ringTail + 1) % ringCap;
                        }
                    }
                    portEXIT_CRITICAL(&ringMux);

                    if (sendCount == 0) {
                        break;
                    }
                    wsServer.broadcastBIN((uint8_t *)txChunk, sendCount * sizeof(int16_t));
                    wsServer.loop();
                }

                // 3. Send CTRL:PLAY ONLY after all queued audio samples have been flushed to the browser!
                if (needPlayAfterFlush) {
                    portENTER_CRITICAL(&ringMux);
                    size_t rem = (ringHead >= ringTail) ? (ringHead - ringTail) : (ringCap - ringTail + ringHead);
                    portEXIT_CRITICAL(&ringMux);
                    if (rem == 0) {
                        portENTER_CRITICAL(&textMux);
                        needPlayAfterFlush = false;
                        portEXIT_CRITICAL(&textMux);
                        wsServer.broadcastTXT("CTRL:PLAY");
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

const char *wifiAudioInit()
{
    if (!ringBuf) {
        size_t cap = psramFound() ? RING_CAP_PSRAM : 16384;
        ringBuf = (int16_t *)(psramFound() ? ps_malloc(cap * sizeof(int16_t)) : malloc(cap * sizeof(int16_t)));
        if (ringBuf) ringCap = cap;
    }

    bool connectedSta = false;

    if (WIFI_SSID && WIFI_SSID[0] != '\0') {
        Serial.printf("[WIFI RX] Connecting to Wi-Fi '%s'...\n", WIFI_SSID);
        WiFi.mode(WIFI_STA);
        WiFi.setTxPower(WIFI_POWER_11dBm);
        WiFi.begin(WIFI_SSID, WIFI_PASS);

        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && (millis() - t0 < 8000)) {
            delay(200);
        }
        if (WiFi.status() == WL_CONNECTED) {
            connectedSta = true;
            snprintf(ipStr, sizeof(ipStr), "%s", WiFi.localIP().toString().c_str());
            Serial.printf("[WIFI RX] Connected! LoRa RX Monitor: http://%s\n", ipStr);
        }
    }

    if (!connectedSta) {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(AP_SSID, AP_PASS);
        WiFi.setTxPower(WIFI_POWER_11dBm);
        snprintf(ipStr, sizeof(ipStr), "%s", WiFi.softAPIP().toString().c_str());
        Serial.printf("[WIFI RX] Hotspot started (LoRa RX only)! Wi-Fi: '%s' | Pass: '%s' | Open: http://%s\n",
                      AP_SSID, AP_PASS, ipStr);
    }

    httpServer.on("/", []() {
        httpServer.send_P(200, "text/html", INDEX_HTML);
    });
    httpServer.begin();

    wsServer.begin();
    wsServer.onEvent(onWsEvent);

    xTaskCreatePinnedToCore(wifiStreamTask, "wifi_lora_rx", 6144, nullptr, 1, &wifiTaskHandle, 0);
    return ipStr;
}

void wifiAudioPushSamples(const int16_t *monoSamples, size_t sampleCount)
{
    if (connectedClients == 0 || !ringBuf || !monoSamples || sampleCount == 0) {
        return;
    }

    portENTER_CRITICAL(&ringMux);
    for (size_t i = 0; i < sampleCount; i++) {
        size_t nextHead = (ringHead + 1) % ringCap;
        if (nextHead == ringTail) {
            ringTail = (ringTail + 1) % ringCap;
        }
        ringBuf[ringHead] = monoSamples[i];
        ringHead = nextHead;
    }
    lastPushMs = millis();
    portEXIT_CRITICAL(&ringMux);
}

void wifiLoraPushRxText(const char *msg, float rssi, float snr)
{
    if (!msg || connectedClients == 0) {
        return;
    }
    portENTER_CRITICAL(&textMux);
    snprintf(pendingRxText, sizeof(pendingRxText), "[LoRa RX | RSSI %.1fdBm | SNR %.1fdB] %s",
             rssi, snr, msg);
    hasPendingRxText = true;
    portEXIT_CRITICAL(&textMux);
}

void wifiLoraPushStatus(const char *selfId, int onlineCount, const char *peerList)
{
    portENTER_CRITICAL(&textMux);
    snprintf(latestStatusLine, sizeof(latestStatusLine), "STATUS:%s|%d|%s",
             selfId ? selfId : "NODE",
             onlineCount,
             (peerList && peerList[0]) ? peerList : "None");
    hasPendingStatus = true;
    portEXIT_CRITICAL(&textMux);
}

void wifiLoraResetRxStream()
{
    portENTER_CRITICAL(&ringMux);
    ringHead = 0;
    ringTail = 0;
    portEXIT_CRITICAL(&ringMux);

    if (connectedClients == 0) {
        return;
    }
    portENTER_CRITICAL(&textMux);
    needPrimeBeforeAudio = true;
    needPlayAfterFlush = false;
    portEXIT_CRITICAL(&textMux);
}

void wifiLoraPushControl(const char *ctrl)
{
    if (!ctrl || connectedClients == 0) {
        return;
    }
    if (strcmp(ctrl, "CTRL:PRIME") == 0) {
        wifiLoraResetRxStream();
        return;
    }
    if (strcmp(ctrl, "CTRL:PLAY") == 0) {
        portENTER_CRITICAL(&textMux);
        needPlayAfterFlush = true;
        portEXIT_CRITICAL(&textMux);
    }
}

void wifiAudioUpdate()
{
    // Handled on Core 0 by wifiStreamTask
}

uint8_t wifiAudioClientCount()
{
    return connectedClients;
}
