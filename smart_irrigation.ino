/*
  ESP32 Soil Moisture Monitor + Valve Control (Local Web Dashboard)
  -----------------------------------------------------------------
  Sensor : DFRobot Analog Soil Moisture Sensor
           - SEN0193 Capacitive (recommended)  -> higher raw = DRIER
           - SEN0114 Resistive                 -> higher raw = WETTER
           Two-point calibration handles either direction automatically.
  Board  : ESP32 DevKit (WROOM-32)
  Relay  : 1-channel ACTIVE-LOW relay module (IN = LOW -> relay ON -> valve OPEN)

  WIRING
  ------
  Soil sensor   VCC  -> ESP32 3.3V   (keep at 3.3V so output never exceeds ADC range)
                GND  -> ESP32 GND
                AOUT -> GPIO34        (ADC1 only! ADC2 pins don't work while WiFi is on)

  Relay module  VCC  -> 5V (VIN)      (see relay note below)
                GND  -> GND
                IN   -> GPIO26

  Valve (12V solenoid example):
                12V+ -> Relay COM
                Relay NO -> Valve +
                Valve -  -> 12V-
                Put a flyback diode (1N4007) across the valve coil if it's DC
                (stripe/cathode to +).

  RELAY NOTE: Many 5V active-low modules don't fully turn OFF with a 3.3V HIGH.
  If the relay stays on / buzzes, either power the module VCC from 3.3V (if its
  coil allows), use a module with a JD-VCC jumper (VCC=3.3V, JD-VCC=5V), or add
  a transistor/level shifter.

  ACCESS
  ------
  - Fill in WIFI_SSID / WIFI_PASS below. Open  http://soilmon.local  or the IP
    shown in Serial Monitor (115200 baud).
  - If your WiFi can't be reached in 15 s, the ESP32 makes its own hotspot:
    SSID "SoilMonitor" / pass "soil1234"  ->  open http://192.168.4.1

  API (for integrating with other systems)
  ---
  GET  /api/status                     live readings + settings (JSON)
  GET  /api/history                    last hour of moisture + valve state
  POST /api/valve     state=open|close (switches to MANUAL mode)
  POST /api/mode      auto=1|0
  POST /api/settings  low, high, maxOn, minOff
  POST /api/calibrate point=dry|wet   (uses current reading)

  No extra libraries needed - only the ESP32 Arduino core.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>

// ======================= USER CONFIG =======================
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

const char* AP_SSID   = "SoilMonitor";   // fallback hotspot
const char* AP_PASS   = "soil1234";      // min 8 chars
const char* HOSTNAME  = "soilmon";       // -> http://soilmon.local

const int  PIN_SENSOR       = 14;        // ADC1 pin
const int  PIN_RELAY        = 26;
const bool RELAY_ACTIVE_LOW = true;

// Sensor fault detection (disconnected / shorted sensor -> valve forced closed in AUTO).
// Set to false if you use the RESISTIVE SEN0114, which legitimately reads ~0 in dry air.
const bool ENABLE_FAULT_DETECT = true;
const int  FAULT_RAW_LOW  = 20;
const int  FAULT_RAW_HIGH = 4090;

const uint32_t SAMPLE_MS        = 500;   // sensor read interval
const uint32_t HIST_INTERVAL_S  = 15;    // chart point every 15 s
const int      HIST_LEN         = 240;   // 240 x 15 s = 1 hour
const uint32_t BOOT_SETTLE_MS   = 5000;  // don't auto-open right after boot
// ===========================================================

struct Settings {
  int      dryRaw   = 2900;  // raw reading in dry air  (calibrate!)
  int      wetRaw   = 1300;  // raw reading in water    (calibrate!)
  int      lowPct   = 35;    // AUTO: open valve when moisture <= this
  int      highPct  = 60;    // AUTO: close valve when moisture >= this
  bool     autoMode = true;
  uint32_t maxOnSec = 300;   // safety: never keep valve open longer than this
  uint32_t minOffSec = 60;   // soak/rest time before re-opening in AUTO
} cfg;

Preferences prefs;
WebServer   server(80);

// ---- runtime state ----
float    filteredRaw   = 0;
int      rawValue      = 0;
float    moisturePct   = 0;
bool     sensorFault   = false;

bool     valveOpen     = false;
uint32_t valveOpenedAt = 0;
uint32_t valveClosedAt = 0;
bool     everClosed    = false;

char     lastEvent[80] = "Boot";
uint32_t lastEventAt   = 0;

bool     apMode        = false;

int16_t  histPct[HIST_LEN];   // pct * 10
uint8_t  histValve[HIST_LEN];
int      histCount = 0, histHead = 0;

uint32_t tSample = 0, tHist = 0, tWifi = 0, tSerial = 0;

// ======================= HTML DASHBOARD =======================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Soil Moisture & Valve</title>
<style>
:root{--bg:#0f1720;--card:#17212b;--line:#243140;--txt:#e6edf3;--mut:#8b9bab;--acc:#3fb950;--blue:#58a6ff;--red:#f85149;--amb:#d29922}
*{box-sizing:border-box}body{margin:0;font-family:system-ui,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--txt)}
header{padding:14px 18px;display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid var(--line);gap:10px}
h1{font-size:18px;margin:0}.mut{color:var(--mut);font-size:13px}
main{display:grid;gap:14px;padding:14px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));max-width:1100px;margin:auto}
.card{background:var(--card);border-radius:12px;padding:16px}.wide{grid-column:1/-1}
.card h2{font-size:13px;margin:0 0 12px;color:var(--mut);text-transform:uppercase;letter-spacing:.06em}
.gauge{width:190px;height:190px;border-radius:50%;margin:6px auto 12px;display:grid;place-items:center;background:conic-gradient(var(--blue) 0deg,var(--line) 0deg)}
.gauge>div{width:150px;height:150px;border-radius:50%;background:var(--card);display:grid;place-items:center;text-align:center}
.big{font-size:42px;font-weight:700}
.row{display:flex;justify-content:space-between;padding:7px 0;border-bottom:1px solid var(--line);font-size:14px;gap:10px}
.pill{padding:3px 12px;border-radius:99px;font-weight:700;font-size:13px}
.on{background:#1f6f3a}.off{background:#3a4552}
button{background:var(--line);color:var(--txt);border:1px solid #33465a;border-radius:8px;padding:10px 14px;font-size:14px;cursor:pointer}
button:active{transform:scale(.97)}
.pri{background:#1f6feb;border-color:#1f6feb}.grn{background:#238636;border-color:#238636}.red{background:#b62324;border-color:#b62324}
.btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px}
label{display:block;font-size:13px;color:var(--mut);margin:10px 0 4px}
input{width:100%;padding:8px;border-radius:8px;border:1px solid #33465a;background:var(--bg);color:var(--txt);font-size:15px}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:0 10px}
canvas{width:100%;height:230px;display:block}
#toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);background:#33465a;padding:10px 16px;border-radius:8px;opacity:0;transition:.3s;pointer-events:none}
</style></head><body>
<header><div><h1>&#127793; Soil Moisture &amp; Valve Control</h1><div class="mut" id="net">connecting&hellip;</div></div><div class="mut" id="upd"></div></header>
<main>
<section class="card"><h2>Soil moisture</h2>
 <div class="gauge" id="gauge"><div><div><div class="big" id="pct">--</div><div class="mut">raw <span id="raw">--</span></div></div></div></div>
 <div class="row"><span>Condition</span><b id="soil">--</b></div>
 <div class="row"><span>Auto thresholds</span><span id="thr">--</span></div>
</section>
<section class="card"><h2>Valve</h2>
 <div class="row"><span>State</span><span class="pill off" id="valve">--</span></div>
 <div class="row"><span>Mode</span><b id="mode">--</b></div>
 <div class="row"><span>Open for</span><span id="ontime">--</span></div>
 <div class="row"><span>Last event</span><span id="evt" class="mut" style="text-align:right">--</span></div>
 <div class="btns"><button class="grn" onclick="valve('open')">Open valve</button><button class="red" onclick="valve('close')">Close valve</button><button id="modeBtn" class="pri" onclick="toggleMode()">--</button></div>
 <p class="mut">Manual open/close switches to MANUAL mode. The max-open-time safety always applies.</p>
</section>
<section class="card wide"><h2>Last hour</h2><canvas id="chart"></canvas>
 <div class="mut" style="margin-top:6px">Line = moisture %, shaded = valve open, dashed = thresholds</div></section>
<section class="card"><h2>Automation settings</h2>
 <div class="grid2">
  <div><label>Open valve below (%)</label><input id="low" type="number" min="0" max="100"></div>
  <div><label>Close valve above (%)</label><input id="high" type="number" min="0" max="100"></div>
  <div><label>Max open time (s)</label><input id="maxOn" type="number" min="5" max="3600"></div>
  <div><label>Rest after watering (s)</label><input id="minOff" type="number" min="0" max="86400"></div>
 </div>
 <div class="btns"><button class="pri" onclick="save()">Save settings</button></div>
</section>
<section class="card"><h2>Calibration</h2>
 <div class="row"><span>Dry raw</span><span id="dryRaw">--</span></div>
 <div class="row"><span>Wet raw</span><span id="wetRaw">--</span></div>
 <p class="mut">1) Hold the sensor in dry air (or bone-dry soil), wait for the raw value to settle, tap <b>Set dry</b>.<br>2) Put it in water up to the line (or fully saturated soil), wait, tap <b>Set wet</b>.</p>
 <div class="btns"><button onclick="cal('dry')">Set dry (now)</button><button onclick="cal('wet')">Set wet (now)</button></div>
</section>
</main><div id="toast"></div>
<script>
const $=id=>document.getElementById(id);let S={},first=true;
function toast(m){const t=$('toast');t.textContent=m;t.style.opacity=1;clearTimeout(t._h);t._h=setTimeout(()=>t.style.opacity=0,2200)}
function fmt(s){s=Math.max(0,Math.round(s));const h=Math.floor(s/3600),m=Math.floor(s%3600/60),x=s%60;return h?`${h}h ${m}m`:m?`${m}m ${x}s`:`${x}s`}
async function post(u,d){const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(d)});
 const j=await r.json().catch(()=>({}));if(!r.ok){toast(j.error||'Request failed');throw new Error(j.error)}poll();return j}
async function poll(){try{S=await (await fetch('/api/status')).json();render()}catch(e){$('upd').textContent='offline'}}
function render(){
 const p=S.pct,c=S.fault?'var(--red)':p<S.low?'var(--amb)':p>S.high?'var(--blue)':'var(--acc)';
 $('pct').textContent=S.fault?'ERR':Math.round(p)+'%';$('raw').textContent=S.raw;
 $('gauge').style.background=`conic-gradient(${c} ${S.fault?360:p*3.6}deg,var(--line) 0deg)`;
 $('soil').textContent=S.fault?'Sensor fault':p<S.low?'Dry':p>S.high?'Wet':'Good';$('soil').style.color=c;
 $('thr').textContent=`open < ${S.low}%  |  close > ${S.high}%`;
 const v=$('valve');v.textContent=S.valve?'OPEN':'CLOSED';v.className='pill '+(S.valve?'on':'off');
 $('mode').textContent=S.auto?'AUTO':'MANUAL';$('modeBtn').textContent=S.auto?'Switch to MANUAL':'Switch to AUTO';
 $('ontime').textContent=S.valve?fmt(S.onSec)+' / max '+fmt(S.maxOn):'—';
 $('evt').textContent=`${S.event} (${fmt(S.eventAgo)} ago)`;
 $('dryRaw').textContent=S.dryRaw;$('wetRaw').textContent=S.wetRaw;
 $('net').textContent=`${S.wifiMode} · ${S.ip}${S.wifiMode=='STA'?' · '+S.rssi+' dBm':''}`;
 $('upd').textContent='uptime '+fmt(S.uptime);
 if(first){$('low').value=S.low;$('high').value=S.high;$('maxOn').value=S.maxOn;$('minOff').value=S.minOff;first=false}
}
function valve(s){post('/api/valve',{state:s}).then(()=>toast('Valve '+s)).catch(()=>{})}
function toggleMode(){post('/api/mode',{auto:S.auto?0:1}).then(()=>toast('Mode changed')).catch(()=>{})}
function save(){post('/api/settings',{low:$('low').value,high:$('high').value,maxOn:$('maxOn').value,minOff:$('minOff').value}).then(()=>{toast('Settings saved');hist()}).catch(()=>{})}
function cal(p){post('/api/calibrate',{point:p}).then(()=>{toast(p+' point saved');hist()}).catch(()=>{})}
async function hist(){try{draw(await (await fetch('/api/history')).json())}catch(e){}}
function draw(h){
 const cv=$('chart'),d=devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;cv.width=W*d;cv.height=H*d;
 const g=cv.getContext('2d');g.scale(d,d);g.clearRect(0,0,W,H);
 const L=36,R=8,T=8,B=20,w=W-L-R,hh=H-T-B,n=h.pct.length,Y=v=>T+hh-(v/100)*hh;
 g.font='11px system-ui';g.fillStyle='#8b9bab';g.strokeStyle='#243140';g.lineWidth=1;
 for(let y=0;y<=100;y+=25){g.beginPath();g.moveTo(L,Y(y));g.lineTo(W-R,Y(y));g.stroke();g.fillText(y+'%',4,Y(y)+4)}
 if(n<2){g.fillText('collecting data…',L+10,T+20);return}
 const X=i=>L+i*w/(n-1);
 g.fillText('-'+fmt((n-1)*h.interval),L,H-4);g.fillText('now',W-R-22,H-4);
 g.fillStyle='rgba(88,166,255,.18)';
 for(let i=0;i<n;i++)if(h.valve[i]){const x0=X(Math.max(0,i-.5)),x1=X(Math.min(n-1,i+.5));g.fillRect(x0,T,x1-x0,hh)}
 g.setLineDash([5,4]);g.strokeStyle='#d29922';
 [S.low,S.high].forEach(t=>{if(t==null)return;g.beginPath();g.moveTo(L,Y(t));g.lineTo(W-R,Y(t));g.stroke()});
 g.setLineDash([]);g.strokeStyle='#3fb950';g.lineWidth=2;g.beginPath();
 h.pct.forEach((v,i)=>i?g.lineTo(X(i),Y(v)):g.moveTo(X(i),Y(v)));g.stroke();
}
poll().then(hist);setInterval(poll,2000);setInterval(hist,15000);addEventListener('resize',hist);
</script></body></html>
)rawliteral";

// ======================= HELPERS =======================
void setEvent(const char* msg) {
  strncpy(lastEvent, msg, sizeof(lastEvent) - 1);
  lastEvent[sizeof(lastEvent) - 1] = '\0';
  lastEventAt = millis();
  Serial.printf("[EVENT] %s\n", lastEvent);
}

void writeRelay(bool on) {
  // Active-low: ON = LOW, OFF = HIGH
  digitalWrite(PIN_RELAY, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void setValve(bool open, const char* reason) {
  if (open == valveOpen) return;
  valveOpen = open;
  writeRelay(open);
  if (open) {
    valveOpenedAt = millis();
  } else {
    valveClosedAt = millis();
    everClosed = true;
  }
  char buf[80];
  snprintf(buf, sizeof(buf), "%s: %s", open ? "Opened" : "Closed", reason);
  setEvent(buf);
}

float rawToPct(int raw) {
  if (cfg.dryRaw == cfg.wetRaw) return 0;
  // Works whether the sensor reads higher-when-dry (capacitive) or higher-when-wet (resistive)
  float p = (float)(cfg.dryRaw - raw) * 100.0f / (float)(cfg.dryRaw - cfg.wetRaw);
  return constrain(p, 0.0f, 100.0f);
}

int readSensorRaw() {
  uint32_t sum = 0;
  const int N = 32;
  for (int i = 0; i < N; i++) {
    sum += analogRead(PIN_SENSOR);
    delayMicroseconds(150);
  }
  return sum / N;
}

void loadSettings() {
  prefs.begin("soil", true);
  cfg.dryRaw    = prefs.getInt("dry", cfg.dryRaw);
  cfg.wetRaw    = prefs.getInt("wet", cfg.wetRaw);
  cfg.lowPct    = prefs.getInt("low", cfg.lowPct);
  cfg.highPct   = prefs.getInt("high", cfg.highPct);
  cfg.autoMode  = prefs.getBool("auto", cfg.autoMode);
  cfg.maxOnSec  = prefs.getUInt("maxOn", cfg.maxOnSec);
  cfg.minOffSec = prefs.getUInt("minOff", cfg.minOffSec);
  prefs.end();
}

void saveSettings() {
  prefs.begin("soil", false);
  prefs.putInt("dry", cfg.dryRaw);
  prefs.putInt("wet", cfg.wetRaw);
  prefs.putInt("low", cfg.lowPct);
  prefs.putInt("high", cfg.highPct);
  prefs.putBool("auto", cfg.autoMode);
  prefs.putUInt("maxOn", cfg.maxOnSec);
  prefs.putUInt("minOff", cfg.minOffSec);
  prefs.end();
}

// ======================= SENSOR + CONTROL =======================
void sampleSensor() {
  int r = readSensorRaw();
  filteredRaw = 0.8f * filteredRaw + 0.2f * r;   // smooth out noise
  rawValue    = (int)(filteredRaw + 0.5f);
  moisturePct = rawToPct(rawValue);

  bool fault = ENABLE_FAULT_DETECT && (rawValue <= FAULT_RAW_LOW || rawValue >= FAULT_RAW_HIGH);
  if (fault && !sensorFault) setEvent("Sensor fault detected");
  if (!fault && sensorFault) setEvent("Sensor OK again");
  sensorFault = fault;
}

void controlValve() {
  uint32_t now = millis();

  // Safety applies in both modes
  if (valveOpen && (now - valveOpenedAt) >= cfg.maxOnSec * 1000UL) {
    setValve(false, "max open time reached");
    return;
  }

  if (!cfg.autoMode) return;

  if (sensorFault) {
    if (valveOpen) setValve(false, "sensor fault");
    return;
  }

  if (now < BOOT_SETTLE_MS) return;

  char why[48];
  if (valveOpen) {
    if (moisturePct >= cfg.highPct) {
      snprintf(why, sizeof(why), "soil wet (%.0f%%)", moisturePct);
      setValve(false, why);
    }
  } else {
    bool rested = !everClosed || (now - valveClosedAt) >= cfg.minOffSec * 1000UL;
    if (moisturePct <= cfg.lowPct && rested) {
      snprintf(why, sizeof(why), "soil dry (%.0f%%)", moisturePct);
      setValve(true, why);
    }
  }
}

void pushHistory() {
  histPct[histHead]   = (int16_t)(moisturePct * 10);
  histValve[histHead] = valveOpen ? 1 : 0;
  histHead = (histHead + 1) % HIST_LEN;
  if (histCount < HIST_LEN) histCount++;
}

// ======================= WEB HANDLERS =======================
void sendJson(int code, const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

void handleRoot() {
  server.send(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  uint32_t now = millis();
  String ip = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  char buf[600];
  snprintf(buf, sizeof(buf),
    "{\"raw\":%d,\"pct\":%.1f,\"fault\":%s,\"valve\":%s,\"auto\":%s,"
    "\"onSec\":%lu,\"low\":%d,\"high\":%d,\"maxOn\":%lu,\"minOff\":%lu,"
    "\"dryRaw\":%d,\"wetRaw\":%d,\"event\":\"%s\",\"eventAgo\":%lu,"
    "\"ip\":\"%s\",\"wifiMode\":\"%s\",\"rssi\":%d,\"uptime\":%lu}",
    rawValue, moisturePct,
    sensorFault ? "true" : "false",
    valveOpen ? "true" : "false",
    cfg.autoMode ? "true" : "false",
    (unsigned long)(valveOpen ? (now - valveOpenedAt) / 1000 : 0),
    cfg.lowPct, cfg.highPct,
    (unsigned long)cfg.maxOnSec, (unsigned long)cfg.minOffSec,
    cfg.dryRaw, cfg.wetRaw,
    lastEvent, (unsigned long)((now - lastEventAt) / 1000),
    ip.c_str(), apMode ? "AP" : "STA",
    apMode ? 0 : (int)WiFi.RSSI(),
    (unsigned long)(now / 1000));
  sendJson(200, buf);
}

void handleHistory() {
  String s;
  s.reserve(HIST_LEN * 8 + 64);
  s = "{\"interval\":" + String(HIST_INTERVAL_S) + ",\"pct\":[";
  int start = (histHead - histCount + HIST_LEN) % HIST_LEN;
  for (int i = 0; i < histCount; i++) {
    int idx = (start + i) % HIST_LEN;
    if (i) s += ',';
    s += String(histPct[idx] / 10.0f, 1);
  }
  s += "],\"valve\":[";
  for (int i = 0; i < histCount; i++) {
    int idx = (start + i) % HIST_LEN;
    if (i) s += ',';
    s += histValve[idx];
  }
  s += "]}";
  sendJson(200, s);
}

void handleValve() {
  String st = server.arg("state");
  if (st != "open" && st != "close") {
    sendJson(400, "{\"error\":\"state must be open or close\"}");
    return;
  }
  if (cfg.autoMode) {
    cfg.autoMode = false;
    saveSettings();
    setEvent("Switched to MANUAL (manual valve command)");
  }
  setValve(st == "open", "manual");
  sendJson(200, "{\"ok\":true}");
}

void handleMode() {
  if (!server.hasArg("auto")) {
    sendJson(400, "{\"error\":\"missing auto=1|0\"}");
    return;
  }
  cfg.autoMode = server.arg("auto").toInt() == 1;
  saveSettings();
  setEvent(cfg.autoMode ? "Mode: AUTO" : "Mode: MANUAL");
  sendJson(200, "{\"ok\":true}");
}

void handleSettings() {
  int  low    = server.hasArg("low")    ? server.arg("low").toInt()    : cfg.lowPct;
  int  high   = server.hasArg("high")   ? server.arg("high").toInt()   : cfg.highPct;
  long maxOn  = server.hasArg("maxOn")  ? server.arg("maxOn").toInt()  : (long)cfg.maxOnSec;
  long minOff = server.hasArg("minOff") ? server.arg("minOff").toInt() : (long)cfg.minOffSec;

  if (low < 0 || high > 100 || low >= high) {
    sendJson(400, "{\"error\":\"Need 0 <= open-below < close-above <= 100\"}");
    return;
  }
  if (maxOn < 5 || maxOn > 3600) {
    sendJson(400, "{\"error\":\"Max open time must be 5-3600 s\"}");
    return;
  }
  if (minOff < 0 || minOff > 86400) {
    sendJson(400, "{\"error\":\"Rest time must be 0-86400 s\"}");
    return;
  }
  cfg.lowPct = low;
  cfg.highPct = high;
  cfg.maxOnSec = (uint32_t)maxOn;
  cfg.minOffSec = (uint32_t)minOff;
  saveSettings();
  setEvent("Settings updated");
  sendJson(200, "{\"ok\":true}");
}

void handleCalibrate() {
  String p = server.arg("point");
  int newDry = cfg.dryRaw, newWet = cfg.wetRaw;
  if (p == "dry")      newDry = rawValue;
  else if (p == "wet") newWet = rawValue;
  else {
    sendJson(400, "{\"error\":\"point must be dry or wet\"}");
    return;
  }
  if (abs(newDry - newWet) < 200) {
    sendJson(400, "{\"error\":\"Dry and wet readings are too close (<200). Check the sensor and try again.\"}");
    return;
  }
  cfg.dryRaw = newDry;
  cfg.wetRaw = newWet;
  saveSettings();
  char buf[64];
  snprintf(buf, sizeof(buf), "Calibrated %s = %d", p.c_str(), rawValue);
  setEvent(buf);
  sendJson(200, "{\"ok\":true}");
}

// ======================= WIFI =======================
void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to %s", WIFI_SSID);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    apMode = false;
    Serial.printf("Connected. Open http://%s  or  http://%s.local\n",
                  WiFi.localIP().toString().c_str(), HOSTNAME);
  } else {
    apMode = true;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("WiFi failed -> hotspot \"%s\" (pass %s). Open http://%s\n",
                  AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  }

  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

// ======================= SETUP / LOOP =======================
void setup() {
  // Relay OFF *before* enabling the pin as output, so the valve never blips open on boot
  digitalWrite(PIN_RELAY, RELAY_ACTIVE_LOW ? HIGH : LOW);
  pinMode(PIN_RELAY, OUTPUT);
  writeRelay(false);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32 Soil Moisture + Valve Controller ===");

  analogReadResolution(12);   // 0-4095; default attenuation covers ~0-3.1 V
  pinMode(PIN_SENSOR, INPUT);

  loadSettings();

  filteredRaw = readSensorRaw();   // seed the filter
  sampleSensor();

  startWiFi();

  server.on("/",              HTTP_GET,  handleRoot);
  server.on("/api/status",    HTTP_GET,  handleStatus);
  server.on("/api/history",   HTTP_GET,  handleHistory);
  server.on("/api/valve",     HTTP_POST, handleValve);
  server.on("/api/mode",      HTTP_POST, handleMode);
  server.on("/api/settings",  HTTP_POST, handleSettings);
  server.on("/api/calibrate", HTTP_POST, handleCalibrate);
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  setEvent(cfg.autoMode ? "Boot (AUTO)" : "Boot (MANUAL)");
  pushHistory();
}

void loop() {
  server.handleClient();
  uint32_t now = millis();

  if (now - tSample >= SAMPLE_MS) {
    tSample = now;
    sampleSensor();
    controlValve();
  }

  if (now - tHist >= HIST_INTERVAL_S * 1000UL) {
    tHist = now;
    pushHistory();
  }

  // Auto-reconnect if the router drops us
  if (!apMode && now - tWifi >= 10000) {
    tWifi = now;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("WiFi lost, reconnecting...");
      WiFi.reconnect();
    }
  }

  if (now - tSerial >= 5000) {
    tSerial = now;
    Serial.printf("raw=%d  moisture=%.1f%%  valve=%s  mode=%s%s\n",
                  rawValue, moisturePct, valveOpen ? "OPEN" : "CLOSED",
                  cfg.autoMode ? "AUTO" : "MANUAL", sensorFault ? "  [SENSOR FAULT]" : "");
  }
}
