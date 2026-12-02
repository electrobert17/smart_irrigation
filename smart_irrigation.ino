/*
  ESP32 6-Zone Soil Moisture + Valve Controller  (Captive-Portal Dashboard)
  -------------------------------------------------------------------------
  - ESP32 makes its own WiFi hotspot. Anyone who joins is automatically shown the
    dashboard ("Sign in to network" pop-up on Android / iPhone / Windows).
  - Optional: also joins your home WiFi (dashboard reachable there + internet time).
  - 6 zones, each = 1 soil sensor + 1 relay/valve. Per zone:
      * Sensor ON/OFF, Relay ON/OFF
      * Mode: MANUAL   - open/close from the dashboard (max-open-time safety)
              SENSOR   - opens when soil is dry, closes when wet
              SCHEDULE - up to 4 time slots, each with its own days + duration,
                         optional "skip if soil is already wet"
      * Own name, thresholds, safety timer, 2-point calibration
    All settings are saved in flash.
  - Limit on how many valves may be open at once (scheduled runs queue up).
  - Optional control PIN: anyone can VIEW, only people with the PIN can CONTROL.

  CLOCK (needed for SCHEDULE mode)
  -----
  - Home WiFi enabled + internet  -> time from NTP automatically.
  - Hotspot only -> the first phone that opens the dashboard sets the clock from
    its own time. After that, re-syncing needs the PIN.
  - No RTC: after a power cut the clock is unknown until NTP or a phone sets it
    again (schedules pause, SENSOR and MANUAL keep working).

  HARDWARE
  --------
  Sensors : 6x DFRobot analog soil moisture sensors (SEN0193 capacitive or SEN0114 resistive)
  Relays  : 6 channels of an ACTIVE-LOW relay module (an 8-ch board is fine, leave 2 unused)

  WIRING
  ------
  Zone | Sensor AOUT  | Relay IN
   1   | GPIO32       | GPIO4
   2   | GPIO33       | GPIO16
   3   | GPIO34       | GPIO17
   4   | GPIO35       | GPIO18
   5   | GPIO36 (VP)  | GPIO19
   6   | GPIO39 (VN)  | GPIO21
  Sensor VCC -> 3.3V, GND -> GND  (3.3V keeps the output inside the ADC range)
  Relay VCC/GND -> separate 5V supply, GND shared with the ESP32.
  (Sensor pins are the 6 ADC1 pins - ADC2 can't be read while WiFi is on.
   Relay pins avoid boot-strapping pins so nothing clicks during boot.
   GPIO16/17 don't exist on WROVER/PSRAM boards - use 22/23 there.)

  RELAY NOTE: if a 5V active-low module won't fully switch off from 3.3V logic, use a
  module with a JD-VCC jumper (VCC = 3.3V, JD-VCC = 5V) or add transistor drivers.

  ACCESS
  ------
  Hotspot  : SSID "SoilMonitor" -> dashboard pops up, or open http://192.168.4.1
  Home WiFi: USE_HOME_WIFI = true -> http://soilmon.local or IP in Serial Monitor (115200)

  API (POSTs need pin=<CONTROL_PIN> if a PIN is set)
  ---
  GET  /api/status                 all zones, clock, events (JSON)
  GET  /api/history?ch=0..5        last hour for one zone
  POST /api/channel  ch, [name, sensorOn, relayOn, mode(0=manual,1=sensor,2=schedule),
                      low, high, maxOn, minOff, skipWet,
                      slots="on,hour,min,daysMask,durMin;" x4  (daysMask bit0=Sun..bit6=Sat)]
  POST /api/valve    ch, state=open|close   (puts that zone in MANUAL)
  POST /api/calibrate ch, point=dry|wet
  POST /api/global   maxConcurrent=1..6
  POST /api/stopall  closes every valve, all zones -> MANUAL
  POST /api/time     epoch=<unix seconds>   (no PIN needed while the clock is unset)

  Only the ESP32 Arduino core is needed (no extra libraries).
*/

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <time.h>
#include <sys/time.h>
#include <esp_sntp.h>
#include <stdarg.h>

// ======================= USER CONFIG =======================
const char* AP_SSID        = "SoilMonitor";
const char* AP_PASS        = "";          // "" = open hotspot (min 8 chars if you set one)
const int   AP_MAX_CLIENTS = 8;           // ESP32 supports up to 10

const bool  USE_HOME_WIFI  = false;       // also join your router?
const char* WIFI_SSID      = "YOUR_WIFI_SSID";
const char* WIFI_PASS      = "YOUR_WIFI_PASSWORD";
const char* HOSTNAME       = "soilmon";

const long  TZ_OFFSET_SEC  = 8 * 3600;    // Philippines (UTC+8)

// Anyone can view. Controls need this PIN. Set to "" to allow anyone to control.
const char* CONTROL_PIN    = "1234";

const int   SENSOR_PINS[6] = {32, 33, 34, 35, 36, 39};
const int   RELAY_PINS[6]  = {4, 16, 17, 18, 19, 21};
const bool  RELAY_ACTIVE_LOW = true;

// Sensor fault detection (sensor unplugged/shorted -> valve closed in SENSOR mode).
// Set to false if you use RESISTIVE SEN0114 sensors (they read ~0 in dry soil).
const bool  ENABLE_FAULT_DETECT = true;
const int   FAULT_RAW_LOW  = 20;
const int   FAULT_RAW_HIGH = 4090;

const uint32_t SAMPLE_MS       = 500;
const uint32_t HIST_INTERVAL_S = 15;
const int      HIST_LEN        = 240;     // 240 x 15 s = 1 hour
const uint32_t BOOT_SETTLE_MS  = 5000;
// ===========================================================

const int     N_CH    = 6;
const int     N_SLOTS = 4;
const uint8_t CFG_VER = 4;

enum Mode : uint8_t { M_MANUAL = 0, M_SENSOR = 1, M_SCHEDULE = 2 };
const char* MODE_NAMES[] = {"MANUAL", "SENSOR", "SCHEDULE"};

struct Slot {
  uint8_t  on;
  uint8_t  hour;
  uint8_t  minute;
  uint8_t  days;      // bit0 = Sunday ... bit6 = Saturday
  uint16_t durMin;    // 1-240 minutes
};

struct ChCfg {
  char     name[20];
  uint8_t  sensorOn;
  uint8_t  relayOn;
  uint8_t  mode;
  uint8_t  lowPct;
  uint8_t  highPct;
  uint8_t  skipWet;   // SCHEDULE: skip a run if soil >= highPct
  int16_t  dryRaw;
  int16_t  wetRaw;
  uint16_t maxOnSec;  // MANUAL/SENSOR safety limit
  uint32_t minOffSec; // SENSOR: rest time between waterings
  Slot     slots[N_SLOTS];
};

struct ChState {
  float    filt = 0;
  bool     seeded = false;
  int      raw = 0;
  float    pct = 0;
  bool     fault = false;
  bool     valve = false;
  uint32_t openedAt = 0;
  uint32_t closedAt = 0;
  bool     everClosed = false;
  uint32_t runUntil = 0;       // SCHEDULE: millis when current run ends
  uint32_t pendingSec = 0;     // SCHEDULE: run waiting for a free valve slot
  int32_t  lastTrig[N_SLOTS] = {-1, -1, -1, -1};
};

ChCfg    ch[N_CH];
ChState  st[N_CH];
uint8_t  maxConcurrent = 2;

struct Ev { uint32_t t; int8_t ch; char msg[60]; };
const int EV_LEN = 12;
Ev  evs[EV_LEN];
int evHead = 0, evCount = 0;

int16_t hist[N_CH][HIST_LEN];   // pct*10, -1 = no reading
uint8_t histV[HIST_LEN];        // bitmask of open valves
int     histHead = 0, histCount = 0;

Preferences prefs;
WebServer   server(80);
DNSServer   dns;
IPAddress   apIP(192, 168, 4, 1);

uint32_t tSample = 0, tHist = 0, tWifi = 0, tSerial = 0, tSched = 0;
bool     staConnected = false;
const char* timeSrc = "none";
volatile bool ntpSyncedFlag = false;

// ======================= HTML DASHBOARD =======================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Soil Moisture &amp; Valves</title>
<style>
:root{--bg:#0f1720;--card:#17212b;--line:#243140;--txt:#e6edf3;--mut:#8b9bab;--acc:#3fb950;--blue:#58a6ff;--red:#f85149;--amb:#d29922}
*{box-sizing:border-box}body{margin:0;font-family:system-ui,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--txt)}
header{padding:12px 16px;display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;border-bottom:1px solid var(--line);gap:10px}
h1{font-size:18px;margin:0}.mut{color:var(--mut);font-size:13px}
.top{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
main{display:grid;gap:12px;padding:12px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));max-width:1300px;margin:auto}
.card{background:var(--card);border-radius:12px;padding:14px;transition:opacity .2s}.wide{grid-column:1/-1}
.card h2{font-size:13px;margin:0 0 10px;color:var(--mut);text-transform:uppercase;letter-spacing:.06em}
h3{font-size:12px;color:var(--mut);margin:14px 0 2px;text-transform:uppercase;letter-spacing:.05em}
.dim{opacity:.5}
.hd{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}.hd b{font-size:16px}
.pill{padding:3px 10px;border-radius:99px;font-weight:700;font-size:12px;background:#3a4552}.on{background:#1f6f3a}
.sw{display:inline-flex;align-items:center;gap:6px;font-size:13px;cursor:pointer;margin:0 12px 6px 0;user-select:none}
.sw input{display:none}.sw span{width:34px;height:20px;border-radius:99px;background:#3a4552;position:relative;transition:.2s;flex:none}
.sw span:after{content:'';position:absolute;left:3px;top:3px;width:14px;height:14px;border-radius:50%;background:#fff;transition:.2s}
.sw input:checked+span{background:#238636}.sw input:checked+span:after{left:17px}
.seg{display:flex;margin:4px 0 6px;border:1px solid #33465a;border-radius:8px;overflow:hidden}
.seg button{flex:1;border:0;border-radius:0;padding:8px 4px;font-size:13px;background:transparent}
.seg button.sel{background:#1f6feb;font-weight:700}
.bar{position:relative;height:10px;background:var(--line);border-radius:99px;margin:10px 0 8px}
.bar div{height:100%;width:0;border-radius:99px;transition:width .5s}
.bar i{position:absolute;top:-3px;width:2px;height:16px;background:var(--amb)}
.row{display:flex;justify-content:space-between;align-items:baseline;gap:10px;padding:5px 0;font-size:14px}
.ev .row{border-bottom:1px solid var(--line)}
.big{font-size:30px;font-weight:700}
button{background:var(--line);color:var(--txt);border:1px solid #33465a;border-radius:8px;padding:8px 12px;font-size:14px;cursor:pointer}
button:active{transform:scale(.97)}
.pri{background:#1f6feb;border-color:#1f6feb}.grn{background:#238636;border-color:#238636}.red{background:#b62324;border-color:#b62324}
.btns{display:flex;gap:6px;flex-wrap:wrap;margin-top:10px}
label.f{display:block;font-size:12px;color:var(--mut);margin:8px 0 3px}
input.t,select{width:100%;padding:7px;border-radius:8px;border:1px solid #33465a;background:var(--bg);color:var(--txt);font-size:15px}
#pin{width:110px}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:0 8px}
.set{border-top:1px solid var(--line);margin-top:10px;padding-top:2px}
.slot{display:flex;flex-wrap:wrap;gap:6px;align-items:center;padding:7px 0;border-bottom:1px solid var(--line)}
.slot .sw{margin:0}.slot .tm{width:112px}.slot .du{width:64px}
.days{display:flex;gap:3px}.days button{padding:4px 7px;font-size:12px;border-radius:6px}
.days button.sel{background:#238636;border-color:#238636}
canvas{width:100%;height:220px;display:block}
#toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);background:#33465a;padding:10px 16px;border-radius:8px;opacity:0;transition:.3s;pointer-events:none;z-index:9}
</style></head><body>
<header>
 <div><h1>&#127793; Soil Moisture &amp; Valve Control</h1><div class="mut" id="net">connecting&hellip;</div></div>
 <div class="top">
  <span class="mut" id="clk"></span><button onclick="syncTime()">Sync clock</button>
  <span class="mut" id="ocount"></span>
  <input class="t" id="pin" type="password" inputmode="numeric" placeholder="Control PIN" hidden>
  <button class="red" onclick="stopAll()">Close all valves</button>
 </div>
</header>
<main>
 <div id="grid" style="display:contents"></div>
 <section class="card wide"><h2>Last hour</h2>
  <div class="row"><select id="hsel" onchange="curCh=+this.value;hist()" style="max-width:220px"></select><span class="mut">line = moisture, shaded = valve open, dashed = thresholds</span></div>
  <canvas id="chart"></canvas></section>
 <section class="card"><h2>System</h2>
  <label class="f">Max valves open at the same time</label>
  <div class="row"><input class="t" id="maxc" type="number" min="1" max="6" style="max-width:90px"><button class="pri" onclick="saveGlobal()">Save</button></div>
  <p class="mut">Zones wait their turn when this limit is reached (scheduled runs queue up).</p>
  <div class="row"><span>Uptime</span><span id="upt">--</span></div>
  <div class="row"><span>Hotspot clients</span><span id="cli">--</span></div>
 </section>
 <section class="card ev"><h2>Recent events</h2><div id="ev"></div></section>
</main><div id="toast"></div>
<script>
const N=6,NS=4,DN=['S','M','T','W','T','F','S'],MODES=['Manual','Sensor','Schedule'],$=id=>document.getElementById(id);
let S=null,built=false,curCh=0,synced=false;
const esc=s=>String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
const p2=n=>String(n).padStart(2,'0');
function toast(m){const t=$('toast');t.textContent=m;t.style.opacity=1;clearTimeout(t._h);t._h=setTimeout(()=>t.style.opacity=0,2400)}
function fmt(s){s=Math.max(0,Math.round(s));const d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60),x=s%60;
 return d?`${d}d ${h}h`:h?`${h}h ${m}m`:m?`${m}m ${x}s`:`${x}s`}
async function post(u,d){d.pin=$('pin').value;
 try{const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(d)});
  const j=await r.json().catch(()=>({}));
  if(r.status==401){toast('Enter the control PIN (top right)');$('pin').hidden=false;$('pin').focus()}else if(!r.ok)toast(j.error||'Request failed');
  poll();return r.ok}catch(e){toast('Connection lost');return false}}
function slotRow(i,k){return `<div class="slot">
 <label class="sw"><input type="checkbox" id="so${i}_${k}"><span></span></label>
 <input class="t tm" type="time" id="stm${i}_${k}"><input class="t du" type="number" min="1" max="240" id="sdu${i}_${k}"><span class="mut">min</span>
 <div class="days" id="sd${i}_${k}">${DN.map((d,b)=>`<button type="button" data-b="${b}" onclick="this.classList.toggle('sel')">${d}</button>`).join('')}</div></div>`}
function card(i){return `<section class="card" id="c${i}">
 <div class="hd"><b id="nm${i}"></b><span class="pill" id="vl${i}">--</span></div>
 <label class="sw"><input type="checkbox" id="se${i}" onchange="post('/api/channel',{ch:${i},sensorOn:this.checked?1:0})"><span></span>Sensor</label>
 <label class="sw"><input type="checkbox" id="re${i}" onchange="post('/api/channel',{ch:${i},relayOn:this.checked?1:0})"><span></span>Relay</label>
 <div class="seg" id="md${i}">${MODES.map((m,k)=>`<button onclick="post('/api/channel',{ch:${i},mode:${k}})">${m}</button>`).join('')}</div>
 <div class="bar"><div id="br${i}"></div><i id="lo${i}"></i><i id="hi${i}"></i></div>
 <div class="row"><span class="big" id="pc${i}">--</span><span class="mut" id="st${i}"></span></div>
 <div class="mut" id="in${i}"></div>
 <div class="btns"><button class="grn" onclick="post('/api/valve',{ch:${i},state:'open'})">Open</button>
  <button class="red" onclick="post('/api/valve',{ch:${i},state:'close'})">Close</button>
  <button onclick="tgl(${i})">Settings</button></div>
 <div class="set" id="sx${i}" hidden>
  <label class="f">Zone name</label><input class="t" id="fn${i}" maxlength="19">
  <h3>Sensor mode</h3>
  <div class="grid2">
   <div><label class="f">Open below (%)</label><input class="t" id="fl${i}" type="number" min="0" max="100"></div>
   <div><label class="f">Close above (%)</label><input class="t" id="fh${i}" type="number" min="0" max="100"></div>
   <div><label class="f">Rest after watering (s)</label><input class="t" id="fo${i}" type="number" min="0" max="86400"></div>
   <div><label class="f">Max open time (s)</label><input class="t" id="fm${i}" type="number" min="5" max="3600"></div>
  </div>
  <div class="mut">Max open time is the safety limit for Manual and Sensor modes.</div>
  <h3>Schedule mode</h3>
  <div class="mut">On/off &middot; start time &middot; minutes &middot; days</div>
  ${[...Array(NS).keys()].map(k=>slotRow(i,k)).join('')}
  <label class="sw" style="margin-top:8px"><input type="checkbox" id="sk${i}"><span></span>Skip a run if soil is already above "Close above"</label>
  <div class="btns"><button class="pri" onclick="saveCh(${i})">Save settings</button></div>
  <h3>Calibration</h3>
  <div class="mut">Dry <b id="cd${i}"></b> &middot; Wet <b id="cw${i}"></b>. Sensor in dry air &rarr; <b>Set dry</b>; in water up to the line &rarr; <b>Set wet</b>.</div>
  <div class="btns"><button onclick="post('/api/calibrate',{ch:${i},point:'dry'})">Set dry</button><button onclick="post('/api/calibrate',{ch:${i},point:'wet'})">Set wet</button></div>
 </div></section>`}
function tgl(i){const p=$('sx'+i),c=S.ch[i];p.hidden=!p.hidden;if(p.hidden)return;
 $('fn'+i).value=c.name;$('fl'+i).value=c.low;$('fh'+i).value=c.high;$('fm'+i).value=c.maxOn;$('fo'+i).value=c.minOff;$('sk'+i).checked=!!c.skipWet;
 c.slots.forEach((s,k)=>{$(`so${i}_${k}`).checked=!!s[0];$(`stm${i}_${k}`).value=p2(s[1])+':'+p2(s[2]);$(`sdu${i}_${k}`).value=s[4];
  $(`sd${i}_${k}`).querySelectorAll('button').forEach(b=>b.classList.toggle('sel',!!(s[3]>>b.dataset.b&1)))})}
function saveCh(i){
 const slots=[...Array(NS).keys()].map(k=>{const tm=($(`stm${i}_${k}`).value||'06:00').split(':');let d=0;
  $(`sd${i}_${k}`).querySelectorAll('button.sel').forEach(b=>d|=1<<b.dataset.b);
  return [$(`so${i}_${k}`).checked?1:0,+tm[0],+tm[1],d,Math.min(240,Math.max(1,+$(`sdu${i}_${k}`).value||10))].join(',')}).join(';');
 post('/api/channel',{ch:i,name:$('fn'+i).value,low:$('fl'+i).value,high:$('fh'+i).value,maxOn:$('fm'+i).value,minOff:$('fo'+i).value,
  skipWet:$('sk'+i).checked?1:0,slots}).then(ok=>{if(ok){toast('Saved');hist()}})}
function saveGlobal(){post('/api/global',{maxConcurrent:$('maxc').value}).then(ok=>ok&&toast('Saved'))}
function stopAll(){if(confirm('Close all valves and switch every zone to MANUAL?'))post('/api/stopall',{}).then(ok=>ok&&toast('All valves closed'))}
function syncTime(){post('/api/time',{epoch:Math.floor(Date.now()/1000)}).then(ok=>ok&&toast('Clock set from this device'))}
function chk(id,v){const e=$(id);if(document.activeElement!==e)e.checked=!!v}
function info(c){
 if(!c.relayOn)return 'Relay disabled';
 if(c.mode==0)return c.valve?`Manual · open ${fmt(c.onSec)} / max ${fmt(c.maxOn)}`:'Manual · use Open / Close';
 if(c.mode==1)return !c.sensorOn?'Sensor mode needs the sensor ON':c.valve?`Watering ${fmt(c.onSec)} until > ${c.high}%`:`Opens < ${c.low}%, closes > ${c.high}%`;
 if(!S.timeValid)return 'Clock not set · schedule paused (tap Sync clock)';
 if(c.valve)return `Scheduled run · ${fmt(c.left)} left`;
 if(c.pending)return `Queued · waiting for a free valve (${fmt(c.pending)} run)`;
 return c.nextMin>=0?`Next run in ${fmt(c.nextMin*60)}`:'No active schedule slots';
}
async function poll(){try{S=await (await fetch('/api/status')).json();render();
  if(!S.timeValid&&!synced){synced=true;post('/api/time',{epoch:Math.floor(Date.now()/1000)})}}
 catch(e){$('net').textContent='offline - reconnecting…'}}
function render(){
 if(!built){$('grid').innerHTML=[...Array(N).keys()].map(card).join('');
  $('hsel').innerHTML=S.ch.map((c,i)=>`<option value="${i}"></option>`).join('');$('maxc').value=S.maxConcurrent;
  $('pin').hidden=!S.pinRequired;built=true}
 $('net').textContent=`Hotspot ${S.apIp}`+(S.staIp?` · WiFi ${S.staIp} (${S.rssi} dBm)`:'');
 $('clk').textContent=S.timeValid?`🕒 ${S.time} (${S.timeSrc})`:'🕒 clock not set';
 $('ocount').textContent=`${S.openCount}/${S.maxConcurrent} open`;
 $('upt').textContent=fmt(S.uptime);$('cli').textContent=S.clients;
 S.ch.forEach((c,i)=>{
  $('hsel').options[i].textContent=c.name;
  $('c'+i).classList.toggle('dim',!c.sensorOn&&!c.relayOn);
  $('nm'+i).textContent=c.name;chk('se'+i,c.sensorOn);chk('re'+i,c.relayOn);
  $('md'+i).querySelectorAll('button').forEach((b,k)=>b.classList.toggle('sel',k==c.mode));
  const ok=c.sensorOn&&!c.fault,col=!ok?'var(--red)':c.pct<c.low?'var(--amb)':c.pct>c.high?'var(--blue)':'var(--acc)';
  $('br'+i).style.width=(ok?c.pct:0)+'%';$('br'+i).style.background=col;
  $('lo'+i).style.left=c.low+'%';$('hi'+i).style.left=c.high+'%';
  $('pc'+i).textContent=!c.sensorOn?'—':c.fault?'ERR':Math.round(c.pct)+'%';$('pc'+i).style.color=c.sensorOn?col:'';
  $('st'+i).textContent=!c.sensorOn?'sensor off':c.fault?'sensor fault':`raw ${c.raw}`;
  const v=$('vl'+i);v.textContent=!c.relayOn?'RELAY OFF':c.valve?'OPEN':'CLOSED';v.className='pill'+(c.valve?' on':'');
  $('in'+i).textContent=info(c);
  $('cd'+i).textContent=c.dryRaw;$('cw'+i).textContent=c.wetRaw;
 });
 $('ev').innerHTML=S.events.map(e=>`<div class="row"><span>${e.ch>=0?'<b>'+esc(S.ch[e.ch].name)+'</b>: ':''}${esc(e.msg)}</span><span class="mut">${fmt(e.ago)}</span></div>`).join('')||'<div class="mut">No events yet</div>';
}
async function hist(){try{draw(await (await fetch('/api/history?ch='+curCh)).json())}catch(e){}}
function draw(h){
 const cv=$('chart'),d=devicePixelRatio||1,W=cv.clientWidth,H=cv.clientHeight;cv.width=W*d;cv.height=H*d;
 const g=cv.getContext('2d');g.scale(d,d);g.clearRect(0,0,W,H);
 const L=36,R=8,T=8,B=20,w=W-L-R,hh=H-T-B,n=h.pct.length,Y=v=>T+hh-(v/100)*hh;
 g.font='11px system-ui';g.fillStyle='#8b9bab';g.strokeStyle='#243140';g.lineWidth=1;
 for(let y=0;y<=100;y+=25){g.beginPath();g.moveTo(L,Y(y));g.lineTo(W-R,Y(y));g.stroke();g.fillText(y+'%',4,Y(y)+4)}
 if(n<2){g.fillText('collecting data…',L+10,T+20);return}
 const X=i=>L+i*w/(n-1);g.fillText('-'+fmt((n-1)*h.interval),L,H-4);g.fillText('now',W-R-22,H-4);
 g.fillStyle='rgba(88,166,255,.18)';
 for(let i=0;i<n;i++)if(h.valve[i]){const a=X(Math.max(0,i-.5)),b=X(Math.min(n-1,i+.5));g.fillRect(a,T,b-a,hh)}
 if(S){const c=S.ch[curCh];g.setLineDash([5,4]);g.strokeStyle='#d29922';
  [c.low,c.high].forEach(t=>{g.beginPath();g.moveTo(L,Y(t));g.lineTo(W-R,Y(t));g.stroke()});g.setLineDash([])}
 g.strokeStyle='#3fb950';g.lineWidth=2;g.beginPath();let pen=false;
 h.pct.forEach((v,i)=>{if(v===null){pen=false;return}pen?g.lineTo(X(i),Y(v)):g.moveTo(X(i),Y(v));pen=true});g.stroke();
}
poll().then(hist);setInterval(poll,2000);setInterval(hist,15000);addEventListener('resize',hist);
</script></body></html>
)rawliteral";

// ======================= HELPERS =======================
void logEvent(int c, const char* fmt, ...) {
  Ev& e = evs[evHead];
  e.t = millis();
  e.ch = c;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(e.msg, sizeof(e.msg), fmt, ap);
  va_end(ap);
  evHead = (evHead + 1) % EV_LEN;
  if (evCount < EV_LEN) evCount++;
  if (c >= 0) Serial.printf("[%s] %s\n", ch[c].name, e.msg);
  else        Serial.printf("[SYSTEM] %s\n", e.msg);
}

bool timeValid() { return time(nullptr) > 1700000000; }

void writeRelay(int i, bool on) {
  digitalWrite(RELAY_PINS[i], (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

int openCount() {
  int n = 0;
  for (int i = 0; i < N_CH; i++) if (st[i].valve) n++;
  return n;
}

void setValve(int i, bool open, const char* reason) {
  if (st[i].valve == open) return;
  st[i].valve = open;
  writeRelay(i, open);
  if (open) {
    st[i].openedAt = millis();
  } else {
    st[i].closedAt = millis();
    st[i].everClosed = true;
  }
  logEvent(i, "%s: %s", open ? "Opened" : "Closed", reason);
}

float rawToPct(int i, int raw) {
  if (ch[i].dryRaw == ch[i].wetRaw) return 0;
  float p = (float)(ch[i].dryRaw - raw) * 100.0f / (float)(ch[i].dryRaw - ch[i].wetRaw);
  return constrain(p, 0.0f, 100.0f);
}

int readRaw(int i) {
  int pin = SENSOR_PINS[i];
  analogRead(pin);                // discard first read (ADC input settling)
  uint32_t sum = 0;
  const int N = 16;
  for (int k = 0; k < N; k++) {
    sum += analogRead(pin);
    delayMicroseconds(100);
  }
  return sum / N;
}

void setDefaults() {
  for (int i = 0; i < N_CH; i++) {
    memset(&ch[i], 0, sizeof(ChCfg));
    snprintf(ch[i].name, sizeof(ch[i].name), "Zone %d", i + 1);
    ch[i].sensorOn  = (i == 0);   // Zone 1 active out of the box
    ch[i].relayOn   = (i == 0);
    ch[i].mode      = (i == 0) ? M_SENSOR : M_MANUAL;
    ch[i].lowPct    = 35;
    ch[i].highPct   = 60;
    ch[i].skipWet   = 1;
    ch[i].dryRaw    = 2900;
    ch[i].wetRaw    = 1300;
    ch[i].maxOnSec  = 300;
    ch[i].minOffSec = 60;
    // Template slots (disabled): 06:00 and 17:00, every day, 10 min
    ch[i].slots[0] = {0, 6, 0, 0x7F, 10};
    ch[i].slots[1] = {0, 17, 0, 0x7F, 10};
    ch[i].slots[2] = {0, 12, 0, 0x7F, 10};
    ch[i].slots[3] = {0, 20, 0, 0x7F, 10};
  }
  maxConcurrent = 2;
}

void loadSettings() {
  setDefaults();
  prefs.begin("soil6", true);
  if (prefs.getUChar("ver", 0) == CFG_VER && prefs.getBytesLength("ch") == sizeof(ch)) {
    prefs.getBytes("ch", ch, sizeof(ch));
    for (int i = 0; i < N_CH; i++) {
      ch[i].name[sizeof(ch[i].name) - 1] = '\0';
      if (ch[i].mode > M_SCHEDULE) ch[i].mode = M_MANUAL;
    }
  }
  maxConcurrent = prefs.getUChar("maxc", maxConcurrent);
  if (maxConcurrent < 1 || maxConcurrent > N_CH) maxConcurrent = 2;
  prefs.end();
}

void saveSettings() {
  prefs.begin("soil6", false);
  prefs.putUChar("ver", CFG_VER);
  prefs.putBytes("ch", ch, sizeof(ch));
  prefs.putUChar("maxc", maxConcurrent);
  prefs.end();
}

void sanitizeName(const String& in, char* out, size_t len) {
  size_t k = 0;
  for (size_t j = 0; j < in.length() && k < len - 1; j++) {
    char c = in[j];
    if (isalnum((unsigned char)c) || c == ' ' || c == '-' || c == '_' || c == '.') out[k++] = c;
  }
  out[k] = '\0';
}

// "on,h,m,days,dur;on,h,m,days,dur;..." (exactly 4 slots)
bool parseSlots(const String& s, Slot out[N_SLOTS]) {
  int start = 0;
  for (int k = 0; k < N_SLOTS; k++) {
    int end = s.indexOf(';', start);
    if (end < 0) end = s.length();
    String part = s.substring(start, end);
    int on, h, m, d, du;
    if (sscanf(part.c_str(), "%d,%d,%d,%d,%d", &on, &h, &m, &d, &du) != 5) return false;
    if (h < 0 || h > 23 || m < 0 || m > 59 || d < 0 || d > 127 || du < 1 || du > 240) return false;
    out[k].on = on ? 1 : 0;
    out[k].hour = h;
    out[k].minute = m;
    out[k].days = d;
    out[k].durMin = du;
    start = end + 1;
  }
  return true;
}

// Minutes until this zone's next scheduled start (-1 = none)
int nextRunMin(int i, const tm& t) {
  int nowM = t.tm_wday * 1440 + t.tm_hour * 60 + t.tm_min;
  int best = -1;
  for (int k = 0; k < N_SLOTS; k++) {
    const Slot& s = ch[i].slots[k];
    if (!s.on || !s.days) continue;
    for (int d = 0; d < 7; d++) {
      if (!(s.days & (1 << d))) continue;
      int m = d * 1440 + s.hour * 60 + s.minute;
      int diff = (m - nowM + 10080) % 10080;
      if (best < 0 || diff < best) best = diff;
    }
  }
  return best;
}

// ======================= SENSOR + CONTROL =======================
void sampleAll() {
  for (int i = 0; i < N_CH; i++) {
    if (!ch[i].sensorOn) {
      st[i].seeded = false;
      st[i].fault = false;
      continue;
    }
    int r = readRaw(i);
    if (!st[i].seeded) { st[i].filt = r; st[i].seeded = true; }
    else               { st[i].filt = 0.8f * st[i].filt + 0.2f * r; }
    st[i].raw = (int)(st[i].filt + 0.5f);
    st[i].pct = rawToPct(i, st[i].raw);

    bool f = ENABLE_FAULT_DETECT && (st[i].raw <= FAULT_RAW_LOW || st[i].raw >= FAULT_RAW_HIGH);
    if (f && !st[i].fault) logEvent(i, "Sensor fault (raw %d)", st[i].raw);
    if (!f && st[i].fault) logEvent(i, "Sensor OK again");
    st[i].fault = f;
  }
}

// Checks schedule slots once per second; queues runs into pendingSec
void scheduleTick() {
  if (!timeValid()) return;
  time_t nowT = time(nullptr);
  tm t;
  localtime_r(&nowT, &t);
  int32_t key = t.tm_yday * 1440 + t.tm_hour * 60 + t.tm_min;

  for (int i = 0; i < N_CH; i++) {
    if (ch[i].mode != M_SCHEDULE || !ch[i].relayOn) continue;
    for (int k = 0; k < N_SLOTS; k++) {
      const Slot& s = ch[i].slots[k];
      if (!s.on || !(s.days & (1 << t.tm_wday))) continue;
      if (s.hour != t.tm_hour || s.minute != t.tm_min) continue;
      if (st[i].lastTrig[k] == key) continue;     // already handled this minute
      st[i].lastTrig[k] = key;

      if (ch[i].skipWet && ch[i].sensorOn && st[i].seeded && !st[i].fault && st[i].pct >= ch[i].highPct) {
        logEvent(i, "Skipped %02d:%02d run: soil wet (%.0f%%)", s.hour, s.minute, st[i].pct);
        continue;
      }
      uint32_t dur = (uint32_t)s.durMin * 60UL;
      if (st[i].valve) {
        st[i].runUntil = millis() + dur * 1000UL;
        logEvent(i, "Schedule %02d:%02d: run extended %u min", s.hour, s.minute, (unsigned)s.durMin);
      } else {
        st[i].pendingSec = dur;
        logEvent(i, "Schedule %02d:%02d: %u min run", s.hour, s.minute, (unsigned)s.durMin);
      }
    }
  }
}

void controlAll() {
  uint32_t now = millis();
  char why[40];

  for (int i = 0; i < N_CH; i++) {
    ChCfg& c = ch[i];
    ChState& s = st[i];

    if (!c.relayOn) {
      s.pendingSec = 0;
      if (s.valve) setValve(i, false, "relay disabled");
      continue;
    }

    bool timedOut = s.valve && (now - s.openedAt) >= (uint32_t)c.maxOnSec * 1000UL;

    switch (c.mode) {
      case M_MANUAL:
        if (timedOut) setValve(i, false, "max open time reached");
        break;

      case M_SENSOR:
        if (timedOut)    { setValve(i, false, "max open time reached"); break; }
        if (!c.sensorOn) { if (s.valve) setValve(i, false, "sensor off"); break; }
        if (s.fault)     { if (s.valve) setValve(i, false, "sensor fault"); break; }
        if (now < BOOT_SETTLE_MS) break;
        if (s.valve) {
          if (s.pct >= c.highPct) {
            snprintf(why, sizeof(why), "soil wet (%.0f%%)", s.pct);
            setValve(i, false, why);
          }
        } else {
          bool rested = !s.everClosed || (now - s.closedAt) >= c.minOffSec * 1000UL;
          if (s.pct <= c.lowPct && rested && openCount() < maxConcurrent) {
            snprintf(why, sizeof(why), "soil dry (%.0f%%)", s.pct);
            setValve(i, true, why);
          }
        }
        break;

      case M_SCHEDULE:
        if (s.valve) {
          if ((int32_t)(now - s.runUntil) >= 0) setValve(i, false, "scheduled run done");
        } else if (s.pendingSec && openCount() < maxConcurrent) {
          s.runUntil = now + s.pendingSec * 1000UL;
          s.pendingSec = 0;
          setValve(i, true, "scheduled run");
        }
        break;
    }
  }
}

void pushHistory() {
  uint8_t mask = 0;
  for (int i = 0; i < N_CH; i++) {
    hist[i][histHead] = (ch[i].sensorOn && !st[i].fault) ? (int16_t)(st[i].pct * 10) : -1;
    if (st[i].valve) mask |= (1 << i);
  }
  histV[histHead] = mask;
  histHead = (histHead + 1) % HIST_LEN;
  if (histCount < HIST_LEN) histCount++;
}

// ======================= CAPTIVE PORTAL =======================
bool requestFromAP() {
  return server.client().localIP() == apIP;
}

bool hostIsOurs() {
  String h = server.hostHeader();
  int colon = h.indexOf(':');
  if (colon >= 0) h = h.substring(0, colon);
  if (h.length() == 0) return true;
  if (h == apIP.toString()) return true;
  if (staConnected && h == WiFi.localIP().toString()) return true;
  if (h.equalsIgnoreCase(String(HOSTNAME) + ".local")) return true;
  return false;
}

void redirectToPortal() {
  server.sendHeader("Location", "http://" + apIP.toString() + "/", true);
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send(302, "text/plain", "");
}

// ======================= WEB HANDLERS =======================
void sendJson(int code, const String& body) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", body);
}

bool authed() {
  if (strlen(CONTROL_PIN) == 0) return true;
  if (server.arg("pin") == CONTROL_PIN) return true;
  sendJson(401, "{\"error\":\"PIN required\"}");
  return false;
}

bool getCh(int& i) {
  if (!server.hasArg("ch")) { sendJson(400, "{\"error\":\"missing ch\"}"); return false; }
  i = server.arg("ch").toInt();
  if (i < 0 || i >= N_CH)   { sendJson(400, "{\"error\":\"ch must be 0-5\"}"); return false; }
  return true;
}

void handleRoot() {
  if (requestFromAP() && !hostIsOurs()) { redirectToPortal(); return; }
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send(200, "text/html", INDEX_HTML);
}

void handleNotFound() {
  // Every unknown URL (incl. phone connectivity checks like /generate_204,
  // /hotspot-detect.html, /connecttest.txt) goes to the dashboard -> pop-up opens.
  if (requestFromAP()) { redirectToPortal(); return; }
  server.send(404, "text/plain", "Not found");
}

void handleStatus() {
  uint32_t now = millis();
  bool tv = timeValid();
  tm t = {};
  char tbuf[32] = "";
  if (tv) {
    time_t n = time(nullptr);
    localtime_r(&n, &t);
    strftime(tbuf, sizeof(tbuf), "%a %b %d %H:%M", &t);
  }

  String s;
  s.reserve(5000);
  char buf[560];

  snprintf(buf, sizeof(buf),
    "{\"apIp\":\"%s\",\"staIp\":\"%s\",\"rssi\":%d,\"clients\":%d,\"uptime\":%lu,"
    "\"pinRequired\":%s,\"maxConcurrent\":%u,\"openCount\":%d,"
    "\"timeValid\":%s,\"time\":\"%s\",\"timeSrc\":\"%s\",\"ch\":[",
    apIP.toString().c_str(),
    staConnected ? WiFi.localIP().toString().c_str() : "",
    staConnected ? (int)WiFi.RSSI() : 0,
    (int)WiFi.softAPgetStationNum(),
    (unsigned long)(now / 1000),
    strlen(CONTROL_PIN) ? "true" : "false",
    (unsigned)maxConcurrent, openCount(),
    tv ? "true" : "false", tbuf, timeSrc);
  s += buf;

  for (int i = 0; i < N_CH; i++) {
    const ChCfg& c = ch[i];
    const ChState& x = st[i];
    long left = 0;
    if (x.valve && c.mode == M_SCHEDULE) {
      int32_t d = (int32_t)(x.runUntil - now);
      left = d > 0 ? d / 1000 : 0;
    }
    char slots[120];
    snprintf(slots, sizeof(slots), "[[%u,%u,%u,%u,%u],[%u,%u,%u,%u,%u],[%u,%u,%u,%u,%u],[%u,%u,%u,%u,%u]]",
      c.slots[0].on, c.slots[0].hour, c.slots[0].minute, c.slots[0].days, c.slots[0].durMin,
      c.slots[1].on, c.slots[1].hour, c.slots[1].minute, c.slots[1].days, c.slots[1].durMin,
      c.slots[2].on, c.slots[2].hour, c.slots[2].minute, c.slots[2].days, c.slots[2].durMin,
      c.slots[3].on, c.slots[3].hour, c.slots[3].minute, c.slots[3].days, c.slots[3].durMin);

    snprintf(buf, sizeof(buf),
      "%s{\"name\":\"%s\",\"sensorOn\":%d,\"relayOn\":%d,\"mode\":%d,\"skipWet\":%d,"
      "\"raw\":%d,\"pct\":%.1f,\"fault\":%d,\"valve\":%d,\"onSec\":%lu,\"left\":%ld,"
      "\"pending\":%lu,\"nextMin\":%d,\"low\":%d,\"high\":%d,\"maxOn\":%u,\"minOff\":%lu,"
      "\"dryRaw\":%d,\"wetRaw\":%d,\"slots\":%s}",
      i ? "," : "", c.name, c.sensorOn, c.relayOn, c.mode, c.skipWet,
      x.raw, x.pct, x.fault ? 1 : 0, x.valve ? 1 : 0,
      (unsigned long)(x.valve ? (now - x.openedAt) / 1000 : 0), left,
      (unsigned long)x.pendingSec, tv ? nextRunMin(i, t) : -1,
      c.lowPct, c.highPct, (unsigned)c.maxOnSec, (unsigned long)c.minOffSec,
      c.dryRaw, c.wetRaw, slots);
    s += buf;
  }

  s += "],\"events\":[";
  for (int k = 0; k < evCount; k++) {
    const Ev& e = evs[(evHead - 1 - k + EV_LEN) % EV_LEN];   // newest first
    snprintf(buf, sizeof(buf), "%s{\"ago\":%lu,\"ch\":%d,\"msg\":\"%s\"}",
             k ? "," : "", (unsigned long)((now - e.t) / 1000), e.ch, e.msg);
    s += buf;
  }
  s += "]}";
  sendJson(200, s);
}

void handleHistory() {
  int i = server.hasArg("ch") ? server.arg("ch").toInt() : 0;
  if (i < 0 || i >= N_CH) i = 0;
  String s;
  s.reserve(HIST_LEN * 9 + 64);
  s = "{\"interval\":" + String(HIST_INTERVAL_S) + ",\"pct\":[";
  int start = (histHead - histCount + HIST_LEN) % HIST_LEN;
  for (int k = 0; k < histCount; k++) {
    int idx = (start + k) % HIST_LEN;
    if (k) s += ',';
    if (hist[i][idx] < 0) s += "null";
    else                  s += String(hist[i][idx] / 10.0f, 1);
  }
  s += "],\"valve\":[";
  for (int k = 0; k < histCount; k++) {
    int idx = (start + k) % HIST_LEN;
    if (k) s += ',';
    s += (histV[idx] >> i) & 1;
  }
  s += "]}";
  sendJson(200, s);
}

void handleChannel() {
  if (!authed()) return;
  int i;
  if (!getCh(i)) return;

  ChCfg c = ch[i];
  if (server.hasArg("name")) {
    sanitizeName(server.arg("name"), c.name, sizeof(c.name));
    if (!c.name[0]) snprintf(c.name, sizeof(c.name), "Zone %d", i + 1);
  }
  if (server.hasArg("sensorOn")) c.sensorOn = server.arg("sensorOn").toInt() ? 1 : 0;
  if (server.hasArg("relayOn"))  c.relayOn  = server.arg("relayOn").toInt() ? 1 : 0;
  if (server.hasArg("skipWet"))  c.skipWet  = server.arg("skipWet").toInt() ? 1 : 0;
  if (server.hasArg("mode")) {
    long m = server.arg("mode").toInt();
    if (m < M_MANUAL || m > M_SCHEDULE) { sendJson(400, "{\"error\":\"mode must be 0, 1 or 2\"}"); return; }
    c.mode = m;
  }
  if (server.hasArg("slots") && !parseSlots(server.arg("slots"), c.slots)) {
    sendJson(400, "{\"error\":\"Invalid schedule (time 00:00-23:59, 1-240 min)\"}");
    return;
  }

  long low    = server.hasArg("low")    ? server.arg("low").toInt()    : c.lowPct;
  long high   = server.hasArg("high")   ? server.arg("high").toInt()   : c.highPct;
  long maxOn  = server.hasArg("maxOn")  ? server.arg("maxOn").toInt()  : c.maxOnSec;
  long minOff = server.hasArg("minOff") ? server.arg("minOff").toInt() : (long)c.minOffSec;

  if (low < 0 || high > 100 || low >= high) { sendJson(400, "{\"error\":\"Need 0 <= open-below < close-above <= 100\"}"); return; }
  if (maxOn < 5 || maxOn > 3600)            { sendJson(400, "{\"error\":\"Max open time must be 5-3600 s\"}"); return; }
  if (minOff < 0 || minOff > 86400)         { sendJson(400, "{\"error\":\"Rest time must be 0-86400 s\"}"); return; }
  c.lowPct = low; c.highPct = high; c.maxOnSec = maxOn; c.minOffSec = minOff;

  if (c.mode == M_SENSOR && !c.sensorOn) {
    if (server.hasArg("mode")) { sendJson(409, "{\"error\":\"Turn the sensor ON to use Sensor mode\"}"); return; }
    c.mode = M_MANUAL;   // sensor was just switched off while in Sensor mode
  }

  bool sensorChanged = c.sensorOn != ch[i].sensorOn;
  bool relayChanged  = c.relayOn  != ch[i].relayOn;
  bool modeChanged   = c.mode     != ch[i].mode;
  ch[i] = c;

  if (sensorChanged) { st[i].seeded = false; logEvent(i, "Sensor %s", c.sensorOn ? "enabled" : "disabled"); }
  if (relayChanged)  {
    logEvent(i, "Relay %s", c.relayOn ? "enabled" : "disabled");
    if (!c.relayOn) { st[i].pendingSec = 0; setValve(i, false, "relay disabled"); }
  }
  if (modeChanged) {
    st[i].pendingSec = 0;
    setValve(i, false, "mode changed");
    for (int k = 0; k < N_SLOTS; k++) st[i].lastTrig[k] = -1;
    logEvent(i, "Mode: %s", MODE_NAMES[c.mode]);
  }
  if (!sensorChanged && !relayChanged && !modeChanged) logEvent(i, "Settings updated");

  saveSettings();
  sendJson(200, "{\"ok\":true}");
}

void handleValve() {
  if (!authed()) return;
  int i;
  if (!getCh(i)) return;
  String state = server.arg("state");
  if (state != "open" && state != "close") { sendJson(400, "{\"error\":\"state must be open or close\"}"); return; }
  bool open = state == "open";

  if (open && !ch[i].relayOn) { sendJson(409, "{\"error\":\"Relay is disabled for this zone\"}"); return; }
  if (open && !st[i].valve && openCount() >= maxConcurrent) {
    char e[80];
    snprintf(e, sizeof(e), "{\"error\":\"Limit reached: max %u valves open at once\"}", (unsigned)maxConcurrent);
    sendJson(409, e);
    return;
  }
  if (ch[i].mode != M_MANUAL) {
    ch[i].mode = M_MANUAL;
    st[i].pendingSec = 0;
    saveSettings();
    logEvent(i, "Mode: MANUAL (manual valve command)");
  }
  setValve(i, open, "manual");
  sendJson(200, "{\"ok\":true}");
}

void handleCalibrate() {
  if (!authed()) return;
  int i;
  if (!getCh(i)) return;
  if (!ch[i].sensorOn || !st[i].seeded) { sendJson(409, "{\"error\":\"Turn the sensor on first\"}"); return; }

  String p = server.arg("point");
  int newDry = ch[i].dryRaw, newWet = ch[i].wetRaw;
  if (p == "dry")      newDry = st[i].raw;
  else if (p == "wet") newWet = st[i].raw;
  else { sendJson(400, "{\"error\":\"point must be dry or wet\"}"); return; }

  if (abs(newDry - newWet) < 200) {
    sendJson(400, "{\"error\":\"Dry and wet readings too close (<200). Check the sensor.\"}");
    return;
  }
  ch[i].dryRaw = newDry;
  ch[i].wetRaw = newWet;
  saveSettings();
  logEvent(i, "Calibrated %s = %d", p.c_str(), st[i].raw);
  sendJson(200, "{\"ok\":true}");
}

void handleGlobal() {
  if (!authed()) return;
  long m = server.arg("maxConcurrent").toInt();
  if (m < 1 || m > N_CH) { sendJson(400, "{\"error\":\"Must be 1-6\"}"); return; }
  maxConcurrent = m;
  saveSettings();
  logEvent(-1, "Max open valves = %ld", m);
  sendJson(200, "{\"ok\":true}");
}

void handleStopAll() {
  if (!authed()) return;
  for (int i = 0; i < N_CH; i++) {
    ch[i].mode = M_MANUAL;
    st[i].pendingSec = 0;
    setValve(i, false, "close-all");
  }
  saveSettings();
  logEvent(-1, "CLOSE ALL - every zone set to MANUAL");
  sendJson(200, "{\"ok\":true}");
}

void handleTime() {
  // While the clock is unset, any visitor's phone may set it. After that, PIN needed.
  if (timeValid() && !authed()) return;
  long long e = atoll(server.arg("epoch").c_str());
  if (e < 1700000000LL) { sendJson(400, "{\"error\":\"Invalid time\"}"); return; }
  struct timeval tv = { (time_t)e, 0 };
  settimeofday(&tv, nullptr);
  timeSrc = "phone";
  for (int i = 0; i < N_CH; i++)
    for (int k = 0; k < N_SLOTS; k++) st[i].lastTrig[k] = -1;
  logEvent(-1, "Clock set from a phone");
  sendJson(200, "{\"ok\":true}");
}

// ======================= WIFI + TIME =======================
void startWiFi() {
  WiFi.persistent(false);
  WiFi.mode(USE_HOME_WIFI ? WIFI_AP_STA : WIFI_AP);
  WiFi.setSleep(false);

  WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
  WiFi.softAP(AP_SSID, strlen(AP_PASS) ? AP_PASS : nullptr, 1, 0, AP_MAX_CLIENTS);
  Serial.printf("Hotspot \"%s\" up -> http://%s\n", AP_SSID, apIP.toString().c_str());

  // Captive DNS: every domain name resolves to the ESP32
  dns.setErrorReplyCode(DNSReplyCode::NoError);
  dns.start(53, "*", apIP);

  if (USE_HOME_WIFI) {
    WiFi.setHostname(HOSTNAME);
    WiFi.setAutoReconnect(false);   // we retry ourselves; constant retries disturb hotspot clients
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("Joining %s", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(500); Serial.print('.'); }
    Serial.println();
    staConnected = WiFi.status() == WL_CONNECTED;
    if (staConnected) Serial.printf("Home WiFi OK -> http://%s  /  http://%s.local\n",
                                    WiFi.localIP().toString().c_str(), HOSTNAME);
    else { Serial.println("Home WiFi failed - hotspot only (will retry every 2 min)"); WiFi.disconnect(); }
  }

  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);

  // Timezone + NTP (NTP only succeeds when home WiFi has internet)
  sntp_set_time_sync_notification_cb([](struct timeval*) { ntpSyncedFlag = true; });
  configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");
}

// ======================= SETUP / LOOP =======================
void setup() {
  // Relays OFF before the pins become outputs -> no valve blip at boot
  for (int i = 0; i < N_CH; i++) {
    digitalWrite(RELAY_PINS[i], RELAY_ACTIVE_LOW ? HIGH : LOW);
    pinMode(RELAY_PINS[i], OUTPUT);
    writeRelay(i, false);
  }

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32 6-Zone Soil Moisture + Valve Controller ===");

  analogReadResolution(12);

  loadSettings();
  sampleAll();
  startWiFi();

  server.on("/",              HTTP_GET,  handleRoot);
  server.on("/api/status",    HTTP_GET,  handleStatus);
  server.on("/api/history",   HTTP_GET,  handleHistory);
  server.on("/api/channel",   HTTP_POST, handleChannel);
  server.on("/api/valve",     HTTP_POST, handleValve);
  server.on("/api/calibrate", HTTP_POST, handleCalibrate);
  server.on("/api/global",    HTTP_POST, handleGlobal);
  server.on("/api/stopall",   HTTP_POST, handleStopAll);
  server.on("/api/time",      HTTP_POST, handleTime);
  server.on("/favicon.ico",   HTTP_GET,  []() { server.send(204); });
  server.onNotFound(handleNotFound);
  server.begin();

  logEvent(-1, "Boot");
  pushHistory();
}

void loop() {
  dns.processNextRequest();
  server.handleClient();
  uint32_t now = millis();

  if (ntpSyncedFlag) {
    ntpSyncedFlag = false;
    if (strcmp(timeSrc, "NTP") != 0) logEvent(-1, "Clock synced from internet (NTP)");
    timeSrc = "NTP";
  }

  if (now - tSched >= 1000) {
    tSched = now;
    scheduleTick();
  }

  if (now - tSample >= SAMPLE_MS) {
    tSample = now;
    sampleAll();
    controlAll();
  }

  if (now - tHist >= HIST_INTERVAL_S * 1000UL) {
    tHist = now;
    pushHistory();
  }

  if (USE_HOME_WIFI) {
    bool c = WiFi.status() == WL_CONNECTED;
    if (c != staConnected) {
      staConnected = c;
      logEvent(-1, c ? "Home WiFi connected" : "Home WiFi lost");
      if (c) configTime(TZ_OFFSET_SEC, 0, "pool.ntp.org", "time.google.com");
      tWifi = now;
    }
    if (!staConnected && now - tWifi >= 120000) {
      tWifi = now;
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  if (now - tSerial >= 5000) {
    tSerial = now;
    for (int i = 0; i < N_CH; i++) {
      if (!ch[i].sensorOn && !ch[i].relayOn) continue;
      Serial.printf("%-10s raw=%4d  %5.1f%%  valve=%s  %s%s\n", ch[i].name, st[i].raw, st[i].pct,
                    st[i].valve ? "OPEN  " : "CLOSED", MODE_NAMES[ch[i].mode],
                    st[i].fault ? "  [FAULT]" : "");
    }
  }
}
