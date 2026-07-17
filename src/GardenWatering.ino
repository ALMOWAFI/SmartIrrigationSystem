/*
 * ESP32 Automatic Garden Watering System
 * Controls a 24V DC solenoid valve (FCD-270A, NC) via relay module (JQC3F-05VDC-C)
 * Power: 24V -> LM2596 buck converter -> 5V for ESP32 & relay
 * Flyback protection: 1N5408 across solenoid terminals
 *
 * Safety features:
 *   - Dual auto-close: millis()-based (rollover-safe) + NTP time-based watchdog
 *   - Hard safety ceiling: valve forced closed after MAX_VALVE_MINUTES no matter what
 *   - WiFi auto-reconnect with valve-safe behavior
 *   - Schedule persisted to flash via Preferences (survives reboot/power loss)
 *   - Valve always starts CLOSED on boot
 *   - NTP resync every 6 hours to prevent clock drift
 *
 * Sensors:
 *   - DHT22 (AM2302) on GPIO27 — air temperature + humidity
 *   - 8x capacitive soil moisture sensors via 74HC4051 mux
 *     Mux wiring: S0=GPIO16, S1=GPIO17, S2=GPIO4, signal=GPIO32 (ADC1)
 *     Mux CH0-CH7 → Soil sensors for Plant 1-8
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <time.h>
#include "audio_data.h"

// ======================== CONFIGURATION ========================
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const int   RELAY_PIN     = 26;       // GPIO26 -> relay IN
const int   WEB_PORT      = 80;

// NTP / Timezone (Saudi Arabia UTC+3)
const char* NTP_SERVER_1  = "pool.ntp.org";
const char* NTP_SERVER_2  = "time.google.com";
const long  UTC_OFFSET    = 3 * 3600; // +3 hours in seconds
const int   DST_OFFSET    = 0;        // No DST

// Default schedule
const int   DEFAULT_SCHED1_HOUR = 6;
const int   DEFAULT_SCHED1_MIN  = 0;
const int   DEFAULT_SCHED2_HOUR = 18;
const int   DEFAULT_SCHED2_MIN  = 0;
const int   DEFAULT_DURATION    = 4;  // minutes

// Safety limits
const int   MAX_VALVE_MINUTES   = 120; // Absolute maximum valve open time
const unsigned long WIFI_RECONNECT_INTERVAL = 30000; // 30s between reconnect attempts
const unsigned long NTP_RESYNC_INTERVAL = 6UL * 3600000UL; // 6 hours

// Sensor pins
const int   DHT_PIN       = 27;       // DHT22 data pin
const int   MUX_SIG_PIN   = 32;       // 74HC4051 signal -> ADC1_CH4
const int   MUX_S0_PIN    = 16;       // 74HC4051 S0
const int   MUX_S1_PIN    = 17;       // 74HC4051 S1
const int   MUX_S2_PIN    = 4;        // 74HC4051 S2
const int   NUM_PLANTS    = 8;

// Soil moisture calibration (raw ADC values, adjust after testing your sensors)
const int   SOIL_DRY      = 3200;     // ADC reading when completely dry
const int   SOIL_WET      = 1200;     // ADC reading when fully wet
const unsigned long SENSOR_READ_INTERVAL = 3000; // Read every 3 seconds
// ===============================================================

WebServer server(WEB_PORT);
Preferences prefs;

// Valve state
bool valveOpen = false;
unsigned long valveOpenedAt  = 0;  // millis() when valve was opened
unsigned long valveDurationMs = 0; // requested duration in ms
time_t valveCloseEpoch = 0;        // NTP epoch time when valve should close (watchdog)
int    valveRunMinutes = 0;        // requested duration for display

// Schedule config
int sched1Hour    = DEFAULT_SCHED1_HOUR;
int sched1Min     = DEFAULT_SCHED1_MIN;
int sched2Hour    = DEFAULT_SCHED2_HOUR;
int sched2Min     = DEFAULT_SCHED2_MIN;
int schedDuration = DEFAULT_DURATION;

// Schedule flags (reset at midnight)
bool sched1Ran = false;
bool sched2Ran = false;
int  lastDay   = -1;

// Last watering event
char lastWaterEvent[48] = "None";

// WiFi reconnect tracking
unsigned long lastWifiCheck = 0;

// NTP resync tracking
unsigned long lastNtpSync = 0;

// NTP sync status
bool ntpSynced = false;

// Sensor data
float airTemp = 0.0;
float airHumidity = 0.0;
bool  dhtOk = false;
int   soilPercent[NUM_PLANTS] = {0};
int   soilRaw[NUM_PLANTS] = {0};
unsigned long lastSensorRead = 0;

// ======================== PERSISTENCE ==========================

void loadSettings() {
  prefs.begin("garden", true); // read-only
  sched1Hour    = prefs.getInt("s1h", DEFAULT_SCHED1_HOUR);
  sched1Min     = prefs.getInt("s1m", DEFAULT_SCHED1_MIN);
  sched2Hour    = prefs.getInt("s2h", DEFAULT_SCHED2_HOUR);
  sched2Min     = prefs.getInt("s2m", DEFAULT_SCHED2_MIN);
  schedDuration = prefs.getInt("dur", DEFAULT_DURATION);
  prefs.end();
  Serial.printf("Loaded schedule: %02d:%02d, %02d:%02d, %d min\n",
    sched1Hour, sched1Min, sched2Hour, sched2Min, schedDuration);
}

void saveSettings() {
  prefs.begin("garden", false); // read-write
  prefs.putInt("s1h", sched1Hour);
  prefs.putInt("s1m", sched1Min);
  prefs.putInt("s2h", sched2Hour);
  prefs.putInt("s2m", sched2Min);
  prefs.putInt("dur", schedDuration);
  prefs.end();
}

// ======================== VALVE CONTROL ========================

void openValve(int durationMinutes, const char* source) {
  durationMinutes = constrain(durationMinutes, 1, MAX_VALVE_MINUTES);
  digitalWrite(RELAY_PIN, LOW);   // Active LOW - LOW turns relay ON
  valveOpen = true;
  valveOpenedAt = millis();
  valveDurationMs = (unsigned long)durationMinutes * 60000UL;
  valveRunMinutes = durationMinutes;

  // NTP-based watchdog: independent second timer
  time_t now = time(nullptr);
  if (now > 100000) { // NTP is synced
    valveCloseEpoch = now + (time_t)durationMinutes * 60;
  } else {
    valveCloseEpoch = 0; // NTP not available, rely on millis() only
  }

  // Record event
  struct tm ti;
  if (getLocalTime(&ti, 100)) {
    snprintf(lastWaterEvent, sizeof(lastWaterEvent),
      "%02d:%02d %s (%d min)",
      ti.tm_hour, ti.tm_min, source, durationMinutes);
  }

  Serial.printf("[VALVE] OPEN by %s for %d min\n", source, durationMinutes);
}

void closeValve(const char* reason) {
  digitalWrite(RELAY_PIN, HIGH);  // Active LOW - HIGH turns relay OFF
  valveOpen = false;
  valveOpenedAt = 0;
  valveDurationMs = 0;
  valveCloseEpoch = 0;
  valveRunMinutes = 0;
  Serial.printf("[VALVE] CLOSED (%s)\n", reason);
}

// Remaining seconds until auto-close, 0 if closed
int remainingSeconds() {
  if (!valveOpen || valveDurationMs == 0) return 0;
  unsigned long elapsed = millis() - valveOpenedAt;
  if (elapsed >= valveDurationMs) return 0;
  return (int)((valveDurationMs - elapsed) / 1000UL);
}

// ======================== DHT22 RAW READER =====================
// No external library needed — bit-bang protocol

bool readDHT22(float &temp, float &hum) {
  uint8_t data[5] = {0};

  // Send start signal: pull low >1ms, then release
  pinMode(DHT_PIN, OUTPUT);
  digitalWrite(DHT_PIN, LOW);
  delayMicroseconds(1200);
  digitalWrite(DHT_PIN, HIGH);
  delayMicroseconds(30);
  pinMode(DHT_PIN, INPUT_PULLUP);

  // Wait for sensor response low pulse
  unsigned long t0 = micros();
  while (digitalRead(DHT_PIN) == HIGH) if (micros() - t0 > 200) return false;
  t0 = micros();
  while (digitalRead(DHT_PIN) == LOW)  if (micros() - t0 > 100) return false;
  t0 = micros();
  while (digitalRead(DHT_PIN) == HIGH) if (micros() - t0 > 100) return false;

  // Read 40 bits (5 bytes)
  for (int i = 0; i < 40; i++) {
    t0 = micros();
    while (digitalRead(DHT_PIN) == LOW)  if (micros() - t0 > 80) return false;
    unsigned long tHigh = micros();
    while (digitalRead(DHT_PIN) == HIGH) if (micros() - tHigh > 80) return false;
    if (micros() - tHigh > 40) data[i / 8] |= (1 << (7 - (i % 8)));
  }

  // Verify checksum
  if (data[4] != ((data[0] + data[1] + data[2] + data[3]) & 0xFF)) return false;

  hum = ((data[0] << 8) | data[1]) * 0.1f;
  int16_t rawT = ((data[2] & 0x7F) << 8) | data[3];
  if (data[2] & 0x80) rawT = -rawT;
  temp = rawT * 0.1f;
  return true;
}

// ======================== SOIL MUX READER ======================

int readMuxChannel(int channel) {
  // Set 74HC4051 select lines (3 bits for channels 0-7)
  digitalWrite(MUX_S0_PIN, (channel >> 0) & 1);
  digitalWrite(MUX_S1_PIN, (channel >> 1) & 1);
  digitalWrite(MUX_S2_PIN, (channel >> 2) & 1);
  delayMicroseconds(10); // Settling time
  // Average 4 readings for stability
  int sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(MUX_SIG_PIN);
  return sum / 4;
}

int rawToPercent(int raw) {
  // Map raw ADC to 0-100%, clamped. Higher ADC = drier for capacitive sensors.
  int pct = map(raw, SOIL_DRY, SOIL_WET, 0, 100);
  return constrain(pct, 0, 100);
}

void readSensors() {
  unsigned long now = millis();
  if ((now - lastSensorRead) < SENSOR_READ_INTERVAL) return;
  lastSensorRead = now;

  // DHT22
  float t, h;
  if (readDHT22(t, h)) {
    airTemp = t;
    airHumidity = h;
    dhtOk = true;
  }
  // If read fails, keep last good values; dhtOk stays true from last success

  // Soil moisture (8 channels via mux)
  for (int i = 0; i < NUM_PLANTS; i++) {
    soilRaw[i] = readMuxChannel(i);
    soilPercent[i] = rawToPercent(soilRaw[i]);
  }
}

// ======================== TIME HELPERS =========================

bool getTime(struct tm &ti) {
  return getLocalTime(&ti, 100);
}

// ======================== WEB PAGE =============================

const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="en"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>Mowafi's Garden</title><style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Segoe UI',Roboto,'Helvetica Neue',Arial,sans-serif;background:#0a1a2e;color:#fff5e1;min-height:100vh;padding:12px;display:flex;justify-content:center;overflow-x:hidden;position:relative}
body::before,body::after{content:'';position:fixed;width:300px;height:300px;border-radius:50%;filter:blur(80px);opacity:.4;z-index:0;pointer-events:none}
body::before{background:#1e3a5f;top:-100px;left:-100px;animation:float 8s ease-in-out infinite}
body::after{background:#2d1b4e;bottom:-100px;right:-100px;animation:float 10s ease-in-out infinite reverse}
@keyframes float{0%,100%{transform:translate(0,0)}50%{transform:translate(40px,40px)}}
.app{width:100%;max-width:420px;display:flex;flex-direction:column;gap:14px;position:relative;z-index:1}
header{text-align:center;padding:4px 0}
h1{font-size:28px;font-weight:900;background:linear-gradient(90deg,#fbbf24,#34d399,#60a5fa,#f472b6);background-size:200% 100%;-webkit-background-clip:text;background-clip:text;color:transparent;animation:shift 4s linear infinite}
@keyframes shift{to{background-position:200% 0}}
header p{font-size:11px;color:#94d3b8;margin-top:2px}
.bn{display:inline-block;animation:b 2s infinite}@keyframes b{0%,100%{transform:translateY(0) rotate(-8deg)}50%{transform:translateY(-8px) rotate(12deg)}}
.card{background:linear-gradient(160deg,#1a2f4a,#15243a);border:3px solid #2d4a6e;border-radius:24px;padding:18px;box-shadow:0 6px 0 #0a1525,inset 0 1px 0 rgba(255,255,255,.08);position:relative}
.card::after{content:'';position:absolute;top:8px;right:14px;width:6px;height:6px;background:#fbbf24;border-radius:50%;box-shadow:14px 4px 0 #34d399,28px 0 0 #f472b6;opacity:.7}
h2{font-size:13px;color:#fbbf24;margin-bottom:12px;font-weight:700;display:flex;align-items:center;gap:6px}
.tick{display:inline-block;width:8px;height:8px;background:#34d399;border-radius:50%;animation:pls 1.5s infinite;box-shadow:0 0 10px #34d399}
@keyframes pls{0%,100%{transform:scale(1);opacity:1}50%{transform:scale(1.4);opacity:.6}}
.clock{text-align:center;padding:4px 0 14px;position:relative}
.time{font-size:42px;font-weight:900;letter-spacing:3px;background:linear-gradient(180deg,#fff5e1,#94d3b8);-webkit-background-clip:text;background-clip:text;color:transparent;font-variant-numeric:tabular-nums;text-shadow:0 0 30px rgba(96,165,250,.3)}
.sec{display:inline-block;animation:bl 1s infinite}@keyframes bl{50%{opacity:.4}}
.date{font-size:12px;color:#94d3b8;margin-top:4px;letter-spacing:1px}
.valve{display:flex;align-items:center;gap:14px;padding:14px;border-radius:18px;border:2px dashed;position:relative;overflow:hidden;transition:all .4s}
.valve.v-off{background:linear-gradient(135deg,#1a2a3a,#15243a);border-color:#2d4a6e}
.valve.v-on{background:linear-gradient(135deg,#1a3a2a,#0f2a1f);border-color:#34d399}
.face{width:60px;height:60px;border-radius:50%;background:radial-gradient(circle at 30% 30%,#fde68a,#f59e0b);display:flex;align-items:center;justify-content:center;flex-shrink:0;animation:wob 2.5s ease-in-out infinite;box-shadow:0 4px 0 #b45309,inset -4px -4px 8px rgba(180,83,9,.4);position:relative;z-index:2}
@keyframes wob{0%,100%{transform:rotate(-10deg) scale(1)}50%{transform:rotate(10deg) scale(1.05)}}
.vl{font-size:10px;color:#94d3b8;letter-spacing:1.5px;text-transform:uppercase}
.vs{font-size:24px;font-weight:900;text-shadow:0 0 15px;letter-spacing:.5px;transition:color .3s}
.vmood{font-size:10px;color:#fbbf24;margin-top:2px;font-style:italic}
.bub{position:absolute;background:radial-gradient(circle at 30% 30%,#a7f3d0,#34d399);border-radius:50%;opacity:0}
.valve.v-on .bub{animation:rise 2.5s infinite;opacity:.9}
.b1{width:8px;height:8px;left:70%;bottom:10px}.b2{width:5px;height:5px;left:80%;bottom:5px;animation-delay:.6s}.b3{width:6px;height:6px;left:88%;bottom:8px;animation-delay:1.2s}.b4{width:4px;height:4px;left:76%;bottom:12px;animation-delay:1.8s}
@keyframes rise{0%{transform:translateY(0) translateX(0);opacity:0}20%{opacity:1}100%{transform:translateY(-60px) translateX(10px);opacity:0}}
.cd{margin-top:14px;padding:14px;background:rgba(10,21,37,.7);border-radius:14px;border:2px solid #1e3a5f;display:none}
.cdr{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;font-size:12px;color:#94d3b8}
.cdt{font-size:22px;font-weight:900;color:#fbbf24;font-variant-numeric:tabular-nums;text-shadow:0 0 12px rgba(251,191,36,.6)}
.bar{height:16px;background:#0a1525;border-radius:8px;overflow:hidden;border:2px solid #1e3a5f;position:relative}
.fill{height:100%;background:repeating-linear-gradient(45deg,#34d399 0,#34d399 10px,#10b981 10px,#10b981 20px);animation:str 1s linear infinite;position:relative;box-shadow:0 0 15px #34d399;transition:width 1s linear}
.fill::after{content:'';position:absolute;inset:0;background:linear-gradient(180deg,rgba(255,255,255,.3),transparent 50%)}
@keyframes str{from{background-position:0 0}to{background-position:40px 0}}
.meta{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:14px}
.mc{background:linear-gradient(135deg,#1e3a5f,#15243a);padding:12px;border-radius:16px;border:2px solid #2d4a6e;text-align:center;transition:transform .2s}
.mc:hover{transform:translateY(-3px) rotate(-2deg)}
.mi{font-size:24px;display:block;margin-bottom:2px;animation:tilt 3s ease-in-out infinite}@keyframes tilt{0%,100%{transform:rotate(-5deg)}50%{transform:rotate(5deg)}}
.ml{font-size:9px;color:#94d3b8;text-transform:uppercase;letter-spacing:.5px;display:block}
.mv{font-size:14px;font-weight:900;display:block;margin-top:2px}

/* Sensors */
.env-grid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:14px}
.env-card{background:linear-gradient(135deg,#1e3a5f,#15243a);padding:14px 10px;border-radius:16px;border:2px solid #2d4a6e;text-align:center;transition:transform .2s}
.env-card:hover{transform:translateY(-3px) rotate(-2deg)}
.env-icon{font-size:28px;display:block;margin-bottom:4px}
.env-val{font-size:22px;font-weight:900;font-variant-numeric:tabular-nums}
.env-lbl{font-size:9px;color:#94d3b8;text-transform:uppercase;letter-spacing:.5px;margin-top:2px}
.soil-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.soil-item{display:flex;align-items:center;gap:6px;padding:8px 10px;border-radius:14px;background:linear-gradient(135deg,#1e3a5f,#15243a);border:2px solid #2d4a6e;transition:transform .15s}
.soil-item:hover{transform:scale(1.03)}
.soil-emoji{font-size:18px;flex-shrink:0}
.soil-info{flex:1;min-width:0}
.soil-name{font-size:9px;color:#94d3b8;text-transform:uppercase;letter-spacing:.5px;display:block}
.soil-bar-bg{height:8px;background:#0a1525;border-radius:4px;overflow:hidden;margin-top:3px;border:1px solid #1e3a5f}
.soil-bar{height:100%;border-radius:4px;transition:width .8s,background .5s;box-shadow:0 0 6px currentColor}
.soil-pct{font-size:13px;font-weight:900;min-width:34px;text-align:right;font-variant-numeric:tabular-nums;flex-shrink:0}
.s-dry{color:#f87171} .s-med{color:#fbbf24} .s-wet{color:#34d399}

label{display:block;font-size:12px;color:#fbbf24;margin-bottom:6px;font-weight:700}
input{width:100%;background:#0a1525;border:3px solid #2d4a6e;color:#fff5e1;padding:12px;border-radius:14px;font-size:18px;font-weight:900;font-family:inherit;text-align:center;outline:none;font-variant-numeric:tabular-nums;transition:all .2s}
input:focus{border-color:#fbbf24;transform:scale(1.03);box-shadow:0 0 25px rgba(251,191,36,.4)}
.f{margin-bottom:14px}
.row{display:grid;grid-template-columns:1fr 1fr;gap:12px}
button{font-family:inherit;font-size:14px;font-weight:900;padding:14px 6px;border-radius:18px;border:none;cursor:pointer;display:flex;align-items:center;justify-content:center;gap:6px;letter-spacing:.5px;transition:all .1s;position:relative}
button:hover{transform:translateY(-2px)}button:active{transform:translateY(3px)}
button:disabled{opacity:.35;cursor:not-allowed;transform:none!important}
svg{width:22px;height:22px}
.go{background:linear-gradient(135deg,#34d399,#10b981);color:#0a1525;box-shadow:0 5px 0 #047857,0 8px 20px rgba(52,211,153,.3)}.go:active{box-shadow:0 1px 0 #047857}
.no{background:linear-gradient(135deg,#f87171,#ef4444);color:#fff;box-shadow:0 5px 0 #991b1b,0 8px 20px rgba(239,68,68,.3)}.no:active{box-shadow:0 1px 0 #991b1b}
.save{background:linear-gradient(135deg,#fbbf24,#f59e0b);color:#451a03;width:100%;margin-top:6px;padding:18px;box-shadow:0 5px 0 #b45309,0 10px 30px rgba(251,191,36,.4);font-size:17px}.save:active{box-shadow:0 1px 0 #b45309}
.sc{display:grid;grid-template-columns:auto 1fr auto 1fr;gap:8px;align-items:center;padding:12px;background:rgba(10,21,37,.5);border-radius:16px;border:2px dashed #2d4a6e;margin-bottom:10px;transition:transform .2s}
.sc:hover{transform:translateX(3px)}
.tag{background:linear-gradient(135deg,#60a5fa,#3b82f6);color:#fff;font-weight:900;font-size:12px;padding:8px 10px;border-radius:12px;box-shadow:0 3px 0 #1e40af;white-space:nowrap}
.tag.pm{background:linear-gradient(135deg,#a78bfa,#8b5cf6);box-shadow:0 3px 0 #5b21b6}
.sc input{padding:10px 4px;font-size:18px}
.col{color:#fbbf24;font-weight:900;font-size:24px;animation:bl 1s infinite}
.msg{font-size:11px;text-align:center;margin-top:6px;min-height:1.2em;color:#34d399;font-weight:700}
footer{text-align:center;font-size:11px;color:#94d3b8;padding:8px;display:flex;justify-content:center;gap:6px;align-items:center}
.heart{color:#f472b6;animation:pls 1s infinite;display:inline-block}
</style></head><body><audio id="bgm" src="/audio.mp3" autoplay loop></audio><div class="app">

<header><h1><span class="bn">&#127803;</span> Mowafi's Garden <span class="bn" style="animation-delay:.3s">&#128166;</span></h1>
<p>your garden's tiny robot friend</p></header>

<!-- Status -->
<div class="card"><h2><span class="tick"></span> live &amp; vibing</h2>
<div class="clock"><div class="time" id="clock">--<span class="sec">:--</span></div><div class="date" id="dateStr">---</div></div>
<div class="valve v-off" id="valveBox">
<div class="face"><svg viewBox="0 0 32 32" width="36" height="36"><circle cx="11" cy="13" r="2.5" fill="#1a1a1a"/><circle cx="21" cy="13" r="2.5" fill="#1a1a1a"/><circle cx="11.8" cy="12.2" r="1" fill="#fff"/><circle cx="21.8" cy="12.2" r="1" fill="#fff"/><path id="mouth" d="M9 19q7 6 14 0" stroke="#1a1a1a" stroke-width="2.2" fill="none" stroke-linecap="round"/><ellipse cx="6" cy="18" rx="2.2" ry="1.3" fill="#fb7185" opacity=".7"/><ellipse cx="26" cy="18" rx="2.2" ry="1.3" fill="#fb7185" opacity=".7"/></svg></div>
<div style="flex:1"><div class="vl">Valve says</div><div class="vs" id="vstat" style="color:#78909c">zzz... napping</div><div class="vmood" id="vmood">"wake me for water time"</div></div>
<div class="bub b1"></div><div class="bub b2"></div><div class="bub b3"></div><div class="bub b4"></div>
</div>
<div class="cd" id="cdown"><div class="cdr"><span>done sploshing in</span><span class="cdt" id="cdownTxt">--:--</span></div>
<div class="bar"><div class="fill" id="cdownFill" style="width:0%"></div></div></div>
<div class="meta">
<div class="mc"><span class="mi">&#128246;</span><span class="ml">WiFi vibes</span><span class="mv" id="rssi">--</span></div>
<div class="mc"><span class="mi">&#128167;</span><span class="ml">Last sip</span><span class="mv" id="lastev">None</span></div>
</div></div>

<!-- Sensors -->
<div class="card"><h2>&#127777; garden vibes</h2>
<div class="env-grid">
<div class="env-card"><span class="env-icon">&#127777;</span><span class="env-val" id="temp" style="color:#f87171">--</span><span class="env-lbl">Temperature</span></div>
<div class="env-card"><span class="env-icon">&#128167;</span><span class="env-val" id="hum" style="color:#60a5fa">--</span><span class="env-lbl">Humidity</span></div>
</div>
<h2>&#127793; how thirsty are they?</h2>
<div class="soil-grid" id="soilGrid"></div>
</div>

<!-- Manual Control -->
<div class="card"><h2>&#127918; do it yourself</h2>
<div class="f"><label>splash for how long? (1-120 mins)</label><input type="number" id="manDur" min="1" max="120" value="4"></div>
<div class="row">
<button class="go" id="btnOpen" onclick="manualOpen()"><svg viewBox="0 0 24 24" fill="currentColor"><path d="M12 2c-4 6-7 9-7 13a7 7 0 0014 0c0-4-3-7-7-13z"/></svg>LET IT FLOW!</button>
<button class="no" id="btnClose" onclick="manualClose()"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round"><path d="M6 6l12 12M18 6L6 18"/></svg>STOP STOP!</button>
</div>
<div class="msg" id="manMsg"></div></div>

<!-- Schedule -->
<div class="card"><h2>&#128197; robot routine</h2>
<div class="sc"><span class="tag">AM</span><input type="number" id="s1h" min="0" max="23" value="6"><span class="col">:</span><input type="number" id="s1m" min="0" max="59" value="0"></div>
<div class="sc"><span class="tag pm">PM</span><input type="number" id="s2h" min="0" max="23" value="18"><span class="col">:</span><input type="number" id="s2m" min="0" max="59" value="0"></div>
<div class="f" style="margin-top:14px;margin-bottom:0"><label>each session lasts (mins)</label><input type="number" id="sdur" min="1" max="120" value="4"></div>
<button class="save" onclick="saveSchedule()">LOCK IT IN!</button>
<div class="msg" id="schedMsg"></div></div>

<footer>built by Elmowafi, built with all the <span class="heart">&#9829;</span></footer>
</div>

<script>
document.addEventListener('click',function m(){var a=document.getElementById('bgm');if(a){a.play();}document.removeEventListener('click',m);},{once:true});
let pollFails=0,schedFocused=false,totalDur=0;
const days=['Sunday','Monday','Tuesday','Wednesday','Thursday','Friday','Saturday'];
const months=['January','February','March','April','May','June','July','August','September','October','November','December'];
const plantEmoji=['&#127793;','&#127794;','&#127795;','&#127796;','&#127797;','&#127799;','&#127800;','&#127801;'];

['s1h','s1m','s2h','s2m','sdur'].forEach(id=>{
  const el=document.getElementById(id);
  el.addEventListener('focus',()=>schedFocused=true);
  el.addEventListener('blur',()=>schedFocused=false);
});

function api(p){return fetch(p,{signal:AbortSignal.timeout(4000)}).then(r=>{if(!r.ok)throw 0;return r.json()})}
function pad(n){return n<10?'0'+n:''+n}

function poll(){
  api('/api/status').then(d=>{
    pollFails=0;
    const tp=d.time.split(':');
    document.getElementById('clock').innerHTML=tp[0]+':'+tp[1]+'<span class="sec">:'+tp[2]+'</span>';
    const now=new Date();
    document.getElementById('dateStr').textContent=days[now.getDay()]+', '+months[now.getMonth()]+' '+now.getDate();

    const vbox=document.getElementById('valveBox');
    const cdown=document.getElementById('cdown');

    if(d.valve){
      vbox.className='valve v-on';
      document.getElementById('vstat').textContent='WHEEEE!';
      document.getElementById('vstat').style.color='#34d399';
      document.getElementById('vmood').textContent='"i\'m having the BEST time"';
      document.getElementById('mouth').setAttribute('d','M9 19q7 6 14 0');
      if(totalDur===0)totalDur=d.remain;
      const pct=totalDur>0?Math.max(0,(d.remain/totalDur)*100):0;
      document.getElementById('cdownFill').style.width=pct+'%';
      document.getElementById('cdownTxt').textContent=pad(Math.floor(d.remain/60))+':'+pad(d.remain%60);
      cdown.style.display='block';
    }else{
      vbox.className='valve v-off';
      document.getElementById('vstat').textContent='zzz... napping';
      document.getElementById('vstat').style.color='#78909c';
      document.getElementById('vmood').textContent='"wake me for water time"';
      document.getElementById('mouth').setAttribute('d','M12 21a2 2 0 0 0 2-2h-4a2 2 0 0 0 2 2');
      cdown.style.display='none';
      totalDur=0;
    }

    document.getElementById('btnOpen').disabled=d.valve;
    document.getElementById('btnClose').disabled=!d.valve;
    document.getElementById('rssi').textContent=d.rssi+' dBm';
    document.getElementById('lastev').textContent=d.last;

    if(!schedFocused){
      document.getElementById('s1h').value=d.s1h;
      document.getElementById('s1m').value=d.s1m;
      document.getElementById('s2h').value=d.s2h;
      document.getElementById('s2m').value=d.s2m;
      document.getElementById('sdur').value=d.dur;
    }
  }).catch(()=>{
    pollFails++;
    if(pollFails>3)document.getElementById('rssi').textContent='OFFLINE';
  });
}

function manualOpen(){
  const dur=document.getElementById('manDur').value;
  document.getElementById('btnOpen').disabled=true;
  api('/api/open?dur='+dur).then(d=>{document.getElementById('manMsg').textContent=d.msg;poll()})
  .catch(()=>{document.getElementById('manMsg').textContent='No response';document.getElementById('btnOpen').disabled=false});
}
function manualClose(){
  document.getElementById('btnClose').disabled=true;
  api('/api/close').then(d=>{document.getElementById('manMsg').textContent=d.msg;poll()})
  .catch(()=>{document.getElementById('manMsg').textContent='No response';document.getElementById('btnClose').disabled=false});
}
function saveSchedule(){
  const p=['s1h','s1m','s2h','s2m'].map(id=>{const v=parseInt(document.getElementById(id).value);return id+'='+(isNaN(v)?0:v)}).join('&');
  const dur=parseInt(document.getElementById('sdur').value);
  api('/api/schedule?'+p+'&dur='+(isNaN(dur)?4:dur)).then(d=>{
    const el=document.getElementById('schedMsg');el.textContent=d.msg;
    setTimeout(()=>el.textContent='',3000);
  }).catch(()=>{document.getElementById('schedMsg').textContent='No response'});
}

// Build soil grid
(function(){
  const g=document.getElementById('soilGrid');
  for(let i=0;i<8;i++){
    g.innerHTML+='<div class="soil-item"><span class="soil-emoji">'+plantEmoji[i]+'</span>'
      +'<div class="soil-info"><span class="soil-name">Plant '+(i+1)+'</span>'
      +'<div class="soil-bar-bg"><div class="soil-bar" id="sb'+i+'" style="width:0%"></div></div></div>'
      +'<span class="soil-pct" id="sp'+i+'">--%</span></div>';
  }
})();

function pollSensors(){
  api('/api/sensors').then(d=>{
    document.getElementById('temp').textContent=d.dht?d.temp.toFixed(1)+'\u00B0C':'--';
    document.getElementById('hum').textContent=d.dht?d.hum.toFixed(0)+'%':'--';
    d.soil.forEach((v,i)=>{
      const bar=document.getElementById('sb'+i),pct=document.getElementById('sp'+i);
      bar.style.width=v+'%';pct.textContent=v+'%';
      if(v<30){bar.style.background='#f87171';pct.className='soil-pct s-dry'}
      else if(v<60){bar.style.background='#fbbf24';pct.className='soil-pct s-med'}
      else{bar.style.background='#34d399';pct.className='soil-pct s-wet'}
    });
  }).catch(()=>{});
}

poll();pollSensors();
setInterval(poll,2000);setInterval(pollSensors,3000);
</script>
</body></html>
)rawliteral";

// ======================== WEB HANDLERS =========================

void handleRoot() {
  server.send(200, "text/html", HTML_PAGE);
}

void handleStatus() {
  struct tm ti;
  bool timeOk = getTime(ti);
  int rssi = WiFi.RSSI();
  int remain = remainingSeconds();

  char timeBuf[12];
  if (timeOk) {
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d",
             ti.tm_hour, ti.tm_min, ti.tm_sec);
  } else {
    strcpy(timeBuf, "--:--:--");
  }

  char buf[384];
  snprintf(buf, sizeof(buf),
    "{\"time\":\"%s\",\"valve\":%s,\"remain\":%d,"
    "\"s1h\":%d,\"s1m\":%d,\"s2h\":%d,\"s2m\":%d,\"dur\":%d,"
    "\"rssi\":%d,\"last\":\"%s\"}",
    timeBuf,
    valveOpen ? "true" : "false",
    remain,
    sched1Hour, sched1Min, sched2Hour, sched2Min, schedDuration,
    rssi, lastWaterEvent);
  server.send(200, "application/json", buf);
}

void handleOpen() {
  int dur = DEFAULT_DURATION;
  if (server.hasArg("dur")) {
    dur = constrain(server.arg("dur").toInt(), 1, MAX_VALVE_MINUTES);
  }
  openValve(dur, "Manual");
  char buf[80];
  snprintf(buf, sizeof(buf), "{\"msg\":\"Valve opened for %d min\"}", dur);
  server.send(200, "application/json", buf);
}

void handleClose() {
  closeValve("Manual");
  server.send(200, "application/json", "{\"msg\":\"Valve closed\"}");
}

void handleSensors() {
  // Build JSON: {"temp":25.3,"hum":61.2,"dht":true,"soil":[45,67,23,89,55,31,72,60]}
  char buf[256];
  int pos = snprintf(buf, sizeof(buf),
    "{\"temp\":%.1f,\"hum\":%.1f,\"dht\":%s,\"soil\":[",
    airTemp, airHumidity, dhtOk ? "true" : "false");
  for (int i = 0; i < NUM_PLANTS; i++) {
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%s%d", i ? "," : "", soilPercent[i]);
  }
  snprintf(buf + pos, sizeof(buf) - pos, "]}");
  server.send(200, "application/json", buf);
}

void handleSchedule() {
  if (server.hasArg("s1h")) sched1Hour    = constrain(server.arg("s1h").toInt(), 0, 23);
  if (server.hasArg("s1m")) sched1Min     = constrain(server.arg("s1m").toInt(), 0, 59);
  if (server.hasArg("s2h")) sched2Hour    = constrain(server.arg("s2h").toInt(), 0, 23);
  if (server.hasArg("s2m")) sched2Min     = constrain(server.arg("s2m").toInt(), 0, 59);
  if (server.hasArg("dur")) schedDuration = constrain(server.arg("dur").toInt(), 1, MAX_VALVE_MINUTES);

  saveSettings();

  char buf[128];
  snprintf(buf, sizeof(buf),
    "{\"msg\":\"Saved: %02d:%02d, %02d:%02d, %d min\"}",
    sched1Hour, sched1Min, sched2Hour, sched2Min, schedDuration);
  server.send(200, "application/json", buf);
  Serial.printf("[SCHED] Updated: %02d:%02d, %02d:%02d, %d min\n",
    sched1Hour, sched1Min, sched2Hour, sched2Min, schedDuration);
}

// ======================== SCHEDULING ===========================

void checkSchedule() {
  struct tm ti;
  if (!getTime(ti)) return;
  if (ti.tm_year < 100) return; // NTP not synced yet

  if (!ntpSynced) {
    ntpSynced = true;
    Serial.printf("[NTP] Synced: %04d-%02d-%02d %02d:%02d:%02d\n",
      ti.tm_year + 1900, ti.tm_mon + 1, ti.tm_mday,
      ti.tm_hour, ti.tm_min, ti.tm_sec);
  }

  // Reset flags at midnight
  if (ti.tm_mday != lastDay) {
    sched1Ran = false;
    sched2Ran = false;
    lastDay = ti.tm_mday;
    Serial.printf("[SCHED] New day (%02d), flags reset\n", ti.tm_mday);
  }

  // Only trigger during second 0-5 of the target minute to avoid
  // double-triggers if loop() is slow, while ensuring we don't miss it
  if (!sched1Ran && !valveOpen &&
      ti.tm_hour == sched1Hour && ti.tm_min == sched1Min && ti.tm_sec < 6) {
    sched1Ran = true;
    openValve(schedDuration, "Sched1");
  }

  if (!sched2Ran && !valveOpen &&
      ti.tm_hour == sched2Hour && ti.tm_min == sched2Min && ti.tm_sec < 6) {
    sched2Ran = true;
    openValve(schedDuration, "Sched2");
  }
}

// ======================== SAFETY CHECKS ========================

void checkAutoClose() {
  if (!valveOpen) return;

  // Primary: millis()-based, rollover-safe (unsigned subtraction)
  if (valveDurationMs > 0 && (millis() - valveOpenedAt) >= valveDurationMs) {
    closeValve("Timer elapsed");
    return;
  }

  // Secondary watchdog: NTP epoch-based (independent clock source)
  if (valveCloseEpoch > 0) {
    time_t now = time(nullptr);
    if (now > 100000 && now >= valveCloseEpoch) {
      closeValve("NTP watchdog");
      return;
    }
  }

  // Hard safety ceiling: if valve has been open longer than MAX allowed,
  // close it regardless. Catches bugs, stuck state, millis() weirdness.
  unsigned long maxMs = (unsigned long)MAX_VALVE_MINUTES * 60000UL;
  if ((millis() - valveOpenedAt) >= maxMs) {
    closeValve("Safety ceiling");
    return;
  }
}

void checkWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  unsigned long now = millis();
  if ((now - lastWifiCheck) < WIFI_RECONNECT_INTERVAL) return;
  lastWifiCheck = now;

  Serial.println("[WIFI] Disconnected, reconnecting...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  // Non-blocking: we'll check again next interval.
  // Valve keeps running on its timer regardless of WiFi state.
}

void checkNtpResync() {
  if (WiFi.status() != WL_CONNECTED) return;
  unsigned long now = millis();
  if ((now - lastNtpSync) < NTP_RESYNC_INTERVAL) return;
  lastNtpSync = now;
  configTime(UTC_OFFSET, DST_OFFSET, NTP_SERVER_1, NTP_SERVER_2);
  Serial.println("[NTP] Periodic resync");
}

// ======================== SETUP & LOOP =========================

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\n=============================");
  Serial.println("  Garden Watering System");
  Serial.println("=============================");

  // SAFETY FIRST: ensure valve is closed before anything else
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, HIGH);  // Start with relay OFF = valve closed

  // Sensor pins: mux select lines
  pinMode(MUX_S0_PIN, OUTPUT);
  pinMode(MUX_S1_PIN, OUTPUT);
  pinMode(MUX_S2_PIN, OUTPUT);
  // DHT22 pin initialized on each read (switches INPUT/OUTPUT)
  // MUX_SIG_PIN (GPIO32) is analog input by default
  Serial.println("[SENSOR] DHT22 on GPIO27, 8x soil via mux on GPIO32");

  // Load saved schedule from flash
  loadSettings();

  // WiFi
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("[WIFI] Connecting");

  // Wait up to 15 seconds for initial connection
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - wifiStart) < 15000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WIFI] Connected! IP: %s  RSSI: %d dBm\n",
      WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("\n[WIFI] Initial connection failed, will retry in loop");
  }

  // NTP (two servers for redundancy)
  configTime(UTC_OFFSET, DST_OFFSET, NTP_SERVER_1, NTP_SERVER_2);
  lastNtpSync = millis();
  Serial.println("[NTP] Sync started (UTC+3 Saudi Arabia)");

  // Web server routes
  server.on("/",             HTTP_GET, handleRoot);
  server.on("/api/status",   HTTP_GET, handleStatus);
  server.on("/api/open",     HTTP_GET, handleOpen);
  server.on("/api/close",    HTTP_GET, handleClose);
  server.on("/api/schedule", HTTP_GET, handleSchedule);
  server.on("/api/sensors",  HTTP_GET, handleSensors);
  server.on("/audio.mp3",    HTTP_GET, [](){
    server.sendHeader("Cache-Control", "public, max-age=86400");
    server.send_P(200, "audio/mpeg", (const char*)AUDIO_DATA, AUDIO_LEN);
  });
  server.begin();
  Serial.printf("[WEB] Server started on port %d\n", WEB_PORT);
}

void loop() {
  server.handleClient();
  checkAutoClose();
  checkSchedule();
  checkWiFi();
  checkNtpResync();
  readSensors();
  delay(50); // Yield to RTOS, fast enough for responsive UI
}
