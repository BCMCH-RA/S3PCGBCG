/*
  XIAO ESP32S3 — BCG (MPU6050) + PCG (electret mic via MAX4466) streamer
  ------------------------------------------------------------------------
  v2: fixes an intermittent-freeze bug and adds proper DSP + BCG/PCG fusion
  (see index.html for the filtering/fusion logic — this file is the same
  page embedded via PROGMEM so the sketch is fully self-contained).

  ROOT CAUSE OF THE FREEZE (for the record): analogRead() was being called
  directly inside the esp_timer callback. That callback runs in a
  high-priority dedicated task, not truly "free" CPU time — if analogRead()
  ever took longer than the 125us (8kHz) budget, which it can, it would
  eat into time other tasks (WiFi, the watchdog-feeding idle task) needed,
  and repeated overruns are a classic recipe for the ESP32 task watchdog
  tripping, which looks like a freeze/hang from the outside.

  FIX: the timer now does the absolute minimum — it just signals a
  semaphore. The actual analogRead() + filtering happens in a normal
  FreeRTOS task pinned to core 0, completely decoupled from the timer's
  precision and from WiFi/loop() on core 1. A dropped sample here and
  there under load is fine; a frozen board is not.

  Board:      Seeed XIAO ESP32S3
  Tools menu: XIAO_ESP32S3, USB CDC On Boot: Enabled

  Wiring:
    MPU6050  SDA -> D4 (SDA)     SCL -> D5 (SCL)     VCC -> 3V3   GND -> GND
    MAX4466  OUT -> D3           VCC -> 3V3          GND -> GND
    (D3 = GPIO4, on ADC1 — safe to read while WiFi is active; ADC2 pins
     conflict with WiFi on the whole ESP32 family, ADC1 does not)

  Required library (Library Manager): WebSockets (Markus Sattler / Links2004)

  On boot this creates its own WiFi access point (no router needed):
    SSID: XIAO-BioSense   Password: biosense123
  Connect your phone/laptop to it, then browse to http://192.168.4.1
*/

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include "esp_timer.h"
#include "freertos/semphr.h"

// ---------------- WiFi AP ----------------
const char* AP_SSID = "XIAO-BioSense";
const char* AP_PASS = "biosense123";   // must be >=8 chars for WPA2

WebServer server(80);
WebSocketsServer webSocket(81);

// ---------------- MPU6050 (direct register access, one burst read) ----------------
#define MPU_ADDR          0x68
#define REG_PWR_MGMT_1    0x6B
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_ACCEL_CONFIG  0x1C
#define REG_ACCEL_XOUT_H  0x3B

#define ACCEL_SENS 16384.0f   // LSB/g   at +-2g  (default range)
#define GYRO_SENS  131.0f     // LSB/dps at +-250dps (default range)

#define IMU_INTERVAL_MS 5     // 200 Hz sampling
#define IMU_BATCH       10    // samples per WS packet -> 20 packets/sec
#define IMU_SAMPLE_BYTES 28   // 4 (uint32 ts) + 6 x float32
#define IMU_PACKET_BYTES (2 + IMU_BATCH * IMU_SAMPLE_BYTES)

uint8_t imuPacket[IMU_PACKET_BYTES];
uint8_t imuBatchCount = 0;
uint32_t lastIMUms = 0;

// ---------------- Audio (electret mic via MAX4466 on D3) ----------------
#define MIC_PIN D3
#define AUDIO_SAMPLE_RATE   8000   // Hz. Plenty for heart sounds (20-150Hz)
#define AUDIO_CHUNK_SAMPLES 160    // 8000/160 = 50 packets/sec
#define AUDIO_RING_SIZE     4096   // 512ms of buffer — enough slack to absorb
                                    // brief scheduling hiccups without dropping audio

volatile int16_t audioRing[AUDIO_RING_SIZE];
volatile uint32_t audioWriteIdx = 0;
uint32_t audioReadIdx = 0;

esp_timer_handle_t audioTimer;
SemaphoreHandle_t audioSemaphore;
TaskHandle_t audioTaskHandle;

// DC-blocking one-pole highpass — electret + op-amp circuits like the
// MAX4466 usually carry some slow bias drift; removing it before it
// reaches the ring buffer keeps the waveform centered.
static float dcPrevX = 0.0f, dcPrevY = 0.0f;
const float DC_R = 0.995f;

// This callback is intentionally trivial — see the freeze explanation
// above. It runs in the esp_timer task, not a true ISR, so a plain
// xSemaphoreGive() (not the FromISR variant) is correct here.
void audioTimerCallback(void* arg) {
  xSemaphoreGive(audioSemaphore);
}

// All the actual work (ADC read + filtering + ring buffer write) happens
// here, in a normal task pinned to core 0 — isolated from WiFi/loop() on
// core 1, and from the timer's own precision requirements.
void audioTask(void *param) {
  for (;;) {
    if (xSemaphoreTake(audioSemaphore, portMAX_DELAY) == pdTRUE) {
      int raw = analogRead(MIC_PIN);              // 0-4095, 12-bit
      float x = (float)(raw - 2048) * 16.0f;       // center + scale toward int16 range
      float y = x - dcPrevX + DC_R * dcPrevY;
      dcPrevX = x;
      dcPrevY = y;
      if (y > 32767.0f) y = 32767.0f;
      else if (y < -32768.0f) y = -32768.0f;

      audioRing[audioWriteIdx] = (int16_t)y;
      audioWriteIdx = (audioWriteIdx + 1) % AUDIO_RING_SIZE;
    }
  }
}

uint8_t audioPacket[2 + AUDIO_CHUNK_SAMPLES * 2];

bool trySendAudio() {
  uint32_t available = (audioWriteIdx + AUDIO_RING_SIZE - audioReadIdx) % AUDIO_RING_SIZE;
  if (available < AUDIO_CHUNK_SAMPLES) return false;

  if (webSocket.connectedClients() == 0) {
    // Nobody listening — drop the buffer instead of ever falling behind
    audioReadIdx = (audioReadIdx + available - (available % AUDIO_CHUNK_SAMPLES)) % AUDIO_RING_SIZE;
    return false;
  }

  audioPacket[0] = 0x02;
  audioPacket[1] = 0x00;
  for (int i = 0; i < AUDIO_CHUNK_SAMPLES; i++) {
    int16_t s = audioRing[audioReadIdx];
    audioReadIdx = (audioReadIdx + 1) % AUDIO_RING_SIZE;
    audioPacket[2 + i * 2]     = (uint8_t)(s & 0xFF);
    audioPacket[2 + i * 2 + 1] = (uint8_t)((s >> 8) & 0xFF);
  }
  webSocket.broadcastBIN(audioPacket, sizeof(audioPacket));
  return true;
}

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadBurst(uint8_t *buf) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  Wire.requestFrom((int)MPU_ADDR, 14);
  for (int i = 0; i < 14; i++) {
    if (!Wire.available()) return false;
    buf[i] = Wire.read();
  }
  return true;
}

bool sampleIMU() {
  uint8_t raw[14];
  if (!mpuReadBurst(raw)) return false;

  int16_t rawAX = (int16_t)((raw[0] << 8)  | raw[1]);
  int16_t rawAY = (int16_t)((raw[2] << 8)  | raw[3]);
  int16_t rawAZ = (int16_t)((raw[4] << 8)  | raw[5]);
  int16_t rawGX = (int16_t)((raw[8] << 8)  | raw[9]);
  int16_t rawGY = (int16_t)((raw[10] << 8) | raw[11]);
  int16_t rawGZ = (int16_t)((raw[12] << 8) | raw[13]);

  float vals[6] = {
    rawAX / ACCEL_SENS, rawAY / ACCEL_SENS, rawAZ / ACCEL_SENS,
    rawGX / GYRO_SENS,  rawGY / GYRO_SENS,  rawGZ / GYRO_SENS
  };

  uint32_t t = millis();
  uint8_t *dst = imuPacket + 2 + (imuBatchCount * IMU_SAMPLE_BYTES);
  memcpy(dst, &t, 4);
  memcpy(dst + 4, vals, 24);
  imuBatchCount++;

  if (imuBatchCount >= IMU_BATCH) {
    if (webSocket.connectedClients() > 0) {
      imuPacket[0] = 0x01;
      imuPacket[1] = IMU_BATCH;
      webSocket.broadcastBIN(imuPacket, IMU_PACKET_BYTES);
    }
    imuBatchCount = 0;
    return true;
  }
  return false;
}

// ---------------- Diagnostics ----------------
uint32_t imuSampleCount = 0, imuPacketCount = 0, audioPacketCount = 0, lastStatsMs = 0;

void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    Serial.printf("WS client #%u connected\n", num);
  } else if (type == WStype_DISCONNECTED) {
    Serial.printf("WS client #%u disconnected\n", num);
  }
}

// ---------------- HTML (embedded — same content as index.html) ----------------
const char index_html[] PROGMEM = R"HTMLDELIM(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>XIAO BioSense</title>
<style>
  :root{
    --bg: #10141a; --panel: #171c24; --panel-2: #1d232d; --border: #2a3140;
    --text: #dfe6ec; --text-muted: #7c8898;
    --signal: #49d6c0; --rec: #e8593f; --rec-dim: #5a2b21; --amber: #e8ac3f;
    --mono: ui-monospace, "SFMono-Regular", Menlo, Consolas, monospace;
    --sans: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
  }
  *{box-sizing:border-box;}
  html,body{margin:0;padding:0;background:var(--bg);color:var(--text);font-family:var(--sans);}
  body{padding:16px; max-width:920px; margin:0 auto;}
  header{display:flex; align-items:center; justify-content:space-between; gap:12px; margin-bottom:16px; flex-wrap:wrap;}
  .title{font-family:var(--mono); font-size:15px;} .title span{color:var(--text-muted);}
  .status{display:flex; align-items:center; gap:8px; font-family:var(--mono); font-size:12px; color:var(--text-muted);}
  .led{width:9px; height:9px; border-radius:50%; background:var(--rec-dim); transition:all .15s;}
  .led.on{background:var(--signal); box-shadow:0 0 6px var(--signal);}
  .led.rec.on{background:var(--rec); box-shadow:0 0 6px var(--rec); animation:blink 1s steps(2) infinite;}
  @keyframes blink{50%{opacity:.35;}}
  .controls{display:flex; flex-wrap:wrap; gap:8px; margin-bottom:16px;}
  button{font-family:var(--sans); font-size:13px; font-weight:500; background:var(--panel-2); color:var(--text); border:1px solid var(--border); padding:9px 14px; border-radius:6px; cursor:pointer;}
  button:hover:not(:disabled){border-color:var(--signal);}
  button:disabled{opacity:.35; cursor:not-allowed;}
  button.primary{background:var(--signal); color:#0a1512; border-color:var(--signal);}
  .grid{display:grid; grid-template-columns:1fr 1fr; gap:12px;}
  @media (max-width:720px){ .grid{grid-template-columns:1fr;} }
  .panel{background:var(--panel); border:1px solid var(--border); border-radius:8px; padding:14px; margin-top:12px;}
  .panel h2{margin:0 0 10px 0; font-size:12px; font-weight:600; letter-spacing:.08em; text-transform:uppercase; color:var(--text-muted);}
  canvas{width:100%; display:block; background:var(--panel-2); border-radius:4px;}
  .meter-row{display:flex; align-items:center; gap:10px; margin-top:10px;}
  .meter-track{flex:1; height:10px; background:var(--panel-2); border-radius:5px; overflow:hidden; border:1px solid var(--border);}
  .meter-fill{height:100%; width:0%; background:var(--signal); transition:width .05s linear;}
  .readouts{display:grid; grid-template-columns:repeat(3,1fr); gap:8px; margin-top:10px; font-family:var(--mono); font-size:12px;}
  .readout{background:var(--panel-2); border:1px solid var(--border); border-radius:5px; padding:6px 8px;}
  .readout .k{color:var(--text-muted); font-size:10px; text-transform:uppercase;}
  .readout .v{font-size:14px; margin-top:2px;}
  .footnote{font-family:var(--mono); font-size:11px; color:var(--text-muted); margin-top:16px; line-height:1.6;}
  .rec-time{font-family:var(--mono); font-size:12px; color:var(--text-muted); margin-left:4px;}
  .bignum{font-family:var(--mono); font-size:32px; color:var(--rec);}
</style>
</head>
<body>

<header>
  <div class="title">XIAO BIOSENSE <span>/ BCG + PCG</span></div>
  <div class="status">
    <span class="led" id="wsLed"></span> LINK
    <span class="led rec" id="recLed"></span> REC
    <span id="statusText">disconnected</span>
  </div>
</header>

<div class="controls">
  <button class="primary" id="connectBtn">Connect</button>
  <button id="startBtn" disabled>Start recording</button>
  <button id="stopBtn" disabled>End recording</button>
  <button id="refreshBtn" disabled>Refresh data</button>
  <button id="csvBtn" disabled>Download .csv</button>
  <button id="audioBtn" disabled>Download audio</button>
  <span class="rec-time" id="recTime"></span>
</div>

<div class="grid">
  <div class="panel" style="margin-top:0;">
    <h2>Audio · electret mic (8 kHz, raw PCM)</h2>
    <canvas id="audioCanvas" height="80"></canvas>
    <div class="meter-row">
      <span style="font-family:var(--mono); font-size:11px; color:var(--text-muted);">level</span>
      <div class="meter-track"><div class="meter-fill" id="levelFill"></div></div>
    </div>
  </div>

  <div class="panel" style="margin-top:0;">
    <h2>IMU · accel + gyro (200 Hz)</h2>
    <canvas id="accelCanvas" height="60"></canvas>
    <canvas id="gyroCanvas" height="60" style="margin-top:8px;"></canvas>
    <div class="readouts">
      <div class="readout"><div class="k">ax (g)</div><div class="v" id="ax">--</div></div>
      <div class="readout"><div class="k">ay (g)</div><div class="v" id="ay">--</div></div>
      <div class="readout"><div class="k">az (g)</div><div class="v" id="az">--</div></div>
      <div class="readout"><div class="k">gx (dps)</div><div class="v" id="gx">--</div></div>
      <div class="readout"><div class="k">gy (dps)</div><div class="v" id="gy">--</div></div>
      <div class="readout"><div class="k">gz (dps)</div><div class="v" id="gz">--</div></div>
    </div>
  </div>
</div>

<div class="panel">
  <h2>BCG heart rate (from accelerometer)</h2>
  <div style="display:flex; align-items:baseline; gap:8px; margin-bottom:4px;">
    <span class="bignum" id="bcgBpm">--</span>
    <span style="font-family:var(--mono); font-size:12px; color:var(--text-muted);">BPM (autocorrelation)</span>
  </div>
  <div style="font-family:var(--mono); font-size:11px; color:var(--text-muted); margin-bottom:8px;">
    instantaneous: <span id="bcgInstant">--</span> BPM &nbsp;·&nbsp; confidence: <span id="bcgQuality">--</span> &nbsp;·&nbsp; <span id="motionFlag">still</span>
  </div>
  <canvas id="bcgCanvas" height="70"></canvas>
  <div class="footnote">
    The headline number is a periodicity (autocorrelation) estimate, not beat-by-beat counting — real accelerometer
    data has motion-artifact spikes far larger than the actual heartbeat signal, which makes simple threshold
    counting unreliable on its own. Beat detection also pauses automatically ("MOVING") when the gyroscope
    shows the sensor itself is being handled or repositioned.
  </div>
</div>

<div class="panel">
  <h2>PCG (from mic, via acoustic coupling)</h2>
  <div style="display:flex; align-items:baseline; gap:8px; margin-bottom:4px;">
    <span class="bignum" id="pcgBpm" style="color:var(--amber);">--</span>
    <span style="font-family:var(--mono); font-size:12px; color:var(--text-muted);">events/min</span>
  </div>
  <div style="font-family:var(--mono); font-size:11px; color:var(--text-muted); margin-bottom:8px;">
    signal quality: <span id="pcgQuality">--</span>
  </div>
  <canvas id="pcgCanvas" height="70"></canvas>
  <div class="footnote">
    Shows "--" whenever measured signal quality is too low to trust — a noisy mic channel can otherwise look
    confident while detecting nothing real. A real cardiac cycle has two sounds (S1, S2), so a working signal
    often reads roughly 2x the BCG rate. Sensitive to seal quality and placement — if quality stays low, check
    the acoustic coupling seal first.
  </div>
</div>

<div class="panel">
  <h2>Fusion · BCG-gated PCG confirmation</h2>
  <div class="readouts" style="grid-template-columns:repeat(2,1fr);">
    <div class="readout"><div class="k">Fused BPM</div><div class="v" id="fusedBpm" style="font-size:20px;">--</div></div>
    <div class="readout"><div class="k">Systole (ms)</div><div class="v" id="systoleMs" style="font-size:20px;">--</div></div>
  </div>
  <div class="footnote">
    Only counts a PCG peak as a real heartbeat if it lands within 200ms of a BCG-detected beat, and only shows a
    number at all when PCG signal quality clears a minimum bar — otherwise reads "no signal" rather than a
    number built on noise.
  </div>
</div>

<div class="footnote">
  Connects over your local WiFi — this page is served by the board itself, so it works in any browser (not Web-Bluetooth-restricted). If "Connect" fails, make sure you're joined to the <b>XIAO-BioSense</b> WiFi network first.
</div>

<script>
// ---------------- DOM ----------------
const $ = id => document.getElementById(id);
const connectBtn = $('connectBtn'), startBtn = $('startBtn'), stopBtn = $('stopBtn'),
      refreshBtn = $('refreshBtn'), csvBtn = $('csvBtn'), audioBtn = $('audioBtn');
const wsLed = $('wsLed'), recLed = $('recLed'), statusText = $('statusText'), recTimeEl = $('recTime');
const levelFill = $('levelFill');
const audioCanvas = $('audioCanvas'), accelCanvas = $('accelCanvas'), gyroCanvas = $('gyroCanvas'),
      bcgCanvas = $('bcgCanvas'), pcgCanvas = $('pcgCanvas');

const AUDIO_SAMPLE_RATE = 8000;
const HIST_LEN = 150;

// ---------------- State ----------------
let ws = null;
let audioCtx = null, nextStartTime = 0;
let isRecording = false, recordStartMs = 0, recTimer = null;
let recordedPCM = [];
let recordedIMU = [];
let csvUrl = null, wavUrl = null;

const audioHistory = new Array(240).fill(0);
const accelHistory = { ax: [], ay: [], az: [] };
const gyroHistory   = { gx: [], gy: [], gz: [] };

// ---- Biquad bandpass filter (RBJ cookbook formula) — replaces the old
// one-pole cascade with a proper 2nd-order filter: steeper rolloff means
// cleaner isolation of the heartbeat band from everything around it. ----
class Biquad {
  constructor(b0,b1,b2,a1,a2){ this.b0=b0;this.b1=b1;this.b2=b2;this.a1=a1;this.a2=a2; this.x1=0;this.x2=0;this.y1=0;this.y2=0; }
  process(x){
    const y = this.b0*x + this.b1*this.x1 + this.b2*this.x2 - this.a1*this.y1 - this.a2*this.y2;
    this.x2=this.x1; this.x1=x; this.y2=this.y1; this.y1=y;
    return y;
  }
}
function makeBandpass(f0, fs, Q){
  const w0 = 2*Math.PI*f0/fs;
  const alpha = Math.sin(w0)/(2*Q);
  const b0=alpha, b1=0, b2=-alpha;
  const a0=1+alpha, a1=-2*Math.cos(w0), a2=1-alpha;
  return new Biquad(b0/a0, b1/a0, b2/a0, a1/a0, a2/a0);
}

// ---- Shannon-energy envelope: -x^2*log(x^2), a standard PCG technique
// that compresses dynamic range and suppresses loud transient noise
// better than simple rectify+smooth. Approximated here in streaming form
// against a running RMS estimate (proper PCG papers window this; we
// smooth it instead, which is the streaming equivalent). ----
function makeEnvelopeTracker(envBeta, rmsBeta){
  return {
    rms: 1e-6, env: 0, baseline: 0,
    update(x){
      this.rms += rmsBeta * (x*x - this.rms);
      const xn = x / (Math.sqrt(this.rms) + 1e-6);
      const xn2 = Math.min(Math.max(xn*xn, 1e-6), 1);
      const se = -xn2 * Math.log(xn2);
      this.env += envBeta * (se - this.env);
      this.baseline += 0.0008 * (this.env - this.baseline);
      return this.env;
    }
  };
}

// ---- Autocorrelation rate confirmation: independent of peak-by-peak
// detection, and much more robust to noise/missed beats. Runs periodically
// over a rolling window of the (decimated) envelope signal. Returns both
// the estimated BPM and a normalized correlation strength (0-1ish) so
// callers can tell a real periodic signal from noise that happened to
// have SOME weakly-preferred lag. ----
function estimateRateFromAutocorr(hist, rateHz, minBpm, maxBpm){
  const n = hist.length;
  if (n < 30) return null;
  const mean = hist.reduce((a,b)=>a+b,0) / n;
  const c = hist.map(v => v - mean);
  const zeroLagEnergy = c.reduce((a,v)=>a+v*v, 0) || 1e-9;
  const minLag = Math.max(1, Math.floor(rateHz * 60 / maxBpm));
  const maxLag = Math.min(n - 1, Math.ceil(rateHz * 60 / minBpm));
  let bestLag = -1, bestCorr = -Infinity;
  for (let lag = minLag; lag <= maxLag; lag++) {
    let sum = 0;
    for (let i = 0; i < n - lag; i++) sum += c[i] * c[i + lag];
    if (sum > bestCorr) { bestCorr = sum; bestLag = lag; }
  }
  if (bestLag <= 0) return null;
  return { bpm: 60 * rateHz / bestLag, strength: Math.max(0, bestCorr / zeroLagEnergy) };
}

// ---- Robust rolling median + MAD (median absolute deviation) threshold.
// Real BCG data has occasional huge motion-artifact spikes (measured up
// to 1000x+ the typical envelope level on real recordings) that blow out
// a simple mean/EMA-based baseline. Median+MAD ignores outliers by
// construction, which a mean-based threshold cannot. ----
function makeRobustThreshold(bufferSize){
  return {
    buf: [], size: bufferSize, median: 0, mad: 1e-6,
    push(v){
      this.buf.push(v);
      if (this.buf.length > this.size) this.buf.shift();
      if (this.buf.length >= 20 && this.buf.length % 10 === 0) {
        const sorted = [...this.buf].sort((a,b)=>a-b);
        this.median = sorted[Math.floor(sorted.length/2)];
        const absDev = sorted.map(x => Math.abs(x - this.median)).sort((a,b)=>a-b);
        this.mad = Math.max(absDev[Math.floor(absDev.length/2)], 1e-6);
      }
    }
  };
}

const bcgFilter = makeBandpass(8, 200, 1.0);      // ~4-12Hz BCG band @ 200Hz IMU rate
const pcgFilter = makeBandpass(60, 8000, 0.6);    // ~25-150Hz heart-sound band @ 8kHz audio rate
const bcgEnv = makeEnvelopeTracker(0.05, 0.01);
const pcgEnv = makeEnvelopeTracker(0.01, 0.002);
const bcgThresh = makeRobustThreshold(400);   // ~2s of envelope samples @ 200Hz
const pcgThresh = makeRobustThreshold(400);

// Real recordings show huge motion-artifact spikes in the accel envelope
// (measured up to 1000x+ typical level) when the sensor is touched or
// repositioned. Gyro magnitude is a clean "are we actually moving" signal
// that accel alone can't give you — gating beat detection on it is a
// direct, simple use of accel+gyro fusion.
const MOTION_GYRO_THRESHOLD_DPS = 15;

const BEAT_REFRACTORY_MS = 350, BEAT_THRESHOLD_MAD_K = 4;
const PCG_REFRACTORY_MS = 180, PCG_THRESHOLD_MAD_K = 4;
let lastBcgBeatMs = 0, bcgBpmHistory = [];
let lastPcgBeatMs = 0, pcgRateHistory = [];
const bcgHistory = new Array(300).fill(0);
const pcgHistory = new Array(300).fill(0);
let pcgSignalQuality = 0;  // 0-1ish, from autocorrelation strength

// Decimated envelope buffers for autocorrelation (both settle to ~50Hz)
const bcgEnvHistory = [];   // 200Hz / 4  = 50Hz
const pcgEnvHistory = [];   // 8000Hz / 160 = 50Hz
let bcgDecimateCounter = 0, pcgDecimateCounter = 0;

// ---- Fusion: BCG beats gate which PCG peaks count as "real" heart
// sounds. A PCG peak arriving 0-200ms after a BCG beat is confirmed as
// S1 (the mechanical event and the sound should be nearly coincident);
// the next PCG peak 120-400ms after that is S2, giving a systole
// duration as a bonus clinically-meaningful number for free. ----
let recentBcgBeats = [];
let awaitingS2 = false, lastS1Ms = 0;
let fusedBeatTimes = [];

function checkFusion(pcgPeakMs){
  recentBcgBeats = recentBcgBeats.filter(t => pcgPeakMs - t < 3000);
  if (!awaitingS2) {
    const match = recentBcgBeats.find(t => pcgPeakMs - t >= 0 && pcgPeakMs - t < 200);
    if (match) {
      lastS1Ms = pcgPeakMs;
      awaitingS2 = true;
      fusedBeatTimes.push(pcgPeakMs);
      if (fusedBeatTimes.length > 6) fusedBeatTimes.shift();
      if (fusedBeatTimes.length >= 2) {
        const intervals = [];
        for (let i = 1; i < fusedBeatTimes.length; i++) intervals.push(fusedBeatTimes[i] - fusedBeatTimes[i-1]);
        const avg = intervals.reduce((a,b)=>a+b,0) / intervals.length;
        $('fusedBpm').textContent = (60000/avg).toFixed(0);
      }
    }
  } else {
    const sinceS1 = pcgPeakMs - lastS1Ms;
    if (sinceS1 > 120 && sinceS1 < 400) {
      $('systoleMs').textContent = sinceS1.toFixed(0);
      awaitingS2 = false;
    } else if (sinceS1 >= 400) {
      awaitingS2 = false;
    }
  }
}

setInterval(() => {
  const bcgResult = estimateRateFromAutocorr(bcgEnvHistory, 50, 40, 180);
  const pcgResult = estimateRateFromAutocorr(pcgEnvHistory, 50, 60, 300);

  // Autocorrelation is the validated, trustworthy BCG number — promote it
  // to the headline readout. The beat-by-beat detector still runs (for
  // the waveform ticks and fusion timing) but noisy real-world accel data
  // makes it a worse standalone estimator than periodicity analysis.
  if (bcgResult) {
    $('bcgBpm').textContent = bcgResult.bpm.toFixed(0);
    $('bcgQuality').textContent = (bcgResult.strength*100).toFixed(0) + '%';
  }

  pcgSignalQuality = pcgResult ? pcgResult.strength : 0;
  $('pcgQuality').textContent = (pcgSignalQuality*100).toFixed(0) + '%';
  const pcgTrustworthy = pcgSignalQuality > 0.15;  // empirical floor — noise rarely clears this
  $('pcgBpm').textContent = (pcgResult && pcgTrustworthy) ? pcgResult.bpm.toFixed(0) : '--';
  if (!pcgTrustworthy) {
    $('fusedBpm').textContent = 'no signal';
    $('systoleMs').textContent = '--';
  }
}, 2000);

function pushHist(arr, v) { arr.push(v); if (arr.length > HIST_LEN) arr.shift(); }

// ---------------- Connect ----------------
connectBtn.addEventListener('click', async () => {
  try {
    statusText.textContent = 'connecting…';
    ws = new WebSocket(`ws://${location.hostname}:81/`);
    ws.binaryType = 'arraybuffer';

    ws.onopen = async () => {
      if (!audioCtx) audioCtx = new (window.AudioContext || window.webkitAudioContext)({ sampleRate: 48000 });
      if (audioCtx.state === 'suspended') await audioCtx.resume();
      nextStartTime = audioCtx.currentTime;
      wsLed.classList.add('on');
      statusText.textContent = 'connected';
      startBtn.disabled = false;
      refreshBtn.disabled = false;
      connectBtn.textContent = 'Reconnect';
    };
    ws.onclose = () => {
      wsLed.classList.remove('on');
      statusText.textContent = 'disconnected';
      startBtn.disabled = true;
      if (isRecording) stopRecording();
    };
    ws.onerror = () => { statusText.textContent = 'connection error'; };
    ws.onmessage = (event) => {
      const view = new DataView(event.data);
      const type = view.getUint8(0);
      if (type === 0x01) handleIMUPacket(view);
      else if (type === 0x02) handleAudioPacket(view);
    };
  } catch (err) {
    console.error(err);
    statusText.textContent = 'connection failed';
  }
});

// ---------------- IMU ----------------
// Packet: [0x01][count][count x (uint32 ts, float32 ax,ay,az,gx,gy,gz)]
function handleIMUPacket(view) {
  const count = view.getUint8(1);
  let offset = 2;
  let last = null;

  for (let i = 0; i < count; i++) {
    const t = view.getUint32(offset, true);       offset += 4;
    const ax = view.getFloat32(offset, true);      offset += 4;
    const ay = view.getFloat32(offset, true);      offset += 4;
    const az = view.getFloat32(offset, true);      offset += 4;
    const gx = view.getFloat32(offset, true);      offset += 4;
    const gy = view.getFloat32(offset, true);      offset += 4;
    const gz = view.getFloat32(offset, true);      offset += 4;

    pushHist(accelHistory.ax, ax); pushHist(accelHistory.ay, ay); pushHist(accelHistory.az, az);
    pushHist(gyroHistory.gx, gx);  pushHist(gyroHistory.gy, gy);  pushHist(gyroHistory.gz, gz);
    processBCGSample(ax, ay, az, gx, gy, gz, t);
    if (isRecording) recordedIMU.push({ t, ax, ay, az, gx, gy, gz });
    last = { ax, ay, az, gx, gy, gz };
  }

  if (last) {
    $('ax').textContent = last.ax.toFixed(2); $('ay').textContent = last.ay.toFixed(2); $('az').textContent = last.az.toFixed(2);
    $('gx').textContent = last.gx.toFixed(1); $('gy').textContent = last.gy.toFixed(1); $('gz').textContent = last.gz.toFixed(1);
  }
  drawTriChart(accelCanvas, accelHistory, 2);
  drawTriChart(gyroCanvas, gyroHistory, 250);
  drawLineChart(bcgCanvas, bcgHistory, '#e8593f');
}

function processBCGSample(ax, ay, az, gx, gy, gz, tMs) {
  const mag = Math.sqrt(ax*ax + ay*ay + az*az);
  const filtered = bcgFilter.process(mag);
  pushHist(bcgHistory, filtered);

  bcgDecimateCounter++;
  const envVal = bcgEnv.update(filtered);
  if (bcgDecimateCounter % 4 === 0) {
    bcgEnvHistory.push(envVal);
    if (bcgEnvHistory.length > 300) bcgEnvHistory.shift();
  }

  bcgThresh.push(envVal);

  const gyroMag = Math.sqrt(gx*gx + gy*gy + gz*gz);
  const isMoving = gyroMag > MOTION_GYRO_THRESHOLD_DPS;
  $('motionFlag').textContent = isMoving ? 'MOVING — beat detection paused' : 'still';
  if (isMoving) return;   // don't let handling/repositioning masquerade as beats

  const since = tMs - lastBcgBeatMs;
  const threshold = bcgThresh.median + BEAT_THRESHOLD_MAD_K * bcgThresh.mad;
  if (envVal > threshold && since > BEAT_REFRACTORY_MS) {
    if (lastBcgBeatMs > 0) {
      const inst = 60000 / since;
      if (inst > 30 && inst < 220) {
        bcgBpmHistory.push(inst); if (bcgBpmHistory.length > 5) bcgBpmHistory.shift();
        $('bcgInstant').textContent = (bcgBpmHistory.reduce((a,b)=>a+b,0)/bcgBpmHistory.length).toFixed(0);
      }
    }
    lastBcgBeatMs = tMs;
    recentBcgBeats.push(tMs);
  }
}

// ---------------- Audio ----------------
// Packet: [0x02][reserved][int16 PCM samples...]
function handleAudioPacket(view) {
  const numSamples = (view.byteLength - 2) / 2;
  const samples = new Int16Array(numSamples);
  for (let i = 0; i < numSamples; i++) samples[i] = view.getInt16(2 + i * 2, true);

  scheduleAudioPlayback(samples);
  updateAudioVisuals(samples);
  const nowMs = performance.now();
  for (let i = 0; i < numSamples; i++) processPCGSample(samples[i], nowMs);
  drawLineChart(pcgCanvas, pcgHistory, '#e8ac3f');
  if (isRecording) recordedPCM.push(samples);
}

function scheduleAudioPlayback(int16Samples) {
  const float32 = new Float32Array(int16Samples.length);
  for (let i = 0; i < int16Samples.length; i++) float32[i] = int16Samples[i] / 32768;
  const buffer = audioCtx.createBuffer(1, float32.length, AUDIO_SAMPLE_RATE);
  buffer.copyToChannel(float32, 0);
  const src = audioCtx.createBufferSource();
  src.buffer = buffer;
  src.connect(audioCtx.destination);
  const startAt = Math.max(nextStartTime, audioCtx.currentTime);
  src.start(startAt);
  nextStartTime = startAt + buffer.duration;
}

function updateAudioVisuals(int16Samples) {
  let peak = 0;
  for (let i = 0; i < int16Samples.length; i++) peak = Math.max(peak, Math.abs(int16Samples[i]));
  levelFill.style.width = `${Math.min(100, (peak / 32768 * 100)).toFixed(0)}%`;
  const step = Math.max(1, Math.floor(int16Samples.length / 6));
  for (let i = 0; i < int16Samples.length; i += step) { audioHistory.push(int16Samples[i] / 32768); audioHistory.shift(); }
  drawLineChart(audioCanvas, audioHistory, '#49d6c0');
}

function processPCGSample(sample, tMs) {
  const filtered = pcgFilter.process(sample);
  pushHist(pcgHistory, filtered);

  pcgDecimateCounter++;
  const envVal = pcgEnv.update(filtered);
  if (pcgDecimateCounter % 160 === 0) {
    pcgEnvHistory.push(envVal);
    if (pcgEnvHistory.length > 300) pcgEnvHistory.shift();
  }
  pcgThresh.push(envVal);

  const since = tMs - lastPcgBeatMs;
  const threshold = pcgThresh.median + PCG_THRESHOLD_MAD_K * pcgThresh.mad;
  if (envVal > threshold && since > PCG_REFRACTORY_MS) {
    if (lastPcgBeatMs > 0) {
      const inst = 60000 / since;
      if (inst > 30 && inst < 400) {
        pcgRateHistory.push(inst); if (pcgRateHistory.length > 8) pcgRateHistory.shift();
      }
    }
    lastPcgBeatMs = tMs;
    checkFusion(tMs);
  }
}

// ---------------- Drawing ----------------
function drawLineChart(canvas, arr, color) {
  const ctx = canvas.getContext('2d');
  const w = canvas.width = canvas.clientWidth, h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  let maxAbs = 1e-4;
  arr.forEach(v => { if (Math.abs(v) > maxAbs) maxAbs = Math.abs(v); });
  ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.beginPath();
  const step = w / arr.length;
  arr.forEach((v, i) => {
    const x = i * step, y = h / 2 - (v / maxAbs) * (h / 2 - 4);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.stroke();
}

function drawTriChart(canvas, series, scaleMax) {
  const ctx = canvas.getContext('2d');
  const w = canvas.width = canvas.clientWidth, h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  const colors = ['#49d6c0', '#e8ac3f', '#e8593f'];
  Object.keys(series).forEach((key, ki) => {
    const arr = series[key];
    if (arr.length < 2) return;
    ctx.strokeStyle = colors[ki]; ctx.lineWidth = 1.3; ctx.beginPath();
    const step = w / HIST_LEN, offset = HIST_LEN - arr.length;
    arr.forEach((v, i) => {
      const x = (offset + i) * step, y = h / 2 - (v / scaleMax) * (h / 2 - 4);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  });
}

// ---------------- Recording ----------------
startBtn.addEventListener('click', () => {
  recordedPCM = []; recordedIMU = []; isRecording = true; recordStartMs = Date.now();
  recLed.classList.add('on'); startBtn.disabled = true; stopBtn.disabled = false;
  csvBtn.disabled = true; audioBtn.disabled = true;
  recTimer = setInterval(() => {
    const s = Math.floor((Date.now() - recordStartMs) / 1000);
    recTimeEl.textContent = `${String(Math.floor(s/60)).padStart(2,'0')}:${String(s%60).padStart(2,'0')}`;
  }, 250);
});

stopBtn.addEventListener('click', stopRecording);

function stopRecording() {
  if (!isRecording) return;
  isRecording = false; recLed.classList.remove('on'); clearInterval(recTimer);
  startBtn.disabled = false; stopBtn.disabled = true;

  const totalSamples = recordedPCM.reduce((n, c) => n + c.length, 0);
  const merged = new Int16Array(totalSamples);
  let off = 0;
  for (const chunk of recordedPCM) { merged.set(chunk, off); off += chunk.length; }
  const wavBuffer = encodeWAV(merged, AUDIO_SAMPLE_RATE);
  if (wavUrl) URL.revokeObjectURL(wavUrl);
  wavUrl = URL.createObjectURL(new Blob([wavBuffer], { type: 'audio/wav' }));

  let csv = 'timestamp_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps\n';
  for (const r of recordedIMU) csv += `${r.t},${r.ax.toFixed(4)},${r.ay.toFixed(4)},${r.az.toFixed(4)},${r.gx.toFixed(2)},${r.gy.toFixed(2)},${r.gz.toFixed(2)}\n`;
  if (csvUrl) URL.revokeObjectURL(csvUrl);
  csvUrl = URL.createObjectURL(new Blob([csv], { type: 'text/csv' }));

  csvBtn.disabled = recordedIMU.length === 0;
  audioBtn.disabled = totalSamples === 0;
}

function encodeWAV(int16Samples, sampleRate) {
  const numSamples = int16Samples.length;
  const buffer = new ArrayBuffer(44 + numSamples * 2);
  const view = new DataView(buffer);
  const writeStr = (o, s) => { for (let i = 0; i < s.length; i++) view.setUint8(o + i, s.charCodeAt(i)); };
  writeStr(0,'RIFF'); view.setUint32(4, 36 + numSamples*2, true); writeStr(8,'WAVE'); writeStr(12,'fmt ');
  view.setUint32(16,16,true); view.setUint16(20,1,true); view.setUint16(22,1,true);
  view.setUint32(24,sampleRate,true); view.setUint32(28,sampleRate*2,true);
  view.setUint16(32,2,true); view.setUint16(34,16,true); writeStr(36,'data');
  view.setUint32(40, numSamples*2, true);
  let offset = 44;
  for (let i = 0; i < numSamples; i++, offset += 2) view.setInt16(offset, int16Samples[i], true);
  return buffer;
}

// ---------------- Refresh / downloads ----------------
refreshBtn.addEventListener('click', () => {
  audioHistory.fill(0); bcgHistory.fill(0); pcgHistory.fill(0);
  accelHistory.ax = []; accelHistory.ay = []; accelHistory.az = [];
  gyroHistory.gx = []; gyroHistory.gy = []; gyroHistory.gz = [];

  bcgFilter.x1=0; bcgFilter.x2=0; bcgFilter.y1=0; bcgFilter.y2=0;
  pcgFilter.x1=0; pcgFilter.x2=0; pcgFilter.y1=0; pcgFilter.y2=0;
  bcgEnv.rms=1e-6; bcgEnv.env=0; bcgEnv.baseline=0;
  pcgEnv.rms=1e-6; pcgEnv.env=0; pcgEnv.baseline=0;
  bcgThresh.buf=[]; bcgThresh.median=0; bcgThresh.mad=1e-6;
  pcgThresh.buf=[]; pcgThresh.median=0; pcgThresh.mad=1e-6;
  lastBcgBeatMs=0; bcgBpmHistory=[];
  lastPcgBeatMs=0; pcgRateHistory=[];
  bcgEnvHistory.length = 0; pcgEnvHistory.length = 0;
  recentBcgBeats = []; awaitingS2 = false; lastS1Ms = 0; fusedBeatTimes = [];
  pcgSignalQuality = 0;

  drawLineChart(audioCanvas, audioHistory, '#49d6c0');
  drawTriChart(accelCanvas, accelHistory, 2); drawTriChart(gyroCanvas, gyroHistory, 250);
  drawLineChart(bcgCanvas, bcgHistory, '#e8593f'); drawLineChart(pcgCanvas, pcgHistory, '#e8ac3f');
  ['ax','ay','az','gx','gy','gz'].forEach(id => $(id).textContent = '--');
  $('bcgBpm').textContent = '--'; $('bcgInstant').textContent = '--'; $('bcgQuality').textContent = '--';
  $('pcgBpm').textContent = '--'; $('pcgQuality').textContent = '--';
  $('fusedBpm').textContent = '--'; $('systoleMs').textContent = '--';
  $('motionFlag').textContent = 'still';
  levelFill.style.width = '0%';
});

csvBtn.addEventListener('click', () => { if (!csvUrl) return; const a=document.createElement('a'); a.href=csvUrl; a.download='imu_data.csv'; a.click(); });
audioBtn.addEventListener('click', () => { if (!wavUrl) return; const a=document.createElement('a'); a.href=wavUrl; a.download='audio.wav'; a.click(); });
</script>
</body>
</html>
)HTMLDELIM";

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) { delay(10); }

  Wire.begin(D4, D5);
  Wire.setClock(400000);

  mpuWrite(REG_PWR_MGMT_1, 0x00);    // wake up
  mpuWrite(REG_SMPLRT_DIV, 0x00);
  mpuWrite(REG_CONFIG, 0x03);        // DLPF: ~44Hz accel BW, ~42Hz gyro BW
  mpuWrite(REG_GYRO_CONFIG, 0x00);   // +-250 dps
  mpuWrite(REG_ACCEL_CONFIG, 0x00);  // +-2g
  Serial.println("MPU6050 configured");

  pinMode(MIC_PIN, INPUT);
  analogReadResolution(12);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);   // avoid modem-sleep latency spikes on the WS link
  Serial.print("AP started. Browse to http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", index_html);
  });
  server.begin();

  webSocket.begin();
  webSocket.onEvent(webSocketEvent);

  audioSemaphore = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(audioTask, "audioTask", 4096, NULL, 2, &audioTaskHandle, 0);

  const esp_timer_create_args_t timerArgs = {
    .callback = &audioTimerCallback,
    .name = "audio_trigger"
  };
  esp_timer_create(&timerArgs, &audioTimer);
  esp_timer_start_periodic(audioTimer, 1000000 / AUDIO_SAMPLE_RATE);

  lastIMUms = millis();
  lastStatsMs = millis();
  Serial.println("Ready.");
}

void loop() {
  server.handleClient();
  webSocket.loop();

  if (millis() - lastIMUms >= IMU_INTERVAL_MS) {
    lastIMUms += IMU_INTERVAL_MS;
    imuSampleCount++;
    if (sampleIMU()) imuPacketCount++;
  }
  if (trySendAudio()) audioPacketCount++;

  if (millis() - lastStatsMs >= 1000) {
    Serial.print("IMU samples: "); Serial.print(imuSampleCount); Serial.print(" Hz   ");
    Serial.print("IMU pkts: "); Serial.print(imuPacketCount); Serial.print("/s   ");
    Serial.print("Audio pkts: "); Serial.print(audioPacketCount); Serial.print("/s   ");
    Serial.print("clients: "); Serial.print(webSocket.connectedClients());
    Serial.print("   heap: "); Serial.println(ESP.getFreeHeap());
    imuSampleCount = 0; imuPacketCount = 0; audioPacketCount = 0;
    lastStatsMs += 1000;
  }
}
