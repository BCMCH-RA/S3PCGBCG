/*
  XIAO ESP32S3 — BCG (MPU6050) + PCG (electret mic via MAX4466) streamer
  ------------------------------------------------------------------------
  Streams over WiFi instead of BLE — this removes essentially every
  bandwidth ceiling we hit with the nRF52840/BLE version. No compression
  needed: IMU goes out as plain float32, audio as raw 16-bit PCM.

  Board:      Seeed XIAO ESP32S3 (or ESP32S3 Sense — camera/PDM mic unused here)
  Tools menu: XIAO_ESP32S3, USB CDC On Boot: Enabled

  Wiring:
    MPU6050  SDA -> D4 (SDA)     SCL -> D5 (SCL)     VCC -> 3V3   GND -> GND
    MAX4466  OUT -> D3           VCC -> 3V3          GND -> GND
    (D3 = GPIO4, which is on ADC1 — safe to read while WiFi is active.
     ADC2 pins conflict with WiFi on the ESP32 family; ADC1 does not.)

  Required libraries (Library Manager):
    - WebSockets (by Markus Sattler / Links2004) — provides WebSocketsServer.h
    - WiFi, WebServer, LittleFS, Wire — bundled with the ESP32 board package

  ---------------------------------------------------------------
  SETUP STEP YOU CANNOT SKIP: this sketch serves index.html from the
  board's onboard flash filesystem (LittleFS), it does not embed the page
  in the sketch itself. Before uploading the sketch:
    1. Create a folder named "data" next to this .ino file.
    2. Put index.html inside that "data" folder.
    3. Install the LittleFS upload tool for your IDE:
         Arduino IDE 2.x -> "arduino-littlefs-upload" plugin
         Arduino IDE 1.x -> "ESP32 Sketch Data Upload" tool
    4. Run that upload tool (Tools menu) BEFORE or separately from the
       normal sketch upload — it flashes index.html to the filesystem.
  If you skip this, the board will connect fine but the web page won't load.
  ---------------------------------------------------------------

  On boot this creates its own WiFi access point (no router needed):
    SSID: XIAO-BioSense   Password: biosense123
  Connect your phone/laptop to it, then browse to http://192.168.4.1
*/

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include "esp_timer.h"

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
  // raw[6..7] = temperature, unused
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
    imuPacket[0] = 0x01;          // message type: IMU batch
    imuPacket[1] = IMU_BATCH;     // sample count
    webSocket.broadcastBIN(imuPacket, IMU_PACKET_BYTES);
    imuBatchCount = 0;
    return true;
  }
  return false;
}

// ---------------- Audio (electret mic via MAX4466 on D3) ----------------
#define MIC_PIN          D3
#define AUDIO_SAMPLE_RATE 8000     // Hz. Plenty for heart sounds (20-150Hz);
                                   // raise it later if you want fuller voice-band audio.
#define AUDIO_CHUNK_SAMPLES 512    // samples per WS packet (~15.6 packets/sec)
#define AUDIO_RING_SIZE   8192

volatile int16_t audioRing[AUDIO_RING_SIZE];
volatile uint32_t audioWriteIdx = 0;
uint32_t audioReadIdx = 0;

esp_timer_handle_t audioTimer;

// DC-blocking one-pole highpass, same technique as the nRF52840 version —
// electret + op-amp circuits like the MAX4466 usually carry some slow bias
// drift; removing it before it ever reaches the ring buffer keeps the
// waveform centered and avoids wasting dynamic range.
static float dcPrevX = 0.0f, dcPrevY = 0.0f;
const float DC_R = 0.995f;

void audioTimerCallback(void* arg) {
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

uint8_t audioPacket[2 + AUDIO_CHUNK_SAMPLES * 2];

bool trySendAudio() {
  uint32_t available = (audioWriteIdx + AUDIO_RING_SIZE - audioReadIdx) % AUDIO_RING_SIZE;
  if (available < AUDIO_CHUNK_SAMPLES) return false;

  audioPacket[0] = 0x02;  // message type: audio chunk
  audioPacket[1] = 0x00;  // reserved
  for (int i = 0; i < AUDIO_CHUNK_SAMPLES; i++) {
    int16_t s = audioRing[audioReadIdx];
    audioReadIdx = (audioReadIdx + 1) % AUDIO_RING_SIZE;
    audioPacket[2 + i * 2]     = (uint8_t)(s & 0xFF);
    audioPacket[2 + i * 2 + 1] = (uint8_t)((s >> 8) & 0xFF);
  }
  webSocket.broadcastBIN(audioPacket, sizeof(audioPacket));
  return true;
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

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed — did you upload the data folder?");
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP started. Browse to http://");
  Serial.println(WiFi.softAPIP());

  server.serveStatic("/", LittleFS, "/index.html");
  server.begin();

  webSocket.begin();
  webSocket.onEvent(webSocketEvent);

  const esp_timer_create_args_t timerArgs = {
    .callback = &audioTimerCallback,
    .name = "audio_sample"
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
    Serial.print("heap: "); Serial.println(ESP.getFreeHeap());
    imuSampleCount = 0; imuPacketCount = 0; audioPacketCount = 0;
    lastStatsMs += 1000;
  }
}
