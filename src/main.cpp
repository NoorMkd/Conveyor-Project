// =============================================================
//  CONVEYOR SMART CONTROL SYSTEM
//  ESP32 — PlatformIO / Arduino Framework
//
//  Hardware:
//    - Motor      : Cantoni 0.55 kW / 3.5A / 1360 rpm
//    - Gearbox    : CHM-40 U  i=20  → output ≈ 68 rpm @ 50 Hz
//    - VFD        : LS iE5 SV004iE5-1C  (Modbus RTU RS-485)
//    - Temp       : MAX6675 + Type-K thermocouple  (SPI)
//    - Current    : SCT-013-000V + ADS1115  (I2C diff A0/A1)
//    - Detection  : E18-D80NK #1 (S1, GPIO33) + #2 (S2, GPIO32)
//    - RS-485     : MAX485 module
//
//  VFD Keypad — set these ONCE manually before flashing:
//    drv (D103) = 3   → RS-485 controls Run/Stop
//    Frq (D104) = 4   → RS-485 controls frequency
//    P79        = 1   → Modbus slave address = 1
//
//  Modbus registers (ModbusMaster subtracts 1 → always pass target+1):
//    h0004 → pass 0x0004 — WRITE frequency setpoint (Hz × 100)
//    h0005 → pass 0x0005 — WRITE run/stop command
//                          2 = RUN
//                          5 = STOP
//
//  MQTT commands (topic: motors/conveyor_1/control):
//    "start"          → RUN at 25 Hz
//    "stop"           → STOP, reset freq to 25 Hz
//    "increase_speed" → +5 Hz (max 50 Hz), only if motor ON
//    "decrease_speed" → -5 Hz (min  0 Hz), only if motor ON
//
//  Safety:
//    - WiFi drop while motor running  → stop motor via Modbus
//    - MQTT drop while motor running  → stop motor via Modbus
//    - increase/decrease while OFF    → do nothing
// =============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ModbusMaster.h>
#include <max6675.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>

// =============================================================
//  CONFIGURATION
// =============================================================
const char* WIFI_SSID       = "Test";
const char* WIFI_PASSWORD   = "******";

const char* MQTT_BROKER     = "******";
const int   MQTT_PORT       = 1883;
const char* MQTT_TOPIC_DATA = "motors/conveyor_1/sensors";
const char* MQTT_TOPIC_CMD  = "motors/conveyor_1/control";
const char* MQTT_CLIENT_ID  = "ESP32_CONVEYOR_01";
const char* CONVEYOR_ID     = "CONVEYOR_01";

// =============================================================
//  VFD — Modbus registers
//  ModbusMaster subtracts 1 internally → pass (real address + 1)
//    h0004 real → pass 0x0005  (frequency)
//    h0005 real → pass 0x0006  (run/stop)
// =============================================================
#define VFD_SLAVE_ADDRESS   1
#define REG_FREQ            0x0004   // targets h0004 — Hz × 100
#define REG_CMD             0x0005   // targets h0005 — 2=RUN  5=STOP
#define REG_RPM             0x0014  // read h0014 for actual RPM 

#define VFD_CMD_RUN         2
#define VFD_CMD_STOP        5


const float DEFAULT_START_FREQ_HZ = 15.0f; ;
const float FREQ_STEP_HZ          = 5.0f;
const float FREQ_MAX_HZ           = 50.0f;
const float FREQ_MIN_HZ           = 0.0f;

// =============================================================
//  RS-485 / MAX485
// =============================================================
#define RS485_DE_RE_PIN   4
#define RS485_RX_PIN     16
#define RS485_TX_PIN     17

// =============================================================
//  SENSOR PINS
// =============================================================
const int SENSOR1_PIN    = 33;
const int SENSOR2_PIN    = 32;
const int DETECTED_LEVEL = HIGH;
#define DEBOUNCE_US  00000UL // 50 ms — ignore detections faster than this
// =============================================================
//  MAX6675 THERMOCOUPLE (SPI)
// =============================================================
const int MAX6675_SCK = 18;
const int MAX6675_CS  = 5;
const int MAX6675_SO  = 19;
MAX6675 thermocouple(MAX6675_SCK, MAX6675_CS, MAX6675_SO);

#define STABLE_COUNT  5
int  recent[STABLE_COUNT];
int  recentIdx    = 0;
int  recentFilled = 0;
int  stableTemp   = 0;
bool hasStable    = false;

// =============================================================
//  ADS1115 CURRENT SENSING (SCT-013-000V, diff A0/A1)
//  SCT-013-000V: 30 A peak → 1 V peak
//  ADS1115 GAIN_TWO: ±2.048 V
// =============================================================
// Adafruit_ADS1115 ads;
// //const float       CURRENT_CAL    = 30.0f * (2.048f / 65536.0f);
// //const float CURRENT_CAL = 30.0f / 32768.0f;  // 30A per 1V, ADS1115 GAIN_TWO: 1LSB = 2.048/32768 V
// bool              adsReady       = false;
// float             latestCurrentA = 0.0f;
// float             adsRawSumSq    = 0.0f;
// int               adsSampleCount = 0;
// unsigned long     adsWindowStart = 0;
// const unsigned long ADS_WINDOW_MS = 200;   // 10 cycles @ 50 Hz

// Adafruit_ADS1115 ads;
// bool    adsReady       = false;
// float   latestCurrentA = 0.0f;

Adafruit_ADS1115 ads;

// ESP32 I2C
#define SDA_PIN 21
#define SCL_PIN 22

// ADS1115 GAIN_TWO = +/- 2.048V
// 1 bit = 0.0625 mV = 0.0000625 V
const float ADS_MULTIPLIER = 0.0000625;

// SCT013-030A/1V
// 1V RMS = 30A RMS
const float SCT_RATIO = 30.0;

// Réglages mesure
const int SAMPLES = 6;
const int SAMPLE_DELAY_MS = 5;

// Filtre affichage
float latestCurrentA = 0.0f;

// =============================================================
//  BELT SPEED
// =============================================================
const float SENSOR_DISTANCE_M = 0.5f;
float latestRpm               = -1.0f;
// =============================================================
//  ITEM COUNTER
// =============================================================
int itemCount = 0;

// =============================================================
//  MOTOR STATE
// =============================================================
bool  motorOn      = false;
float targetFreqHz = DEFAULT_START_FREQ_HZ;

// =============================================================
//  TIMING CONSTANTS
// =============================================================
const unsigned long SERIAL_STATUS_INTERVAL_MS = 1000;
const unsigned long MQTT_STATUS_INTERVAL_MS   = 2000;
const unsigned long TEMP_READ_INTERVAL_MS     = 500;
const unsigned long MQTT_RETRY_INTERVAL_MS    = 3000;
const unsigned long WIFI_RETRY_INTERVAL_MS    = 5000;
const unsigned long MEASUREMENT_TIMEOUT_MS    = 9000;

// =============================================================
//  OBJECTS
// =============================================================
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
ModbusMaster vfd;

// =============================================================
//  PENDING COMMAND
//  Set in MQTT callback, executed in loop() — never call VFD
//  functions directly from the callback.
// =============================================================
enum VfdCmd { CMD_NONE, CMD_START, CMD_STOP, CMD_INC_SPEED, CMD_DEC_SPEED };
volatile VfdCmd pendingCmd = CMD_NONE;

// =============================================================
//  IR SENSOR SHARED STATE
// =============================================================
volatile bool          s1State        = false;
volatile bool          s2State        = false;
volatile bool          s1Changed      = false;
volatile bool          s2Changed      = false;
volatile unsigned long s1DetectMicros = 0;
volatile unsigned long s2DetectMicros = 0;
volatile bool          s1NewDetect    = false;
volatile bool          s2NewDetect    = false;

// =============================================================
//  SEQUENCE TRACKING (belt speed state machine)
// =============================================================
enum SeqState { IDLE, WAIT_S2, WAIT_S1 };
SeqState      seqState        = IDLE;
unsigned long sequenceStartMs = 0;

// =============================================================
//  ISRs — kept minimal, only record timestamp and set flag
// =============================================================
// void IRAM_ATTR isrSensor1() {
//   s1State   = (digitalRead(SENSOR1_PIN) == DETECTED_LEVEL);
//   s1Changed = true;
//   if (s1State) s1NewDetect = true;
// }

// void IRAM_ATTR isrSensor2() {
//   s2State   = (digitalRead(SENSOR2_PIN) == DETECTED_LEVEL);
//   s2Changed = true;
//   if (s2State) s2NewDetect = true;
// }

void IRAM_ATTR isrSensor1() {
  unsigned long t = micros();
  if (t - s1DetectMicros < 20000UL) return;   // 30ms debounce
  s1DetectMicros = t;
  s1NewDetect = true;
  s1Changed   = true;
}

void IRAM_ATTR isrSensor2() {
  unsigned long t = micros();
  if (t - s2DetectMicros < 20000UL) return;   // 30ms debounce
  s2DetectMicros = t;
  s2NewDetect = true;
  s2Changed   = true;
}
// void IRAM_ATTR isrSensor1() {
//   unsigned long t = micros();
//   if (t - s1DetectMicros < 50000UL) return; // 50ms debounce
//   s1DetectMicros = t;
//   s1State   = (digitalRead(SENSOR1_PIN) == DETECTED_LEVEL);
//   s1Changed = true;
//   if (s1State) s1NewDetect = true;
// }
// void IRAM_ATTR isrSensor2() {
//   unsigned long t = micros();
//   if (t - s2DetectMicros < 50000UL) return; // 50ms debounce
//   s2DetectMicros = t;
//   s2State   = (digitalRead(SENSOR2_PIN) == DETECTED_LEVEL);
//   s2Changed = true;
//   if (s2State) s2NewDetect = true;
// }
// =============================================================
//  TEMPERATURE STABILITY CHECK
// =============================================================
bool allEqual() {
  if (recentFilled < STABLE_COUNT) return false;
  for (int i = 1; i < STABLE_COUNT; i++)
    if (recent[i] != recent[0]) return false;
  return true;
}

// =============================================================
//  RS-485 DIRECTION CALLBACKS
// =============================================================
void preTransmission()  { digitalWrite(RS485_DE_RE_PIN, HIGH); }
void postTransmission() { digitalWrite(RS485_DE_RE_PIN, LOW);  }

// =============================================================
//  VFD CONTROL FUNCTIONS
// =============================================================

// Write frequency to h0004 
// Value = Hz × 100  →  25 Hz = 2500
void vfdWriteFreq(float hz) {
  uint16_t raw = (uint16_t)(hz * 100.0f);
  uint8_t res = vfd.writeSingleRegister(REG_FREQ, raw);
  if (res == ModbusMaster::ku8MBSuccess)
    Serial.printf("[VFD] freq → %.1f Hz (%u raw)\n", hz, raw);
  else
    Serial.printf("[VFD] freq FAILED (err=0x%02X)\n", res);
}

// Write run/stop command to h0005 
void vfdWriteCmd(uint16_t cmd) {
  uint8_t res = vfd.writeSingleRegister(REG_CMD, cmd);
  if (res == ModbusMaster::ku8MBSuccess)
    Serial.printf("[VFD] cmd %u → OK\n", cmd);
  else
    Serial.printf("[VFD] cmd %u → FAILED (err=0x%02X)\n", cmd, res);
}

// Start: write frequency first, then send RUN
// void vfdStart() {
//   vfdWriteCmd(VFD_CMD_RUN);        // start at whatever freq is (0)
//   motorOn = true;
//   Serial.println("[VFD] START — motor running at 0 Hz, use increase to ramp up");
// }

// // Stop: send STOP command, reset freq to default for next start
// void vfdStop() {
//   vfdWriteFreq(15.0f);              // bring frequency to 15.0f first
//   delay(100);
//   vfdWriteCmd(VFD_CMD_STOP);       // then stop
//   motorOn      = false;
//   targetFreqHz = 15.0f;             // ← was 25, now 15.0f
//   Serial.println("[VFD] STOP — freq at 15.0 Hz");
// }

void vfdStart() {
  vfdWriteFreq(targetFreqHz);
  delay(100);                       // small gap between freq and run command
  vfdWriteCmd(VFD_CMD_RUN);         // 5 = RUN
  motorOn = true;
  Serial.printf("[VFD] START — running at %.1f Hz\n", targetFreqHz);
}
 
// Stop: send STOP command, reset freq to default for next start
void vfdStop() {
  vfdWriteCmd(VFD_CMD_STOP);        // 2 = STOP
  motorOn      = false;
  Serial.println("[VFD] STOP — freq reset to Hz");
}


void vfdReadRpm() {
  uint8_t res = vfd.readHoldingRegisters(REG_RPM, 1);
  if (res == ModbusMaster::ku8MBSuccess) {
    uint16_t rawRpm = vfd.getResponseBuffer(0);
    latestRpm = (float)rawRpm;
    Serial.printf("[VFD] RPM: %.0f\n", latestRpm);
  } else {
    Serial.printf("[VFD] RPM read FAILED (err=0x%02X)\n", res);
  }
}

// =============================================================
//  MQTT CALLBACK
//  Only sets pendingCmd — VFD calls happen in loop()
// =============================================================

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char msg[32];
  unsigned int len = min(length, (unsigned int)(sizeof(msg) - 1));
  memcpy(msg, payload, len);
  msg[len] = '\0';
  Serial.printf("[MQTT] cmd: \"%s\"\n", msg);

  if      (strcmp(msg, "start")          == 0) pendingCmd = CMD_START;
  else if (strcmp(msg, "stop")           == 0) pendingCmd = CMD_STOP;
  else if (strcmp(msg, "increase_speed") == 0) pendingCmd = CMD_INC_SPEED;
  else if (strcmp(msg, "decrease_speed") == 0) pendingCmd = CMD_DEC_SPEED;
  else Serial.printf("[MQTT] unknown cmd: %s\n", msg);
}

// =============================================================
//  CONNECTIVITY
// =============================================================
void maintainWiFi() {
  static bool prevConnected    = false;
  static unsigned long lastTry = 0;
  bool connected = (WiFi.status() == WL_CONNECTED);

  if (connected && !prevConnected)
    Serial.printf("[WiFi] Connected — IP: %s  RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());

  if (!connected && prevConnected) {
    Serial.println("[WiFi] Lost connection");
    if (motorOn) {
      Serial.println("[SAFETY] WiFi lost — stopping motor");
      vfdStop();
    }
  }

  prevConnected = connected;
  if (connected) return;

  unsigned long now = millis();
  if (now - lastTry < WIFI_RETRY_INTERVAL_MS) return;
  lastTry = now;
  Serial.printf("[WiFi] Reconnecting to %s ...\n", WIFI_SSID);
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void maintainMQTT() {
  static bool prevConnected    = false;
  static unsigned long lastTry = 0;

  if (WiFi.status() != WL_CONNECTED) return;

  bool connected = mqtt.connected();

  if (!connected && prevConnected) {
    Serial.println("[MQTT] Lost connection");
    if (motorOn) {
      Serial.println("[SAFETY] MQTT lost — stopping motor");
      vfdStop();
    }
  }

  prevConnected = connected;
  if (connected) return;

  unsigned long now = millis();
  if (now - lastTry < MQTT_RETRY_INTERVAL_MS) return;
  lastTry = now;

  Serial.printf("[MQTT] Connecting to %s:%d ...", MQTT_BROKER, MQTT_PORT);
  if (mqtt.connect(MQTT_CLIENT_ID)) {
    Serial.println(" OK");
    bool ok = mqtt.subscribe(MQTT_TOPIC_CMD);
    Serial.printf("[MQTT] subscribed to %s: %s\n", MQTT_TOPIC_CMD, ok ? "OK" : "FAILED");
  } else {
    int s = mqtt.state();
    const char* reason =
      s == -4 ? "timeout"       :
      s == -3 ? "conn lost"     :
      s == -2 ? "conn failed"   :
      s == -1 ? "disconnected"  :
      s ==  1 ? "bad protocol"  :
      s ==  2 ? "bad client ID" :
      s ==  3 ? "unavailable"   :
      s ==  4 ? "bad creds"     :
      s ==  5 ? "unauthorized"  : "unknown";
    Serial.printf(" FAILED state=%d (%s)\n", s, reason);
  }
}

// =============================================================
//  PUBLISH
//  All floats rounded to 1 decimal place (X.X)
//  15 fields always present — null where not applicable
// =============================================================
void publishData(const char* eventType,
                 float travelTimeMs = 0.0f,
                 const char* direction = nullptr)
{
  if (!mqtt.connected()) {
    Serial.printf("[MQTT] publish skipped (%s) — not connected\n", eventType);
    return;
  }

  StaticJsonDocument<512> doc;

  doc["conveyor_id"]    = CONVEYOR_ID;
  doc["event"]          = eventType;
  doc["timestamp_ms"]   = millis();
  doc["s1_state"]       = s1State;
  doc["s2_state"]       = s2State;
  doc["temperature"]    = nullptr;
  doc["current"]        = nullptr;
  doc["speed_rpm"]      = nullptr;
  doc["target_rpm"]     = nullptr;
  doc["freq_hz"]        = nullptr;
  doc["rpm"]            = nullptr;
  doc["item_count"]     = itemCount;
  doc["motor_on"]       = motorOn;
  doc["travel_time_ms"] = nullptr;
  doc["direction"]      = nullptr;

  if (hasStable)
    doc["temperature"] = stableTemp;
   
    if (latestCurrentA >= 0.0f) {
    char curStr[8];
    snprintf(curStr, sizeof(curStr), "%.1f", latestCurrentA);
    doc["current"] = serialized(curStr);  // serialized() tells ArduinoJson: raw value, no quotes
}

    //  if (latestCurrentA >= 0.0f) {
  //   float cur = roundf(latestCurrentA * 10.0f) / 10.0f;
  //   doc["current"] = cur;
  // }
  if (motorOn) {
    doc["freq_hz"]   = roundf(targetFreqHz * 10.0f) / 10.0f;
    doc["speed_rpm"] = roundf((targetFreqHz / 50.0f) * 68.0f);
  }
  if (latestRpm >= 0.0f)
    doc["rpm"] = roundf(latestRpm);

  if (travelTimeMs > 0.0f && direction != nullptr) {
    doc["travel_time_ms"] = roundf(travelTimeMs * 10.0f) / 10.0f;
    doc["direction"]      = direction;
  }

  char payload[512];
  size_t n = serializeJson(doc, payload, sizeof(payload));
  bool ok = mqtt.publish(MQTT_TOPIC_DATA, payload, n);
  Serial.printf("[MQTT] publish %s (%u B): %s\n", eventType, n, ok ? "OK" : "FAILED");
}

// =============================================================
//  SETUP
// =============================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  // Wire.setClock(100000); // I2C plus stable

  if (!ads.begin(0x48)) {
    Serial.println("ADS1115 non detecte !");
    while (1);
  }

  ads.setGain(GAIN_TWO);
  ads.setDataRate(RATE_ADS1115_475SPS);

  Serial.println("Test SCT013-030A/1V + ADS1115 + ESP32");
  // // I2C + ADS1115
  // Wire.begin();
  // Serial.println("[I2C] Scanning...");
  // int i2cFound = 0;
  // for (uint8_t addr = 1; addr < 127; addr++) {
  //   Wire.beginTransmission(addr);
  //   if (Wire.endTransmission() == 0) {
  //     Serial.printf("[I2C] device at 0x%02X\n", addr);
  //     i2cFound++;
  //   }
  // }
  // Serial.printf("[I2C] %d device(s) found\n", i2cFound);

  // adsReady = ads.begin(0x48);
  // if (!adsReady) {
  //   Serial.println("[ADS] init FAILED — check SDA=GPIO21 SCL=GPIO22 ADDR=GND");
  // } else {
  //   ads.setGain(GAIN_TWO);
  //   ads.startADCReading(ADS1X15_REG_CONFIG_MUX_DIFF_0_1, true);
  //   adsWindowStart = millis();
  //   Serial.println("[ADS] ADS1115 ready — continuous diff A0-A1");
  // }

  // adsReady = ads.begin(0x48);
  // if (adsReady) {
  //   ads.setGain(GAIN_TWO);
  //   Serial.println("[ADS] ready");
  // } else {
  //   Serial.println("[ADS] FAILED");
  // }


  // RS-485
  pinMode(RS485_DE_RE_PIN, OUTPUT);
  digitalWrite(RS485_DE_RE_PIN, LOW);
  Serial2.begin(9600, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  vfd.begin(VFD_SLAVE_ADDRESS, Serial2);
  vfd.preTransmission(preTransmission);
  vfd.postTransmission(postTransmission);

  // IR Sensors
  pinMode(SENSOR1_PIN, INPUT_PULLUP);
  pinMode(SENSOR2_PIN, INPUT_PULLUP);
  s1State = (digitalRead(SENSOR1_PIN) == DETECTED_LEVEL);
  s2State = (digitalRead(SENSOR2_PIN) == DETECTED_LEVEL);
  attachInterrupt(digitalPinToInterrupt(SENSOR1_PIN), isrSensor1, RISING);
  attachInterrupt(digitalPinToInterrupt(SENSOR2_PIN), isrSensor2, RISING);

  // WiFi + MQTT
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[WiFi] Connecting to %s\n", WIFI_SSID);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setCallback(mqttCallback);

  Serial.println("=== Conveyor SCADA ready ===");
  Serial.println("Waiting for START command from dashboard...");
}

// =============================================================
//  LOOP — fully non-blocking
// =============================================================
void loop() {

  // ── 1. Connectivity ────────────────────────────────────────
  maintainWiFi();
  maintainMQTT();
  mqtt.loop();

  // ── 2. VFD Command Dispatch ────────────────────────────────
  if (pendingCmd != CMD_NONE) {
    VfdCmd cmd = pendingCmd;
    pendingCmd  = CMD_NONE;

    switch (cmd) {

      case CMD_START:
        if (!motorOn) {
          vfdStart();
          publishData("motor_start");
        } else {
          Serial.println("[CMD] START ignored — motor already running");
        }
        break;

      case CMD_STOP:
        if (motorOn) {
          vfdStop();
          publishData("motor_stop");
        } else {
          Serial.println("[CMD] STOP ignored — motor already stopped");
        }
        break;

      case CMD_INC_SPEED:
        if (motorOn) {
          targetFreqHz = min(FREQ_MAX_HZ, targetFreqHz + FREQ_STEP_HZ);
          vfdWriteFreq(targetFreqHz);
          publishData("speed_change");
          Serial.printf("[CMD] INCREASE → %.1f Hz\n", targetFreqHz);
        } else {
          Serial.println("[CMD] INCREASE ignored — motor is OFF");
        }
        break;

      case CMD_DEC_SPEED:
        if (motorOn) {
          targetFreqHz = max(FREQ_MIN_HZ, targetFreqHz - FREQ_STEP_HZ);
          vfdWriteFreq(targetFreqHz);
          publishData("speed_change");
          Serial.printf("[CMD] DECREASE → %.1f Hz\n", targetFreqHz);
        } else {
          Serial.println("[CMD] DECREASE ignored — motor is OFF");
        }
        break;

      default:
        break;
    }
  }

  unsigned long now = millis();

  // ── 3. Periodic serial status (every 500 ms) ───────────────
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= SERIAL_STATUS_INTERVAL_MS) {
    lastPrint = now;
    Serial.printf(
      "S1:%-9s | S2:%-9s | rpm:%s | freq:%.1f Hz | cur:%s A | items:%d | motor:%s\n",  s1State ? "DETECTED" : "clear",
      s2State ? "DETECTED" : "clear",
      latestRpm >= 0.0f ? String((int)latestRpm).c_str() : "---",
      targetFreqHz,
      latestCurrentA >= 0.0f ? String(latestCurrentA, 1).c_str() : "---",
      itemCount,
      motorOn ? "ON" : "OFF");
  }

  // ── 4. Periodic MQTT status publish (every 2 s) ────────────
  static unsigned long lastMqttStatus = 0;
  if (now - lastMqttStatus >= MQTT_STATUS_INTERVAL_MS) {
    lastMqttStatus = now;
    publishData("status");
  }


  // ── REPLACE section 5 + 6 in loop() ──────────────────────

  // ── 5. IR sensor edge log ────────────────────────────────
  if (s1Changed) {
    s1Changed = false;
    Serial.println(">>> S1 DETECTED");
  }
  if (s2Changed) {
    s2Changed = false;
    Serial.println(">>> S2 DETECTED");
  }

  // ── 6. Item detection ────────────────────────────────────
  if (s1NewDetect) {
    s1NewDetect = false;
    // Confirm pin is actually HIGH (not a ghost RISING edge)
    if (digitalRead(SENSOR1_PIN) == HIGH) {
      switch (seqState) {
        case IDLE:
          seqState        = WAIT_S2;       // S1 first → wait for S2
          sequenceStartMs = now;
          break;
        case WAIT_S1:                       // S2 was first → S2→S1 complete
          if (now - sequenceStartMs >= 20) {
            itemCount++;                    // ← UNCOMMENTED, counts both directions
            seqState = IDLE;
            Serial.printf("[ITEM] S2→S1 — items:%d\n", itemCount);
            publishData("item_passed");
          }
          break;
        default:
          break;                            // ignore if already WAIT_S2
      }
    }
  }

  if (s2NewDetect) {
    s2NewDetect = false;
    // Confirm pin is actually HIGH
    if (digitalRead(SENSOR2_PIN) == HIGH) {
      switch (seqState) {
        case IDLE:
          seqState        = WAIT_S1;       // S2 first → wait for S1
          sequenceStartMs = now;
          break;
        case WAIT_S2:                       // S1 was first → S1→S2 complete
          if (now - sequenceStartMs >= 20) {
            //itemCount++;
            seqState = IDLE;
            Serial.printf("[ITEM] S1→S2 — items:%d\n", itemCount);
            publishData("item_passed");
          }
          break;
        default:
          break;                            // ignore if already WAIT_S1
      }
    }
  }

  // // ── 6. Item detection ────────────────────────────────────
  // if (s1NewDetect) {
  //   s1NewDetect = false;
  //   // Confirm pin is actually HIGH (not a ghost RISING edge)
  //   if (digitalRead(SENSOR1_PIN) == HIGH) {
  //     switch (seqState) {
  //       case IDLE:
  //         seqState        = WAIT_S2;       // S1 first → wait for S2
  //         sequenceStartMs = now;
  //         break;
  //       case WAIT_S1:                       // S2 was first → S2→S1 complete
  //         if (now - sequenceStartMs >= 20) {
  //           itemCount++;                    // ← UNCOMMENTED, counts both directions
  //           seqState = IDLE;
  //           Serial.printf("[ITEM] S2→S1 — items:%d\n", itemCount);
  //           publishData("item_passed");
  //         }
  //         break;
  //       default:
  //         break;                            // ignore if already WAIT_S2
  //     }
  //   }
  // }

  // if (s2NewDetect) {
  //   s2NewDetect = false;
  //   // Confirm pin is actually HIGH
  //   if (digitalRead(SENSOR2_PIN) == HIGH) {
  //     switch (seqState) {
  //       case IDLE:
  //         seqState        = WAIT_S1;       // S2 first → wait for S1
  //         sequenceStartMs = now;
  //         break;
  //       case WAIT_S2:                       // S1 was first → S1→S2 complete
  //         if (now - sequenceStartMs >= 20) {
  //           //itemCount++;
  //           seqState = IDLE;
  //           Serial.printf("[ITEM] S1→S2 — items:%d\n", itemCount);
  //           publishData("item_passed");
  //         }
  //         break;
  //       default:
  //         break;                            // ignore if already WAIT_S1
  //     }
  //   }
  // }

  // // ── 5. IR sensor edge log ──────────────────────────────────
  // bool local_s1Changed = s1Changed;
  // if (local_s1Changed) {
  //   s1Changed = false;
  //   Serial.println(s1State ? ">>> S1 DETECTED" : ">>> S1 clear");
  // }
  // bool local_s2Changed = s2Changed;
  // if (local_s2Changed) {
  //   s2Changed = false;
  //   Serial.println(s2State ? ">>> S2 DETECTED" : ">>> S2 clear");
  // }

  // // ── 6. Item detection — verify pin is actually HIGH before counting ──
  // if (s1NewDetect) {
  //   s1NewDetect = false;
  //   if (digitalRead(SENSOR1_PIN) == DETECTED_LEVEL) {  // confirm still detected
  //     if (seqState == WAIT_S1 && (now - sequenceStartMs >= 20)) {
  //      // itemCount++;
  //       seqState = IDLE;
  //       Serial.printf("[ITEM] S2→S1 — items:%d\n", itemCount);
  //       publishData("item_passed");
  //     } else if (seqState != WAIT_S1) {
  //       seqState        = WAIT_S2;
  //       sequenceStartMs = now;
  //     }
  //   }
  // }

  // if (s2NewDetect) {
  //   s2NewDetect = false;
  //   if (digitalRead(SENSOR2_PIN) == DETECTED_LEVEL) {  // confirm still detected
  //     if (seqState == WAIT_S2 && (now - sequenceStartMs >= 20)) {
  //       itemCount++;
  //       seqState = IDLE;
  //       Serial.printf("[ITEM] S1→S2 — items:%d\n", itemCount);
  //       publishData("item_passed");
  //     } //else if (seqState != WAIT_S2) {
  //      // seqState        = WAIT_S1;
  //     //  sequenceStartMs = now;
  //    // }
  //   }
  // }

  

  // if run forward s1 detected and s2 wait if rub backward s1 detectes and s2 stops 

  // // ── 6. Item detection — S2 (pin 32) only ──────────────────
  // if (s2NewDetect) {
  //   s2NewDetect = false;
  //   unsigned long t = s2DetectMicros;
  //   if (digitalRead(SENSOR2_PIN) == DETECTED_LEVEL &&
  //       (now - t / 1000UL) > 500UL) {  // 500ms minimum between counts
  //     itemCount++;
  //     Serial.printf("[ITEM] detected — items:%d\n", itemCount);
  //     publishData("item_passed");
  //     s2DetectMicros = now * 1000UL;  // update last count time
  //   }
  // }

  // ── 6b. VFD RPM poll (every 500 ms) ───────────────────────
  static unsigned long lastRpmRead = 0;
  if (now - lastRpmRead >= 500) {
    lastRpmRead = now;
    if (motorOn) vfdReadRpm();
    else         latestRpm = 0.0f;
  }
// SECTION 7 ADS AND 
//  if (!adsReady) {
//     adsReady = ads.begin(0x48);
//     if (adsReady) {
//       ads.setGain(GAIN_TWO);
//       ads.startADCReading(ADS1X15_REG_CONFIG_MUX_DIFF_0_1, true);
//       adsWindowStart = millis();
//     }
//   }

//   if (adsReady && ads.conversionComplete()) {
//     int16_t raw = ads.getLastConversionResults();
//     adsRawSumSq    += (float)raw * raw;
//     adsSampleCount += 1;

//     if (now - adsWindowStart >= ADS_WINDOW_MS) {
//       if (adsSampleCount > 0) {
//         float rawRms   = sqrtf(adsRawSumSq / adsSampleCount);
//         latestCurrentA = rawRms * (2.048f / 32768.0f) * 30.0f;
//         Serial.printf("[ADS] rawRms=%.1f  cur=%.3f A\n", rawRms, latestCurrentA);
//       }
//       adsRawSumSq    = 0.0f;
//       adsSampleCount = 0;
//       adsWindowStart = now;
//     }
//   }

// ── 7. Current reading (every 500 ms) ─────────────────────


  // // ── 7. Current RMS (every 500ms, non-blocking) ─────────────
  // static unsigned long lastCurrentRead = 0;
  // if (now - lastCurrentRead >= 500) {
  //   lastCurrentRead = now;
  //   double sommeCarres = 0;
  //   for (int i = 0; i < SAMPLES; i++) {
  //     int16_t raw   = ads.readADC_Differential_0_1();
  //     float tension = raw * ADS_MULTIPLIER;
  //     sommeCarres  += tension * tension;
  //   }
  //   float vrms   = sqrt(sommeCarres / SAMPLES);
  //   float courant = vrms * SCT_RATIO;
  //   if (courant < 0.15f) courant = 0.0f;
  //   latestCurrentA = (0.85f * latestCurrentA) + (0.15f * courant);
  //   Serial.printf("[ADS] vrms=%.4f  cur=%.2f A\n", vrms, latestCurrentA);
  // }

  //------------CORRECT PART----------------------------------------
double sommeCarres = 0;

  for (int i = 0; i < SAMPLES; i++) {
    int16_t raw = ads.readADC_Differential_0_1();

    float tension = raw * ADS_MULTIPLIER;

    sommeCarres += tension * tension;

    delay(SAMPLE_DELAY_MS);
  }

  float vrms = sqrt(sommeCarres / SAMPLES);
  float courant = vrms * SCT_RATIO;

  // seuil anti-bruit
  if (courant < 0.15) {
    courant = 0;
  }

  // lissage
  latestCurrentA = (0.85 * latestCurrentA) + (0.15 * courant);

  Serial.print("Vrms = ");
  Serial.print(vrms, 4);
  Serial.print(" V");

  Serial.print(" | Courant instantane = ");
  Serial.print(courant, 2);
  Serial.print(" A");

  Serial.print(" | LatestcurrentA filtre = ");
  Serial.print(latestCurrentA, 2);
  Serial.println(" A");
//---------------------------------------------------------
   // static unsigned long lastAdsRead = 0;
  // if (adsReady && now - lastAdsRead >= 500) {
  //   lastAdsRead = now;
  //   int16_t raw = ads.readADC_Differential_0_1();
  //   float   volts = raw * (2.048f / 32768.0f);
  //   float   amps  = abs(volts) * 30.0f;
  //   latestCurrentA = amps;
  //   Serial.printf("[ADS] raw=%d  volts=%.4f  cur=%.3f A\n", raw, volts, amps);
  // }

  // ── 8. Sequence timeout ────────────────────────────────────
  if (seqState != IDLE && (now - sequenceStartMs > MEASUREMENT_TIMEOUT_MS)) {
    Serial.println("[SEQ] timeout — only one sensor triggered, resetting");
    publishData("seq_timeout");
    seqState = IDLE;
  }

  // ── 9. Temperature read (every 500 ms) ────────────────────
  static unsigned long lastTempRead = 0;
  if (now - lastTempRead >= TEMP_READ_INTERVAL_MS) {
    lastTempRead = now;
    float c = thermocouple.readCelsius();
    if (isnan(c)) {
      Serial.println("[TEMP] read error");
    } else {
      int intC = (int)c;
      recent[recentIdx] = intC;
      recentIdx = (recentIdx + 1) % STABLE_COUNT;
      if (recentFilled < STABLE_COUNT) recentFilled++;
      if (allEqual() && (!hasStable || intC != stableTemp)) {
        stableTemp = intC;
        hasStable  = true;
        Serial.printf("[TEMP] stable: %d C\n", stableTemp);
      }
      Serial.printf("[TEMP] raw: %.1f C  stable: %s\n",
        c, hasStable ? String(stableTemp).c_str() : "---");
    }
  }
  
}