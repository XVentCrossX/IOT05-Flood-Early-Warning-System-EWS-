//  ESP B — FLOODGATE CONTROL NODE  (Phase 2)
#include <Arduino.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include <stdarg.h>

//  CONFIGURATION — ESP B — FLOODGATE CONTROL NODE

//  WIFI  
#define WIFI_SSID     "YOUR_WIFI_SSID"       // PLACEHOLDER
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"   // PLACEHOLDER

// Pin connections
// Each component uses a separate ESP32 pin so its signal can be controlled.
// These numbers must match the actual wiring of the prototype.
#define TRIG_PIN 19
#define ECHO_PIN 18
#define SERVO_PIN 13
#define BUZZER_PIN 23
#define FLOAT_PIN 4

#define GREEN_LED 25
#define YELLOW_LED 26
#define RED_LED 27

// Water level settings
// SENSOR_HEIGHT is the distance from the sensor to the bottom of the channel.
// The warning and full values are distance readings, so a smaller distance means higher water.
const float SENSOR_HEIGHT = 40.0;
const float WARNING_LEVEL = 20.0;
const float FULL_LEVEL = 10.0;

#define HYSTERESIS_CM           1.5f  // PLACEHOLDER: anti-flicker margin when falling
#define ULTRASONIC_SAMPLES          5

//  FLOAT SWITCH  (last-line OVERFLOW sensor, hardware interrupt)
#define FLOAT_DEBOUNCE_MS       50    // ignore bouncing after an edge
#define FLOAT_POLL_MS         1000    // safety re-check in case an edge was missed

// Servo movement
#define SERVO_STEP_DEG          2     // move in small steps: smoother, lower current peak
#define SERVO_STEP_MS          15     // delay between steps

//  GATE MODE: RELEASE GATE
const int GATE_CLOSED = 0;
const int GATE_OPEN = 90;

#define GATE_REST_LABEL    "CLOSED"
#define GATE_ACTIVE_LABEL  "OPEN"

//  BUZZER patterns (software timer toggles the pin)
#define BUZZER_ACTIVE_HIGH   true     // PLACEHOLDER: some modules are active-LOW -> false
#define BEEP_SLOW_MS         1000     // secondary warning / ESP A DANGER
#define BEEP_FAST_MS          250     // FULL or gate active
                                      // OVERFLOW = continuous tone

//  TIMING
#define CPU_FREQ_MHZ          160     // always-on node, still below the 240 MHz default
// Timing
// The sensor is checked twice per second instead of reading it continuously.
// The gate waits before closing so it does not move as soon as the water drops slightly.
const unsigned long SENSOR_DELAY = 500;
const unsigned long RETURN_DELAY = 10000;

#define STATUS_PERIOD_MS     2000     // software timer: periodic MQTT status
#define ESPA_STALE_MS       90000     // no ESP A data for this long -> treat as UNKNOWN and
                                      //   rely on own sensor + float switch only
                                      //   (must be > ESP A SLEEP_MODE_S * 1000)

//  WIFI / MQTT  — topics MUST match ESP A and Node-RED
#define WIFI_TIMEOUT_MS     10000
#define MQTT_BROKER   "broker.hivemq.com"
#define MQTT_PORT     1883

#define TOPIC_BASE    "iotfinpro/group05/flood"     // PLACEHOLDER: same as ESP A

#define TOPIC_A_STATUS  TOPIC_BASE "/espA/status"   // subscribed (ESP A level)
#define TOPIC_B_STATUS  TOPIC_BASE "/espB/status"   // JSON, retained
#define TOPIC_B_ALERT   TOPIC_BASE "/espB/alert"    // JSON events (not retained)
#define TOPIC_B_CMD     TOPIC_BASE "/espB/cmd"      // "AUTO", "GATE_ACTIVE", "GATE_REST", "SILENCE"
#define TOPIC_B_ONLINE  TOPIC_BASE "/espB/online"   // "online", "offline"(LWT)

//  Types
enum AlertLevel : uint8_t { ALERT_NORMAL = 0, ALERT_SECONDARY = 1, ALERT_FULL = 2, ALERT_OVERFLOW = 3 };
enum ALevel     : int8_t  { A_UNKNOWN = -1, A_SAFE = 0, A_WARNING = 1, A_DANGER = 2 };
enum GateMode   : uint8_t { GATE_AUTO = 0, GATE_MANUAL = 1 };
enum BuzzerPattern : uint8_t { BUZ_OFF = 0, BUZ_SLOW = 1, BUZ_FAST = 2, BUZ_CONTINUOUS = 3 };

enum EventType : uint8_t {
  EV_SENSOR,          // code = valid(0/1),   value = distance cm
  EV_FLOAT,           // code = overflow(0/1)
  EV_ESPA,            // code = ALevel,       value = ESP A distance cm
  EV_CMD,             // code = Command
  EV_GATE_TIMEOUT     // gate-return timer expired
};
enum Command : uint8_t { CMD_AUTO, CMD_GATE_ACTIVE, CMD_GATE_REST, CMD_SILENCE };

struct ControlEvent {         // fixed-size item, copied into the queue (no heap)
  EventType type;
  int32_t   code;
  float     value;
};

struct AlertMsg {             // item for the publish queue
  char level[12];
  char text[96];
};

struct SystemState {          // shared -> protected by gStateMutex
  float         distanceCm;
  float         waterLevelCm;
  bool          sensorOk;
  AlertLevel    sensorLevel;  // from HC-SR04 #2 only
  bool          floatOverflow;
  AlertLevel    alert;        // combined (float switch has priority)
  ALevel        espALevel;    // already checked for staleness
  float         espADistance;
  uint32_t      espALastMs;
  GateMode      mode;
  bool          manualGateActive;
  bool          gateActive;   // target position
  BuzzerPattern buzzer;
  bool          silenced;
};

static const uint32_t NOTIFY_PUBLISH_STATUS = (1UL << 0);

//  Globals
static SystemState gState;
Servo gateServo;
bool overflow = false;   // written by checkFloatSwitch()
static volatile int gServoAngle = GATE_CLOSED;   // written only by ServoTask

static QueueHandle_t     gEventQueue  = nullptr;
static QueueHandle_t     gServoQueue  = nullptr;
static QueueHandle_t     gPubQueue    = nullptr;
static SemaphoreHandle_t gStateMutex  = nullptr;
static SemaphoreHandle_t gSerialMutex = nullptr;
static SemaphoreHandle_t gFloatSem    = nullptr;
static TimerHandle_t     gStatusTimer = nullptr;
static TimerHandle_t     gBuzzerTimer = nullptr;
static TimerHandle_t     gGateTimer   = nullptr;

static TaskHandle_t gMqttTaskHandle    = nullptr;
static TaskHandle_t gSensorTaskHandle  = nullptr;
static TaskHandle_t gFloatTaskHandle   = nullptr;
static TaskHandle_t gControlTaskHandle = nullptr;
static TaskHandle_t gServoTaskHandle   = nullptr;

static WiFiClient   wifiClient;
static PubSubClient mqtt(wifiClient);

static const uint8_t EVENT_QUEUE_LEN = 10;
static const uint8_t PUB_QUEUE_LEN   = 5;

//  Helpers
static void safePrintf(const char* fmt, ...) {
  char buf[192];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (gSerialMutex && xSemaphoreTake(gSerialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    Serial.println(buf);
    xSemaphoreGive(gSerialMutex);
  }
}

static const char* alertName(AlertLevel a) {
  switch (a) {
    case ALERT_SECONDARY: return "SECONDARY";
    case ALERT_FULL:      return "FULL";
    case ALERT_OVERFLOW:  return "OVERFLOW";
    default:              return "NORMAL";
  }
}

static const char* aLevelName(ALevel l) {
  switch (l) {
    case A_SAFE:    return "SAFE";
    case A_WARNING: return "WARNING";
    case A_DANGER:  return "DANGER";
    default:        return "UNKNOWN";
  }
}

static const char* buzzerName(BuzzerPattern b) {
  switch (b) {
    case BUZ_SLOW:       return "SLOW";
    case BUZ_FAST:       return "FAST";
    case BUZ_CONTINUOUS: return "CONTINUOUS";
    default:             return "OFF";
  }
}

static float round1(float v) { return roundf(v * 10.0f) / 10.0f; }

static void postEvent(EventType t, int32_t code, float value) {
  ControlEvent ev{t, code, value};
  if (xQueueSend(gEventQueue, &ev, pdMS_TO_TICKS(20)) != pdTRUE) {
    safePrintf("[QUEUE] Event queue full, event %d dropped", (int)t);
  }
}

static void postAlert(const char* level, const char* text) {
  AlertMsg m;
  strncpy(m.level, level, sizeof(m.level) - 1); m.level[sizeof(m.level) - 1] = '\0';
  strncpy(m.text,  text,  sizeof(m.text)  - 1); m.text[sizeof(m.text) - 1]   = '\0';
  xQueueSend(gPubQueue, &m, 0);                     // drop if full: status still carries state
}

//  Hardware: HC-SR04 (no library: plain pulseIn)
int readDistance() {
  // A short trigger pulse tells the HC-SR04 to send an ultrasonic sound wave.
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // pulseIn measures how long the echo takes to return; the timeout avoids waiting forever.
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000);

  if (duration == 0) {
    return -1;
  }

  // Sound travels to the water and back, so the measured distance is divided by two.
  float distance = duration * 0.0343 / 2;

  // Ignore readings outside the sensor's useful range to avoid using unrealistic values.
  if (distance < 2 || distance > 400) {
    return -1;
  }

  return (int)distance;
}

static bool readDistanceMedian(float& out) {
  float s[ULTRASONIC_SAMPLES];
  int n = 0;
  for (int i = 0; i < ULTRASONIC_SAMPLES; i++) {
    float d = readDistance();
    if (d > 0) s[n++] = d;
    vTaskDelay(pdMS_TO_TICKS(30));
  }
  if (n < (ULTRASONIC_SAMPLES / 2 + 1)) return false;
  for (int i = 1; i < n; i++) {
    float k = s[i]; int j = i - 1;
    while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
    s[j + 1] = k;
  }
  out = s[n / 2];
  return true;
}

static AlertLevel classify(float d, AlertLevel prev) {
  if (d <= FULL_LEVEL) return ALERT_FULL;
  if (prev >= ALERT_FULL && d <= FULL_LEVEL + HYSTERESIS_CM) return ALERT_FULL;
  if (d <= WARNING_LEVEL) return ALERT_SECONDARY;
  if (prev >= ALERT_SECONDARY && d <= WARNING_LEVEL + HYSTERESIS_CM) return ALERT_SECONDARY;
  return ALERT_NORMAL;
}

//  Hardware: servo
static void servoInit() {
  // Attach the servo and start with the gate in its closed position.
  gateServo.attach(SERVO_PIN);
  gateServo.write(GATE_CLOSED);
}

static void servoWriteAngle(int angle) {
  gateServo.write(constrain(angle, 0, 180));
}

//  Hardware: buzzer + LEDs
static void buzzerWrite(bool on) {
  digitalWrite(BUZZER_PIN, (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW);
}

static void buzzerTimerCb(TimerHandle_t) {          // toggles the buzzer (beep pattern)
  static bool on = false;
  on = !on;
  buzzerWrite(on);
}

// Called only from ControlTask
static void applyBuzzer(BuzzerPattern p) {
  static BuzzerPattern current = BUZ_OFF;
  if (p == current) return;
  current = p;
  xTimerStop(gBuzzerTimer, 0);
  switch (p) {
    case BUZ_SLOW:       xTimerChangePeriod(gBuzzerTimer, pdMS_TO_TICKS(BEEP_SLOW_MS), 0); break;
    case BUZ_FAST:       xTimerChangePeriod(gBuzzerTimer, pdMS_TO_TICKS(BEEP_FAST_MS), 0); break;
    case BUZ_CONTINUOUS: buzzerWrite(true);  break;
    default:             buzzerWrite(false); break;
  }
}

static void applyLeds(AlertLevel a, bool gateActive, ALevel aLevel) {
  bool red    = (a >= ALERT_FULL) || gateActive;
  bool yellow = !red && (a == ALERT_SECONDARY || aLevel == A_DANGER);
  bool green  = !red && !yellow;
  digitalWrite(GREEN_LED,  green);
  digitalWrite(YELLOW_LED, yellow);
  digitalWrite(RED_LED,    red);
}

//  Float switch: ISR gives a semaphore, FloatTask does the real work
static void IRAM_ATTR floatIsr() {                  // keep ISRs tiny (Module 5)
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(gFloatSem, &woken);
  if (woken) portYIELD_FROM_ISR();
}

// Check whether the float switch has detected overflow.
void checkFloatSwitch() {
  // INPUT_PULLUP makes the pin read LOW when the switch closes to ground.
  // This gives the system a second way to detect dangerous water conditions.
  overflow = digitalRead(FLOAT_PIN) == LOW;
}

//  Software timer callbacks
static void statusTimerCb(TimerHandle_t) {
  if (gMqttTaskHandle) xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
}

static void gateTimerCb(TimerHandle_t) {            // water stayed low long enough
  ControlEvent ev{EV_GATE_TIMEOUT, 0, 0};
  xQueueSend(gEventQueue, &ev, 0);                  // timer daemon must never block
}

//  GATE DECISION
//  ACTIVE: RELEASE GATE  (gate OPENS to release water)
static bool decideGateRelease(ALevel a, AlertLevel b, bool overflow, bool currentlyActive,
                              bool& returnTimeout) {
  bool needActive = overflow                                   // float switch tripped
                 || b >= ALERT_FULL                            // gate area full
                 || (a == A_DANGER && b >= ALERT_SECONDARY);   // both sensors agree
  if (needActive) {
    xTimerStop(gGateTimer, 0);
    returnTimeout = false;
    return true;
  }
  if (!currentlyActive) return false;                          // already at rest

  bool clear = (b == ALERT_NORMAL) && (a != A_DANGER);
  if (!clear) {                                                // still high: keep open
    xTimerStop(gGateTimer, 0);
    returnTimeout = false;
    return true;
  }
  if (returnTimeout) {                                         // low for long enough
    returnTimeout = false;
    return false;
  }
  if (!xTimerIsTimerActive(gGateTimer)) xTimerStart(gGateTimer, 0);
  return true;                                                 // wait for the timer
}

//  MQTT
static void publishStatus() {
  if (!mqtt.connected()) return;

  SystemState s;
  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  s = gState;
  xSemaphoreGive(gStateMutex);

  JsonDocument doc;
  doc["node"]           = "B";
  doc["distance_cm"]    = s.sensorOk ? round1(s.distanceCm) : -1;
  doc["water_level_cm"] = s.sensorOk ? round1(s.waterLevelCm) : -1;
  doc["sensor_ok"]      = s.sensorOk;
  doc["sensor_level"]   = alertName(s.sensorLevel);
  doc["float"]          = s.floatOverflow ? "OVERFLOW" : "OK";
  doc["alert"]          = alertName(s.alert);
  doc["gate"]           = s.gateActive ? GATE_ACTIVE_LABEL : GATE_REST_LABEL;
  doc["gate_active"]    = s.gateActive;
  doc["servo_angle"]    = gServoAngle;
  doc["mode"]           = s.mode == GATE_MANUAL ? "MANUAL" : "AUTO";
  doc["state"]          = (s.gateActive || s.alert != ALERT_NORMAL) ? "ACTIVE" : "STANDBY";
  doc["buzzer"]         = buzzerName(s.buzzer);
  doc["silenced"]       = s.silenced;
  doc["espA_level"]     = aLevelName(s.espALevel);
  doc["rssi"]           = WiFi.RSSI();
  doc["uptime_s"]       = millis() / 1000;
  doc["heap_free"]      = ESP.getFreeHeap();                   // Module 3: memory monitoring
  JsonObject stack = doc["stack_free"].to<JsonObject>();
  stack["sensor"]  = uxTaskGetStackHighWaterMark(gSensorTaskHandle);
  stack["float"]   = uxTaskGetStackHighWaterMark(gFloatTaskHandle);
  stack["control"] = uxTaskGetStackHighWaterMark(gControlTaskHandle);
  stack["servo"]   = uxTaskGetStackHighWaterMark(gServoTaskHandle);
  stack["mqtt"]    = uxTaskGetStackHighWaterMark(gMqttTaskHandle);

  char buf[512];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_B_STATUS, (const uint8_t*)buf, n, true);
}

static void publishAlert(const AlertMsg& m) {
  if (!mqtt.connected()) return;
  JsonDocument doc;
  doc["node"]  = "B";
  doc["level"] = m.level;
  doc["msg"]   = m.text;
  char buf[192];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_B_ALERT, (const uint8_t*)buf, n, false);
}

// Runs inside mqtt.loop() (MqttTask). Only converts messages into events.
static void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  if (strcmp(topic, TOPIC_A_STATUS) == 0) {
    JsonDocument doc;
    if (deserializeJson(doc, payload, len)) {
      safePrintf("[MQTT] Bad JSON from ESP A");
      return;
    }
    const char* lvl = doc["level"] | "UNKNOWN";
    ALevel a = A_UNKNOWN;
    if      (strcmp(lvl, "SAFE") == 0)    a = A_SAFE;
    else if (strcmp(lvl, "WARNING") == 0) a = A_WARNING;
    else if (strcmp(lvl, "DANGER") == 0)  a = A_DANGER;
    postEvent(EV_ESPA, a, doc["distance_cm"] | -1.0f);
    return;
  }

  if (strcmp(topic, TOPIC_B_CMD) == 0) {
    char cmd[20] = {0};
    unsigned int n = 0;
    for (unsigned int i = 0; i < len && n < sizeof(cmd) - 1; i++) {
      char c = (char)payload[i];
      if (c == ' ' || c == '\r' || c == '\n' || c == '"') continue;
      cmd[n++] = toupper((unsigned char)c);
    }
    if      (strcmp(cmd, "AUTO") == 0)        postEvent(EV_CMD, CMD_AUTO, 0);
    else if (strcmp(cmd, "GATE_ACTIVE") == 0) postEvent(EV_CMD, CMD_GATE_ACTIVE, 0);
    else if (strcmp(cmd, "GATE_REST") == 0)   postEvent(EV_CMD, CMD_GATE_REST, 0);
    else if (strcmp(cmd, "SILENCE") == 0)     postEvent(EV_CMD, CMD_SILENCE, 0);
    else safePrintf("[MQTT] Unknown command '%s'", cmd);
  }
}

static bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true);                                         // Module 8: modem sleep
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  safePrintf("[WiFi] Connecting to %s ...", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT_MS) {
    vTaskDelay(pdMS_TO_TICKS(200));
  }
  if (WiFi.status() == WL_CONNECTED) {
    safePrintf("[WiFi] Connected, IP %s, RSSI %d", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    return true;
  }
  safePrintf("[WiFi] Timeout - running offline on own sensor + float switch");
  return false;
}

static bool connectMqtt() {
  char clientId[32];
  snprintf(clientId, sizeof(clientId), "espB-%08lX", (unsigned long)(ESP.getEfuseMac() & 0xFFFFFFFF));
  safePrintf("[MQTT] Connecting to %s as %s ...", MQTT_BROKER, clientId);
  if (!mqtt.connect(clientId, nullptr, nullptr, TOPIC_B_ONLINE, 1, true, "offline")) {
    safePrintf("[MQTT] Failed, rc=%d", mqtt.state());
    return false;
  }
  mqtt.publish(TOPIC_B_ONLINE, "online", true);
  mqtt.subscribe(TOPIC_A_STATUS, 1);                           // retained -> immediate
  mqtt.subscribe(TOPIC_B_CMD, 1);
  safePrintf("[MQTT] Connected");
  publishStatus();
  return true;
}

//  Tasks
static void sensorTask(void*) {
  for (;;) {
    float d = -1.0f;
    bool ok = readDistanceMedian(d);
    postEvent(EV_SENSOR, ok ? 1 : 0, d);
    vTaskDelay(pdMS_TO_TICKS(SENSOR_DELAY));
  }
}

static void floatTask(void*) {
  checkFloatSwitch();
  bool last = overflow;
  postEvent(EV_FLOAT, last ? 1 : 0, 0);                        // initial state
  for (;;) {
    // Wait for the ISR, or poll every FLOAT_POLL_MS as a safety net
    xSemaphoreTake(gFloatSem, pdMS_TO_TICKS(FLOAT_POLL_MS));
    vTaskDelay(pdMS_TO_TICKS(FLOAT_DEBOUNCE_MS));              // debounce
    xSemaphoreTake(gFloatSem, 0);                              // drop bounce edges
    checkFloatSwitch();
    bool now = overflow;
    if (now != last) {
      last = now;
      safePrintf("[FLOAT] %s", now ? "OVERFLOW detected!" : "back to normal");
      postEvent(EV_FLOAT, now ? 1 : 0, 0);
    }
  }
}

static void controlTask(void*) {
  bool returnTimeout = false;
  for (;;) {
    ControlEvent ev;
    // Timeout so ESP A staleness is re-checked even when nothing arrives
    BaseType_t got = xQueueReceive(gEventQueue, &ev, pdMS_TO_TICKS(1000));

    char alertText[96] = {0};
    char alertLevel[12] = {0};
    bool notifyStatus = false;

    xSemaphoreTake(gStateMutex, portMAX_DELAY);

    if (got == pdTRUE) {
      switch (ev.type) {
        case EV_SENSOR:
          gState.sensorOk = ev.code != 0;
          if (gState.sensorOk) {
            gState.distanceCm   = ev.value;
            // Subtract the measured gap from the sensor height to estimate water depth.
            gState.waterLevelCm = SENSOR_HEIGHT - gState.distanceCm;

            // The water level should not become negative if the channel is nearly empty.
            if (gState.waterLevelCm < 0) {
              gState.waterLevelCm = 0;
            }
            gState.sensorLevel  = classify(ev.value, gState.sensorLevel);
          }                                                    // invalid: keep last level
          break;
        case EV_FLOAT:
          gState.floatOverflow = ev.code != 0;
          break;
        case EV_ESPA:
          gState.espALevel    = (ALevel)ev.code;
          gState.espADistance = ev.value;
          gState.espALastMs   = millis();
          notifyStatus = true;
          break;
        case EV_CMD:
          switch ((Command)ev.code) {
            case CMD_AUTO:        gState.mode = GATE_AUTO; break;
            case CMD_GATE_ACTIVE: gState.mode = GATE_MANUAL; gState.manualGateActive = true;  break;
            case CMD_GATE_REST:   gState.mode = GATE_MANUAL; gState.manualGateActive = false; break;
            case CMD_SILENCE:     gState.silenced = true; break;
          }
          safePrintf("[CTRL] Command %d, mode %s", (int)ev.code, gState.mode == GATE_MANUAL ? "MANUAL" : "AUTO");
          notifyStatus = true;
          break;
        case EV_GATE_TIMEOUT:
          returnTimeout = true;
          break;
      }
    }

    // ESP A data too old (asleep too long, offline, WiFi down) -> UNKNOWN
    if (gState.espALevel != A_UNKNOWN && millis() - gState.espALastMs > ESPA_STALE_MS) {
      gState.espALevel = A_UNKNOWN;
      snprintf(alertLevel, sizeof(alertLevel), "INFO");
      snprintf(alertText, sizeof(alertText), "No data from ESP A - using local sensors only");
    }
    ALevel a = gState.espALevel;

    // Combined alert: float switch has top priority
    AlertLevel newAlert = gState.floatOverflow ? ALERT_OVERFLOW : gState.sensorLevel;
    if (newAlert != gState.alert) {
      if (newAlert > gState.alert) gState.silenced = false;   // worse -> un-mute
      safePrintf("[CTRL] Alert %s -> %s", alertName(gState.alert), alertName(newAlert));
      snprintf(alertLevel, sizeof(alertLevel), "%s", alertName(newAlert));
      switch (newAlert) {
        case ALERT_OVERFLOW:  snprintf(alertText, sizeof(alertText), "OVERFLOW: water at the top of the floodgate!"); break;
        case ALERT_FULL:      snprintf(alertText, sizeof(alertText), "FULL: flood may reach public areas"); break;
        case ALERT_SECONDARY: snprintf(alertText, sizeof(alertText), "Secondary warning: water rising at the floodgate"); break;
        default:              snprintf(alertText, sizeof(alertText), "Floodgate area back to normal"); break;
      }
      gState.alert = newAlert;
      notifyStatus = true;
    }

    // Gate decision
    bool want;
    if (gState.mode == GATE_MANUAL) {
      want = gState.manualGateActive;
      // Safety: in RELEASE mode an overflow always opens the gate, even in manual
      if (gState.floatOverflow) want = true;
      xTimerStop(gGateTimer, 0);
      returnTimeout = false;
    } else {
      want = decideGateRelease(a, gState.sensorLevel, gState.floatOverflow,
                               gState.gateActive, returnTimeout);
      // ALTERNATIVE (blocking gate): use this line instead of the one above
      // want = decideGateBlocking(a, gState.sensorLevel, gState.floatOverflow, gState.gateActive, returnTimeout);
    }

    bool gateChanged = want != gState.gateActive;
    gState.gateActive = want;

    // Buzzer pattern
    BuzzerPattern p = BUZ_OFF;
    if      (gState.alert == ALERT_OVERFLOW)                        p = BUZ_CONTINUOUS;
    else if (gState.alert == ALERT_FULL || gState.gateActive)       p = BUZ_FAST;
    else if (gState.alert == ALERT_SECONDARY || a == A_DANGER)      p = BUZ_SLOW;
    if (gState.silenced) p = BUZ_OFF;
    if (p != gState.buzzer) notifyStatus = true;
    gState.buzzer = p;

    AlertLevel ledAlert = gState.alert;
    xSemaphoreGive(gStateMutex);

    // Print the main values so the system can be monitored in the Serial Monitor.
    if (got == pdTRUE && ev.type == EV_SENSOR) {
      if (!gState.sensorOk) safePrintf("Sensor reading failed");
      safePrintf("Distance: %.2f cm | Water level: %.2f cm | Gate: %s",
                 gState.distanceCm, gState.waterLevelCm, want ? "OPEN" : "CLOSED");
    }

    // Outputs (outside the mutex: no long work while holding it)
    if (gateChanged) {
      int target = want ? GATE_OPEN : GATE_CLOSED;
      xQueueOverwrite(gServoQueue, &target);                   // only the newest target matters
      safePrintf("[CTRL] Gate -> %s", want ? GATE_ACTIVE_LABEL : GATE_REST_LABEL);
      char t[96];
      snprintf(t, sizeof(t), "Floodgate %s", want ? GATE_ACTIVE_LABEL : GATE_REST_LABEL);
      postAlert("GATE", t);
      notifyStatus = true;
    }
    applyBuzzer(p);
    applyLeds(ledAlert, want, a);
    if (alertText[0]) postAlert(alertLevel, alertText);
    if (notifyStatus) xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
  }
}

static void servoTask(void*) {
  int current = GATE_CLOSED;
  servoWriteAngle(current);
  for (;;) {
    int target;
    if (xQueueReceive(gServoQueue, &target, portMAX_DELAY) != pdTRUE) continue;
    while (current != target) {
      int step = (target > current) ? SERVO_STEP_DEG : -SERVO_STEP_DEG;
      if (abs(target - current) < SERVO_STEP_DEG) step = target - current;
      current += step;
      servoWriteAngle(current);
      gServoAngle = current;
      vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
      int newer;
      if (xQueueReceive(gServoQueue, &newer, 0) == pdTRUE) target = newer;   // changed mid-move
    }
    safePrintf("[SERVO] At %d°", current);
    xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
  }
}

static void mqttTask(void*) {
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(640);

  if (connectWiFi()) connectMqtt();

  uint32_t lastRetry = millis();
  for (;;) {
    if (millis() - lastRetry > 5000) {
      if (WiFi.status() != WL_CONNECTED) {
        lastRetry = millis();
        WiFi.reconnect();
      } else if (!mqtt.connected()) {
        lastRetry = millis();
        connectMqtt();
      }
    }
    mqtt.loop();

    AlertMsg m;
    while (xQueueReceive(gPubQueue, &m, 0) == pdTRUE) {
      safePrintf("[ALERT] %s: %s", m.level, m.text);
      publishAlert(m);
    }

    uint32_t bits = 0;
    if (xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(20)) == pdTRUE) {
      if (bits & NOTIFY_PUBLISH_STATUS) publishStatus();
    }
  }
}

//  Setup
void setup() {
  setCpuFrequencyMhz(CPU_FREQ_MHZ);
  Serial.begin(115200);
  delay(100);

  // The ultrasonic sensor sends a trigger signal and receives the echo signal.
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FLOAT_PIN, INPUT_PULLUP);

  // LEDs and buzzer are outputs because the ESP32 controls when they turn on.
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);

  buzzerWrite(false);
  servoInit();

  Serial.println("Floodgate prototype started");

  gStateMutex  = xSemaphoreCreateMutex();
  gSerialMutex = xSemaphoreCreateMutex();
  gFloatSem    = xSemaphoreCreateBinary();
  gEventQueue  = xQueueCreate(EVENT_QUEUE_LEN, sizeof(ControlEvent));
  gServoQueue  = xQueueCreate(1, sizeof(int));                 // length 1 -> xQueueOverwrite
  gPubQueue    = xQueueCreate(PUB_QUEUE_LEN, sizeof(AlertMsg));
  gStatusTimer = xTimerCreate("status", pdMS_TO_TICKS(STATUS_PERIOD_MS),    pdTRUE,  nullptr, statusTimerCb);
  gBuzzerTimer = xTimerCreate("buzzer", pdMS_TO_TICKS(BEEP_SLOW_MS),        pdTRUE,  nullptr, buzzerTimerCb);
  gGateTimer   = xTimerCreate("gate",   pdMS_TO_TICKS(RETURN_DELAY), pdFALSE, nullptr, gateTimerCb);

  if (!gStateMutex || !gSerialMutex || !gFloatSem || !gEventQueue || !gServoQueue ||
      !gPubQueue || !gStatusTimer || !gBuzzerTimer || !gGateTimer) {
    Serial.println("[BOOT] FATAL: could not allocate RTOS objects, restarting");
    delay(1000);
    ESP.restart();
  }

  memset(&gState, 0, sizeof(gState));
  gState.distanceCm   = -1;
  gState.waterLevelCm = -1;
  gState.sensorLevel  = ALERT_NORMAL;
  gState.alert        = ALERT_NORMAL;
  gState.espALevel    = A_UNKNOWN;
  gState.espADistance = -1;
  gState.mode         = GATE_AUTO;
  gState.gateActive   = false;
  gState.buzzer       = BUZ_OFF;

  safePrintf("\n===== ESP B Floodgate | CPU %lu MHz | gate rest %d°, active %d° =====",
             (unsigned long)getCpuFrequencyMhz(), GATE_CLOSED, GATE_OPEN);

  xTaskCreatePinnedToCore(mqttTask,    "MqttTask",    6144, nullptr, 1, &gMqttTaskHandle,    0);
  xTaskCreatePinnedToCore(controlTask, "ControlTask", 4096, nullptr, 3, &gControlTaskHandle, 1);
  xTaskCreatePinnedToCore(servoTask,   "ServoTask",   2048, nullptr, 3, &gServoTaskHandle,   1);
  xTaskCreatePinnedToCore(sensorTask,  "SensorTask",  3072, nullptr, 2, &gSensorTaskHandle,  1);
  xTaskCreatePinnedToCore(floatTask,   "FloatTask",   2048, nullptr, 4, &gFloatTaskHandle,   1);

  attachInterrupt(digitalPinToInterrupt(FLOAT_PIN), floatIsr, CHANGE);
  xTimerStart(gStatusTimer, 0);
}

void loop() {
  vTaskDelete(nullptr);
}