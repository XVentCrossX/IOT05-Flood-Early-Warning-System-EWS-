#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "esp_sleep.h"
#include <stdarg.h>

// WiFi login, this is just placeholder tho. Re-put the newest SSID/Password used when testing.
#define WIFI_SSID     "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// Pins for the ultrasonic sensor and LEDs
#define PIN_TRIG        19
#define PIN_ECHO        18
#define PIN_LED_GREEN   25
#define PIN_LED_YELLOW  26
#define PIN_LED_RED     27

// Set Water Warning level
#define SENSOR_HEIGHT_CM     40.0f
#define WARNING_DISTANCE_CM  25.0f
#define DANGER_DISTANCE_CM   15.0f
#define HYSTERESIS_CM         1.5f

// Set Sensor Treshold limit
#define MIN_VALID_CM          2.0f
#define MAX_VALID_CM        400.0f
#define ECHO_TIMEOUT_US     30000UL
#define ULTRASONIC_SAMPLES        5

// Water checker how often
#define SENSOR_PERIOD_MS      500

// How often the status is sent to Node-RED
#define STATUS_PERIOD_MS     2000

// Set CPU speed and sleep timing
#define CPU_FREQ_MHZ           80
#define SAFE_HOLD_MS         8000
#define SLEEP_CMD_HOLD_MS    3000
#define AUTO_SLEEP_S           20
#define SLEEP_MODE_S           60

// Max wait for MQTT before sleeping, and WiFi connect timeout
#define NET_WAIT_MAX_MS     15000
#define WIFI_TIMEOUT_MS     10000

// MQTT broker and topics
#define MQTT_BROKER   "broker.hivemq.com"
#define MQTT_PORT     1883
#define TOPIC_BASE    "iotfinpro/group05/flood"
#define TOPIC_A_STATUS  TOPIC_BASE "/espA/status"
#define TOPIC_A_CMD     TOPIC_BASE "/espA/cmd"
#define TOPIC_A_ONLINE  TOPIC_BASE "/espA/online"

// Water level and alarm
enum WaterLevel : uint8_t { LEVEL_SAFE = 0, LEVEL_WARNING = 1, LEVEL_DANGER = 2 };
enum NodeMode   : uint8_t { MODE_AUTO = 0, MODE_AWAKE = 1, MODE_SLEEP = 2 };

// One sensor reading, sent from the sensor task to the logic task
struct SensorReading {
  float    distanceCm;
  bool     valid;
  uint32_t timestampMs;
};

// Shared data between tasks (protected by a mutex)
struct SystemState {
  float      distanceCm;
  float      waterLevelCm;
  bool       sensorOk;
  WaterLevel level;
  NodeMode   mode;
  bool       sleeping;
};

// Signals to wake up the MQTT task
static const uint32_t NOTIFY_PUBLISH_STATUS = (1UL << 0);
static const uint32_t NOTIFY_GO_SLEEP       = (1UL << 1);

// Keep all data count through sleep mode
RTC_DATA_ATTR static uint32_t rtcBootCount = 0;
RTC_DATA_ATTR static uint8_t  rtcMode      = MODE_AUTO;
RTC_DATA_ATTR static uint8_t  rtcLastLevel = LEVEL_SAFE;

// Current state and wake reason
static SystemState gState;
static const char* gWakeReason = "POWER_ON";

// Network status flags
static volatile bool gNetAttemptDone = false;
static volatile bool gMqttUp = false;

// FreeRTOS queue, mutexes, semaphores and software timers
static QueueHandle_t     gSensorQueue  = nullptr;
static SemaphoreHandle_t gStateMutex   = nullptr;
static SemaphoreHandle_t gSerialMutex  = nullptr;
static SemaphoreHandle_t gSleepSem     = nullptr;
static SemaphoreHandle_t gMqttDoneSem  = nullptr;
static TimerHandle_t     gStatusTimer  = nullptr;
static TimerHandle_t     gSleepTimer   = nullptr;

// Task handles
static TaskHandle_t gMqttTaskHandle   = nullptr;
static TaskHandle_t gSensorTaskHandle = nullptr;
static TaskHandle_t gLogicTaskHandle  = nullptr;
static TaskHandle_t gPowerTaskHandle  = nullptr;

// WiFi and MQTT client
static WiFiClient   wifiClient;
static PubSubClient mqtt(wifiClient);

static const uint8_t SENSOR_QUEUE_LEN = 5;

// Handle Serial output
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

// Status names
static const char* levelName(WaterLevel l) {
  switch (l) {
    case LEVEL_WARNING: return "WARNING";
    case LEVEL_DANGER:  return "DANGER";
    default:            return "SAFE";
  }
}

static const char* modeName(NodeMode m) {
  switch (m) {
    case MODE_AWAKE: return "AWAKE";
    case MODE_SLEEP: return "SLEEP";
    default:         return "AUTO";
  }
}

static const char* wakeReasonName(esp_sleep_wakeup_cause_t c) {
  switch (c) {
    case ESP_SLEEP_WAKEUP_TIMER:     return "TIMER";
    case ESP_SLEEP_WAKEUP_UNDEFINED: return "POWER_ON";
    default:                         return "OTHER";
  }
}

// Round to 1 decimal
static float round1(float v) { return roundf(v * 10.0f) / 10.0f; }

// Converting echo time into CM so it can read distance
static float readDistanceOnce() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1.0f;
  float cm = (us * 0.0343f) / 2.0f;
  if (cm < MIN_VALID_CM || cm > MAX_VALID_CM) return -1.0f;
  return cm;
}

// Check the reading multiple and sort the valid results to return the value so it can be accurate
static bool readDistanceMedian(float& out) {
  float s[ULTRASONIC_SAMPLES];
  int n = 0;
  for (int i = 0; i < ULTRASONIC_SAMPLES; i++) {
    float d = readDistanceOnce();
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

// Check distance with the treshold and use hysteresis to prevent them from rapidly flickering when they switching Near treshold rapidly
static WaterLevel classify(float d, WaterLevel prev) {
  if (d <= DANGER_DISTANCE_CM) return LEVEL_DANGER;
  if (prev == LEVEL_DANGER && d <= DANGER_DISTANCE_CM + HYSTERESIS_CM) return LEVEL_DANGER;
  if (d <= WARNING_DISTANCE_CM) return LEVEL_WARNING;
  if (prev >= LEVEL_WARNING && d <= WARNING_DISTANCE_CM + HYSTERESIS_CM) return LEVEL_WARNING;
  return LEVEL_SAFE;
}

// Turn on led according to the water level
static void setLeds(bool g, bool y, bool r) {
  digitalWrite(PIN_LED_GREEN,  g ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, y ? HIGH : LOW);
  digitalWrite(PIN_LED_RED,    r ? HIGH : LOW);
}

static void showLevelOnLeds(WaterLevel l) {
  setLeds(l == LEVEL_SAFE, l == LEVEL_WARNING, l == LEVEL_DANGER);
}

// Sleep depending on the mode and danger level
static bool sleepAllowed(NodeMode m, WaterLevel l) {
  if (m == MODE_AWAKE) return false;
  if (m == MODE_SLEEP) return l != LEVEL_DANGER;
  return l == LEVEL_SAFE;
}

// Sleep timer when can sleep
static void evaluateSleepLocked() {
  bool allowed = sleepAllowed(gState.mode, gState.level);
  if (!allowed) {
    if (xTimerIsTimerActive(gSleepTimer)) xTimerStop(gSleepTimer, 0);
    return;
  }
  TickType_t want = pdMS_TO_TICKS(gState.mode == MODE_SLEEP ? SLEEP_CMD_HOLD_MS : SAFE_HOLD_MS);
  if (!xTimerIsTimerActive(gSleepTimer) || xTimerGetPeriod(gSleepTimer) != want) {
    xTimerChangePeriod(gSleepTimer, want, 0);
  }
}

// Timer: send the status regularly
static void statusTimerCb(TimerHandle_t) {
  if (gMqttTaskHandle) xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
}

// Timer: tell the power task it can sleep
static void sleepTimerCb(TimerHandle_t) {
  xSemaphoreGive(gSleepSem);
}

// Send the status to Node-RED as JSON
static void publishStatus() {
  if (!mqtt.connected()) return;

  SystemState s;
  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  s = gState;
  xSemaphoreGive(gStateMutex);

  JsonDocument doc;
  doc["node"]           = "A";
  doc["distance_cm"]    = s.sensorOk ? round1(s.distanceCm) : -1;
  doc["water_level_cm"] = s.sensorOk ? round1(s.waterLevelCm) : -1;
  doc["sensor_ok"]      = s.sensorOk;
  doc["level"]          = levelName(s.level);
  doc["mode"]           = modeName(s.mode);
  doc["state"]          = s.sleeping ? "SLEEPING" : "ACTIVE";
  doc["boot"]           = rtcBootCount;
  doc["wake"]           = gWakeReason;
  doc["rssi"]           = WiFi.RSSI();
  doc["uptime_s"]       = millis() / 1000;
  doc["heap_free"]      = ESP.getFreeHeap();
  JsonObject stack = doc["stack_free"].to<JsonObject>();
  stack["sensor"] = uxTaskGetStackHighWaterMark(gSensorTaskHandle);
  stack["logic"]  = uxTaskGetStackHighWaterMark(gLogicTaskHandle);
  stack["mqtt"]   = uxTaskGetStackHighWaterMark(gMqttTaskHandle);
  stack["power"]  = uxTaskGetStackHighWaterMark(gPowerTaskHandle);

  char buf[448];
  size_t n = serializeJson(doc, buf, sizeof(buf));
  mqtt.publish(TOPIC_A_STATUS, (const uint8_t*)buf, n, true);
}

// Check the AUTO AWAKE SLEEP from the dashboard and activate them accordingly
static void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  char cmd[16] = {0};
  unsigned int n = 0;
  for (unsigned int i = 0; i < len && n < sizeof(cmd) - 1; i++) {
    char c = (char)payload[i];
    if (c == ' ' || c == '\r' || c == '\n' || c == '"') continue;
    cmd[n++] = toupper((unsigned char)c);
  }
  if (strcmp(topic, TOPIC_A_CMD) != 0 || n == 0) return;

  NodeMode newMode;
  if      (strcmp(cmd, "AUTO") == 0)                                 newMode = MODE_AUTO;
  else if (strcmp(cmd, "AWAKE") == 0 || strcmp(cmd, "WAKE") == 0)    newMode = MODE_AWAKE;
  else if (strcmp(cmd, "SLEEP") == 0)                                newMode = MODE_SLEEP;
  else { safePrintf("[MQTT] Unknown command '%s'", cmd); return; }

  xSemaphoreTake(gStateMutex, portMAX_DELAY);
  bool changed = gState.mode != newMode;
  gState.mode = newMode;
  evaluateSleepLocked();
  xSemaphoreGive(gStateMutex);
  rtcMode = newMode;

  if (changed) safePrintf("[MQTT] Mode -> %s", modeName(newMode));
  xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
}

// Connect to WiFi
static bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  safePrintf("[WiFi] Connecting to %s ...", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT_MS) {
    vTaskDelay(pdMS_TO_TICKS(200));
  }
  // WiFi Status
  if (WiFi.status() == WL_CONNECTED) {
    safePrintf("[WiFi] Connected, IP %s, RSSI %d", WiFi.localIP().toString().c_str(), WiFi.RSSI());
    return true;
  }
  safePrintf("[WiFi] Timeout - running offline (LEDs still work)");
  return false;
}

// Connect to the MQTT broker
static bool connectMqtt() {
  char clientId[32];
  snprintf(clientId, sizeof(clientId), "espA-%08lX", (unsigned long)(ESP.getEfuseMac() & 0xFFFFFFFF));
  safePrintf("[MQTT] Connecting to %s as %s ...", MQTT_BROKER, clientId);
  if (!mqtt.connect(clientId, nullptr, nullptr, TOPIC_A_ONLINE, 1, true, "offline")) {
    safePrintf("[MQTT] Failed, rc=%d", mqtt.state());
    return false;
  }
  mqtt.publish(TOPIC_A_ONLINE, "online", true);
  mqtt.subscribe(TOPIC_A_CMD, 1);
  gMqttUp = true;
  safePrintf("[MQTT] Connected, subscribed to %s", TOPIC_A_CMD);
  publishStatus();
  return true;
}

// Task: read the sensor and send the reading to the queue
static void sensorTask(void*) {
  for (;;) {
    SensorReading r;
    r.valid       = readDistanceMedian(r.distanceCm);
    r.timestampMs = millis();
    if (!r.valid) r.distanceCm = -1.0f;
    if (xQueueSend(gSensorQueue, &r, pdMS_TO_TICKS(10)) != pdTRUE) {
      safePrintf("[SENSOR] Queue full, reading dropped");
    }
    vTaskDelay(pdMS_TO_TICKS(SENSOR_PERIOD_MS));
  }
}

// Update LED depending on water distacne and height calculations allowing classifications
static void logicTask(void*) {
  for (;;) {
    SensorReading r;
    if (xQueueReceive(gSensorQueue, &r, portMAX_DELAY) != pdTRUE) continue;

    xSemaphoreTake(gStateMutex, portMAX_DELAY);
    WaterLevel prev = gState.level;
    gState.sensorOk = r.valid;
    if (r.valid) {
      gState.distanceCm   = r.distanceCm;
      float lvl           = SENSOR_HEIGHT_CM - r.distanceCm;
      gState.waterLevelCm = lvl < 0 ? 0 : lvl;
      gState.level        = classify(r.distanceCm, prev);
    }
    WaterLevel now = gState.level;
    evaluateSleepLocked();
    xSemaphoreGive(gStateMutex);

    rtcLastLevel = now;
    showLevelOnLeds(now);

    if (r.valid) safePrintf("[LOGIC] %.1f cm -> %s", r.distanceCm, levelName(now));
    else         safePrintf("[LOGIC] Sensor read failed (check wiring / divider)");

    if (now != prev) {
      safePrintf("[LOGIC] Level change %s -> %s", levelName(prev), levelName(now));
      xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
    }
  }
}

// Task: keep WiFi/MQTT connected and send the status
static void mqttTask(void*) {
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setBufferSize(512);

  if (connectWiFi()) connectMqtt();
  gNetAttemptDone = true;

  uint32_t lastRetry = millis();
  for (;;) {
    if (millis() - lastRetry > 2000) {
      if (WiFi.status() != WL_CONNECTED) {
        lastRetry = millis();
        WiFi.reconnect();
      } else if (!mqtt.connected()) {
        lastRetry = millis();
        connectMqtt();
      }
    }
    mqtt.loop();

    uint32_t bits = 0;
    if (xTaskNotifyWait(0, UINT32_MAX, &bits, pdMS_TO_TICKS(20)) == pdTRUE) {
      if (bits & NOTIFY_PUBLISH_STATUS) publishStatus();
      if (bits & NOTIFY_GO_SLEEP) {
        publishStatus();
        if (mqtt.connected()) {
          mqtt.publish(TOPIC_A_ONLINE, "sleeping", true);
          mqtt.loop();
          vTaskDelay(pdMS_TO_TICKS(100));
          mqtt.disconnect();
        }
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        xSemaphoreGive(gMqttDoneSem);
        vTaskSuspend(nullptr);
      }
    }
  }
}

// Set up before deep sleep turning LED off and saving modes until waken up
static void powerTask(void*) {
  for (;;) {
    xSemaphoreTake(gSleepSem, portMAX_DELAY);

    // Wait for MQTT so the dashboard gets the last reading
    while (!gMqttUp && millis() < NET_WAIT_MAX_MS) vTaskDelay(pdMS_TO_TICKS(100));
    if (gMqttUp) {
      xTaskNotify(gMqttTaskHandle, NOTIFY_PUBLISH_STATUS, eSetBits);
      vTaskDelay(pdMS_TO_TICKS(1000));
    } else {
      safePrintf("[POWER] No MQTT after %lu ms - sleeping without reporting", (unsigned long)NET_WAIT_MAX_MS);
    }

    xSemaphoreTake(gStateMutex, portMAX_DELAY);
    bool allowed = sleepAllowed(gState.mode, gState.level);
    if (allowed) gState.sleeping = true;
    NodeMode mode = gState.mode;
    xSemaphoreGive(gStateMutex);

    if (!allowed) { safePrintf("[POWER] Sleep cancelled (mode/level changed)"); continue; }

    uint32_t sleepS = (mode == MODE_SLEEP) ? SLEEP_MODE_S : AUTO_SLEEP_S;
    safePrintf("[POWER] Going to deep sleep for %lu s (mode %s)", (unsigned long)sleepS, modeName(mode));

    xTimerStop(gStatusTimer, 0);
    xTaskNotify(gMqttTaskHandle, NOTIFY_GO_SLEEP, eSetBits);
    xSemaphoreTake(gMqttDoneSem, pdMS_TO_TICKS(3000));

    setLeds(false, false, false);
    rtcMode = mode;
    esp_sleep_enable_timer_wakeup((uint64_t)sleepS * 1000000ULL);
    Serial.flush();
    esp_deep_sleep_start();
  }
}

// Activations when set up for pins and values
void setup() {
  setCpuFrequencyMhz(CPU_FREQ_MHZ);
  Serial.begin(115200);
  delay(100);

  rtcBootCount++;
  gWakeReason = wakeReasonName(esp_sleep_get_wakeup_cause());

  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_LED_YELLOW, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  digitalWrite(PIN_TRIG, LOW);
  setLeds(false, false, false);

  // Create the queue, mutexes, semaphores and timers
  gStateMutex  = xSemaphoreCreateMutex();
  gSerialMutex = xSemaphoreCreateMutex();
  gSleepSem    = xSemaphoreCreateBinary();
  gMqttDoneSem = xSemaphoreCreateBinary();
  gSensorQueue = xQueueCreate(SENSOR_QUEUE_LEN, sizeof(SensorReading));
  gStatusTimer = xTimerCreate("status", pdMS_TO_TICKS(STATUS_PERIOD_MS), pdTRUE,  nullptr, statusTimerCb);
  gSleepTimer  = xTimerCreate("sleep",  pdMS_TO_TICKS(SAFE_HOLD_MS),     pdFALSE, nullptr, sleepTimerCb);

  if (!gStateMutex || !gSerialMutex || !gSleepSem || !gMqttDoneSem ||
      !gSensorQueue || !gStatusTimer || !gSleepTimer) {
    Serial.println("[BOOT] FATAL: could not allocate RTOS objects, restarting");
    delay(1000);
    ESP.restart();
  }

  gState.distanceCm   = -1;
  gState.waterLevelCm = -1;
  gState.sensorOk     = false;
  gState.level        = (WaterLevel)rtcLastLevel;
  gState.mode         = (NodeMode)rtcMode;
  gState.sleeping     = false;

  safePrintf("\n===== ESP A Water Detection | boot #%lu | wake: %s | mode: %s | CPU %lu MHz =====",
             (unsigned long)rtcBootCount, gWakeReason, modeName(gState.mode),
             (unsigned long)getCpuFrequencyMhz());

  // Start the tasks
  xTaskCreatePinnedToCore(mqttTask,   "MqttTask",   6144, nullptr, 1, &gMqttTaskHandle,   0);
  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 3072, nullptr, 2, &gSensorTaskHandle, 1);
  xTaskCreatePinnedToCore(logicTask,  "LogicTask",  4096, nullptr, 3, &gLogicTaskHandle,  1);
  xTaskCreatePinnedToCore(powerTask,  "PowerTask",  3072, nullptr, 4, &gPowerTaskHandle,  1);

  xTimerStart(gStatusTimer, 0);
}

// Everything runs in FreeRTOS tasks, thus the loop is not used
void loop() {
  vTaskDelete(nullptr);
}