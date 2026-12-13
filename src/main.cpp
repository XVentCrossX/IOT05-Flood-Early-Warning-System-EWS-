#include <Arduino.h>
#include <esp_sleep.h>
#include <stdarg.h>
#include <ctype.h>
#include <string.h>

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

// Set CPU speed and sleep timing
#define CPU_FREQ_MHZ           80
#define SAFE_HOLD_MS         8000
#define SLEEP_CMD_HOLD_MS    3000
#define AUTO_SLEEP_S           20
#define SLEEP_MODE_S           60

// Water level and alarm
enum WaterLevel : uint8_t { LEVEL_SAFE = 0, LEVEL_WARNING = 1, LEVEL_DANGER = 2 };
enum NodeMode   : uint8_t { MODE_AUTO = 0, MODE_AWAKE = 1, MODE_SLEEP = 2 };

struct SystemState {
  float distanceCm;
  float waterLevelCm;
  bool sensorOk;
  WaterLevel level;
  NodeMode mode;
};

// Keep all data count through sleep mode
RTC_DATA_ATTR static uint32_t rtcBootCount = 0;
RTC_DATA_ATTR static uint8_t rtcMode = MODE_AUTO;
RTC_DATA_ATTR static uint8_t rtcLastLevel = LEVEL_SAFE;

static SystemState gState;
static const char* gWakeReason = "POWER_ON";
static uint32_t lastSensorMs = 0;
static uint32_t sleepStartedMs = 0;
static bool sleepTimerActive = false;
static char serialCommand[16];
static uint8_t serialCommandLength = 0;

// Handle Seriel output
static void safePrintf(const char* fmt, ...) {
  char buf[192];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.println(buf);
}

// Status names
static const char* levelName(WaterLevel l) {
  switch (l) {
    case LEVEL_WARNING: return "WARNING";
    case LEVEL_DANGER: return "DANGER";
    default: return "SAFE";
  }
}

static const char* modeName(NodeMode m) {
  switch (m) {
    case MODE_AWAKE: return "AWAKE";
    case MODE_SLEEP: return "SLEEP";
    default: return "AUTO";
  }
}

static const char* wakeReasonName(esp_sleep_wakeup_cause_t c) {
  switch (c) {
    case ESP_SLEEP_WAKEUP_TIMER: return "TIMER";
    case ESP_SLEEP_WAKEUP_UNDEFINED: return "POWER_ON";
    default: return "OTHER";
  }
}

static float round1(float v) {
  return roundf(v * 10.0f) / 10.0f;
}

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
    delay(30);
  }
  if (n < (ULTRASONIC_SAMPLES / 2 + 1)) return false;
  for (int i = 1; i < n; i++) {
    float k = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > k) {
      s[j + 1] = s[j];
      j--;
    }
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
  digitalWrite(PIN_LED_GREEN, g ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, y ? HIGH : LOW);
  digitalWrite(PIN_LED_RED, r ? HIGH : LOW);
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

// Saving mode allowing to be active after deep sleep
static void setMode(NodeMode newMode) {
  bool changed = gState.mode != newMode;
  gState.mode = newMode;
  rtcMode = newMode;
  sleepTimerActive = false;
  if (changed) safePrintf("[MODE] Mode -> %s", modeName(newMode));
}

// Check AUTO AWAKE SLEEP from the seriel monitor and activate them accordingly
static void handleSerialCommands() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      serialCommand[serialCommandLength] = '\0';
      if (strcmp(serialCommand, "AUTO") == 0) {
        setMode(MODE_AUTO);
      } else if (strcmp(serialCommand, "AWAKE") == 0 || strcmp(serialCommand, "WAKE") == 0) {
        setMode(MODE_AWAKE);
      } else if (strcmp(serialCommand, "SLEEP") == 0) {
        setMode(MODE_SLEEP);
      } else if (serialCommandLength > 0) {
        safePrintf("[MODE] Unknown command: %s", serialCommand);
      }
      serialCommandLength = 0;
      continue;
    }
    if (serialCommandLength < sizeof(serialCommand) - 1) {
      serialCommand[serialCommandLength++] = (char)toupper((unsigned char)c);
    } else {
      serialCommandLength = 0;
    }
  }
}

// Update LED depending on water distacne and height calculations allowing classifications
static void updateSensor() {
  float distance = -1.0f;
  bool valid = readDistanceMedian(distance);
  WaterLevel previousLevel = gState.level;
  gState.sensorOk = valid;

  if (valid) {
    gState.distanceCm = distance;
    float waterLevel = SENSOR_HEIGHT_CM - distance;
    gState.waterLevelCm = waterLevel < 0 ? 0 : waterLevel;
    gState.level = classify(distance, previousLevel);
  }

  WaterLevel currentLevel = gState.level;
  rtcLastLevel = currentLevel;
  showLevelOnLeds(currentLevel);

  if (valid) {
    safePrintf("[SENSOR] Distance: %.1f cm | Water level: %.1f cm | %s", round1(gState.distanceCm), round1(gState.waterLevelCm), levelName(currentLevel));
  } else {
    safePrintf("[SENSOR] Reading failed (check wiring / voltage divider)");
  }

  if (currentLevel != previousLevel) {
    safePrintf("[LEVEL] Change: %s -> %s", levelName(previousLevel), levelName(currentLevel));
  }
}

// Sleep timer when can sleep
static void updateSleepTimer() {
  if (!sleepAllowed(gState.mode, gState.level)) {
    sleepTimerActive = false;
    return;
  }

  if (!sleepTimerActive) {
    sleepStartedMs = millis();
    sleepTimerActive = true;
  }
}

// Set up before deep sleep turning LED off and saving modes until waken up 
static void enterDeepSleep() {
  uint32_t sleepS = (gState.mode == MODE_SLEEP) ? SLEEP_MODE_S : AUTO_SLEEP_S;
  safePrintf("[POWER] Going to deep sleep for %lu s (mode %s)", (unsigned long)sleepS, modeName(gState.mode));
  setLeds(false, false, false);
  rtcMode = gState.mode;
  Serial.flush();
  esp_sleep_enable_timer_wakeup((uint64_t)sleepS * 1000000ULL);
  esp_deep_sleep_start();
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

  if (rtcMode > MODE_SLEEP) rtcMode = MODE_AUTO;
  if (rtcLastLevel > LEVEL_DANGER) rtcLastLevel = LEVEL_SAFE;

  gState.distanceCm = -1;
  gState.waterLevelCm = -1;
  gState.sensorOk = false;
  gState.level = (WaterLevel)rtcLastLevel;
  gState.mode = (NodeMode)rtcMode;

  safePrintf("\n===== ESP A Water Detection | boot #%lu | wake: %s | mode: %s | CPU %lu MHz =====", (unsigned long)rtcBootCount, gWakeReason, modeName(gState.mode), (unsigned long)getCpuFrequencyMhz());
  safePrintf("[SERIAL] Enter AUTO, AWAKE, or SLEEP to change the operating mode.");
  lastSensorMs = millis() - SENSOR_PERIOD_MS;
}

// Loop for command sensor and sleep
void loop() {
  handleSerialCommands();

  if (millis() - lastSensorMs >= SENSOR_PERIOD_MS) {
    lastSensorMs = millis();
    updateSensor();
  }

  updateSleepTimer();

  if (sleepTimerActive) {
    uint32_t holdMs = (gState.mode == MODE_SLEEP) ? SLEEP_CMD_HOLD_MS : SAFE_HOLD_MS;
    if (millis() - sleepStartedMs >= holdMs && sleepAllowed(gState.mode, gState.level)) {
      enterDeepSleep();
    }
  }

  delay(5);
}
