
#include <Arduino.h>
#include <ESP32Servo.h>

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

// Gate positions
// The servo uses different angles to move the gate between its two positions.
// These values can be adjusted after testing the real gate mechanism.
const int GATE_CLOSED = 0;
const int GATE_OPEN = 90;

// Timing
// The sensor is checked twice per second instead of reading it continuously.
// The gate waits before closing so it does not move as soon as the water drops slightly.
const unsigned long SENSOR_DELAY = 500;
const unsigned long RETURN_DELAY = 10000;

Servo gateServo;

// These variables keep the latest sensor and gate information available to the functions.
// A distance of -1 is used when the sensor does not return a valid measurement.
float distanceCm = -1;
float waterLevel = 0;

bool sensorWorking = false;
bool overflow = false;
bool gateOpen = false;

// Store when the water first becomes low enough for the gate to close.
// lastRead makes sure the main sensor update follows SENSOR_DELAY.
unsigned long lowWaterSince = 0;
unsigned long lastRead = 0;

// Get the distance between the sensor and the water.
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

// Update the water level using the latest sensor reading.
void updateSensor() {
  distanceCm = readDistance();
  // A positive distance means the sensor returned a usable reading.
  sensorWorking = distanceCm > 0;

  if (sensorWorking) {
    // Subtract the measured gap from the sensor height to estimate water depth.
    waterLevel = SENSOR_HEIGHT - distanceCm;

    // The water level should not become negative if the channel is nearly empty.
    if (waterLevel < 0) {
      waterLevel = 0;
    }
  }
}

// Check whether the float switch has detected overflow.
void checkFloatSwitch() {
  // INPUT_PULLUP makes the pin read LOW when the switch closes to ground.
  // This gives the system a second way to detect dangerous water conditions.
  overflow = digitalRead(FLOAT_PIN) == LOW;
}

// Decide whether the gate should open or return to its closed position.
void updateGate() {
  // Overflow opens the gate immediately, even if the distance sensor is not working.
  bool shouldOpen = overflow;

  // The full-level threshold is treated as the point where the gate must open.
  if (sensorWorking && distanceCm <= FULL_LEVEL) {
    shouldOpen = true;
  }

  // Print a warning before the water reaches the full-level threshold.
  if (sensorWorking && distanceCm <= WARNING_LEVEL) {
    Serial.println("Water level warning");
  }

  if (shouldOpen) {
    gateOpen = true;
    // Reset the timer because the water is no longer safe for closing.
    lowWaterSince = 0;
  }
  else if (gateOpen && sensorWorking && distanceCm > WARNING_LEVEL) {
    // Start the return timer only once, when the water first becomes low.
    if (lowWaterSince == 0) {
      lowWaterSince = millis();
    }

    // Keeping the gate open for this period helps prevent repeated opening and closing.
    if (millis() - lowWaterSince >= RETURN_DELAY) {
      gateOpen = false;
      lowWaterSince = 0;
    }
  }

  // Report a failed reading so it can be noticed during testing.
  if (!sensorWorking && !overflow) {
    Serial.println("Sensor reading failed");
  }

  // Send the selected position to the servo after the gate decision is made.
  gateServo.write(gateOpen ? GATE_OPEN : GATE_CLOSED);
}

// Turn on the LED and buzzer based on the current water condition.
void updateIndicators() {
  // Turn everything off first so the previous condition does not stay displayed.
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(YELLOW_LED, LOW);
  digitalWrite(RED_LED, LOW);

  // Red and the buzzer indicate the highest-risk condition and need attention.
  if (overflow || (sensorWorking && distanceCm <= FULL_LEVEL)) {
    digitalWrite(RED_LED, HIGH);
    digitalWrite(BUZZER_PIN, HIGH);
  }
  // Yellow gives an earlier warning while the water is rising.
  else if (sensorWorking && distanceCm <= WARNING_LEVEL) {
    digitalWrite(YELLOW_LED, HIGH);
    digitalWrite(BUZZER_PIN, LOW);
  }
  // Green means the sensor reading is within the normal range.
  else {
    digitalWrite(GREEN_LED, HIGH);
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// Set up the sensors and output components.
void setup() {
  Serial.begin(115200);

  // The ultrasonic sensor sends a trigger signal and receives the echo signal.
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FLOAT_PIN, INPUT_PULLUP);

  // LEDs and buzzer are outputs because the ESP32 controls when they turn on.
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);

  // Attach the servo and start with the gate in its closed position.
  gateServo.attach(SERVO_PIN);
  gateServo.write(GATE_CLOSED);

  Serial.println("Floodgate prototype started");
}

// Read the sensors and update the system at regular intervals.
void loop() {
  // millis() checks elapsed time without using a long delay that pauses the whole program.
  if (millis() - lastRead >= SENSOR_DELAY) {
    lastRead = millis();

    // Read both sensors first, then use their values to control the gate and indicators.
    updateSensor();
    checkFloatSwitch();
    updateGate();
    updateIndicators();

    // Print the main values so the system can be monitored in the Serial Monitor.
    Serial.print("Distance: ");
    Serial.print(distanceCm);
    Serial.print(" cm | Water level: ");
    Serial.print(waterLevel);
    Serial.print(" cm | Gate: ");
    Serial.println(gateOpen ? "OPEN" : "CLOSED");
  }
}
