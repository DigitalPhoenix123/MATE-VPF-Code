/*
  ================================================================
  TRANSMITTER ARDUINO (ON FLOAT / ROBOT)
  ================================================================
  Responsibilities:
    ✔ Measure depth using JSN-SR04T (pointed straight down)
    ✔ Apply float offset (sensor is below surface even at "surface")
    ✔ Run mission profile automatically:
         1) Descend to 2500 mm, hold 30 sec
         2) Ascend to 400 mm, hold 30 sec
         3) Descend to 2500 mm, hold 30 sec
         4) Ascend to 400 mm, hold 30 sec
    ✔ Log depth at 1 Hz (time_s + depth_mm)
    ✔ After mission completes, repeatedly transmit dataset via IR
    ✔ Actuator controlled by two Arduino pins:
         D4 = EXTEND
         D5 = RETRACT
       (These drive relays/MOSFETs, NOT the actuator directly!)

  NOTE FOR TESTERS:
    - The actuator MUST be powered by a 12V supply.
    - Arduino pins D4/D5 ONLY control relay coils or MOSFET gates.
    - Never wire the actuator directly to the Arduino.
*/

#include <Arduino.h>

// ---------------------- PIN ASSIGNMENTS ----------------------

// Ultrasonic sensor
const uint8_t TRIG_PIN = 7;
const uint8_t ECHO_PIN = 6;

// IR LED (via transistor)
const uint8_t IR_PIN   = 9;

// Actuator control pins (relay/MOSFET control)
const uint8_t EXTEND_PIN  = 4;   // HIGH = extend actuator
const uint8_t RETRACT_PIN = 5;   // HIGH = retract actuator

// ---------------------- CONSTANTS ----------------------

// Speed of sound (mm/us)
const float SPEED_OF_SOUND_MM_PER_US = 0.343;

// Float offset (sensor is ~775 mm below surface at rest)
const unsigned long FLOAT_OFFSET_MM = 775;

// Mission target depths (mm)
const unsigned long TARGET_DEEP_MM    = 2500;
const unsigned long TARGET_SHALLOW_MM = 400;

// Depth tolerance (mm)
const unsigned long DEPTH_TOLERANCE_MM = 10;

// Hold time at each depth (ms)
const unsigned long HOLD_TIME_MS = 30000UL;

// Logging rate (1 Hz)
const unsigned long SAMPLE_INTERVAL_MS = 1000UL;

// Max samples (fits in Uno RAM)
const unsigned int MAX_SAMPLES = 300;

// IR protocol constants
const unsigned int IR_FREQ_HZ = 38000;
const unsigned long HEADER_PULSE_MS = 300;
const unsigned long HEADER_GAP_MS   = 100;
const unsigned long FOOTER_PULSE_MS = 500;
const unsigned long GAP_FIELDS_MS   = 50;
const unsigned long GAP_SAMPLES_MS  = 100;
const unsigned long GAP_LOOP_MS     = 1000;

// Depth scaling for IR pulses
const float DEPTH_SCALE_MM_PER_MS = 5.0;
const unsigned long MAX_DEPTH_PULSE_MS = 5000UL;

// ---------------------- DATA LOGGING ----------------------

struct Sample {
  unsigned int time_s;
  unsigned int depth_mm;
};

Sample logData[MAX_SAMPLES];
unsigned int sampleCount = 0;

unsigned long missionStartMillis = 0;
unsigned long lastSampleMillis = 0;

// Reference distance at surface
unsigned long reference_distance_mm = 0;

// ---------------------- MISSION STATE MACHINE ----------------------

enum Phase {
  DESCEND_1,
  HOLD_1,
  ASCEND_1,
  HOLD_2,
  DESCEND_2,
  HOLD_3,
  ASCEND_2,
  HOLD_4,
  COMPLETE
};

Phase phase = DESCEND_1;
unsigned long holdStartMillis = 0;

// ---------------------- SENSOR FUNCTIONS ----------------------

unsigned long readDistanceMM(unsigned long timeout_us = 30000UL) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long pulse_us = pulseIn(ECHO_PIN, HIGH, timeout_us);
  if (pulse_us == 0) return 0;

  float dist_mm_f = (pulse_us * SPEED_OF_SOUND_MM_PER_US) / 2.0;
  return (unsigned long)(dist_mm_f + 0.5);
}

unsigned long computeTrueDepthMM(unsigned long current_mm) {
  if (reference_distance_mm == 0 || current_mm == 0) return 0;

  long delta = (long)reference_distance_mm - (long)current_mm;
  if (delta < 0) delta = 0;

  return FLOAT_OFFSET_MM + (unsigned long)delta;
}

// ---------------------- ACTUATOR CONTROL ----------------------

void actuatorStop() {
  digitalWrite(EXTEND_PIN, LOW);
  digitalWrite(RETRACT_PIN, LOW);
}

void actuatorExtend() {
  actuatorStop();
  delay(50);
  digitalWrite(EXTEND_PIN, HIGH);
}

void actuatorRetract() {
  actuatorStop();
  delay(50);
  digitalWrite(RETRACT_PIN, HIGH);
}

// ---------------------- IR TRANSMISSION ----------------------

void sendIRPulse(unsigned long ms) {
  tone(IR_PIN, IR_FREQ_HZ);
  delay(ms);
  noTone(IR_PIN);
}

void sendGap(unsigned long ms) {
  noTone(IR_PIN);
  delay(ms);
}

void sendValueAsPulse(unsigned long ms) {
  sendIRPulse(ms);
}

// ---------------------- DATASET TRANSMISSION ----------------------

void transmitDatasetOnce() {
  if (sampleCount == 0) return;

  Serial.println(F("Transmitting dataset via IR..."));

  // Header
  sendIRPulse(HEADER_PULSE_MS);
  sendGap(HEADER_GAP_MS);

  // Sample count
  sendValueAsPulse(sampleCount);
  sendGap(GAP_SAMPLES_MS);

  // Each sample
  for (unsigned int i = 0; i < sampleCount; i++) {
    // Time (seconds)
    sendValueAsPulse(logData[i].time_s);
    sendGap(GAP_FIELDS_MS);

    // Depth (scaled)
    unsigned long depth_ms =
      (unsigned long)((float)logData[i].depth_mm / DEPTH_SCALE_MM_PER_MS + 0.5);
    if (depth_ms > MAX_DEPTH_PULSE_MS) depth_ms = MAX_DEPTH_PULSE_MS;

    sendValueAsPulse(depth_ms);
    sendGap(GAP_SAMPLES_MS);
  }

  // Footer
  sendIRPulse(FOOTER_PULSE_MS);
  sendGap(GAP_LOOP_MS);
}

// ---------------------- LOGGING ----------------------

void logSample(unsigned long now, unsigned long depth_mm) {
  if (sampleCount >= MAX_SAMPLES) return;

  unsigned long elapsed = now - missionStartMillis;
  logData[sampleCount].time_s = elapsed / 1000UL;
  logData[sampleCount].depth_mm = depth_mm;
  sampleCount++;
}

// ---------------------- DEPTH CONTROL ----------------------

void moveToDepth(unsigned long target_mm) {
  Serial.print(F("Moving to target depth: "));
  Serial.println(target_mm);

  while (true) {
    unsigned long dist = readDistanceMM();
    unsigned long depth = computeTrueDepthMM(dist);

    Serial.print(F("Current depth: "));
    Serial.println(depth);

    if (depth > target_mm + DEPTH_TOLERANCE_MM) {
      actuatorRetract();
    } else if (depth + DEPTH_TOLERANCE_MM < target_mm) {
      actuatorExtend();
    } else {
      actuatorStop();
      Serial.println(F("Target reached."));
      break;
    }

    delay(200);
  }
}

// ---------------------- SETUP ----------------------

void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IR_PIN, OUTPUT);

  pinMode(EXTEND_PIN, OUTPUT);
  pinMode(RETRACT_PIN, OUTPUT);

  actuatorStop();

  Serial.println(F("Transmitter starting..."));

  delay(500);
  reference_distance_mm = readDistanceMM();
  Serial.print(F("Reference distance: "));
  Serial.println(reference_distance_mm);

  missionStartMillis = millis();
  lastSampleMillis = missionStartMillis;
}

// ---------------------- MAIN LOOP ----------------------

void loop() {
  unsigned long now = millis();

  // Log at 1 Hz until mission complete
  if (phase != COMPLETE && now - lastSampleMillis >= SAMPLE_INTERVAL_MS) {
    lastSampleMillis = now;

    unsigned long dist = readDistanceMM();
    unsigned long depth = computeTrueDepthMM(dist);

    Serial.print(F("Sample depth: "));
    Serial.println(depth);

    logSample(now, depth);
  }

  // Mission state machine
  switch (phase) {
    case DESCEND_1:
      moveToDepth(TARGET_DEEP_MM);
      holdStartMillis = now;
      phase = HOLD_1;
      break;

    case HOLD_1:
      if (now - holdStartMillis >= HOLD_TIME_MS) phase = ASCEND_1;
      break;

    case ASCEND_1:
      moveToDepth(TARGET_SHALLOW_MM);
      holdStartMillis = now;
      phase = HOLD_2;
      break;

    case HOLD_2:
      if (now - holdStartMillis >= HOLD_TIME_MS) phase = DESCEND_2;
      break;

    case DESCEND_2:
      moveToDepth(TARGET_DEEP_MM);
      holdStartMillis = now;
      phase = HOLD_3;
      break;

    case HOLD_3:
      if (now - holdStartMillis >= HOLD_TIME_MS) phase = ASCEND_2;
      break;

    case ASCEND_2:
      moveToDepth(TARGET_SHALLOW_MM);
      holdStartMillis = now;
      phase = HOLD_4;
      break;

    case HOLD_4:
      if (now - holdStartMillis >= HOLD_TIME_MS) {
        phase = COMPLETE;
        actuatorStop();
        Serial.println(F("Mission complete. Entering IR transmit loop."));
      }
      break;

    case COMPLETE:
      transmitDatasetOnce();
      break;
  }
}


