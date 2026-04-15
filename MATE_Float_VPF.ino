/* Measuring Arduino (Transmitter)
   Board: Arduino Uno
   Sensor: JSN-SR04T (Trig -> D7, Echo -> D6)
   IR TX: D9 (use tone/noTone at 38kHz)
   L298N: ENA -> D3 (PWM), IN1 -> D4, IN2 -> D5
   Units: internal mm; transmitted encoded as pulse width (ms)
   Default mapping: 1 mm = 1 ms (SCALE = 1.0)
*/

#include <Arduino.h>

// Pins
const uint8_t TRIG_PIN = 7;
const uint8_t ECHO_PIN = 6;
const uint8_t IR_PIN   = 9;   // tone/noTone for 38kHz modulation
const uint8_t ENA_PIN  = 3;   // PWM to L298N
const uint8_t IN1_PIN  = 4;
const uint8_t IN2_PIN  = 5;

// Configurable constants
const float SPEED_OF_SOUND_MM_PER_US = 0.343; // mm per microsecond (approx at 20°C)
const float SCALE = 1.0;                      // mm per ms mapping (1 mm -> 1 ms)
const unsigned long MAX_PULSE_MS = 5000UL;    // safety cap for IR pulse (ms)
unsigned long pump_time_ms = 2000UL;          // fallback pump time if actuator not used (tune experimentally)

// Measurement timing
const unsigned long MEASURE_INTERVAL_MS = 1000UL; // how often to measure when idle

// State
unsigned long initial_distance_mm = 0;
bool initial_set = false;

void setupPins() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(ENA_PIN, 0); // motor off
}

void setup() {
  Serial.begin(115200);
  setupPins();
  delay(100);
  Serial.println(F("Transmitter starting..."));
  // Take initial measurement at startup
  initial_distance_mm = readDistanceMM();
  if (initial_distance_mm == 0) {
    Serial.println(F("Warning: initial reading 0 (out of range or error)."));
  } else {
    initial_set = true;
    Serial.print(F("Initial distance (mm): "));
    Serial.println(initial_distance_mm);
  }
}

unsigned long readDistanceMM(unsigned long timeout_us = 30000UL) {
  // Trigger a 10us pulse
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  // Measure echo pulse width (round trip) in microseconds
  unsigned long pulse_us = pulseIn(ECHO_PIN, HIGH, timeout_us);
  if (pulse_us == 0) {
    // timeout or out of range
    return 0;
  }
  // distance_mm = (pulse_us * speed_of_sound_mm_per_us) / 2
  float dist_mm_f = (pulse_us * SPEED_OF_SOUND_MM_PER_US) / 2.0;
  unsigned long dist_mm = (unsigned long)(dist_mm_f + 0.5);
  return dist_mm;
}

void actuatorExtend(unsigned int pwm = 200) {
  // IN1 HIGH, IN2 LOW -> extend (depends on wiring)
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(ENA_PIN, pwm);
}

void actuatorRetract(unsigned int pwm = 200) {
  // IN1 LOW, IN2 HIGH -> retract (depends on wiring)
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, HIGH);
  analogWrite(ENA_PIN, pwm);
}

void actuatorStop() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(ENA_PIN, 0);
}

void transmitDepthAsIR(unsigned long depth_mm) {
  // Map depth to pulse_ms using SCALE: pulse_ms = depth_mm / SCALE
  unsigned long pulse_ms = (unsigned long)((float)depth_mm / SCALE + 0.5);
  if (pulse_ms > MAX_PULSE_MS) {
    Serial.print(F("Pulse length capped from "));
    Serial.print(pulse_ms);
    Serial.print(F(" ms to "));
    Serial.print(MAX_PULSE_MS);
    Serial.println(F(" ms"));
    pulse_ms = MAX_PULSE_MS;
  }

  // Optional header burst to help receiver detect start
  const unsigned int HEADER_MS = 100;
  tone(IR_PIN, 38000); // start 38kHz
  delay(HEADER_MS);
  noTone(IR_PIN);
  delay(20); // short gap

  // Data burst
  tone(IR_PIN, 38000);
  delay(pulse_ms);
  noTone(IR_PIN);

  Serial.print(F("Transmitted depth_mm="));
  Serial.print(depth_mm);
  Serial.print(F(" -> pulse_ms="));
  Serial.println(pulse_ms);
}

void loop() {
  // Example control flow:
  // 1) Optionally move actuator (extend/retract) to change depth
  // 2) Wait pump_time_ms if using fallback
  // 3) Measure current distance and compute depth
  // 4) Transmit via IR

  // For this sketch we will demonstrate both modes:
  // If actuator is wired, uncomment actuator commands and tune timings.
  // Otherwise, use pump_time_ms fallback.

  // --- Simulated pump action (fallback) ---
  Serial.println(F("Simulating pump action (fallback). Waiting pump_time_ms..."));
  delay(pump_time_ms);

  // --- Measurement ---
  unsigned long current_distance_mm = readDistanceMM();
  if (current_distance_mm == 0) {
    Serial.println(F("Error: current distance out of range or sensor timeout. Skipping transmit."));
  } else if (!initial_set) {
    initial_distance_mm = current_distance_mm;
    initial_set = true;
    Serial.print(F("Initial distance set to "));
    Serial.println(initial_distance_mm);
  } else {
    long depth_mm_signed = (long)initial_distance_mm - (long)current_distance_mm;
    unsigned long depth_mm = (depth_mm_signed < 0) ? 0UL : (unsigned long)depth_mm_signed;
    Serial.print(F("Initial(mm): "));
    Serial.print(initial_distance_mm);
    Serial.print(F("  Current(mm): "));
    Serial.print(current_distance_mm);
    Serial.print(F("  Depth(mm): "));
    Serial.println(depth_mm);

    // Transmit depth via IR
    transmitDepthAsIR(depth_mm);
  }

  // Wait before next cycle
  delay(MEASURE_INTERVAL_MS);
}

