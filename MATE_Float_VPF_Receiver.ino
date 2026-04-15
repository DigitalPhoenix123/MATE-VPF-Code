/* Receiving Arduino (Receiver)
   Board: Arduino Uno
   IR RX: TSOP38238 OUT -> D2
   Units: receives pulse width (ms) -> converts to depth_mm using same SCALE
*/

#include <Arduino.h>

// Pins
const uint8_t IR_RX_PIN = 2; // TSOP OUT

// Configurable constants (must match transmitter SCALE)
const float SCALE = 1.0; // same as transmitter: mm per ms
const float MM_TO_M = 0.001;          // mm -> meters
const float MM_TO_FT = 1.0 / 304.8;   // mm -> feet

// Choose which converted unit to print
const bool PRINT_IN_METERS = true;
const bool PRINT_IN_FEET = false;

// Timeouts
const unsigned long PULSE_TIMEOUT_US = 7000000UL; // 7 seconds max (in microseconds)

void setup() {
  Serial.begin(115200);
  pinMode(IR_RX_PIN, INPUT);
  Serial.println(F("Receiver starting..."));
}

void loop() {
  // Wait for header: TSOP will output LOW during bursts.
  // We will first detect a header (long LOW), then read the next data LOW pulse.
  Serial.println(F("Waiting for header..."));

  // Detect header LOW (we expect header ~100 ms). Use pulseIn to measure LOW duration.
  unsigned long header_us = pulseIn(IR_RX_PIN, LOW, PULSE_TIMEOUT_US);
  if (header_us == 0) {
    Serial.println(F("Header timeout. No signal."));
    delay(500);
    return;
  }
  Serial.print(F("Header detected (us): "));
  Serial.println(header_us);

  // Small gap expected; wait for next LOW (data burst)
  // There may be a short HIGH gap; wait for the next LOW
  unsigned long gap_wait_start = millis();
  while (digitalRead(IR_RX_PIN) == LOW) {
    // still in header; wait for it to end
    if (millis() - gap_wait_start > 2000) break;
  }
  // Now measure the data LOW pulse
  unsigned long data_us = pulseIn(IR_RX_PIN, LOW, PULSE_TIMEOUT_US);
  if (data_us == 0) {
    Serial.println(F("Data pulse timeout. No data burst detected."));
    delay(200);
    return;
  }

  // Convert microseconds to milliseconds (rounded)
  unsigned long data_ms = (data_us + 500UL) / 1000UL;

  // Convert back to depth_mm using SCALE: depth_mm = data_ms * SCALE
  unsigned long depth_mm = (unsigned long)((float)data_ms * SCALE + 0.5);

  Serial.print(F("Received data_us: "));
  Serial.print(data_us);
  Serial.print(F("  data_ms: "));
  Serial.print(data_ms);
  Serial.print(F("  depth_mm: "));
  Serial.println(depth_mm);

  // Print converted units
  if (PRINT_IN_METERS) {
    float meters = depth_mm * MM_TO_M;
    Serial.print(F("Depth: "));
    Serial.print(meters, 4);
    Serial.println(F(" m"));
  }
  if (PRINT_IN_FEET) {
    float feet = depth_mm * MM_TO_FT;
    Serial.print(F("Depth: "));
    Serial.print(feet, 4);
    Serial.println(F(" ft"));
  }

  // Short delay before next reception
  delay(200);
}

