/*
  ================================================================
  RECEIVER ARDUINO (AFTER FLOAT RECOVERY)
  ================================================================
  Responsibilities:
    ✔ Wait for IR header pulse (300 ms)
    ✔ Read sample count
    ✔ Read each sample:
         - time_s (ms pulse)
         - depth_mm (scaled pulse)
    ✔ Store dataset in arrays
    ✔ Stop when footer pulse (500 ms) is detected
    ✔ Print:
         - CSV table (time_s, depth_mm)
         - Graph-friendly stream for Arduino Serial Plotter

  NOTE FOR TESTERS:
    - Use a 38 kHz IR receiver module (TSOP38238 or similar).
    - IR receiver OUT pin goes to Arduino D2.
    - The transmitter sends LOW during IR bursts, HIGH otherwise.
*/

#include <Arduino.h>

// ---------------------- PIN ASSIGNMENTS ----------------------

const uint8_t IR_RX_PIN = 2;   // TSOP OUT → D2

// ---------------------- IR PROTOCOL CONSTANTS ----------------------

const unsigned long HEADER_PULSE_MS = 300;   // Start-of-dataset marker
const unsigned long FOOTER_PULSE_MS = 500;   // End-of-dataset marker

const float DEPTH_SCALE_MM_PER_MS = 5.0;     // Must match transmitter

// Convert ms to microseconds for pulseIn()
const unsigned long MS_TO_US = 1000UL;

// Maximum dataset size (same as transmitter)
const unsigned int MAX_SAMPLES = 300;

// ---------------------- DATA STORAGE ----------------------

unsigned int sampleCount = 0;
unsigned int time_s[MAX_SAMPLES];
unsigned int depth_mm[MAX_SAMPLES];

// ---------------------- HELPERS ----------------------

/*
  readPulseMS()
  -------------
  Reads a LOW pulse from the IR receiver and returns its duration in ms.
  Returns 0 if timeout.
*/
unsigned long readPulseMS(unsigned long timeout_ms = 7000UL) {
  unsigned long timeout_us = timeout_ms * MS_TO_US;
  unsigned long pulse_us = pulseIn(IR_RX_PIN, LOW, timeout_us);
  if (pulse_us == 0) return 0;
  return (pulse_us + 500UL) / 1000UL;  // round to nearest ms
}

/*
  waitForHeader()
  ---------------
  Blocks until a pulse close to HEADER_PULSE_MS is detected.
*/
void waitForHeader() {
  Serial.println(F("Receiver: Waiting for header pulse..."));

  while (true) {
    unsigned long pulse_ms = readPulseMS();
    if (pulse_ms == 0) continue;

    if (pulse_ms >= HEADER_PULSE_MS - 50 &&
        pulse_ms <= HEADER_PULSE_MS + 50) {
      Serial.println(F("Receiver: Header detected."));
      return;
    }
  }
}

/*
  waitForFooter()
  ---------------
  Detects the footer pulse (end of dataset).
*/
bool waitForFooter() {
  unsigned long pulse_ms = readPulseMS();
  if (pulse_ms == 0) return false;

  return (pulse_ms >= FOOTER_PULSE_MS - 50 &&
          pulse_ms <= FOOTER_PULSE_MS + 50);
}

// ---------------------- SETUP ----------------------

void setup() {
  Serial.begin(115200);
  pinMode(IR_RX_PIN, INPUT);

  Serial.println(F("Receiver starting..."));
  Serial.println(F("Waiting for dataset transmission..."));
}

// ---------------------- MAIN LOOP ----------------------

void loop() {

  // 1. Wait for header
  waitForHeader();

  // 2. Read sample count
  unsigned long count_ms = readPulseMS();
  if (count_ms == 0) {
    Serial.println(F("Error: No sample count received."));
    return;
  }

  sampleCount = (unsigned int)count_ms;
  if (sampleCount > MAX_SAMPLES) sampleCount = MAX_SAMPLES;

  Serial.print(F("Receiver: Expecting "));
  Serial.print(sampleCount);
  Serial.println(F(" samples."));

  // 3. Read each sample
  for (unsigned int i = 0; i < sampleCount; i++) {

    // Read time_s
    unsigned long t_ms = readPulseMS();
    if (t_ms == 0) {
      Serial.println(F("Error: Missing time pulse."));
      return;
    }
    time_s[i] = (unsigned int)t_ms;

    // Small gap is expected here, but pulseIn() ignores HIGH periods

    // Read depth pulse
    unsigned long depth_pulse_ms = readPulseMS();
    if (depth_pulse_ms == 0) {
      Serial.println(F("Error: Missing depth pulse."));
      return;
    }

    // Convert pulse back to mm
    float depth_f = (float)depth_pulse_ms * DEPTH_SCALE_MM_PER_MS;
    depth_mm[i] = (unsigned int)(depth_f + 0.5);
  }

  // 4. Wait for footer
  if (!waitForFooter()) {
    Serial.println(F("Error: Footer not detected."));
    return;
  }

  Serial.println(F("Receiver: Dataset received successfully."));
  Serial.println();

  // 5. Print CSV table
  Serial.println(F("time_s,depth_mm"));
  for (unsigned int i = 0; i < sampleCount; i++) {
    Serial.print(time_s[i]);
    Serial.print(F(","));
    Serial.println(depth_mm[i]);
  }

  Serial.println();
  Serial.println(F("----- Graph Output (Arduino Serial Plotter) -----"));

  // 6. Graph-friendly output
  for (unsigned int i = 0; i < sampleCount; i++) {
    Serial.print(F("depth_mm: "));
    Serial.println(depth_mm[i]);
    delay(10);  // small delay so Plotter can keep up
  }

  Serial.println(F("Receiver: Graph output complete."));
  Serial.println(F("Waiting for next dataset loop..."));
}


