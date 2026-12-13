ESP32 WROOM CODE

#include <Arduino.h>

// Pin Definitions
const int TRIG_PIN   = 26;
const int ECHO_PIN   = 27; // Connected via dual 220-ohm voltage divider
const int GREEN_LED  = 18;
const int RED_LED    = 19; // Connect Red LED + 220/330-ohm resistor to GPIO 19 & GND
const int BUZZER_PIN = 25;

// Proximity & Filtering Thresholds
const float CLOSE_THRESHOLD_CM  = 20.0; // Triggers close-range alert at or below 20 cm
const int   MEDIAN_SAMPLES      = 5;    // Filters single-ping ultrasonic spikes
const int   CLOSE_CONFIRM_COUNT = 3;    // Requires 3 consecutive close reads

// State Variables
String visionState = "LOST";
int closeStreak = 0;

// Timing Variables (non-blocking LED/buzzer updates)
unsigned long lastSensorMs = 0;
unsigned long lastCueMs    = 0;
bool cuePhase              = false;

// Buzzer helper: works cleanly for passive or active buzzers
void setBuzzer(bool on, int freq = 3500) {
  if (on) {
    tone(BUZZER_PIN, freq);
  } else {
    noTone(BUZZER_PIN);
    digitalWrite(BUZZER_PIN, LOW);
  }
}

float readSingleCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000); // 25 ms timeout (~4.3 m max)
  if (duration == 0) return -1.0;

  float dist = (duration * 0.0343f) / 2.0f;
  if (dist < 2.0f || dist > 400.0f) return -1.0;
  return dist;
}

float readMedianCm() {
  float samples[MEDIAN_SAMPLES];
  int validCount = 0;

  for (int i = 0; i < MEDIAN_SAMPLES; i++) {
    float d = readSingleCm();
    if (d > 0.0f) {
      samples[validCount++] = d;
    }
    delay(10); // Short gap prevents ultrasonic echo crosstalk
  }

  if (validCount == 0) return -1.0;

  // Sort valid readings to extract the median
  for (int i = 0; i < validCount - 1; i++) {
    for (int j = i + 1; j < validCount; j++) {
      if (samples[j] < samples[i]) {
        float temp = samples[i];
        samples[i] = samples[j];
        samples[j] = temp;
      }
    }
  }
  return samples[validCount / 2];
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;

    // Accepts either "CENTERED" or "STATE=CENTERED"
    if (line.startsWith("STATE=")) {
      line = line.substring(6);
      line.trim();
    }

    if (line == "CENTERED" || line == "OFFSET" || line == "LOST") {
      visionState = line;
    }
  }
}

void updateIndicators(bool isTooClose) {
  unsigned long now = millis();

  if (isTooClose) {
    // Priority 1: Close-range obstacle/ground alert -> Red LED fast blink + Continuous buzzer
    digitalWrite(GREEN_LED, LOW);
    if (now - lastCueMs >= 100) {
      lastCueMs = now;
      cuePhase = !cuePhase;
      digitalWrite(RED_LED, cuePhase ? HIGH : LOW);
    }
    setBuzzer(true, 2600);
  } 
  else if (visionState == "CENTERED") {
    // Priority 2: Tag centered -> Green LED solid + Alternating buzzer beep
    digitalWrite(RED_LED, LOW);
    digitalWrite(GREEN_LED, HIGH);
    if (now - lastCueMs >= 250) {
      lastCueMs = now;
      cuePhase = !cuePhase;
      setBuzzer(cuePhase, 2000);
    }
  } 
  else {
    // Priority 3: OFFSET or LOST -> All indicators off
    digitalWrite(GREEN_LED, LOW);
    digitalWrite(RED_LED, LOW);
    setBuzzer(false);
    cuePhase = false;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(TRIG_PIN, LOW);
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(RED_LED, LOW);
  setBuzzer(false);
}

void loop() {
  readSerialCommands();

  // Measure ultrasonic distance & print telemetry every 150 ms
  if (millis() - lastSensorMs >= 150) {
    lastSensorMs = millis();
    float distCm = readMedianCm();

    if (distCm > 0.0f && distCm <= CLOSE_THRESHOLD_CM) {
      if (closeStreak < CLOSE_CONFIRM_COUNT) closeStreak++;
    } else if (distCm > CLOSE_THRESHOLD_CM) {
      closeStreak = 0;
    }

    Serial.print("STATE=");
    Serial.print(visionState);
    Serial.print(" | DIST_CM=");
    if (distCm < 0.0f) {
      Serial.println("OUT_OF_RANGE");
    } else {
      Serial.println(distCm, 1);
    }
  }

  bool isTooClose = (closeStreak >= CLOSE_CONFIRM_COUNT);
  updateIndicators(isTooClose);
}
