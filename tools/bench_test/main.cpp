#include <Arduino.h>

// ---- Choose what to run ----
// MODE_OFF      : drivers disabled, motor unpowered
// MODE_MOTION   : 1 rev forward, pause, 1 rev back, repeat
// MODE_DIR_TEST : no stepping; DIR pin flips HIGH/LOW every 5 s so you can
//                 measure it with a multimeter
// MODE_SWITCH_TEST : drivers off; prints whenever a limit-switch pin changes
enum Mode { MODE_OFF, MODE_MOTION, MODE_DIR_TEST, MODE_SWITCH_TEST };
const Mode MODE = MODE_SWITCH_TEST;

// Candidate limit-switch inputs (pressed = LOW with INPUT_PULLUP)
const int SWITCH_PINS[] = {9, 10, 11, 12, A0, A1, A2, A3, A4, A5};
const char* SWITCH_NAMES[] = {"D9", "D10", "D11", "D12", "A0", "A1", "A2", "A3", "A4", "A5"};
const int NUM_SWITCH_PINS = sizeof(SWITCH_PINS) / sizeof(SWITCH_PINS[0]);
int lastSwitchState[NUM_SWITCH_PINS];

// ---- Choose which driver slot to drive (CNC Shield V3 pins) ----
// X: STEP 2, DIR 5   Y: STEP 3, DIR 6   Z: STEP 4, DIR 7
const int STEP_PIN   = 4;   // Z slot
const int DIR_PIN    = 7;   // Z slot
const int ENABLE_PIN = 8;   // shared enable for all drivers, active LOW

// 200 full steps/rev motor. Multiply by your microstepping setting
// (jumpers under the driver: none = 1, A4988 all three = 16).
const int STEPS_PER_REV = 200;
const int MICROSTEPS    = 1;

// Delay between step edges. Bigger = slower.
const unsigned int STEP_DELAY_US = 5000;

void moveSteps(long steps, bool forward) {
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  delay(1);  // generous direction setup time
  for (long i = 0; i < steps; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_DELAY_US);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_DELAY_US);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);

  for (int i = 0; i < NUM_SWITCH_PINS; i++) {
    pinMode(SWITCH_PINS[i], INPUT_PULLUP);
  }
  delay(10);
  for (int i = 0; i < NUM_SWITCH_PINS; i++) {
    lastSwitchState[i] = digitalRead(SWITCH_PINS[i]);
  }

  if (MODE == MODE_SWITCH_TEST) {
    digitalWrite(ENABLE_PIN, HIGH);  // drivers off
    Serial.println("Switch test (drivers off). Press each limit switch.");
    for (int i = 0; i < NUM_SWITCH_PINS; i++) {
      if (lastSwitchState[i] == LOW) {
        Serial.print("  already LOW at start: ");
        Serial.println(SWITCH_NAMES[i]);
      }
    }
    return;
  }

  if (MODE == MODE_MOTION) {
    digitalWrite(ENABLE_PIN, LOW);   // enable drivers
    Serial.println("Motion test: 1 rev forward, pause, 1 rev back, repeat");
  } else {
    digitalWrite(ENABLE_PIN, HIGH);  // drivers off
    Serial.println(MODE == MODE_DIR_TEST ? "DIR pin test (drivers off)"
                                         : "Motor OFF (drivers disabled)");
  }
}

void loop() {
  if (MODE == MODE_OFF) return;

  if (MODE == MODE_SWITCH_TEST) {
    for (int i = 0; i < NUM_SWITCH_PINS; i++) {
      int state = digitalRead(SWITCH_PINS[i]);
      if (state != lastSwitchState[i]) {
        lastSwitchState[i] = state;
        Serial.print(SWITCH_NAMES[i]);
        Serial.println(state == LOW ? " PRESSED" : " released");
      }
    }
    delay(20);  // simple debounce
    return;
  }

  if (MODE == MODE_DIR_TEST) {
    digitalWrite(DIR_PIN, HIGH);
    Serial.println("DIR = HIGH (expect ~5 V)");
    delay(5000);
    digitalWrite(DIR_PIN, LOW);
    Serial.println("DIR = LOW  (expect ~0 V)");
    delay(5000);
    return;
  }

  long oneRev = (long)STEPS_PER_REV * MICROSTEPS;
  Serial.println("Forward");
  moveSteps(oneRev, true);
  delay(1000);
  Serial.println("Backward");
  moveSteps(oneRev, false);
  delay(1000);
}
