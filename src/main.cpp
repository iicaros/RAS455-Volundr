// RAS455 Foam CNC - serial motion controller (Arduino Uno + CNC Shield V3)
//
// Driven by host/server.py. One command per line, 115200 baud:
//   J <ax> <dir> [speed]   jog: dir 1 / -1 starts or keeps a jog, 0 ramps it down.
//                          A jog must be re-sent at least every JOG_TIMEOUT_MS or it
//                          ramps down by itself (so a dropped browser can't run away).
//   M <ax> <steps> <speed> relative move
//   G <ax> <pos> <speed>   absolute move (steps)
//   H <ax> [speed]         home X or Z onto its negative limit switch, then pos = 0.
//                          speed is for seeking the switch (default HOME_SPEED, capped
//                          per axis); backing off always runs at HOME_OFF_SPEED.
//                          Z needs X homed first; un-homing X also un-homes Z.
//   P <ax> <pos>           set current position (e.g. P X 0 to zero); clears "homed"
//   R <ax> <pos>           restore a known-good position (from the host's saved
//                          state after a reset); marks the axis as homed
//   L <ax> <max> [min]     soft limits: a homed axis stays within min..max (max 0 = off)
//   C <ax> <accel>         set acceleration, steps/s^2
//   E <0|1>                disable / enable drivers
//   Q <x> <z> <speed>      queue a coordinated X+Z line to absolute steps (x, z). The
//                          axis with the longer move runs at <speed> (steps/s, may be
//                          fractional, max START_SPEED so there is no ramp); the other
//                          is scaled so both arrive together. Segments run back to back.
//                          Needs X and Z homed. Up to QSIZE-1 waiting.
//   S                      hard stop everything now (also empties the queue)
//   ?                      send status now
// <ax> is X, Z or A. Steps and speeds (steps/s) are in microsteps (see MICROSTEPS).
//
// Output: JSON status line every STATUS_MS, ">..." info lines, "!..." error lines.
// Homing ends with ">X homed from <n>": n is where the axis started, in the new
// coordinates, which is the full travel when homing starts from the far end.
// Old switch / DIR / motion bench test lives in tools/bench_test/main.cpp.

#include <Arduino.h>

// ---------------- Configuration ----------------
const uint8_t ENABLE_PIN = 8;   // shared, active LOW

// Flip a flag if that axis runs the wrong way (negative must move TOWARD the
// limit switch, or homing drives away from it).
const bool INVERT_X = false;
const bool INVERT_Z = true;
const bool INVERT_A = false;

// Driver microstepping, set by the jumpers (none fitted = full steps). Must match
// MICROSTEPS in host/server.py and host/static/index.html. Every step count and
// speed in this file and on the serial link is in microsteps; the constants below
// are written in full steps and scaled by it.
const long  MICROSTEPS      = 1;

// Hard speed caps, steps/s. Any faster request is clamped to these. Measured on
// the machine (2026-12-04, full stepping): X/Z stall above ~200, loaded rZ above ~60.
const float MAX_SPEED_X     = 200 * MICROSTEPS;
const float MAX_SPEED_Z     = 200 * MICROSTEPS;
const float MAX_SPEED_A     = 60 * MICROSTEPS;
const float MIN_SPEED       = 0.01;   // steps/s, slowest allowed (the minor axis of a
                                      // queued line can be very slow)
const float START_SPEED     = 40 * MICROSTEPS;   // ramps start/end here; slower moves
                                                 // run at constant speed with no ramp
const float DEFAULT_ACCEL   = 800 * MICROSTEPS;  // steps/s^2
const float HOME_SPEED      = 200 * MICROSTEPS;  // seeking the switch (max; capped per axis)
const float HOME_OFF_SPEED  = 20 * MICROSTEPS;   // backing off the switch
const long  HOME_BACKOFF    = 40 * MICROSTEPS;   // steps past the release point
const long  HOME_MAX_STEPS  = 200000L * MICROSTEPS; // give up seeking the switch after this
const long  HOME_CLEAR_MAX  = 2000 * MICROSTEPS;    // give up if the switch won't release
const unsigned long JOG_TIMEOUT_MS = 400;
const unsigned long STATUS_MS      = 100;
const unsigned long RAMP_US        = 4000;

// ---------------- Axis state ----------------
enum Mode : uint8_t { IDLE = 0, MOVE = 1, JOG = 2, HOME = 3 };

struct Axis {
  char name;
  uint8_t stepPin, dirPin;
  int8_t limitPin;          // -1 = none. Switch sits at the NEGATIVE end, pressed = LOW.
  bool invert;
  float accel;
  float maxSpeed;           // hard cap, steps/s
  // runtime
  long pos;
  long target;
  Mode mode;
  int8_t dir;
  float v;                  // current speed, steps/s
  float vMax;               // requested speed for this motion
  unsigned long interval;   // us between steps at v
  unsigned long lastStep;
  unsigned long jogDeadline;
  bool stopping;            // ramping down to a stop
  uint8_t homePhase;        // 1 = seek switch, 2 = back off
  long homeCount;
  long homeStart;           // pos when homing began, to report the distance travelled
  bool homed;               // position is trusted (homed, or restored by the host)
  long softMax;             // 0 = no soft limits
  long softMin;
};

Axis axes[] = {
  {'X', 2, 5, 9,  INVERT_X, DEFAULT_ACCEL, MAX_SPEED_X},
  {'Z', 4, 7, 11, INVERT_Z, DEFAULT_ACCEL, MAX_SPEED_Z},
  {'A', 3, 6, -1, INVERT_A, DEFAULT_ACCEL, MAX_SPEED_A},   // rZ motor on the Y driver slot
};
const uint8_t NUM_AXES = sizeof(axes) / sizeof(axes[0]);
Axis& AX_X = axes[0];
Axis& AX_Z = axes[1];   // Z homes only after X: its reference depends on X home

bool enabled = false;

// ---------------- Coordinated-line queue (X + Z) ----------------
struct Seg { long x, z; float v; };
const uint8_t QSIZE = 8;
Seg segQ[QSIZE];
uint8_t qHead = 0, qTail = 0;
unsigned long qDone = 0;      // segments started since boot (host tracks progress with it)

uint8_t qCount() { return (qHead + QSIZE - qTail) % QSIZE; }
void qClear() { qHead = qTail = 0; }

// ---------------- Non-blocking serial output ----------------
// Serial.print blocks once its 64-byte buffer is full, which would stall step
// timing. Queue text here and trickle it out as buffer space frees up.
char outBuf[384];
uint16_t outHead = 0, outTail = 0;

uint16_t outFree() {
  return (outTail + sizeof(outBuf) - outHead - 1) % sizeof(outBuf);
}

void out(const char* s) {
  size_t n = strlen(s);
  if (n + 1 > outFree()) return;  // drop rather than block
  for (size_t i = 0; i < n; i++) {
    outBuf[outHead] = s[i];
    outHead = (outHead + 1) % sizeof(outBuf);
  }
  outBuf[outHead] = '\n';
  outHead = (outHead + 1) % sizeof(outBuf);
}

void pumpOut() {
  int room = Serial.availableForWrite();
  while (room-- > 0 && outTail != outHead) {
    Serial.write(outBuf[outTail]);
    outTail = (outTail + 1) % sizeof(outBuf);
  }
}

void msg(char kind, Axis* a, const char* text) {
  char line[64];
  if (a) snprintf(line, sizeof(line), "%c%c %s", kind, a->name, text);
  else   snprintf(line, sizeof(line), "%c%s", kind, text);
  out(line);
}

// ---------------- Motion helpers ----------------
bool softOn(const Axis& a) { return a.homed && a.softMax > 0; }

// True if a step in direction d would leave the soft-limit window.
bool atSoftLimit(const Axis& a, int8_t d) {
  if (!softOn(a)) return false;
  return d > 0 ? a.pos >= a.softMax : a.pos <= a.softMin;
}

bool limitPressed(const Axis& a) {
  return a.limitPin >= 0 && digitalRead(a.limitPin) == LOW;
}

void setSpeed(Axis& a, float v) {
  a.v = v;
  a.interval = (unsigned long)(1000000.0 / v);
}

void setEnabled(bool on) {
  enabled = on;
  digitalWrite(ENABLE_PIN, on ? LOW : HIGH);
}

void halt(Axis& a) {
  a.mode = IDLE;
  a.stopping = false;
  a.v = 0;
  a.homePhase = 0;
}

void startMotion(Axis& a, Mode mode, int8_t dir, float speed) {
  if (!enabled) setEnabled(true);
  a.mode = mode;
  a.dir = dir;
  a.stopping = false;
  a.vMax = constrain(speed, MIN_SPEED, a.maxSpeed);
  digitalWrite(a.dirPin, ((dir > 0) != a.invert) ? HIGH : LOW);
  delayMicroseconds(5);
  setSpeed(a, min(START_SPEED, a.vMax));
  a.lastStep = micros();
}

// Called every RAMP_US: accelerate / decelerate each moving axis.
void ramp(float dt) {
  unsigned long nowMs = millis();
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    Axis& a = axes[i];
    if (a.mode == IDLE) continue;

    if (a.mode == JOG && !a.stopping && (long)(nowMs - a.jogDeadline) > 0) {
      a.stopping = true;   // keepalive lost
    }

    bool slowDown = a.stopping;
    if (a.mode == MOVE) {
      long remaining = labs(a.target - a.pos);
      float stopDist = (a.v * a.v) / (2 * a.accel);
      slowDown = remaining <= stopDist + 1;
    }

    float v = a.v;
    if (slowDown) {
      v -= a.accel * dt;
      float floorV = min(START_SPEED, a.vMax);
      if (v <= floorV) {
        v = floorV;
        if (a.mode == JOG) { halt(a); continue; }
      }
    } else if (v < a.vMax) {
      v = min(a.vMax, v + a.accel * dt);
    } else {
      v = a.vMax;
    }
    setSpeed(a, v);
  }
}

void stepAxis(Axis& a, unsigned long now) {
  if (a.mode == IDLE) return;

  // Limit switch guards travel in the negative direction.
  if (a.dir < 0 && limitPressed(a)) {
    if (a.mode == HOME && a.homePhase == 1) {
      a.homePhase = 2;
      a.homeCount = 0;
      a.target = a.pos;
      startMotion(a, HOME, +1, HOME_OFF_SPEED);
      setSpeed(a, HOME_OFF_SPEED);
      return;
    }
    halt(a);
    qClear();
    msg('!', &a, "limit hit, stopped");
    return;
  }

  if (a.mode != HOME && atSoftLimit(a, a.dir)) {
    halt(a);
    qClear();
    msg('!', &a, "at soft limit");
    return;
  }

  if (now - a.lastStep < a.interval) return;
  a.lastStep = now;

  digitalWrite(a.stepPin, HIGH);
  delayMicroseconds(2);
  digitalWrite(a.stepPin, LOW);
  a.pos += a.dir;

  if (a.mode == MOVE && a.pos == a.target) {
    halt(a);
  } else if (a.mode == HOME) {
    a.homeCount++;
    if (a.homePhase == 1 && a.homeCount > HOME_MAX_STEPS) {
      halt(a);
      msg('!', &a, "homing failed: no switch found");
    } else if (a.homePhase == 2) {
      if (limitPressed(a)) {
        a.target = a.pos;               // still on the switch: release point not reached
        if (a.homeCount > HOME_CLEAR_MAX) { halt(a); msg('!', &a, "homing failed: switch stuck"); }
      } else if (a.pos - a.target >= HOME_BACKOFF) {
        halt(a);
        char text[32];
        snprintf(text, sizeof(text), "homed from %ld", a.homeStart - a.pos);
        a.pos = 0;
        a.homed = true;
        msg('>', &a, text);
      }
    }
  }
}

// ---------------- Commands ----------------
Axis* findAxis(const char* tok) {
  if (!tok) return nullptr;
  for (uint8_t i = 0; i < NUM_AXES; i++) if (toupper(tok[0]) == axes[i].name) return &axes[i];
  return nullptr;
}

void sendStatus() {
  char line[160];
  // Arduino's snprintf has no %f; all fields are integers.
  snprintf(line, sizeof(line),
           "{\"x\":%ld,\"z\":%ld,\"a\":%ld,\"mx\":%u,\"mz\":%u,\"ma\":%u,"
           "\"lx\":%d,\"lz\":%d,\"hx\":%d,\"hz\":%d,\"ha\":%d,\"en\":%d,"
           "\"q\":%u,\"qd\":%lu,\"us\":%ld}",
           axes[0].pos, axes[1].pos, axes[2].pos,
           axes[0].mode, axes[1].mode, axes[2].mode,
           limitPressed(axes[0]), limitPressed(axes[1]),
           axes[0].homed, axes[1].homed, axes[2].homed, enabled,
           qCount(), qDone, MICROSTEPS);
  out(line);
}

void handleCommand(char* line) {
  char* cmd = strtok(line, " ");
  if (!cmd) return;
  char c = toupper(cmd[0]);
  char* t1 = strtok(nullptr, " ");
  char* t2 = strtok(nullptr, " ");
  char* t3 = strtok(nullptr, " ");

  if (c == 'Q') {
    if (!t1 || !t2 || !t3) { msg('!', nullptr, "usage: Q <x> <z> <speed>"); return; }
    if (!AX_X.homed || !AX_Z.homed) { msg('!', nullptr, "Q needs X and Z homed"); return; }
    if (qCount() >= QSIZE - 1) { msg('!', nullptr, "queue full"); return; }
    Seg& sg = segQ[qHead];
    sg.x = atol(t1);
    sg.z = atol(t2);
    sg.v = constrain(atof(t3), MIN_SPEED, START_SPEED);
    qHead = (qHead + 1) % QSIZE;
    return;
  }
  if (c == 'S') {
    qClear();
    for (uint8_t i = 0; i < NUM_AXES; i++) halt(axes[i]);
    msg('>', nullptr, "stopped");
    return;
  }
  if (c == '?') { sendStatus(); return; }
  if (c == 'E') {
    bool on = t1 && atoi(t1) == 1;
    if (!on) { qClear(); for (uint8_t i = 0; i < NUM_AXES; i++) halt(axes[i]); }
    setEnabled(on);
    msg('>', nullptr, on ? "drivers enabled" : "drivers disabled");
    return;
  }

  Axis* a = findAxis(t1);
  if (!a) { msg('!', nullptr, "bad axis"); return; }

  switch (c) {
    case 'J': {
      int d = t2 ? atoi(t2) : 0;
      float speed = t3 ? atof(t3) : a->vMax;
      if (d == 0) {
        if (a->mode == JOG) a->stopping = true;
      } else if (a->mode == IDLE) {
        if (atSoftLimit(*a, d > 0 ? 1 : -1)) break;   // at a limit: ignore keepalives quietly
        startMotion(*a, JOG, d > 0 ? 1 : -1, speed);
        a->jogDeadline = millis() + JOG_TIMEOUT_MS;
      } else if (a->mode == JOG) {
        if ((d > 0 ? 1 : -1) == a->dir) {
          a->stopping = false;
          a->vMax = constrain(speed, MIN_SPEED, a->maxSpeed);
          a->jogDeadline = millis() + JOG_TIMEOUT_MS;
        } else {
          a->stopping = true;   // reversing: ramp down, next keepalive starts the other way
        }
      }
      break;
    }
    case 'M':
    case 'G': {
      if (!t2 || !t3) { msg('!', a, "usage: M|G <ax> <steps> <speed>"); break; }
      if (a->mode != IDLE) { msg('!', a, "busy"); break; }
      long target = atol(t2) + (c == 'M' ? a->pos : 0);
      if (softOn(*a)) target = constrain(target, a->softMin, a->softMax);
      else if (a->homed && a->limitPin >= 0 && target < 0) target = 0;
      if (target == a->pos) break;
      a->target = target;
      startMotion(*a, MOVE, target > a->pos ? 1 : -1, atof(t3));
      break;
    }
    case 'H': {
      if (a->limitPin < 0) { msg('!', a, "no limit switch"); break; }
      if (a->mode != IDLE) { msg('!', a, "busy"); break; }
      if (a == &AX_Z && (!AX_X.homed || AX_X.mode != IDLE)) {
        msg('!', a, "home X first");   // Z's switch is referenced to X home
        break;
      }
      a->homed = false;
      if (a == &AX_X) AX_Z.homed = false;
      a->homePhase = 1;
      a->homeCount = 0;
      a->homeStart = a->pos;
      startMotion(*a, HOME, -1, t2 ? atof(t2) : HOME_SPEED);
      msg('>', a, "homing");
      break;
    }
    case 'P':
    case 'R': {
      if (a->mode != IDLE) { msg('!', a, "busy"); break; }
      a->pos = t2 ? atol(t2) : 0;
      a->homed = (c == 'R');
      if (a == &AX_X && !a->homed) AX_Z.homed = false;
      break;
    }
    case 'L': {
      a->softMax = t2 ? max(0L, atol(t2)) : 0;
      a->softMin = t3 ? atol(t3) : 0;
      break;
    }
    case 'C': {
      float acc = t2 ? atof(t2) : 0;
      if (acc < 10 || acc > 50000) { msg('!', a, "accel out of range"); break; }
      a->accel = acc;
      break;
    }
    default:
      msg('!', nullptr, "unknown command");
  }
}

// Start the next queued line once X and Z are both idle.
void runQueue() {
  if (!qCount() || AX_X.mode != IDLE || AX_Z.mode != IDLE) return;
  Seg sg = segQ[qTail];
  qTail = (qTail + 1) % QSIZE;
  qDone++;
  long dx = sg.x - AX_X.pos, dz = sg.z - AX_Z.pos;
  long dom = max(labs(dx), labs(dz));
  if (dom == 0) return;
  // Below START_SPEED there is no ramp, so constant per-axis speeds in the
  // ratio of the moves make both axes finish together.
  if (dx) { AX_X.target = sg.x; startMotion(AX_X, MOVE, dx > 0 ? 1 : -1, sg.v * labs(dx) / dom); }
  if (dz) { AX_Z.target = sg.z; startMotion(AX_Z, MOVE, dz > 0 ? 1 : -1, sg.v * labs(dz) / dom); }
}

char inBuf[48];
uint8_t inLen = 0;

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (inLen) { inBuf[inLen] = 0; handleCommand(inBuf); inLen = 0; }
    } else if (inLen < sizeof(inBuf) - 1) {
      inBuf[inLen++] = ch;
    }
  }
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  setEnabled(false);
  for (uint8_t i = 0; i < NUM_AXES; i++) {
    Axis& a = axes[i];
    pinMode(a.stepPin, OUTPUT);
    pinMode(a.dirPin, OUTPUT);
    digitalWrite(a.stepPin, LOW);
    if (a.limitPin >= 0) pinMode(a.limitPin, INPUT_PULLUP);
    halt(a);
  }
  char ready[16];
  snprintf(ready, sizeof(ready), "ready us=%ld", MICROSTEPS);
  msg('>', nullptr, ready);   // host checks us= against its own MICROSTEPS
}

void loop() {
  static unsigned long lastRamp = micros();
  static unsigned long lastStatus = 0;

  unsigned long now = micros();
  if (now - lastRamp >= RAMP_US) {
    ramp((now - lastRamp) / 1e6);
    lastRamp = now;
  }
  for (uint8_t i = 0; i < NUM_AXES; i++) stepAxis(axes[i], micros());

  readSerial();
  runQueue();

  unsigned long nowMs = millis();
  if (nowMs - lastStatus >= STATUS_MS) {
    lastStatus = nowMs;
    sendStatus();
  }
  pumpOut();
}
