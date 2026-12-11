/*
 * robot_pusher.ino
 * Autonomous 4WD skid-steer robot: finds an object with three VL53L0X sensors,
 * pushes it across the work-area boundary, never crosses the boundary itself
 * (two TCRT5000 line sensors).
 *
 * Target board : Arduino Nano v3.0 (ATmega328P, 16 MHz), 5 V logic
 * Libraries    : "VL53L0X" by Pololu (>= 1.3.0), EEPROM + Wire (bundled with the AVR core)
 * Source of truth for wiring: wiring diagram ЕЗ-01 (sheets 1-4, version v2)
 *
 * Course task 5.32. Several search algorithms can be selected before the start
 * (button SB1) and compared by completion time (CSV line printed to Serial).
 *
 * Every value marked PROVISIONAL is a starting guess, NOT a measurement.
 * It must be calibrated on the real robot (see the calibration section of the report).
 */

// ============================================================================
// 0. BUILD OPTIONS
// ============================================================================
#define FW_VERSION "0.1"
#define SERIAL_BAUD 115200UL

// XSHUT wiring. The wiring diagram (sheet 1, table 1) and the task text disagree:
//   1 = diagram v2 : A0 = centre, A1 = left,   A2 = right
//   0 = task text  : A0 = left,   A1 = centre, A2 = right
// Check with serial command 't' (sensor orientation test) after wiring.
#define XSHUT_MAP_SCHEMATIC 1

// Watchdog is OFF by default: Nano clones with the OLD bootloader can enter a
// reset loop when the watchdog fires. Enable only if your bootloader is known to be good.
#define USE_WATCHDOG 0

// Safety gates. Keep at 0 for real runs.
#define ALLOW_UNCALIBRATED_START 0   // 1 = allow start without TCRT5000 calibration (bench only!)
#define ALLOW_UNVERIFIED_MOTORS 0    // 1 = allow start without motor-direction confirmation

#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <VL53L0X.h>
#include "Target.h"
#if USE_WATCHDOG
#include <avr/wdt.h>
#endif

// ============================================================================
// 1. PIN MAP (as specified in the task and checked against the wiring diagram)
// ============================================================================
#if XSHUT_MAP_SCHEMATIC
static const uint8_t PIN_XSHUT[3] = { A1, A0, A2 };   // index: LEFT, CENTER, RIGHT
#else
static const uint8_t PIN_XSHUT[3] = { A0, A1, A2 };
#endif
// I2C: SDA = A4, SCL = A5 (hardware TWI, used through Wire)
static const uint8_t PIN_LINE_LEFT  = A6;   // TCRT5000 AO, left  (analog-only pin)
static const uint8_t PIN_LINE_RIGHT = A7;   // TCRT5000 AO, right (analog-only pin)
static const uint8_t PIN_ML_A = 5;          // MX1508 IN1 (left  channel, "forward" input)
static const uint8_t PIN_ML_B = 6;          // MX1508 IN2 (left  channel, "reverse" input)
static const uint8_t PIN_MR_A = 9;          // MX1508 IN3 (right channel, "forward" input)
static const uint8_t PIN_MR_B = 10;         // MX1508 IN4 (right channel, "reverse" input)
static const uint8_t PIN_BTN_SELECT = 7;    // SB1: algorithm select (wiring diagram label)
static const uint8_t PIN_BTN_START  = 8;    // SB2: start / abort    (wiring diagram label)
static const uint8_t PIN_LED = LED_BUILTIN; // on-board LED of the Nano (D13), no extra hardware
static const uint8_t PIN_RANDOM_SEED = A3;  // unconnected analog pin, used only as entropy

// ============================================================================
// 2. CONFIGURATION (all values PROVISIONAL unless stated otherwise)
// ============================================================================
enum Side : uint8_t { SIDE_LEFT = 0, SIDE_CENTER = 1, SIDE_RIGHT = 2 };

// ---- VL53L0X ----
static const uint8_t  TOF_ADDR[3]           = { 0x30, 0x31, 0x32 };  // new I2C addresses (L, C, R)
static const uint16_t TOF_IO_TIMEOUT_MS     = 50;     // library timeout (used by init only, polling is non-blocking)
static const uint32_t TOF_TIMING_BUDGET_US  = 33000;  // ~30 Hz per sensor
static const uint16_t TOF_OUT_OF_RANGE_MM   = 8000;   // raw value >= this means "nothing in range" (not an error)
static const uint16_t TOF_MIN_VALID_MM      = 20;     // PROVISIONAL: closer readings are ignored
static const uint16_t DETECT_MAX_MM         = 500;    // PROVISIONAL: farther objects are ignored
static const uint16_t TOF_STALE_MS          = 300;    // no fresh data for this long -> sensor fault
static const uint8_t  TOF_MAX_COMM_ERRORS   = 8;      // consecutive I2C errors -> sensor fault
static const uint16_t NO_OBJECT             = 0xFFFF;

// ---- TCRT5000 (boundary) ----
static const int16_t  LINE_MIN_SPAN         = 60;     // minimum |line - floor| in ADC counts, else calibration is rejected
static const uint8_t  LINE_ON_PERCENT       = 40;     // boundary when reading moved >= 40 % from floor towards line
static const uint8_t  LINE_OFF_PERCENT      = 25;     // released when it falls back below 25 % (hysteresis)
static const uint8_t  LINE_CONFIRM_SAMPLES  = 2;      // consecutive samples needed to declare a boundary
static const uint16_t LINE_RAIL_FAULT_MS    = 500;    // AO stuck at 0 or 1023 this long -> wiring fault
static const uint16_t LINE_SAMPLE_MS        = 1000;   // duration of one calibration sample

// ---- Motors / MX1508 ----
static const uint8_t  MOTOR_UPDATE_MS       = 5;
static const uint8_t  RAMP_ACCEL_STEP       = 6;      // PWM counts per update when speeding up
static const uint8_t  RAMP_DECEL_STEP       = 20;     // PWM counts per update when slowing down
static const uint8_t  MIN_PWM               = 45;     // PROVISIONAL: dead-band of the motors (measure!)
static const uint8_t  MAX_PWM               = 220;    // PROVISIONAL: global speed cap
static const uint16_t BRAKE_MS              = 60;     // active brake (both inputs HIGH) before coasting

// ---- Speeds (0..255 scale) ----
static const int16_t  SEARCH_SPEED          = 85;     // PROVISIONAL
static const int16_t  SPIN_SPEED            = 90;     // PROVISIONAL: rotation in place
static const int16_t  APPROACH_SPEED_FAR    = 100;    // PROVISIONAL
static const int16_t  APPROACH_SPEED_NEAR   = 70;     // PROVISIONAL
static const int16_t  PUSH_SPEED            = 130;    // PROVISIONAL: pushing needs torque
static const int16_t  RECOVERY_SPEED        = 80;     // PROVISIONAL
static const int16_t  TEST_SPEED            = 90;     // motor test speed
static const int16_t  STEER_GAIN            = 30;     // PROVISIONAL: PWM difference per bearing unit

// ---- Target logic ----
static const uint16_t COHERENCE_MM          = 80;     // two sensors "see the same object" if distances differ less
static const uint16_t TARGET_CONFIRM_MS     = 60;     // target must be stable this long before APPROACH
static const uint16_t LOST_GRACE_MS         = 300;    // target may disappear this long before it counts as lost
static const uint16_t APPROACH_SLOW_MM      = 250;    // start slowing down
static const uint16_t PUSH_ENTER_MM         = 90;     // PROVISIONAL: switch to PUSH at this distance
static const uint16_t PUSH_EXIT_MM          = 200;    // object this far during PUSH -> it slipped away
static const uint16_t PUSH_KEEP_MM          = 130;    // object within this distance refreshes the "in contact" timer
static const uint16_t PUSH_BLIND_MS         = 2500;   // VL53L0X cannot see closer than ~30 mm: keep pushing "blind"
static const uint32_t PUSH_MAX_MS           = 6000;   // PROVISIONAL: limit of one continuous push (stall protection)

// ---- Boundary recovery ----
static const uint16_t BACKUP_MIN_MS         = 200;    // PROVISIONAL
static const uint16_t BACKUP_EXTRA_MS       = 150;    // PROVISIONAL
static const uint16_t BACKUP_MAX_MS         = 1200;   // still on the line after this -> ERROR_STOP
static const uint16_t CLEAR_CONFIRM_MS      = 80;
static const uint16_t TURN_AWAY_MS          = 450;    // PROVISIONAL: turn after a one-sided detection
static const uint16_t TURN_BOTH_MS          = 800;    // PROVISIONAL: turn after a two-sided detection
static const uint16_t TURN_RANDOM_EXTRA_MS  = 400;    // added at random (RANDOM algorithm only)
static const uint16_t RECOVERY_WINDOW_MS    = 3000;   // events closer than this count as one "streak"
static const uint8_t  MAX_RECOVERY_STREAK   = 6;      // more -> ERROR_STOP (robot is stuck at the boundary)

// ---- Search algorithms ----
static const uint16_t SPIN_FULL_TURN_MS     = 1800;   // PROVISIONAL: time of a ~360 deg rotation at SPIN_SPEED (measure!)
static const uint16_t SPIN_ADVANCE_MS       = 700;    // forward step between rotations
static const uint16_t ZIGZAG_ARC_MS         = 1200;   // duration of one arc
static const uint8_t  ZIGZAG_INNER_PERCENT  = 25;     // inner wheel speed as % of outer wheel
static const uint16_t SPIRAL_GROW_MS        = 14000;  // time for the spiral to open up to a straight line
static const uint8_t  SPIRAL_START_PERCENT  = 5;
static const uint16_t RANDOM_STRAIGHT_MIN_MS = 900;
static const uint16_t RANDOM_STRAIGHT_MAX_MS = 2400;
static const uint16_t RANDOM_TURN_MIN_MS    = 250;
static const uint16_t RANDOM_TURN_MAX_MS    = 900;

// ---- Run control ----
static const uint16_t START_DELAY_MS        = 3000;   // countdown after SB2 so the operator can step away
static const uint32_t RUN_TIMEOUT_MS        = 120000UL; // PROVISIONAL: one run is aborted after this time
static const uint16_t BTN_DEBOUNCE_MS       = 30;
static const uint16_t BTN_CHORD_MS          = 1500;   // SB1 + SB2 held together: leave ERROR_STOP

// ============================================================================
// 3. TYPES AND GLOBAL STATE
// ============================================================================
enum State : uint8_t {
  ST_INIT, ST_IDLE, ST_COUNTDOWN, ST_SEARCH, ST_APPROACH, ST_PUSH, ST_BOUNDARY, ST_DONE, ST_ERROR
};
enum SearchAlgo : uint8_t { ALGO_SPIN = 0, ALGO_ZIGZAG, ALGO_SPIRAL, ALGO_RANDOM, ALGO_COUNT };
enum Outcome : uint8_t { OUT_NONE = 0, OUT_COMPLETE_PROBABLE, OUT_TIMEOUT, OUT_ABORTED, OUT_ERROR };
enum BoundaryPhase : uint8_t { BP_BRAKE, BP_REVERSE, BP_EXTRA, BP_TURN };

// ---- distance sensors ----
struct TofSensor {
  VL53L0X dev;
  uint16_t hist[3];
  uint8_t  histCount;
  uint8_t  histIdx;
  uint16_t rangeMm;        // median-filtered raw range (may be >= TOF_OUT_OF_RANGE_MM)
  uint16_t objMm;          // filtered distance if an object is inside the detection window, else NO_OBJECT
  uint32_t lastGoodMs;     // last time fresh data was received
  uint8_t  commErrors;     // consecutive I2C errors
  bool     alive;
};
static TofSensor tof[3];
static bool tofReady = false;

// ---- boundary sensors ----
struct LineSensor {
  uint8_t  pin;
  int16_t  raw;
  int16_t  floorVal;       // calibrated reading over the floor
  int16_t  lineVal;        // calibrated reading over the boundary line
  bool     calibrated;
  int8_t   scorePct;       // 0 = floor, 100 = line (can exceed 0..100)
  bool     active;         // boundary currently detected (with hysteresis)
  uint8_t  confirm;
  uint32_t railSinceMs;    // start of "AO stuck at a rail" condition (0 = none)
};
static LineSensor line[2];   // index 0 = left, 1 = right

// ---- motors ----
struct MotorChannel {
  uint8_t pinFwd;
  uint8_t pinRev;
  bool    invert;
  int16_t target;          // -255..255 requested
  int16_t current;         // -255..255 after ramp
};
static MotorChannel motorL = { PIN_ML_A, PIN_ML_B, false, 0, 0 };
static MotorChannel motorR = { PIN_MR_A, PIN_MR_B, false, 0, 0 };
static uint32_t motorLastUpdateMs = 0;
static uint32_t brakeUntilMs = 0;

// ---- persistent settings (EEPROM) ----
struct Settings {
  uint8_t magic;
  uint8_t version;
  int16_t floorVal[2];
  int16_t lineVal[2];
  uint8_t calMask;         // bit0 = left calibrated, bit1 = right calibrated
  uint8_t invertLeft;
  uint8_t invertRight;
  uint8_t motorsVerified;
  uint8_t algo;
  uint8_t crc;
};
static const uint8_t SETTINGS_MAGIC = 0xA5;
static const uint8_t SETTINGS_VERSION = 1;
static Settings cfg;

// ---- buttons ----
struct Button {
  uint8_t  pin;
  bool     raw;            // last raw level (true = pressed)
  bool     stable;         // debounced level (true = pressed)
  uint32_t changedMs;
  bool     pressEvent;
};
static Button btnSelect = { PIN_BTN_SELECT, false, false, 0, false };
static Button btnStart  = { PIN_BTN_START,  false, false, 0, false };
static uint32_t chordSinceMs = 0;

// ---- run statistics ----
struct RunStats {
  uint32_t startMs;
  uint32_t firstDetectMs;  // relative to start, 0 = not detected yet
  uint32_t completeMs;     // relative to start
  uint8_t  boundaryEvents;
  uint8_t  pushAttempts;
  uint8_t  lostEvents;
  Outcome  outcome;
};
static RunStats run;
static bool runActive = false;
static uint16_t runCounter = 0;

struct AlgoSummary { uint16_t runs; uint16_t completed; uint32_t sumCompleteMs; };
static AlgoSummary summary[ALGO_COUNT];

// ---- state machine ----
static State state = ST_INIT;
static uint32_t stateMs = 0;
static SearchAlgo algo = ALGO_SPIN;

// target tracking
static uint32_t targetSeenSinceMs = 0;
static bool     targetSeen = false;
static uint32_t lastTargetMs = 0;
static uint32_t lastCloseMs = 0;
static int8_t   lastBearing = 0;
static uint16_t lastDistMm = NO_OBJECT;

// boundary recovery
static BoundaryPhase bPhase = BP_BRAKE;
static uint32_t bPhaseMs = 0;
static uint32_t bClearSinceMs = 0;
static uint8_t  bMask = 0;               // 1 = left, 2 = right, 3 = both
static int8_t   bTurnDir = 1;            // +1 = turn right (clockwise), -1 = turn left
static uint16_t bTurnDurationMs = 0;
static bool     completionPending = false;
static uint32_t lastRecoveryEndMs = 0;
static uint8_t  recoveryStreak = 0;
static int8_t   lastBothTurnDir = -1;

// search algorithm working variables
static uint8_t  sPhase = 0;
static uint32_t sPhaseMs = 0;
static uint32_t sPhaseDurMs = 0;
static int8_t   sDir = 1;                // +1 = right/clockwise, -1 = left/counter-clockwise
static uint32_t sSpiralStartMs = 0;

// diagnostics
static bool diagStream = false;
static uint32_t diagLastMs = 0;
static const __FlashStringHelper *lastErrorMsg = nullptr;

// LED
static uint32_t ledLastMs = 0;

// ============================================================================
// 4. SMALL HELPERS
// ============================================================================
static inline int16_t clampI16(int32_t v, int16_t lo, int16_t hi) {
  return (int16_t)(v < lo ? lo : (v > hi ? hi : v));
}

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return (a > b) ? a : b;
}

static uint8_t settingsCrc(const Settings &s) {
  const uint8_t *p = (const uint8_t *)&s;
  uint8_t x = 0x5A;
  for (size_t i = 0; i < sizeof(Settings) - 1; i++) x ^= p[i] + (uint8_t)i;
  return x;
}

static void saveSettings() {
  cfg.magic = SETTINGS_MAGIC;
  cfg.version = SETTINGS_VERSION;
  cfg.crc = settingsCrc(cfg);
  EEPROM.put(0, cfg);          // put() writes only the bytes that changed
}

static void loadSettings() {
  EEPROM.get(0, cfg);
  if (cfg.magic != SETTINGS_MAGIC || cfg.version != SETTINGS_VERSION || cfg.crc != settingsCrc(cfg)) {
    memset(&cfg, 0, sizeof(cfg));
    Serial.println(F("[CFG] no valid settings in EEPROM: defaults used"));
  }
  if (cfg.algo >= ALGO_COUNT) cfg.algo = 0;
  algo = (SearchAlgo)cfg.algo;
  motorL.invert = cfg.invertLeft != 0;
  motorR.invert = cfg.invertRight != 0;
  for (uint8_t i = 0; i < 2; i++) {
    line[i].floorVal = cfg.floorVal[i];
    line[i].lineVal = cfg.lineVal[i];
    line[i].calibrated = (cfg.calMask & (1 << i)) != 0;
  }
}

static const __FlashStringHelper *algoName(SearchAlgo a) {
  switch (a) {
    case ALGO_SPIN:   return F("SPIN_SCAN");
    case ALGO_ZIGZAG: return F("ZIGZAG");
    case ALGO_SPIRAL: return F("SPIRAL");
    case ALGO_RANDOM: return F("RANDOM_WALK");
    default:          return F("?");
  }
}

static const __FlashStringHelper *stateName(State s) {
  switch (s) {
    case ST_INIT:      return F("INITIALIZATION");
    case ST_IDLE:      return F("IDLE");
    case ST_COUNTDOWN: return F("COUNTDOWN");
    case ST_SEARCH:    return F("SEARCH");
    case ST_APPROACH:  return F("APPROACH");
    case ST_PUSH:      return F("PUSH");
    case ST_BOUNDARY:  return F("BOUNDARY_AVOIDANCE");
    case ST_DONE:      return F("DONE");
    case ST_ERROR:     return F("ERROR_STOP");
    default:           return F("?");
  }
}

static const __FlashStringHelper *outcomeName(Outcome o) {
  switch (o) {
    case OUT_COMPLETE_PROBABLE: return F("COMPLETE_PROBABLE");
    case OUT_TIMEOUT:           return F("TIMEOUT");
    case OUT_ABORTED:           return F("ABORTED");
    case OUT_ERROR:             return F("ERROR");
    default:                    return F("NONE");
  }
}

// ============================================================================
// 5. MOTOR CONTROL (MX1508)
// MX1508 truth table per channel (IN_fwd, IN_rev): 00 = coast, 10 = forward,
// 01 = reverse, 11 = brake. Only ONE input of a channel is ever driven with PWM,
// the other one is held LOW, so a channel can never be driven by two PWM signals.
// ============================================================================
static void writeChannel(const MotorChannel &m, int16_t signedPwm) {
  if (m.invert) signedPwm = -signedPwm;
  int16_t mag = signedPwm < 0 ? -signedPwm : signedPwm;
  if (mag == 0) {
    digitalWrite(m.pinFwd, LOW);
    digitalWrite(m.pinRev, LOW);
    return;
  }
  // dead-band compensation: map 1..255 -> MIN_PWM..255
  uint8_t pwm = (uint8_t)(MIN_PWM + ((int32_t)(mag - 1) * (255 - MIN_PWM)) / 254);
  if (signedPwm > 0) {
    digitalWrite(m.pinRev, LOW);      // release the opposite input first
    analogWrite(m.pinFwd, pwm);
  } else {
    digitalWrite(m.pinFwd, LOW);
    analogWrite(m.pinRev, pwm);
  }
}

static void brakeBothHigh() {
  digitalWrite(PIN_ML_A, HIGH); digitalWrite(PIN_ML_B, HIGH);
  digitalWrite(PIN_MR_A, HIGH); digitalWrite(PIN_MR_B, HIGH);
}

static void coastBoth() {
  digitalWrite(PIN_ML_A, LOW); digitalWrite(PIN_ML_B, LOW);
  digitalWrite(PIN_MR_A, LOW); digitalWrite(PIN_MR_B, LOW);
}

// Immediate stop without ramp: short active brake, then coast (handled in motorsUpdate).
static void brakeStop(uint32_t now) {
  motorL.target = motorL.current = 0;
  motorR.target = motorR.current = 0;
  brakeBothHigh();
  brakeUntilMs = now + BRAKE_MS;
}

// Immediate stop, coasting (used at start-up and in tests).
static void stopMotors() {
  motorL.target = motorL.current = 0;
  motorR.target = motorR.current = 0;
  brakeUntilMs = 0;
  coastBoth();
}

// Requested speeds: -255..255, positive = that side drives the robot forward.
// The command is validated, capped and applied through the ramp in motorsUpdate().
static void setMotorSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
  motorL.target = clampI16(leftSpeed, -(int16_t)MAX_PWM, (int16_t)MAX_PWM);
  motorR.target = clampI16(rightSpeed, -(int16_t)MAX_PWM, (int16_t)MAX_PWM);
}
static void moveForward(int16_t s)  { setMotorSpeeds(s, s); }
static void moveBackward(int16_t s) { setMotorSpeeds(-s, -s); }
static void turnLeft(int16_t s)     { setMotorSpeeds(-s, s); }   // counter-clockwise, in place
static void turnRight(int16_t s)    { setMotorSpeeds(s, -s); }   // clockwise, in place

static int16_t rampToward(int16_t cur, int16_t goal) {
  // Never reverse the direction abruptly: pass through zero first.
  if ((cur > 0 && goal < 0) || (cur < 0 && goal > 0)) goal = 0;
  int16_t step;
  bool slowingDown = (goal == 0) || ((cur > 0) == (goal > 0) && abs(goal) < abs(cur));
  step = slowingDown ? RAMP_DECEL_STEP : RAMP_ACCEL_STEP;
  if (cur < goal) { cur += step; if (cur > goal) cur = goal; }
  else if (cur > goal) { cur -= step; if (cur < goal) cur = goal; }
  return cur;
}

static void motorsUpdate(uint32_t now) {
  if (brakeUntilMs != 0) {
    if ((int32_t)(now - brakeUntilMs) < 0) return;   // still braking
    brakeUntilMs = 0;
    coastBoth();
  }
  if ((uint32_t)(now - motorLastUpdateMs) < MOTOR_UPDATE_MS) return;
  motorLastUpdateMs = now;
  int16_t l = rampToward(motorL.current, motorL.target);
  int16_t r = rampToward(motorR.current, motorR.target);
  if (l != motorL.current) { motorL.current = l; writeChannel(motorL, l); }
  if (r != motorR.current) { motorR.current = r; writeChannel(motorR, r); }
}

// ============================================================================
// 6. BUTTONS (non-blocking debounce, active LOW with INPUT_PULLUP)
// ============================================================================
static void buttonUpdate(Button &b, uint32_t now) {
  bool pressed = (digitalRead(b.pin) == LOW);
  if (pressed != b.raw) { b.raw = pressed; b.changedMs = now; }
  if (b.raw != b.stable && (uint32_t)(now - b.changedMs) >= BTN_DEBOUNCE_MS) {
    b.stable = b.raw;
    if (b.stable) b.pressEvent = true;
  }
}

static bool takePress(Button &b) {
  bool e = b.pressEvent;
  b.pressEvent = false;
  return e;
}

static void buttonsUpdate(uint32_t now) {
  buttonUpdate(btnSelect, now);
  buttonUpdate(btnStart, now);
  if (btnSelect.stable && btnStart.stable) {
    if (chordSinceMs == 0) chordSinceMs = now ? now : 1;
  } else {
    chordSinceMs = 0;
  }
}

static bool chordHeld(uint32_t now) {
  return chordSinceMs != 0 && (uint32_t)(now - chordSinceMs) >= BTN_CHORD_MS;
}

// ============================================================================
// 7. DISTANCE SENSORS (VL53L0X, Pololu library)
// ============================================================================
static void tofPushSample(TofSensor &s, uint16_t mm) {
  s.hist[s.histIdx] = mm;
  s.histIdx = (s.histIdx + 1) % 3;
  if (s.histCount < 3) s.histCount++;
  s.rangeMm = (s.histCount < 3) ? mm : median3(s.hist[0], s.hist[1], s.hist[2]);
  bool inWindow = (s.rangeMm >= TOF_MIN_VALID_MM) && (s.rangeMm <= DETECT_MAX_MM);
  s.objMm = inWindow ? s.rangeMm : NO_OBJECT;
}

// Sequential initialisation: only one sensor is awake while its address is changed.
static bool tofInit() {
  for (uint8_t i = 0; i < 3; i++) {              // hold all sensors in reset
    pinMode(PIN_XSHUT[i], OUTPUT);
    digitalWrite(PIN_XSHUT[i], LOW);
  }
  delay(10);
  Wire.begin();
  Wire.setClock(400000UL);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);               // do not hang forever on a stuck bus
#endif
  for (uint8_t i = 0; i < 3; i++) {
    TofSensor &s = tof[i];
    s.histCount = 0; s.histIdx = 0; s.rangeMm = TOF_OUT_OF_RANGE_MM; s.objMm = NO_OBJECT;
    s.commErrors = 0; s.alive = false;
    pinMode(PIN_XSHUT[i], INPUT);                // release XSHUT (Hi-Z), NEVER drive it HIGH (2.8 V pin)
    delay(10);
    s.dev.setTimeout(TOF_IO_TIMEOUT_MS);
    if (!s.dev.init()) {
      Serial.print(F("[TOF] init FAILED for sensor ")); Serial.println(i);
      return false;
    }
    s.dev.setAddress(TOF_ADDR[i]);
    if (s.dev.readReg(VL53L0X::IDENTIFICATION_MODEL_ID) != 0xEE || s.dev.last_status != 0) {
      Serial.print(F("[TOF] sensor does not answer on new address: ")); Serial.println(i);
      return false;
    }
    s.dev.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
    s.dev.startContinuous();                     // back-to-back measurements
    s.lastGoodMs = millis();
    s.alive = true;
    Serial.print(F("[TOF] sensor ")); Serial.print(i == 0 ? F("LEFT") : (i == 1 ? F("CENTER") : F("RIGHT")));
    Serial.print(F(" ready, addr 0x")); Serial.println(TOF_ADDR[i], HEX);
  }
  return true;
}

// Non-blocking: polls ONE sensor per call (round robin), reads only when data is ready.
static void tofPoll(uint32_t now) {
  static uint8_t next = 0;
  TofSensor &s = tof[next];
  uint8_t idx = next;
  next = (next + 1) % 3;
  (void)idx;
  if (!s.alive) return;
  uint8_t st = s.dev.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  bool bad = (s.dev.last_status != 0);
#ifdef WIRE_HAS_TIMEOUT
  if (Wire.getWireTimeoutFlag()) { Wire.clearWireTimeoutFlag(); bad = true; }
#endif
  if (bad) { if (s.commErrors < 255) s.commErrors++; return; }
  if ((st & 0x07) == 0) return;                  // no new measurement yet
  uint16_t mm = s.dev.readRangeContinuousMillimeters();
  if (s.dev.last_status != 0 || mm == 0xFFFF) { if (s.commErrors < 255) s.commErrors++; return; }
  s.commErrors = 0;
  s.lastGoodMs = now;
  tofPushSample(s, mm >= TOF_OUT_OF_RANGE_MM ? TOF_OUT_OF_RANGE_MM : mm);
}

// Returns true if every distance sensor is healthy. Otherwise sets lastErrorMsg.
static bool tofHealthy(uint32_t now) {
  for (uint8_t i = 0; i < 3; i++) {
    if (!tof[i].alive) { lastErrorMsg = F("distance sensor not initialised"); return false; }
    if (tof[i].commErrors >= TOF_MAX_COMM_ERRORS) { lastErrorMsg = F("I2C communication errors (VL53L0X)"); return false; }
    if ((uint32_t)(now - tof[i].lastGoodMs) > TOF_STALE_MS) { lastErrorMsg = F("VL53L0X data timeout"); return false; }
  }
  return true;
}

// ============================================================================
// 8. BOUNDARY SENSORS (TCRT5000, analog)
// score = 100 * (raw - floor) / (line - floor): works for either polarity.
// ============================================================================
static int16_t readAnalogSettled(uint8_t pin) {
  analogRead(pin);                               // throw away: lets the ADC mux settle
  return (int16_t)((analogRead(pin) + analogRead(pin) + 1) / 2);
}

static bool lineCalibrationValid() {
  return line[0].calibrated && line[1].calibrated;
}

static void lineUpdate(uint32_t now) {
  for (uint8_t i = 0; i < 2; i++) {
    LineSensor &ls = line[i];
    ls.raw = readAnalogSettled(ls.pin);
    // wiring fault detection: AO glued to a rail
    if (ls.raw <= 3 || ls.raw >= 1020) { if (ls.railSinceMs == 0) ls.railSinceMs = now ? now : 1; }
    else ls.railSinceMs = 0;
    if (!ls.calibrated) { ls.active = false; continue; }
    int32_t span = (int32_t)ls.lineVal - ls.floorVal;
    ls.scorePct = (int8_t)constrain(((int32_t)(ls.raw - ls.floorVal) * 100L) / span, -100, 127);
    if (!ls.active) {
      if (ls.scorePct >= (int8_t)LINE_ON_PERCENT) {
        if (++ls.confirm >= LINE_CONFIRM_SAMPLES) { ls.active = true; ls.confirm = 0; }
      } else ls.confirm = 0;
    } else if (ls.scorePct <= (int8_t)LINE_OFF_PERCENT) {
      ls.active = false; ls.confirm = 0;
    }
  }
}

static uint8_t lineMask() { return (line[0].active ? 1 : 0) | (line[1].active ? 2 : 0); }

static bool lineHealthy(uint32_t now) {
  for (uint8_t i = 0; i < 2; i++) {
    if (line[i].railSinceMs != 0 && (uint32_t)(now - line[i].railSinceMs) > LINE_RAIL_FAULT_MS) {
      lastErrorMsg = F("TCRT5000 AO stuck at 0 or 1023 (wiring?)");
      return false;
    }
  }
  return true;
}

// Average + min/max over a time window (blocking, used only in calibration, motors stopped).
static void lineSample(int16_t avg[2], int16_t spread[2]) {
  int32_t sum[2] = { 0, 0 };
  int16_t mn[2] = { 1023, 1023 }, mx[2] = { 0, 0 };
  uint16_t n = 0;
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < LINE_SAMPLE_MS) {
    for (uint8_t i = 0; i < 2; i++) {
      int16_t v = readAnalogSettled(line[i].pin);
      sum[i] += v;
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
    n++;
  }
  for (uint8_t i = 0; i < 2; i++) {
    avg[i] = n ? (int16_t)(sum[i] / n) : 0;
    spread[i] = mx[i] - mn[i];
  }
}

// ============================================================================
// 9. TARGET EVALUATION
// ============================================================================
static Target evaluateTarget() {
  Target t = { false, 0, NO_OBJECT };
  uint16_t l = tof[SIDE_LEFT].objMm, c = tof[SIDE_CENTER].objMm, r = tof[SIDE_RIGHT].objMm;
  bool hl = l != NO_OBJECT, hc = c != NO_OBJECT, hr = r != NO_OBJECT;
  if (!hl && !hc && !hr) return t;
  t.found = true;
  uint16_t nearest = NO_OBJECT;
  if (hl && l < nearest) nearest = l;
  if (hc && c < nearest) nearest = c;
  if (hr && r < nearest) nearest = r;
  t.distMm = nearest;
  if (hc) {
    t.bearing = 0;
    // an adjacent sensor that sees the SAME object (similar distance) shifts the bearing slightly
    bool coherL = hl && (l > c ? l - c : c - l) <= COHERENCE_MM;
    bool coherR = hr && (r > c ? r - c : c - r) <= COHERENCE_MM;
    if (coherL && !coherR) t.bearing = -1;
    else if (coherR && !coherL) t.bearing = +1;
  } else if (hl && hr) {
    uint16_t d = (l > r) ? l - r : r - l;
    t.bearing = (d <= COHERENCE_MM) ? 0 : (l < r ? -1 : +1);
  } else if (hl) {
    t.bearing = -2;
  } else {
    t.bearing = +2;
  }
  return t;
}

// Differential steering around a base speed. bearing < 0 means the target is on the left.
static void driveTowardBearing(int16_t base, int8_t bearing) {
  int16_t corr = (int16_t)bearing * STEER_GAIN;
  setMotorSpeeds(base + corr, base - corr);
}

// ============================================================================
// 10. SEARCH ALGORITHMS (time based; the robot has no odometry or compass)
// ============================================================================
static void searchReset(uint32_t now) {
  sPhase = 0;
  sPhaseMs = now;
  sSpiralStartMs = now;
  switch (algo) {
    case ALGO_SPIN:   sPhaseDurMs = SPIN_FULL_TURN_MS; break;
    case ALGO_ZIGZAG: sPhaseDurMs = ZIGZAG_ARC_MS / 2; break;     // first arc is half length: starts centred
    case ALGO_SPIRAL: sPhaseDurMs = SPIRAL_GROW_MS; break;
    case ALGO_RANDOM: sPhaseDurMs = (uint32_t)random(RANDOM_STRAIGHT_MIN_MS, RANDOM_STRAIGHT_MAX_MS); break;
    default: break;
  }
}

// Called every loop while no target is confirmed.
static void searchStep(uint32_t now) {
  bool phaseOver = (uint32_t)(now - sPhaseMs) >= sPhaseDurMs;
  switch (algo) {
    case ALGO_SPIN:
      // phase 0: rotate in place for one full turn, phase 1: advance a little, repeat
      if (sPhase == 0) {
        if (sDir > 0) turnRight(SPIN_SPEED); else turnLeft(SPIN_SPEED);
        if (phaseOver) { sPhase = 1; sPhaseMs = now; sPhaseDurMs = SPIN_ADVANCE_MS; }
      } else {
        moveForward(SEARCH_SPEED);
        if (phaseOver) { sPhase = 0; sPhaseMs = now; sPhaseDurMs = SPIN_FULL_TURN_MS; sDir = -sDir; }
      }
      break;

    case ALGO_ZIGZAG: {
      // alternating arcs: the inner wheel runs slower, so the robot sweeps a band while advancing
      int16_t inner = (int16_t)((int32_t)SEARCH_SPEED * ZIGZAG_INNER_PERCENT / 100);
      if (sDir > 0) setMotorSpeeds(SEARCH_SPEED, inner);   // arc to the right
      else          setMotorSpeeds(inner, SEARCH_SPEED);   // arc to the left
      if (phaseOver) { sDir = -sDir; sPhaseMs = now; sPhaseDurMs = ZIGZAG_ARC_MS; }
      break;
    }

    case ALGO_SPIRAL: {
      // outward spiral: the inner/outer wheel speed ratio grows from SPIRAL_START_PERCENT to 100 %
      uint32_t el = now - sSpiralStartMs;
      if (el >= SPIRAL_GROW_MS) {                          // spiral is a straight line now: start a new one
        sSpiralStartMs = now; sDir = -sDir; el = 0;
      }
      int32_t pct = SPIRAL_START_PERCENT + (int32_t)(100 - SPIRAL_START_PERCENT) * (int32_t)el / (int32_t)SPIRAL_GROW_MS;
      int16_t inner = (int16_t)((int32_t)SEARCH_SPEED * pct / 100);
      if (sDir > 0) setMotorSpeeds(SEARCH_SPEED, inner); else setMotorSpeeds(inner, SEARCH_SPEED);
      break;
    }

    case ALGO_RANDOM:
      // random walk: straight for a random time, then turn in place by a random time
      if (sPhase == 0) {
        moveForward(SEARCH_SPEED);
        if (phaseOver) {
          sPhase = 1; sPhaseMs = now;
          sPhaseDurMs = (uint32_t)random(RANDOM_TURN_MIN_MS, RANDOM_TURN_MAX_MS);
          sDir = (random(0, 2) == 0) ? 1 : -1;
        }
      } else {
        if (sDir > 0) turnRight(SPIN_SPEED); else turnLeft(SPIN_SPEED);
        if (phaseOver) {
          sPhase = 0; sPhaseMs = now;
          sPhaseDurMs = (uint32_t)random(RANDOM_STRAIGHT_MIN_MS, RANDOM_STRAIGHT_MAX_MS);
        }
      }
      break;

    default:
      stopMotors();
      break;
  }
}

// ============================================================================
// 11. LED (on-board LED, no extra hardware)
// ============================================================================
static void ledUpdate(uint32_t now) {
  bool on = false;
  switch (state) {
    case ST_IDLE: {
      // show the selected algorithm: (algo+1) short blinks, then a pause, repeating every 2 s
      uint32_t ph = now % 2000UL;
      uint8_t n = (uint8_t)algo + 1;
      on = (ph < (uint32_t)n * 300UL) && ((ph % 300UL) < 120UL);
      break;
    }
    case ST_COUNTDOWN: on = ((now / 100UL) & 1) != 0; break;
    case ST_SEARCH: case ST_APPROACH: case ST_PUSH: case ST_BOUNDARY: on = true; break;
    case ST_DONE:  on = ((now / 500UL) & 1) != 0; break;
    case ST_ERROR: on = ((now / 80UL) & 1) != 0; break;
    default: on = false; break;
  }
  digitalWrite(PIN_LED, on ? HIGH : LOW);
  (void)ledLastMs;
}

// ============================================================================
// 12. STATE MACHINE
// ============================================================================
static void enterState(State s, uint32_t now) {
  state = s;
  stateMs = now;
  Serial.print(F("[STATE] ")); Serial.println(stateName(s));
}

static void enterError(const __FlashStringHelper *msg, uint32_t now) {
  brakeStop(now);
  Serial.print(F("[ERROR] ")); Serial.println(msg);
  if (runActive) {
    run.outcome = OUT_ERROR;
    runActive = false;
    summary[algo].runs++;
    Serial.print(F("RESULT,")); Serial.print(++runCounter); Serial.print(',');
    Serial.print(algoName(algo)); Serial.print(F(",ERROR,")); Serial.print(run.firstDetectMs);
    Serial.print(F(",0,")); Serial.print(run.boundaryEvents); Serial.print(',');
    Serial.print(run.pushAttempts); Serial.print(','); Serial.println(now - run.startMs);
  }
  enterState(ST_ERROR, now);
}

// Common end of a run (completion, timeout, operator abort).
static void finishRun(Outcome o, uint32_t now) {
  brakeStop(now);
  run.outcome = o;
  runActive = false;
  uint32_t total = now - run.startMs;
  if (o == OUT_COMPLETE_PROBABLE) { run.completeMs = total; summary[algo].completed++; summary[algo].sumCompleteMs += total; }
  summary[algo].runs++;
  Serial.print(F("RESULT,")); Serial.print(++runCounter); Serial.print(',');
  Serial.print(algoName(algo)); Serial.print(',');
  Serial.print(outcomeName(o)); Serial.print(',');
  Serial.print(run.firstDetectMs); Serial.print(',');
  Serial.print(o == OUT_COMPLETE_PROBABLE ? run.completeMs : 0UL); Serial.print(',');
  Serial.print(run.boundaryEvents); Serial.print(',');
  Serial.print(run.pushAttempts); Serial.print(',');
  Serial.println(total);
  if (o == OUT_COMPLETE_PROBABLE) {
    Serial.println(F("[INFO] completion is INFERRED from sensors (boundary reached while pushing). Confirm the object position manually."));
  }
  enterState(ST_DONE, now);
}

// Reason why a run cannot start now (nullptr = can start).
static const __FlashStringHelper *startBlocker(uint32_t now) {
  if (!tofReady) return F("distance sensors not initialised");
  if (!tofHealthy(now)) return lastErrorMsg;
  if (!lineHealthy(now)) return lastErrorMsg;
#if !ALLOW_UNCALIBRATED_START
  if (!lineCalibrationValid()) return F("TCRT5000 not calibrated (commands f, b, k)");
#endif
#if !ALLOW_UNVERIFIED_MOTORS
  if (!cfg.motorsVerified) return F("motor directions not confirmed (commands m, i, j, o)");
#endif
  if (lineMask() != 0) return F("robot stands on the boundary line");
  return nullptr;
}

static void startBoundary(uint32_t now, uint8_t mask) {
  run.boundaryEvents++;
  bMask = mask;
  // Completion evidence: the boundary was reached while pushing and the target was not declared lost.
  if (state == ST_PUSH) completionPending = true;
  if ((uint32_t)(now - lastRecoveryEndMs) <= RECOVERY_WINDOW_MS) recoveryStreak++; else recoveryStreak = 1;
  if (recoveryStreak > MAX_RECOVERY_STREAK) { enterError(F("stuck at the boundary (too many recoveries)"), now); return; }
  brakeStop(now);
  bPhase = BP_BRAKE;
  bPhaseMs = now;
  bClearSinceMs = 0;
  // turn AWAY from the side that saw the line; the sensors' left/right order comes from the wiring diagram
  if (mask == 1) bTurnDir = +1;               // left sensor on the line -> turn right
  else if (mask == 2) bTurnDir = -1;          // right sensor on the line -> turn left
  else { lastBothTurnDir = -lastBothTurnDir; bTurnDir = lastBothTurnDir; }
  bTurnDurationMs = (mask == 3) ? TURN_BOTH_MS : TURN_AWAY_MS;
  if (algo == ALGO_RANDOM && !completionPending) bTurnDurationMs += (uint16_t)random(0, TURN_RANDOM_EXTRA_MS);
  enterState(ST_BOUNDARY, now);
  Serial.print(F("[BOUNDARY] mask=")); Serial.print(mask);
  Serial.print(F(" raw L/R=")); Serial.print(line[0].raw); Serial.print('/'); Serial.println(line[1].raw);
}

static void boundaryStep(uint32_t now) {
  uint8_t mask = lineMask();
  uint32_t el = now - bPhaseMs;
  switch (bPhase) {
    case BP_BRAKE:
      if (el >= BRAKE_MS + 20) { bPhase = BP_REVERSE; bPhaseMs = now; bClearSinceMs = 0; }
      break;
    case BP_REVERSE:
      moveBackward(RECOVERY_SPEED);
      if (mask == 0) { if (bClearSinceMs == 0) bClearSinceMs = now ? now : 1; }
      else bClearSinceMs = 0;
      if (bClearSinceMs != 0 && (uint32_t)(now - bClearSinceMs) >= CLEAR_CONFIRM_MS && el >= BACKUP_MIN_MS) {
        bPhase = BP_EXTRA; bPhaseMs = now;
      } else if (el > BACKUP_MAX_MS) {
        enterError(F("cannot leave the boundary while reversing"), now);
      }
      break;
    case BP_EXTRA:
      moveBackward(RECOVERY_SPEED);
      if (el >= BACKUP_EXTRA_MS) {
        brakeStop(now);
        lastRecoveryEndMs = now;
        if (completionPending) {
          run.completeMs = now - run.startMs;
          finishRun(OUT_COMPLETE_PROBABLE, now);
          completionPending = false;
        } else {
          bPhase = BP_TURN; bPhaseMs = now + BRAKE_MS + 20;   // small pause before the turn
        }
      }
      break;
    case BP_TURN:
      if ((int32_t)(now - bPhaseMs) < 0) break;                // still pausing
      if (mask != 0) { startBoundary(now, mask); break; }      // line touched again while turning
      if (bTurnDir > 0) turnRight(SPIN_SPEED); else turnLeft(SPIN_SPEED);
      if ((uint32_t)(now - bPhaseMs) >= bTurnDurationMs) {
        brakeStop(now);
        lastRecoveryEndMs = now;
        searchReset(now);
        targetSeen = false;
        enterState(ST_SEARCH, now);
      }
      break;
  }
}

static void fsmStep(uint32_t now) {
  switch (state) {
    case ST_INIT:
      break;                                           // handled in setup()/reinit

    case ST_IDLE:
      if (takePress(btnSelect)) {
        algo = (SearchAlgo)(((uint8_t)algo + 1) % ALGO_COUNT);
        cfg.algo = (uint8_t)algo;
        saveSettings();
        Serial.print(F("[ALGO] selected: ")); Serial.println(algoName(algo));
      }
      if (takePress(btnStart)) {
        const __FlashStringHelper *why = startBlocker(now);
        if (why) { Serial.print(F("[START] refused: ")); Serial.println(why); }
        else {
          Serial.print(F("[START] algorithm ")); Serial.print(algoName(algo));
          Serial.println(F(", countdown..."));
          enterState(ST_COUNTDOWN, now);
        }
      }
      break;

    case ST_COUNTDOWN:
      stopMotors();
      if (takePress(btnStart) || takePress(btnSelect)) {
        Serial.println(F("[START] cancelled"));
        enterState(ST_IDLE, now);
      } else if ((uint32_t)(now - stateMs) >= START_DELAY_MS) {
        const __FlashStringHelper *why = startBlocker(now);
        if (why) { Serial.print(F("[START] refused: ")); Serial.println(why); enterState(ST_IDLE, now); break; }
        memset(&run, 0, sizeof(run));
        run.startMs = now;
        runActive = true;
        completionPending = false;
        recoveryStreak = 0;
        lastRecoveryEndMs = now - RECOVERY_WINDOW_MS - 1;
        sDir = 1;
        searchReset(now);
        targetSeen = false;
        enterState(ST_SEARCH, now);
      }
      break;

    case ST_SEARCH: {
      Target t = evaluateTarget();
      if (t.found) {
        if (!targetSeen) { targetSeen = true; targetSeenSinceMs = now; }
        if ((uint32_t)(now - targetSeenSinceMs) >= TARGET_CONFIRM_MS) {
          if (run.firstDetectMs == 0) run.firstDetectMs = now - run.startMs;
          lastTargetMs = now; lastBearing = t.bearing; lastDistMm = t.distMm;
          enterState(ST_APPROACH, now);
          break;
        }
      } else targetSeen = false;
      searchStep(now);
      break;
    }

    case ST_APPROACH: {
      Target t = evaluateTarget();
      if (t.found) { lastTargetMs = now; lastBearing = t.bearing; lastDistMm = t.distMm; }
      else if ((uint32_t)(now - lastTargetMs) > LOST_GRACE_MS) {
        run.lostEvents++;
        Serial.println(F("[APPROACH] target lost"));
        searchReset(now); targetSeen = false;
        enterState(ST_SEARCH, now);
        break;
      }
      if (t.found && t.distMm <= PUSH_ENTER_MM && t.bearing >= -1 && t.bearing <= 1) {
        run.pushAttempts++;
        lastCloseMs = now;
        enterState(ST_PUSH, now);
        break;
      }
      // speed decreases linearly from FAR to NEAR between APPROACH_SLOW_MM and PUSH_ENTER_MM
      uint16_t d = lastDistMm == NO_OBJECT ? APPROACH_SLOW_MM : lastDistMm;
      int32_t sp;
      if (d >= APPROACH_SLOW_MM) sp = APPROACH_SPEED_FAR;
      else if (d <= PUSH_ENTER_MM) sp = APPROACH_SPEED_NEAR;
      else sp = APPROACH_SPEED_NEAR + (int32_t)(APPROACH_SPEED_FAR - APPROACH_SPEED_NEAR) * (d - PUSH_ENTER_MM) / (APPROACH_SLOW_MM - PUSH_ENTER_MM);
      driveTowardBearing((int16_t)sp, lastBearing);
      break;
    }

    case ST_PUSH: {
      Target t = evaluateTarget();
      if (t.found) {
        lastTargetMs = now; lastBearing = t.bearing; lastDistMm = t.distMm;
        if (t.distMm <= PUSH_KEEP_MM) lastCloseMs = now;
        if (t.distMm > PUSH_EXIT_MM) {                       // object slipped away: re-aim
          Serial.println(F("[PUSH] object moved away, back to APPROACH"));
          enterState(ST_APPROACH, now);
          break;
        }
      }
      // The target is in the sensors' dead zone while it touches the blade: keep pushing "blind"
      // for PUSH_BLIND_MS, then declare it lost.
      if (!t.found && (uint32_t)(now - lastCloseMs) > PUSH_BLIND_MS) {
        run.lostEvents++;
        Serial.println(F("[PUSH] target lost"));
        searchReset(now); targetSeen = false;
        enterState(ST_SEARCH, now);
        break;
      }
      if ((uint32_t)(now - stateMs) > PUSH_MAX_MS) {
        Serial.println(F("[PUSH] push time limit reached (stall protection)"));
        brakeStop(now);
        searchReset(now); targetSeen = false;
        enterState(ST_SEARCH, now);
        break;
      }
      driveTowardBearing(PUSH_SPEED, t.found ? t.bearing : 0);
      break;
    }

    case ST_BOUNDARY:
      boundaryStep(now);
      break;

    case ST_DONE:
      if (takePress(btnStart) || takePress(btnSelect)) enterState(ST_IDLE, now);
      break;

    case ST_ERROR:
      if (chordHeld(now)) {
        Serial.println(F("[ERROR] reset requested by buttons: re-initialising"));
        enterState(ST_INIT, now);
      }
      break;

    default:
      enterError(F("invalid state"), now);
      break;
  }
}

// ============================================================================
// 13. SERIAL COMMANDS (service / calibration interface)
// ============================================================================
static void printHelp() {
  Serial.println(F("Commands (IDLE only unless noted):"));
  Serial.println(F(" h help | s status | d live data on/off | r results summary | t sensor orientation test"));
  Serial.println(F(" m motor test (robot on blocks!) | i/j invert LEFT/RIGHT motors | o confirm motor directions"));
  Serial.println(F(" f sample FLOOR | b sample BOUNDARY line | k compute+save TCRT calibration | x erase settings"));
  Serial.println(F(" During a run ANY serial character or button press aborts the run."));
}

static void printStatus(uint32_t now) {
  Serial.print(F("[STATUS] fw=")); Serial.print(F(FW_VERSION));
  Serial.print(F(" state=")); Serial.print(stateName(state));
  Serial.print(F(" algo=")); Serial.println(algoName(algo));
  Serial.print(F("  tof mm L/C/R: ")); Serial.print(tof[SIDE_LEFT].rangeMm); Serial.print('/');
  Serial.print(tof[SIDE_CENTER].rangeMm); Serial.print('/'); Serial.println(tof[SIDE_RIGHT].rangeMm);
  for (uint8_t i = 0; i < 2; i++) {
    Serial.print(i == 0 ? F("  line LEFT : ") : F("  line RIGHT: "));
    Serial.print(F("raw=")); Serial.print(line[i].raw);
    Serial.print(F(" floor=")); Serial.print(line[i].floorVal);
    Serial.print(F(" line=")); Serial.print(line[i].lineVal);
    Serial.print(F(" cal=")); Serial.print(line[i].calibrated ? 1 : 0);
    Serial.print(F(" score%=")); Serial.print(line[i].scorePct);
    Serial.print(F(" active=")); Serial.println(line[i].active ? 1 : 0);
  }
  Serial.print(F("  invert L/R=")); Serial.print(motorL.invert ? 1 : 0); Serial.print('/');
  Serial.print(motorR.invert ? 1 : 0);
  Serial.print(F(" motorsVerified=")); Serial.print(cfg.motorsVerified);
  Serial.print(F(" tofHealthy=")); Serial.println(tofHealthy(now) ? 1 : 0);
}

static void printSummary() {
  Serial.println(F("algorithm,runs,completed,mean_complete_ms"));
  for (uint8_t a = 0; a < ALGO_COUNT; a++) {
    Serial.print(algoName((SearchAlgo)a)); Serial.print(',');
    Serial.print(summary[a].runs); Serial.print(',');
    Serial.print(summary[a].completed); Serial.print(',');
    if (summary[a].completed) Serial.println(summary[a].sumCompleteMs / summary[a].completed);
    else Serial.println(F("-"));
  }
}

// Wait that can be interrupted by any serial character or button (used by bench tests only).
static bool waitAbortable(uint32_t ms) {
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < ms) {
    uint32_t now = millis();
    motorsUpdate(now);
    buttonsUpdate(now);
    if (Serial.available() || takePress(btnSelect) || takePress(btnStart)) {
      while (Serial.available()) Serial.read();
      stopMotors();
      Serial.println(F("[TEST] aborted"));
      return false;
    }
  }
  return true;
}

static void motorTest() {
  Serial.println(F("[TEST] motor test: put the robot ON BLOCKS (wheels in the air). Any key aborts."));
  Serial.println(F("[TEST] starts in 3 s..."));
  if (!waitAbortable(3000)) return;
  struct Step { int16_t l, r; const __FlashStringHelper *text; };
  const Step steps[] = {
    { TEST_SPEED, 0, F("LEFT side only: wheels must turn FORWARD") },
    { 0, TEST_SPEED, F("RIGHT side only: wheels must turn FORWARD") },
    { TEST_SPEED, TEST_SPEED, F("both sides FORWARD") },
    { -TEST_SPEED, -TEST_SPEED, F("both sides BACKWARD") },
    { -TEST_SPEED, TEST_SPEED, F("turn LEFT in place (counter-clockwise)") },
    { TEST_SPEED, -TEST_SPEED, F("turn RIGHT in place (clockwise)") },
  };
  for (uint8_t i = 0; i < 6; i++) {
    Serial.print(F("[TEST] ")); Serial.println(steps[i].text);
    setMotorSpeeds(steps[i].l, steps[i].r);
    if (!waitAbortable(1500)) return;
    setMotorSpeeds(0, 0);
    if (!waitAbortable(700)) return;
  }
  stopMotors();
  Serial.println(F("[TEST] done. Wrong side direction: use i (left) / j (right), repeat m, then o."));
}

static void orientationTest() {
  Serial.println(F("[TEST] orientation: cover each sensor with a hand, 15 s. Columns: LEFT CENTER RIGHT (mm)"));
  uint32_t t0 = millis(), last = 0;
  while ((uint32_t)(millis() - t0) < 15000UL) {
    uint32_t now = millis();
    tofPoll(now);
    if (Serial.available()) { while (Serial.available()) Serial.read(); break; }
    if ((uint32_t)(now - last) >= 250) {
      last = now;
      Serial.print(tof[SIDE_LEFT].rangeMm); Serial.print('\t');
      Serial.print(tof[SIDE_CENTER].rangeMm); Serial.print('\t');
      Serial.println(tof[SIDE_RIGHT].rangeMm);
    }
  }
}

static int16_t calFloor[2], calLine[2];
static bool haveFloor = false, haveLine = false;

static void calibrationSample(bool floorSample) {
  Serial.println(floorSample ? F("[CAL] sampling FLOOR under both TCRT5000 for 1 s...")
                             : F("[CAL] sampling BOUNDARY LINE under both TCRT5000 for 1 s..."));
  int16_t avg[2], spread[2];
  lineSample(avg, spread);
  for (uint8_t i = 0; i < 2; i++) {
    Serial.print(i == 0 ? F("  LEFT : avg=") : F("  RIGHT: avg=")); Serial.print(avg[i]);
    Serial.print(F(" noise(max-min)=")); Serial.println(spread[i]);
    if (avg[i] < 8 || avg[i] > 1015) Serial.println(F("  WARNING: value is at an ADC rail, check wiring/VCC"));
  }
  for (uint8_t i = 0; i < 2; i++) { if (floorSample) calFloor[i] = avg[i]; else calLine[i] = avg[i]; }
  if (floorSample) haveFloor = true; else haveLine = true;
}

static void calibrationFinish() {
  if (!haveFloor || !haveLine) { Serial.println(F("[CAL] sample both FLOOR (f) and LINE (b) first")); return; }
  bool ok = true;
  for (uint8_t i = 0; i < 2; i++) {
    int16_t span = calLine[i] - calFloor[i];
    Serial.print(i == 0 ? F("  LEFT : ") : F("  RIGHT: "));
    Serial.print(F("floor=")); Serial.print(calFloor[i]); Serial.print(F(" line=")); Serial.print(calLine[i]);
    Serial.print(span > 0 ? F("  (line reads HIGHER than floor)") : F("  (line reads LOWER than floor)"));
    if (abs(span) < LINE_MIN_SPAN) { Serial.println(F("  -> contrast too small, REJECTED")); ok = false; }
    else Serial.println(F("  -> accepted"));
  }
  if (!ok) { Serial.println(F("[CAL] not saved. Adjust the module potentiometer / height and repeat.")); return; }
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 2; i++) {
    cfg.floorVal[i] = calFloor[i]; cfg.lineVal[i] = calLine[i]; mask |= (1 << i);
    line[i].floorVal = calFloor[i]; line[i].lineVal = calLine[i]; line[i].calibrated = true;
    line[i].active = false; line[i].confirm = 0;
  }
  cfg.calMask = mask;
  saveSettings();
  Serial.println(F("[CAL] saved to EEPROM"));
}

static void serialCommands(uint32_t now) {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    if (runActive) {                                   // safety: any character aborts a run
      Serial.println(F("[ABORT] serial character during run"));
      finishRun(OUT_ABORTED, now);
      continue;
    }
    switch (c) {
      case 'h': case '?': printHelp(); break;
      case 's': printStatus(now); break;
      case 'd': diagStream = !diagStream; Serial.println(diagStream ? F("[DIAG] on") : F("[DIAG] off")); break;
      case 'r': printSummary(); break;
      default:
        if (state != ST_IDLE && state != ST_DONE) { Serial.println(F("[CMD] only in IDLE")); break; }
        switch (c) {
          case 't': orientationTest(); break;
          case 'm': motorTest(); break;
          case 'i': motorL.invert = !motorL.invert; cfg.invertLeft = motorL.invert; cfg.motorsVerified = 0; saveSettings();
                    Serial.print(F("[CFG] LEFT invert=")); Serial.println(motorL.invert); break;
          case 'j': motorR.invert = !motorR.invert; cfg.invertRight = motorR.invert; cfg.motorsVerified = 0; saveSettings();
                    Serial.print(F("[CFG] RIGHT invert=")); Serial.println(motorR.invert); break;
          case 'o': cfg.motorsVerified = 1; saveSettings(); Serial.println(F("[CFG] motor directions CONFIRMED")); break;
          case 'f': calibrationSample(true); break;
          case 'b': calibrationSample(false); break;
          case 'k': calibrationFinish(); break;
          case 'x': memset(&cfg, 0, sizeof(cfg)); saveSettings(); loadSettings();
                    for (uint8_t i = 0; i < 2; i++) line[i].calibrated = false;
                    Serial.println(F("[CFG] settings erased")); break;
          default: Serial.println(F("[CMD] unknown, h = help")); break;
        }
        break;
    }
  }
}

static void diagUpdate(uint32_t now) {
  if (!diagStream || (uint32_t)(now - diagLastMs) < 200) return;
  diagLastMs = now;
  Serial.print(now); Serial.print(','); Serial.print(stateName(state)); Serial.print(',');
  Serial.print(tof[0].rangeMm); Serial.print(','); Serial.print(tof[1].rangeMm); Serial.print(',');
  Serial.print(tof[2].rangeMm); Serial.print(',');
  Serial.print(line[0].raw); Serial.print(','); Serial.print(line[1].raw); Serial.print(',');
  Serial.print(line[0].scorePct); Serial.print(','); Serial.println(line[1].scorePct);
}

// ============================================================================
// 14. SETUP / LOOP
// ============================================================================
static void initHardware(uint32_t now) {
  stopMotors();
  line[0].pin = PIN_LINE_LEFT;  line[1].pin = PIN_LINE_RIGHT;
  for (uint8_t i = 0; i < 2; i++) { line[i].active = false; line[i].confirm = 0; line[i].railSinceMs = 0; line[i].scorePct = 0; }
  tofReady = tofInit();
  if (!tofReady) {
    stopMotors();
    enterError(F("VL53L0X initialisation failed (check wiring, XSHUT map, 5 V, pull-ups)"), now);
    return;
  }
  lineUpdate(millis());
  Serial.println(F("[INIT] OK"));
  enterState(ST_IDLE, millis());
  printHelp();
}

void setup() {
  // 1) motors first: all inputs LOW = coast
  pinMode(PIN_ML_A, OUTPUT); pinMode(PIN_ML_B, OUTPUT);
  pinMode(PIN_MR_A, OUTPUT); pinMode(PIN_MR_B, OUTPUT);
  coastBoth();
  // 2) buttons, LED
  pinMode(PIN_BTN_SELECT, INPUT_PULLUP);
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  // 3) boundary sensor inputs: analog-only pins need no pinMode, kept explicit for A6/A7 clarity
  Serial.begin(SERIAL_BAUD);
  Serial.println();
  Serial.print(F("robot_pusher fw ")); Serial.println(F(FW_VERSION));
  Serial.println(F("RESULT columns: RESULT,run,algorithm,outcome,t_first_detect_ms,t_complete_ms,boundary_events,push_attempts,total_ms"));
  randomSeed((uint32_t)analogRead(PIN_RANDOM_SEED) ^ micros());
  loadSettings();
  motorL.target = motorL.current = 0; motorR.target = motorR.current = 0;
#if USE_WATCHDOG
  wdt_enable(WDTO_1S);
#endif
  initHardware(millis());
}

void loop() {
  uint32_t now = millis();
#if USE_WATCHDOG
  wdt_reset();
#endif
  buttonsUpdate(now);
  serialCommands(now);

  if (state == ST_INIT) { initHardware(now); return; }

  lineUpdate(now);                // boundary first: fastest sensor, highest priority
  if (tofReady) tofPoll(now);

  bool moving = (state == ST_SEARCH || state == ST_APPROACH || state == ST_PUSH || state == ST_BOUNDARY);

  // ---- global safety supervision ----
  if (state != ST_ERROR) {
    bool critical = (moving || state == ST_COUNTDOWN);
    if (critical && (!tofHealthy(now) || !lineHealthy(now))) {
      enterError(lastErrorMsg ? lastErrorMsg : F("sensor fault"), now);
    }
  }

  if (runActive) {
    if (takePress(btnStart) || takePress(btnSelect)) {          // any button aborts a run
      Serial.println(F("[ABORT] button pressed during run"));
      finishRun(OUT_ABORTED, now);
    } else if ((uint32_t)(now - run.startMs) > RUN_TIMEOUT_MS) {
      Serial.println(F("[RUN] time limit reached"));
      finishRun(OUT_TIMEOUT, now);
    }
  }

  // ---- boundary has priority over every movement state ----
  if (state == ST_SEARCH || state == ST_APPROACH || state == ST_PUSH) {
    uint8_t m = lineMask();
    if (m != 0) startBoundary(now, m);
  }

  fsmStep(now);
  motorsUpdate(now);
  ledUpdate(now);
  diagUpdate(now);
}
