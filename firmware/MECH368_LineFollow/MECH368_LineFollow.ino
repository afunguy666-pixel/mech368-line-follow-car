// MECH 368 standalone line follower | Nano 33 BLE Sense Rev2 + DRV8833
// Install Arduino_APDS9960. USB at 115200: s stops, a or a swipe toggles.
// Viewed from behind the car: LEFT sensor on A2, centre on A1, RIGHT on A0
// (checked on the car 2026-12-06). Black reads high.
#include <Arduino.h>
#include <Arduino_APDS9960.h>
#include <math.h>

// User settings. Replace these example 12-bit ADC thresholds independently.
// At or above BLACK_ON = black, at or below WHITE_ON = white. In between,
// keep the previous colour to reject flicker. No startup calibration.
// Index 0 = physical LEFT, 1 = centre, 2 = physical RIGHT. The thresholds below
// use the same order (left, centre, right), not pin order.
const int IR_PIN[3]   = { A2,   A1,   A0   };
constexpr int BLACK_ON[3] = { 2375, 2375, 2375 };
constexpr int WHITE_ON[3] = { 2125, 2125, 2125 };

// false = this car as measured on 2026-12-06: 44 mm wheels, 80 mm track.
// true = Rev4 front-drive CAD estimate (45 / 103.47 mm), not this build.
constexpr bool USE_REV4_GEOMETRY = false;
const float WHEEL_DIAMETER_M = USE_REV4_GEOMETRY ? 0.045f : 0.044f;
const float TRACK_WIDTH_M    = USE_REV4_GEOMETRY ? 0.103473747f : 0.080f;
constexpr float SIDE_OFFSET_MM = 35.0f;  // left and right spots, not mounting holes
// Map replay assumes spots directly under the front edge (-10 - (-64.5)).
// Use 65 if the optical row projects 10.5 mm beyond that edge.
// MEASURE THIS on your car: wheel axle to the sensor spots, in mm. It sets
// how far the car creeps forward at a corner before pivoting (ADVANCE_MM).
const float SENSOR_AHEAD_MM = 54.5f;
constexpr float LINE_WIDTH_MM = 50.0f;
const unsigned long IR_MS = 5;
const int SIDE_CONFIRM = 4;           // consecutive samples (3..5)
const int CENTER_CONFIRM = 2;         // debounce both loss and recovery
const unsigned long MARK_HOLD_MS = 450; // after side clears, 0 keeps a mark until used
// The MECH 368 track has only 90-degree corners, no crossings. With false,
// both outer sensors black at once is ignored (it happens when the car
// meets a corner at an angle) instead of being treated as a crossing.
const bool TRACK_HAS_CROSSINGS = false;
enum Junction { GO_STRAIGHT, TAKE_LEFT, TAKE_RIGHT };
const Junction JUNCTION = GO_STRAIGHT;
const unsigned long CROSS_CLEAR_MS = 80; // bridge a short white gap after both sides clear
const unsigned long CROSS_TAIL_MS = 160; // bound travel with only one trailing side black

const float STRAIGHT_MPS = 0.10f;
const float TURN_RATIO = 0.50f;       // magnitude of each wheel speed during a pivot
const float SEARCH_RATIO = 0.32f;
// Straight-line correction: wheel speed difference (fraction) when one outer
// sensor reaches the tape edge (15%). Was 7%; too weak to recover from a few percent
// wheel mismatch or from leaving a corner at an angle.
constexpr float TRIM_MAX = USE_REV4_GEOMETRY ? 0.09f : 0.15f;
const int EDGE_BAND_ADC = 650;        // respond only near a side threshold or darker
const float TRIM_DEADBAND = 0.12f;
const int FIRST_SEARCH = -1;          // no history: -1 right, +1 left
// A front-mounted centre spot can sweep back across the SAME edge almost
// immediately. Ignore that early black until the encoders show this much
// rotation. Set to 0 for literal first stable black. Never finish on angle alone.
// Measured from the moment the side mark was set. The car first drives
// ADVANCE_MM so the axle sits over the new line; the centre spot is then
// on the new line from about 63 to 117 degrees, so 80 leaves ~10 degrees.
const float MIN_TURN_DEG = USE_REV4_GEOMETRY ? 64.0f : 80.0f;
const float ADVANCE_MM = SENSOR_AHEAD_MM - LINE_WIDTH_MM / 2;   // ~29.5 mm
// Drift, not a corner: the marked outer sensor is STILL black when the centre
// loses the line. Pivot back without advancing and accept black after this.
const float DRIFT_MIN_DEG = 10.0f;
const float DRIFT_CHECK_MM = 8.0f;   // outer still black after this much travel = drift
// A marked turn that has not found the line by MAX_TURN_DEG reverses into a
// search back past its start, so it never swings round onto the old line.
const float MAX_TURN_DEG = 150.0f;
// Unmarked loss: search SEARCH_SWEEP_DEG toward the last side, then sweep
// back the other way to SEARCH_SWEEP_DEG past the start, then stop.
const float SEARCH_SWEEP_DEG = 90.0f;
// Safety nets if the encoders show no rotation (per turn / per search leg).
const unsigned long TURN_TIMEOUT_MS = 3200, SEARCH_TIMEOUT_MS = 6000;
const bool START_ON_POWER_UP = true;
const unsigned long START_DELAY_MS = 3000, RESTART_DELAY_MS = 1000;
const unsigned long GESTURE_COOLDOWN_MS = 350; // suppress duplicate starts only

static_assert(SIDE_CONFIRM >= 3 && SIDE_CONFIRM <= 5, "Choose 3..5 side samples");
static_assert(SIDE_OFFSET_MM > LINE_WIDTH_MM / 2, "Side spots must straddle the tape");
static_assert(TRIM_MAX >= 0 && TRIM_MAX < 1, "Both wheels must drive forward in FOLLOW");

enum RunState { ST_IDLE, ST_COUNTDOWN, ST_FOLLOW, ST_CROSS, ST_ADVANCE, ST_TURN,
                ST_SEARCH, ST_GAVE_UP, ST_FAULT };

struct Wheel {
  int in1, in2;
  int motorSign;
  int encSign;
  float cpr;
  float ffAt60;
  long lastCount;
  float target;          // ramped target RPM, signed (+ = forward)
  float rpm;             // measured RPM, signed (+ = forward)
  float integral;
  int duty;
  int dir;
  unsigned long stallMs;
  unsigned long wrongMs;
};

const float MAX_WHEEL_RPM = 100.0f;

const int LEFT_IN1 = 5,  LEFT_IN2 = 6;        // physical LEFT motor
const int RIGHT_IN1 = 9, RIGHT_IN2 = 10;      // physical RIGHT motor
const int LEFT_MOTOR_FORWARD_SIGN  = -1;
const int RIGHT_MOTOR_FORWARD_SIGN = 1;

const int LEFT_ENC_A  = 4, LEFT_ENC_B  = 7;   // physical LEFT encoder
const int RIGHT_ENC_A = 2, RIGHT_ENC_B = 3;   // physical RIGHT encoder
const float LEFT_CPR  = 2798.0f;
const float RIGHT_CPR = 2785.0f;
const int LEFT_ENCODER_FORWARD_SIGN  = -1;
const int RIGHT_ENCODER_FORWARD_SIGN = 1;

// PI (same as the calibration sketch)
const float KP = 0.8f;
const float KI = 1.5f;
const float LEFT_FF_AT_60  = 60.0f;
const float RIGHT_FF_AT_60 = 60.0f;
const float K_SYNC = 0.6f;
const int MAX_PWM   = 190;
const int START_PWM = 75;
const float I_LIMIT = 40.0f;
const float CORRECTION_LIMIT = 120.0f;
const unsigned long SAMPLE_MS = 20;           // control period
const float RAMP_RPM_PER_S = 400.0f;          // wheel target slew limit

const float STALL_RPM = 5.0f;
const unsigned long STALL_TIME_MS = 1000;
const float WRONG_DIR_RPM = 8.0f;
const unsigned long WRONG_DIR_TIME_MS = 500;

constexpr bool validThreshold(int i) {
  return 0 <= WHITE_ON[i] && WHITE_ON[i] < BLACK_ON[i] && BLACK_ON[i] <= 4095;
}
static_assert(validThreshold(0) && validThreshold(1) && validThreshold(2),
              "Each channel needs 0 <= WHITE_ON < BLACK_ON <= 4095");

void setRGB(bool r, bool g, bool b) {
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}

bool ledBlink(unsigned long periodMs) { return (millis() % periodMs) < (periodMs / 2); }

// ==================================================
// Quadrature encoders
// ==================================================

volatile long leftCount = 0, rightCount = 0;
volatile uint8_t leftOldAB = 0, rightOldAB = 0;
const int8_t quadTable[16] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };

uint8_t readLeftAB()  { return (digitalRead(LEFT_ENC_A)  << 1) | digitalRead(LEFT_ENC_B); }
uint8_t readRightAB() { return (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B); }

void onLeftEncoder() {
  uint8_t c = readLeftAB();
  leftCount += quadTable[(leftOldAB << 2) | c];
  leftOldAB = c;
}

void onRightEncoder() {
  uint8_t c = readRightAB();
  rightCount += quadTable[(rightOldAB << 2) | c];
  rightOldAB = c;
}

// ==================================================
// Wheels and PI control
// ==================================================

Wheel wheelL = { LEFT_IN1,  LEFT_IN2,  LEFT_MOTOR_FORWARD_SIGN,  LEFT_ENCODER_FORWARD_SIGN,
                 LEFT_CPR,  LEFT_FF_AT_60,  0, 0, 0, 0, 0, 0, 0, 0 };
Wheel wheelR = { RIGHT_IN1, RIGHT_IN2, RIGHT_MOTOR_FORWARD_SIGN, RIGHT_ENCODER_FORWARD_SIGN,
                 RIGHT_CPR, RIGHT_FF_AT_60, 0, 0, 0, 0, 0, 0, 0, 0 };

// Motor pins only ever use analogWrite (mbed core limitation)
void driveMotor(int in1, int in2, int signedPWM) {
  int pwm = constrain(abs(signedPWM), 0, MAX_PWM);
  if (signedPWM > 0 && pwm > 0)      { analogWrite(in2, 0); analogWrite(in1, pwm); }
  else if (signedPWM < 0 && pwm > 0) { analogWrite(in1, 0); analogWrite(in2, pwm); }
  else                               { analogWrite(in1, 0); analogWrite(in2, 0); }
}

void resetWheel(Wheel& w) {
  w.target = 0; w.integral = 0; w.duty = 0; w.dir = 0; w.stallMs = 0; w.wrongMs = 0;
}

void hardStop() {
  resetWheel(wheelL);
  resetWheel(wheelR);
  driveMotor(LEFT_IN1, LEFT_IN2, 0);
  driveMotor(RIGHT_IN1, RIGHT_IN2, 0);
}

float updatePI(float error, float dt, float ff, float& integral) {
  float candidate = constrain(integral + error * dt, -I_LIMIT, I_LIMIT);
  float proposed = constrain(KP * error + KI * candidate, -CORRECTION_LIMIT, CORRECTION_LIMIT);
  float out = ff + proposed;
  bool satHigh = out > MAX_PWM && error > 0;
  bool satLow  = out < 0 && error < 0;
  if (!satHigh && !satLow) integral = candidate;
  float corr = constrain(KP * error + KI * integral, -CORRECTION_LIMIT, CORRECTION_LIMIT);
  return constrain(ff + corr, 0.0f, (float)MAX_PWM);
}

float rampTowards(float cur, float des, float step) {
  if (cur != 0 && des != 0 && (cur > 0) != (des > 0)) des = 0;
  if (des > cur + step) return cur + step;
  if (des < cur - step) return cur - step;
  return des;
}

void measureWheel(Wheel& w, long count, float dt) {
  long delta = count - w.lastCount;
  w.lastCount = count;
  w.rpm = w.encSign * delta * 60.0f / (w.cpr * dt);
}

const char* faultReason = "";

bool computeWheel(Wheel& w, float dt, unsigned long stepMs) {
  if (w.target == 0) {
    w.integral = 0; w.duty = 0; w.dir = 0; w.stallMs = 0; w.wrongMs = 0;
    return true;
  }
  w.dir = (w.target > 0) ? 1 : -1;
  float along = w.rpm * w.dir;
  float error = fabsf(w.target) - along;
  float ff = w.ffAt60 * fabsf(w.target) / 60.0f;
  float out = updatePI(error, dt, ff, w.integral);
  if (fabsf(w.rpm) < STALL_RPM && out < START_PWM) out = START_PWM;
  w.duty = constrain((int)(out + 0.5f), 0, MAX_PWM);

  if (fabsf(w.rpm) < STALL_RPM) w.stallMs += stepMs; else w.stallMs = 0;
  if (along < -WRONG_DIR_RPM) w.wrongMs += stepMs; else w.wrongMs = 0;

  if (w.stallMs >= STALL_TIME_MS) { faultReason = "stalled"; return false; }
  if (w.wrongMs >= WRONG_DIR_TIME_MS) { faultReason = "turning the wrong way"; return false; }
  return true;
}


// Navigation runs on fresh IR samples, independently of the wheel PI period.
// A positive direction means the line is to the left (right wheel faster).
RunState state = ST_IDLE;
unsigned long since = 0, delayMs = 0, lastSideMs = 0, lastBothMs = 0, lastCrossMs = 0;
unsigned long lastIR = 0, lastSample = 0, lastPrint = 0, lastGestureCheck = 0;
int raw[3] = {};
bool black[3] = {};
bool apdsOk = false, streamIR = true, verbose = false;
int pending = 0, lastSide = 0, spin = 0, candidate = 0;
int sideHits = 0, whiteHits = 0, blackHits = 0;
bool inhibitMark = false;
float trim = 0, turnDeg = 0, searchLimit = 0, turnMinDeg = 0;
long markL = 0, markR = 0, advL = 0, advR = 0;
int searchLeg = 0;
long turnL = 0, turnR = 0;

bool driving() {
  return state == ST_FOLLOW || state == ST_CROSS || state == ST_ADVANCE ||
         state == ST_TURN || state == ST_SEARCH;
}

const char* stateName() {
  switch (state) {
    case ST_IDLE: return "IDLE";
    case ST_COUNTDOWN: return black[1] ? "COUNTDOWN" : "WAIT_BLACK";
    case ST_FOLLOW: return "FOLLOW";
    case ST_CROSS: return "CROSS";
    case ST_ADVANCE: return spin > 0 ? "ADVANCE_L" : "ADVANCE_R";
    case ST_TURN: return spin > 0 ? "TURN_L" : "TURN_R";
    case ST_SEARCH: return spin > 0 ? "SEARCH_L" : "SEARCH_R";
    case ST_GAVE_UP: return "GAVE_UP";
    default: return "FAULT";
  }
}

void enter(RunState next, unsigned long now) {
  state = next;
  since = now;
  whiteHits = blackHits = sideHits = candidate = 0;
  trim = 0;
  if (!driving()) {
    pending = lastSide = spin = 0;
    inhibitMark = false;
    hardStop();
  }
}

void toggleRun() {
  if (driving() || state == ST_COUNTDOWN) enter(ST_IDLE, millis());
  else {
    delayMs = RESTART_DELAY_MS;
    enter(ST_COUNTDOWN, millis());
  }
}

void sampleIR() {
  for (int i = 0; i < 3; ++i) {
    raw[i] = analogRead(IR_PIN[i]);
    if (raw[i] >= BLACK_ON[i]) black[i] = true;
    else if (raw[i] <= WHITE_ON[i]) black[i] = false;
  }
}

// Ignore differences far down in the white range. Scale each side relative
// to its own threshold so unequal white readings cannot demand a hard turn.
float edge(int i) {
  float level = 1.0f + (raw[i] - BLACK_ON[i]) / float(EDGE_BAND_ADC);
  return constrain(level, 0.0f, 1.0f);
}

float steering() {
  float diff = edge(0) - edge(2);
  float mag = fabsf(diff) - TRIM_DEADBAND;
  if (mag <= 0) return 0;
  return (diff > 0 ? 1 : -1) * TRIM_MAX * mag / (1.0f - TRIM_DEADBAND);
}

// limitDeg / leg only matter for a search (leg 0 = first sweep, 1 = last).
// No default arguments: the Arduino prototype generator repeats them.
void beginSpin(int dir, bool corner, unsigned long now, float limitDeg, int leg) {
  spin = dir;
  turnDeg = 0;
  searchLimit = limitDeg;
  searchLeg = leg;
  turnMinDeg = MIN_TURN_DEG;
  noInterrupts();
  turnL = leftCount;
  turnR = rightCount;
  interrupts();
  enter(corner ? ST_TURN : ST_SEARCH, now);
}

float advancedMm() {
  noInterrupts();
  long l = leftCount, r = rightCount;
  interrupts();
  float revL = LEFT_ENCODER_FORWARD_SIGN * (l - advL) / LEFT_CPR;
  float revR = RIGHT_ENCODER_FORWARD_SIGN * (r - advR) / RIGHT_CPR;
  return (revL + revR) * 0.5f * PI * WHEEL_DIAMETER_M * 1000.0f;
}

float pivotDegrees() {
  noInterrupts();
  long l = leftCount, r = rightCount;
  interrupts();
  float revL = LEFT_ENCODER_FORWARD_SIGN * (l - turnL) / LEFT_CPR;
  float revR = RIGHT_ENCODER_FORWARD_SIGN * (r - turnR) / RIGHT_CPR;
  return spin * (revR - revL) * 180.0f * WHEEL_DIAMETER_M / TRACK_WIDTH_M;
}

void lineStep(unsigned long now, Junction junction) {
  const bool mid = black[1], both = black[0] && black[2];
  const int side = int(black[0]) - int(black[2]);

  if (state == ST_COUNTDOWN) {
    if (!mid) since = now;
    else if (now - since >= delayMs) enter(ST_FOLLOW, now);
  }
  if (!driving()) return;

  if (state == ST_TURN || state == ST_SEARCH) {
    const bool corner = state == ST_TURN;
    turnDeg = pivotDegrees();
    bool accept = mid && (!corner || turnDeg >= turnMinDeg);
    blackHits = accept ? blackHits + 1 : 0;
    if (blackHits >= CENTER_CONFIRM) {
      lastSide = spin;
      pending = 0;
      inhibitMark = true; // do not mark the departing branch as another corner
      enter(ST_FOLLOW, now);
    } else if (corner && turnDeg >= MAX_TURN_DEG) {
      // missed the new line: swing back past the start, never onto the old line
      beginSpin(-spin, false, now, MAX_TURN_DEG + SEARCH_SWEEP_DEG, 1);
    } else if (!corner && turnDeg >= searchLimit) {
      if (searchLeg == 0) beginSpin(-spin, false, now, 2 * SEARCH_SWEEP_DEG, 1);
      else enter(ST_GAVE_UP, now);
    } else if (now - since >= (corner ? TURN_TIMEOUT_MS : SEARCH_TIMEOUT_MS)) {
      enter(ST_GAVE_UP, now);
    }
    return;
  }

  if (state == ST_ADVANCE) {
    // centre back on black: it was a gap, not a corner
    blackHits = mid ? blackHits + 1 : 0;
    if (blackHits >= CENTER_CONFIRM) {
      enter(ST_FOLLOW, now);
    } else if (black[spin > 0 ? 0 : 2] && advancedMm() >= DRIFT_CHECK_MM) {
      // marked outer sensor still black after a few mm: the car drifted off
      // the side of the line (at a corner it leaves the tape with the centre)
      beginSpin(spin, true, now, 0, 0);
      turnMinDeg = DRIFT_MIN_DEG;
    } else if (advancedMm() >= ADVANCE_MM) {
      int dir = spin;
      beginSpin(dir, true, now, 0, 0);
      turnL = markL;            // count the yaw since the mark was set
      turnR = markR;
    } else if (now - since >= TURN_TIMEOUT_MS) {
      enter(ST_GAVE_UP, now);
    }
    return;
  }

  // Both sides override an earlier one-sided mark. Stay straight through
  // staggered trailing edges. A configured branch turns at the far edge.
  if (TRACK_HAS_CROSSINGS && both && state != ST_CROSS) {
    pending = 0;
    enter(ST_CROSS, now);
  }
  if (state == ST_CROSS) {
    if (both) lastBothMs = now;
    if (both || (side && now - lastBothMs < CROSS_TAIL_MS)) {
      lastCrossMs = now;
      return;
    }
    if (junction != GO_STRAIGHT) {
      pending = junction == TAKE_LEFT ? 1 : -1;
      beginSpin(pending, true, now, 0, 0);
    } else if (now - lastCrossMs >= CROSS_CLEAR_MS) {
      inhibitMark = side != 0;
      enter(ST_FOLLOW, now);
    }
    return;
  }

  if (!side) inhibitMark = false;
  if (inhibitMark || !side || side != candidate) sideHits = 0;
  candidate = side;
  if (side && !inhibitMark) {
    if (sideHits < SIDE_CONFIRM) ++sideHits;
    if (sideHits >= SIDE_CONFIRM && pending != side) {
      pending = side;
      noInterrupts();
      markL = leftCount;
      markR = rightCount;
      interrupts();
    }
  }
  if (pending && side == pending) lastSideMs = now;
  if (pending && MARK_HOLD_MS && now - lastSideMs > MARK_HOLD_MS) pending = 0;

  // Once a side is marked, go straight (no trim) until the centre leaves the
  // tape, so the car does not cut into the corner before the pivot.
  trim = (mid && !pending) ? steering() : 0;
  if (side) lastSide = side;
  else if (trim != 0) lastSide = trim > 0 ? 1 : -1;

  whiteHits = mid ? 0 : whiteHits + 1;
  if (whiteHits >= CENTER_CONFIRM) {
    if (pending) {
      // corner (or drift, decided in ADVANCE): drive the axle over the new line, then pivot
      spin = pending;
      noInterrupts();
      advL = leftCount;
      advR = rightCount;
      interrupts();
      enter(ST_ADVANCE, now);
    }
    // A side streak can straddle the centre's falling edge. Give it at
    // most SIDE_CONFIRM samples of centre white before slow search.
    else if (!sideHits || whiteHits >= SIDE_CONFIRM)
      beginSpin(lastSide ? lastSide : FIRST_SEARCH, false, now, SEARCH_SWEEP_DEG, 0);
  }
}

void desiredRPM(float& l, float& r) {
  l = r = 0;
  if (!driving()) return;
  float base = STRAIGHT_MPS * 60.0f / (PI * WHEEL_DIAMETER_M);
  if (state == ST_ADVANCE) {
    l = r = base * TURN_RATIO;
  } else if (state == ST_TURN || state == ST_SEARCH) {
    r = spin * base * (state == ST_TURN ? TURN_RATIO : SEARCH_RATIO);
    l = -r;
  } else {
    l = base * (1 - trim);
    r = base * (1 + trim);
  }
  float peak = fmaxf(fabsf(l), fabsf(r));
  if (peak > MAX_WHEEL_RPM) {
    l *= MAX_WHEEL_RPM / peak;
    r *= MAX_WHEEL_RPM / peak;
  }
}

void controlStep(float desL, float desR, float dt, unsigned long stepMs) {
  noInterrupts();
  long cl = leftCount, cr = rightCount;
  interrupts();
  measureWheel(wheelL, cl, dt);
  measureWheel(wheelR, cr, dt);

  if (!driving()) return;

  float step = RAMP_RPM_PER_S * dt;
  wheelL.target = rampTowards(wheelL.target, desL, step);
  wheelR.target = rampTowards(wheelR.target, desR, step);

  bool okL = computeWheel(wheelL, dt, stepMs);
  bool okR = computeWheel(wheelR, dt, stepMs);
  if (!okL || !okR) {
    enter(ST_FAULT, millis());
    Serial.print("# FAULT: ");
    Serial.print(!okL ? "LEFT" : "RIGHT");
    Serial.print(" wheel ");
    Serial.print(faultReason);
    Serial.println(" -> stopped. Swipe or send a to restart.");
    return;
  }

  if (wheelL.target > 0 && fabsf(wheelL.target - wheelR.target) < 0.5f) {
    float diff = (wheelR.rpm * wheelR.dir) - (wheelL.rpm * wheelL.dir);
    float corr = constrain(K_SYNC * diff, -8.0f, 8.0f);
    wheelL.duty = constrain((int)(wheelL.duty + lroundf(corr)), 0, MAX_PWM);
    wheelR.duty = constrain((int)(wheelR.duty - lroundf(corr)), 0, MAX_PWM);
  }

  driveMotor(wheelL.in1, wheelL.in2, wheelL.duty * wheelL.dir * wheelL.motorSign);
  driveMotor(wheelR.in1, wheelR.in2, wheelR.duty * wheelR.dir * wheelR.motorSign);
}

void printStatus() {
  for (int i = 0; i < 3; ++i) {
    Serial.print(i == 0 ? "L=" : i == 1 ? " C=" : " R=");
    Serial.print(raw[i]);
    Serial.print(black[i] ? "B" : "W");
  }
  Serial.print(" state="); Serial.print(stateName());
  Serial.print(" mark="); Serial.print(pending > 0 ? "L" : pending < 0 ? "R" : "-");
  Serial.print(" rpm="); Serial.print(wheelL.target, 1);
  Serial.print(","); Serial.print(wheelR.target, 1);
  if (state == ST_TURN || state == ST_SEARCH) { Serial.print(" deg="); Serial.print(turnDeg, 1); }
  if (verbose) {
    Serial.print(" measured="); Serial.print(wheelL.rpm, 1);
    Serial.print(","); Serial.print(wheelR.rpm, 1);
    Serial.print(" pwm="); Serial.print(wheelL.dir * wheelL.duty);
    Serial.print(","); Serial.print(wheelR.dir * wheelR.duty);
  }
  if (!apdsOk) Serial.print(" NO_GESTURE");
  Serial.println();
}

void inputs() {
  static unsigned long stoppedAt = 0;
  bool stop = false, toggle = false;
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case 's': case 'S': stop = true; break;
      case 'a': case 'A': toggle = true; break;
      case 'i': case 'I': streamIR = !streamIR; break;
      case 'v': case 'V': verbose = !verbose; break;
      case 'h': case 'H': case '?':
        Serial.println("a/swipe toggle, s stop, i stream, v measured RPM/PWM. B black, W white.");
        break;
    }
  }
  unsigned long now = millis();
  if (stop) {
    enter(ST_IDLE, now);
    stoppedAt = now;
    return;
  }
  if (apdsOk && now - lastGestureCheck >= 20) {
    lastGestureCheck = now;
    if (APDS.gestureAvailable()) {
      int g = APDS.readGesture();
      bool swipe = g == GESTURE_UP || g == GESTURE_DOWN || g == GESTURE_LEFT || g == GESTURE_RIGHT;
      if (swipe && (driving() || state == ST_COUNTDOWN || now - stoppedAt >= GESTURE_COOLDOWN_MS))
        toggle = true;
    }
  }
  if (toggle) {
    toggleRun();
    if (state == ST_IDLE) stoppedAt = now;
  }
}

void updateLEDs() {
  bool flash = ledBlink(400);
  switch (state) {
    case ST_IDLE: setRGB(false, false, ledBlink(1000)); break;
    case ST_COUNTDOWN: setRGB(!black[1] && flash, flash, false); break;
    case ST_FOLLOW: setRGB(false, true, false); break;
    case ST_CROSS: setRGB(false, true, flash); break;
    case ST_ADVANCE:
    case ST_TURN: setRGB(false, true, true); break;
    case ST_SEARCH: setRGB(false, flash, flash); break;
    case ST_GAVE_UP: setRGB(flash, false, flash); break;
    case ST_FAULT: setRGB(flash, false, false); break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LEDR, OUTPUT); pinMode(LEDG, OUTPUT); pinMode(LEDB, OUTPUT);
  setRGB(false, false, false);

  pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  analogWriteResolution(8);
  hardStop();

  analogReadResolution(12);
  for (int i = 0; i < 3; i++) pinMode(IR_PIN[i], INPUT);

  pinMode(LEFT_ENC_A, INPUT_PULLUP); pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP); pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  leftOldAB = readLeftAB();
  rightOldAB = readRightAB();
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),  onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B),  onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), onRightEncoder, CHANGE);

  apdsOk = APDS.begin();
  if (apdsOk) APDS.setGestureSensitivity(80);
  sampleIR();
  lastSample = lastIR = millis();
  delayMs = START_DELAY_MS;
  enter(START_ON_POWER_UP ? ST_COUNTDOWN : ST_IDLE, lastSample);
}

void loop() {
  inputs();  // never wait for USB, a turn, or the countdown
  unsigned long now = millis();
  if (now - lastIR >= IR_MS) {
    lastIR = now;
    sampleIR();
    lineStep(now, JUNCTION);
    updateLEDs();
  }
  if (now - lastSample >= SAMPLE_MS) {
    unsigned long elapsed = now - lastSample;
    lastSample = now;
    float l, r;
    desiredRPM(l, r);
    controlStep(l, r, elapsed * 0.001f, elapsed);
  }
  if (streamIR && now - lastPrint >= 100 && Serial) {
    lastPrint = now;
    printStatus();
  }
}
