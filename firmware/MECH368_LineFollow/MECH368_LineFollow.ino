// MECH 368 standalone line follower | Nano 33 BLE Sense Rev2 + DRV8833
// Install Arduino_APDS9960 and Arduino_BMI270_BMM150. USB at 115200.
// Physical left/centre/right viewed from behind. Black reads high.
// Keep the car stationary during CAL. Send s to stop, a to toggle, g to recalibrate.
#include <Arduino.h>
#include <Arduino_APDS9960.h>
#include <Arduino_BMI270_BMM150.h>
#include <math.h>

// Two 12-bit thresholds per physical L/C/R probe (hysteresis).
// A white probe turns black at BLACK_ON; a black probe turns white again
// only below WHITE_ON, so a reading that wobbles at the line edge does not
// flicker. Keep BLACK_ON above the grey 3200-3500 the side probes read on
// the 2026-12-06 straights; WHITE_ON must stay above each probe's wood level.
// The centre keeps its tested loss point (3320, wood read up to 3314 at a
// corner) so corners trigger as before; its band sits above that instead.
const int IR_PIN[3]   = { A2,   A1,   A0   };
constexpr int BLACK_ON[3] = { 3600, 3400, 3420 };
constexpr int WHITE_ON[3] = { 3450, 3320, 3270 };

// false = this car as measured on 2026-12-06: 44 mm wheels, 80 mm track.
// true = Rev4 front-drive CAD estimate (45 / 103.47 mm), not this build.
constexpr bool USE_REV4_GEOMETRY = false;
const float WHEEL_DIAMETER_M = USE_REV4_GEOMETRY ? 0.045f : 0.044f;
const float TRACK_WIDTH_M    = USE_REV4_GEOMETRY ? 0.103473747f : 0.080f;
constexpr float SIDE_OFFSET_MM = 35.0f;  // left and right spots, not mounting holes
// Measure axle to spot row. This controls how far to advance before pivoting.
// Use 65 if the optical row projects 10.5 mm beyond that edge.
float SENSOR_AHEAD_MM = 50.0f; // fixed on the car, configurable in the host replay
constexpr float LINE_WIDTH_MM = 50.0f;
const unsigned long IR_MS = 5;
const int SIDE_WINDOW = 5;            // recent side samples considered
const int SIDE_CONFIRM = 3;           // black samples in that window to mark a turn
const int CENTER_CONFIRM = 2;         // debounce both loss and recovery
const unsigned long MARK_HOLD_MS = 400; // briefly bridge a gap at the far edge
const unsigned long LONG_SIDE_MS = 1500; // a prolonged edge alongside the car suggests drift
const unsigned long OVERLAP_MS = 850; // lifetime of a direction seen before both sides darken
// Release both motors together at line acquisition. Let the remaining yaw
// decay, then accelerate from one shared forward speed with gyro trim.
constexpr unsigned long COAST_MIN_MS = 50, COAST_MAX_MS = 140, EXIT_RAMP_MS = 320;
constexpr float RELEASE_RATE_DPS = 9.0f;
constexpr float COAST_LOOKAHEAD_S = 0.070f;
constexpr int CLEAR_SIDE_SAMPLES = 6; // ordinary line recovery only
// Consume each marked corner once. Both wheels must leave the old stripe
// before a sustained wood/black/wood reading can arm another turn.
constexpr float REARM_MM = 40.0f;
constexpr unsigned long REARM_CLEAR_MS = 120, EXIT_LOST_MS = 60;

const float STRAIGHT_MPS = 0.10f;
const float TURN_RATIO = 0.50f;       // magnitude of each wheel speed during a pivot
const float SEARCH_RATIO = 0.32f;
// Left yaw is positive. With the component side up, verify a hand left turn
// increases yaw in IDLE. Reverse this sign if the board is mounted upside down.
constexpr float GYRO_SIGN = 1.0f;
constexpr unsigned long GYRO_STALE_US = 120000, CAL_US = 2000000;
constexpr float HEADING_KP = 0.033f, HEADING_KD = 0.004f; // wheel fraction per deg, per deg/s
constexpr float HEADING_KI = 0.010f;
constexpr float TRIM_MAX = 0.28f, IR_NUDGE_DEG = 5.0f;
constexpr float CORNER_DEG = 90.0f, TURN_TOL_DEG = 3.0f;
constexpr float COAST_MM = 10.0f; // forward travel during wheel reversal, tune on the floor
const int FIRST_SEARCH = -1;          // no history: -1 right, +1 left
// For a missed corner sweep slightly past the target, then search back.
const float MAX_TURN_DEG = CORNER_DEG + 22.0f;
const float SEARCH_SWEEP_DEG = 90.0f;
// Safety nets if the encoders show no rotation (per turn / per search leg).
const unsigned long TURN_TIMEOUT_MS = 4500, SEARCH_TIMEOUT_MS = 6000;
const bool START_ON_POWER_UP = true;
const unsigned long START_DELAY_MS = 3000, RESTART_DELAY_MS = 1000;
const unsigned long GESTURE_COOLDOWN_MS = 350; // suppress duplicate starts only

// ---------------- Obstacle avoidance (two forward IR pairs) ----------------
// LTE-4206 from 6 V via 150 ohm, LTR-4206 with 100 k pull-up to 3.3 V.
// 12-bit reading: open floor reads high, a near obstacle pulls it LOW.
// Measure with 'i' streaming (OL / OR columns) and type the numbers here.
bool OBSTACLE_ENABLED = true;               // 'o' toggles at run time
const int OBST_PIN[2]   = { A3, A6 };       // physical left, right
constexpr int OBST_NEAR[2]  = { 2800, 2800 };  // below = obstacle (placeholder, measure!)
constexpr int OBST_CLEAR[2] = { 3200, 3200 };  // above = clear again (hysteresis)
constexpr int OBST_CONFIRM = 4;             // consecutive 5 ms samples, both ways
// Detour: turn away by AVOID_OUT_DEG, drive OUT, turn parallel, drive PASS,
// turn back by AVOID_RETURN_DEG and drive until the centre probe finds tape.
// The leg lengths follow from the obstacle and car size:
//   sideways offset = obstacle radius + car half width + margin
//   PASS            = obstacle diameter + AVOID_PASS_EXTRA_MM
float OBSTACLE_DIAMETER_MM = 100.0f;        // lab obstacle: 100 mm cylinder (confirmed 2026-12-07)
constexpr float CAR_HALF_WIDTH_MM = 60.0f;  // centre line to the widest point (wheel outside)
constexpr float AVOID_MARGIN_MM = 45.0f;    // extra sideways room
constexpr float AVOID_PASS_EXTRA_MM = 130.0f;
constexpr float AVOID_OUT_DEG = 60.0f, AVOID_RETURN_DEG = 45.0f;
constexpr float AVOID_EXTRA_MM = 100.0f;    // added to PASS if the return leg still sees it
constexpr int   AVOID_MAX_RETRY = 2;
constexpr float AVOID_REJOIN_MIN_MM = 30.0f;   // ignore black right after the pivot
constexpr int   AVOID_DEFAULT_DIR = 1;      // both sensors equal: +1 go left, -1 go right
constexpr int   AVOID_SIDE_MARGIN = 150;    // reading difference that picks a side
constexpr unsigned long AVOID_BRAKE_MS = 250, AVOID_PIVOT_TIMEOUT_MS = 4000;
constexpr float AVOID_SPEED_RATIO = 0.8f;   // detour legs at 80 % of STRAIGHT_MPS

static_assert(OBST_CLEAR[0] > OBST_NEAR[0] && OBST_CLEAR[1] > OBST_NEAR[1],
              "OBST_CLEAR must be above OBST_NEAR");
static_assert(AVOID_OUT_DEG > 20 && AVOID_OUT_DEG <= 90 &&
              AVOID_RETURN_DEG > 20 && AVOID_RETURN_DEG <= 90, "Detour angles 20..90 deg");

static_assert(SIDE_WINDOW >= 3 && SIDE_WINDOW <= 8, "Choose a 3..8 sample side window");
static_assert(SIDE_CONFIRM >= 2 && SIDE_CONFIRM <= SIDE_WINDOW, "Choose 2..SIDE_WINDOW side hits");
static_assert(SIDE_OFFSET_MM > LINE_WIDTH_MM / 2, "Side spots must straddle the tape");
static_assert(TRIM_MAX >= 0 && TRIM_MAX < 1, "Both wheels must drive forward in FOLLOW");

enum RunState { ST_IDLE, ST_COUNTDOWN, ST_FOLLOW, ST_ADVANCE, ST_TURN,
                ST_SEARCH, ST_AVOID, ST_GAVE_UP, ST_FAULT };
enum AvoidPhase { AV_BRAKE, AV_TURN_OUT, AV_OUT, AV_TURN_PARALLEL, AV_PASS,
                  AV_TURN_BACK, AV_RETURN, AV_ADVANCE, AV_ALIGN };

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
  return 0 < WHITE_ON[i] && WHITE_ON[i] <= BLACK_ON[i] && BLACK_ON[i] <= 4095;
}
static_assert(validThreshold(0) && validThreshold(1) && validThreshold(2),
              "Each channel needs 0 < WHITE_ON <= BLACK_ON <= 4095");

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
unsigned long since = 0, delayMs = 0, lastSideMs = 0;
unsigned long lastIR = 0, lastSample = 0, lastPrint = 0, lastGestureCheck = 0;
int raw[3] = {};
bool black[3] = {};
bool apdsOk = false, streamIR = true, verbose = false;
int pending = 0, lastSide = 0, spin = 0, candidate = 0;
int sideHits = 0, whiteHits = 0, blackHits = 0;
uint8_t sideBits = 0; // newest side sample in bit 0
bool inhibitMark = false, overlap = false;
unsigned long overlapStart = 0, rampStart = 0;
bool exiting = false, coasting = false;
int clearHits = 0;
bool turnLocked = false;
unsigned long centredSince = 0, lostSince = 0;
float exitTravelMm = 0;
bool imuOk = false, calibrated = false, longSide = false, cornerSearch = false;
unsigned long lastGyroUs = 0, pollUs = 0, calStartUs = 0, sideStartMs = 0;
long calL = 0, calR = 0;
int calN = 0;
float calMean = 0, calM2 = 0, bias = 0, yaw = 0, rate = 0, previousRate = 0;
float heading = 0, turnStart = 0, cornerStart = 0, goal = 0, headingI = 0, nudge = 0;
float trim = 0, turnDeg = 0, searchLimit = 0;
// Dead reckoning from the start of each straight. Positive is left of the
// reference ray. The IR sensors remain the only direct observation of tape.
float forwardMm = 0, lateralMm = 0, lastOdomYaw = 0;
int searchLeg = 0;
long turnL = 0, turnR = 0;
// Obstacle sensing and detour state.
int obstRaw[2] = {4095, 4095};
bool obstSeen[2] = {};
int obstHits[2] = {};
AvoidPhase avPhase = AV_BRAKE;
int avoidDir = 0, avoidRetries = 0;
float avoidRef = 0, avoidOutMm = 0, avoidPassMm = 0, legHeading = 0;
unsigned long avSince = 0;

bool driving() {
  return state == ST_FOLLOW || state == ST_ADVANCE || state == ST_TURN || state == ST_SEARCH ||
         state == ST_AVOID;
}

const char* stateName() {
  if (!imuOk) return "IMU_FAULT";
  if (!calibrated) return "CAL";
  switch (state) {
    case ST_IDLE: return "IDLE";
    case ST_COUNTDOWN: return black[1] ? "COUNTDOWN" : "WAIT_BLACK";
    case ST_FOLLOW: return "FOLLOW";
    case ST_ADVANCE: return "ADVANCE";
    case ST_TURN: return spin > 0 ? "TURN_L" : "TURN_R";
    case ST_SEARCH: return spin > 0 ? "SEARCH_L" : "SEARCH_R";
    case ST_AVOID: {
      static const char* const names[] = { "AV_BRAKE", "AV_TURN_OUT", "AV_OUT",
        "AV_TURN_PARALLEL", "AV_PASS", "AV_TURN_BACK", "AV_RETURN", "AV_ADVANCE", "AV_ALIGN" };
      return names[avPhase];
    }
    case ST_GAVE_UP: return "GAVE_UP";
    default: return "FAULT";
  }
}

void enter(RunState next, unsigned long now) {
  exiting = coasting = false;
  turnLocked = false;
  clearHits = 0;
  overlap = false;
  state = next;
  since = now;
  whiteHits = blackHits = sideHits = candidate = 0;
  sideBits = 0;
  trim = 0;
  if (next == ST_FOLLOW) {
    forwardMm = lateralMm = 0;
    lastOdomYaw = yaw;
  }
  if (!driving()) {
    pending = lastSide = spin = 0;
    inhibitMark = longSide = cornerSearch = false;
    headingI = nudge = 0;
    hardStop();
  }
}

void imuFault(const char* reason) {
  calibrated = false;
  imuOk = false;
  faultReason = reason;
  enter(ST_FAULT, millis());
  Serial.println(reason);
}

void resetCalibration() {
  calN = 0;
  calMean = calM2 = 0;
  noInterrupts();
  calL = leftCount; calR = rightCount;
  interrupts();
}

void startCalibration(bool arm) {
  enter(ST_IDLE, millis());
  calibrated = false;
  if (!imuOk) imuOk = IMU.begin();
  if (!imuOk) { imuFault("IMU init failed. Send g to retry."); return; }
  resetCalibration();
  yaw = rate = previousRate = 0;
  lastGyroUs = pollUs = micros();
  delayMs = START_DELAY_MS;
  if (arm) enter(ST_COUNTDOWN, millis());
}

void updateGyro() {
  if (!imuOk) return;
  unsigned long us = micros();
  if (us - pollUs < 2000) return;
  pollUs = us;
  if (us - lastGyroUs > GYRO_STALE_US) {
    imuFault("IMU data stale. Stop and send g."); return;
  }
  if (!IMU.gyroscopeAvailable()) return;
  float x,y,z;
  if (!IMU.readGyroscope(x,y,z) || !isfinite(z) || fabsf(z) > 400) {
    imuFault("Invalid gyro sample. Send g."); return;
  }
  unsigned long elapsed = us - lastGyroUs;
  lastGyroUs = us;
  if (!calibrated) {
    noInterrupts();
    long l = leftCount, r = rightCount;
    interrupts();
    if (labs(l-calL) > 3 || labs(r-calR) > 3 || fabsf(z) > 5 ||
        (calN > 10 && fabsf(z-calMean) > 1.5f)) {
      resetCalibration(); return;
    }
    if (!calN) calStartUs = us;
    float d = z - calMean;
    calMean += d / ++calN;
    calM2 += d * (z-calMean);
    if (us-calStartUs >= CAL_US && calN >= 100) {
      if (calM2 / calN > 0.16f) { resetCalibration(); return; }
      bias = calMean;
      calibrated = true;
      Serial.print("# Gyro ready, bias dps="); Serial.println(bias);
    }
    return;
  }
  float v = GYRO_SIGN * (z-bias);
  yaw += (previousRate + v) * (0.5e-6f * elapsed);
  previousRate = v;
  rate += (elapsed / (30000.0f + elapsed)) * (v-rate);
}

void toggleRun() {
  if (driving() || state == ST_COUNTDOWN) enter(ST_IDLE, millis());
  else if (imuOk) {
    delayMs = RESTART_DELAY_MS;
    enter(ST_COUNTDOWN, millis());
  }
}

void sampleIR() {
  for (int i = 0; i < 3; ++i) {
    raw[i] = analogRead(IR_PIN[i]);
    black[i] = raw[i] >= (black[i] ? WHITE_ON[i] : BLACK_ON[i]);
  }
  // Debounced with hysteresis: OBST_CONFIRM samples to set and to clear.
  for (int i = 0; i < 2; ++i) {
    obstRaw[i] = analogRead(OBST_PIN[i]);
    bool flip = obstSeen[i] ? obstRaw[i] > OBST_CLEAR[i] : obstRaw[i] < OBST_NEAR[i];
    obstHits[i] = flip ? obstHits[i] + 1 : 0;
    if (obstHits[i] >= OBST_CONFIRM) { obstSeen[i] = !obstSeen[i]; obstHits[i] = 0; }
  }
}

bool obstacleAhead() { return OBSTACLE_ENABLED && (obstSeen[0] || obstSeen[1]); }

void anchorMotion() {
  turnStart = yaw;
  noInterrupts();
  turnL = leftCount; turnR = rightCount;
  interrupts();
}

void wheelRevolutions(float& revL, float& revR) {
  noInterrupts();
  long l = leftCount, r = rightCount;
  interrupts();
  revL = LEFT_ENCODER_FORWARD_SIGN * (l - turnL) / LEFT_CPR;
  revR = RIGHT_ENCODER_FORWARD_SIGN * (r - turnR) / RIGHT_CPR;
}

float encoderMotion(bool angle) {
  float revL, revR;
  wheelRevolutions(revL, revR);
  if (angle) return (revR - revL) * 180.0f * WHEEL_DIAMETER_M / TRACK_WIDTH_M;
  return (revR + revL) * 500.0f * PI * WHEEL_DIAMETER_M;
}

void startCorner(int dir, unsigned long now) {
  spin = dir;
  goal = heading + dir * CORNER_DEG;
  pending = 0;
  headingI = nudge = turnDeg = 0;
  anchorMotion();
  enter(ST_ADVANCE, now);
}

void search(int dir, unsigned long now, float limit, int leg, bool afterCorner) {
  spin = dir;
  turnDeg = 0;
  searchLimit = limit;
  searchLeg = leg;
  cornerSearch = afterCorner;
  anchorMotion();
  enter(ST_SEARCH, now);
}

void holdHeading(float irDeg) {
  // Called once per IR sample. Decay the IR offset gently after leaving an edge.
  nudge += (irDeg != 0 ? 0.10f : 0.012f) * (irDeg-nudge);
  float err = heading + nudge - yaw;
  if (!exiting && fabsf(err) < 6 && fabsf(nudge) < 0.5f)
    headingI = constrain(headingI + HEADING_KI * err * IR_MS * 0.001f, -0.10f, 0.10f);
  trim = constrain(HEADING_KP * err - HEADING_KD * rate + headingI, -TRIM_MAX, TRIM_MAX);
}

// ==================================================
// Obstacle detour (spec Figure 5): leave the tape on the free side, run
// parallel past the obstacle, cut back until the centre probe finds the tape,
// then advance the axle onto it and turn back to the original heading.
// Gyro holds every leg; encoders measure every distance.
// ==================================================
constexpr unsigned long AVOID_SETTLE_MS = 120;  // wheels at rest between legs

bool avoidPivoting() {
  return avPhase == AV_TURN_OUT || avPhase == AV_TURN_PARALLEL ||
         avPhase == AV_TURN_BACK || avPhase == AV_ALIGN;
}

void avoidPhase(AvoidPhase p, unsigned long now) {
  hardStop();
  avPhase = p;
  avSince = now;
  anchorMotion();
  blackHits = 0;
  nudge = headingI = 0;
  float target = avoidRef;
  if (p == AV_TURN_OUT || p == AV_OUT) target = avoidRef + avoidDir * AVOID_OUT_DEG;
  else if (p == AV_TURN_BACK || p == AV_RETURN || p == AV_ADVANCE)
    target = avoidRef - avoidDir * AVOID_RETURN_DEG;
  legHeading = heading = goal = target;
  if (avoidPivoting()) spin = (goal - yaw) >= 0 ? 1 : -1;
}

void startAvoid(unsigned long now) {
  avoidRef = heading;
  avoidDir = 0;
  avoidRetries = 0;
  avoidOutMm = (OBSTACLE_DIAMETER_MM / 2 + CAR_HALF_WIDTH_MM + AVOID_MARGIN_MM) /
               sinf(AVOID_OUT_DEG * PI / 180.0f);
  avoidPassMm = OBSTACLE_DIAMETER_MM + AVOID_PASS_EXTRA_MM;
  enter(ST_AVOID, now);
  avoidPhase(AV_BRAKE, now);
  Serial.print("# Obstacle OL="); Serial.print(obstRaw[0]);
  Serial.print(" OR="); Serial.print(obstRaw[1]); Serial.println(" -> brake");
}

void avoidAbort(const char* why, unsigned long now) {
  enter(ST_GAVE_UP, now);
  Serial.print("# Detour stopped: "); Serial.println(why);
}

// The return leg (or the pivot towards it) still sees the obstacle:
// turn parallel again and run AVOID_EXTRA_MM further before cutting back.
void avoidRetry(unsigned long now) {
  if (++avoidRetries > AVOID_MAX_RETRY) { avoidAbort("obstacle still ahead after retries", now); return; }
  Serial.println("# Detour: obstacle still ahead, passing further");
  avoidPassMm = AVOID_EXTRA_MM;
  avoidPhase(AV_TURN_PARALLEL, now);
}

void finishAvoid(unsigned long now) {
  heading = goal = avoidRef;
  pending = 0;
  lastSide = -avoidDir;        // if the centre misses, search the way we were heading
  enter(ST_FOLLOW, now);
  inhibitMark = true;          // outer probes crossed the tape at an angle: no corner mark
  exiting = coasting = true;   // same smooth restart as after a corner
  Serial.println("# Detour done, back on the line");
}

bool avoidPivotDone(unsigned long now) {
  float remaining = spin * (goal - yaw);
  float release = constrain(spin * rate * COAST_LOOKAHEAD_S + 0.35f, 1.2f, TURN_TOL_DEG);
  if (remaining <= release) return true;
  if (now - avSince >= AVOID_PIVOT_TIMEOUT_MS) avoidAbort("pivot timed out", now);
  return false;
}

void avoidStep(unsigned long now) {
  const unsigned long elapsed = now - avSince;
  if (avPhase == AV_BRAKE) {
    if (elapsed < AVOID_BRAKE_MS) return;
    if (!obstacleAhead()) {          // a short false alarm: carry on following
      heading = goal = avoidRef;
      enter(ST_FOLLOW, now);
      inhibitMark = true;
      exiting = coasting = true;
      Serial.println("# Obstacle gone after braking, resuming");
      return;
    }
    if (obstSeen[0] && !obstSeen[1]) avoidDir = -1;       // blocked on the left: go right
    else if (obstSeen[1] && !obstSeen[0]) avoidDir = 1;   // blocked on the right: go left
    else {
      // Both see it: go to the side whose reading is higher (farther away).
      int diff = obstRaw[0] - obstRaw[1];
      avoidDir = diff > AVOID_SIDE_MARGIN ? 1 : diff < -AVOID_SIDE_MARGIN ? -1 : AVOID_DEFAULT_DIR;
    }
    Serial.println(avoidDir > 0 ? "# Detour left" : "# Detour right");
    avoidPhase(AV_TURN_OUT, now);
    return;
  }
  if (elapsed < AVOID_SETTLE_MS) return;
  const float travel = encoderMotion(false);
  const float sinRet = sinf(AVOID_RETURN_DEG * PI / 180.0f);
  switch (avPhase) {
    case AV_TURN_OUT:
      if (avoidPivotDone(now)) avoidPhase(AV_OUT, now);
      break;
    case AV_OUT:
      holdHeading(0);
      if (obstacleAhead()) avoidAbort("something ahead on the way out", now);
      else if (travel >= avoidOutMm) avoidPhase(AV_TURN_PARALLEL, now);
      break;
    case AV_TURN_PARALLEL:
      if (avoidPivotDone(now)) avoidPhase(AV_PASS, now);
      break;
    case AV_PASS:
      holdHeading(0);
      if (obstacleAhead()) avoidAbort("something ahead while passing", now);
      else if (travel >= avoidPassMm) avoidPhase(AV_TURN_BACK, now);
      break;
    case AV_TURN_BACK:
      if (obstacleAhead()) avoidRetry(now);
      else if (avoidPivotDone(now)) avoidPhase(AV_RETURN, now);
      break;
    case AV_RETURN: {
      holdHeading(0);
      if (obstacleAhead()) { avoidRetry(now); break; }
      blackHits = black[1] ? blackHits + 1 : 0;
      const float lateral = avoidOutMm * sinf(AVOID_OUT_DEG * PI / 180.0f);
      if (blackHits >= CENTER_CONFIRM && travel >= AVOID_REJOIN_MIN_MM) avoidPhase(AV_ADVANCE, now);
      else if (travel > 2.0f * lateral / sinRet + 150.0f) avoidAbort("line not found on the way back", now);
      break;
    }
    case AV_ADVANCE:
      // The centre probe met the near edge. Drive on until the axle reaches
      // the tape centre: probe distance plus half the tape along this slant.
      holdHeading(0);
      if (travel >= SENSOR_AHEAD_MM + LINE_WIDTH_MM / 2 / sinRet - COAST_MM)
        avoidPhase(AV_ALIGN, now);
      break;
    case AV_ALIGN:
      if (avoidPivotDone(now)) finishAvoid(now);
      break;
    default: break;
  }
}

void updateExit(unsigned long now) {
  if (!exiting) return;
  unsigned long elapsed = now-since;
  if (coasting && elapsed >= COAST_MIN_MS &&
      (fabsf(rate) <= RELEASE_RATE_DPS || elapsed >= COAST_MAX_MS)) {
    coasting = false;
    rampStart = now;
  }
  if (!coasting && now-rampStart >= EXIT_RAMP_MS) exiting = false;
}

void leaveCorner(unsigned long now) {
  // Neither side may steer, mark a new turn or select a search direction.
  // Heading feedback still corrects genuine yaw in either direction.
  holdHeading(0);
  float revL, revR;
  wheelRevolutions(revL, revR);
  exitTravelMm = fminf(revL, revR) * PI * WHEEL_DIAMETER_M * 1000.0f;

  if (!black[1]) {
    clearHits = 0;
    if (!whiteHits) { lostSince = now; whiteHits = 1; }
    if (now-lostSince >= EXIT_LOST_MS) {
      enter(ST_GAVE_UP, now);
      Serial.println("# Centre lost leaving corner. Stopped without another turn.");
    }
    return;
  }
  whiteHits = 0;
  if (exitTravelMm < REARM_MM || black[0] || black[2]) {
    clearHits = 0;
    return;
  }
  if (!clearHits) {
    centredSince = now;
    clearHits = 1;
  } else if (now-centredSince >= REARM_CLEAR_MS) {
    turnLocked = false;
    clearHits = 0;
    Serial.println("# Ready for a new corner");
  }
}

void lineStep(unsigned long now) {
  const bool mid = black[1], both = black[0] && black[2];
  const int side = int(black[0]) - int(black[2]);

  if (state == ST_COUNTDOWN) {
    if (!mid) since = now;
    else if (calibrated && now-since >= delayMs) {
      heading = goal = yaw;
      enter(ST_FOLLOW, now);
    }
  }
  if (!driving()) return;

  if (state == ST_AVOID) { avoidStep(now); return; }
  if (state == ST_FOLLOW && obstacleAhead()) { startAvoid(now); return; }

  if (state == ST_ADVANCE) {
    // At centre loss the front spot is at the far edge of the outgoing tape.
    // Move the axle nearer its centre before rotating.
    holdHeading(0);
    if (encoderMotion(false) >= fmaxf(0, SENSOR_AHEAD_MM - LINE_WIDTH_MM/2 - COAST_MM)) {
      // If the same side still sees black past the expected far edge, the
      // car may have drifted along the stripe. Reacquire it instead of
      // committing to a right angle. The centre can also recover on approach.
      if (mid) {
        inhibitMark = true;
        enter(ST_FOLLOW, now);
      } else if (side == spin) {
        search(spin, now, SEARCH_SWEEP_DEG, 0, false);
      } else {
        anchorMotion();
        cornerStart = yaw;
        enter(ST_TURN, now);
      }
    } else if (now-since >= 1000) enter(ST_GAVE_UP, now);
    return;
  }
  if (state == ST_TURN || state == ST_SEARCH) {
    const bool corner = state == ST_TURN;
    turnDeg = spin * (yaw-turnStart);
    float enc = spin * encoderMotion(true);
    if (enc > 24 && turnDeg < 5) {
      imuFault("Gyro/encoder turn mismatch. Check mounting and GYRO_SIGN, then g.");
      return;
    }
    float remaining = spin * (goal-yaw);
    // Release earlier when yaw rate is high. Require the actual heading to
    // be within tolerance even when the projected angle is already on target.
    float release = constrain(spin * rate * COAST_LOOKAHEAD_S + 0.35f, 1.2f, TURN_TOL_DEG);
    bool accept = mid && (!(corner || cornerSearch) ||
                         (remaining <= release && remaining >= -TURN_TOL_DEG));
    blackHits = accept ? blackHits+1 : 0;
    if (blackHits >= CENTER_CONFIRM) {
      // The old independent ramps let one wheel accelerate while its
      // partner was still reversing. Coast together and clear both PI sums.
      hardStop();
      const bool completedCorner = corner || cornerSearch;
      if (completedCorner) {
        Serial.print("# Corner measured="); Serial.print(yaw-cornerStart,1);
        Serial.print(" requested="); Serial.print(goal-cornerStart,1);
        Serial.print(" error="); Serial.println(yaw-goal);
        heading = goal;
      }
      else if (fabsf(yaw-heading) > 25) heading = yaw;
      lastSide = completedCorner ? 0 : spin;
      pending = 0;
      inhibitMark = !completedCorner;
      cornerSearch = longSide = false;
      nudge = headingI = 0;
      enter(ST_FOLLOW, now);
      exiting = coasting = true;
      if (completedCorner) {
        anchorMotion(); // count only forward progress after this turn
        exitTravelMm = 0;
        turnLocked = true;
      }
    } else if (corner && ((remaining < -TURN_TOL_DEG && mid) ||
                         remaining <= CORNER_DEG-MAX_TURN_DEG)) {
      search(-spin, now, 45, 1, true);
    } else if (!corner && turnDeg >= searchLimit) {
      if (searchLeg == 0) search(-spin, now, 2*SEARCH_SWEEP_DEG, 1, false);
      else enter(ST_GAVE_UP, now);
    } else if (now-since >= (corner ? TURN_TIMEOUT_MS : SEARCH_TIMEOUT_MS)) {
      enter(ST_GAVE_UP, now);
      Serial.println(corner ? "# Turn timed out" : "# Search timed out");
    }
    return;
  }

  updateExit(now);
  if (turnLocked) { leaveCorner(now); return; }
  // A simultaneous dark pair has no direction. Keep an already confirmed
  // mark briefly, even if the opposite probe is the last one to clear.
  if (both && pending && !overlap && now-lastSideMs <= MARK_HOLD_MS) {
    overlap = true;
    overlapStart = now;
    nudge = 0;
  }
  if (overlap && now-overlapStart >= OVERLAP_MS) {
    overlap = false;
    pending = 0;
  }
  // A short clear interval is enough after an unmarked search or aborted approach.
  if (inhibitMark) {
    clearHits = (!black[0] && !black[2]) ? clearHits+1 : 0;
    if (clearHits >= CLEAR_SIDE_SAMPLES) inhibitMark = false;
  }
  const int cue = (inhibitMark || overlap) ? 0 : side;
  holdHeading(mid ? cue * IR_NUDGE_DEG * (longSide ? 2.0f : 1.0f) : 0);
  if (cue) lastSide = cue;
  else if (fabsf(nudge) > 1) lastSide = nudge > 0 ? 1 : -1;

  // Count black side samples in a short window, so one white sample at a
  // ragged edge no longer restarts confirmation. The other side resets it.
  if (cue && cue != candidate) {
    sideBits = 0;
    candidate = cue;
    sideStartMs = now;
    longSide = false;
  }
  sideBits = uint8_t(((sideBits << 1) | (cue && cue == candidate ? 1 : 0)) & ((1 << SIDE_WINDOW) - 1));
  int hits = 0;
  for (uint8_t b = sideBits; b; b >>= 1) hits += b & 1;
  if (!hits) {
    candidate = 0;
    sideStartMs = now;
    longSide = false;
  }
  if (candidate && now-sideStartMs >= LONG_SIDE_MS) { longSide = true; pending = 0; }
  sideHits = longSide ? 0 : hits;
  if (candidate && !longSide && hits >= SIDE_CONFIRM) pending = candidate;
  if (pending && cue == pending) lastSideMs = now;
  if (pending && !overlap && MARK_HOLD_MS && now - lastSideMs > MARK_HOLD_MS) pending = 0;

  whiteHits = mid ? 0 : whiteHits + 1;
  if (whiteHits >= CENTER_CONFIRM) {
    if (pending) startCorner(pending, now);
    // A side streak can straddle the centre's falling edge. Give it at
    // most SIDE_CONFIRM samples of centre white before slow search.
    else if (!sideHits || whiteHits >= SIDE_CONFIRM)
      search(lastSide ? lastSide : FIRST_SEARCH, now, SEARCH_SWEEP_DEG, 0, false);
  }
}

void desiredRPM(float& l, float& r) {
  l = r = 0;
  if (!driving()) return;
  float base = STRAIGHT_MPS * 60.0f / (PI * WHEEL_DIAMETER_M);
  if (state == ST_AVOID) {
    if (avPhase == AV_BRAKE || millis() - avSince < AVOID_SETTLE_MS) return;
    if (avoidPivoting()) {
      float fraction = constrain(spin * (goal - yaw) * 0.016f, 0.19f, TURN_RATIO);
      r = spin * base * fraction;
      l = -r;
    } else {
      base *= AVOID_SPEED_RATIO;
      l = base * (1 - trim);
      r = base * (1 + trim);
    }
    return;
  }
  if (state == ST_TURN || state == ST_SEARCH) {
    float fraction = cornerSearch ? 0.19f : SEARCH_RATIO;
    if (state == ST_TURN) {
      float remaining = spin * (goal-yaw);
      fraction = constrain(remaining * 0.016f, 0.19f, TURN_RATIO);
    }
    r = spin * base * fraction;
    l = -r;
  } else {
    if (coasting) return;
    if (exiting) {
      float fraction = constrain(float(millis()-rampStart) / EXIT_RAMP_MS, 0.0f, 1.0f);
      base *= fraction;
    }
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

  if (state == ST_FOLLOW) {
    float ds = (wheelL.rpm + wheelR.rpm) * (PI * WHEEL_DIAMETER_M * 1000.0f / 120.0f) * dt;
    float rad = (0.5f * (yaw + lastOdomYaw) - heading) * (PI / 180.0f);
    forwardMm += ds * cosf(rad);
    lateralMm += ds * sinf(rad);
    lastOdomYaw = yaw;
  }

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
  if (state == ST_AVOID && avoidDir) Serial.print(avoidDir > 0 ? " detour=L" : " detour=R");
  Serial.print(" mark="); Serial.print(pending > 0 ? "L" : pending < 0 ? "R" : "-");
  if (turnLocked) {
    Serial.print(" turn=LOCKED minMm="); Serial.print(exitTravelMm,1);
  } else if (state == ST_FOLLOW) Serial.print(" turn=READY");
  if (overlap) Serial.print(" overlap");
  if (exiting) Serial.print(coasting ? " exit=coast" : " exit=ramp");
  Serial.print(" rpm="); Serial.print(wheelL.target, 1);
  Serial.print(","); Serial.print(wheelR.target, 1);
  if (state == ST_TURN || state == ST_SEARCH) { Serial.print(" deg="); Serial.print(turnDeg, 1); }
  Serial.print(" yaw="); Serial.print(yaw,1);
  Serial.print(" ref="); Serial.print(state == ST_TURN || state == ST_ADVANCE || cornerSearch ? goal : heading,1);
  Serial.print(" dps="); Serial.print(rate,1);
  if (state == ST_FOLLOW) {
    Serial.print(" err="); Serial.print(heading-yaw,1);
    Serial.print(" fwdMm="); Serial.print(forwardMm,1);
    Serial.print(" leftMm="); Serial.print(lateralMm,1);
  }
  if (verbose) {
    Serial.print(" trim="); Serial.print(trim,3);
    Serial.print(" bias="); Serial.print(bias,3);
    if (state == ST_TURN || state == ST_SEARCH) {
      Serial.print(" encDeg="); Serial.print(spin*encoderMotion(true),1);
    }
    Serial.print(" measured="); Serial.print(wheelL.rpm, 1);
    Serial.print(","); Serial.print(wheelR.rpm, 1);
    Serial.print(" pwm="); Serial.print(wheelL.dir * wheelL.duty);
    Serial.print(","); Serial.print(wheelR.dir * wheelR.duty);
  }
  for (int i = 0; i < 2; ++i) {
    Serial.print(i == 0 ? " OL=" : " OR=");
    Serial.print(obstRaw[i]);
    Serial.print(obstSeen[i] ? "N" : "-");   // N = near (debounced)
  }
  if (!OBSTACLE_ENABLED) Serial.print(" avoid=OFF");
  if (!apdsOk) Serial.print(" NO_GESTURE");
  Serial.println();
}

void inputs() {
  static unsigned long stoppedAt = 0;
  bool stop = false, toggle = false, recal = false;
  while (Serial.available() > 0) {
    switch (Serial.read()) {
      case 's': case 'S': stop = true; break;
      case 'a': case 'A': toggle = true; break;
      case 'g': case 'G': recal = true; break;
      case 'i': case 'I': streamIR = !streamIR; break;
      case 'v': case 'V': verbose = !verbose; break;
      case 'o': case 'O':
        OBSTACLE_ENABLED = !OBSTACLE_ENABLED;
        Serial.println(OBSTACLE_ENABLED ? "# Obstacle avoidance ON" : "# Obstacle avoidance OFF");
        break;
      case 'h': case 'H': case '?':
        Serial.println("a/swipe toggle, s stop, g stop and calibrate, i stream, v measured RPM/PWM, o obstacle avoidance on/off. B black, W white, N obstacle near.");
        break;
    }
  }
  unsigned long now = millis();
  if (stop) {
    enter(ST_IDLE, now);
    stoppedAt = now;
    return;
  }
  if (recal) { startCalibration(false); return; }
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
  if (!imuOk) { setRGB(flash,false,false); return; }
  if (!calibrated) { setRGB(flash,flash,false); return; }
  switch (state) {
    case ST_IDLE: setRGB(false, false, ledBlink(1000)); break;
    case ST_COUNTDOWN: setRGB(!black[1] && flash, flash, false); break;
    case ST_FOLLOW: setRGB(false, true, false); break;
    case ST_ADVANCE: case ST_TURN: setRGB(false, true, true); break;
    case ST_SEARCH: setRGB(false, flash, flash); break;
    case ST_AVOID: setRGB(true, true, false); break;   // steady yellow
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
  for (int i = 0; i < 2; i++) pinMode(OBST_PIN[i], INPUT);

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
  startCalibration(START_ON_POWER_UP);
}

void loop() {
  inputs();
  updateGyro();
  unsigned long now = millis();
  if (now - lastIR >= IR_MS) {
    lastIR = now;
    sampleIR();
    lineStep(now);
    updateLEDs();
  }
  if (now - lastSample >= SAMPLE_MS) {
    unsigned long elapsed = now - lastSample;
    lastSample = now;
    float l, r;
    desiredRPM(l, r);
    controlStep(l, r, elapsed * 0.001f, elapsed);
  }
  // Sample the transition more densely for bench comparison.
  unsigned long printMs = (state == ST_FOLLOW && now-since < 1000) ? 40 : 100;
  if (streamIR && now - lastPrint >= printMs && Serial) {
    lastPrint = now;
    printStatus();
  }
}
