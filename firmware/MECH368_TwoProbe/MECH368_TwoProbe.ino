// MECH 368 two-probe line follower | Nano 33 BLE Sense Rev2 + DRV8833
// Logic follows Auto368/AutoCar: both probes straddle the tape.
//   both on tape  -> forward
//   one off tape  -> stop that side's wheel to steer back
//   both off >= 50 ms -> pivot RIGHT on the gyro; stop near 90 deg if a probe
//   sees tape (right corner), otherwise keep turning to 270 deg (left corner).
// USB 115200. Send 1 or a with both probes black, 0 or s to stop, g to recalibrate
// (car still), h for help. Never starts by itself on power-up.
#include <Arduino.h>
#include <Arduino_BMI270_BMM150.h>
#include <math.h>
#include "HostLink.h"
#include "Params.h"
#include "Measurements.h"

// ---------------- Probes (12-bit, black reads high) ----------------
// Physical left/right viewed from behind the car.
const int PROBE_PIN[2] = { A2, A0 };          // { LEFT, RIGHT }
// Thresholds and the working PWM tune live in Params.cpp.

// ---------------- Motors (DRV8833, verified 2026-12-06) ----------------
const int LEFT_IN1 = 5,  LEFT_IN2 = 6;
const int RIGHT_IN1 = 9, RIGHT_IN2 = 10;
const int LEFT_FORWARD_SIGN = -1, RIGHT_FORWARD_SIGN = 1;
constexpr float GYRO_SIGN = 1.0f;            // left turn = positive yaw

// ---------------- State ----------------
enum State { IDLE, FOLLOW, TURN, FAULT };
State state = IDLE;
const char* faultReason = "";
int raw[2];
bool onTape[2] = { false, false };
int lastMovement = 0;            // 0 forward, 1 steering left, 2 steering right
bool lineLost = false;
unsigned long lostSince = 0, turnStart = 0, settleStart = 0, lastPrint = 0;
bool settling = false, sweepBack270 = false;
float best270 = 0, turnHeading = 0;
unsigned long progress270 = 0;

bool estop = false, manualMode = false, testing = false, verbose = true;
int outputPWM[2] = {};
uint8_t hits[2] = {};
int gate[2] = {};
uint16_t rejectFlags = 0;
uint16_t turnPeak[2] = {};
bool imuOk = false, calibrated = false;
float bias = 0, yaw = 0, yawRate = 0, calSum = 0;
int calN = 0;
unsigned long lastGyroUs = 0, calStartMs = 0;

// ---------------- Motors ----------------
void driveMotor(int in1, int in2, int signedPWM) {
  int pwm = constrain(abs(signedPWM), 0, int(param[MAX_PWM]));
  if (signedPWM > 0 && pwm > 0)      { analogWrite(in2, 0); analogWrite(in1, pwm); }
  else if (signedPWM < 0 && pwm > 0) { analogWrite(in1, 0); analogWrite(in2, pwm); }
  else                               { analogWrite(in1, 0); analogWrite(in2, 0); }
}
// Positive = that wheel forward.
void drive(int left, int right) {
  int limit = estop ? 0 : int(param[MAX_PWM]);
  outputPWM[0] = constrain(left, -limit, limit);
  outputPWM[1] = constrain(right, -limit, limit);
  driveMotor(LEFT_IN1, LEFT_IN2, outputPWM[0] * LEFT_FORWARD_SIGN);
  driveMotor(RIGHT_IN1, RIGHT_IN2, outputPWM[1] * RIGHT_FORWARD_SIGN);
}
void stopMotors()       { drive(0, 0); }
void forward()          { drive(param[FORWARD_PWM], param[FORWARD_PWM]); }
void correctLeft()      { drive(0, param[CORRECTION_PWM]); }   // right probe off tape
void correctRight()     { drive(param[CORRECTION_PWM], 0); }   // left probe off tape
void turnRight(int pwm) { drive(pwm, -pwm); }
void turnLeft(int pwm)  { drive(-pwm, pwm); }

// ---------------- Probes ----------------
void readProbes() {
  for (int i = 0; i < 2; i++) {
    raw[i] = analogRead(PROBE_PIN[i]);
    int black = param[i ? RIGHT_BLACK_ON : LEFT_BLACK_ON];
    int white = param[i ? RIGHT_WHITE_ON : LEFT_WHITE_ON];
    gate[i] = onTape[i] ? white : black;
    onTape[i] = raw[i] >= gate[i];
    measurements.peak[i] = max(int(measurements.peak[i]), raw[i]);
    if (state == TURN) {
      turnPeak[i] = max(int(turnPeak[i]), raw[i]);
      int drop = param[i ? RIGHT_SEARCH_DROP : LEFT_SEARCH_DROP];
      gate[i] = min(gate[i], black - drop);
      hits[i] = raw[i] >= gate[i] ? min(255, int(hits[i]) + 1) : 0;
    } else {
      hits[i] = 0;
    }
  }
}

// ---------------- Control helpers ----------------
void resetLineState() {
  settling = false; lineLost = false; lastMovement = 0;
  lostSince = turnStart = settleStart = 0;
}

void searchEvent(uint8_t id, const char* reason) {
  char json[340];
  snprintf(json, sizeof(json),
    R"({"direction":"%s","angle":%.2f,"reason":"%s","left_raw":%d,"right_raw":%d,"left_black":%d,"right_black":%d,"left_peak":%u,"right_peak":%u,"left_gate":%d,"right_gate":%d,"left_hits":%u,"right_hits":%u,"reject_flags":%u})",
    sweepBack270 ? "left" : "right", fabsf(yaw - turnHeading), reason, raw[0], raw[1],
    int(onTape[0]), int(onTape[1]), unsigned(turnPeak[0]), unsigned(turnPeak[1]),
    gate[0], gate[1], unsigned(hits[0]), unsigned(hits[1]), unsigned(rejectFlags));
  reportEvent(id, json);
}

void fail(const char* why) {
  if (state == TURN && strstr(why, "TIMEOUT")) searchEvent(5, why);
  stopMotors(); faultReason = why; state = FAULT; resetLineState();
  char json[80];
  snprintf(json, sizeof(json), R"({"reason":"%s"})", why);
  reportEvent(14, json);
  if (!binaryMode) { Serial.print("# FAULT "); Serial.println(why); }
}

// ---------------- Gyro ----------------
void startCalibration() {
  stopMotors();
  state = IDLE;
  resetLineState();
  calibrated = false;
  if (!imuOk) imuOk = IMU.begin();
  if (!imuOk) { fail("IMU_INIT"); return; }
  calSum = 0; calN = 0; calStartMs = millis();
  lastGyroUs = micros();
}

void updateGyro() {
  if (!imuOk) return;
  if (!IMU.gyroscopeAvailable()) {
    if (state == TURN && micros() - lastGyroUs > 180000UL) fail("IMU_STALE");
    return;
  }
  float x, y, z;
  if (!IMU.readGyroscope(x, y, z) || !isfinite(z)) return;
  unsigned long us = micros();
  float dt = (us - lastGyroUs) * 1e-6f;
  lastGyroUs = us;
  if (!calibrated) {
    if (fabsf(z) > 5) { calSum = 0; calN = 0; calStartMs = millis(); return; }  // moved
    calSum += z; calN++;
    if (millis() - calStartMs >= 2000 && calN >= 100) {
      bias = calSum / calN; calibrated = true; yaw = 0;
      char json[80];
      snprintf(json, sizeof(json), R"({"bias":%.4f,"duration_ms":%lu})", bias, millis()-calStartMs);
      reportEvent(11, json);
      if (!binaryMode) { Serial.print("# Gyro ready, bias dps="); Serial.println(bias, 3); }
    }
    return;
  }
  yawRate = GYRO_SIGN * (z - bias);
  yaw += yawRate * dt;
}

// ---------------- Corners ----------------
void startCornerTurn() {
  turnHeading = yaw; turnStart = millis();
  sweepBack270 = false; best270 = 0; progress270 = millis();
  settling = false; lineLost = false;
  state = TURN;
  rejectFlags = 0;
  turnPeak[0] = raw[0]; turnPeak[1] = raw[1];
  searchEvent(3, "lost");
  turnRight(param[TURN_PWM]);
}

void finishCorner(bool l, bool r) {
  searchEvent(4, "confirmed");
  if (!binaryMode) { Serial.print("# Corner done, turned "); Serial.println(fabsf(yaw - turnHeading), 1); }
  state = FOLLOW; settling = false; lineLost = false;
  lastMovement = (l && r) ? 0 : (l ? 1 : 2);
  stopMotors();
}

// The same angle windows drive both the motor decision and its diagnostic bits.
bool inSearchWindow(float angle, bool both, bool confirming) {
  if (angle >= 215.0f) return fabsf(angle - 270.0f) <= (confirming ? 20.0f : 15.0f);
  return confirming || fabsf(angle - 90.0f) <= param[SINGLE_SENSOR_TOLERANCE]
      || (both && fabsf(angle - 90.0f) <= param[ANGLE_TOLERANCE]);
}

void updateCornerTurn(bool l, bool r) {
  float angle = fabsf(yaw - turnHeading);
  bool tape = l || r;
  bool timedOut = millis() - turnStart >= uint32_t(param[TURN_TIMEOUT_MS]);

  if (angle >= 215.0f) {                         // left corner: aim for 270
    if (timedOut || angle > param[SEARCH_MAX_DEG]) { fail("C270_TIMEOUT"); return; }
    if (settling) {
      stopMotors();
      if (millis() - settleStart < 150) return;
      settling = false;
      if (tape && inSearchWindow(angle, l && r, true)) { finishCorner(l, r); return; }
      sweepBack270 = angle >= 270.0f; best270 = angle; progress270 = millis();
    }
    if (tape && inSearchWindow(angle, l && r, false)) { stopMotors(); settling = true; settleStart = millis(); return; }
    if ((!sweepBack270 && angle >= 288.0f) || (sweepBack270 && angle <= 252.0f)) {
      stopMotors(); settling = true; settleStart = millis(); return;
    }
    if (fabsf(angle - best270) >= 1.0f) { best270 = angle; progress270 = millis(); }
    int pwm = angle < 240.0f ? param[SLOW_TURN_PWM] + 10 : param[SLOW_TURN_PWM];
    if (millis() - progress270 > 160) pwm = param[TURN_PWM] + 5;
    if (sweepBack270) turnLeft(pwm); else turnRight(pwm);
    return;
  }

  if (settling) {
    stopMotors();
    if (millis() - settleStart < uint32_t(param[SETTLE_MS])) return;
    settling = false;
    if (tape) { finishCorner(l, r); return; }
  }
  if (angle > param[SEARCH_MAX_DEG] || timedOut) { fail("TURN_TIMEOUT"); return; }
  if (tape && inSearchWindow(angle, l && r, false)) {
    stopMotors(); settling = true; settleStart = millis(); return;
  }
  turnRight(angle >= 50.0f && angle <= 110.0f ? param[SLOW_TURN_PWM] : param[TURN_PWM]);
}

void lineFollowing() {
  bool l = onTape[0], r = onTape[1];
  if (state == TURN) {
    bool left = hits[0] >= param[FOUND_CONFIRM_COUNT];
    bool right = hits[1] >= param[FOUND_CONFIRM_COUNT];
    float angle = fabsf(yaw - turnHeading);
    bool inWindow = inSearchWindow(angle, left && right, settling);
    uint16_t prior = rejectFlags;
    rejectFlags = (!hits[0] ? 1 : 0) | (!hits[1] ? 2 : 0) | (!inWindow ? 4 : 0)
      | ((!left && !right && (hits[0] || hits[1])) ? 8 : 0)
      | (angle > param[SEARCH_MAX_DEG] ? 16 : 0) | (settling ? 32 : 0);
    if ((rejectFlags & 12) && (hits[0] || hits[1]) && prior != rejectFlags)
      searchEvent(13, "window_or_count");
    updateCornerTurn(left, right);
    return;
  }
  rejectFlags = 0;

  if (l && r)       { lineLost = false; lastMovement = 0; forward(); }
  else if (l && !r) { lineLost = false; lastMovement = 1; correctLeft(); }
  else if (!l && r) { lineLost = false; lastMovement = 2; correctRight(); }
  else {
    if (!lineLost) { lineLost = true; lostSince = millis(); }
    if (millis() - lostSince >= uint32_t(param[LOST_LINE_MS])) {
      char json[120];
      snprintf(json, sizeof(json), R"({"left_raw":%d,"right_raw":%d,"duration_ms":%lu,"previous":%d})",
               raw[0], raw[1], millis() - lostSince, lastMovement);
      reportEvent(1, json);
      startCornerTurn();
    }
    else if (lastMovement == 1) correctLeft();
    else if (lastMovement == 2) correctRight();
    else forward();
  }
}

#include "Control.h"
#include "Telemetry.h"

const char* stateName() {
  if (state == FAULT) return faultReason;
  if (!calibrated) return "CAL";
  switch (state) {
    case IDLE: return "IDLE";
    case FOLLOW: return "FOLLOW";
    default: return settling ? "SETTLE" : "TURN";
  }
}

void printStatus() {
  if (millis() - lastPrint < 100) return;
  lastPrint = millis();
  Serial.print("L="); Serial.print(raw[0]); Serial.print(onTape[0] ? 'B' : 'W');
  Serial.print(" R="); Serial.print(raw[1]); Serial.print(onTape[1] ? 'B' : 'W');
  Serial.print(" state="); Serial.print(stateName());
  Serial.print(" yaw="); Serial.print(yaw, 1);
  if (state == TURN) { Serial.print(" turned="); Serial.print(fabsf(yaw - turnHeading), 1); }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  analogWriteResolution(8);
  analogReadResolution(12);
  for (int i = 0; i < 2; i++) pinMode(PROBE_PIN[i], INPUT);
  defaultParams(param);
  loadParams();
  measurements.begin();
  stopMotors();
  startCalibration();
}

void loop() {
  uint32_t started = micros();
  updateGyro();
  readProbes();
  pollHost();
  serviceControl();
  if (!estop && (state == FOLLOW || state == TURN)) lineFollowing();
  else if (estop || (!manualMode && !testing)) stopMotors();
  measurements.update(outputPWM);
  publishState();
  if (!binaryMode && verbose && Serial) printStatus();
  publishSample(started);
}
