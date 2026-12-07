// MECH 368 two-probe line follower | Nano 33 BLE Sense Rev2 + DRV8833
// Logic follows Auto368/AutoCar: both probes straddle the tape.
//   both on tape  -> forward
//   one off tape  -> stop that side's wheel to steer back
//   both off > 50 ms -> pivot RIGHT on the gyro; stop near 90 deg if a probe
//   sees tape (right corner), otherwise keep turning to 270 deg (left corner).
// USB 115200. Send 1 or a to start, 0 or s to stop, g to recalibrate the gyro
// (car still), h for help. Never starts by itself on power-up.
#include <Arduino.h>
#include <Arduino_BMI270_BMM150.h>
#include <math.h>

// ---------------- Probes (12-bit, black reads high) ----------------
// Physical left/right viewed from behind the car.
const int PROBE_PIN[2] = { A2, A0 };          // { LEFT, RIGHT }
// A probe joins the tape at BLACK_ON and leaves it only below WHITE_ON.
// 2026-12-07 00:59, probes lowered: on tape L ~4000, R 3640-3950.
// Wood at this height not yet measured (was 2900-3270 when higher).
constexpr int BLACK_ON[2] = { 3500, 3500 };
constexpr int WHITE_ON[2] = { 3350, 3350 };

// ---------------- Motors (DRV8833, verified 2026-12-06) ----------------
const int LEFT_IN1 = 5,  LEFT_IN2 = 6;
const int RIGHT_IN1 = 9, RIGHT_IN2 = 10;
const int LEFT_FORWARD_SIGN = -1, RIGHT_FORWARD_SIGN = 1;
const int MAX_PWM = 190;

// ---------------- Line following (Auto368 structure) ----------------
const int FORWARD_PWM    = 80;   // both on tape
const int CORRECTION_PWM = 80;   // outer wheel while the other one stops
const int TURN_PWM       = 80;   // pivot
const int SLOW_TURN_PWM  = 70;   // pivot between 50 and 110 deg
const float ANGLE_TOLERANCE         = 20.0f; // both probes on tape near 90
const float SINGLE_SENSOR_TOLERANCE = 10.0f; // one probe on tape near 90
const unsigned long LOST_LINE_MS    = 50;
const unsigned long SETTLE_MS       = 100;
const unsigned long TURN_TIMEOUT_MS = 10000;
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

bool imuOk = false, calibrated = false;
float bias = 0, yaw = 0, yawRate = 0, calSum = 0;
int calN = 0;
unsigned long lastGyroUs = 0, calStartMs = 0;

// ---------------- Motors ----------------
void driveMotor(int in1, int in2, int signedPWM) {
  int pwm = constrain(abs(signedPWM), 0, MAX_PWM);
  if (signedPWM > 0 && pwm > 0)      { analogWrite(in2, 0); analogWrite(in1, pwm); }
  else if (signedPWM < 0 && pwm > 0) { analogWrite(in1, 0); analogWrite(in2, pwm); }
  else                               { analogWrite(in1, 0); analogWrite(in2, 0); }
}
// Positive = that wheel forward.
void drive(int left, int right) {
  driveMotor(LEFT_IN1, LEFT_IN2, left * LEFT_FORWARD_SIGN);
  driveMotor(RIGHT_IN1, RIGHT_IN2, right * RIGHT_FORWARD_SIGN);
}
void stopMotors()       { drive(0, 0); }
void forward()          { drive(FORWARD_PWM, FORWARD_PWM); }
void correctLeft()      { drive(0, CORRECTION_PWM); }   // right probe off tape
void correctRight()     { drive(CORRECTION_PWM, 0); }   // left probe off tape
void turnRight(int pwm) { drive(pwm, -pwm); }
void turnLeft(int pwm)  { drive(-pwm, pwm); }

// ---------------- Probes ----------------
void readProbes() {
  for (int i = 0; i < 2; i++) {
    raw[i] = analogRead(PROBE_PIN[i]);
    onTape[i] = raw[i] >= (onTape[i] ? WHITE_ON[i] : BLACK_ON[i]);
  }
}

// ---------------- Control helpers ----------------
void resetLineState() {
  settling = false; lineLost = false; lastMovement = 0;
  lostSince = turnStart = settleStart = 0;
}

void fail(const char* why) {
  stopMotors(); faultReason = why; state = FAULT; resetLineState();
  Serial.print("# FAULT "); Serial.println(why);
}

// ---------------- Gyro ----------------
void startCalibration() {
  stopMotors();
  state = IDLE;
  resetLineState();
  if (!imuOk) imuOk = IMU.begin();
  if (!imuOk) { fail("IMU_INIT"); return; }
  calibrated = false; calSum = 0; calN = 0; calStartMs = millis();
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
      Serial.print("# Gyro ready, bias dps="); Serial.println(bias, 3);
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
  turnRight(TURN_PWM);
}

void finishCorner(bool l, bool r) {
  Serial.print("# Corner done, turned "); Serial.println(fabsf(yaw - turnHeading), 1);
  state = FOLLOW; settling = false; lineLost = false;
  lastMovement = (l && r) ? 0 : (l ? 1 : 2);
  stopMotors();
}

void updateCornerTurn(bool l, bool r) {
  float angle = fabsf(yaw - turnHeading);
  bool tape = l || r;

  if (angle >= 215.0f) {                         // left corner: aim for 270
    if (millis() - turnStart >= TURN_TIMEOUT_MS || angle > 310.0f) { fail("C270_TIMEOUT"); return; }
    if (settling) {
      stopMotors();
      if (millis() - settleStart < 150) return;
      settling = false;
      if (tape && fabsf(angle - 270.0f) <= 20.0f) { finishCorner(l, r); return; }
      sweepBack270 = angle >= 270.0f; best270 = angle; progress270 = millis();
    }
    if (tape && fabsf(angle - 270.0f) <= 15.0f) { stopMotors(); settling = true; settleStart = millis(); return; }
    if ((!sweepBack270 && angle >= 288.0f) || (sweepBack270 && angle <= 252.0f)) {
      stopMotors(); settling = true; settleStart = millis(); return;
    }
    if (fabsf(angle - best270) >= 1.0f) { best270 = angle; progress270 = millis(); }
    int pwm = angle < 240.0f ? SLOW_TURN_PWM + 10 : SLOW_TURN_PWM;
    if (millis() - progress270 > 160) pwm = TURN_PWM + 5;
    if (sweepBack270) turnLeft(pwm); else turnRight(pwm);
    return;
  }

  bool near90  = fabsf(angle - 90.0f) <= ANGLE_TOLERANCE;
  bool close90 = fabsf(angle - 90.0f) <= SINGLE_SENSOR_TOLERANCE;

  if (settling) {
    stopMotors();
    if (millis() - settleStart < SETTLE_MS) return;
    settling = false;
    if (tape) { finishCorner(l, r); return; }
  }
  if (angle > 310.0f || millis() - turnStart >= TURN_TIMEOUT_MS) { fail("TURN_TIMEOUT"); return; }
  if ((near90 && l && r) || (close90 && tape)) {
    stopMotors(); settling = true; settleStart = millis(); return;
  }
  turnRight(angle >= 50.0f && angle <= 110.0f ? SLOW_TURN_PWM : TURN_PWM);
}

void lineFollowing() {
  bool l = onTape[0], r = onTape[1];
  if (state == TURN) { updateCornerTurn(l, r); return; }

  if (l && r)       { lineLost = false; lastMovement = 0; forward(); }
  else if (l && !r) { lineLost = false; lastMovement = 1; correctLeft(); }
  else if (!l && r) { lineLost = false; lastMovement = 2; correctRight(); }
  else {
    if (!lineLost) { lineLost = true; lostSince = millis(); }
    if (millis() - lostSince >= LOST_LINE_MS) startCornerTurn();
    else if (lastMovement == 1) correctLeft();
    else if (lastMovement == 2) correctRight();
    else forward();
  }
}

// ---------------- Serial ----------------
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '0' || c == 's' || c == 'S') {
      stopMotors(); resetLineState(); if (state != FAULT) state = IDLE;
    } else if (c == '1' || c == 'a' || c == 'A') {
      if (state == IDLE && calibrated) { resetLineState(); state = FOLLOW; }
      else if (state == FAULT) Serial.println("# In FAULT. Send g, then 1.");
      else if (!calibrated) Serial.println("# Wait for gyro calibration (or send g).");
    } else if (c == 'g' || c == 'G') {
      startCalibration();
    } else if (c == 'h' || c == 'H' || c == '?') {
      Serial.println("# 1/a start, 0/s stop, g recalibrate gyro (car still). B = on tape, W = off.");
    }
  }
}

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
  stopMotors();
  startCalibration();
}

void loop() {
  handleSerial();
  updateGyro();
  readProbes();
  if (state == FOLLOW || state == TURN) lineFollowing();
  else stopMotors();
  printStatus();
}
