#pragma once
#include <Arduino.h>
#include "DriveGate.h"
// Wheel hardware and PI from MECH368_LineFollow (direct wiring).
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
volatile long leftCount = 0, rightCount = 0;
volatile uint8_t leftOldAB = 0, rightOldAB = 0;
const int8_t quadTable[16] = { 0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0 };

uint8_t readLeftAB()  { return uint8_t((digitalRead(LEFT_ENC_A)  << 1) | digitalRead(LEFT_ENC_B)); }
uint8_t readRightAB() { return uint8_t((digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B)); }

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

void measureBoth(float dt) {
  noInterrupts();
  long cl = leftCount, cr = rightCount;
  interrupts();
  measureWheel(wheelL, cl, dt);
  measureWheel(wheelR, cr, dt);
}

bool controlStep(float desL, float desR, float dt, unsigned long stepMs) {
  measureBoth(dt);
  float step = RAMP_RPM_PER_S * dt;
  wheelL.target = rampTowards(wheelL.target, desL, step);
  wheelR.target = rampTowards(wheelR.target, desR, step);

  bool okL = computeWheel(wheelL, dt, stepMs);
  bool okR = computeWheel(wheelR, dt, stepMs);
  if (!okL || !okR) {
    hardStop();
    return false;
  }
  if (wheelL.target > 0 && fabsf(wheelL.target - wheelR.target) < 0.5f) {
    float diff = (wheelR.rpm * wheelR.dir) - (wheelL.rpm * wheelL.dir);
    float corr = constrain(K_SYNC * diff, -8.0f, 8.0f);
    wheelL.duty = constrain((int)(wheelL.duty + lroundf(corr)), 0, MAX_PWM);
    wheelR.duty = constrain((int)(wheelR.duty - lroundf(corr)), 0, MAX_PWM);
  }

  driveMotor(wheelL.in1, wheelL.in2, wheelL.duty * wheelL.dir * wheelL.motorSign);
  driveMotor(wheelR.in1, wheelR.in2, wheelR.duty * wheelR.dir * wheelR.motorSign);
  return true;
}

// Called only by the motor task under the gate lock. All stop paths bypass PI.
struct MotorLoop {
  uint32_t previous=0;
  bool running=false;

  void step(drive::Gate& gate, uint32_t now) {
    gate.tick(now);
    const bool moving=gate.armed && (gate.v || gate.w);
    if (!moving && running) hardStop();
    running=moving;
    const uint32_t dt=now-previous;
    if (dt<SAMPLE_MS) return;
    previous=now;
    if (!moving) {
      measureBoth(dt*0.001f); // coasting is still visible in telemetry
      return;
    }
    float l,r;
    drive::wheelRPM(gate.v,gate.w,l,r);
    if (!controlStep(l,r,dt*0.001f,dt)) gate.wheelFault();
  }
};

void beginWheels() {
  pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  analogWriteResolution(8);
  hardStop();
  pinMode(LEFT_ENC_A, INPUT_PULLUP); pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP); pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  leftOldAB = readLeftAB();
  rightOldAB = readRightAB();
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),  onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B),  onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), onRightEncoder, CHANGE);
}
