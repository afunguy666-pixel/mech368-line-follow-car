// MECH 368 two-probe line follower + BLE remote start/stop | Nano 33 BLE Sense Rev2 + DRV8833
// Same line-follow logic and tuning as firmware/MECH368_TwoProbe (two-probe-working).
// Added: ArduinoBLE peripheral (name MECH368-CAR) so the remote sketch
// MECH368_TwoProbe_Remote can send the same one-letter commands as USB serial,
// and a white/black probe calibration.
//
// Logic follows Auto368/AutoCar: both probes straddle the tape.
//   both on tape  -> forward
//   one off tape  -> stop that side's wheel to steer back
//   both off > 50 ms -> pivot RIGHT on the gyro; stop near 90 deg if a probe
//   sees tape (right corner), otherwise keep turning to 270 deg (left corner).
//
// Commands (USB 115200 or BLE, same letters):
//   1 / a  start      0 / s  stop      g  recalibrate gyro (car still)
//   w  capture WHITE (both probes over the floor / wood, off the tape)
//   b  capture BLACK (car centred on the tape, both probes on it)
//      after both, new thresholds are applied and printed for pasting below
//   r  restore the thresholds written in this sketch     p  print thresholds
//   m  manual tilt-drive mode (remote only: drive packets come over BLE;
//      0 leaves it, 1 switches straight to line following)
//   h  help
// Never starts by itself on power-up. Calibration is refused while running.
// Thresholds from w/b live in RAM only: paste the printed lines over
// BLACK_ON / WHITE_ON defaults below to keep them after a reset.
#include <Arduino.h>
#include <Arduino_BMI270_BMM150.h>
#include <ArduinoBLE.h>
#include <math.h>

// ---------------- Probes (12-bit, black reads high) ----------------
// Physical left/right viewed from behind the car.
const int PROBE_PIN[2] = { A2, A0 };          // { LEFT, RIGHT }
// A probe joins the tape at BLACK_ON and leaves it only below WHITE_ON.
// 2026-12-07 00:59, probes lowered: on tape L ~4000, R 3640-3950.
// Wood at this height not yet measured (was 2900-3270 when higher).
constexpr int DEFAULT_BLACK_ON[2] = { 3400, 3350 };
constexpr int DEFAULT_WHITE_ON[2] = { 3300, 3250 };
int BLACK_ON[2] = { DEFAULT_BLACK_ON[0], DEFAULT_BLACK_ON[1] };   // changed by w/b calibration
int WHITE_ON[2] = { DEFAULT_WHITE_ON[0], DEFAULT_WHITE_ON[1] };

// White/black calibration: thresholds placed between the two captured averages.
const float CAL_BLACK_FRAC = 0.55f;  // BLACK_ON = white + 0.55 * (black - white)
const float CAL_WHITE_FRAC = 0.45f;  // WHITE_ON = white + 0.45 * (black - white)
const int   CAL_MIN_SPAN   = 200;    // reject if black - white is smaller than this
const int   CAL_SAMPLES    = 64;

// ---------------- Motors (DRV8833, verified 2026-12-06) ----------------
const int LEFT_IN1 = 5,  LEFT_IN2 = 6;
const int RIGHT_IN1 = 9, RIGHT_IN2 = 10;
const int LEFT_FORWARD_SIGN = -1, RIGHT_FORWARD_SIGN = 1;
const int MAX_PWM = 190;

// ---------------- Line following (Auto368 structure) ----------------
const int FORWARD_PWM    = 80;   // both on tape
const int CORRECTION_PWM = 80;   // outer wheel while the other one stops
const int TURN_PWM       = 80;   // pivot
const int SLOW_TURN_PWM  = 55;   // pivot between 50 and 110 deg
const float ANGLE_TOLERANCE         = 20.0f; // both probes on tape near 90
const float SINGLE_SENSOR_TOLERANCE = 50.0f; // one probe on tape near 90
const unsigned long LOST_LINE_MS    = 50;
const unsigned long SETTLE_MS       = 100;
const unsigned long TURN_TIMEOUT_MS = 10000;
constexpr float GYRO_SIGN = 1.0f;            // left turn = positive yaw

// ---------------- BLE (must match MECH368_TwoProbe_Remote) ----------------
const char* BLE_NAME = "MECH368-CAR";
// Own service UUID, so the older tilt-drive remote cannot connect to this car.
#define LINE_SERVICE_UUID "a3680010-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define LINE_CMD_UUID     "a3680011-7b2c-4f1e-9d3a-5c8e0f1b2a01"  // write: 1 ASCII command byte
#define LINE_STATUS_UUID  "a3680012-7b2c-4f1e-9d3a-5c8e0f1b2a01"  // read/notify: [state, flags]
#define LINE_DRIVE_UUID   "a3680013-7b2c-4f1e-9d3a-5c8e0f1b2a01"  // write: [fwd -100..100, turn -100..100, seq, 0]
// Stop the motors if the remote disconnects while the car is following or in manual.
const bool STOP_ON_BLE_DISCONNECT = true;
// status byte 0
enum BleState : uint8_t { BS_CAL = 0, BS_IDLE = 1, BS_FOLLOW = 2, BS_TURN = 3, BS_FAULT = 4, BS_MANUAL = 5 };

// ---------------- Manual tilt drive (state MANUAL) ----------------
// fwd/turn arrive as -100..100. turn > 0 = turn LEFT.
const int MANUAL_FWD_PWM  = 120;   // wheel PWM at full forward tilt
const int MANUAL_TURN_PWM = 90;    // added/subtracted per wheel at full roll
const int MANUAL_MIN_PWM  = 45;    // below this the motors only hum: lift small commands to it
const unsigned long MANUAL_TIMEOUT_MS = 500;   // no drive packet for this long -> stop
// status byte 1
const uint8_t BF_WHITE_DONE = 0x01, BF_BLACK_DONE = 0x02, BF_CUSTOM_THR = 0x04, BF_CAL_REJECTED = 0x08;

BLEService lineService(LINE_SERVICE_UUID);
BLEByteCharacteristic cmdChar(LINE_CMD_UUID, BLEWrite | BLEWriteWithoutResponse);
BLECharacteristic statusChar(LINE_STATUS_UUID, BLERead | BLENotify, 2);
BLECharacteristic driveChar(LINE_DRIVE_UUID, BLEWrite | BLEWriteWithoutResponse, 4);
bool bleOk = false, bleWasConnected = false;
uint8_t lastStatus[2] = { 0xFF, 0xFF };
unsigned long lastStatusMs = 0;

// ---------------- State ----------------
enum State { IDLE, FOLLOW, TURN, FAULT, MANUAL };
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

int whiteRaw[2] = { -1, -1 }, blackRaw[2] = { -1, -1 };
bool customThr = false, calRejected = false;

int manualFwd = 0, manualTurn = 0;      // -100..100 from the remote
bool manualArmed = false;               // a zero packet must arrive before the car moves
unsigned long lastDriveMs = 0;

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

// ---------------- White / black calibration ----------------
void printThresholds() {
  Serial.print("# Thresholds ("); Serial.print(customThr ? "from w/b" : "sketch defaults");
  Serial.print("): BLACK_ON L="); Serial.print(BLACK_ON[0]); Serial.print(" R="); Serial.print(BLACK_ON[1]);
  Serial.print(", WHITE_ON L="); Serial.print(WHITE_ON[0]); Serial.print(" R="); Serial.println(WHITE_ON[1]);
}

// Average CAL_SAMPLES readings per probe (a few ms, car is stopped).
void sampleProbes(int out[2]) {
  long sum[2] = { 0, 0 };
  for (int n = 0; n < CAL_SAMPLES; n++)
    for (int i = 0; i < 2; i++) sum[i] += analogRead(PROBE_PIN[i]);
  for (int i = 0; i < 2; i++) out[i] = sum[i] / CAL_SAMPLES;
}

void applyCalibration() {
  if (whiteRaw[0] < 0 || blackRaw[0] < 0) return;   // need both
  int newBlack[2], newWhite[2];
  for (int i = 0; i < 2; i++) {
    int span = blackRaw[i] - whiteRaw[i];
    if (span < CAL_MIN_SPAN) {
      calRejected = true;
      Serial.print("# Calibration REJECTED: "); Serial.print(i == 0 ? "left" : "right");
      Serial.print(" black-white = "); Serial.print(span);
      Serial.print(" (< "); Serial.print(CAL_MIN_SPAN);
      Serial.println("). Check probe height / placement, then capture w and b again.");
      printThresholds();
      return;
    }
    newBlack[i] = whiteRaw[i] + (int)lroundf(CAL_BLACK_FRAC * span);
    newWhite[i] = whiteRaw[i] + (int)lroundf(CAL_WHITE_FRAC * span);
  }
  for (int i = 0; i < 2; i++) { BLACK_ON[i] = newBlack[i]; WHITE_ON[i] = newWhite[i]; onTape[i] = false; }
  customThr = true; calRejected = false;
  Serial.println("# Calibration applied. To keep it after a reset, paste into the sketch:");
  Serial.print("constexpr int DEFAULT_BLACK_ON[2] = { "); Serial.print(BLACK_ON[0]); Serial.print(", ");
  Serial.print(BLACK_ON[1]); Serial.println(" };");
  Serial.print("constexpr int DEFAULT_WHITE_ON[2] = { "); Serial.print(WHITE_ON[0]); Serial.print(", ");
  Serial.print(WHITE_ON[1]); Serial.println(" };");
}

void captureSurface(bool black) {
  if (state == FOLLOW || state == TURN || state == MANUAL) { Serial.println("# Stop the car (0) before calibrating."); return; }
  int* dst = black ? blackRaw : whiteRaw;
  sampleProbes(dst);
  Serial.print(black ? "# BLACK captured: L=" : "# WHITE captured: L=");
  Serial.print(dst[0]); Serial.print(" R="); Serial.println(dst[1]);
  if (whiteRaw[0] < 0) Serial.println("# Now put both probes on the floor (off the tape) and send w.");
  else if (blackRaw[0] < 0) Serial.println("# Now centre the car on the tape (both probes on it) and send b.");
  else applyCalibration();
}

void restoreThresholds() {
  for (int i = 0; i < 2; i++) {
    BLACK_ON[i] = DEFAULT_BLACK_ON[i]; WHITE_ON[i] = DEFAULT_WHITE_ON[i];
    whiteRaw[i] = blackRaw[i] = -1; onTape[i] = false;
  }
  customThr = false; calRejected = false;
  printThresholds();
}

// ---------------- Manual tilt drive ----------------
void enterManual() {
  stopMotors(); resetLineState();
  manualFwd = manualTurn = 0; manualArmed = false; lastDriveMs = 0;
  state = MANUAL;
  Serial.println("# MANUAL tilt drive. Hold the remote level to arm. 0 = leave, 1 = line follow.");
}

int manualWheel(int fwd, int turn) {
  long pwm = (long)fwd * MANUAL_FWD_PWM / 100 + (long)turn * MANUAL_TURN_PWM / 100;
  if (pwm == 0) return 0;
  int mag = abs((int)pwm);
  if (mag < MANUAL_MIN_PWM) mag = MANUAL_MIN_PWM;
  return pwm > 0 ? mag : -mag;
}

void manualDrive() {
  if (!manualArmed || lastDriveMs == 0 || millis() - lastDriveMs > MANUAL_TIMEOUT_MS) { stopMotors(); return; }
  // turn > 0 = left: right wheel faster.
  drive(manualWheel(manualFwd, -manualTurn), manualWheel(manualFwd, manualTurn));
}

void handleDrivePacket() {
  uint8_t buf[4];
  if (driveChar.readValue(buf, 4) < 2) return;
  manualFwd  = constrain((int8_t)buf[0], -100, 100);
  manualTurn = constrain((int8_t)buf[1], -100, 100);
  lastDriveMs = millis();
  if (state == MANUAL && !manualArmed && manualFwd == 0 && manualTurn == 0) {
    manualArmed = true;
    Serial.println("# MANUAL armed");
  }
}

// ---------------- Commands (serial and BLE) ----------------
void handleCommand(char c) {
  if (c == '0' || c == 's' || c == 'S') {
    stopMotors(); resetLineState(); if (state != FAULT) state = IDLE;
  } else if (c == 'm' || c == 'M') {
    if (state == FAULT) Serial.println("# In FAULT. Send g first.");
    else if (state != MANUAL) enterManual();
  } else if (c == '1' || c == 'a' || c == 'A') {
    if ((state == IDLE || state == MANUAL) && calibrated) { stopMotors(); resetLineState(); state = FOLLOW; }
    else if (state == FAULT) Serial.println("# In FAULT. Send g, then 1.");
    else if (!calibrated) Serial.println("# Wait for gyro calibration (or send g).");
  } else if (c == 'g' || c == 'G') {
    startCalibration();
  } else if (c == 'w' || c == 'W') {
    captureSurface(false);
  } else if (c == 'b' || c == 'B') {
    captureSurface(true);
  } else if (c == 'r' || c == 'R') {
    restoreThresholds();
  } else if (c == 'p' || c == 'P') {
    printThresholds();
  } else if (c == 'h' || c == 'H' || c == '?') {
    Serial.println("# 1/a start, 0/s stop, g recalibrate gyro (car still). B = on tape, W = off.");
    Serial.println("# w capture white (probes on floor), b capture black (car centred on tape),");
    Serial.println("# r restore sketch thresholds, p print thresholds, m manual tilt drive (remote).");
    Serial.println("# Same letters work over BLE.");
  }
}

void handleSerial() {
  while (Serial.available()) handleCommand(Serial.read());
}

// ---------------- BLE ----------------
void setupBle() {
  bleOk = BLE.begin();
  if (!bleOk) { Serial.println("# WARNING: BLE failed to start, serial control only"); return; }
  BLE.setLocalName(BLE_NAME);
  BLE.setDeviceName(BLE_NAME);
  BLE.setAdvertisedService(lineService);
  lineService.addCharacteristic(cmdChar);
  lineService.addCharacteristic(statusChar);
  lineService.addCharacteristic(driveChar);
  BLE.addService(lineService);
  cmdChar.writeValue(0);
  uint8_t st[2] = { BS_CAL, 0 };
  statusChar.writeValue(st, 2);
  BLE.advertise();
  Serial.print("# BLE advertising as "); Serial.println(BLE_NAME);
}

uint8_t bleStateCode() {
  if (state == FAULT) return BS_FAULT;
  if (!calibrated) return BS_CAL;
  if (state == FOLLOW) return BS_FOLLOW;
  if (state == TURN) return BS_TURN;
  if (state == MANUAL) return BS_MANUAL;
  return BS_IDLE;
}

void handleBle() {
  if (!bleOk) return;
  BLE.poll();   // non-blocking (timeout 0)

  bool conn = BLE.connected();
  if (conn != bleWasConnected) {
    bleWasConnected = conn;
    if (conn) {
      Serial.println("# BLE remote connected");
      lastStatus[0] = 0xFF;   // force a status push
    } else {
      Serial.println("# BLE remote disconnected");
      if (STOP_ON_BLE_DISCONNECT && (state == FOLLOW || state == TURN || state == MANUAL)) {
        stopMotors(); resetLineState(); state = IDLE;
        Serial.println("# Stopped: remote link lost");
      }
      BLE.advertise();
    }
  }

  if (cmdChar.written()) handleCommand((char)cmdChar.value());
  if (driveChar.written()) handleDrivePacket();

  // Push status on change (and every 500 ms as a heartbeat).
  uint8_t st[2];
  st[0] = bleStateCode();
  st[1] = (whiteRaw[0] >= 0 ? BF_WHITE_DONE : 0) | (blackRaw[0] >= 0 ? BF_BLACK_DONE : 0) |
          (customThr ? BF_CUSTOM_THR : 0) | (calRejected ? BF_CAL_REJECTED : 0);
  if (conn && (st[0] != lastStatus[0] || st[1] != lastStatus[1] || millis() - lastStatusMs >= 500)) {
    statusChar.writeValue(st, 2);
    lastStatus[0] = st[0]; lastStatus[1] = st[1];
    lastStatusMs = millis();
  }
}

const char* stateName() {
  if (state == FAULT) return faultReason;
  if (!calibrated) return "CAL";
  switch (state) {
    case IDLE: return "IDLE";
    case FOLLOW: return "FOLLOW";
    case MANUAL: return manualArmed ? "MANUAL" : "MANUAL_WAIT_LEVEL";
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
  setupBle();
  startCalibration();
}

void loop() {
  handleSerial();
  handleBle();
  updateGyro();
  readProbes();
  if (state == FOLLOW || state == TURN) lineFollowing();
  else if (state == MANUAL) manualDrive();
  else stopMotors();
  printStatus();
}
