// ==================================================
// MECH 368 - CAR (BLE PERIPHERAL)
// Arduino Nano 33 BLE Sense Rev2 + DRV8833
//
// Receives a velocity command [v, w] from the remote over BLE,
// converts it to left/right wheel RPM (differential drive),
// and runs closed-loop PI speed control on each wheel.
//
// Safety:
//  - No valid BLE packet for 500 ms  -> motors off, LED_BUILTIN flashes
//  - Remote disconnect               -> motors off, waits for neutral
//  - E-stop from remote              -> motors off until a hand gesture
//                                       is made over THIS board's APDS9960
//  - Stall / wrong encoder direction -> motors off until remote is levelled
//
// Line following (autonomous mode), added 2026-12-06:
//  - 3 IR pairs on A0 (left), A1 (middle), A2 (right), black reads HIGH.
//  - Start/stop: remote button D3 (or 'a' on the remote's serial),
//    'a' on this board's serial, or swipe twice over the car (one swipe stops).
//  - Tilting the remote while in line mode = manual override; level the
//    remote again and line following resumes.
//  - Every safety stop above (failsafe, disconnect, E-stop, fault) also
//    switches line mode OFF. Restart it by hand afterwards.
//  - Calibrate: 'k' (slide the car across the line by hand for 5 s) or
//    'u' (car spins one turn on the line). 'i' shows live IR readings.
//
// Libraries (Library Manager): ArduinoBLE, Arduino_APDS9960
// Board: Arduino Mbed OS Nano Boards > Arduino Nano 33 BLE
// ==================================================

#include <Arduino.h>
#include <math.h>
#include <ArduinoBLE.h>
#include <Arduino_APDS9960.h>

// Wheel state (declared first so Arduino's auto-prototypes compile)
struct Wheel {
  const char* name;
  int in1, in2;
  int motorSign;
  int encSign;
  float cpr;
  float ffAt60;
  long lastCount;
  float target;          // ramped target RPM, signed (+ = forward)
  float rpm;             // measured RPM, signed (+ = forward)
  float integral;
  int duty;              // 0..MAX_PWM
  int dir;               // -1, 0, +1
  unsigned long stallMs;
  unsigned long wrongMs;
};

// Autonomous (line following) states
enum AutoState { AUTO_OFF, AUTO_FOLLOW, AUTO_SEARCH, AUTO_GAVE_UP, AUTO_CAL_SPIN };

void releaseEstop(const char* source);
void stopLineMode(const char* why);
void toggleLineMode(const char* source);

// ==================================================
// 1. BLE SETTINGS (must match the remote sketch)
// ==================================================

// Change the name to something unique for your team so the
// remote never connects to another group's car in the lab.
const char* CAR_NAME = "MECH368-CAR";

#define CAR_SERVICE_UUID   "a3680001-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define CMD_CHAR_UUID      "a3680002-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define STATUS_CHAR_UUID   "a3680003-7b2c-4f1e-9d3a-5c8e0f1b2a01"

// Command packet from remote (7 bytes, little-endian):
//   [0..1] int16  v  linear velocity, mm/s   (+ = forward)
//   [2..3] int16  w  angular velocity, mrad/s (+ = turn left / CCW)
//   [4]    uint8  e-stop counter (changes each time E-stop is pressed)
//   [5]    uint8  sequence number
//   [6]    uint8  line-mode toggle counter (changes each time the mode button is pressed)
// A 6-byte packet from the older remote sketch is still accepted (no mode toggle).
const int CMD_LEN = 7;
const int CMD_LEN_OLD = 6;

// Status packet to remote (4 bytes):
//   [0] flags  [1] reserved  [2..3] uint16 battery mV (0 if not measured)
const int STATUS_LEN = 4;
const uint8_t ST_ESTOP        = 0x01;
const uint8_t ST_WAIT_NEUTRAL = 0x02;
const uint8_t ST_BATT_LOW     = 0x04;
const uint8_t ST_FAULT        = 0x08;
const uint8_t ST_FAILSAFE     = 0x10;
const uint8_t ST_LINE         = 0x20;   // line-follow mode is on
const uint8_t ST_LINE_LOST    = 0x40;   // line mode is searching / gave up

BLEService carService(CAR_SERVICE_UUID);
BLECharacteristic cmdChar(CMD_CHAR_UUID,
                          BLEWrite | BLEWriteWithoutResponse,
                          CMD_LEN, false);   // accepts 6 (old remote) or 7 bytes
BLECharacteristic statusChar(STATUS_CHAR_UUID,
                             BLERead | BLENotify,
                             STATUS_LEN, true);

const unsigned long PACKET_TIMEOUT_MS = 500;   // project spec: at most 500 ms

// ==================================================
// 2. ROBOT GEOMETRY  (MEASURE AND UPDATE THESE)
// ==================================================

const float WHEEL_DIAMETER_M = 0.044f;   // wheel outer diameter (measured radius ~2.2 cm)
const float TRACK_WIDTH_M    = 0.080f;   // W: distance between wheel centres (measured ~8 cm)

const float MAX_WHEEL_RPM = 100.0f;      // targets are scaled to stay under this
const float MIN_WHEEL_RPM = 8.0f;        // below this a wheel target becomes 0

// Commands smaller than this count as "remote is level"
const float NEUTRAL_V = 0.02f;           // m/s
const float NEUTRAL_W = 0.10f;           // rad/s

// ==================================================
// 3. MOTOR PINS  (from your calibration sketch)
// ==================================================

// Bench test 2026-12-06: pins 9/10 drive the physical RIGHT wheel
// (forward with sign +1), so pins 5/6 drive the physical LEFT wheel.
// Physical LEFT motor
const int LEFT_IN1 = 5;
const int LEFT_IN2 = 6;

// Physical RIGHT motor
const int RIGHT_IN1 = 9;
const int RIGHT_IN2 = 10;

// Verify with wheels lifted (serial '1' and '2' bench tests)
const int LEFT_MOTOR_FORWARD_SIGN  = -1;
const int RIGHT_MOTOR_FORWARD_SIGN = 1;

// ==================================================
// 4. ENCODER PINS
// ==================================================

// Verified by hand-turning each wheel forward (2026-12-06):
// physical LEFT wheel encoder is on D4/D7 (raw counts go negative forward),
// physical RIGHT wheel encoder is on D2/D3 (raw counts go positive forward).
const int LEFT_ENC_A  = 4;
const int LEFT_ENC_B  = 7;
const int RIGHT_ENC_A = 2;
const int RIGHT_ENC_B = 3;

const float LEFT_CPR  = 2780.0f;   // x4 counts per output revolution (measured ~2798)
const float RIGHT_CPR = 2780.0f;   // measured ~2785

const int LEFT_ENCODER_FORWARD_SIGN  = -1;
const int RIGHT_ENCODER_FORWARD_SIGN = 1;

// ==================================================
// 5. PI CONTROLLER (same gains as your calibration sketch)
// ==================================================

const float KP = 0.8f;
const float KI = 1.5f;

const float LEFT_FF_AT_60  = 60.0f;   // PWM needed for 60 RPM
const float RIGHT_FF_AT_60 = 60.0f;

const float K_SYNC = 0.6f;            // straight-line sync correction

const int MAX_PWM   = 190;
const int START_PWM = 75;             // kick to break static friction

const float I_LIMIT = 40.0f;
const float CORRECTION_LIMIT = 120.0f;

const unsigned long SAMPLE_MS = 50;           // control period
const float RAMP_RPM_PER_S = 200.0f;          // target slew limit

// Fault detection (continuous driving version)
const float STALL_RPM = 5.0f;
const unsigned long STALL_TIME_MS = 1000;     // stalled this long -> fault
const float WRONG_DIR_RPM = 8.0f;
const unsigned long WRONG_DIR_TIME_MS = 500;

// ==================================================
// 6. BATTERY MONITOR (optional, off until wired)
// ==================================================
// Wire a divider from battery + to BATT_PIN (e.g. 10k top / 10k bottom
// gives ratio 2.0 and keeps a 2S Li-ion pack below 3.3 V... check yours!).
// The pin must never see more than 3.3 V.

const bool  BATTERY_MONITOR_ENABLED = false;
const int   BATT_PIN = A7;
const float BATT_DIVIDER_RATIO = 3.0f;     // Vbatt / Vpin
const float BATT_LOW_V = 6.6f;             // low threshold
const float BATT_HYST_V = 0.2f;
const int   BATT_LED_PIN = 8;              // external "LOW BATTERY" LED (to GND via 220R)

// ==================================================
// 6b. LINE FOLLOWING  (TUNING KNOBS)
// ==================================================
// IR detector outputs, 47k pull-up, LEDs always on. Black = HIGH reading.
const int IR_PIN[3] = { A0, A1, A2 };        // left, middle, right
const char* IR_NAME[3] = { "LEFT", "MIDDLE", "RIGHT" };

// Raw 12-bit readings (0..4095) on white and on black. These defaults are
// guesses: run 'k' or 'u', then paste the two lines it prints here so the
// calibration survives a reset.
int irWhite[3] = { 1000, 1000, 1000 };
int irBlack[3] = { 3500, 3500, 3500 };

const int   IR_SAMPLES   = 4;       // analogRead averages per sensor per step
const int   IR_MIN_SPAN  = 300;     // calibration rejected if black-white is smaller
const float IR_ON_BLACK  = 0.60f;   // normalized 0..1: above this = black
const float IR_ON_WHITE  = 0.40f;   // below this = white again (hysteresis)

// Steering: error e = (whiteR - whiteL) * (1 + whiteM), range -2..+2.
// e > 0 means the right sensor slid off the line -> turn left (w > 0).
const float LINE_V        = 0.12f;  // m/s cruise speed (start slow, raise later)
const float LINE_V_MIN    = 0.05f;  // m/s floor when correcting hard
const float LINE_SLOWDOWN = 0.6f;   // 0..1: fraction of speed dropped at |e| = 2
const float LINE_KP       = 1.8f;   // rad/s per unit error
const float LINE_KD       = 0.08f;  // rad/s per (unit error per second)
const float LINE_MAX_W    = 4.0f;   // rad/s steering limit
const float LINE_RAMP_RPM_PER_S = 400.0f;   // faster wheel slew than manual driving
const unsigned long LINE_START_DELAY_MS = 1000;   // blink, then go (hands clear)

// Line lost (all three white): 90-degree corners and running off a curve.
const unsigned long LOST_CONFIRM_MS     = 100;  // all white this long -> search
const unsigned long LAST_SIDE_MEMORY_MS = 800;  // side seen this recently is searched first
const int   SEARCH_DEFAULT_DIR = +1;    // +1 = try left first, -1 = right first (no side remembered)
const float SEARCH_W           = 2.5f;  // rad/s spin while searching
const float SEARCH_ANGLE_DEG   = 120.0f;// sweep this far each way before giving up
const unsigned long SEARCH_TIMEOUT_MS = 8000;

// Calibration
const float CAL_SPIN_W = 2.0f;                  // rad/s for 'u' (one full turn)
const unsigned long CAL_MANUAL_MS = 5000;       // window for 'k'

// Mode switching
const bool GESTURE_TOGGLES_LINE = true;         // swipe over the car: 2 swipes start, 1 stops
const unsigned long GESTURE_DOUBLE_MS   = 2000; // the 2 start swipes must be this close
const unsigned long GESTURE_COOLDOWN_MS = 1500; // ignore swipes right after one was used
const unsigned long OVERRIDE_RESUME_MS  = 400;  // remote level this long -> line resumes

// ==================================================
// 7. LEDS  (RGB is active LOW on the Nano 33 BLE)
// ==================================================

void setRGB(bool r, bool g, bool b) {
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}

bool ledBlink(unsigned long periodMs) {
  return (millis() % periodMs) < (periodMs / 2);
}

// ==================================================
// 8. ENCODERS
// ==================================================

volatile long leftCount = 0;
volatile long rightCount = 0;
volatile unsigned long leftInvalid = 0;
volatile unsigned long rightInvalid = 0;
volatile uint8_t leftOldAB = 0;
volatile uint8_t rightOldAB = 0;

const int8_t quadTable[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

uint8_t readLeftAB()  { return (digitalRead(LEFT_ENC_A)  << 1) | digitalRead(LEFT_ENC_B); }
uint8_t readRightAB() { return (digitalRead(RIGHT_ENC_A) << 1) | digitalRead(RIGHT_ENC_B); }

void onLeftEncoder() {
  uint8_t current = readLeftAB();
  if ((leftOldAB ^ current) == 0b11) leftInvalid++;
  leftCount += quadTable[(leftOldAB << 2) | current];
  leftOldAB = current;
}

void onRightEncoder() {
  uint8_t current = readRightAB();
  if ((rightOldAB ^ current) == 0b11) rightInvalid++;
  rightCount += quadTable[(rightOldAB << 2) | current];
  rightOldAB = current;
}

// ==================================================
// 9. WHEEL STATE
// ==================================================



Wheel wheelL = { "LEFT",  LEFT_IN1,  LEFT_IN2,  LEFT_MOTOR_FORWARD_SIGN,  LEFT_ENCODER_FORWARD_SIGN,
            LEFT_CPR,  LEFT_FF_AT_60,  0, 0, 0, 0, 0, 0, 0, 0 };
Wheel wheelR = { "RIGHT", RIGHT_IN1, RIGHT_IN2, RIGHT_MOTOR_FORWARD_SIGN, RIGHT_ENCODER_FORWARD_SIGN,
            RIGHT_CPR, RIGHT_FF_AT_60, 0, 0, 0, 0, 0, 0, 0, 0 };

// ==================================================
// 10. MOTOR OUTPUT
// ==================================================
// The Nano 33 BLE (mbed core) supports only 4 PWM pins at once and
// digitalWrite() does not work on a pin after analogWrite(), so the
// motor pins only ever use analogWrite() and the LEDs only digitalWrite().

void driveMotor(int in1, int in2, int signedPWM) {
  int pwm = constrain(abs(signedPWM), 0, MAX_PWM);
  if (signedPWM > 0 && pwm > 0) {
    analogWrite(in2, 0);
    analogWrite(in1, pwm);
  } else if (signedPWM < 0 && pwm > 0) {
    analogWrite(in1, 0);
    analogWrite(in2, pwm);
  } else {
    analogWrite(in1, 0);   // both low = DRV8833 coast
    analogWrite(in2, 0);
  }
}

void applyWheel(Wheel& w) {
  driveMotor(w.in1, w.in2, w.duty * w.dir * w.motorSign);
}

void resetWheel(Wheel& w) {
  w.target = 0;
  w.integral = 0;
  w.duty = 0;
  w.dir = 0;
  w.stallMs = 0;
  w.wrongMs = 0;
}

void hardStop() {
  resetWheel(wheelL);
  resetWheel(wheelR);
  driveMotor(LEFT_IN1, LEFT_IN2, 0);
  driveMotor(RIGHT_IN1, RIGHT_IN2, 0);
}

// ==================================================
// 11. PI CONTROLLER (from your calibration sketch)
// ==================================================

float updatePI(float error, float dt, float feedforward, float& integral) {
  float candidate = constrain(integral + error * dt, -I_LIMIT, I_LIMIT);

  float proposed = constrain(KP * error + KI * candidate,
                             -CORRECTION_LIMIT, CORRECTION_LIMIT);
  float proposedOutput = feedforward + proposed;

  bool satHigh = proposedOutput > MAX_PWM && error > 0;
  bool satLow  = proposedOutput < 0 && error < 0;
  if (!satHigh && !satLow) integral = candidate;

  float correction = constrain(KP * error + KI * integral,
                               -CORRECTION_LIMIT, CORRECTION_LIMIT);
  return constrain(feedforward + correction, 0.0f, (float)MAX_PWM);
}

// ==================================================
// 12. STATE
// ==================================================

bool bleConnected = false;
bool gotFirstPacket = false;
unsigned long lastPacketMs = 0;
bool failsafe = true;          // true = no valid packet within timeout

float cmdV = 0.0f;             // m/s
float cmdW = 0.0f;             // rad/s
uint8_t lastEstopCount = 0;
uint8_t lastSeq = 0;

bool estopLatched = false;
bool needNeutral = true;       // must see a level remote before driving
bool faultLatched = false;
const char* faultReason = "";

bool batteryLow = false;
uint16_t batteryMv = 0;

// bench test (USB serial, only while the remote is NOT connected)
bool benchActive = false;
unsigned long benchEnd = 0;
float benchL = 0, benchR = 0;

bool verbose = false;

// line following state
AutoState autoState = AUTO_OFF;
int   irRaw[3] = { 0, 0, 0 };
float irNorm[3] = { 0, 0, 0 };          // 0 = white, 1 = black
bool  irIsBlack[3] = { false, false, false };
float lineErr = 0, lineDErr = 0;
bool  lineFirst = true;
float lineCmdV = 0, lineCmdW = 0;
int   lastSide = 0;                     // +1 line was to the left, -1 to the right
unsigned long lastSideMs = 0;
unsigned long lostSinceMs = 0;
unsigned long lineStartMs = 0;
float searchHeading = 0;                // rad, from wheel odometry
int   searchDir = 1;
int   searchPhase = 0;
unsigned long searchStartMs = 0;
bool  overrideActive = false;
unsigned long levelSinceMs = 0;
unsigned int overrideCount = 0;
uint8_t lastModeCount = 0;
float rampRate = RAMP_RPM_PER_S;

// calibration
bool  calManual = false;
unsigned long calEndMs = 0;
int   calMin[3], calMax[3];
float calHeading = 0;

bool  irStream = false;
unsigned long lastIrPrintMs = 0;
unsigned long lastGestureUseMs = 0;
unsigned long firstSwipeMs = 0;

unsigned long lastSample = 0;
unsigned long lastStatusMs = 0;
uint8_t lastStatusFlags = 0xFF;
unsigned long lastGestureCheck = 0;
bool apdsOk = false;

// ==================================================
// 13. BLE EVENTS
// ==================================================

void onBLEConnected(BLEDevice central) {
  bleConnected = true;
  gotFirstPacket = false;
  needNeutral = true;
  benchActive = false;
  stopLineMode("remote connected");
  hardStop();
  Serial.print("# BLE connected: ");
  Serial.println(central.address());
}

void onBLEDisconnected(BLEDevice central) {
  bleConnected = false;
  failsafe = true;
  needNeutral = true;
  cmdV = cmdW = 0;
  stopLineMode("BLE disconnected");
  hardStop();
  Serial.println("# BLE disconnected -> motors stopped");
  BLE.advertise();
}

void triggerEstop(const char* source) {
  if (!estopLatched) {
    Serial.print("# E-STOP (");
    Serial.print(source);
    Serial.println(") -> wave a hand over the car's gesture sensor to release");
  }
  estopLatched = true;
  benchActive = false;
  stopLineMode("E-stop");
  hardStop();
}

void handleCommandPacket() {
  int len = cmdChar.valueLength();
  if (len != CMD_LEN && len != CMD_LEN_OLD) return;   // ignore malformed packets

  uint8_t buf[CMD_LEN] = { 0 };
  memcpy(buf, cmdChar.value(), len);
  bool hasMode = (len == CMD_LEN);

  int16_t vmm, wmrad;
  memcpy(&vmm,   &buf[0], 2);
  memcpy(&wmrad, &buf[2], 2);
  uint8_t estopCount = buf[4];
  lastSeq = buf[5];

  // first packet after a (re)connect sets the e-stop baseline
  bool modeToggled = false;
  if (!gotFirstPacket) {
    lastEstopCount = estopCount;
    lastModeCount = buf[6];
    gotFirstPacket = true;
  } else {
    if (estopCount != lastEstopCount) {
      lastEstopCount = estopCount;
      triggerEstop("remote");
    }
    if (hasMode && buf[6] != lastModeCount) {
      lastModeCount = buf[6];
      modeToggled = true;
    }
  }

  cmdV = vmm / 1000.0f;
  cmdW = wmrad / 1000.0f;
  lastPacketMs = millis();

  if (failsafe) {
    failsafe = false;
    Serial.println("# BLE packets OK");
  }

  bool level = fabsf(cmdV) < NEUTRAL_V && fabsf(cmdW) < NEUTRAL_W;
  if (level && needNeutral && !estopLatched) {
    needNeutral = false;
    faultLatched = false;
    Serial.println("# Remote level -> drive enabled");
  }

  if (modeToggled) toggleLineMode("remote button");
}

// ==================================================
// 14. KINEMATICS: [v, w] -> wheel RPM
// ==================================================

void twistToWheelRPM(float v, float w, float& rpmL, float& rpmR) {
  float vl = v - w * TRACK_WIDTH_M * 0.5f;   // m/s
  float vr = v + w * TRACK_WIDTH_M * 0.5f;

  const float circumference = PI * WHEEL_DIAMETER_M;
  rpmL = vl / circumference * 60.0f;
  rpmR = vr / circumference * 60.0f;

  // keep the turn radius, scale both wheels down if one is too fast
  float biggest = max(fabsf(rpmL), fabsf(rpmR));
  if (biggest > MAX_WHEEL_RPM) {
    float k = MAX_WHEEL_RPM / biggest;
    rpmL *= k;
    rpmR *= k;
  }

  if (fabsf(rpmL) < MIN_WHEEL_RPM) rpmL = 0;
  if (fabsf(rpmR) < MIN_WHEEL_RPM) rpmR = 0;
}

float rampTowards(float current, float desired, float maxStep) {
  // pass through zero when changing direction so the PI resets cleanly
  if (current != 0 && desired != 0 && (current > 0) != (desired > 0)) desired = 0;
  if (desired > current + maxStep) return current + maxStep;
  if (desired < current - maxStep) return current - maxStep;
  return desired;
}

// ==================================================
// 15. ONE CONTROL STEP
// ==================================================

void measureWheel(Wheel& w, long count, float dt) {
  long delta = count - w.lastCount;
  w.lastCount = count;
  w.rpm = w.encSign * delta * 60.0f / (w.cpr * dt);
}

// returns false if a fault was detected
bool computeWheel(Wheel& w, float dt, unsigned long stepMs) {
  if (w.target == 0) {
    w.integral = 0;
    w.duty = 0;
    w.dir = 0;
    w.stallMs = 0;
    w.wrongMs = 0;
    return true;
  }

  w.dir = (w.target > 0) ? 1 : -1;
  float along = w.rpm * w.dir;
  float error = fabsf(w.target) - along;
  float ff = w.ffAt60 * fabsf(w.target) / 60.0f;

  float out = updatePI(error, dt, ff, w.integral);

  // kick start when the wheel is not turning yet
  if (fabsf(w.rpm) < STALL_RPM && out < START_PWM) out = START_PWM;

  w.duty = constrain((int)(out + 0.5f), 0, MAX_PWM);

  // stall: commanded but not turning
  if (fabsf(w.rpm) < STALL_RPM) w.stallMs += stepMs; else w.stallMs = 0;
  // wrong direction: turning clearly against the command
  if (along < -WRONG_DIR_RPM) w.wrongMs += stepMs; else w.wrongMs = 0;

  if (w.stallMs >= STALL_TIME_MS) {
    faultReason = "WHEEL STALL";
    Serial.print("# FAULT: ");
    Serial.print(w.name);
    Serial.println(" wheel stalled (blocked, no power, or motor/encoder mismatch)");
    return false;
  }
  if (w.wrongMs >= WRONG_DIR_TIME_MS) {
    faultReason = "WRONG ENCODER DIRECTION";
    Serial.print("# FAULT: ");
    Serial.print(w.name);
    Serial.println(" wheel turns opposite to command (check FORWARD_SIGN constants)");
    return false;
  }
  return true;
}

void controlStep(float desL, float desR, float dt, unsigned long stepMs) {
  noInterrupts();
  long cl = leftCount;
  long cr = rightCount;
  interrupts();

  measureWheel(wheelL, cl, dt);
  measureWheel(wheelR, cr, dt);

  float maxStep = rampRate * dt;
  wheelL.target = rampTowards(wheelL.target, desL, maxStep);
  wheelR.target = rampTowards(wheelR.target, desR, maxStep);

  bool okL = computeWheel(wheelL, dt, stepMs);
  bool okR = computeWheel(wheelR, dt, stepMs);

  if (!okL || !okR) {
    faultLatched = true;
    needNeutral = true;
    benchActive = false;
    stopLineMode("wheel fault");
    hardStop();
    Serial.println("# Level the remote (or press s) to re-arm");
    return;
  }

  // straight-line synchronization (same as calibration sketch)
  if (wheelL.target != 0 && fabsf(wheelL.target - wheelR.target) < 0.5f) {
    float diff = (wheelR.rpm * wheelR.dir) - (wheelL.rpm * wheelL.dir);
    float corr = constrain(K_SYNC * diff, -20.0f, 20.0f);
    wheelL.duty = constrain((int)(wheelL.duty + corr), 0, MAX_PWM);
    wheelR.duty = constrain((int)(wheelR.duty - corr), 0, MAX_PWM);
  }

  applyWheel(wheelL);
  applyWheel(wheelR);

  if (verbose || benchActive) {
    Serial.print(millis());
    Serial.print(",");  Serial.print(wheelL.target, 1);
    Serial.print(",");  Serial.print(wheelR.target, 1);
    Serial.print(",");  Serial.print(wheelL.rpm, 1);
    Serial.print(",");  Serial.print(wheelR.rpm, 1);
    Serial.print(",");  Serial.print(wheelL.duty * wheelL.dir);
    Serial.print(",");  Serial.println(wheelR.duty * wheelR.dir);
  }
}

// ==================================================
// 16. GESTURE RELEASE OF E-STOP (APDS9960 on the car)
// ==================================================

// E-stop latched: any swipe releases it.
// Otherwise (if GESTURE_TOGGLES_LINE): two swipes within 2 s start line
// mode, one swipe stops it. Two are needed to start so that reaching for
// the car can't start it by accident.
void checkGestures() {
  if (!apdsOk) return;
  if (!estopLatched && !GESTURE_TOGGLES_LINE) return;
  if (millis() - lastGestureCheck < 20) return;
  lastGestureCheck = millis();

  if (!APDS.gestureAvailable()) return;
  int g = APDS.readGesture();
  if (g != GESTURE_UP && g != GESTURE_DOWN && g != GESTURE_LEFT && g != GESTURE_RIGHT) return;

  unsigned long now = millis();
  if (estopLatched) {
    releaseEstop("gesture");
    lastGestureUseMs = now;
    firstSwipeMs = 0;
    return;
  }
  if (now - lastGestureUseMs < GESTURE_COOLDOWN_MS) return;

  if (autoState != AUTO_OFF) {
    lastGestureUseMs = now;
    stopLineMode("swipe");
    hardStop();
  } else if (firstSwipeMs != 0 && now - firstSwipeMs <= GESTURE_DOUBLE_MS) {
    firstSwipeMs = 0;
    lastGestureUseMs = now;
    toggleLineMode("double swipe");
  } else {
    firstSwipeMs = now;
    Serial.println("# swipe 1/2 (swipe again within 2 s to start line mode)");
  }
}

void releaseEstop(const char* source) {
  if (!estopLatched) return;
  estopLatched = false;
  needNeutral = true;
  faultLatched = false;
  Serial.print("# E-STOP released by ");
  Serial.print(source);
  Serial.println(" -> level the remote to drive again");
}

// ==================================================
// 16b. LINE FOLLOWING
// ==================================================

void readIR() {
  for (int i = 0; i < 3; i++) {
    long sum = 0;
    for (int k = 0; k < IR_SAMPLES; k++) sum += analogRead(IR_PIN[i]);
    irRaw[i] = (int)(sum / IR_SAMPLES);

    float span = (float)(irBlack[i] - irWhite[i]);
    float n = (span > 1.0f) ? (irRaw[i] - irWhite[i]) / span : 0.0f;
    irNorm[i] = constrain(n, 0.0f, 1.0f);

    if (irIsBlack[i] && irNorm[i] < IR_ON_WHITE) irIsBlack[i] = false;
    else if (!irIsBlack[i] && irNorm[i] > IR_ON_BLACK) irIsBlack[i] = true;
  }
}

void printIR() {
  Serial.print("IR raw L,M,R: ");
  for (int i = 0; i < 3; i++) { Serial.print(irRaw[i]); Serial.print(i < 2 ? "," : ""); }
  Serial.print("  norm: ");
  for (int i = 0; i < 3; i++) { Serial.print(irNorm[i], 2); Serial.print(i < 2 ? "," : ""); }
  Serial.print("  black: ");
  for (int i = 0; i < 3; i++) Serial.print(irIsBlack[i] ? "B" : "w");
  Serial.print("  e=");
  Serial.print(lineErr, 2);
  Serial.print("  state=");
  Serial.println(autoState == AUTO_OFF ? "OFF" : autoState == AUTO_FOLLOW ? "FOLLOW" :
                 autoState == AUTO_SEARCH ? "SEARCH" : autoState == AUTO_GAVE_UP ? "GAVE_UP" : "CAL_SPIN");
}

// ---- calibration (min = white, max = black for each sensor)
void calBegin() {
  for (int i = 0; i < 3; i++) { calMin[i] = 4095; calMax[i] = 0; }
}

void calTrack() {
  for (int i = 0; i < 3; i++) {
    if (irRaw[i] < calMin[i]) calMin[i] = irRaw[i];
    if (irRaw[i] > calMax[i]) calMax[i] = irRaw[i];
  }
}

void calFinish(const char* how) {
  bool allOk = true;
  for (int i = 0; i < 3; i++) {
    int span = calMax[i] - calMin[i];
    if (span >= IR_MIN_SPAN) {
      irWhite[i] = calMin[i];
      irBlack[i] = calMax[i];
    } else {
      allOk = false;
      Serial.print("# CAL: ");
      Serial.print(IR_NAME[i]);
      Serial.print(" sensor span only ");
      Serial.print(span);
      Serial.println(" -> kept old values (did it see both black and white?)");
    }
  }
  Serial.print("# CAL (");
  Serial.print(how);
  Serial.println(allOk ? ") done. Paste these into the sketch to keep them:" : ") partly done. Current values:");
  Serial.print("int irWhite[3] = { ");
  Serial.print(irWhite[0]); Serial.print(", "); Serial.print(irWhite[1]); Serial.print(", "); Serial.print(irWhite[2]);
  Serial.println(" };");
  Serial.print("int irBlack[3] = { ");
  Serial.print(irBlack[0]); Serial.print(", "); Serial.print(irBlack[1]); Serial.print(", "); Serial.print(irBlack[2]);
  Serial.println(" };");
}

// ---- mode control
void resetLineFollow() {
  lineErr = 0;
  lineDErr = 0;
  lineFirst = true;
  lineCmdV = 0;
  lineCmdW = 0;
  lostSinceMs = 0;
}

// Same rules as manual driving: no E-stop, and with the remote connected
// it must be armed (packets arriving, held level once).
bool autoAllowedToStart(const char* source) {
  if (calManual) {
    Serial.println("# Calibration running, wait for it to finish.");
    return false;
  }
  if (estopLatched) {
    Serial.println("# E-STOP latched: wave over the car first.");
    return false;
  }
  if (bleConnected && (failsafe || needNeutral)) {
    Serial.println("# Remote not armed: hold it level first, then start line mode.");
    return false;
  }
  if (!bleConnected) {
    Serial.print("# WARNING (");
    Serial.print(source);
    Serial.println("): no remote link. Only serial s/e or a swipe stops the car.");
  }
  return true;
}

void startLineMode(const char* source) {
  if (!autoAllowedToStart(source)) return;
  faultLatched = false;
  benchActive = false;
  overrideActive = false;
  overrideCount = 0;
  resetLineFollow();
  lastSide = 0;
  autoState = AUTO_FOLLOW;
  lineStartMs = millis();
  Serial.print("# LINE mode ON (");
  Serial.print(source);
  Serial.println(") -> starts in 1 s");
}

void stopLineMode(const char* why) {
  if (autoState == AUTO_OFF) return;
  bool wasCal = (autoState == AUTO_CAL_SPIN);
  autoState = AUTO_OFF;
  overrideActive = false;
  rampRate = RAMP_RPM_PER_S;
  Serial.print(wasCal ? "# Spin calibration cancelled (" : "# LINE mode OFF (");
  Serial.print(why);
  if (!wasCal) {
    Serial.print("), manual overrides this run: ");
    Serial.println(overrideCount);
  } else {
    Serial.println(")");
  }
}

void toggleLineMode(const char* source) {
  if (autoState == AUTO_OFF) {
    startLineMode(source);
  } else {
    stopLineMode(source);
    hardStop();
  }
}

void startSpinCalibration() {
  if (autoState != AUTO_OFF) {
    Serial.println("# Stop line mode first (a or s).");
    return;
  }
  if (!autoAllowedToStart("spin cal")) return;
  faultLatched = false;
  benchActive = false;
  calBegin();
  calHeading = 0;
  autoState = AUTO_CAL_SPIN;
  Serial.println("# Spin calibration: car turns once in place over the line...");
}

void startManualCalibration() {
  if (autoState != AUTO_OFF || benchActive) {
    Serial.println("# Stop the motors first (s).");
    return;
  }
  calBegin();
  calManual = true;
  calEndMs = millis() + CAL_MANUAL_MS;
  Serial.println("# Manual calibration: for 5 s slide the car slowly sideways across the line,");
  Serial.println("#   so every sensor passes over white AND black a few times.");
}

// heading change (rad) from the wheel speeds measured in the last step
float headingStep(float dt) {
  const float mPerRev = PI * WHEEL_DIAMETER_M;
  float vl = wheelL.rpm * mPerRev / 60.0f;
  float vr = wheelR.rpm * mPerRev / 60.0f;
  return (vr - vl) * dt / TRACK_WIDTH_M;
}

void beginSearch(unsigned long now) {
  bool remembered = lastSide != 0 && now - lastSideMs < LAST_SIDE_MEMORY_MS;
  searchDir = remembered ? lastSide : SEARCH_DEFAULT_DIR;
  searchHeading = 0;
  searchPhase = 0;
  searchStartMs = now;
  autoState = AUTO_SEARCH;
  Serial.print("# Line lost -> searching ");
  Serial.print(searchDir > 0 ? "LEFT" : "RIGHT");
  Serial.println(remembered ? " first (last side seen)" : " first (default)");
}

// Computes the [v, w] command for the autonomous states.
void lineStep(float dt, unsigned long now, float& v, float& w) {
  v = 0;
  w = 0;
  bool anyBlack = irIsBlack[0] || irIsBlack[1] || irIsBlack[2];

  switch (autoState) {
    case AUTO_CAL_SPIN:
      calTrack();
      calHeading += headingStep(dt);
      if (fabsf(calHeading) >= 2.0f * PI) {
        autoState = AUTO_OFF;
        rampRate = RAMP_RPM_PER_S;
        calFinish("spin");
        return;
      }
      w = CAL_SPIN_W;
      return;

    case AUTO_SEARCH: {
      if (anyBlack) {
        Serial.println("# Line found -> following");
        autoState = AUTO_FOLLOW;
        resetLineFollow();
        lineStep(dt, now, v, w);   // steer right away
        return;
      }
      searchHeading += headingStep(dt);
      const float limit = SEARCH_ANGLE_DEG * PI / 180.0f;
      if (searchPhase == 0 && searchHeading * searchDir >= limit) {
        searchPhase = 1;
        Serial.println("# Not on that side, sweeping the other way");
      }
      if ((searchPhase == 1 && searchHeading * searchDir <= -limit) ||
          now - searchStartMs > SEARCH_TIMEOUT_MS) {
        autoState = AUTO_GAVE_UP;
        Serial.println("# Line not found -> stopped. Put the car on the line (or drive it there");
        Serial.println("#   with the remote and level it), or restart line mode.");
        return;
      }
      w = (searchPhase == 0 ? searchDir : -searchDir) * SEARCH_W;
      return;
    }

    case AUTO_FOLLOW: {
      if (now - lineStartMs < LINE_START_DELAY_MS) return;   // hands-off pause

      if (!anyBlack) {
        if (lostSinceMs == 0) lostSinceMs = now;
        if (now - lostSinceMs >= LOST_CONFIRM_MS) {
          beginSearch(now);
          return;
        }
        v = lineCmdV;      // brief gap: keep the last command
        w = lineCmdW;
        return;
      }
      lostSinceMs = 0;

      float wL = 1.0f - irNorm[0];   // whiteness 0..1
      float wM = 1.0f - irNorm[1];
      float wR = 1.0f - irNorm[2];
      float e = (wR - wL) * (1.0f + wM);

      float d = lineFirst ? 0.0f : (e - lineErr) / dt;
      lineDErr = lineFirst ? 0.0f : 0.7f * lineDErr + 0.3f * d;
      lineFirst = false;
      lineErr = e;

      if (fabsf(e) > 0.3f) {
        lastSide = (e > 0) ? 1 : -1;
        lastSideMs = now;
      }

      w = constrain(LINE_KP * e + LINE_KD * lineDErr, -LINE_MAX_W, LINE_MAX_W);
      float slow = LINE_SLOWDOWN * min(fabsf(e), 2.0f) / 2.0f;
      v = max(LINE_V * (1.0f - slow), LINE_V_MIN);

      lineCmdV = v;
      lineCmdW = w;
      return;
    }

    case AUTO_GAVE_UP:
    default:
      return;
  }
}

// ==================================================
// 17. BATTERY
// ==================================================

unsigned long lastBattMs = 0;
float battFiltered = 0;

void updateBattery() {
  if (!BATTERY_MONITOR_ENABLED) return;
  if (millis() - lastBattMs < 200) return;
  lastBattMs = millis();

  float vPin = analogRead(BATT_PIN) * 3.3f / 4095.0f;
  float vBatt = vPin * BATT_DIVIDER_RATIO;
  battFiltered = (battFiltered == 0) ? vBatt : 0.9f * battFiltered + 0.1f * vBatt;
  batteryMv = (uint16_t)(battFiltered * 1000.0f);

  if (!batteryLow && battFiltered < BATT_LOW_V) {
    batteryLow = true;
    Serial.print("# LOW BATTERY: ");
    Serial.println(battFiltered, 2);
  } else if (batteryLow && battFiltered > BATT_LOW_V + BATT_HYST_V) {
    batteryLow = false;
  }
  digitalWrite(BATT_LED_PIN, batteryLow ? HIGH : LOW);
}

// ==================================================
// 18. STATUS TO REMOTE + LEDS
// ==================================================

uint8_t statusFlags() {
  uint8_t f = 0;
  if (estopLatched) f |= ST_ESTOP;
  if (needNeutral)  f |= ST_WAIT_NEUTRAL;
  if (batteryLow)   f |= ST_BATT_LOW;
  if (faultLatched) f |= ST_FAULT;
  if (failsafe)     f |= ST_FAILSAFE;
  if (autoState != AUTO_OFF) f |= ST_LINE;
  if (autoState == AUTO_SEARCH || autoState == AUTO_GAVE_UP) f |= ST_LINE_LOST;
  return f;
}

void publishStatus() {
  uint8_t f = statusFlags();
  if (f == lastStatusFlags && millis() - lastStatusMs < 250) return;
  lastStatusFlags = f;
  lastStatusMs = millis();

  uint8_t buf[STATUS_LEN] = { f, 0, (uint8_t)(batteryMv & 0xFF), (uint8_t)(batteryMv >> 8) };
  statusChar.writeValue(buf, STATUS_LEN);
}

void updateLEDs() {
  // LED_BUILTIN (orange): flashes whenever no valid packet within 500 ms
  digitalWrite(LED_BUILTIN, failsafe ? (ledBlink(200) ? HIGH : LOW) : LOW);

  if (estopLatched)            setRGB(true, false, false);             // red: E-stop
  else if (faultLatched)       setRGB(ledBlink(300), false, false);       // red blink: fault
  else if (calManual || autoState == AUTO_CAL_SPIN) {                     // white blink: calibrating
    bool on = ledBlink(250);
    setRGB(on, on, on);
  }
  else if (autoState == AUTO_GAVE_UP) setRGB(ledBlink(400), false, ledBlink(400)); // magenta blink: line not found
  else if (autoState == AUTO_SEARCH)  setRGB(false, ledBlink(150), ledBlink(150)); // fast cyan blink: searching
  else if (autoState == AUTO_FOLLOW) {
    if (overrideActive)                                   setRGB(false, true, false);   // green: manual override
    else if (millis() - lineStartMs < LINE_START_DELAY_MS) setRGB(false, ledBlink(250), ledBlink(250));
    else                                                  setRGB(false, true, true);    // cyan: following
  }
  else if (!bleConnected)      setRGB(false, false, ledBlink(1000));      // slow blue: advertising
  else if (failsafe)           setRGB(false, false, false);            // orange LED flashes
  else if (needNeutral)        setRGB(false, false, true);             // blue: level the remote
  else                         setRGB(false, true, false);             // green: driving
}

// ==================================================
// 19. SERIAL BENCH COMMANDS
// ==================================================

void startBench(float tl, float tr, unsigned long ms) {
  if (bleConnected) {
    Serial.println("# Remote is connected: bench tests are disabled. Turn the remote off first.");
    return;
  }
  if (estopLatched) {
    Serial.println("# E-STOP latched: wave over the gesture sensor (or send g) first.");
    return;
  }
  stopLineMode("bench test");
  if (calManual) {
    Serial.println("# Calibration running, wait for it to finish.");
    return;
  }
  faultLatched = false;
  benchL = tl;
  benchR = tr;
  benchEnd = millis() + ms;
  benchActive = true;
  Serial.println("# BENCH: time_ms,tgtL,tgtR,rpmL,rpmR,pwmL,pwmR");
}

void printCounts() {
  noInterrupts();
  long l = leftCount, r = rightCount;
  unsigned long bl = leftInvalid, br = rightInvalid;
  interrupts();
  Serial.print("# Counts L/R: ");
  Serial.print(l); Serial.print(" / "); Serial.print(r);
  Serial.print("   invalid L/R: ");
  Serial.print(bl); Serial.print(" / "); Serial.println(br);
}

void printHelp() {
  Serial.println("# Bench (remote OFF, wheels lifted): 1=left 2=right f b l r s | c p = counts");
  Serial.println("# e=E-stop g=release v=verbose log");
  Serial.println("# Line: a=start/stop  i=IR readings  k=calibrate by hand (5 s)  u=spin calibration  s=stop all");
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    switch (c) {
      case 's': case 'S':
        benchActive = false; stopLineMode("serial s"); calManual = false;
        hardStop(); faultLatched = false;
        Serial.println("# STOP"); break;
      case 'a': case 'A': toggleLineMode("serial"); break;
      case 'k': case 'K': startManualCalibration(); break;
      case 'u': case 'U': startSpinCalibration(); break;
      case 'i': case 'I':
        irStream = !irStream;
        Serial.println(irStream ? "# IR stream ON" : "# IR stream OFF");
        break;
      case 'h': case 'H': case '?': printHelp(); break;
      case '1': startBench(45, 0, 1000); break;       // left wheel forward only
      case '2': startBench(0, 45, 1000); break;       // right wheel forward only
      case 'f': case 'F': startBench(60, 60, 3000); break;
      case 'b': case 'B': startBench(-45, -45, 1000); break;
      case 'l': case 'L': startBench(-45, 45, 800); break;
      case 'r': case 'R': startBench(45, -45, 800); break;
      case 'c': case 'C':
        noInterrupts();
        leftCount = rightCount = 0;
        leftInvalid = rightInvalid = 0;
        leftOldAB = readLeftAB();
        rightOldAB = readRightAB();
        interrupts();
        wheelL.lastCount = wheelR.lastCount = 0;
        Serial.println("# Counts reset. Turn a wheel one rev, then send p.");
        break;
      case 'p': case 'P': printCounts(); break;
      case 'e': case 'E': triggerEstop("serial"); break;
      case 'g': case 'G': releaseEstop("serial"); break;
      case 'v': case 'V':
        verbose = !verbose;
        Serial.println(verbose ? "# verbose ON: time_ms,tgtL,tgtR,rpmL,rpmR,pwmL,pwmR"
                               : "# verbose OFF");
        break;
      default: break;
    }
  }
}

// ==================================================
// 20. SETUP
// ==================================================

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 1500) { }   // don't block on battery power

  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LEDR, OUTPUT);
  pinMode(LEDG, OUTPUT);
  pinMode(LEDB, OUTPUT);
  setRGB(false, false, false);

  pinMode(LEFT_IN1, OUTPUT);
  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT);
  pinMode(RIGHT_IN2, OUTPUT);
  analogWriteResolution(8);
  hardStop();

  if (BATTERY_MONITOR_ENABLED) {
    pinMode(BATT_LED_PIN, OUTPUT);
    digitalWrite(BATT_LED_PIN, LOW);
  }

  analogReadResolution(12);                 // IR sensors and battery: 0..4095
  for (int i = 0; i < 3; i++) pinMode(IR_PIN[i], INPUT);   // external 47k pull-ups
  readIR();

  pinMode(LEFT_ENC_A, INPUT_PULLUP);
  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP);
  pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  leftOldAB = readLeftAB();
  rightOldAB = readRightAB();
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),  onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B),  onLeftEncoder,  CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), onRightEncoder, CHANGE);

  apdsOk = APDS.begin();
  if (apdsOk) {
    APDS.setGestureSensitivity(80);
    Serial.println("# APDS9960 gesture sensor OK");
  } else {
    Serial.println("# WARNING: APDS9960 not found. Use serial 'g' to release E-stop.");
  }

  if (!BLE.begin()) {
    Serial.println("# FATAL: BLE failed to start");
    while (true) {
      setRGB(ledBlink(150), false, false);
      digitalWrite(LED_BUILTIN, ledBlink(150) ? HIGH : LOW);
    }
  }

  BLE.setLocalName(CAR_NAME);
  BLE.setDeviceName(CAR_NAME);
  BLE.setAdvertisedService(carService);
  carService.addCharacteristic(cmdChar);
  carService.addCharacteristic(statusChar);
  BLE.addService(carService);

  uint8_t zeroCmd[CMD_LEN] = { 0 };
  cmdChar.writeValue(zeroCmd, CMD_LEN);
  uint8_t st[STATUS_LEN] = { statusFlags(), 0, 0, 0 };
  statusChar.writeValue(st, STATUS_LEN);

  BLE.setEventHandler(BLEConnected, onBLEConnected);
  BLE.setEventHandler(BLEDisconnected, onBLEDisconnected);
  BLE.advertise();

  lastSample = millis();

  Serial.print("# MECH 368 car ready, advertising as ");
  Serial.println(CAR_NAME);
  printHelp();
}

// ==================================================
// 21. LOOP
// ==================================================

void loop() {
  BLE.poll();

  if (cmdChar.written()) handleCommandPacket();

  handleSerial();
  checkGestures();
  updateBattery();

  unsigned long now = millis();

  if (irStream && now - lastIrPrintMs >= 200) {
    lastIrPrintMs = now;
    printIR();
  }

  // ---- link watchdog: no valid packet within 500 ms -> stop
  if (bleConnected && !failsafe && now - lastPacketMs > PACKET_TIMEOUT_MS) {
    failsafe = true;
    stopLineMode("failsafe");
    hardStop();
    Serial.println("# FAILSAFE: no packet for 500 ms -> motors stopped");
  }

  // ---- fixed-rate control step
  if (now - lastSample >= SAMPLE_MS) {
    unsigned long stepMs = now - lastSample;
    float dt = stepMs * 0.001f;
    lastSample = now;

    if (benchActive && now >= benchEnd) {
      benchActive = false;
      hardStop();
      Serial.println("# BENCH done");
    }

    readIR();
    if (calManual) {
      calTrack();
      if ((long)(now - calEndMs) >= 0) {
        calManual = false;
        calFinish("by hand");
      }
    }

    float desL = 0, desR = 0;
    bool allowed = false;
    bool autoDriving = false;

    if (bleConnected) {
      allowed = !failsafe && !estopLatched && !needNeutral && !faultLatched;
      if (allowed) {
        float v = cmdV, w = cmdW;
        if (autoState != AUTO_OFF) {
          // remote tilted = manual override; level again -> line resumes
          bool level = fabsf(cmdV) < NEUTRAL_V && fabsf(cmdW) < NEUTRAL_W;
          if (!level) {
            levelSinceMs = 0;
            if (autoState == AUTO_CAL_SPIN) {
              stopLineMode("remote tilted");
            } else if (!overrideActive) {
              overrideActive = true;
              overrideCount++;
              Serial.print("# Manual override #");
              Serial.print(overrideCount);
              Serial.println(" (line paused, level the remote to resume)");
            }
          } else if (overrideActive) {
            if (levelSinceMs == 0) levelSinceMs = now;
            if (now - levelSinceMs >= OVERRIDE_RESUME_MS) {
              overrideActive = false;
              autoState = AUTO_FOLLOW;
              resetLineFollow();
              lineStartMs = now - LINE_START_DELAY_MS;   // no extra pause
              Serial.println("# Remote level -> line following resumed");
            }
          }
          if (autoState != AUTO_OFF && !overrideActive) {
            lineStep(dt, now, v, w);
            autoDriving = true;
          }
        }
        twistToWheelRPM(v, w, desL, desR);
      }
    } else if (autoState != AUTO_OFF) {
      // started from serial with no remote (bench / tethered test)
      allowed = !estopLatched && !faultLatched;
      if (allowed) {
        float v = 0, w = 0;
        lineStep(dt, now, v, w);
        autoDriving = true;
        twistToWheelRPM(v, w, desL, desR);
      }
    } else if (benchActive) {
      allowed = !estopLatched;
      desL = benchL;
      desR = benchR;
    }

    rampRate = autoDriving ? LINE_RAMP_RPM_PER_S : RAMP_RPM_PER_S;

    if (allowed) {
      controlStep(desL, desR, dt, stepMs);
    } else {
      // keep encoder speed estimates fresh while stopped
      noInterrupts();
      long cl = leftCount, cr = rightCount;
      interrupts();
      measureWheel(wheelL, cl, dt);
      measureWheel(wheelR, cr, dt);
      if (wheelL.duty != 0 || wheelR.duty != 0 || wheelL.target != 0 || wheelR.target != 0) hardStop();
    }
  }

  if (bleConnected) publishStatus();
  updateLEDs();
}
