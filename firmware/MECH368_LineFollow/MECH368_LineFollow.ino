// ==================================================
// MECH 368 - STANDALONE LINE FOLLOWER (car only, no remote)
// Arduino Nano 33 BLE Sense Rev2 + DRV8833 + 2 encoder motors
// 3 IR pairs: A0 = left, A1 = middle, A2 = right (black reads HIGH)
//
// What it does
//  - Power on with the car on the line: after START_DELAY_MS it drives.
//  - Steers from a weighted error of the 3 sensors (array sits inside the
//    50 mm line, so centered = all three black).
//  - Every corner is 90 degrees, left or right. When the line ends, the
//    side whose outer sensor saw black LAST tells which way the corner
//    goes; the car pivots that way until a sensor finds the line. If the
//    guess was wrong it pivots back the other way, then gives up and stops.
//  - Closed-loop PI wheel speed control (same gains as before).
//
// Stop / start
//  - Swipe a hand over the board (APDS9960 gesture sensor): stop or start.
//  - USB Serial Monitor 115200: a = start/stop, s = stop.
//  - It only starts when the middle sensor sees black (car on the line).
//
// Safety: wheel stall or wrong encoder direction -> motors off (red blink),
// line not found -> motors off (magenta blink). Restart with a swipe or 'a'.
//
// Sensors: type each sensor's raw reading on WHITE and on BLACK into
// section 3 (read them with 'i'). Steering uses how dark each sensor is
// (0..1), so a sensor sitting on the line edge gives a proportional signal.
//
// Serial: a s i v h  (h prints help)
// Libraries: Arduino_APDS9960.  Board: Arduino Mbed OS Nano Boards > Nano 33 BLE
// ==================================================

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <Arduino_APDS9960.h>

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
  int duty;
  int dir;
  unsigned long stallMs;
  unsigned long wrongMs;
};

enum RunState { ST_IDLE, ST_COUNTDOWN, ST_FOLLOW, ST_CORNER, ST_GAVE_UP, ST_FAULT };

// ==================================================
// 1. START / STOP
// ==================================================

const bool START_ON_POWER_UP = true;          // false = wait for a swipe or 'a'
const unsigned long START_DELAY_MS = 3000;    // countdown before moving (hands clear)
const unsigned long RESTART_DELAY_MS = 1000;  // countdown after a swipe / 'a'
const bool GESTURE_ENABLED = true;
const unsigned long GESTURE_COOLDOWN_MS = 1200;

// ==================================================
// 2. GEOMETRY, MOTORS, ENCODERS  (bench-verified 2026-12-06)
// ==================================================

const float WHEEL_DIAMETER_M = 0.044f;
const float TRACK_WIDTH_M    = 0.080f;
const float MAX_WHEEL_RPM = 100.0f;
const float MIN_WHEEL_RPM = 8.0f;

const int LEFT_IN1 = 5,  LEFT_IN2 = 6;        // physical LEFT motor
const int RIGHT_IN1 = 9, RIGHT_IN2 = 10;      // physical RIGHT motor
const int LEFT_MOTOR_FORWARD_SIGN  = -1;
const int RIGHT_MOTOR_FORWARD_SIGN = 1;

const int LEFT_ENC_A  = 4, LEFT_ENC_B  = 7;   // physical LEFT encoder
const int RIGHT_ENC_A = 2, RIGHT_ENC_B = 3;   // physical RIGHT encoder
const float LEFT_CPR  = 2780.0f;
const float RIGHT_CPR = 2780.0f;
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
const unsigned long SAMPLE_MS = 50;           // control period
const float RAMP_RPM_PER_S = 400.0f;          // wheel target slew limit

const float STALL_RPM = 5.0f;
const unsigned long STALL_TIME_MS = 1000;
const float WRONG_DIR_RPM = 8.0f;
const unsigned long WRONG_DIR_TIME_MS = 500;

// ==================================================
// 3. IR SENSORS  -- TYPE YOUR READINGS HERE
// ==================================================
// Raw 12-bit readings (0..4095), black reads HIGH. Send 'i', hold each
// sensor over plain white, then over the middle of the black line, and
// type what it shows. Each sensor is scaled 0 (white) .. 1 (black) with
// its own two numbers, so sensors that differ still agree.
//                       LEFT(A0) MIDDLE(A1) RIGHT(A2)
int IR_WHITE[3]       = { 1000,    1000,      1000 };   // reading on white
int IR_BLACK[3]       = { 3500,    3500,      3500 };   // reading on the black line

const int IR_PIN[3] = { A0, A1, A2 };         // left, middle, right
const float IR_BLACK_ON  = 0.55f;             // darkness above this = "sees the line" (corners, start)
const float IR_BLACK_OFF = 0.45f;             // below this = white again
const float IR_NOISE_FLOOR = 0.10f;           // darkness below this is ignored in the position
const float IR_FILTER   = 0.5f;               // 0..1 smoothing of the fast samples
const unsigned long IR_PERIOD_US = 1000;      // sensors sampled every 1 ms

// ==================================================
// 4. LINE FOLLOWING KNOBS
// ==================================================

const float LINE_V        = 0.12f;  // m/s on straights (start slow)
const float LINE_V_MIN    = 0.05f;  // m/s while correcting hard
const float LINE_SLOWDOWN = 0.6f;   // fraction of speed dropped at |pos| = 1
// pos = weighted line position: -1 = under the LEFT sensor, 0 = centre, +1 = under the RIGHT
const float LINE_KP       = 3.5f;   // rad/s per unit pos (line to the right -> turn right)
const float LINE_KD       = 0.15f;  // rad/s per (unit pos / s)
const float LINE_CENTER_TRIM = 0.0f;// added to pos: if it drifts one way on a straight, trim it here
const float LINE_MAX_W    = 4.0f;   // rad/s

// 90-degree corners
const unsigned long LOST_CONFIRM_MS   = 40;  // all white this long = end of line / corner
const unsigned long SIDE_MIN_DIFF_MS  = 4;   // left vs right "last black" must differ this much
const unsigned long LAST_SIDE_MEMORY_MS = 800;
const int   CORNER_DEFAULT_DIR  = +1;        // +1 left, -1 right: only if no side was detected
// Optional: the corner directions of the demo track in driving order, e.g. "LRRRLL".
// When set, corner n is tried in that direction first (a wrong guess is
// still recovered by the sweep). Leave "" to guess from the sensors.
const char* CORNER_PLAN = "";
const float CORNER_W            = 3.0f;      // rad/s pivot speed
const float CORNER_FIRST_DEG    = 90.0f;     // first pivot limit (guessed side)
const float CORNER_SECOND_DEG   = 100.0f;    // then the other side, measured from the start
const unsigned long CORNER_TIMEOUT_MS = 6000;


// ==================================================
// 5. LEDS (RGB active LOW)
// ==================================================

void setRGB(bool r, bool g, bool b) {
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}

bool ledBlink(unsigned long periodMs) { return (millis() % periodMs) < (periodMs / 2); }

// ==================================================
// 6. ENCODERS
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
// 7. WHEELS + PI
// ==================================================

Wheel wheelL = { "LEFT",  LEFT_IN1,  LEFT_IN2,  LEFT_MOTOR_FORWARD_SIGN,  LEFT_ENCODER_FORWARD_SIGN,
                 LEFT_CPR,  LEFT_FF_AT_60,  0, 0, 0, 0, 0, 0, 0, 0 };
Wheel wheelR = { "RIGHT", RIGHT_IN1, RIGHT_IN2, RIGHT_MOTOR_FORWARD_SIGN, RIGHT_ENCODER_FORWARD_SIGN,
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

void twistToWheelRPM(float v, float w, float& rpmL, float& rpmR) {
  const float circ = PI * WHEEL_DIAMETER_M;
  rpmL = (v - w * TRACK_WIDTH_M * 0.5f) / circ * 60.0f;
  rpmR = (v + w * TRACK_WIDTH_M * 0.5f) / circ * 60.0f;
  float biggest = max(fabsf(rpmL), fabsf(rpmR));
  if (biggest > MAX_WHEEL_RPM) { float k = MAX_WHEEL_RPM / biggest; rpmL *= k; rpmR *= k; }
  if (fabsf(rpmL) < MIN_WHEEL_RPM) rpmL = 0;
  if (fabsf(rpmR) < MIN_WHEEL_RPM) rpmR = 0;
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

// ==================================================
// 8. STATE
// ==================================================

RunState state = ST_IDLE;
unsigned long stateSinceMs = 0;
unsigned long countdownMs = 0;

float irRaw[3] = { 0, 0, 0 };
float irDark[3] = { 0, 0, 0 };          // 0 = white .. 1 = black
float lastV = 0, lastW = 0;
bool  irIsBlack[3] = { false, false, false };
unsigned long lastBlackMs[3] = { 0, 0, 0 };
unsigned long lastAnyBlackMs = 0;
unsigned long lastIrUs = 0;

float lineErr = 0, lineDErr = 0;
bool  lineFirst = true;
int   lastSide = 0;                     // +1 line was to the left, -1 right
unsigned long lastSideMs = 0;

float cornerHeading = 0;
int   cornerDir = 1;
int   cornerPhase = 0;
unsigned long cornerStartMs = 0;
unsigned int cornersTaken = 0;

bool verbose = false, irStream = false;
unsigned long lastSample = 0, lastIrPrintMs = 0, lastGestureCheck = 0, lastGestureUseMs = 0;
bool apdsOk = false;

void setState(RunState s) {
  state = s;
  stateSinceMs = millis();
}

// ==================================================
// 9. IR
// ==================================================

void sampleIR() {
  unsigned long nowMs = millis();
  for (int i = 0; i < 3; i++) {
    int r = analogRead(IR_PIN[i]);
    irRaw[i] += IR_FILTER * (r - irRaw[i]);
    float span = (float)(IR_BLACK[i] - IR_WHITE[i]);
    float d = (span > 1.0f) ? (irRaw[i] - IR_WHITE[i]) / span : 0.0f;
    irDark[i] = constrain(d, 0.0f, 1.0f);
    if (irIsBlack[i] && irDark[i] < IR_BLACK_OFF) irIsBlack[i] = false;
    else if (!irIsBlack[i] && irDark[i] > IR_BLACK_ON) irIsBlack[i] = true;
    if (irIsBlack[i]) { lastBlackMs[i] = nowMs; lastAnyBlackMs = nowMs; }
  }
}

bool anyBlack() { return irIsBlack[0] || irIsBlack[1] || irIsBlack[2]; }

const char* stateName() {
  switch (state) {
    case ST_IDLE: return "IDLE";
    case ST_COUNTDOWN: return "COUNTDOWN";
    case ST_FOLLOW: return "FOLLOW";
    case ST_CORNER: return "CORNER";
    case ST_GAVE_UP: return "GAVE_UP";
    default: return "FAULT";
  }
}

// One debug line: raw | darkness | pos | command | wheel targets | state
// pos < 0 = line is to the LEFT (car should turn left, w > 0)
void printIR() {
  Serial.print("raw ");
  for (int i = 0; i < 3; i++) { Serial.print((int)irRaw[i]); Serial.print(i < 2 ? "," : ""); }
  Serial.print(" | dark ");
  for (int i = 0; i < 3; i++) { Serial.print(irDark[i], 2); Serial.print(i < 2 ? "," : ""); }
  Serial.print(" ");
  for (int i = 0; i < 3; i++) Serial.print(irIsBlack[i] ? "B" : "w");
  Serial.print(" | pos ");
  Serial.print(lineErr, 2);
  Serial.print(" | v ");
  Serial.print(lastV, 2);
  Serial.print(" w ");
  Serial.print(lastW, 2);
  Serial.print(lastW > 0.05f ? " (LEFT)" : lastW < -0.05f ? " (RIGHT)" : " (straight)");
  Serial.print(" | rpm L,R ");
  Serial.print(wheelL.target, 0); Serial.print(","); Serial.print(wheelR.target, 0);
  Serial.print(" | ");
  Serial.println(stateName());
}

// ==================================================
// 11. START / STOP
// ==================================================

void resetLine() {
  lineErr = 0; lineDErr = 0; lineFirst = true; lastSide = 0;
}

void requestStart(const char* source, unsigned long delayMs) {
  resetLine();
  countdownMs = delayMs;
  setState(ST_COUNTDOWN);
  Serial.print("# START (");
  Serial.print(source);
  Serial.println("): waits for the middle sensor on black, then counts down");
}

void stopRun(const char* source) {
  bool wasRunning = (state != ST_IDLE);
  hardStop();
  setState(ST_IDLE);
  if (wasRunning) {
    Serial.print("# STOP (");
    Serial.print(source);
    Serial.print("), corners taken: ");
    Serial.println(cornersTaken);
  }
}

void toggleRun(const char* source) {
  if (state == ST_IDLE || state == ST_GAVE_UP || state == ST_FAULT) requestStart(source, RESTART_DELAY_MS);
  else stopRun(source);
}

void checkGesture() {
  if (!apdsOk || !GESTURE_ENABLED) return;
  if (millis() - lastGestureCheck < 20) return;
  lastGestureCheck = millis();
  if (!APDS.gestureAvailable()) return;
  int g = APDS.readGesture();
  if (g != GESTURE_UP && g != GESTURE_DOWN && g != GESTURE_LEFT && g != GESTURE_RIGHT) return;
  if (millis() - lastGestureUseMs < GESTURE_COOLDOWN_MS) return;
  lastGestureUseMs = millis();
  toggleRun("swipe");
}

// ==================================================
// 12. LINE LOGIC  -> [v, w]
// ==================================================

float headingStep(float dt) {
  const float mPerRev = PI * WHEEL_DIAMETER_M;
  return (wheelR.rpm - wheelL.rpm) * mPerRev / 60.0f * dt / TRACK_WIDTH_M;
}

// Which way did the line go? In order: CORNER_PLAN if set; the outer sensor
// that saw black last (works when the car reaches the corner slightly
// angled); the side the line drifted to recently; CORNER_DEFAULT_DIR.
// A square corner met head-on gives no clue, so a wrong first guess is
// normal: the car then sweeps back the other way and finds the line.
void beginCorner(unsigned long now) {
  long diff = (long)(lastBlackMs[0] - lastBlackMs[2]);   // > 0: left saw black later
  const char* why;
  char planned = (cornersTaken < strlen(CORNER_PLAN)) ? CORNER_PLAN[cornersTaken] : 0;
  if (planned == 'L' || planned == 'l')      { cornerDir = +1; why = "corner plan"; }
  else if (planned == 'R' || planned == 'r') { cornerDir = -1; why = "corner plan"; }
  else if (diff >= (long)SIDE_MIN_DIFF_MS)       { cornerDir = +1; why = "left sensor saw the line last"; }
  else if (diff <= -(long)SIDE_MIN_DIFF_MS) { cornerDir = -1; why = "right sensor saw the line last"; }
  else if (lastSide != 0 && now - lastSideMs < LAST_SIDE_MEMORY_MS) {
    cornerDir = lastSide; why = "line drifted that way";
  } else { cornerDir = CORNER_DEFAULT_DIR; why = "no clue, default"; }

  cornerHeading = 0;
  cornerPhase = 0;
  cornerStartMs = now;
  setState(ST_CORNER);
  Serial.print("# Line ended -> turning ");
  Serial.print(cornerDir > 0 ? "LEFT (" : "RIGHT (");
  Serial.print(why);
  Serial.print(", L-R diff ");
  Serial.print(diff);
  Serial.println(" ms)");
}

void lineStep(float dt, unsigned long now, float& v, float& w) {
  v = 0; w = 0;
  switch (state) {
    case ST_COUNTDOWN:
      if (!irIsBlack[1]) { stateSinceMs = now; return; }    // wait until on the line
      if (now - stateSinceMs >= countdownMs) {
        setState(ST_FOLLOW);
        Serial.println("# GO");
      }
      return;

    case ST_CORNER: {
      if (anyBlack()) {
        cornersTaken++;
        Serial.print("# Line found after ");
        Serial.print(fabsf(cornerHeading) * 180.0f / PI, 0);
        Serial.println(" deg -> following");
        setState(ST_FOLLOW);
        resetLine();
        lineStep(dt, now, v, w);
        return;
      }
      cornerHeading += headingStep(dt);
      float turned = cornerHeading * cornerDir;            // + = toward the guessed side
      if (cornerPhase == 0 && turned >= CORNER_FIRST_DEG * PI / 180.0f) {
        cornerPhase = 1;
        Serial.println("# Not that way, turning the other way");
      }
      if ((cornerPhase == 1 && turned <= -CORNER_SECOND_DEG * PI / 180.0f) ||
          now - cornerStartMs > CORNER_TIMEOUT_MS) {
        hardStop();
        setState(ST_GAVE_UP);
        Serial.println("# Line not found -> stopped. Put the car on the line and swipe (or send a).");
        return;
      }
      w = (cornerPhase == 0 ? cornerDir : -cornerDir) * CORNER_W;
      return;
    }

    case ST_FOLLOW: {
      if (!anyBlack()) {
        if (now - lastAnyBlackMs >= LOST_CONFIRM_MS) { beginCorner(now); return; }
        v = LINE_V_MIN;      // tiny gap: creep straight
        return;
      }
      // weighted average of darkness: x = -1 (left), 0 (middle), +1 (right)
      const float xPos[3] = { -1.0f, 0.0f, 1.0f };
      float sum = 0, wsum = 0;
      for (int i = 0; i < 3; i++) {
        float d = max(0.0f, irDark[i] - IR_NOISE_FLOOR);
        sum += d * xPos[i];
        wsum += d;
      }
      float pos = (wsum > 0) ? sum / wsum : lineErr;
      pos = constrain(pos + LINE_CENTER_TRIM, -1.0f, 1.0f);

      float dp = lineFirst ? 0.0f : (pos - lineErr) / dt;
      lineDErr = lineFirst ? 0.0f : 0.7f * lineDErr + 0.3f * dp;
      lineFirst = false;
      lineErr = pos;
      if (fabsf(pos) > 0.15f) { lastSide = (pos < 0) ? 1 : -1; lastSideMs = now; }   // +1 = line on the left

      // line to the right (pos > 0) -> turn right (w < 0)
      w = constrain(-(LINE_KP * pos + LINE_KD * lineDErr), -LINE_MAX_W, LINE_MAX_W);
      float slow = LINE_SLOWDOWN * min(fabsf(pos), 1.0f);
      v = max(LINE_V * (1.0f - slow), LINE_V_MIN);
      return;
    }

    default:
      return;
  }
}

// ==================================================
// 13. CONTROL STEP
// ==================================================

void controlStep(float desL, float desR, float dt, unsigned long stepMs) {
  noInterrupts();
  long cl = leftCount, cr = rightCount;
  interrupts();
  measureWheel(wheelL, cl, dt);
  measureWheel(wheelR, cr, dt);

  bool moving = (state == ST_FOLLOW || state == ST_CORNER);
  if (!moving) {
    if (wheelL.duty || wheelR.duty || wheelL.target != 0 || wheelR.target != 0) hardStop();
    return;
  }

  float step = RAMP_RPM_PER_S * dt;
  wheelL.target = rampTowards(wheelL.target, desL, step);
  wheelR.target = rampTowards(wheelR.target, desR, step);

  bool okL = computeWheel(wheelL, dt, stepMs);
  bool okR = computeWheel(wheelR, dt, stepMs);
  if (!okL || !okR) {
    Serial.print("# FAULT: ");
    Serial.print(!okL ? "LEFT" : "RIGHT");
    Serial.print(" wheel ");
    Serial.print(faultReason);
    Serial.println(" -> stopped. Swipe or send a to restart.");
    hardStop();
    setState(ST_FAULT);
    return;
  }

  if (wheelL.target != 0 && fabsf(wheelL.target - wheelR.target) < 0.5f) {
    float diff = (wheelR.rpm * wheelR.dir) - (wheelL.rpm * wheelL.dir);
    float corr = constrain(K_SYNC * diff, -20.0f, 20.0f);
    wheelL.duty = constrain((int)(wheelL.duty + corr), 0, MAX_PWM);
    wheelR.duty = constrain((int)(wheelR.duty - corr), 0, MAX_PWM);
  }

  driveMotor(wheelL.in1, wheelL.in2, wheelL.duty * wheelL.dir * wheelL.motorSign);
  driveMotor(wheelR.in1, wheelR.in2, wheelR.duty * wheelR.dir * wheelR.motorSign);

  if (verbose) {
    Serial.print(millis());
    Serial.print(",");  Serial.print(wheelL.target, 1);
    Serial.print(",");  Serial.print(wheelR.target, 1);
    Serial.print(",");  Serial.print(wheelL.rpm, 1);
    Serial.print(",");  Serial.print(wheelR.rpm, 1);
    Serial.print(",");  Serial.print(lineErr, 2);
    Serial.print(",");  Serial.println(stateName());
  }
}

// ==================================================
// 14. LEDS
// ==================================================

void updateLEDs() {
  digitalWrite(LED_BUILTIN, LOW);
  switch (state) {
    case ST_IDLE:      setRGB(false, false, ledBlink(1000)); break;                 // slow blue
    case ST_COUNTDOWN: if (irIsBlack[1]) setRGB(false, ledBlink(250), false);       // green blink
                       else setRGB(ledBlink(500), ledBlink(500), false);            // yellow: not on line
                       break;
    case ST_FOLLOW:    setRGB(false, true, false); break;                           // green
    case ST_CORNER:    setRGB(false, true, true); break;                            // cyan
    case ST_GAVE_UP:   setRGB(ledBlink(400), false, ledBlink(400)); break;          // magenta blink
    case ST_FAULT:     setRGB(ledBlink(300), false, false); break;                  // red blink
    default: break;
  }
}

// ==================================================
// 15. SERIAL
// ==================================================

void printHelp() {
  Serial.println("# a = start/stop   s = stop   i = IR readings on/off   v = wheel log on/off");
  Serial.println("# i = live debug: raw | darkness | pos (-1 left..+1 right) | v w | wheel rpm | state");
  Serial.println("# Type IR_WHITE / IR_BLACK readings in section 3.");
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    switch (c) {
      case 'a': case 'A': toggleRun("serial"); break;
      case 's': case 'S': stopRun("serial"); break;
      case 'i': case 'I': irStream = !irStream; Serial.println(irStream ? "# IR stream ON" : "# IR stream OFF"); break;
      case 'v': case 'V': verbose = !verbose;
        Serial.println(verbose ? "# log: ms,tgtL,tgtR,rpmL,rpmR,e,state" : "# log OFF"); break;
      case 'h': case 'H': case '?': printHelp(); break;
      default: break;
    }
  }
}

// ==================================================
// 16. SETUP / LOOP
// ==================================================

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 1500) { }   // don't block on battery

  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LEDR, OUTPUT); pinMode(LEDG, OUTPUT); pinMode(LEDB, OUTPUT);
  setRGB(false, false, false);

  pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  analogWriteResolution(8);
  hardStop();

  analogReadResolution(12);
  for (int i = 0; i < 3; i++) {
    pinMode(IR_PIN[i], INPUT);
    irRaw[i] = analogRead(IR_PIN[i]);
  }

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
  Serial.println(apdsOk ? "# Gesture sensor OK: swipe over the board to start/stop"
                        : "# WARNING: gesture sensor not found, use serial a/s");

  Serial.println("# MECH 368 line follower");
  printHelp();

  setState(ST_IDLE);
  if (START_ON_POWER_UP) requestStart("power-up", START_DELAY_MS);
  lastSample = millis();
}

void loop() {
  unsigned long nowUs = micros();
  if (nowUs - lastIrUs >= IR_PERIOD_US) {
    lastIrUs = nowUs;
    sampleIR();
  }

  handleSerial();
  checkGesture();

  unsigned long now = millis();

  if (irStream && now - lastIrPrintMs >= 100) {
    lastIrPrintMs = now;
    printIR();
  }

  if (now - lastSample >= SAMPLE_MS) {
    unsigned long stepMs = now - lastSample;
    float dt = stepMs * 0.001f;
    lastSample = now;

    float v = 0, w = 0, desL = 0, desR = 0;
    lineStep(dt, now, v, w);
    lastV = v;
    lastW = w;
    twistToWheelRPM(v, w, desL, desR);
    controlStep(desL, desR, dt, stepMs);
  }

  updateLEDs();
}
