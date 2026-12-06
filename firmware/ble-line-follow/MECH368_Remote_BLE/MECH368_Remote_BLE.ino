// ==================================================
// MECH 368 - REMOTE CONTROLLER (BLE CENTRAL)
// Arduino Nano 33 BLE Sense Rev2
//
// Tilt steering from the on-board IMU (BMI270):
//   pitch (tilt forward / back)  -> linear velocity  v  [m/s]
//   roll  (tilt left / right)    -> angular velocity w  [rad/s]
// Sends [v, w] to the car 20 times per second.
//
// E-stop (any of these):
//   - cover this board's APDS9960 sensor with a finger
//   - push button from D2 to GND (optional, if you wire one)
//   - send 'e' in the Serial Monitor
// The car then stays stopped until someone waves a hand over the
// CAR's gesture sensor, and the remote is held level again.
//
// LEDs:
//   orange LED_BUILTIN flashing  = not connected to the car
//   RGB blue blinking            = searching for the car
//   RGB blue solid               = connected, hold the remote level to arm
//   RGB green                    = driving
//   RGB red solid                = car is E-stopped (wave over the car)
//   RGB red blinking             = car reported a fault (level remote to re-arm)
//   RGB yellow (red+green)       = car battery low (if battery monitor enabled)
//   RGB cyan                     = car is in line-follow mode
//   RGB cyan blinking            = car lost the line (searching or stopped)
//
// Line-follow mode on the car: press a button wired from D3 to GND
// (or send 'a' in the Serial Monitor) to start / stop it. Tilting the
// remote while the car follows the line = manual override; level it again
// and the car goes back to following the line.
//
// Libraries (Library Manager): ArduinoBLE, Arduino_BMI270_BMM150, Arduino_APDS9960
// Board: Arduino Mbed OS Nano Boards > Arduino Nano 33 BLE
// ==================================================

#include <Arduino.h>
#include <math.h>
#include <ArduinoBLE.h>
#include <Arduino_BMI270_BMM150.h>
#include <Arduino_APDS9960.h>

// ==================================================
// 1. BLE SETTINGS (must match the car sketch)
// ==================================================

const char* CAR_NAME = "MECH368-CAR";

#define CAR_SERVICE_UUID   "a3680001-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define CMD_CHAR_UUID      "a3680002-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define STATUS_CHAR_UUID   "a3680003-7b2c-4f1e-9d3a-5c8e0f1b2a01"

const int CMD_LEN = 7;          // v, w, e-stop count, seq, line-mode toggle count
const int STATUS_LEN = 4;
const uint8_t ST_ESTOP        = 0x01;
const uint8_t ST_WAIT_NEUTRAL = 0x02;
const uint8_t ST_BATT_LOW     = 0x04;
const uint8_t ST_FAULT        = 0x08;
const uint8_t ST_FAILSAFE     = 0x10;
const uint8_t ST_LINE         = 0x20;
const uint8_t ST_LINE_LOST    = 0x40;

const unsigned long SEND_PERIOD_MS = 50;      // 20 Hz, well inside the 500 ms timeout

// ==================================================
// 2. TILT -> VELOCITY MAPPING
// ==================================================
// Hold the board flat, components facing up, USB plug pointing at you.
// Send 't' in the Serial Monitor to watch roll/pitch/v/w live.
// Tilt the far edge DOWN: v must go positive. Tilt LEFT: w must go positive.
// If a sign is wrong, flip it here. If they are swapped, set SWAP_AXES.

const bool  SWAP_AXES  = false;
const float PITCH_SIGN = 1.0f;
const float ROLL_SIGN  = 1.0f;

const float DEADBAND_DEG = 8.0f;     // flat-ish = stop
const float FULL_DEG     = 35.0f;    // tilt for full speed

const float MAX_V = 0.25f;           // m/s at full pitch
const float MAX_W = 3.0f;            // rad/s at full roll

const float TILT_FILTER = 0.3f;      // 0..1, higher = faster response
const float MIN_AZ_G = 0.3f;         // board tipped past ~70 deg -> send stop

// ==================================================
// 3. E-STOP INPUTS
// ==================================================

const bool ESTOP_BUTTON_ENABLED = true;
const int  ESTOP_BUTTON_PIN = 2;          // button to GND, uses internal pull-up

const bool ESTOP_PROXIMITY_ENABLED = true;
const int  PROX_COVERED = 15;             // readProximity(): 0 = touching, 255 = nothing near
const unsigned long PROX_HOLD_MS = 150;   // must be covered this long

const unsigned long ESTOP_LOCKOUT_MS = 1000;

// Line-follow mode button (to GND, internal pull-up)
const bool MODE_BUTTON_ENABLED = true;
const int  MODE_BUTTON_PIN = 3;
const unsigned long MODE_LOCKOUT_MS = 800;

// ==================================================
// 4. STATE
// ==================================================

BLEDevice car;
BLECharacteristic cmdChar;
BLECharacteristic statusChar;
bool connected = false;

float rollF = 0, pitchF = 0, azLast = 1;
bool imuOk = false;
bool apdsOk = false;

uint8_t estopCount = 0;
unsigned long lastEstopMs = 0;
unsigned long proxCoveredSince = 0;
bool lastButton = HIGH;

uint8_t modeCount = 0;
unsigned long lastModeMs = 0;
bool lastModeButton = HIGH;

uint8_t seq = 0;
uint8_t carFlags = ST_WAIT_NEUTRAL;
uint16_t carBattMv = 0;
unsigned long lastSendMs = 0;
int writeFailures = 0;

bool telemetry = false;
unsigned long lastTelemetryMs = 0;

float vCmd = 0, wCmd = 0;

void sendCommand();

// ==================================================
// 5. LEDS (RGB is active LOW)
// ==================================================

void setRGB(bool r, bool g, bool b) {
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}

bool ledBlink(unsigned long periodMs) {
  return (millis() % periodMs) < (periodMs / 2);
}

void updateLEDs() {
  if (!connected) {
    digitalWrite(LED_BUILTIN, ledBlink(200) ? HIGH : LOW);   // disconnect alert
    setRGB(false, false, ledBlink(800));
    return;
  }
  digitalWrite(LED_BUILTIN, LOW);

  if (carFlags & ST_ESTOP)              setRGB(true, false, false);
  else if (carFlags & ST_FAULT)         setRGB(ledBlink(300), false, false);
  else if (carFlags & ST_WAIT_NEUTRAL)  setRGB(false, false, true);
  else if (carFlags & ST_LINE_LOST)     setRGB(false, ledBlink(300), ledBlink(300));
  else if (carFlags & ST_LINE)          setRGB(false, true, true);
  else if (carFlags & ST_BATT_LOW)      setRGB(true, true, false);
  else                                  setRGB(false, true, false);
}

// ==================================================
// 6. TILT
// ==================================================

float shapeAxis(float deg) {
  float a = fabsf(deg);
  if (a <= DEADBAND_DEG) return 0.0f;
  float x = (a - DEADBAND_DEG) / (FULL_DEG - DEADBAND_DEG);
  if (x > 1.0f) x = 1.0f;
  return (deg > 0) ? x : -x;
}

void readTilt() {
  if (!imuOk || !IMU.accelerationAvailable()) return;

  float ax, ay, az;
  IMU.readAcceleration(ax, ay, az);   // in g

  float roll  = atan2f(ay, az) * 180.0f / PI;
  float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / PI;

  rollF  += TILT_FILTER * (roll - rollF);
  pitchF += TILT_FILTER * (pitch - pitchF);
  azLast = az;
}

void computeCommand() {
  float p = SWAP_AXES ? rollF : pitchF;
  float r = SWAP_AXES ? pitchF : rollF;

  vCmd = PITCH_SIGN * shapeAxis(p) * MAX_V;
  wCmd = ROLL_SIGN  * shapeAxis(r) * MAX_W;

  // remote upside down / dropped / IMU missing -> stop
  if (!imuOk || azLast < MIN_AZ_G) {
    vCmd = 0;
    wCmd = 0;
  }
}

// ==================================================
// 7. E-STOP
// ==================================================

void fireEstop(const char* source) {
  if (millis() - lastEstopMs < ESTOP_LOCKOUT_MS) return;
  lastEstopMs = millis();
  estopCount++;
  Serial.print("# E-STOP sent (");
  Serial.print(source);
  Serial.println(")");
  if (connected) sendCommand();   // send right away, don't wait for next tick
}

void toggleLineMode(const char* source) {
  if (millis() - lastModeMs < MODE_LOCKOUT_MS) return;
  lastModeMs = millis();
  modeCount++;
  Serial.print("# Line mode toggle sent (");
  Serial.print(source);
  Serial.println(")");
  if (connected) sendCommand();
}

void checkModeButton() {
  if (!MODE_BUTTON_ENABLED) return;
  bool b = digitalRead(MODE_BUTTON_PIN);
  if (lastModeButton == HIGH && b == LOW) toggleLineMode("button");
  lastModeButton = b;
}

void checkEstopInputs() {
  if (ESTOP_BUTTON_ENABLED) {
    bool b = digitalRead(ESTOP_BUTTON_PIN);
    if (lastButton == HIGH && b == LOW) fireEstop("button");
    lastButton = b;
  }

  if (ESTOP_PROXIMITY_ENABLED && apdsOk && APDS.proximityAvailable()) {
    int prox = APDS.readProximity();
    if (prox >= 0 && prox <= PROX_COVERED) {
      if (proxCoveredSince == 0) proxCoveredSince = millis();
      if (millis() - proxCoveredSince >= PROX_HOLD_MS) fireEstop("proximity");
    } else {
      proxCoveredSince = 0;
    }
  }
}

// ==================================================
// 8. BLE
// ==================================================

void sendCommand() {
  int16_t vmm   = (int16_t)constrain(lroundf(vCmd * 1000.0f), -32000L, 32000L);
  int16_t wmrad = (int16_t)constrain(lroundf(wCmd * 1000.0f), -32000L, 32000L);

  uint8_t buf[CMD_LEN];
  memcpy(&buf[0], &vmm, 2);
  memcpy(&buf[2], &wmrad, 2);
  buf[4] = estopCount;
  buf[5] = seq++;
  buf[6] = modeCount;

  if (cmdChar.writeValue(buf, CMD_LEN)) {
    writeFailures = 0;
  } else if (++writeFailures >= 10) {
    Serial.println("# Writes failing, dropping connection");
    car.disconnect();
  }
  lastSendMs = millis();
}

void readStatus() {
  if (!statusChar || !statusChar.valueUpdated()) return;
  uint8_t buf[STATUS_LEN];
  if (statusChar.readValue(buf, STATUS_LEN) == STATUS_LEN) {
    uint8_t old = carFlags;
    carFlags = buf[0];
    carBattMv = buf[2] | (buf[3] << 8);
    if (old != carFlags) {
      Serial.print("# Car:");
      if (carFlags & ST_ESTOP)        Serial.print(" E-STOP(wave over car)");
      if (carFlags & ST_FAULT)        Serial.print(" FAULT");
      if (carFlags & ST_WAIT_NEUTRAL) Serial.print(" LEVEL-REMOTE-TO-ARM");
      if (carFlags & ST_BATT_LOW)     Serial.print(" BATTERY-LOW");
      if (carFlags & ST_FAILSAFE)     Serial.print(" NO-PACKETS");
      if (carFlags & ST_LINE)         Serial.print(" LINE-MODE");
      if (carFlags & ST_LINE_LOST)    Serial.print(" LINE-LOST");
      if (carFlags == 0)              Serial.print(" DRIVING");
      Serial.println();
    }
  }
}

bool connectToCar(BLEDevice dev) {
  Serial.print("# Found car ");
  Serial.print(dev.address());
  Serial.println(", connecting...");

  if (!dev.connect()) {
    Serial.println("# Connect failed");
    return false;
  }
  if (!dev.discoverAttributes()) {
    Serial.println("# Attribute discovery failed");
    dev.disconnect();
    return false;
  }

  cmdChar = dev.characteristic(CMD_CHAR_UUID);
  statusChar = dev.characteristic(STATUS_CHAR_UUID);

  if (!cmdChar || !cmdChar.canWrite()) {
    Serial.println("# Car has no command characteristic (wrong sketch on the car?)");
    dev.disconnect();
    return false;
  }
  if (statusChar && statusChar.canSubscribe()) {
    statusChar.subscribe();
  }

  car = dev;
  connected = true;
  writeFailures = 0;
  carFlags = ST_WAIT_NEUTRAL;
  Serial.println("# Connected. Hold the remote level to arm the car.");
  return true;
}

void searchForCar() {
  static bool scanning = false;
  if (!scanning) {
    BLE.scanForUuid(CAR_SERVICE_UUID);
    scanning = true;
    Serial.println("# Scanning for the car...");
  }

  BLEDevice dev = BLE.available();
  if (!dev) return;

  // The service UUID is the main filter. The name is checked too when the
  // scan already has it (it can arrive a moment after the UUID).
  String name = dev.localName();
  if (name.length() > 0 && name != CAR_NAME) return;   // someone else's car

  BLE.stopScan();
  scanning = false;
  if (!connectToCar(dev)) {
    delay(200);   // short back-off, scanning restarts on next loop
  }
}

// ==================================================
// 9. SERIAL
// ==================================================

void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'e' || c == 'E') fireEstop("serial");
    else if (c == 'a' || c == 'A') toggleLineMode("serial");
    else if (c == 't' || c == 'T') {
      telemetry = !telemetry;
      Serial.println(telemetry ? "# telemetry ON: roll,pitch,v,w,flags" : "# telemetry OFF");
    }
  }
}

void printTelemetry() {
  if (!telemetry || millis() - lastTelemetryMs < 200) return;
  lastTelemetryMs = millis();
  Serial.print(rollF, 1);  Serial.print(",");
  Serial.print(pitchF, 1); Serial.print(",");
  Serial.print(vCmd, 3);   Serial.print(",");
  Serial.print(wCmd, 2);   Serial.print(",0x");
  Serial.println(carFlags, HEX);
}

// ==================================================
// 10. SETUP / LOOP
// ==================================================

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 1500) { }

  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LEDR, OUTPUT);
  pinMode(LEDG, OUTPUT);
  pinMode(LEDB, OUTPUT);
  setRGB(false, false, false);

  if (ESTOP_BUTTON_ENABLED) pinMode(ESTOP_BUTTON_PIN, INPUT_PULLUP);
  if (MODE_BUTTON_ENABLED) pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);

  imuOk = IMU.begin();
  Serial.println(imuOk ? "# IMU OK" : "# WARNING: IMU failed, remote will only send stop");

  if (ESTOP_PROXIMITY_ENABLED) {
    apdsOk = APDS.begin();
    Serial.println(apdsOk ? "# APDS9960 OK (cover it to E-stop)"
                          : "# WARNING: APDS9960 failed, use button or 'e'");
  }

  if (!BLE.begin()) {
    Serial.println("# FATAL: BLE failed to start");
    while (true) {
      setRGB(ledBlink(150), false, false);
      digitalWrite(LED_BUILTIN, ledBlink(150) ? HIGH : LOW);
    }
  }

  // settle the tilt filter so the first packets are not a jump
  for (int i = 0; i < 20; i++) {
    readTilt();
    delay(10);
  }

  Serial.println("# MECH 368 remote ready. 't' = show tilt, 'e' = E-stop, 'a' = line mode on/off");
}

void loop() {
  BLE.poll();
  handleSerial();
  readTilt();
  computeCommand();
  checkEstopInputs();
  checkModeButton();

  if (!connected) {
    searchForCar();
  } else if (!car.connected()) {
    connected = false;
    vCmd = wCmd = 0;
    Serial.println("# DISCONNECTED from car");
  } else {
    readStatus();
    if (millis() - lastSendMs >= SEND_PERIOD_MS) sendCommand();
  }

  printTelemetry();
  updateLEDs();
}
