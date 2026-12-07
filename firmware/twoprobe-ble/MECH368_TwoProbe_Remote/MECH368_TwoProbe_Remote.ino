// MECH 368 two-probe line follower: BLE REMOTE (central) | Nano 33 BLE Sense Rev2
// Pairs with MECH368_TwoProbe_BLE on the car (BLE name MECH368-CAR).
//
// Buttons: each one from the pin to GND (internal pull-up, no resistor needed).
//   D2  START line following         (same as sending 1 to the car)
//   D3  STOP                          (0)
//   D4  capture WHITE (probes on the floor, off the tape)   (w)
//   D5  capture BLACK (car centred on the tape)             (b)
//   D6  recalibrate gyro (car still)                        (g)
// USB serial 115200 on the remote: type 1 0 w b g r p h, they are forwarded to the car.
// Presses while not connected are ignored (the car never starts late).
//
// RGB LED:
//   blue blinking        searching for the car
//   yellow blinking      connected, car is calibrating the gyro (keep it still)
//   blue solid           connected, car idle (ready to start)
//   green                car following the line / turning a corner
//   red blinking         car FAULT (press D6 / send g, then start again)
//   white flash          button press sent
// Orange LED_BUILTIN blinking = not connected.
#include <Arduino.h>
#include <ArduinoBLE.h>

// ---------------- BLE (must match the car) ----------------
const char* CAR_NAME = "MECH368-CAR";
#define LINE_SERVICE_UUID "a3680010-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define LINE_CMD_UUID     "a3680011-7b2c-4f1e-9d3a-5c8e0f1b2a01"
#define LINE_STATUS_UUID  "a3680012-7b2c-4f1e-9d3a-5c8e0f1b2a01"
enum BleState : uint8_t { BS_CAL = 0, BS_IDLE = 1, BS_FOLLOW = 2, BS_TURN = 3, BS_FAULT = 4 };
const uint8_t BF_WHITE_DONE = 0x01, BF_BLACK_DONE = 0x02, BF_CUSTOM_THR = 0x04, BF_CAL_REJECTED = 0x08;

// ---------------- Buttons ----------------
const int NUM_BUTTONS = 5;
const int  BUTTON_PIN[NUM_BUTTONS] = { 2,   3,   4,   5,   6   };
const char BUTTON_CMD[NUM_BUTTONS] = { '1', '0', 'w', 'b', 'g' };
const char* BUTTON_NAME[NUM_BUTTONS] = { "START", "STOP", "WHITE", "BLACK", "GYRO" };
const unsigned long DEBOUNCE_MS = 30;

bool btnStable[NUM_BUTTONS], btnLast[NUM_BUTTONS];
unsigned long btnChangeMs[NUM_BUTTONS];

// ---------------- State ----------------
BLEDevice car;
BLECharacteristic cmdChar, statusChar;
bool connected = false, scanning = false;
uint8_t carState = BS_CAL, carFlags = 0;
unsigned long flashUntil = 0;

void setRGB(bool r, bool g, bool b) {   // active LOW
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}
bool blink(unsigned long periodMs) { return (millis() % periodMs) < (periodMs / 2); }

void updateLEDs() {
  if (!connected) {
    digitalWrite(LED_BUILTIN, blink(200) ? HIGH : LOW);
    setRGB(false, false, blink(800));
    return;
  }
  digitalWrite(LED_BUILTIN, LOW);
  if (millis() < flashUntil) { setRGB(true, true, true); return; }
  switch (carState) {
    case BS_CAL:    setRGB(blink(400), blink(400), false); break;
    case BS_IDLE:   setRGB(false, false, true); break;
    case BS_FOLLOW:
    case BS_TURN:   setRGB(false, true, false); break;
    default:        setRGB(blink(300), false, false); break;   // FAULT
  }
}

// ---------------- Commands ----------------
bool sendCommand(char c) {
  if (!connected) { Serial.println("# Not connected to the car, command ignored"); return false; }
  for (int attempt = 0; attempt < 3; attempt++) {
    if (cmdChar.writeValue((uint8_t)c)) {
      Serial.print("# Sent '"); Serial.print(c); Serial.println("'");
      flashUntil = millis() + 120;
      return true;
    }
  }
  Serial.println("# Write failed 3 times, dropping the connection");
  car.disconnect();
  return false;
}

void handleButtons() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    bool v = digitalRead(BUTTON_PIN[i]);
    if (v != btnLast[i]) { btnLast[i] = v; btnChangeMs[i] = millis(); }
    if (v != btnStable[i] && millis() - btnChangeMs[i] >= DEBOUNCE_MS) {
      btnStable[i] = v;
      if (v == LOW) {   // pressed
        Serial.print("# Button "); Serial.println(BUTTON_NAME[i]);
        sendCommand(BUTTON_CMD[i]);
      }
    }
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n' || c == ' ') continue;
    sendCommand(c);
  }
}

// ---------------- Status from the car ----------------
const char* stateText(uint8_t s) {
  switch (s) {
    case BS_CAL: return "GYRO CAL (keep still)";
    case BS_IDLE: return "IDLE";
    case BS_FOLLOW: return "FOLLOW";
    case BS_TURN: return "TURN";
    default: return "FAULT";
  }
}

void applyStatus(const uint8_t* buf) {
  uint8_t oldState = carState, oldFlags = carFlags;
  carState = buf[0]; carFlags = buf[1];
  if (carState != oldState) { Serial.print("# Car: "); Serial.println(stateText(carState)); }
  if (carFlags != oldFlags) {
    Serial.print("# Calibration:");
    Serial.print(carFlags & BF_WHITE_DONE ? " white OK" : " white -");
    Serial.print(carFlags & BF_BLACK_DONE ? ", black OK" : ", black -");
    if (carFlags & BF_CUSTOM_THR) Serial.print(", new thresholds ACTIVE");
    if (carFlags & BF_CAL_REJECTED) Serial.print(", REJECTED (black too close to white)");
    Serial.println();
  }
}

void readStatus() {
  if (!statusChar || !statusChar.valueUpdated()) return;
  uint8_t buf[2];
  if (statusChar.readValue(buf, 2) == 2) applyStatus(buf);
}

// ---------------- Connection ----------------
bool connectToCar(BLEDevice dev) {
  Serial.print("# Found car "); Serial.print(dev.address()); Serial.println(", connecting...");
  if (!dev.connect()) { Serial.println("# Connect failed"); return false; }
  if (!dev.discoverAttributes()) { Serial.println("# Attribute discovery failed"); dev.disconnect(); return false; }
  cmdChar = dev.characteristic(LINE_CMD_UUID);
  statusChar = dev.characteristic(LINE_STATUS_UUID);
  if (!cmdChar || !cmdChar.canWrite()) {
    Serial.println("# Car has no command characteristic (MECH368_TwoProbe_BLE not on the car?)");
    dev.disconnect();
    return false;
  }
  if (statusChar) {
    if (statusChar.canSubscribe()) statusChar.subscribe();
    uint8_t buf[2];
    if (statusChar.canRead() && statusChar.read() && statusChar.valueLength() >= 2) {
      memcpy(buf, statusChar.value(), 2);
      carState = 0xFF; carFlags = 0xFF;   // force printout
      applyStatus(buf);
    }
  }
  car = dev;
  connected = true;
  Serial.println("# Connected. D2 start, D3 stop, D4 white, D5 black, D6 gyro.");
  return true;
}

void searchForCar() {
  if (!scanning) {
    BLE.scanForUuid(LINE_SERVICE_UUID);
    scanning = true;
    Serial.println("# Scanning for the car...");
  }
  BLEDevice dev = BLE.available();
  if (!dev) return;
  String name = dev.localName();
  if (name.length() > 0 && name != CAR_NAME) return;
  BLE.stopScan();
  scanning = false;
  if (!connectToCar(dev)) delay(200);
}

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 1500) { }

  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LEDR, OUTPUT); pinMode(LEDG, OUTPUT); pinMode(LEDB, OUTPUT);
  setRGB(false, false, false);

  for (int i = 0; i < NUM_BUTTONS; i++) {
    pinMode(BUTTON_PIN[i], INPUT_PULLUP);
    btnStable[i] = btnLast[i] = digitalRead(BUTTON_PIN[i]);
    btnChangeMs[i] = millis();
  }

  if (!BLE.begin()) {
    Serial.println("# FATAL: BLE failed to start");
    while (true) { setRGB(blink(150), false, false); }
  }
  Serial.println("# MECH 368 two-probe remote. Buttons D2-D6 to GND, or type 1 0 w b g r p h.");
}

void loop() {
  BLE.poll();
  handleSerial();
  handleButtons();

  if (!connected) {
    searchForCar();
  } else if (!car.connected()) {
    connected = false;
    Serial.println("# DISCONNECTED from car");
  } else {
    readStatus();
  }
  updateLEDs();
}
