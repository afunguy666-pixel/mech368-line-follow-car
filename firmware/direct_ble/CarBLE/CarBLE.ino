// MECH 368 direct-wired Nano 33 BLE Sense Rev2, car / BLE peripheral.
#include <ArduinoBLE.h>
#include <Arduino_APDS9960.h>
#include <mbed.h>
#include "DriveGate.h"
#include "Wheels.h"

// Enable only after fitting and measuring the divider and marking the D8 LED.
constexpr bool batteryWired = false;
constexpr float divider = 3.2f;   // 22k from pack to A7, 10k A7 to GND
constexpr int lowMv = 4400;       // example for four cells, verify under load
uint16_t batteryMv = 0;
bool lowBattery = false;

BLEService service(radio::service);
// One extra byte and variable length let the parser reject truncated/oversize writes.
BLECharacteristic commandChar(radio::commands, BLEWrite | BLEWriteWithoutResponse,
                              radio::cmdSize+1, false);
BLECharacteristic reportChar(radio::reports, BLERead | BLENotify, radio::statusSize, true);

drive::Gate gate;
rtos::Mutex guard;
rtos::Thread motor(osPriorityAboveNormal, 4096);
bool apdsOK = false, verbose = false;

// No BLE, I2C, or serial calls while holding guard. The motor thread can
// expire a command even if the main loop is waiting on the radio or a sensor.
void motorTask() {
  MotorLoop control;
  control.previous=millis();
  for (;;) {
    guard.lock();
    const uint32_t now = millis();
    control.step(gate,now);
    digitalWrite(LED_BUILTIN, !gate.live && (now/100)%2 ? HIGH : LOW);
    guard.unlock();
    rtos::ThisThread::sleep_for(std::chrono::milliseconds(5));
  }
}

void onConnect(BLEDevice) {
  guard.lock(); gate.link(true); guard.unlock();
}
void onDisconnect(BLEDevice) {
  guard.lock(); gate.link(false); guard.unlock();
  BLE.advertise();
}
void onCommand(BLEDevice, BLECharacteristic c) {
  const int n=c.valueLength();
  const uint8_t* bytes=c.value();
  guard.lock();
  gate.receive(millis(), bytes, n);
  guard.unlock();
}

void checkGesture() {
  static uint32_t last=0;
  if (!apdsOK || millis()-last<15) return;
  last=millis();
  // Read even while driving so an earlier swipe cannot wait in the FIFO.
  if (!APDS.gestureAvailable()) return;
  int g=APDS.readGesture();
  if (g==GESTURE_UP || g==GESTURE_DOWN || g==GESTURE_LEFT || g==GESTURE_RIGHT) {
    guard.lock(); gate.gesture(millis()); guard.unlock();
  }
}

void battery() {
  static uint32_t last=0;
  if (!batteryWired || millis()-last<200) return;
  last=millis();
  float mv=analogRead(A7)*(3300.0f*divider/4095.0f);
  batteryMv=uint16_t(batteryMv ? 0.8f*batteryMv+0.2f*mv : mv);
  if (batteryMv<lowMv) lowBattery=true;
  if (batteryMv>lowMv+200) lowBattery=false;
  digitalWrite(8,lowBattery?HIGH:LOW);
}

void report() {
  static uint32_t sent=0, printed=0;
  static uint8_t previous=255;
  guard.lock();
  drive::Gate state=gate;
  const float l=wheelL.rpm, r=wheelR.rpm;
  const int pwmL=wheelL.duty*wheelL.dir, pwmR=wheelR.duty*wheelR.dir;
  const char* reason=faultReason;
  guard.unlock();
  const uint32_t now=millis();
  uint8_t flags=state.flags() | (lowBattery ? radio::Low : 0);
  digitalWrite(LEDR, state.latched || state.fault || !apdsOK ? LOW : HIGH);
  digitalWrite(LEDG, state.armed ? LOW : HIGH);
  digitalWrite(LEDB, !state.armed && !state.latched && !state.fault && apdsOK ? LOW : HIGH);
  if (state.connected && (flags!=previous || now-sent>=80)) {
    uint8_t b[radio::statusSize]={radio::version,flags};
    radio::put(b+2,state.seq);
    radio::put(b+4,batteryMv);
    reportChar.writeValue(b,sizeof b);
    sent=now;
  }
  if (Serial && (flags!=previous || (verbose && now-printed>=200))) {
    Serial.print(state.latched?"ESTOP":state.fault?"WHEEL FAULT":!state.live?"LINK LOST":
                 state.armed?"READY":"LEVEL REMOTE");
    Serial.print(" v_mm/s="); Serial.print(state.v);
    Serial.print(" w_mrad/s="); Serial.print(state.w);
    Serial.print(" rpm L/R="); Serial.print(l,1); Serial.print('/'); Serial.print(r,1);
    Serial.print(" pwm L/R="); Serial.print(pwmL); Serial.print('/'); Serial.print(pwmR);
    if (state.fault) { Serial.print(" "); Serial.print(reason); }
    Serial.print(" battery_mV="); Serial.println(batteryMv);
    printed=now;
  }
  previous=flags;
}

void setup() {
  beginWheels();
  Serial.begin(115200);
  pinMode(LED_BUILTIN,OUTPUT);
  pinMode(LEDR,OUTPUT); pinMode(LEDG,OUTPUT); pinMode(LEDB,OUTPUT);
  if (batteryWired) { analogReadResolution(12); pinMode(8,OUTPUT); digitalWrite(8,LOW); }
  apdsOK=APDS.begin();
  if (apdsOK) APDS.setGestureSensitivity(80);
  if (!apdsOK || !BLE.begin() || motor.start(motorTask)!=osOK) {
    // No motion if local recovery or the independent motor task is unavailable.
    digitalWrite(LEDR,LOW); digitalWrite(LEDG,HIGH); digitalWrite(LEDB,HIGH);
    for (;;) {
      digitalWrite(LED_BUILTIN,(millis()/100)%2);
      if (Serial) Serial.println(!apdsOK?"APDS init failed":"BLE or motor task init failed");
      delay(101);
    }
  }
  BLE.setLocalName(radio::name);
  BLE.setDeviceName(radio::name);
  BLE.setAdvertisedService(service);
  service.addCharacteristic(commandChar);
  service.addCharacteristic(reportChar);
  BLE.addService(service);
  commandChar.setEventHandler(BLEWritten,onCommand);
  BLE.setEventHandler(BLEConnected,onConnect);
  BLE.setEventHandler(BLEDisconnected,onDisconnect);
  BLE.advertise();
}

void loop() {
  BLE.poll();
  if (Serial.available()) {
    char c=Serial.read();
    if (c=='e' || c=='s') { guard.lock(); gate.stop(millis()); guard.unlock(); }
    if (c=='v') verbose=!verbose;
  }
  checkGesture();
  battery();
  report();
  delay(1);
}
