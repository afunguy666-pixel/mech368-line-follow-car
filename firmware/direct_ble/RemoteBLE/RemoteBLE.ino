// MECH 368 handheld Nano 33 BLE Sense Rev2 / BLE central.
// Port of the bench-tested remote with acknowledged stop and return-link timeout.
#include <ArduinoBLE.h>
#include <Arduino_BMI270_BMM150.h>
#include <Arduino_APDS9960.h>
#include <mbed.h>
#include <atomic>
#include "Tilt.h"
#include "Feedback.h"

Tilt tilt;
Feedback feedback;
BLEDevice car;
BLECharacteristic commands, reports;
bool connected=false, scanning=false, apdsOK=false, verbose=false;
bool button=false, covered=false, urgent=false;
uint32_t lastSend=0;
constexpr int buttonPin=2, coverThreshold=15;
constexpr uint32_t periodMs=50;
rtos::Thread indicator(osPriorityNormal,2048);
std::atomic<uint32_t> lastEcho(0);
std::atomic<bool> haveEcho(false);

// Continue flashing even during a synchronous BLE connection attempt.
void linkLED() {
  for (;;) {
    uint32_t now=millis();
    bool lost=!haveEcho.load() || now-lastEcho.load()>=radio::timeoutMs;
    digitalWrite(LED_BUILTIN,lost && (now/100)%2 ? HIGH : LOW);
    rtos::ThisThread::sleep_for(std::chrono::milliseconds(20));
  }
}

void requestStop() {
  feedback.requestStop();
  tilt.interrupt();
  urgent=true;
}

void pollInputs() {
  bool pressed=digitalRead(buttonPin)==LOW;
  if (pressed && !button) requestStop();
  button=pressed;
  if (Serial.available()) {
    char c=Serial.read();
    if (c=='e' || c=='s') requestStop();
    if (c=='z') { tilt.requestZero(); urgent=true; }
    if (c=='t') {
      verbose=!verbose;
      Serial.println(apdsOK ? "Cover sensor or press D2 for E-stop" :
                             "Proximity unavailable. Use D2 or serial e for E-stop");
    }
  }
  static bool near=false;
  static uint32_t since=0;
  if (apdsOK && APDS.proximityAvailable()) {
    int p=APDS.readProximity();
    if (p>=0) {
      bool close=p<=coverThreshold;
      if (close && !near) since=millis();
      near=close;
      bool held=near && millis()-since>=150;
      if (held && !covered) requestStop();
      covered=held;
    }
  }
  if (IMU.accelerationAvailable()) {
    float x,y,z;
    if (IMU.readAcceleration(x,y,z)) tilt.sample(millis(),x,y,z);
    else tilt.interrupt("IMU read failed");
  }
}

void search() {
  if (!scanning) scanning=BLE.scanForUuid(radio::service);
  BLEDevice dev=BLE.available();
  if (!dev || dev.localName()!=radio::name) return;
  BLE.stopScan();
  scanning=false;
  if (!dev.connect()) return;
  if (!dev.discoverAttributes()) { dev.disconnect(); return; }
  commands=dev.characteristic(radio::commands);
  reports=dev.characteristic(radio::reports);
  if (!commands || !commands.canWrite() || !reports ||
      !reports.canSubscribe() || !reports.subscribe()) {
    dev.disconnect();
    return;
  }
  car=dev;
  connected=true;
  feedback.reset(millis());
  tilt.interrupt();
  urgent=true;
}

void readReport() {
  if (!reports.valueUpdated() || reports.valueLength()!=radio::statusSize) return;
  uint8_t b[radio::statusSize];
  int n=reports.readValue(b,sizeof b);
  if (feedback.accept(millis(),b,n)) {
    lastEcho.store(feedback.last);
    haveEcho.store(true);
  }
}

void transmit() {
  uint32_t now=millis();
  if (!urgent && now-lastSend<periodMs) return;
  urgent=false;
  lastSend=now;
  radio::Mode mode=radio::Inhibit;
  if (button || covered || feedback.pending) mode=radio::Stop;
  else if (feedback.fresh(now) && tilt.ready(now)) mode=radio::Drive;
  int16_t v=mode==radio::Drive ? tilt.linear() : 0;
  int16_t w=mode==radio::Drive ? tilt.angular() : 0;
  uint8_t b[radio::cmdSize];
  radio::encode(b,mode,feedback.next,v,w);
  // A lost stop is repeated until echoed. Never block waiting for an ATT response.
  if (commands.writeValue(b,sizeof b,false)) ++feedback.next;
  static uint32_t printed=0;
  if (verbose && Serial && now-printed>=200) {
    printed=now;
    Serial.print("pitch/roll="); Serial.print(tilt.pitchDeg(),1);
    Serial.print('/'); Serial.print(tilt.rollDeg(),1);
    Serial.print(" v_mm/s="); Serial.print(v);
    Serial.print(" w_mrad/s="); Serial.print(w);
    Serial.print(" flags=0x"); Serial.print(feedback.flags,HEX);
    Serial.print(" battery_mV="); Serial.print(feedback.batteryMv);
    if (!tilt.ready(now)) { Serial.print(" "); Serial.print(tilt.stopReason(now)); }
    Serial.println();
  }
}

void lights() {
  bool red=button || covered || feedback.pending ||
           (feedback.flags & (radio::Latched|radio::Fault));
  bool green=!red && connected && feedback.fresh(millis()) &&
             !(feedback.flags & radio::Waiting) && tilt.ready(millis());
  digitalWrite(LEDR,red || (green && (feedback.flags & radio::Low)) ? LOW : HIGH);
  digitalWrite(LEDG,green ? LOW : HIGH);
  digitalWrite(LEDB,!red && !green ? LOW : HIGH);
}

void setup() {
  Serial.begin(115200);
  pinMode(buttonPin,INPUT_PULLUP);
  pinMode(LED_BUILTIN,OUTPUT);
  pinMode(LEDR,OUTPUT); pinMode(LEDG,OUTPUT); pinMode(LEDB,OUTPUT);
  apdsOK=APDS.begin();
  if (!IMU.begin() || !BLE.begin() || indicator.start(linkLED)!=osOK) {
    digitalWrite(LEDR,LOW); digitalWrite(LEDG,HIGH); digitalWrite(LEDB,HIGH);
    for (;;) {
      digitalWrite(LED_BUILTIN,(millis()/100)%2);
      if (Serial) Serial.println("Remote IMU, BLE or LED task init failed");
      delay(101);
    }
  }
}

void loop() {
  BLE.poll();
  pollInputs();
  if (!connected) search();
  else if (!car.connected() || millis()-feedback.last>=900) {
    haveEcho.store(false);
    connected=false;
    tilt.interrupt();
    if (car.connected()) car.disconnect();
    feedback.reset(millis()); // retain any unacknowledged emergency stop
  } else {
    if (feedback.seen && !feedback.fresh(millis())) tilt.interrupt("missing car feedback");
    readReport();
    transmit();
  }
  lights();
  delay(1);
}
