#pragma once
#include <Arduino.h>
#include "Params.h"
#include "HostLink.h"

// Both edges on both channels. Invalid two-bit transitions contribute zero.
class Measurements {
  static constexpr int pins[4] = {4, 7, 2, 3};
  static volatile uint32_t ticks[2];
  static uint8_t phase[2];
  uint32_t previous[2] = {}, strainedSince[2] = {}, last = 0;
  bool strained[2] = {}, obstacle = false;

  static uint8_t readPhase(int i) {
    return (digitalRead(pins[2*i]) << 1) | digitalRead(pins[2*i+1]);
  }
  static void edge(int i) {
    static const int8_t delta[] = {0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0};
    uint8_t next = readPhase(i);
    ticks[i] += delta[phase[i]*4 + next];
    phase[i] = next;
  }
  void checkWheel(int i, int pwm, uint32_t now) {
    int threshold = max(1, int(0.8f * min(param[FORWARD_PWM], param[MAX_PWM])));
    if (abs(pwm) < threshold || fabsf(rpm[i]) >= 5) {
      strainedSince[i] = 0;
      strained[i] = false;
      return;
    }
    if (!strainedSince[i]) strainedSince[i] = now;
    uint32_t duration = now - strainedSince[i];
    if (!strained[i] && duration >= 300) {
      strained[i] = true;
      char data[112];
      snprintf(data, sizeof(data), R"({"wheel":%d,"pwm":%d,"rpm":%.2f,"duration_ms":%lu})",
               i, pwm, rpm[i], (unsigned long)duration);
      reportEvent(6, data);
    }
  }

public:
  uint16_t peak[2] = {}, obstacles[2] = {}, battery = 0;
  float rpm[2] = {};
  double distance = 0;
  bool valid = false;

  void begin() {
    for (int pin : pins) pinMode(pin, INPUT_PULLUP);
    for (int i=0; i<2; ++i) phase[i] = readPhase(i);
    attachInterrupt(digitalPinToInterrupt(4), [](){ edge(0); }, CHANGE);
    attachInterrupt(digitalPinToInterrupt(7), [](){ edge(0); }, CHANGE);
    attachInterrupt(digitalPinToInterrupt(2), [](){ edge(1); }, CHANGE);
    attachInterrupt(digitalPinToInterrupt(3), [](){ edge(1); }, CHANGE);
    last = millis();
  }

  void update(const int* pwm) {
    uint32_t now = millis(), elapsed = now - last;
    if (elapsed < 20) return;
    last = now;
    noInterrupts();
    uint32_t current[2] = {ticks[0], ticks[1]};
    interrupts();
    double centerTurns = 0;
    for (int i=0; i<2; ++i) {
      int32_t count = int32_t(current[i] - previous[i]);
      previous[i] = current[i];
      double turns = double(count) * param[i ? RIGHT_ENCODER_SIGN : LEFT_ENCODER_SIGN]
                     / param[COUNTS_PER_REV];
      centerTurns += turns * 0.5;
      rpm[i] = turns * 60000 / elapsed;
      checkWheel(i, pwm[i], now);
    }
    valid = true;
    distance += fabs(centerTurns) * PI * param[WHEEL_DIAMETER_MM];
    obstacles[0] = analogRead(A3);
    obstacles[1] = analogRead(A6);
    int threshold = param[OBSTACLE_THRESHOLD];
    bool seen = threshold && (obstacles[0] >= threshold || obstacles[1] >= threshold);
    if (seen && !obstacle) {
      char data[96];
      snprintf(data, sizeof(data), R"({"left":%u,"right":%u,"threshold":%d})",
               unsigned(obstacles[0]), unsigned(obstacles[1]), threshold);
      reportEvent(9, data);
    }
    obstacle = seen;
    battery = param[BATTERY_FULL_SCALE_MV]
      ? uint32_t(analogRead(A7)) * param[BATTERY_FULL_SCALE_MV] / 4095 : 0;
  }
};

constexpr int Measurements::pins[4];
volatile uint32_t Measurements::ticks[2] = {};
uint8_t Measurements::phase[2] = {};
Measurements measurements;
