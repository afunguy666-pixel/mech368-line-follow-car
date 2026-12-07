#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <string>

using std::max;
using std::min;
constexpr double PI = 3.14159265358979323846;
constexpr int A0 = 0, A1 = 1, A2 = 2, A3 = 3, A6 = 6, LOW = 0, HIGH = 1, INPUT = 0,
              OUTPUT = 1, INPUT_PULLUP = 2, CHANGE = 3, LEDR = 22,
              LEDG = 23, LEDB = 24, LED_BUILTIN = 13;
template<class T, class L, class H> T constrain(T x, L lo, H hi) {
  return std::clamp(x, T(lo), T(hi));
}

inline unsigned long simMs = 0;
inline int simAdc[8] = { 0, 0, 0, 4095, 4095, 4095, 4095, 4095 }; // A3, A6 obstacle pins read clear
inline int simPwm[32] = {};
inline unsigned long millis() { return simMs; }
inline unsigned long micros() { return simMs * 1000UL; }
inline void delay(unsigned long t) { simMs += t; }
inline int analogRead(int pin) { return simAdc[pin]; }
inline void analogWrite(int pin, int value) { simPwm[pin] = value; }
inline void analogReadResolution(int) {}
inline void analogWriteResolution(int) {}
inline void pinMode(int, int) {}
inline int digitalRead(int) { return 0; }
inline void digitalWrite(int, int) {}
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void noInterrupts() {}
inline void interrupts() {}

struct FakeSerial {
  std::string input, output;
  operator bool() const { return true; }
  void begin(unsigned long) {}
  int available() const { return int(input.size()); }
  int availableForWrite() const { return 512; }
  int read() {
    if (input.empty()) return -1;
    const char c = input.front();
    input.erase(0, 1);
    return c;
  }
  template<class T> void print(T value) {
    std::ostringstream s;
    s << value;
    output += s.str();
  }
  void print(uint8_t value) { print(int(value)); }
  void print(double value, int digits) {
    std::ostringstream s;
    s << std::fixed << std::setprecision(digits) << value;
    output += s.str();
  }
  void println() { output += '\n'; }
  template<class... Args> void println(Args... args) { print(args...); println(); }
};
inline FakeSerial Serial;
