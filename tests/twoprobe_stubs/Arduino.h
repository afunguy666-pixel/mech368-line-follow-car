#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <sstream>
#include <vector>

using std::max;
using std::min;
constexpr double PI = 3.14159265358979323846;
constexpr int A0 = 14, A1 = 15, A2 = 16, A3 = 17, A6 = 20, A7 = 21;
constexpr int LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2, CHANGE = 3;
constexpr int LED_BUILTIN = 13;
template<class T, class L, class H> T constrain(T x, L lo, H hi) {
  return std::clamp(x, T(lo), T(hi));
}

inline unsigned long mockMillis = 0;
inline unsigned long millis() { return mockMillis; }
inline unsigned long micros() { return mockMillis * 1000UL; }
inline void delay(unsigned long delta) { mockMillis += delta; }

inline int adc[32] = {}, bridge[32] = {}, pins[32] = {};
inline void (*interruptHandlers[32])() = {};
inline int analogRead(int pin) { return adc[pin]; }
inline void analogWrite(int pin, int value) { bridge[pin] = value; }
inline int digitalRead(int pin) { return pins[pin]; }
inline void digitalWrite(int pin, int value) { pins[pin] = value; }
inline void analogReadResolution(int) {}
inline void analogWriteResolution(int) {}
inline void pinMode(int, int) {}
inline int digitalPinToInterrupt(int pin) { return pin; }
inline void attachInterrupt(int pin, void (*handler)(), int) { interruptHandlers[pin] = handler; }
inline void noInterrupts() {}
inline void interrupts() {}

struct MockSerial {
  std::deque<uint8_t> rx;
  std::vector<uint8_t> tx;
  bool connected = true;
  unsigned txLimit = 64;
  operator bool() const { return connected; }
  void begin(unsigned long) {}
  int available() const { return int(rx.size()); }
  int availableForWrite() const { return int(txLimit); }
  int read() {
    if (rx.empty()) return -1;
    int byte = rx.front();
    rx.pop_front();
    return byte;
  }
  void send_nb(const uint8_t* bytes, uint32_t size, uint32_t* accepted) {
    *accepted = min<uint32_t>(size, txLimit);
    tx.insert(tx.end(), bytes, bytes + *accepted);
  }
  template<class T> void print(T value) {
    std::ostringstream stream;
    stream << value;
    auto text = stream.str();
    tx.insert(tx.end(), text.begin(), text.end());
  }
  void print(double value, int) { print(value); }
  void println() { tx.push_back('\n'); }
  template<class... Args> void println(Args... args) { print(args...); println(); }
};
inline MockSerial Serial;
