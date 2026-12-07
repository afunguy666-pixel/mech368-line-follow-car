#pragma once
#include "Protocol.h"
#include <math.h>

namespace drive {
// All timestamps use unsigned subtraction, including across millis() rollover.
struct Gate {
  bool connected=false, seen=false, live=false, armed=false, latched=false;
  bool held=false, fault=false;
  uint16_t seq=0;
  uint32_t last=0, released=0;
  int16_t v=0, w=0;

  void inhibit() { armed=false; v=w=0; }
  void link(bool up) {
    connected=up;
    seen=live=false;
    inhibit(); // Preserve the E-stop across disconnects and reconnects.
  }
  void tick(uint32_t now) {
    if (live && now-last >= radio::timeoutMs) { live=false; inhibit(); }
  }
  void stop(uint32_t now) { latched=true; released=now; inhibit(); }
  void wheelFault() { fault=true; inhibit(); }
  void gesture(uint32_t now) {
    tick(now);
    // Drain old gestures and ignore a swipe simultaneous with the stop.
    if (latched && live && !held && now-released >= 300) {
      latched=false;
      inhibit(); // A subsequent real neutral packet is still required.
    }
  }
  bool receive(uint32_t now, const uint8_t* b, size_t n) {
    using namespace radio;
    tick(now); // A late packet cannot conceal a gap between motor ticks.
    if (!connected || n!=cmdSize || b[0]!=version || b[1]>Stop) return false;
    const int16_t linear=int16_t(get(b+4)), angular=int16_t(get(b+6));
    const uint16_t next=get(b+2);
    if (linear < -maxV || linear > maxV || angular < -maxW || angular > maxW ||
        (b[1]!=Drive && (linear || angular))) return false;
    if (b[1]==Stop) stop(now); // Even a repeated stop inhibits, never extends the timeout.
    if (seen && !newer(next,seq)) return false;
    if (!live || held) released=now;
    seq=next; seen=live=true; last=now;
    held=b[1]==Stop;
    if (latched || b[1]!=Drive) { inhibit(); return true; }
    if (!linear && !angular) { armed=true; fault=false; }
    if (armed) { v=linear; w=angular; }
    return true;
  }
  uint8_t flags() const {
    return (latched?radio::Latched:0) | (!armed?radio::Waiting:0) |
           (fault?radio::Fault:0) | (!live?radio::Lost:0) | (held?radio::Held:0);
  }
};

inline void wheelRPM(int16_t v, int16_t w, float& left, float& right) {
  // Measured track 80 mm, diameter 44 mm. Positive yaw turns left.
  const float turn = w * 0.040f;
  const float factor = 60.0f / (3.14159265f * 44.0f);
  left = (v-turn)*factor;
  right = (v+turn)*factor;
  const float peak = fmaxf(fabsf(left),fabsf(right));
  if (peak > 100) { left *= 100/peak; right *= 100/peak; }
  if (fabsf(left)<8) left=0;
  if (fabsf(right)<8) right=0;
}
}
