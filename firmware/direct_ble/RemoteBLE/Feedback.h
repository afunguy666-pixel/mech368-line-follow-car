#pragma once
#include "Protocol.h"

// A radio connection alone does not prove the car is accepting commands.
// Only advancing echoes of recently transmitted sequence numbers count.
struct Feedback {
  uint16_t next=0, ack=0, firstStop=0, batteryMv=0;
  uint8_t flags=radio::Lost;
  uint32_t last=0;
  bool seen=false, pending=false;

  void reset(uint32_t now) {
    seen=false; flags=radio::Lost; last=now; batteryMv=0;
    if (pending) firstStop=next;
  }
  bool fresh(uint32_t now) const { return seen && now-last<radio::timeoutMs; }
  void requestStop() { pending=true; firstStop=next; }
  bool accept(uint32_t now,const uint8_t* b,size_t n) {
    if (n!=radio::statusSize || b[0]!=radio::version || (b[1]&radio::Lost)) return false;
    uint16_t s=radio::get(b+2);
    uint16_t age=uint16_t(next-s);
    if (!age || age>7 || (seen && !radio::newer(s,ack))) return false;
    seen=true; ack=s; last=now; flags=b[1]; batteryMv=radio::get(b+4);
    if ((flags&radio::Held) && (s==firstStop || radio::newer(s,firstStop))) pending=false;
    return true;
  }
};
