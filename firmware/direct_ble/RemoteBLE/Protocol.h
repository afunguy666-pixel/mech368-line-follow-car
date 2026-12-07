#ifndef MECH368_DIRECT_PROTOCOL_H
#define MECH368_DIRECT_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>

// Keep the two sketch copies identical so each opens directly in Arduino IDE.
// New UUIDs prevent old counter-based remotes from driving this receiver.
namespace radio {
constexpr char name[] = "W368-Nano";
constexpr char service[] = "a3683101-7b2c-4f1e-9d3a-5c8e0f1b2a01";
constexpr char commands[] = "a3683102-7b2c-4f1e-9d3a-5c8e0f1b2a01";
constexpr char reports[] = "a3683103-7b2c-4f1e-9d3a-5c8e0f1b2a01";
constexpr uint32_t timeoutMs = 350;
constexpr int maxV = 230, maxW = 3000; // mm/s, mrad/s
constexpr int cmdSize = 8, statusSize = 6;
constexpr uint8_t version = 1;
enum Mode : uint8_t { Inhibit, Drive, Stop };
enum Flag : uint8_t { Latched=1, Waiting=2, Low=4, Fault=8, Lost=16, Held=32 };
inline uint16_t get(const uint8_t* b) { return b[0] | (uint16_t(b[1]) << 8); }
inline void put(uint8_t* b, uint16_t x) { b[0]=uint8_t(x); b[1]=uint8_t(x >> 8); }
inline bool newer(uint16_t a, uint16_t b) {
  const uint16_t delta = uint16_t(a-b);
  return delta != 0 && delta < 0x8000;
}
inline void encode(uint8_t* b, Mode mode, uint16_t seq, int16_t v, int16_t w) {
  b[0]=version; b[1]=mode; put(b+2,seq); put(b+4,v); put(b+6,w);
}
}
#endif
