#include "HostLink.h"
#include "Params.h"
#include <stdio.h>
#include <string.h>
#ifdef SERIAL_CDC
#include <USB/PluggableUSBSerial.h>
#endif

bool binaryMode = false;
bool telemetryEnabled = false;

namespace {
constexpr uint16_t MAX_BODY = 512;
constexpr uint16_t MAX_FRAME = MAX_BODY + 5;
constexpr uint8_t TX_CAPACITY = 24;
constexpr uint8_t STREAM_CAPACITY = 4;

uint16_t read16(const uint8_t* p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

uint32_t read32(const uint8_t* p) {
  return uint32_t(read16(p)) | (uint32_t(read16(p + 2)) << 16);
}

void put16(uint8_t* p, uint16_t v) {
  p[0] = uint8_t(v);
  p[1] = uint8_t(v >> 8);
}

void put32(uint8_t* p, uint32_t v) {
  put16(p, uint16_t(v));
  put16(p + 2, uint16_t(v >> 16));
}

uint8_t crc8(const uint8_t* bytes, uint16_t count) {
  uint8_t crc = 0;
  while (count--) {
    crc ^= *bytes++;
    for (int bit = 0; bit < 8; ++bit)
      crc = uint8_t((crc << 1) ^ ((crc & 0x80) ? 7 : 0));
  }
  return crc;
}

struct Frame {
  uint8_t bytes[MAX_FRAME];
  uint16_t size;
};

Frame tx[TX_CAPACITY], sending;
uint8_t txHead = 0, txCount = 0;
uint16_t sent = 0;
uint32_t dropped = 0;
uint8_t sample[72];
bool samplePending = false;

bool build(Frame& frame, uint8_t cmd, uint32_t seq, const uint8_t* prefix,
           uint16_t prefixSize, const char* json) {
  const size_t jsonSize = json ? strlen(json) : 0;
  const size_t length = (cmd < 0x90 ? 5 : 1) + prefixSize + jsonSize;
  if (length > MAX_BODY) return false;
  uint8_t* p = frame.bytes;
  p[0] = 0xAA;
  p[1] = 0x55;
  put16(p + 2, uint16_t(length));
  p[4] = cmd;
  unsigned offset = 5;
  if (cmd < 0x90) {
    put32(p + offset, seq);
    offset += 4;
  }
  if (prefixSize) memcpy(p + offset, prefix, prefixSize);
  if (jsonSize) memcpy(p + offset + prefixSize, json, jsonSize);
  p[4 + length] = crc8(p + 2, uint16_t(length + 2));
  frame.size = uint16_t(length + 5);
  return true;
}

void queueFrame(uint8_t cmd, uint32_t seq, const uint8_t* prefix, uint16_t size,
                const char* json = nullptr) {
  if (!binaryMode) return;
  if (txCount == TX_CAPACITY ||
      !build(tx[(txHead + txCount) % TX_CAPACITY], cmd, seq, prefix, size, json)) {
    ++dropped;
    return;
  }
  ++txCount;
}

void transmit() {
  if (!Serial) return;
  if (sent == sending.size) {
    if (txCount) {
      sending = tx[txHead];
      txHead = (txHead + 1) % TX_CAPACITY;
      --txCount;
    } else if (samplePending) {
      build(sending, 0x90, 0, sample, sizeof(sample), nullptr);
      samplePending = false;
    } else {
      return;
    }
    sent = 0;
  }
  // Arduino Mbed's ordinary USB write can block if the PC stops reading.
  uint32_t accepted = 0;
#ifdef SERIAL_CDC
  // Nano's Serial is a UART facade. The same underlying CDC endpoint
  // exposes the nonblocking primitive that the facade omits.
  _SerialUSB.send_nb(sending.bytes + sent, sending.size - sent, &accepted);
#else
  Serial.send_nb(sending.bytes + sent, sending.size - sent, &accepted);
#endif
  sent += uint16_t(accepted);
}

void protocolError(uint8_t code) {
  char json[72];
  snprintf(json, sizeof(json), "{\"code\":%u,\"t_ms\":%lu}", unsigned(code), millis());
  queueFrame(0x94, 0, nullptr, 0, json);
}

// Snapshot values at the instant of each read or mutation. A later command
// cannot change a partially transmitted table or the time it took effect.
static_assert(PARAM_END <= 32, "Extend parameter mask");
constexpr uint32_t ALL_PARAMS = (uint32_t(1) << PARAM_END) - 2;
struct ParamStream {
  uint8_t cmd;
  uint32_t seq, mask, revision, time;
  int32_t values[PARAM_END];
};
ParamStream streams[STREAM_CAPACITY];
uint8_t streamHead = 0, streamCount = 0;

void startStream(uint8_t cmd, uint32_t seq, uint32_t mask) {
  ParamStream& s = streams[(streamHead + streamCount) % STREAM_CAPACITY];
  s.cmd = cmd;
  s.seq = seq;
  s.mask = mask;
  s.revision = paramRevision;
  s.time = millis();
  memcpy(s.values, param, sizeof(s.values));
  ++streamCount;
}

void streamOne() {
  if (!streamCount || txCount >= 4) return;
  ParamStream& s = streams[streamHead];
  const bool reading = s.cmd == 0x20 || s.cmd == 0x21;
  char json[480];
  if (s.mask) {
    unsigned id = 1;
    while (!(s.mask & (uint32_t(1) << id))) ++id;
    const ParamDef& def = defs[id];
    const int step = id == LEFT_ENCODER_SIGN || id == RIGHT_ENCODER_SIGN ? 2 : 1;
    int size = snprintf(json, sizeof(json),
        "{\"t_ms\":%lu,\"param_revision\":%lu,\"params\":[{\"id\":%u,\"name\":\"%s\","
        "\"type\":\"int\",\"value\":%ld,\"min\":%ld,\"max\":%ld,\"default\":%ld,"
        "\"step\":%d,\"unit\":\"%s\",\"group\":\"%s\",\"editable\":true}]}",
        (unsigned long)s.time, (unsigned long)s.revision, id, def.name,
        (long)s.values[id], (long)def.low, (long)def.high, (long)def.initial,
        step, def.unit, def.group);
    if (size < 0 || size >= int(sizeof(json))) {
      if (reading) finishCommand(s.cmd, s.seq, 4);
      else protocolError(4);
      streamHead = (streamHead + 1) % STREAM_CAPACITY;
      --streamCount;
      return;
    }
    if (reading) {
      const uint8_t prefix[] = {s.cmd, 1};
      queueFrame(0x81, s.seq, prefix, sizeof(prefix), json);
    } else {
      queueFrame(0x93, 0, nullptr, 0, json);
    }
    s.mask &= ~(uint32_t(1) << id);
    if (s.mask) return;
  }
  if (reading) {
    snprintf(json, sizeof(json), "{\"param_revision\":%lu,\"count\":%u}",
             (unsigned long)s.revision, s.cmd == 0x20 ? unsigned(PARAM_END - 1) : 1u);
    finishCommand(s.cmd, s.seq, 0, json);
  }
  streamHead = (streamHead + 1) % STREAM_CAPACITY;
  --streamCount;
}

void clearOutput() {
  txCount = streamCount = 0;
  sent = sending.size = 0;
  samplePending = false;
  dropped = 0;
}

void revisionResult(uint8_t cmd, uint32_t seq) {
  char json[96];
  snprintf(json, sizeof(json), "{\"param_revision\":%lu,\"enabled\":%s,\"period_ms\":%ld}",
           (unsigned long)paramRevision, telemetryEnabled ? "true" : "false",
           (long)param[TELEMETRY_PERIOD_MS]);
  finishCommand(cmd, seq, 0, json);
}

void parameters(uint8_t cmd, uint32_t seq, const uint8_t* data, uint16_t n) {
  if (cmd == 0x24) {
    if (n) return finishCommand(cmd, seq, 4);
    if (!isStopped()) return finishCommand(cmd, seq, 5);
    if (!saveParams()) return finishCommand(cmd, seq, 11);
    return revisionResult(cmd, seq);
  }
  if (streamCount == STREAM_CAPACITY) return finishCommand(cmd, seq, 16);
  if (cmd == 0x20 || cmd == 0x21) {
    if (n != (cmd == 0x20 ? 0 : 2)) return finishCommand(cmd, seq, 4);
    const unsigned id = n ? read16(data) : 0;
    if (n && (!id || id >= PARAM_END)) return finishCommand(cmd, seq, 7);
    startStream(cmd, seq, n ? uint32_t(1) << id : ALL_PARAMS);
    return;
  }
  int32_t candidate[PARAM_END];
  memcpy(candidate, param, sizeof(candidate));
  uint32_t mask = 0;
  if (cmd == 0x1A) {
    if (n != 3 || data[0] > 1) return finishCommand(cmd, seq, 4);
    candidate[TELEMETRY_PERIOD_MS] = read16(data + 1);
    if (candidate[TELEMETRY_PERIOD_MS] != param[TELEMETRY_PERIOD_MS])
      mask = uint32_t(1) << TELEMETRY_PERIOD_MS;
  } else if (cmd == 0x25 || cmd == 0x26) {
    if (n) return finishCommand(cmd, seq, 4);
    if (!isStopped()) return finishCommand(cmd, seq, 5);
    if (cmd == 0x25) defaultParams(candidate);
    else if (!loadParams()) return finishCommand(cmd, seq, 11);
    mask = ALL_PARAMS;
  } else {
    unsigned count = 1;
    if (cmd == 0x23) {
      if (!n || !data[0]) return finishCommand(cmd, seq, 4);
      count = *data++;
      --n;
    }
    if (n != count * 7) return finishCommand(cmd, seq, 4);
    for (unsigned i = 0; i < count; ++i, data += 7) {
      unsigned id = read16(data);
      if (!id || id >= PARAM_END) return finishCommand(cmd, seq, 7);
      if (data[2] != 1) return finishCommand(cmd, seq, 10);
      uint32_t bit = uint32_t(1) << id;
      if (mask & bit) return finishCommand(cmd, seq, 9);
      mask |= bit;
      candidate[id] = int32_t(read32(data + 3));
      if (candidate[id] < defs[id].low || candidate[id] > defs[id].high) {
        char json[128];
        snprintf(json, sizeof(json), "{\"reason\":\"%s [%ld, %ld]\"}",
                 defs[id].name, (long)defs[id].low, (long)defs[id].high);
        return finishCommand(cmd, seq, 8, json);
      }
    }
  }
  if (mask && cmd != 0x26) {
    uint8_t code = applyParams(candidate);
    if (code) return finishCommand(cmd, seq, code);
  }
  if (cmd == 0x1A) {
    telemetryEnabled = data[0] != 0;
    if (!telemetryEnabled) samplePending = false;
  }
  if (mask) startStream(cmd, seq, mask);
  revisionResult(cmd, seq);
}

void dispatch(uint8_t cmd, uint32_t seq, const uint8_t* data, uint16_t n) {
  if (cmd >= 0x80 || !seq) return protocolError(4);
  binaryMode = true;
  queueFrame(0x80, seq, &cmd, 1);
  // Keep stop commands executable even when the receiver is backlogged.
  if (txCount >= TX_CAPACITY - 4 && cmd != 0x11 && cmd != 0x12)
    return finishCommand(cmd, seq, 16);
  if (cmd == 1) {
    if (n != 1) return finishCommand(cmd, seq, 4);
    if (data[0] != 1) return finishCommand(cmd, seq, 20);
    static const uint32_t bootId = micros();
    char json[176];
    snprintf(json, sizeof(json),
             "{\"version\":1,\"firmware\":\"MECH368_TwoProbe-PWM\",\"boot_id\":%lu,"
             "\"param_revision\":%lu,\"count\":%u}",
             (unsigned long)bootId, (unsigned long)paramRevision, unsigned(PARAM_END - 1));
    return finishCommand(cmd, seq, 0, json);
  }
  if (cmd == 2) {
    if (n > 128) return finishCommand(cmd, seq, 8);
    const char digits[] = "0123456789abcdef";
    char json[272] = "{\"hex\":\"";
    unsigned j = 8;
    for (unsigned i = 0; i < n; ++i) {
      json[j++] = digits[data[i] >> 4];
      json[j++] = digits[data[i] & 15];
    }
    strcpy(json + j, "\"}");
    return finishCommand(cmd, seq, 0, json);
  }
  if (cmd == 0x1A || (cmd >= 0x20 && cmd <= 0x26))
    return parameters(cmd, seq, data, n);
  if (cmd == 3 || (cmd >= 0x10 && cmd <= 0x19))
    return controlCommand(cmd, seq, data, n);
  finishCommand(cmd, seq, 1);
}

uint8_t rx[MAX_FRAME];
unsigned used = 0;
uint32_t lastByte = 0;
char textByte = 0;
bool discardText = false;
bool corruptInput = false;

void routeText(char ch) {
  if (corruptInput) return;
  if (discardText) {
    if (ch == '\n') discardText = false;
    return;
  }
  if (!binaryMode) {
    if (ch && strchr("10aAsSgGvVwWhH?", ch)) legacyCommand(ch);
    else if (!ch || !strchr(" \t\r\n", ch)) corruptInput = true;
    return;
  }
  if (ch == '\r') return;
  if (ch != '\n') {
    if (textByte || !strchr("10aAsSgGvVwWhH?", ch) || !ch) {
      textByte = 0;
      discardText = true;
    } else {
      textByte = ch;
    }
    return;
  }
  char command = textByte;
  textByte = 0;
  if (command == 'h' || command == 'H' || command == '?') {
    binaryMode = telemetryEnabled = false;
    clearOutput();
  }
  if (command) legacyCommand(command);
}

// Keep only potential frame prefixes. Bytes inside a rejected binary frame
// must never reach the legacy character dispatcher.
void resync() {
  unsigned next = 1;
  while (next < used && !(rx[next] == 0xAA &&
         (next + 1 == used || rx[next + 1] == 0x55))) ++next;
  used -= next;
  memmove(rx, rx + next, used);
  textByte = 0;
  discardText = false;
  corruptInput = true;
}

void parseFrames(bool expired) {
  while (used) {
    if (used >= 2 && (rx[0] != 0xAA || rx[1] != 0x55)) {
      resync();
      continue;
    }
    if (used >= 4) {
      unsigned length = read16(rx + 2);
      if (length < 5 || length > MAX_BODY) {
        protocolError(3);
        resync();
        continue;
      }
      unsigned total = length + 5;
      if (used >= total) {
        if (crc8(rx + 2, length + 2) != rx[total - 1]) {
          protocolError(2);
          resync();
          continue;
        }
        discardText = corruptInput = false;
        dispatch(rx[4], read32(rx + 5), rx + 9, length - 5);
        used -= total;
        memmove(rx, rx + total, used);
        continue;
      }
    }
    if (!expired) return;
    protocolError(4);
    resync();
  }
}
}  // namespace

void reportEvent(uint8_t id, const char* json) {
  uint8_t prefix[9];
  put32(prefix, millis());
  prefix[4] = id;
  put32(prefix + 5, paramRevision);
  queueFrame(0x91, 0, prefix, sizeof(prefix), json);
}

void reportTelemetry(const uint8_t* payload72) {
  if (!binaryMode || !telemetryEnabled) return;
  memcpy(sample, payload72, sizeof(sample));
  samplePending = true;
}

void finishCommand(uint8_t cmd, uint32_t seq, uint8_t code, const char* json) {
  if (!seq) return;
  uint8_t prefix[6] = {cmd, code};
  put32(prefix + 2, millis());
  queueFrame(0x82, seq, prefix, sizeof(prefix), json);
}

void commandProgress(uint8_t cmd, uint32_t seq, const char* json) {
  if (!seq) return;
  const uint8_t prefix[] = {cmd, 0};
  queueFrame(0x81, seq, prefix, sizeof(prefix), json);
}

void pollHost() {
  static bool connected = false;
  if (!Serial) {
    if (connected) {
      clearOutput();
      binaryMode = telemetryEnabled = false;
      used = 0;
      textByte = 0;
      discardText = corruptInput = false;
      connected = false;
    }
    return;
  }
  connected = true;
  if (millis() - lastByte >= 250) {
    if (used) parseFrames(true);
    corruptInput = false;
  }
  for (unsigned i = 0; i < 128 && Serial.available(); ++i) {
    int byte = Serial.read();
    if (byte < 0) break;
    lastByte = millis();
    if (used || byte == 0xAA) {
      textByte = 0;
      rx[used++] = uint8_t(byte);
      parseFrames(false);
    } else {
      routeText(char(byte));
    }
  }
  if (dropped && txCount < TX_CAPACITY / 2) {
    char json[96];
    snprintf(json, sizeof(json), "{\"code\":16,\"dropped\":%lu,\"t_ms\":%lu}",
             (unsigned long)dropped, millis());
    dropped = 0;
    queueFrame(0x94, 0, nullptr, 0, json);
  }
  streamOne();
  transmit();
}
