// Exercise the production transport with a bounded fake USB endpoint.
// Python sends one line per action and decodes the emitted wire bytes.
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include "HostLink.h"
#include "Params.h"

unsigned stops = 0, legacyStarts = 0;

bool isStopped() { return true; }

void legacyCommand(char ch) {
  if (ch == '1' || ch == 'a' || ch == 'A') ++legacyStarts;
}

void controlCommand(uint8_t cmd, uint32_t seq, const uint8_t*, uint16_t) {
  if (cmd == 0x11 || cmd == 0x12) ++stops;
  char details[96];
  snprintf(details, sizeof(details), "{\"stops\":%u,\"legacy_starts\":%u}", stops, legacyStarts);
  finishCommand(cmd, seq, 0, details);
}

int main() {
  int32_t initial[PARAM_END];
  defaultParams(initial);
  if (applyParams(initial) != 0) return 2;

  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream input(line);
    std::string action;
    input >> action;
    if (action == "rx") {
      unsigned byte;
      while (input >> std::hex >> byte) Serial.rx.push_back(uint8_t(byte));
    } else if (action == "limit") {
      input >> Serial.txLimit;
    } else if (action == "time") {
      input >> mockMillis;
    } else if (action == "poll") {
      unsigned loops;
      input >> loops;
      while (loops--) pollHost();
    } else if (action == "sample") {
      uint8_t data[72] = {};
      unsigned id;
      input >> id;
      data[4] = uint8_t(id);
      reportTelemetry(data);
    } else if (action == "event") {
      reportEvent(3, "{\"direction\":\"right\"}");
    } else if (action == "check_stop") {
      if (!stops) return 3;
    } else {
      return 4;
    }
    for (uint8_t byte : Serial.tx)
      std::cout << std::hex << std::setfill('0') << std::setw(2) << unsigned(byte);
    Serial.tx.clear();
    std::cout << '\n';
  }
  return 0;
}
