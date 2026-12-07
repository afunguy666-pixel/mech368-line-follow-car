// Compile this file alone. The host backend exposes both slots in this
// translation unit so the test can simulate torn writes and schema changes.
#include <cassert>
#include <cstring>
#include <iostream>
#include "../firmware/MECH368_TwoProbe/Params.cpp"

int main() {
  defaultParams(param);
  assert(!loadParams());
  assert(param[LEFT_BLACK_ON] == 3400 && param[RIGHT_BLACK_ON] == 3350);
  assert(saveParams());

  int32_t candidate[PARAM_END];
  std::memcpy(candidate, param, sizeof(param));
  candidate[FORWARD_PWM] = 120;
  candidate[LEFT_WHITE_ON] = candidate[LEFT_BLACK_ON];
  assert(applyParams(candidate) == 9);
  assert(param[FORWARD_PWM] == 80 && paramRevision == 0);
  candidate[LEFT_WHITE_ON] = 3300;
  candidate[LEFT_ENCODER_SIGN] = 0;
  assert(applyParams(candidate) == 8);
  candidate[LEFT_ENCODER_SIGN] = -1;
  candidate[RIGHT_SEARCH_DROP] = candidate[RIGHT_BLACK_ON];
  assert(applyParams(candidate) == 9);
  candidate[RIGHT_SEARCH_DROP] = 200;
  assert(applyParams(candidate) == 0 && paramRevision == 1);
  assert(saveParams());
  defaultParams(param);
  assert(loadParams() && param[FORWARD_PWM] == 120);

  // A damaged new copy must fall back to the older verified copy.
  memorySlots[1].values[FORWARD_PWM] ^= 1;
  assert(loadParams() && param[FORWARD_PWM] == 80);
  memorySlots[0].schema++;
  memorySlots[0].crc = checksum(memorySlots[0]);
  assert(!loadParams());
  assert(param[FORWARD_PWM] == 80);

  // Test the transition from generation UINT32_MAX to zero.
  memorySlots[0].schema = SCHEMA;
  memorySlots[0].generation = UINT32_MAX;
  memorySlots[0].crc = checksum(memorySlots[0]);
  assert(applyParams(candidate) == 0 && saveParams());
  assert(memorySlots[1].generation == 0);
  defaultParams(param);
  assert(loadParams() && param[FORWARD_PWM] == 120);
  std::cout << "Parameter validation, CRC recovery and generation rollover passed\n";
}
