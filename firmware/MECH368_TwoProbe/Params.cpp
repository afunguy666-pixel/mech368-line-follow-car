#include "Params.h"
#include <stddef.h>
#include <string.h>

#ifdef ARDUINO
#include "kvstore_global_api/kvstore_global_api.h"
#include "platform/mbed_error.h"
#endif

int32_t param[PARAM_END] = {};
uint32_t paramRevision = 0;

const ParamDef defs[PARAM_END] = {
  {"", 0, 0, 0, "", ""},
  {"LEFT_BLACK_ON", 3400, 0, 4095, "ADC", "探头"},
  {"LEFT_WHITE_ON", 3300, 0, 4095, "ADC", "探头"},
  {"RIGHT_BLACK_ON", 3350, 0, 4095, "ADC", "探头"},
  {"RIGHT_WHITE_ON", 3250, 0, 4095, "ADC", "探头"},
  {"FORWARD_PWM", 80, 0, 255, "PWM", "驱动"},
  {"CORRECTION_PWM", 80, 0, 255, "PWM", "驱动"},
  {"TURN_PWM", 80, 0, 255, "PWM", "驱动"},
  {"SLOW_TURN_PWM", 55, 0, 255, "PWM", "驱动"},
  {"MAX_PWM", 190, 1, 255, "PWM", "驱动"},
  {"ANGLE_TOLERANCE", 20, 0, 90, "°", "找线"},
  {"SINGLE_SENSOR_TOLERANCE", 50, 0, 90, "°", "找线"},
  {"LOST_LINE_MS", 50, 0, 1000, "ms", "找线"},
  {"SETTLE_MS", 100, 0, 1000, "ms", "找线"},
  {"TURN_TIMEOUT_MS", 10000, 500, 30000, "ms", "找线"},
  {"SEARCH_MAX_DEG", 310, 90, 360, "°", "找线"},
  {"LEFT_SEARCH_DROP", 0, 0, 4095, "ADC", "找线"},
  {"RIGHT_SEARCH_DROP", 0, 0, 4095, "ADC", "找线"},
  {"FOUND_CONFIRM_COUNT", 1, 1, 50, "次", "找线"},
  {"COUNTS_PER_REV", 2790, 1, 60000, "count/rev", "测量"},
  {"WHEEL_DIAMETER_MM", 44, 10, 200, "mm", "测量"},
  {"LEFT_ENCODER_SIGN", 1, -1, 1, "", "测量"},
  {"RIGHT_ENCODER_SIGN", 1, -1, 1, "", "测量"},
  {"BATTERY_FULL_SCALE_MV", 0, 0, 60000, "mV", "测量"},
  {"OBSTACLE_THRESHOLD", 0, 0, 4095, "ADC", "测量"},
  {"TELEMETRY_PERIOD_MS", 20, 10, 2000, "ms", "通信"},
};

namespace {
uint8_t validate(const int32_t* values) {
  for (unsigned id = 1; id < PARAM_END; ++id) {
    if (values[id] < defs[id].low || values[id] > defs[id].high) return 8;
  }
  if (!values[LEFT_ENCODER_SIGN] || !values[RIGHT_ENCODER_SIGN]) return 8;
  if (values[LEFT_WHITE_ON] >= values[LEFT_BLACK_ON] ||
      values[RIGHT_WHITE_ON] >= values[RIGHT_BLACK_ON] ||
      values[LEFT_SEARCH_DROP] >= values[LEFT_BLACK_ON] ||
      values[RIGHT_SEARCH_DROP] >= values[RIGHT_BLACK_ON]) return 9;
  return 0;
}

// Change the schema when an ID, unit or persisted representation changes.
constexpr uint32_t MAGIC = 0x3836334D;  // "M368" on the little-endian Nano
constexpr uint16_t SCHEMA = 1;
struct Record {
  uint32_t magic;
  uint16_t schema;
  uint16_t length;
  uint32_t generation;
  int32_t values[PARAM_END];
  uint32_t crc;
};
static_assert(sizeof(Record) == 16 + sizeof(param), "Unexpected flash record padding");

uint32_t checksum(const Record& record) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&record);
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < offsetof(Record, crc); ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
  }
  return ~crc;
}

bool valid(const Record& record) {
  return record.magic == MAGIC && record.schema == SCHEMA &&
         record.length == sizeof(Record) && record.crc == checksum(record) &&
         validate(record.values) == 0;
}

#ifdef ARDUINO
// Mbed chooses the internal TDBStore region and checks its bounds against
// the linked image. Keep two keys so an interrupted save has a fallback.
const char* const keys[] = {"/kv/m368a", "/kv/m368b"};

bool readSlot(unsigned slot, Record& record) {
  kv_info_t info = {};
  const int result = kv_get_info(keys[slot], &info);
  if (result == MBED_ERROR_ITEM_NOT_FOUND) return true;
  if (result != 0) return false;
  if (info.size != sizeof(record)) return true;
  size_t size = 0;
  return kv_get(keys[slot], &record, sizeof(record), &size) == 0 && size == sizeof(record);
}

bool writeSlot(unsigned slot, const Record& record) {
  return kv_set(keys[slot], &record, sizeof(record), 0) == 0;
}
#else
// Host regression tests use the same selection, validation and CRC paths.
Record memorySlots[2] = {};
bool readSlot(unsigned slot, Record& record) {
  record = memorySlots[slot];
  return true;
}
bool writeSlot(unsigned slot, const Record& record) {
  memorySlots[slot] = record;
  return true;
}
#endif

struct Snapshot {
  Record newest = {};
  int slot = -1;
  bool readError = false;
};

Snapshot readSnapshot() {
  Snapshot snapshot;
  for (int slot = 0; slot < 2; ++slot) {
    Record record = {};
    if (!readSlot(slot, record)) {
      snapshot.readError = true;
      continue;
    }
    if (!valid(record)) continue;
    const uint32_t delta = record.generation - snapshot.newest.generation;
    if (snapshot.slot < 0 || (delta && delta < 0x80000000u)) {
      snapshot.slot = slot;
      snapshot.newest = record;
    }
  }
  return snapshot;
}
}  // namespace

void defaultParams(int32_t* out) {
  for (unsigned id = 0; id < PARAM_END; ++id) out[id] = defs[id].initial;
}

uint8_t applyParams(const int32_t* candidate) {
  const uint8_t error = validate(candidate);
  if (error) return error;
  // All control decisions and parameter writes run on the main loop.
  memmove(param, candidate, sizeof(param));
  ++paramRevision;
  return 0;
}

bool loadParams() {
  const Snapshot snapshot = readSnapshot();
  return snapshot.slot >= 0 && applyParams(snapshot.newest.values) == 0;
}

bool saveParams() {
  if (validate(param)) return false;
  const Snapshot previous = readSnapshot();
  // Avoid overwriting an unreadable slot which may contain the newest copy.
  if (previous.readError) return false;
  if (previous.slot >= 0 && !memcmp(previous.newest.values, param, sizeof(param)))
    return true;

  Record next = {};
  next.magic = MAGIC;
  next.schema = SCHEMA;
  next.length = sizeof(next);
  next.generation = previous.newest.generation + 1;
  memcpy(next.values, param, sizeof(param));
  next.crc = checksum(next);
  const unsigned destination = previous.slot == 0 ? 1 : 0;
  if (!writeSlot(destination, next)) return false;
  Record check = {};
  return readSlot(destination, check) && valid(check) &&
         !memcmp(&check, &next, sizeof(next));
}
