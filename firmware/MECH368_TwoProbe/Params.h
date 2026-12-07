#pragma once
#include <stdint.h>

// These IDs are persisted and also used by the V1 wire protocol.
enum ParamId : uint8_t {
  LEFT_BLACK_ON = 1, LEFT_WHITE_ON, RIGHT_BLACK_ON, RIGHT_WHITE_ON,
  FORWARD_PWM, CORRECTION_PWM, TURN_PWM, SLOW_TURN_PWM, MAX_PWM,
  ANGLE_TOLERANCE, SINGLE_SENSOR_TOLERANCE, LOST_LINE_MS, SETTLE_MS,
  TURN_TIMEOUT_MS, SEARCH_MAX_DEG, LEFT_SEARCH_DROP, RIGHT_SEARCH_DROP,
  FOUND_CONFIRM_COUNT, COUNTS_PER_REV, WHEEL_DIAMETER_MM,
  LEFT_ENCODER_SIGN, RIGHT_ENCODER_SIGN, BATTERY_FULL_SCALE_MV,
  OBSTACLE_THRESHOLD, TELEMETRY_PERIOD_MS, PARAM_END
};

struct ParamDef {
  const char* name;
  int32_t initial, low, high;
  const char* unit;
  const char* group;
};

extern const ParamDef defs[PARAM_END];
extern int32_t param[PARAM_END];
extern uint32_t paramRevision;

void defaultParams(int32_t* out);
uint8_t applyParams(const int32_t* candidate);
bool saveParams();
bool loadParams();
