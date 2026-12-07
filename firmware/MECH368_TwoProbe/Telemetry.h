#pragma once

void publishState() {
  static uint8_t previous = 255;
  uint8_t current = visibleState();
  if (current == previous) return;
  char json[64];
  snprintf(json, sizeof(json), R"({"from":%u,"to":%u})", unsigned(previous), unsigned(current));
  reportEvent(7, json);
  previous = current;
}

// The target is little-endian. A packed, size-checked snapshot matches V1.
struct __attribute__((packed)) SampleV1 {
  uint32_t time, number, revision;
  uint8_t state, mode;
  uint16_t flags, left, right;
  int16_t unusedTargets[2], rpm[2], pwm[2];
  int32_t heading, angle;
  uint32_t distance, loopTime;
  uint16_t battery, obstacles[2], peak[2], gate[2];
  uint8_t hits[2];
  uint16_t rejected, unusedAdvance;
  uint32_t maxLoop;
};
static_assert(sizeof(SampleV1) == 72, "Check protocol V1 offsets");

void publishSample(uint32_t started) {
  static uint32_t previousStart = 0, last = 0, number = 0, worst = 0;
  static bool enabled = false;
  uint32_t elapsed = previousStart ? started - previousStart : 0;
  previousStart = started;
  if (elapsed > worst) worst = elapsed;
  if (!binaryMode || !telemetryEnabled) {
    enabled = false;
    return;
  }
  uint32_t now = millis(), period = param[TELEMETRY_PERIOD_MS];
  if (!enabled) {
    last = now;
    worst = 0;
    measurements.peak[0] = measurements.peak[1] = 0;
    enabled = true;
  }
  uint32_t intervals = (now - last) / period;
  if (!intervals) return;
  last += intervals * period;
  number += intervals;
  SampleV1 sample = {};
  sample.time = now;
  sample.number = number;
  sample.revision = paramRevision;
  sample.state = visibleState();
  sample.mode = manualMode;
  sample.flags = onTape[0] | (onTape[1] << 1) | (measurements.valid << 3)
      | ((imuOk && calibrated && micros() - lastGyroUs < 180000UL) << 4)
      | ((param[BATTERY_FULL_SCALE_MV] != 0) << 5);
  sample.left = raw[0];
  sample.right = raw[1];
  for (int i=0; i<2; ++i) {
    sample.rpm[i] = lroundf(constrain(measurements.rpm[i] * 10, -32768.0f, 32767.0f));
    sample.pwm[i] = outputPWM[i];
    sample.obstacles[i] = measurements.obstacles[i];
    sample.peak[i] = measurements.peak[i];
    measurements.peak[i] = 0;
    sample.gate[i] = gate[i];
    sample.hits[i] = hits[i];
  }
  sample.heading = lroundf(yaw * 100);
  sample.angle = state == TURN ? lroundf(fabsf(yaw - turnHeading) * 100) : 0;
  sample.distance = uint32_t(measurements.distance);
  sample.loopTime = elapsed;
  sample.battery = measurements.battery;
  sample.rejected = state == TURN ? rejectFlags : 0;
  sample.maxLoop = worst;
  worst = 0;
  reportTelemetry(reinterpret_cast<const uint8_t*>(&sample));
}
