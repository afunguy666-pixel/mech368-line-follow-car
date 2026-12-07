#pragma once
#include <math.h>
#include "Protocol.h"
// Grip zeroing and filtering ported from the original 45-degree tilt controller.
// With USB toward the operator, positive roll means left on the direct-wired car.
class Tilt {
 public:
  // With the board component side up, swap axes or signs here for a rotated tray.
  static constexpr bool swapAxes = false;
  static constexpr int pitchSign = 1, rollSign = 1;
  static constexpr float deadbandDeg = 5, fullScaleDeg = 45;

  void requestZero() {
    calibrated_ = false;
    stillSamples_ = 0;
    interrupt();
  }

  void interrupt(const char* reason = "return grip to neutral") {
    interruption_ = reason;
    active_ = filtered_ = false;
    stillSamples_ = 0;
  }

  void sample(uint32_t now, float ax, float ay, float az) {
    if (now - sampleMs_ >= staleMs) interrupt(staleReason);
    const float g2 = ax * ax + ay * ay + az * az;
    if (!isfinite(g2)) return interrupt("invalid IMU reading");
    if (az <= 0) return interrupt("IMU Z <= 0");
    if (g2 < 0.8f * 0.8f || g2 > 1.2f * 1.2f)
      return interrupt("acceleration outside 0.8-1.2 g");
    sampleMs_ = now;
    const float forward = swapAxes ? ay : ax;
    const float side = swapAxes ? ax : ay;
    const float pitch = atan2f(-forward, sqrtf(side * side + az * az)) * 57.29578f;
    const float roll = atan2f(side, az) * 57.29578f;
    if (!calibrated_) {
      if (fabsf(pitch) > 10 || fabsf(roll) > 10) { stillSamples_ = 0; return; }
      if (stillSamples_ && (fabsf(pitch - zeroPitch_) > 1.5f || fabsf(roll - zeroRoll_) > 1.5f))
        stillSamples_ = 0;
      ++stillSamples_;
      zeroPitch_ += (pitch - zeroPitch_) / stillSamples_;
      zeroRoll_ += (roll - zeroRoll_) / stillSamples_;
      calibrated_ = stillSamples_ >= 50;
      return;
    }
    const float p = pitchSign * (pitch - zeroPitch_);
    const float r = rollSign * (roll - zeroRoll_);
    const float alpha = filtered_ ? 0.35f : 1.0f;
    pitch_ += alpha * (p - pitch_);
    roll_ += alpha * (r - roll_);
    filtered_ = true;
    if (!active_ && fabsf(p) <= deadbandDeg && fabsf(r) <= deadbandDeg && centeredAngles())
      active_ = true;
  }

  bool ready(uint32_t now) const { return active_ && now - sampleMs_ < staleMs; }
  const char* stopReason(uint32_t now) const {
    return now - sampleMs_ >= staleMs ? staleReason : interruption_;
  }
  bool neutral(uint32_t now) const { return ready(now) && centeredAngles(); }
  bool calibrated() const { return calibrated_; }
  float pitchDeg() const { return pitch_; }
  float rollDeg() const { return roll_; }

  int16_t linear() const { return int16_t(lroundf(shape(pitch_)*radio::maxV)); }
  int16_t angular() const { return int16_t(lroundf(shape(roll_)*radio::maxW)); }

 private:
  static constexpr uint32_t staleMs=100;
  static constexpr const char* staleReason="IMU sample gap >= 100 ms";
  const char* interruption_="return grip to neutral";
  static float shape(float angle) {
    const float x=(fabsf(angle)-deadbandDeg)/(fullScaleDeg-deadbandDeg);
    return copysignf(fminf(1,fmaxf(0,x)),angle);
  }
  bool centeredAngles() const {
    return fabsf(pitch_)<=deadbandDeg && fabsf(roll_)<=deadbandDeg;
  }
  bool calibrated_=false, filtered_=false, active_=false;
  uint8_t stillSamples_=0;
  uint32_t sampleMs_=0;
  float zeroPitch_=0, zeroRoll_=0, pitch_=0, roll_=0;
};


