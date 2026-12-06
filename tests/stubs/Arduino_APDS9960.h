#pragma once
constexpr int GESTURE_UP = 0, GESTURE_DOWN = 1, GESTURE_LEFT = 2, GESTURE_RIGHT = 3;
struct FakeAPDS {
  bool ok = true;
  int gesture = -1;
  bool begin() const { return ok; }
  void setGestureSensitivity(int) {}
  bool gestureAvailable() const { return gesture >= 0; }
  int readGesture() { int g = gesture; gesture = -1; return g; }
};
inline FakeAPDS APDS;
