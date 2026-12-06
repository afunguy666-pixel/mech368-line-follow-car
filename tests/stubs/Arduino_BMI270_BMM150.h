#pragma once
struct FakeIMU {
  bool ok=true, fresh=true, valid=true;
  float z=0.7f; // constant sensor bias
  unsigned long last=0;
  int begin() { return ok; }
  int gyroscopeAvailable() { return fresh && simMs-last >= 10; }
  int readGyroscope(float& x,float& y,float& out) {
    last=simMs; x=y=0; out=z; return valid;
  }
};
inline FakeIMU IMU;
