#pragma once
#include "Arduino.h"

// Reuse the existing 100 Hz gyro and its controllable bias, freshness and validity.
inline unsigned long& simMs = mockMillis;
#include "../stubs/Arduino_BMI270_BMM150.h"
