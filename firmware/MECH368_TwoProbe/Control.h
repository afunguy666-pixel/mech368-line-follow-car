#pragma once
// Included after the working controller. Long operations are serviced by loop().
uint8_t activeCmd = 0;
uint32_t activeSeq = 0, jobStart = 0, lastManual = 0, lastSample = 0;
uint16_t duration = 0, samplesLeft = 0;
bool manualMoving = false;

struct ProbeStats {
  int low = 4095, high = 0, count = 0;
  double mean = 0, sum2 = 0;
  void add(int value) {
    low = min(low, value);
    high = max(high, value);
    double delta = value - mean;
    mean += delta / ++count;
    sum2 += delta * (value - mean);
  }
  double deviation() const { return sqrt(sum2 / count); }
};
ProbeStats stats[2];

bool isStopped() {
  return state != FOLLOW && state != TURN && !testing && !manualMoving;
}

void endJob(uint8_t code, const char* json = nullptr) {
  if (testing) stopMotors();
  testing = false;
  if (activeCmd) finishCommand(activeCmd, activeSeq, code, json);
  activeCmd = 0;
  activeSeq = 0;
}

void halt() {
  stopMotors();
  manualMoving = false;
  endJob(19);
  resetLineState();
  if (state != FAULT) state = IDLE;
}

uint16_t wordLE(const uint8_t* p) {
  return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

uint8_t visibleState() {
  if (estop) return 12;
  if (state == FAULT) return 13;
  if (testing) return 11;
  if (!calibrated || activeCmd == 0x15 || activeCmd == 0x16) return 1;
  if (manualMode) return 10;
  if (state == TURN) return settling ? 9 : (sweepBack270 ? 7 : 8);
  if (state == IDLE) return 0;
  if (lineLost) return 5;
  return 2 + lastMovement;
}

void controlCommand(uint8_t cmd, uint32_t seq, const uint8_t* data, uint16_t size) {
  uint16_t expected = (cmd == 0x15 || cmd == 0x16) ? 2 :
      cmd == 0x17 ? 1 : cmd == 0x18 ? 4 : cmd == 0x19 ? 5 : 0;
  if (size != expected) return finishCommand(cmd, seq, 4);
  char json[240] = {};
  if (cmd == 3) {
    snprintf(json, sizeof(json), R"({"state":%u,"mode":%d,"calibrated":%d,"estop":%d})",
             unsigned(visibleState()), int(manualMode), int(calibrated), int(estop));
  } else if (cmd == 0x11 || cmd == 0x12 || cmd == 0x13) {
    halt();
    if (cmd == 0x12) {
      estop = true;
      manualMode = false;
      reportEvent(10, R"({"source":"USB"})");
    }
    if (cmd == 0x13) estop = false;
  } else if (cmd == 0x10) {
    readProbes();
    uint8_t code = estop ? 15 : activeCmd ? 16 : (manualMode || state != IDLE) ? 5 :
        !calibrated ? 13 : !(onTape[0] && onTape[1]) ? 6 : 0;
    if (code) {
      snprintf(json, sizeof(json),
        R"({"reason":"%s","left_raw":%d,"right_raw":%d,"left_black":%d,"right_black":%d})",
        code == 6 ? "BOTH_BLACK_REQUIRED" : code == 13 ? "GYRO_NOT_READY" :
        code == 15 ? "ESTOP" : "STATE_OR_BUSY", raw[0], raw[1], int(onTape[0]), int(onTape[1]));
      reportEvent(8, json);
      if (!binaryMode && Serial) Serial.println(json);
      return finishCommand(cmd, seq, code, json);
    }
    resetLineState();
    state = FOLLOW;
  } else if (estop) {
    return finishCommand(cmd, seq, 15);
  } else if (cmd == 0x17) {
    if (data[0] > 1) return finishCommand(cmd, seq, 8);
    halt();
    manualMode = data[0];
    snprintf(json, sizeof(json), R"({"mode":%d})", int(manualMode));
  } else if (activeCmd) {
    return finishCommand(cmd, seq, 16);
  } else if (cmd == 0x18) {
    int l = int16_t(wordLE(data)), r = int16_t(wordLE(data+2));
    if (!manualMode || state != IDLE) return finishCommand(cmd, seq, 5);
    if (abs(l) > param[MAX_PWM] || abs(r) > param[MAX_PWM]) return finishCommand(cmd, seq, 8);
    lastManual = millis();
    manualMoving = l || r;
    drive(l, r);
  } else {
    if (cmd == 0x14) {
      halt();
      startCalibration();
      if (!imuOk) return finishCommand(cmd, seq, 12);
    } else if (cmd == 0x15 || cmd == 0x16) {
      if (!isStopped()) return finishCommand(cmd, seq, 5);
      samplesLeft = wordLE(data);
      if (!samplesLeft || samplesLeft > 1000) return finishCommand(cmd, seq, 8);
      stats[0] = ProbeStats{};
      stats[1] = ProbeStats{};
      lastSample = millis();
    } else if (cmd == 0x19) {
      if (!isStopped() || state == FAULT) return finishCommand(cmd, seq, 5);
      int wheel = data[0], pwm = int16_t(wordLE(data+1));
      duration = wordLE(data+3);
      if (wheel > 2 || abs(pwm) > param[MAX_PWM] || !duration || duration > 5000)
        return finishCommand(cmd, seq, 8);
      testing = true;
      drive(wheel == 1 ? 0 : pwm, wheel == 0 ? 0 : pwm);
    } else return finishCommand(cmd, seq, 1);
    activeCmd = cmd;
    activeSeq = seq;
    jobStart = millis();
    commandProgress(cmd, seq, R"({"phase":"running"})");
    return;
  }
  finishCommand(cmd, seq, 0, json);
}

void serviceControl() {
  uint32_t now = millis();
  if (manualMoving && now - lastManual >= 300) {
    stopMotors();
    manualMoving = false;
    reportEvent(12, "{}");
  }
  if ((manualMoving || testing) &&
      (abs(outputPWM[0]) > param[MAX_PWM] || abs(outputPWM[1]) > param[MAX_PWM]))
    drive(outputPWM[0], outputPWM[1]);
  if (testing && now - jobStart >= duration) endJob(0);
  if (activeCmd == 0x14) {
    if (calibrated) endJob(0);
    else if (now - jobStart >= 25000) endJob(18);
  }
  if ((activeCmd == 0x15 || activeCmd == 0x16) && now - lastSample >= 5) {
    lastSample = now;
    for (int i=0; i<2; ++i) stats[i].add(raw[i]);
    if (--samplesLeft == 0) {
      char json[280];
      snprintf(json, sizeof(json),
        R"({"left_mean":%.2f,"left_min":%d,"left_max":%d,"left_std":%.2f,"right_mean":%.2f,"right_min":%d,"right_max":%d,"right_std":%.2f,"count":%d})",
        stats[0].mean, stats[0].low, stats[0].high, stats[0].deviation(),
        stats[1].mean, stats[1].low, stats[1].high, stats[1].deviation(), stats[0].count);
      endJob(0, json);
    }
  }
}

void legacyCommand(char c) {
  switch (c) {
    case '0': case 's': case 'S': controlCommand(0x11, 0, nullptr, 0); break;
    case '1': case 'a': case 'A': controlCommand(0x10, 0, nullptr, 0); break;
    case 'g': case 'G': controlCommand(0x14, 0, nullptr, 0); break;
    case 'v': case 'V': verbose = !verbose; break;
    case 'w': case 'W': {
      uint8_t test[] = {2, uint8_t(min(55, int(param[MAX_PWM]))), 0, 0xf4, 1};
      controlCommand(0x19, 0, test, sizeof(test));
      break;
    }
    case 'h': case 'H': case '?':
      Serial.println("# 1/a start (both black), 0/s stop, g gyro, v status, w both wheels 500 ms.");
      break;
  }
}
