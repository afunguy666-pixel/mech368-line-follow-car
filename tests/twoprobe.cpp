// Build from the repository root with the command in docs/host-guide.zh-CN.md.
#include <cassert>
#include <iostream>
#include "../firmware/MECH368_TwoProbe/MECH368_TwoProbe.ino"

namespace {
constexpr int wood = 2800;
constexpr int black = 3800;

void probes(int left, int right) {
  adc[A2] = left;
  adc[A0] = right;
  readProbes();
}

// Check the physical bridge pins independently of the telemetry bookkeeping.
void wheels(int left, int right) {
  assert(bridge[5] == max(-left, 0) && bridge[6] == max(left, 0));
  assert(bridge[9] == max(right, 0) && bridge[10] == max(-right, 0));
}

void follow(int left, int right, unsigned elapsed = 1) {
  mockMillis += elapsed;
  probes(left, right);
  lineFollowing();
}

void straightAndCorrection() {
  state = FOLLOW;
  resetLineState();
  follow(wood, wood);
  follow(3399, 3349);
  assert(!onTape[0] && !onTape[1]);
  follow(3400, 3350);
  assert(onTape[0] && onTape[1]);
  wheels(80, 80);
  follow(3300, 3250);
  wheels(80, 80);
  follow(3300, 3249);
  wheels(0, 80);
  follow(3299, 3350);
  wheels(80, 0);
  follow(wood, wood);
  follow(wood, wood, 49);
  assert(state == FOLLOW && lineLost);
  wheels(80, 0);
  follow(black, black);
  assert(state == FOLLOW && !lineLost);
  wheels(80, 80);
}

void enterTurn() {
  state = FOLLOW;
  resetLineState();
  yaw = 17;  // Exercise a nonzero starting heading.
  follow(black, black);
  follow(wood, wood);
  follow(wood, wood, 49);
  assert(state == FOLLOW);
  wheels(80, 80);
  follow(wood, wood);
  assert(state == TURN && turnHeading == 17 && !settling);
  wheels(80, -80);
}

void turn(float angle, int left = wood, int right = wood, unsigned elapsed = 1) {
  yaw = turnHeading - angle;
  follow(left, right, elapsed);
}

void rightCorner() {
  enterTurn();
  turn(39, black, black);
  assert(!settling);
  wheels(80, -80);
  turn(40, black, wood);
  assert(settling);
  wheels(0, 0);
  turn(50, wood, wood, 100);
  assert(state == TURN && !settling);
  wheels(55, -55);
  turn(90, wood, black);
  assert(settling);
  wheels(0, 0);
  turn(90, wood, black, 99);
  assert(state == TURN && settling);
  turn(90, wood, black);
  assert(state == FOLLOW && lastMovement == 2);
  wheels(0, 0);
  follow(wood, black);
  wheels(80, 0);
  follow(black, black);
  wheels(80, 80);
}

void leftCornerAndSweep() {
  enterTurn();
  turn(141, black, black);
  assert(!settling);
  wheels(80, -80);
  turn(215);
  wheels(65, -65);
  turn(240);
  wheels(55, -55);
  turn(240, wood, wood, 161);
  wheels(85, -85);
  turn(254, black, black);
  assert(!settling);
  turn(288);
  assert(settling);
  wheels(0, 0);
  turn(288, wood, wood, 149);
  wheels(0, 0);
  turn(288);
  assert(sweepBack270);
  wheels(-55, 55);
  turn(252);
  wheels(0, 0);
  turn(252, wood, wood, 150);
  assert(!sweepBack270);
  wheels(55, -55);
  turn(270, black, wood);
  assert(settling);
  wheels(0, 0);
  turn(289, black, wood, 150);
  assert(state == FOLLOW && lastMovement == 1);
  wheels(0, 0);
}

void faults() {
  enterTurn();
  turn(150, wood, wood, 9999);
  assert(state == TURN);
  turn(150);
  assert(state == FAULT && !strcmp(faultReason, "TURN_TIMEOUT"));
  wheels(0, 0);
  enterTurn();
  turn(311);
  assert(state == FAULT && !strcmp(faultReason, "C270_TIMEOUT"));
  wheels(0, 0);
  enterTurn();
  IMU.fresh = false;
  mockMillis += 181;
  updateGyro();
  assert(state == FAULT && !strcmp(faultReason, "IMU_STALE"));
  wheels(0, 0);
  IMU.fresh = true;
}

void tick(unsigned ms) {
  while (ms--) {
    ++mockMillis;
    loop();
  }
}

void calibrate() {
  Serial.rx.push_back('g');
  IMU.z = 8.0f;
  tick(2200);
  assert(!calibrated);
  wheels(0, 0);
  IMU.z = 0.7f;
  tick(2100);
  assert(calibrated && fabsf(bias - 0.7f) < 0.001f && state == IDLE);
  wheels(0, 0);
}

void command(uint8_t id, std::initializer_list<uint8_t> payload = {}) {
  static uint32_t sequence = 100;
  controlCommand(id, ++sequence, payload.begin(), payload.size());
}

void startStopAndLatch() {
  calibrate();
  probes(black, wood);
  Serial.rx.push_back('a');
  tick(1);
  assert(state == IDLE);
  wheels(0, 0);
  probes(black, black);
  Serial.rx.push_back('1');
  tick(1);
  assert(state == FOLLOW);
  wheels(80, 80);

  // Python codec vectors. STOP and ESTOP must work even if USB output is blocked.
  Serial.txLimit = 0;
  Serial.rx = {0xaa, 0x55, 5, 0, 0x11, 0x11, 0, 0, 0, 0x8b};
  tick(1);
  assert(state == IDLE);
  wheels(0, 0);
  Serial.rx = {0xaa, 0x55, 5, 0, 0x10, 0x10, 0, 0, 0, 0xff};
  tick(1);
  wheels(80, 80);
  Serial.rx = {0xaa, 0x55, 5, 0, 0x12, 0x12, 0, 0, 0, 0x17};
  tick(1);
  assert(estop);
  wheels(0, 0);
  Serial.txLimit = 64;
  Serial.rx = {'a', '\n', 'w', '\n'};
  command(0x10);
  tick(20);
  assert(estop && !testing && state == IDLE);
  wheels(0, 0);
  command(0x13);
  tick(1);
  assert(!estop && state == IDLE);
  wheels(0, 0);
}

void manualAndTest() {
  command(0x18, {60, 0, 196, 255});  // +60, -60 outside manual mode
  wheels(0, 0);
  command(0x17, {1});
  command(0x18, {60, 0, 196, 255});
  tick(299);
  wheels(60, -60);
  tick(1);
  assert(isStopped());
  wheels(0, 0);
  command(0x17, {0});
  command(0x19, {1, 65, 0, 100, 0});
  tick(99);
  wheels(0, 65);
  tick(1);
  assert(!testing);
  wheels(0, 0);
  command(0x19, {2, 65, 0, 100, 0});
  command(0x11);
  assert(!testing);
  wheels(0, 0);
}

void samplesAndSearchGate() {
  probes(3000, 3100);
  command(0x16, {2, 0});
  tick(5);
  probes(3020, 3140);
  tick(5);
  assert(!activeCmd && stats[0].mean == 3010 && stats[1].deviation() == 20);

  // Lowering the search threshold must leave normal hysteresis intact.
  int32_t candidate[PARAM_END];
  defaultParams(candidate);
  candidate[RIGHT_SEARCH_DROP] = 200;
  candidate[FOUND_CONFIRM_COUNT] = 2;
  assert(applyParams(candidate) == 0);
  enterTurn();
  turn(90, wood, 3200);
  assert(!onTape[1] && !settling && (rejectFlags & 8));
  turn(90, wood, wood);  // A gap resets the consecutive-hit count.
  turn(90, wood, 3200);
  assert(!settling);
  turn(90, wood, 3200);
  assert(settling);
  turn(90, wood, 3200, 100);
  assert(state == FOLLOW && !onTape[1]);
  command(0x11);
}

void encoderFeedback() {
  // Synchronize the measurement window, then rotate the wheels in opposite
  // directions by one full quadrature cycle. The axle center stays put.
  mockMillis += 20;
  measurements.update(outputPWM);
  const double start = measurements.distance;
  for (int pin : {7, 4, 7, 4, 2, 3, 2, 3}) {
    pins[pin] ^= 1;
    interruptHandlers[pin]();
  }
  mockMillis += 20;
  measurements.update(outputPWM);
  const float expected = 4.0f * 60000 / (2790 * 20);
  assert(fabsf(measurements.rpm[0] - expected) < 0.001f);
  assert(fabsf(measurements.rpm[1] + expected) < 0.001f);
  assert(measurements.distance == start);
}
}  // namespace

int main() {
  setup();
  calibrate();
  straightAndCorrection();
  rightCorner();
  leftCornerAndSweep();
  faults();
  std::cout << "Two-probe 9201254 steering, recovery, gyro and timeout checks passed\n";
  startStopAndLatch();
  manualAndTest();
  samplesAndSearchGate();
  encoderFeedback();
  std::cout << "Host controls, calibration, search gates and encoders passed\n";
}
