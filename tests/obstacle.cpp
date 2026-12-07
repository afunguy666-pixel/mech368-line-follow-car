// Obstacle detour replay: a straight 50 mm tape with a round obstacle on it.
// Same wheel model and gyro bias as course.cpp. The two forward IR pairs are
// modelled as short rays (+/-10 deg cone) whose reading falls as the obstacle
// gets closer. Checks that the car never touches the obstacle and ends up
// following the tape again past it.
//
//   g++ -std=c++17 -Itests/stubs tests/obstacle.cpp -o obstacle
//   ./obstacle [x offset mm] [radius mm] [range mm] [lag ms] [right wheel scale] [firmware diameter mm]
// The firmware diameter defaults to the true one (2 x radius).
#include <iostream>
#include <stdexcept>
#include "../firmware/MECH368_LineFollow/MECH368_LineFollow.ino"

struct P {
  double x, y;
  P operator+(P b) const { return {x + b.x, y + b.y}; }
  P operator-(P b) const { return {x - b.x, y - b.y}; }
  P operator*(double k) const { return {x * k, y * k}; }
  double dot(P b) const { return x * b.x + y * b.y; }
  double norm() const { return std::hypot(x, y); }
};

// Assumed body outline around the axle (mm). Adjust to the real chassis.
constexpr double BODY_FRONT = 60, BODY_REAR = 70, BODY_HALF = 55;
constexpr double OBST_SENSOR_AHEAD = 55, OBST_SENSOR_SIDE = 20;
constexpr double TAPE = 50, OBST_Y = 900, END_Y = 1700;

int main(int argc, char** argv) try {
  const double ox = argc > 1 ? std::stod(argv[1]) : 0;      // obstacle centre, + = left of tape
  const double radius = argc > 2 ? std::stod(argv[2]) : 50;
  const double range = argc > 3 ? std::stod(argv[3]) : 120; // reading starts to fall here
  const double lagMs = argc > 4 ? std::stod(argv[4]) : 45;
  const double scale = argc > 5 ? std::stod(argv[5]) : 1;
  OBSTACLE_DIAMETER_MM = float(argc > 6 ? std::stod(argv[6]) : 2 * radius); // firmware setting
  const P obst{-ox, OBST_Y};  // world x grows to the right when facing +y

  P axle{0, 120};
  double yaw = PI / 2, gyroAngle = yaw;
  auto tapeAdc = [](P p) {
    double dark = std::clamp((TAPE / 2 + 4 - std::abs(p.x)) / 8, 0., 1.);
    return int(std::lround(1000 + 3000 * dark));
  };
  // Distance along a ray to the obstacle surface, or 1e9.
  auto ray = [&](P from, double a) {
    P d{std::cos(a), std::sin(a)}, f = obst - from;
    double t = f.dot(d), miss = (f - d * t).norm();
    if (t < 0 || miss > radius) return 1e9;
    return t - std::sqrt(radius * radius - miss * miss);
  };
  auto obstAdc = [&](P from) {
    double best = 1e9;
    for (int k = -2; k <= 2; ++k) best = std::min(best, ray(from, yaw + k * 5 * PI / 180));
    if (best >= range) return 3900;
    return int(std::lround(800 + 3100 * std::max(0., best) / range));
  };
  auto clearance = [&]() {
    P f{std::cos(yaw), std::sin(yaw)}, l{-f.y, f.x}, d = obst - axle;
    double u = std::clamp(d.dot(f), -BODY_REAR, BODY_FRONT);
    double v = std::clamp(d.dot(l), -BODY_HALF, BODY_HALF);
    return (d - f * u - l * v).norm() - radius;
  };

  constexpr double dt = 0.005;
  const double alpha = 1 - std::exp(-1000 * dt / lagMs);
  double rpmL = 0, rpmR = 0, revL = 0, revR = 0, minClear = 1e9, maxOff = 0;
  bool avoided = false;
  std::string previous;
  for (simMs = 0; simMs <= 120000; simMs += 5) {
    if (simMs && simMs % 10 == 0) {
      IMU.z = 0.7f + (yaw - gyroAngle) * 180 / PI / 0.010;
      gyroAngle = yaw;
    }
    P f{std::cos(yaw), std::sin(yaw)}, l{-f.y, f.x};
    P mid = axle + f * SENSOR_AHEAD_MM;
    simAdc[IR_PIN[0]] = tapeAdc(mid + l * SIDE_OFFSET_MM);
    simAdc[IR_PIN[1]] = tapeAdc(mid);
    simAdc[IR_PIN[2]] = tapeAdc(mid - l * SIDE_OFFSET_MM);
    P os = axle + f * OBST_SENSOR_AHEAD;
    simAdc[OBST_PIN[0]] = obstAdc(os + l * OBST_SENSOR_SIDE);
    simAdc[OBST_PIN[1]] = obstAdc(os - l * OBST_SENSOR_SIDE);
    leftCount = -std::lround(revL * LEFT_CPR);
    rightCount = std::lround(revR * RIGHT_CPR);
    if (simMs == 0) setup();
    loop();

    const std::string mode = stateName();
    if (mode.rfind("AV_", 0) == 0) avoided = true;
    if (previous != mode) {
      std::cout << std::fixed << std::setprecision(1) << simMs << " ms  axle " << axle.x << ','
                << axle.y << "  yaw " << yaw * 180 / PI << "  OL/OR " << simAdc[OBST_PIN[0]] << '/'
                << simAdc[OBST_PIN[1]] << "  clear " << clearance() << "  " << mode << '\n';
      previous = mode;
    }
    if (simMs > 4000) minClear = std::min(minClear, clearance());
    if (avoided && mode == "FOLLOW" && axle.y > OBST_Y + 250)
      maxOff = std::max(maxOff, std::abs(axle.x));
    if (mode == "GAVE_UP" || mode == "FAULT" || mode == "IDLE") break;
    if (mid.y >= END_Y) {
      bool ok = avoided && minClear > 0 && mode == "FOLLOW" && std::abs(mid.x) < TAPE / 2 &&
                std::abs(yaw * 180 / PI - 90) < 8;
      std::cout << (ok ? "PASS" : "FAIL") << "  obstacle x " << ox << " r " << radius
                << "  min clearance " << minClear << " mm  max offset after rejoin " << maxOff
                << " mm  time " << simMs / 1000. << " s\n";
      return ok ? 0 : 1;
    }

    rpmL += alpha * (wheelL.target - rpmL);
    rpmR += alpha * (wheelR.target - rpmR);
    revL += rpmL * dt / 60;
    revR += rpmR * dt / 60;
    const double mmPerRpm = PI * WHEEL_DIAMETER_M * 1000 * dt / 60;
    double turn = (scale * rpmR - rpmL) * mmPerRpm / (TRACK_WIDTH_M * 1000);
    double step = (scale * rpmR + rpmL) * mmPerRpm / 2;
    axle = axle + P{std::cos(yaw + turn / 2), std::sin(yaw + turn / 2)} * step;
    yaw += turn;
    if (clearance() < -5) { std::cout << "FAIL  collision at " << simMs << " ms\n"; return 1; }
  }
  std::cout << "FAIL  did not reach the end (" << previous << ")\n";
  return 1;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 2;
}
