// Line-only replay of the sketch. This assumes the wheel speed loops track
// their ramped RPM targets with first-order lag. PWM, traction and IR noise
// need separate bench checks.
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "../firmware/MECH368_LineFollow/MECH368_LineFollow.ino"

struct Point {
  double x, y;
  Point operator+(Point b) const { return {x + b.x, y + b.y}; }
  Point operator-(Point b) const { return {x - b.x, y - b.y}; }
  Point operator*(double k) const { return {x * k, y * k}; }
  double dot(Point b) const { return x * b.x + y * b.y; }
  double norm() const { return std::hypot(x, y); }
};

struct Course {
  std::vector<Point> path;
  Point axle{};
  double yaw = 0, width = 0;

  explicit Course(const char* file) {
    std::ifstream in(file);
    bool started = false;
    for (std::string row; std::getline(in, row); ) {
      std::istringstream fields(row);
      std::string tag;
      fields >> tag;
      if (tag == "line") {
        fields >> width;
        Point p;
        while (fields >> p.x >> p.y) path.push_back(p * 1000);
        width *= 1000;
      } else if (tag == "start" && fields >> axle.x >> axle.y >> yaw) {
        axle = axle * 1000;
        yaw *= PI / 180;
        started = true;
      }
    }
    if (!started || path.size() != 8 || std::abs(width - 50) > 0.001)
      throw std::runtime_error("Expected the six-corner 50 mm course with a start pose");
  }

  int adc(Point p) const {
    double distance = 1e9;
    for (size_t i = 1; i < path.size(); ++i) {
      Point v = path[i] - path[i-1], d = p - path[i-1];
      double t = std::clamp(d.dot(v) / v.dot(v), 0., 1.);
      distance = std::min(distance, (d - v * t).norm());
    }
    // As in the earlier simulator, spread the edge over one spot diameter.
    constexpr double radius = 4;
    double dark = std::clamp((width / 2 + radius - distance) / (2 * radius), 0., 1.);
    return int(std::lround(1000 + 2500 * dark));
  }
};

int main(int argc, char** argv) try {
  Course c(argc > 1 ? argv[1] : "tests/course.world");
  const double ahead = argc > 2 ? std::stod(argv[2]) : SENSOR_AHEAD_MM;
  const double lagMs = argc > 3 ? std::stod(argv[3]) : 45;
  const double sideAhead = argc > 4 ? std::stod(argv[4]) : ahead;
  // Real-car disturbances: right wheel speed error (%), start yaw (deg), start offset (mm, + = left)
  const double biasPct = argc > 5 ? std::stod(argv[5]) : 0;
  const double yaw0 = argc > 6 ? std::stod(argv[6]) : 0;
  const double off0 = argc > 7 ? std::stod(argv[7]) : 0;
  {
    Point f{std::cos(c.yaw), std::sin(c.yaw)};
    c.axle = c.axle + Point{-f.y, f.x} * off0;
    c.yaw += yaw0 * PI / 180;
  }
  if (ahead <= 0 || sideAhead <= 0 || lagMs <= 0) throw std::runtime_error("Invalid geometry or lag");
  std::cout << std::fixed << std::setprecision(1)
            << "Centre/side ahead (mm) " << ahead << '/' << sideAhead
            << ", lateral +/-" << SIDE_OFFSET_MM << ", wheel lag (ms) " << lagMs << '\n';
  constexpr double dt = 0.005;
  const double alpha = 1 - std::exp(-1000 * dt / lagMs);
  double rpmL = 0, rpmR = 0, revL = 0, revR = 0;
  size_t next = 1;
  int pivots = 0, searches = 0;
  bool sawExpectedTurn = false;
  std::string previous;
  for (simMs = 0; simMs <= 180000; simMs += 5) {
    Point forward{std::cos(c.yaw), std::sin(c.yaw)}, left{-forward.y, forward.x};
    Point middle = c.axle + forward * ahead, sides = c.axle + forward * sideAhead;
    simAdc[IR_PIN[0]] = c.adc(sides + left * SIDE_OFFSET_MM);   // physical left
    simAdc[IR_PIN[1]] = c.adc(middle);
    simAdc[IR_PIN[2]] = c.adc(sides - left * SIDE_OFFSET_MM);   // physical right
    leftCount = -std::lround(revL * LEFT_CPR);
    rightCount = std::lround(revR * RIGHT_CPR);
    if (simMs == 0) setup();
    loop();
    const std::string mode = stateName();
    if (previous != mode) {
      if (mode == "TURN_L" || mode == "TURN_R") ++pivots;
      if (mode == "SEARCH_L" || mode == "SEARCH_R") ++searches;
      std::cout << simMs << " ms  axle " << c.axle.x << ',' << c.axle.y
                << "  yaw " << std::remainder(c.yaw * 180 / PI, 360.)
                << "  ADC " << simAdc[IR_PIN[0]] << ',' << simAdc[IR_PIN[1]] << ',' << simAdc[IR_PIN[2]]
                << "  " << mode << '\n';
      previous = mode;
    }
    if (mode == "GAVE_UP" || mode == "FAULT" || mode == "IDLE") break;

    // Count a corner only after the centre probe reaches a gate 130 mm
    // along its outgoing leg, over the tape and pointing down that leg.
    if (next + 1 < c.path.size()) {
      Point out = c.path[next+1] - c.path[next];
      Point in = c.path[next] - c.path[next-1];
      const char* expected = in.x * out.y - in.y * out.x > 0 ? "TURN_L" : "TURN_R";
      if (mode == expected && (c.axle - c.path[next]).norm() < 150)
        sawExpectedTurn = true;
      out = out * (1 / out.norm());
      Point d = middle - (c.path[next] + out * 130);
      if (std::abs(d.dot(out)) <= 2 && simAdc[1] >= 2250 && forward.dot(out) > 0.8
          && d.norm() < 26) {
        if (!sawExpectedTurn)
          throw std::runtime_error("Reached gate without the expected pivot");
        std::cout << "  Passed corner " << next << " (" << expected << ")\n";
        sawExpectedTurn = false;
        ++next;
      }
    } else if ((middle - c.path.back()).norm() <= c.width / 2) {
      std::cout << "PASS  6/6 corners in order, " << pivots << " pivots, "
                << searches << " searches, centre probe at finish after "
                << simMs / 1000. << " s including countdown\n";
      return 0;
    }

    rpmL += alpha * (wheelL.target - rpmL);
    rpmR += alpha * (wheelR.target * (1 + biasPct / 100) - rpmR);
    revL += rpmL * dt / 60;
    revR += rpmR * dt / 60;
    const double mmPerRpm = PI * WHEEL_DIAMETER_M * 1000 * dt / 60;
    double turn = (rpmR - rpmL) * mmPerRpm / (TRACK_WIDTH_M * 1000);
    double step = (rpmR + rpmL) * mmPerRpm / 2;
    c.axle = c.axle + Point{std::cos(c.yaw + turn/2), std::sin(c.yaw + turn/2)} * step;
    c.yaw += turn;
  }
  std::cerr << "FAIL  " << next - 1 << "/6 corners, finish missed\n";
  return 1;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 2;
}
