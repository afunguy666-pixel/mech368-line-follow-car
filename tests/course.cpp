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
  double white=1000, black=4000;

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
    return int(std::lround(white + (black-white) * dark));
  }
};

int main(int argc, char** argv) try {
  Course c(argc > 1 ? argv[1] : "tests/course.world");
  const double ahead = argc > 2 ? std::stod(argv[2]) : SENSOR_AHEAD_MM;
  const double lagMs = argc > 3 ? std::stod(argv[3]) : 45;
  const double sideAhead = argc > 4 ? std::stod(argv[4]) : ahead;
  // Optional right-wheel ground speed scale and an external left yaw kick.
  const double scale = argc>5 ? std::stod(argv[5]) : 1;
  const double kick = argc>6 ? std::stod(argv[6]) : 0;
  if (argc>7) c.white=std::stod(argv[7]);
  if (argc>8) c.black=std::stod(argv[8]);
  const double initialYaw=c.yaw;
  double gyroAngle=c.yaw, worstExit=0, worstStraight=0, worstLateral=0;
  // Physical distance and firmware setting are independent for mismatch tests.
  if (argc>9) SENSOR_AHEAD_MM=std::stof(argv[9]);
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
  unsigned long exitAt=0;
  double worstAfter=0, overshoot=0;
  int turnSign=0;
  for (simMs = 0; simMs <= 180000; simMs += 5) {
    if (simMs==5500) c.yaw += kick * PI / 180;
    if (simMs && simMs%10==0) {
      IMU.z=0.7f + (c.yaw-gyroAngle)*180/PI/0.010;
      gyroAngle=c.yaw;
    }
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
    if (simMs>=6500 && simMs<=12000) {
      worstStraight=std::max(worstStraight,std::abs((c.yaw-initialYaw)*180/PI));
      worstLateral=std::max(worstLateral,std::abs(c.axle.x-442.5));
    }
    if (previous != mode) {
      if ((previous=="TURN_L" || previous=="TURN_R") && mode=="FOLLOW")
      {
        worstExit=std::max(worstExit,std::abs((c.yaw-initialYaw)*180/PI-goal));
        exitAt=simMs;
        turnSign=previous=="TURN_L"?1:-1;
      }
      if (mode == "TURN_L" || mode == "TURN_R") ++pivots;
      if (mode == "SEARCH_L" || mode == "SEARCH_R") ++searches;
      std::cout << simMs << " ms  axle " << c.axle.x << ',' << c.axle.y
                << "  yaw " << std::remainder(c.yaw * 180 / PI, 360.)
                << "  ADC " << simAdc[IR_PIN[0]] << ',' << simAdc[IR_PIN[1]] << ',' << simAdc[IR_PIN[2]]
                << "  " << mode << '\n';
      previous = mode;
    }
    if (exitAt && simMs-exitAt<=1000 && mode=="FOLLOW") {
      double error=(c.yaw-initialYaw)*180/PI-goal;
      worstAfter=std::max(worstAfter,std::abs(error));
      overshoot=std::max(overshoot,turnSign*error);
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
      if (std::abs(d.dot(out)) <= 2 && simAdc[IR_PIN[1]] >= (c.white+c.black)/2 && forward.dot(out) > 0.8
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
      std::cout << "Max exit error (deg) " << worstExit << ", straight heading (deg) "
                << worstStraight << ", lateral (mm) " << worstLateral << '\n';
      std::cout << "First second after reacquisition: peak absolute error " << worstAfter
                << " deg, peak overshoot " << overshoot << " deg\n";
      return 0;
    }

    rpmL += alpha * (wheelL.target - rpmL);
    rpmR += alpha * (wheelR.target - rpmR);
    revL += rpmL * dt / 60;
    revR += rpmR * dt / 60;
    const double mmPerRpm = PI * WHEEL_DIAMETER_M * 1000 * dt / 60;
    double turn = (scale*rpmR - rpmL) * mmPerRpm / (TRACK_WIDTH_M * 1000);
    double step = (scale*rpmR + rpmL) * mmPerRpm / 2;
    c.axle = c.axle + Point{std::cos(c.yaw + turn/2), std::sin(c.yaw + turn/2)} * step;
    c.yaw += turn;
  }
  std::cerr << "FAIL  " << next - 1 << "/6 corners, finish missed\n";
  return 1;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 2;
}
