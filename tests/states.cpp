// Run from the repo root: g++ -std=c++17 -Itests/stubs tests/states.cpp -o states
#include <cassert>
#include <iostream>
#include "../firmware/MECH368_LineFollow/MECH368_LineFollow.ino"

constexpr int W = 1000, B = 3500;
void sensors(int l, int c, int r) {
  simAdc[IR_PIN[0]] = l; simAdc[IR_PIN[1]] = c; simAdc[IR_PIN[2]] = r;
}
void tick(unsigned long ms) {
  for (unsigned long i = 0; i < ms; ++i) { ++simMs; loop(); }
}
void samples(int l, int c, int r, int n, Junction j = GO_STRAIGHT) {
  sensors(l,c,r);
  while (n--) {
    simMs += IR_MS;
    sampleIR();
    lineStep(simMs, j);
  }
}
void fresh() {
  enter(ST_IDLE, simMs);
  enter(ST_FOLLOW, simMs);
  samples(W,B,W,1);
}
// Add encoder counts for an in-place turn of deg degrees toward dir (+1 left).
void turnBy(int dir, float deg) {
  const float rev = deg * TRACK_WIDTH_M / (360 * WHEEL_DIAMETER_M);
  leftCount += dir * lroundf(rev * LEFT_CPR);
  rightCount += dir * lroundf(rev * RIGHT_CPR);
}
// Add encoder counts for driving straight forward by mm.
void advanceBy(float mm) {
  const float rev = mm / (PI * WHEEL_DIAMETER_M * 1000);
  leftCount += LEFT_ENCODER_FORWARD_SIGN * lroundf(rev * LEFT_CPR);
  rightCount += RIGHT_ENCODER_FORWARD_SIGN * lroundf(rev * RIGHT_CPR);
}
void stopped() {
  assert(!driving() && wheelL.target == 0 && wheelR.target == 0);
  assert(!simPwm[5] && !simPwm[6] && !simPwm[9] && !simPwm[10]);
}
void corner(int dir) {
  fresh();
  const int l = dir == 1 ? B : W, r = dir == -1 ? B : W;
  samples(l,B,r,SIDE_CONFIRM-1);
  assert(!pending);
  samples(W,B,W,1);
  samples(l,B,r,SIDE_CONFIRM-1);
  assert(!pending);
  samples(l,B,r,1);
  assert(state == ST_FOLLOW && pending == dir);
  float a,b;
  desiredRPM(a,b);
  assert(a > 0 && a == b);   // marked: straight, no trim into the corner
  const float base = (a+b)/2;
  samples(W,B,W,8); // mark survives trailing edge
  samples(W,W,W,1);
  assert(state == ST_FOLLOW);
  samples(W,W,W,1);
  assert(state == ST_ADVANCE && spin == dir);   // corner: outer left the tape with the centre
  desiredRPM(a,b);
  assert(a > 0 && a == b && fabsf(a - base*TURN_RATIO) < .001f);
  advanceBy(ADVANCE_MM - 3); samples(W,W,W,1);
  assert(state == ST_ADVANCE);
  advanceBy(4); samples(W,W,W,1);
  assert(state == ST_TURN && spin == dir && turnMinDeg == MIN_TURN_DEG);
  desiredRPM(a,b);
  assert(a == -b && b*dir > 0 && fabsf(fabsf(b)-base*TURN_RATIO) < .001f);
  samples(W,B,W,4); // early return to old edge
  assert(state == ST_TURN);
  const float rev = (MIN_TURN_DEG + 10) * TRACK_WIDTH_M / (360 * WHEEL_DIAMETER_M);
  leftCount += dir * lroundf(rev * LEFT_CPR);
  rightCount += dir * lroundf(rev * RIGHT_CPR);
  samples(l,W,r,5); // side alone cannot end the pivot
  assert(state == ST_TURN && turnDeg >= MIN_TURN_DEG);
  samples(l,B,r,1);
  assert(state == ST_TURN);
  samples(l,B,r,10);
  assert(state == ST_FOLLOW && !pending);
  samples(W,B,W,2);
  samples(l,B,r,SIDE_CONFIRM);
  assert(pending == dir);
}
int main() {
  sensors(W,W,W);
  setup();
  tick(3200);
  assert(state == ST_COUNTDOWN);
  stopped();
  sensors(W,B,W);
  tick(2980);
  stopped();
  tick(180);
  assert(state == ST_FOLLOW && wheelL.target == wheelR.target && wheelL.target > 0);
  assert(simPwm[6] && simPwm[9] && !simPwm[5] && !simPwm[10]);
  assert(Serial.output.find("L=1000W C=3500B R=1000W state=FOLLOW mark=-") != std::string::npos);
  APDS.gesture = GESTURE_DOWN;
  tick(20);
  stopped();
  Serial.input = "a"; tick(20);
  assert(state == ST_COUNTDOWN);
  Serial.input = "sa"; tick(3200);
  assert(state == ST_IDLE);
  stopped();
  APDS.gesture = GESTURE_UP;
  tick(1100);
  assert(state == ST_FOLLOW);
  Serial.input = "s"; tick(1);
  stopped();

  fresh();
  samples(1500,B,850,100);
  assert(trim == 0 && !pending);
  samples(B,2250,W,1);
  assert(black[0] && black[1]);
  samples(2250,WHITE_ON[1],W,1);
  assert(black[0] && !black[1]);
  samples(WHITE_ON[0],2250,W,1);
  assert(!black[0] && !black[1]);

  for (int dir : {-1,1}) {
    fresh();
    const int lSide = dir > 0 ? B : W, rSide = dir < 0 ? B : W;
    samples(lSide,B,rSide,SIDE_CONFIRM-1);
    samples(lSide,W,rSide,CENTER_CONFIRM);
    assert(state == ST_ADVANCE && spin == dir);
    advanceBy(DRIFT_CHECK_MM + 1); samples(lSide,W,rSide,1);   // outer still black: drift
    assert(state == ST_TURN && spin == dir && turnMinDeg == DRIFT_MIN_DEG);
    turnBy(dir, DRIFT_MIN_DEG + 1);
    samples(lSide,B,rSide,CENTER_CONFIRM);
    assert(state == ST_FOLLOW && !pending);
    // before any mark, an outer sensor nearing the edge steers toward it
    fresh();
    sensors(dir > 0 ? BLACK_ON[0] - 100 : W, B, dir < 0 ? BLACK_ON[2] - 100 : W);
    simMs += IR_MS; sampleIR(); lineStep(simMs, GO_STRAIGHT);
    { float a,b; desiredRPM(a,b); assert(a > 0 && b > 0 && (b-a)*dir > 0); }
    // a short white gap during ADVANCE goes back to following
    fresh();
    samples(lSide,B,rSide,SIDE_CONFIRM);
    samples(W,W,W,CENTER_CONFIRM);
    assert(state == ST_ADVANCE);
    samples(W,B,W,CENTER_CONFIRM);
    assert(state == ST_FOLLOW);
    corner(dir);
    samples(W,B,W,MARK_HOLD_MS/IR_MS+2);
    assert(!pending);
    samples(W,W,W,2);
    assert(state == ST_SEARCH && spin == dir);
    float l,r; desiredRPM(l,r);
    assert(l == -r && r*dir > 0 && fabsf(r) < STRAIGHT_MPS*TURN_RATIO*60/(PI*WHEEL_DIAMETER_M));
    samples(W,B,W,2);
    assert(state == ST_FOLLOW && !pending);
  }
  fresh();
  samples(W,W,W,2);
  assert(state == ST_SEARCH && spin == FIRST_SEARCH);
  samples(W,W,W,SEARCH_TIMEOUT_MS/IR_MS+1);
  assert(state == ST_GAVE_UP);
  stopped();
  fresh();
  samples(B,B,W,SIDE_CONFIRM);
  samples(W,W,W,TURN_TIMEOUT_MS/IR_MS+5);
  assert(state == ST_GAVE_UP);
  stopped();

  if (!TRACK_HAS_CROSSINGS) {
    // no crossings on this track: both outer black is ignored, the mark stays
    fresh();
    samples(B,B,W,SIDE_CONFIRM);
    samples(B,B,B,5);
    assert(state == ST_FOLLOW && pending == 1);
  }
  if (TRACK_HAS_CROSSINGS) for (Junction j : {GO_STRAIGHT,TAKE_LEFT,TAKE_RIGHT}) {
    fresh();
    samples(B,B,W,SIDE_CONFIRM,j);
    samples(B,B,B,5,j);
    samples(B,W,B,5,j);
    samples(W,W,B,8,j);
    assert(state == ST_CROSS && !pending && trim == 0);
    samples(W,B,W,CROSS_CLEAR_MS/IR_MS+2,j);
    if (j == GO_STRAIGHT) assert(state == ST_FOLLOW && !pending);
    else assert(state == ST_TURN && spin == (j == TAKE_LEFT ? 1 : -1));
  }
  if (TRACK_HAS_CROSSINGS) {
    fresh();
    samples(B,B,B,4);
    samples(B,W,W,(CROSS_TAIL_MS+CROSS_CLEAR_MS)/IR_MS+6);
    assert(state == ST_SEARCH && spin == 1 && !pending);
  }
  // marked turn that misses the line: 150 deg cap, reverse search back past the start, stop
  fresh();
  samples(B,B,W,SIDE_CONFIRM);
  samples(W,W,W,CENTER_CONFIRM);
  assert(state == ST_ADVANCE && spin == 1);
  advanceBy(ADVANCE_MM + 1); samples(W,W,W,1);
  assert(state == ST_TURN && spin == 1);
  turnBy(1, MAX_TURN_DEG - 5); samples(W,W,W,1);
  assert(state == ST_TURN);
  turnBy(1, 6); samples(W,W,W,1);
  assert(state == ST_SEARCH && spin == -1 && searchLeg == 1);
  turnBy(-1, MAX_TURN_DEG); samples(W,W,W,1);
  assert(state == ST_SEARCH);
  turnBy(-1, SEARCH_SWEEP_DEG + 1); samples(W,W,W,1);
  assert(state == ST_GAVE_UP);
  stopped();
  // unmarked loss: sweep toward the last side, then back the other way, then stop
  fresh();
  samples(W,W,W,2);
  assert(state == ST_SEARCH && spin == FIRST_SEARCH && searchLeg == 0);
  turnBy(FIRST_SEARCH, SEARCH_SWEEP_DEG + 1); samples(W,W,W,1);
  assert(state == ST_SEARCH && spin == -FIRST_SEARCH && searchLeg == 1);
  turnBy(-FIRST_SEARCH, SEARCH_SWEEP_DEG); samples(W,W,W,1);
  assert(state == ST_SEARCH);
  samples(W,B,W,CENTER_CONFIRM);
  assert(state == ST_FOLLOW);
  fresh();
  samples(W,W,W,2);
  turnBy(FIRST_SEARCH, SEARCH_SWEEP_DEG + 1); samples(W,W,W,1);
  turnBy(-FIRST_SEARCH, 2 * SEARCH_SWEEP_DEG + 1); samples(W,W,W,1);
  assert(state == ST_GAVE_UP);
  stopped();
  fresh();
  samples(B,B,W,SIDE_CONFIRM);
  samples(W,W,W,2);
  assert(state == ST_ADVANCE);
  Serial.input = "s"; tick(1);
  assert(!pending && state == ST_IDLE);
  stopped();
  fresh();
  tick(1200); // motors commanded, no encoder edges
  assert(state == ST_FAULT);
  stopped();
  fresh();
  for (int i = 0; i < 35; ++i) {
    leftCount += 30; rightCount -= 30;
    tick(20);
  }
  assert(state == ST_FAULT);
  stopped();
  std::cout << "PASS start/stop, telemetry, thresholds, both corners, drift vs corner, advance before pivot, search (both ways), 150 deg turn cap, junctions, timeouts and wheel faults\n";
}
