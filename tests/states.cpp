// Run from the repo root: g++ -std=c++17 -Itests/stubs tests/states.cpp -o states
#include <cassert>
#include <iostream>
#include "../firmware/MECH368_LineFollow/MECH368_LineFollow.ino"

constexpr int W = 1000, B = 4000;
void sensors(int l, int c, int r) {
  simAdc[IR_PIN[0]] = l; simAdc[IR_PIN[1]] = c; simAdc[IR_PIN[2]] = r;
}
void tick(unsigned long ms) {
  for (unsigned long i = 0; i < ms; ++i) { ++simMs; loop(); }
}
void samples(int l, int c, int r, int n) {
  sensors(l,c,r);
  while (n--) {
    simMs += IR_MS;
    sampleIR();
    lineStep(simMs);
  }
}
void fresh() {
  enter(ST_IDLE, simMs);
  yaw = heading = goal = rate = previousRate = 0;
  enter(ST_FOLLOW, simMs);
  samples(W,B,W,1);
}
// Add encoder counts for an in-place turn of deg degrees toward dir (+1 left).
void turnBy(int dir, float deg) {
  const float rev = deg * TRACK_WIDTH_M / (360 * WHEEL_DIAMETER_M);
  leftCount += dir * lroundf(rev * LEFT_CPR);
  rightCount += dir * lroundf(rev * RIGHT_CPR);
}
void advance() {
  assert(state==ST_ADVANCE);
  leftCount -= 600; rightCount += 600;
  samples(W,W,W,1);
  assert(state==ST_TURN);
}
void stopped() {
  assert(!driving() && wheelL.target == 0 && wheelR.target == 0);
  assert(!simPwm[5] && !simPwm[6] && !simPwm[9] && !simPwm[10]);
}
void roll(float mmL, float mmR) {
  leftCount += LEFT_ENCODER_FORWARD_SIGN * lroundf(mmL * LEFT_CPR / (1000*PI*WHEEL_DIAMETER_M));
  rightCount += RIGHT_ENCODER_FORWARD_SIGN * lroundf(mmR * RIGHT_CPR / (1000*PI*WHEEL_DIAMETER_M));
}
void completeTurn(int dir) {
  fresh();
  samples(dir>0?B:W,B,dir<0?B:W,SIDE_CONFIRM);
  samples(W,W,W,CENTER_CONFIRM);
  advance();
  yaw=dir*90;
  samples(W,B,W,CENTER_CONFIRM);
  assert(state==ST_FOLLOW && turnLocked && !pending && !lastSide);
}
void clearExit() {
  assert(turnLocked);
  roll(REARM_MM+2,REARM_MM+2);
  samples(W,B,W,REARM_CLEAR_MS/IR_MS+1);
  assert(!turnLocked && state==ST_FOLLOW && !pending);
}
void corner(int dir) {
  fresh();
  const int l = dir == 1 ? B : W, r = dir == -1 ? B : W;
  // Scattered single hits (B W W B W) stay below SIDE_CONFIRM in the window.
  samples(l,B,r,1); samples(W,B,W,2); samples(l,B,r,1); samples(W,B,W,1);
  assert(!pending);
  samples(W,B,W,SIDE_WINDOW);
  // A ragged edge (B B W B) still marks: one white sample no longer resets.
  samples(l,B,r,SIDE_CONFIRM-1);
  assert(!pending);
  samples(W,B,W,1);
  assert(!pending);
  samples(l,B,r,1);
  assert(state == ST_FOLLOW && pending == dir);
  float a,b;
  desiredRPM(a,b);
  assert(a > 0 && b > 0 && (b-a)*dir > 0);
  const float base = (a+b)/2;
  assert(fabsf(a-b) <= 2*base*TRIM_MAX + 0.001f);
  samples(W,B,W,8); // mark survives trailing edge
  samples(l,W,r,1);
  assert(state == ST_FOLLOW);
  samples(l,W,r,1);
  advance();
  assert(state == ST_TURN && spin == dir);
  desiredRPM(a,b);
  assert(a == -b && b*dir > 0 && fabsf(fabsf(b)-base*TURN_RATIO) < .001f);
  samples(W,B,W,4); // early return to old edge
  assert(state == ST_TURN);
  turnBy(dir,90); // encoders alone would say done, gyro still sees 70 degrees
  yaw = dir*70;
  samples(W,B,W,4);
  assert(state==ST_TURN);
  yaw = dir*89;
  samples(l,W,r,5); // side alone cannot end the pivot
  assert(state == ST_TURN && turnDeg >= 89);
  samples(l,B,r,1);
  assert(state == ST_TURN);
  samples(l,B,r,10);
  assert(state == ST_FOLLOW && !pending);
  assert(exiting && coasting);
  desiredRPM(a,b); assert(a==0 && b==0);
  clearExit();
  samples(l,B,r,SIDE_CONFIRM);
  assert(pending == dir);
}
int main() {
  sensors(W,W,W);
  setup();
  IMU.z=15; tick(2100);
  assert(!calibrated); stopped();
  IMU.z=0.7f; tick(3200);
  assert(calibrated && fabsf(bias-0.7f)<0.001f);
  assert(state == ST_COUNTDOWN);
  stopped();
  sensors(W,B,W);
  tick(2980);
  stopped();
  tick(180);
  assert(state == ST_FOLLOW && wheelL.target == wheelR.target && wheelL.target > 0);
  assert(simPwm[6] && simPwm[9] && !simPwm[5] && !simPwm[10]);
  assert(Serial.output.find("L=1000W C=4000B R=1000W state=FOLLOW mark=-") != std::string::npos);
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
  lastGyroUs=pollUs=micros(); IMU.last=simMs;
  Serial.input = "s"; tick(1);
  stopped();

  fresh();
  samples(1500,B,850,100);
  assert(trim == 0 && !pending);
  // Hysteresis: white turns black at BLACK_ON, black turns white below WHITE_ON.
  sensors(W,W,W); sampleIR();
  sensors(BLACK_ON[0]-1,BLACK_ON[1]-1,BLACK_ON[2]-1); sampleIR();
  assert(!black[0] && !black[1] && !black[2]);
  sensors(BLACK_ON[0],BLACK_ON[1],BLACK_ON[2]); sampleIR();
  assert(black[0] && black[1] && black[2]);
  sensors(BLACK_ON[0]-1,BLACK_ON[1]-1,BLACK_ON[2]-1); sampleIR();
  assert(black[0] && black[1] && black[2]);
  sensors(WHITE_ON[0],WHITE_ON[1],WHITE_ON[2]); sampleIR();
  assert(black[0] && black[1] && black[2]);
  sensors(WHITE_ON[0]-1,WHITE_ON[1]-1,WHITE_ON[2]-1); sampleIR();
  assert(!black[0] && !black[1] && !black[2]);
  sensors(2790,3400,2180); sampleIR();
  assert(!black[0] && black[1] && !black[2]);

  for (int dir : {-1,1}) {
    fresh();
    const int lSide = dir > 0 ? B : W, rSide = dir < 0 ? B : W;
    samples(lSide,B,rSide,SIDE_CONFIRM-1);
    samples(lSide,W,rSide,CENTER_CONFIRM);
    advance();
    assert(state == ST_TURN && spin == dir);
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

  // Replay the observed right mark followed by all-black. A trailing left
  // probe must not erase or reverse it. Check the mirror case too.
  for (int dir : {-1,1}) {
    fresh();
    samples(dir==1?B:W,B,dir==-1?B:W,6);
    samples(B,B,B,30);
    assert(state==ST_FOLLOW && overlap && pending==dir);
    samples(dir==-1?B:W,B,dir==1?B:W,10);
    samples(W,W,W,2);
    assert(state==ST_ADVANCE && spin==dir);
    advance();
    yaw=dir*90; samples(W,B,W,2);
    assert(state==ST_FOLLOW && !overlap);
  }
  fresh(); samples(W,B,B,6); samples(B,B,B,OVERLAP_MS/IR_MS+3);
  assert(state==ST_FOLLOW && !pending && !overlap);
  // No previous direction: both black remains ordinary heading hold.
  fresh(); samples(B,B,B,50);
  assert(state==ST_FOLLOW && !pending && trim==0);
  samples(W,W,W,2); assert(state==ST_SEARCH);
  // At high rate the release window widens. The old tape must not steer
  // the car farther into the turn. Both targets restart from zero together.
  for (int dir : {-1,1}) {
    fresh();
    const int l=dir>0?B:W, r=dir<0?B:W;
    samples(l,B,r,6); samples(W,W,W,2); advance();
    wheelL.target=-dir*8; wheelR.target=dir*8;
    wheelL.integral=10; wheelR.integral=-5;
    yaw=dir*87.5f; rate=0;
    samples(l,B,r,2); assert(state==ST_TURN);
    rate=dir*34; samples(l,B,r,2);
    assert(state==ST_FOLLOW && coasting && wheelL.target==0 && wheelR.target==0);
    assert(wheelL.integral==0 && wheelR.integral==0);
    float a,b;
    samples(B,B,B,12); desiredRPM(a,b);
    assert(a==0 && b==0 && !pending && !overlap);
    yaw=heading; rate=0;
    samples(l,B,r,1); assert(exiting && !coasting);
    samples(l,B,r,32); desiredRPM(a,b);
    assert(a>20 && a<23 && fabsf(a-b)<0.01f && !pending);
    samples(l,B,r,34); desiredRPM(a,b);
    assert(!exiting && a>43 && b>43 && !pending && trim==0);
    clearExit();
    samples(l,B,r,SIDE_CONFIRM); assert(pending==dir);
  }
  // Left probe on the 2026-12-06 track: black only 3600-3830, so a reading
  // wobbling around BLACK_ON must still mark (it never did with 4 in a row).
  fresh();
  for (int v : {3610,3580,3620,3560,3640}) samples(v,3700,2150,1);
  assert(pending==1);
  // Grey wood seen on straights (3200-3580 left, 3250 right) never marks.
  fresh();
  for (int i = 0; i < 40; ++i) samples(3263+(i%4)*100,3820,3250+(i%3)*50,1);
  assert(!pending);
  // Third leg of the first full run. Wood on the right rose above 3100.
  // Preserve the left mark across the short gap before the centre clears.
  fresh(); samples(2884,3804,3112,10);
  assert(!pending && trim==0);
  samples(3786,3344,3325,10); assert(pending==1);
  samples(3489,3350,3318,25); assert(pending==1);
  samples(2971,3270,3351,2); assert(state==ST_ADVANCE && spin==1);
  // Replay the measured second right exit (L=2695W C=3752B R=3591B).
  // Even a long black tail, momentary clear patch or opposite edge cannot
  // steer or arm a second turn. The same direction must work again later.
  for (int dir : {-1,1}) {
    completeTurn(dir);
    int l=dir<0?2695:3752, r=dir<0?3591:2695;
    roll(32,32);
    samples(l,3752,r,100);
    assert(turnLocked && !pending && !lastSide && trim==0 && nudge==0);
    samples(W,B,W,60); // clear, but still within the same corner
    assert(turnLocked);
    roll(42,42);
    samples(l,3752,r,200);
    assert(turnLocked && !pending && !lastSide && trim==0);
    samples(W,B,W,REARM_CLEAR_MS/IR_MS);
    assert(turnLocked);
    samples(B,B,B,1); // a single interruption resets the full clear interval
    samples(W,B,W,REARM_CLEAR_MS/IR_MS);
    assert(turnLocked);
    samples(dir<0?B:W,B,dir>0?B:W,10);
    assert(!pending && trim==0);
    yaw=heading+4;
    samples(l,B,r,1);
    assert(trim<0); // gyro can still correct leftward yaw
    yaw=heading;
    samples(W,B,W,REARM_CLEAR_MS/IR_MS+1);
    assert(!turnLocked);
    samples(l,B,r,SIDE_CONFIRM-1); assert(!pending);
    samples(l,B,r,1); assert(pending==dir);
    samples(W,W,W,2); advance(); assert(spin==dir);
  }
  // One encoder alone cannot release the lock. Centre loss inside the lock
  // never starts a sweep. A brief dropout is tolerated, sustained loss stops.
  completeTurn(-1);
  roll(0,160); samples(W,B,W,80);
  assert(turnLocked && exitTravelMm<1);
  samples(W,W,B,EXIT_LOST_MS/IR_MS); assert(state==ST_FOLLOW && turnLocked);
  samples(W,B,B,1); assert(turnLocked && !pending);
  samples(W,W,B,EXIT_LOST_MS/IR_MS+1);
  assert(state==ST_GAVE_UP); stopped();
  completeTurn(1); roll(160,0); samples(W,B,W,80); assert(turnLocked);
  enter(ST_IDLE,simMs); assert(!turnLocked); stopped();
  // A high rate cannot hold the wheels off indefinitely. Stop cancels ramp.
  fresh(); samples(W,B,B,6); samples(W,W,W,2); advance();
  yaw=-89; rate=-20; samples(W,B,W,2);
  samples(W,B,W,COAST_MAX_MS/IR_MS+1);
  assert(exiting && !coasting);
  enter(ST_IDLE,simMs); assert(!exiting); stopped();
  // Slow right pivot from the car log. Still approaching the target at
  // 3.2 s, then two valid samples beyond the old timeout must complete it.
  fresh(); samples(W,B,B,6); samples(W,W,W,2); advance();
  yaw=-87.1f; rate=-16;
  samples(W,B,W,3200/IR_MS);
  assert(state==ST_TURN);
  yaw=-88.8f; samples(W,B,W,2);
  assert(state==ST_FOLLOW && turnLocked && heading==-90);
  // A pivot that never finds the stripe must still time out.
  fresh(); samples(W,B,B,6); samples(W,W,W,2); advance();
  yaw=-85; samples(W,W,W,TURN_TIMEOUT_MS/IR_MS-1);
  assert(state==ST_TURN);
  samples(W,W,W,1); assert(state==ST_GAVE_UP); stopped();
  // Miss the outgoing stripe. Search back once, stop if still white.
  fresh(); samples(B,B,W,SIDE_CONFIRM); samples(W,W,W,CENTER_CONFIRM);
  advance(); yaw=MAX_TURN_DEG+1; samples(W,W,W,1);
  assert(state==ST_SEARCH && cornerSearch && spin==-1);
  yaw-=46; samples(W,W,W,1);
  assert(state==ST_GAVE_UP); stopped();
  // The reverse pass can acquire the tape only near the intended heading.
  fresh(); samples(W,B,B,5); samples(W,W,W,2); advance();
  yaw=-114; samples(W,W,W,1); yaw=-102; samples(W,B,W,2);
  assert(state==ST_SEARCH);
  yaw=-90; samples(W,B,W,2);
  assert(state==ST_FOLLOW && heading==-90 && turnLocked);
  // unmarked loss: sweep toward the last side, then back the other way, then stop
  fresh();
  samples(W,W,W,2);
  assert(state == ST_SEARCH && spin == FIRST_SEARCH && searchLeg == 0);
  yaw=FIRST_SEARCH*(SEARCH_SWEEP_DEG+1); samples(W,W,W,1);
  assert(state == ST_SEARCH && spin == -FIRST_SEARCH && searchLeg == 1);
  yaw-=FIRST_SEARCH*SEARCH_SWEEP_DEG; samples(W,W,W,1);
  assert(state == ST_SEARCH);
  samples(W,B,W,CENTER_CONFIRM);
  assert(state == ST_FOLLOW);
  fresh();
  samples(W,W,W,2);
  yaw=FIRST_SEARCH*(SEARCH_SWEEP_DEG+1); samples(W,W,W,1);
  yaw-=FIRST_SEARCH*(2*SEARCH_SWEEP_DEG+1); samples(W,W,W,1);
  assert(state == ST_GAVE_UP);
  stopped();
  fresh();
  samples(B,B,W,SIDE_CONFIRM);
  samples(W,W,W,2);
  advance();
  lastGyroUs=pollUs=micros(); IMU.last=simMs;
  Serial.input = "s"; tick(1);
  assert(!pending && state == ST_IDLE);
  stopped();
  fresh();
  lastGyroUs=pollUs=micros(); IMU.last=simMs;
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
  // Real update path: turn the chassis left/right while centred, expect
  // the opposite correction even before either side sees the line.
  for(int dir : {-1,1}) {
    fresh(); lastGyroUs=pollUs=micros(); IMU.last=simMs;
    IMU.z=0.7f+dir*20; tick(200);
    assert(fabsf(yaw-dir*3.9f)<0.15f);
    float l,r; desiredRPM(l,r);
    assert((l-r)*dir>0);
    IMU.z=0.7f;
  }
  fresh();
  yaw=lastOdomYaw=10;
  wheelL.lastCount=leftCount; wheelR.lastCount=rightCount;
  leftCount-=100; rightCount+=100; controlStep(42,42,0.02f,20);
  assert(forwardMm>4 && lateralMm>0.8f && lateralMm<1.0f);
  fresh(); assert(forwardMm==0 && lateralMm==0);
  samples(W,B,B,5); samples(W,W,B,2);
  assert(state==ST_ADVANCE);
  leftCount-=600; rightCount+=600; samples(W,W,B,1);
  assert(state==ST_SEARCH && spin==-1);
  fresh(); samples(W,B,B,LONG_SIDE_MS/IR_MS+10); assert(!pending && trim<0);
  samples(W,W,B,2); assert(state==ST_SEARCH);
  fresh(); samples(B,B,W,5); samples(W,W,W,2); advance();
  turnBy(1,30); yaw=-25; samples(W,W,W,1);
  assert(state==ST_FAULT && !imuOk); stopped();
  IMU.ok=false; Serial.input="g"; tick(10); assert(!imuOk); stopped();
  IMU.ok=true; Serial.input="g"; tick(2200); assert(calibrated); stopped();
  fresh(); tick(50); IMU.fresh=false; tick(150);
  assert(state==ST_FAULT && !imuOk); stopped();
  IMU.fresh=true; Serial.input="g"; tick(2200);
  fresh(); IMU.valid=false; tick(15); assert(!imuOk); stopped();
  std::cout << "PASS gyro, corners, one turn per encounter, rearming, recovery, stops, wheel and IMU faults\n";
}
