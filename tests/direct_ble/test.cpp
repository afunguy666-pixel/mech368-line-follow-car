#include <cassert>
#include <cstdio>
#include <cmath>
#include "../../firmware/direct_ble/CarBLE/DriveGate.h"
#include "../../firmware/direct_ble/CarBLE/Wheels.h"
#include "../../firmware/direct_ble/RemoteBLE/Tilt.h"
#include "../../firmware/direct_ble/RemoteBLE/Feedback.h"

using namespace radio;
static bool send(drive::Gate& g,uint32_t t,uint16_t s,Mode m,int v=0,int w=0) {
  uint8_t b[cmdSize];
  encode(b,m,s,int16_t(v),int16_t(w));
  return g.receive(t,b,sizeof b);
}

static void watchdog() {
  drive::Gate g;
  assert(!send(g,0,0,Drive) && !g.armed);
  g.link(true);
  assert(send(g,1,65533,Drive,150) && !g.armed);
  assert(send(g,2,65534,Drive) && g.armed);
  assert(send(g,3,65535,Drive,-100,2000) && g.v==-100 && g.w==2000);
  assert(send(g,4,0,Drive,150));
  assert(!send(g,100,0,Drive) && !send(g,110,65535,Drive));
  assert(!send(g,200,1,Drive,231) && !send(g,201,1,Drive,0,-3001));
  assert(!send(g,202,1,Inhibit,1));
  uint8_t b[9]={};
  encode(b,Drive,1,0,0);
  assert(!g.receive(300,b,7) && !g.receive(301,b,9));
  b[0]=8; assert(!g.receive(320,b,8));
  b[0]=version; b[1]=99; assert(!g.receive(333,b,8));
  g.tick(353); assert(g.live && g.armed && g.v==150);
  g.tick(354); assert(!g.live && !g.armed && !g.v && (g.flags()&Lost));
  assert(send(g,355,1,Drive,150) && !g.armed);
  send(g,360,2,Drive); send(g,361,3,Drive,150);
  send(g,711,4,Drive,150); assert(!g.armed); // gap detected inside callback
  send(g,720,5,Drive); send(g,721,6,Inhibit); assert(!g.armed);
  g.link(false); g.link(true);
  send(g,0xfffffff0u,0,Drive); g.tick(333); assert(g.live);
  g.tick(334); assert(!g.live);
}

static void emergency() {
  drive::Gate g;
  g.link(true);
  assert(send(g,0,0,Stop) && g.latched && g.held); // first packet
  g.gesture(0); assert(g.latched);
  send(g,400,1,Stop); g.gesture(401); assert(g.latched);
  g.link(false); g.link(true);
  send(g,500,0,Drive); send(g,600,1,Drive,100);
  assert(g.latched && !g.armed && !g.v);
  g.gesture(799); assert(g.latched);
  g.gesture(800); assert(!g.latched && !g.armed);
  send(g,801,2,Drive,150); assert(!g.armed);
  send(g,820,3,Drive); send(g,850,4,Drive,150); assert(g.v==150);
  g.wheelFault(); assert(!g.armed && g.fault);
  send(g,860,5,Drive,90); assert(!g.armed);
  send(g,870,6,Drive); assert(g.armed && !g.fault);
  g.link(false); assert(!g.armed && !g.live);
}

static void echo() {
  Feedback f;
  f.reset(0); f.requestStop(); f.next++;
  uint8_t b[statusSize]={version,Waiting,0,0,0,0};
  assert(f.accept(20,b,sizeof b) && f.pending);
  assert(!f.accept(250,b,sizeof b) && f.fresh(369) && !f.fresh(370));
  f.reset(380); assert(f.pending);
  b[1]=Latched|Held; f.next++;
  assert(f.accept(400,b,sizeof b) && f.pending); // older than first retransmission
  put(b+2,1); assert(f.accept(410,b,sizeof b) && !f.pending);
  put(b+2,2); assert(!f.accept(420,b,sizeof b)); // never transmitted
  f.next=15; assert(!f.accept(430,b,sizeof b)); // old echo
  b[1]=Lost; put(b+2,14); assert(!f.accept(440,b,sizeof b));
}

static void tiltAndDrive() {
  Tilt t;
  uint32_t now=0;
  for (int i=0;i<60;++i) t.sample(now+=10,0,0,1);
  assert(t.neutral(now));
  auto pose=[&](float x,float y,float z) {
    for(int i=0;i<45;++i) t.sample(now+=10,x,y,z);
    assert(t.ready(now));
  };
  float l,r;
  pose(-0.7071f,0,0.7071f); assert(t.linear()==230 && !t.angular());
  drive::wheelRPM(t.linear(),0,l,r); assert(l>99 && l==r);
  pose(0.7071f,0,0.7071f); assert(t.linear()==-230);
  pose(0,0.7071f,0.7071f); assert(t.angular()==3000);
  drive::wheelRPM(0,t.angular(),l,r); assert(l<0 && r>0 && l==-r);
  pose(0,-0.7071f,0.7071f); assert(t.angular()==-3000);
  drive::wheelRPM(230,3000,l,r); assert(fabsf(r-100)<0.01f && l>31 && l<32);
  pose(-0.42262f,0,0.90631f); assert(t.linear()==115);
  assert(!t.ready(now+100));
  t.sample(now+=110,-0.7071f,0,0.7071f); assert(!t.ready(now));
  pose(0,0,1); t.sample(now+=10,0,0,-1); assert(!t.ready(now));
}

static void wheels() {
  beginWheels();
  assert(LEFT_CPR==2798 && RIGHT_CPR==2785 && SAMPLE_MS==20);
  assert(KP==0.8f && KI==1.5f && RAMP_RPM_PER_S==400);
  measureWheel(wheelL,-2798,1); measureWheel(wheelR,2785,1);
  assert(wheelL.rpm==60 && wheelR.rpm==60);
  wheelL.lastCount=wheelR.lastCount=0;
  assert(controlStep(80,80,0.02f,20) && wheelL.target==8);
  assert(!pins[5] && pins[6]==75 && pins[9]==75 && !pins[10]);
  for (int i=1;i<49;++i) assert(controlStep(80,80,0.02f,20));
  assert(!controlStep(80,80,0.02f,20)); // 1 s stall cuts both PWM channels
  assert(!pins[5] && !pins[6] && !pins[9] && !pins[10]);
  for (int i=0;i<25;++i) {
    leftCount+=20; rightCount+=20;
    assert(controlStep(60,60,0.02f,20)==(i<24));
  }
  assert(!pins[5] && !pins[6] && !pins[9] && !pins[10]);
}

static void packetToPins() {
  drive::Gate g;
  MotorLoop motor;
  auto off=[]() { return !pins[5] && !pins[6] && !pins[9] && !pins[10]; };
  g.link(true);
  send(g,0,0,Drive);
  send(g,20,1,Drive,120);
  for (uint32_t t=20;t<370;t+=5) {
    motor.step(g,t);
    assert(!off());
    assert(!send(g,t,1,Drive,120)); // duplicates never keep the wheels running
  }
  motor.step(g,370);
  assert(off() && !g.live); // timeout falls between two 20 ms PI updates
  send(g,380,2,Drive);
  send(g,400,3,Drive,120); motor.step(g,400); assert(!off());
  send(g,405,4,Stop); motor.step(g,405); assert(off() && g.latched);
  send(g,410,5,Inhibit); send(g,710,6,Inhibit); g.gesture(710);
  send(g,720,7,Drive,120); motor.step(g,720); assert(off());
  send(g,730,8,Drive); send(g,740,9,Drive,0,1500);
  motor.step(g,740); assert(pins[5] && pins[9] && !pins[6] && !pins[10]);
  g.link(false); motor.step(g,745); assert(off());
}

int main() {
  watchdog(); emergency(); echo(); tiltAndDrive(); wheels(); packetToPins();
  puts("PASS: watchdog, E-stop, return link, tilt/kinematics, wheel PI and PWM faults");
}
