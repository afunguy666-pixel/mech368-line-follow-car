#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
// Minimal host pins for the actual Wheels.h controller.
constexpr int OUTPUT=1, INPUT_PULLUP=2, CHANGE=3;
static int pins[16]={};
inline void analogWrite(int pin,int value) { pins[pin]=value; }
inline int digitalRead(int pin) { return pins[pin]; }
inline void pinMode(int,int) {}
inline void analogWriteResolution(int) {}
inline int digitalPinToInterrupt(int n) { return n; }
inline void attachInterrupt(int,void(*)(),int) {}
inline void noInterrupts() {}
inline void interrupts() {}
template<class T> T constrain(T x,T lo,T hi) { return x<lo?lo:(x>hi?hi:x); }
