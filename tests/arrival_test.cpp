#include <cassert>
#include <cmath>
#include <cstdio>
#include "s3_integrated/high_arrival.h"
using namespace HighArrival;
int main() {
 Tracker t;
 // Reconstruct screenshot rounded telemetry in bridge-relative millimetres.
 const double k=std::hypot(334.,3.)/184.9;
 const double ux=1503/std::hypot(1503.,113.25), uy=-113.25/std::hypot(1503.,113.25);
 const double pi=3.14159265358979323846;
 const double h=119*pi/180, rh=std::atan2(3.,334.)+pi/2;
 const double cx=2882.25+k*(715*ux-120*uy), cy=3289.5+k*(715*uy+120*ux);
 const double ax=cx-115*k*cos(h), ay=cy-115*k*sin(h);
 const double tx=4207-115*k*cos(rh), ty=3453.5-115*k*sin(rh);
 const float screenshotDistance=std::hypot(ax-tx,ay-ty)/k;
 assert(screenshotDistance>10 && screenshotDistance<60);
 t.begin(40000); assert(t.update(screenshotDistance,41000)==Result::Captured);
 assert(t.update(70,42000)==Result::Captured); // noisy pose cannot resume chasing
 t.begin(0); assert(t.update(60,100)==Result::Captured);
 t.begin(0); assert(t.update(60.1f,100)==Result::Continue);
 assert(t.reorient()); assert(t.reorient()); assert(!t.reorient());
 assert(t.update(100,19999)==Result::Continue); assert(t.update(100,20000)==Result::Timeout);
 t.begin(UINT32_MAX-999); assert(t.update(100,19000)==Result::Timeout);
 t.begin(0); assert(t.update(NAN,1)==Result::Continue);
 printf("PASS: screenshot distance %.1f mm captures; 60 mm boundary, latched arrival, two-reorientation cap, shared 20s deadline and timer wrap\n",screenshotDistance);
}
