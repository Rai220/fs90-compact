// Exercise the descent entry, angle signs, hold and release directly from controller observations.
#include <cassert>
#include <initializer_list>
#include <cmath>
#include "../controller/include/Descent.h"
using namespace terrain;
int main(){
  DescentCourse rule;
  Controller brain;
  brain.state=WALK;
  brain.target[5]=5.f;
  Observation o;
  o.imu=true;o.flow=true;o.pitch=-.14f;o.measured[5]=-6.f;
  FootPlane plane;
  plane.fitted=true;plane.age=0;plane.fore=-.16f;plane.side=.20f;
  EdgeSwing edge;Footfall feet;
  const RouteSwing base{edge,&feet,0};
  auto plan=[&](bool measured=true,bool bank=true,bool straight=true){
    return rule.plan(plane,measured,bank,o,brain,base,straight);
  };
  for(const auto state:{STAND,BLOCKED,UNSTABLE,NO_IMU}){
    brain.state=state;assert(plan().shiftMm==0);
  }
  brain.state=WALK;
  o.pitch=.14f;assert(plan().shiftMm==0);
  o.pitch=-.14f;plane.fore=.12f;assert(plan().shiftMm==0);
  plane.fore=-.16f;assert(plan(false).shiftMm==0&&plan(true,false).shiftMm==0);
  o.measured[5]=16.f;assert(plan().shiftMm==0);
  o.measured[5]=-5.f;assert(plan().shiftMm==0);
  o.measured[5]=-6.f;
  for(int i=0;i<20;i++)assert(std::fabs(plan().shiftMm-.7f*(i+1))<.0001f);
  o.measured[5]=5.f;
  for(int i=0;i<99;i++)assert(std::fabs(plan().shiftMm-14.f)<.0001f);
  for(int i=0;i<20;i++)plan();
  assert(rule.shift==0);
  brain.state=HIGH_STEP;o.measured[2]=-13.f;
  for(int i=0;i<25;i++)plan();
  assert(rule.shift==1);
  for(int i=0;i<22;i++)plan(false,false,false);
  assert(rule.shift==0&&rule.holdFrames==0);
}
