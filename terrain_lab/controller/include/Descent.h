#pragma once
#include "AutoGait.h"

namespace terrain {
struct DescentSwing : TraverseSwing { float shiftMm; };
template<> inline constexpr bool movesSupportForward<DescentSwing> = true;
inline float gaitSteering(const DescentSwing& s,float base){return gaitSteering(static_cast<const TraverseSwing&>(s),base);}
inline float gaitRate(const DescentSwing& s,float rate){return gaitRate(static_cast<const TraverseSwing&>(s),rate);}
inline float gaitDuty(const DescentSwing& s,float duty){return gaitDuty(static_cast<const TraverseSwing&>(s),duty);}
inline float gaitHeight(const DescentSwing& s,float down){return gaitHeight(static_cast<const TraverseSwing&>(s),down);}

// A front knee that cannot extend while descending can leave most of the load on the front axle.
// Move the support pattern forward relative to the chassis, using only encoder and IMU observations.
struct DescentCourse : TraverseCourse {
  unsigned holdFrames=0;
  float shift=0;
  DescentSwing plan(const FootPlane& plane,bool measured,bool onBank,const Observation& o,
                    const Controller& c,RouteSwing base,bool straight){
    const auto traverse=TraverseCourse::plan(plane,measured,onBank,o,c,base,straight);
    const bool walking=c.state==WALK||c.state==HIGH_STEP;
    const bool descending=walking&&measured&&onBank&&plane.fore<-.035f&&o.pitch<-.035f;
    const float lag=fmaxf(c.target[2]-o.measured[2],c.target[5]-o.measured[5]);
    if(!straight||!walking||!o.imu)holdFrames=0;
    else if(descending&&lag>10.f)holdFrames=100;
    else if(holdFrames)--holdFrames;
    const float demand=descending&&holdFrames?clip((-plane.fore-.035f)/.085f,0.f,1.f):0.f;
    shift=approach(shift,demand,.05f);
    return {traverse,14.f*shift};
  }
};
}
