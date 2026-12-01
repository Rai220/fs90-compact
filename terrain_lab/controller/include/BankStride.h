#pragma once
#include "AutoGait.h"

namespace terrain {
// The chassis turns uphill to recover its line. During that deliberate turn,
// resolve the translational stride relative to the same desired heading.
struct BankStrideSwing : TraverseSwing {};
inline float gaitHeading(const BankStrideSwing& s,float heading){return heading+s.strength*s.turn/1.75f;}
inline float gaitSteering(const BankStrideSwing& s,float base){return base+s.turn;}
inline float gaitRate(const BankStrideSwing& s,float rate){return rate*(1.f+.65f*s.strength);}
inline float gaitDuty(const BankStrideSwing& s,float duty){return duty+s.strength*(.76f-duty);}
inline float gaitHeight(const BankStrideSwing& s,float down){return gaitHeight(static_cast<const TraverseSwing&>(s),down);}

struct BankStrideCourse : TraverseCourse {
  BankStrideSwing plan(const FootPlane& plane,bool measured,bool onBank,const Observation& o,
                       const Controller& c,RouteSwing base,bool straight){
    return {TraverseCourse::plan(plane,measured,onBank,o,c,base,straight)};
  }
};
}
