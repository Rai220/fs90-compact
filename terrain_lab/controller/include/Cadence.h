#pragma once
#include "TerrainController.h"
namespace terrain {
// Supervisory command selection. A zero frequency asks for automatic cadence; the gait always receives a numeric rate.
struct Cadence{
  bool slow=false;
  float hz=.85f;
  float select(const Command& c,bool groundReady,float grade){
    if(c.hz>0){slow=false;hz=c.hz;return hz;}
    const bool straight=c.adaptive&&c.forward>.45f&&fabsf(c.yaw)<.05f&&fabsf(c.side)<.05f;
    if(!straight||!groundReady||fabsf(grade)<.10f)slow=false;
    else if(fabsf(grade)>.16f)slow=true;
    hz=approach(clip(hz,.65f,.85f),slow?.65f:.85f,.01f);
    return hz;
  }
};
}
