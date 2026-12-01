#pragma once
#include "TerrainController.h"

namespace terrain {
// The knee angle increases as the printed leg extends. Compare with the last transmitted goal.
struct KneeCadence {
  unsigned streak[4]{};
  unsigned remaining=0, legs=0;
  float hz=.85f;
  bool limited=false;

  float select(const Command& request,float base,State previous,const float target[12],const float measured[12]){
    const bool forward=request.hz==0 && request.adaptive && request.forward>.45f &&
                       fabsf(request.yaw)<.05f && fabsf(request.side)<.05f;
    unsigned trigger=0;
    for(unsigned leg=0;leg<4;++leg){
      const int knee=3*leg+2;
      if(forward && previous==HIGH_STEP && target[knee]-measured[knee]>16.f){
        if(streak[leg]<4)++streak[leg];
        if(streak[leg]==4)trigger|=1u<<leg;
      }else streak[leg]=0;
    }
    if(!forward || previous!=HIGH_STEP)remaining=0;
    else if(trigger){remaining=50;legs=trigger;}
    else if(remaining)--remaining;
    if(!remaining)legs=0;
    if(!forward||(!remaining&&!limited)){
      limited=false;hz=base;return hz;
    }
    const float goal=remaining && base>.75f ? .75f : base;
    hz=approach(hz,goal,.01f);
    if(hz>base)hz=base;
    limited=hz<base;
    return hz;
  }
};
}
