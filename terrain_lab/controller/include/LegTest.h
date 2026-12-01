#pragma once
#include "TerrainController.h"

namespace terrain {
constexpr int LEG_LAST_SAMPLE = 200;  // 4 s at 50 Hz, including settling at neutral
inline void legFoot(int leg,const float q[3],float foot[3]){
  const auto &l=LEG[leg];
  const float roll=(l.roll+q[0])*DEG,hip=(l.hip+q[1])*DEG,knee=(l.knee+q[2])*DEG;
  const float reach=l.a*cosf(hip)+l.b*cosf(hip+knee)+l.drop;
  foot[0]=l.a*sinf(hip)+l.b*sinf(hip+knee);
  foot[1]=l.offset*cosf(roll)+reach*sinf(roll);
  foot[2]=reach*cosf(roll)-l.offset*sinf(roll); // forward, outward, down from the roll axis
}
inline void legSetpoint(int leg,int tick,float q[3]){
  const float neutral[3]={};
  float p[3];legFoot(leg,neutral,p);
  // A suspended step. Separate outward, lift, advance and lowering so the builder can see each direction.
  static constexpr int when[]={0,15,40,70,110,140,175,200};
  static constexpr float offsets[][3]={{0,0,0},{0,0,0},{0,12,0},{0,12,-22},{24,12,-22},{24,12,0},{0,0,0},{0,0,0}};
  int k=1;while(k<7 && tick>when[k])++k;
  float t=clip((tick-when[k-1])/float(when[k]-when[k-1]),0,1);
  t=t*t*(3-2*t);
  for(int j=0;j<3;++j)p[j]+=offsets[k-1][j]+t*(offsets[k][j]-offsets[k-1][j]);
  Controller::inverse(leg,p[0],p[1],p[2],q);
}
// A fixed frame holds the neutral ring 1 mm above a tared, level scale.
inline void legPressSetpoint(int leg,int tick,float q[3]){
  const float neutral[3]={};
  float p[3];legFoot(leg,neutral,p);
  const float t=clip(tick<55?(tick-15)/40.f:(185-tick)/35.f,0,1);
  p[2]+=4.f*t*t*(3.f-2.f*t);
  Controller::inverse(leg,p[0],p[1],p[2],q);
}
struct LegTracking {
  unsigned consecutive[3]{};
  unsigned slow[3]{};
  int fault(int sample,const float goal[3],const float measured[3]){
    for(int j=0;j<3;++j){
      const float error=fabsf(goal[j]-measured[j]);
      consecutive[j]=error>6.f?consecutive[j]+1:0;
      slow[j]=error>2.5f?slow[j]+1:0;
      if(consecutive[j]>=8 || slow[j]>=15 || (sample==LEG_LAST_SAMPLE && error>2.5f))return j+1;
    }
    return 0;
  }
};
}
