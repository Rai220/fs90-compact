#pragma once
#include "PlatformMath.h"
#include <stdint.h>

namespace terrain {
// Six independent 50 Hz readings before torque enable. Angles are radians in the estimator's body axes.
struct ArmImu {
  static constexpr unsigned needed=6;
  unsigned count=0;
  uint32_t last=0;
  float sum[3]{},first[3]{},roll=0,pitch=0;
  void reset(){*this=ArmImu{};}
  static bool quiet(const float a[3],const float g[3]){
    const float norm=hypotf(a[0],hypotf(a[1],a[2]));
    return fabsf(norm-9.80665f)<=.65f && hypotf(g[0],hypotf(g[1],g[2]))<=.10f;
  }
  bool matches(const float a[3])const{
    return hypotf(a[0]-first[0],hypotf(a[1]-first[1],a[2]-first[2]))<=.40f;
  }
  bool safeTilt(const float a[3])const{
    return fabsf(atan2f(a[1],a[2]))<=.60f &&
           fabsf(atan2f(a[0],hypotf(a[1],a[2])))<=.60f;
  }
  bool add(uint32_t us,const float a[3],const float g[3],bool valid){
    if(!valid||!quiet(a,g)||!safeTilt(a)){reset();return false;}
    if(count&&(us-last>30000||!matches(a)))reset();
    if(count&&us-last<15000)return false;
    last=us;
    for(int j=0;j<3;j++){
      if(!count)first[j]=a[j];
      sum[j]+=a[j];
    }
    if(++count!=needed)return false;
    roll=atan2f(sum[1],sum[2]);pitch=atan2f(sum[0],hypotf(sum[1],sum[2]));
    return true;
  }
  bool confirm(uint32_t us,const float a[3],const float g[3],bool valid)const{
    return count==needed && us-last<=30000 && valid && quiet(a,g) && safeTilt(a) && matches(a);
  }
};
// After torque enable, bridge a short impact using the pre-arm attitude and the gyro.
// Six control frames without a plausible gravity reading end the attempt.
struct ArmTransfer {
  unsigned remaining=0;
  int filter(int flags,const float a[3]){
    if(!remaining||!(flags&1))return flags;
    const float norm=hypotf(a[0],hypotf(a[1],a[2]));
    if(norm>=7.5f&&norm<=12.5f){remaining=0;return flags;}
    return --remaining?flags:(flags&~1);
  }
};
}
