#pragma once
#include "TerrainController.h"
namespace terrain {
struct DriveGuard {
  unsigned char lagFrames[N]{};
  void reset(){*this=DriveGuard();}
  static bool unsafeAttitude(bool imu,State state,float roll,float pitch){
    return !imu||state==UNSTABLE||fabsf(roll)>.75f||fabsf(pitch)>.75f;
  }
  int trackingFault(const float target[N],const float measured[N]){
    for(int i=0;i<N;i++){
      lagFrames[i]=fabsf(target[i]-measured[i])>23.f?lagFrames[i]+1:0;
      if(lagFrames[i]>=20)return i;
    }
    return -1;
  }
};
}
