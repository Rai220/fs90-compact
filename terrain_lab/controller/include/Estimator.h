#pragma once
#include "TerrainController.h"
namespace terrain {
struct Estimator {
  bool initialized=false;
  float roll=0,pitch=0;
  void reset(){*this=Estimator();}
  void update(Observation &o,const float accel[3],const float gyro[3],float down,float front,
              float forwardAngular,float leftAngular,int flags){
    // Body x forward, y left, z up. Gyro uses the right-hand rule; nose-up = negative gyro Y.
    o.imu=flags&1;
    if(!o.imu){initialized=false;o.flow=o.range=false;return;}
    float length=sqrtf(accel[0]*accel[0]+accel[1]*accel[1]+accel[2]*accel[2]);
    const float ar=atan2f(accel[1],accel[2]),ap=atan2f(accel[0],hypotf(accel[1],accel[2]));
    if(!initialized){if(length<7.5f||length>12.5f){o.imu=o.flow=o.range=false;return;}
      roll=ar;pitch=ap;initialized=true;}
    else{
      const float sr=sinf(roll),cr=cosf(roll);
      roll+=DT*(gyro[0]-tanf(clip(pitch,-1.1f,1.1f))*(gyro[1]*sr+gyro[2]*cr));
      pitch-=DT*(gyro[1]*cr-gyro[2]*sr);
      if(length>7.5f&&length<12.5f){roll+=.018f*(ar-roll);pitch+=.018f*(ap-pitch);}
    }
    o.roll=roll;o.pitch=pitch;o.yawRate=gyro[2];
    bool goodDown=(flags&2)&&down>=80&&down<=500;
    o.flow=goodDown&&(flags&4)&&fabsf(roll)<.5f&&fabsf(pitch)<.5f;
    // Projected ground moves under a pitching camera even with zero translation.
    float cameraHeight=down-6.17f-30.f*tanf(pitch);
    o.forwardSpeed=o.flow?cameraHeight*(forwardAngular+gyro[1]):0;
    o.leftSpeed=o.flow?cameraHeight*(leftAngular-gyro[0])+30.f*gyro[2]:0;
    o.range=goodDown&&(flags&8)&&front>=20&&front<600;
    const float cp=cosf(pitch),sp=sinf(pitch),cr=cosf(roll);
    const float vertical=cp*cr;
    // Horizontal distance from the body origin to the observed spot on the ground.
    o.edgeLead=o.range?PREVIEW_X_MM*cp-FRONT_BODY_Z_MM*sp*cr+front*(.573576f*cp+.819152f*sp*cr):0;
    // Optical centres and preview angle are set by the two printed carriers.
    o.relief=o.range?PREVIEW_X_MM*sp+PREVIEW_Z_MM*vertical+down*vertical-front*(.819152f*vertical-.573576f*sp):0;
  }
};
}
