#pragma once
#include <stdint.h>
#include <stdlib.h>

namespace terrain {
struct Calibration {int16_t zero=0;int8_t sign=0;uint8_t version=1;};
static_assert(sizeof(Calibration)==4,"Keep the previously deployed NVS layout");
struct LegCalibration {Calibration joint[3];};
inline bool neutralTicks(int t){return t>=700&&t<=3395;}
inline bool usableCalibration(const Calibration& c){
  return c.version==1&&(c.sign==0||((c.sign==1||c.sign==-1)&&neutralTicks(c.zero)));
}

// Seven settled poses: CAD neutral, abduction, neutral, hip, neutral, knee, neutral.
// Accept 8..20 degrees of isolated positive travel and a return within two degrees.
struct PassivePose {
  int leg=-1,count=0;
  int ticks[7][3]{};
  int badAxis=-1;
  LegCalibration result{};
  const char* checkReturn(const int raw[3]){
    for(int j=0;j<3;j++)if(abs(raw[j]-ticks[0][j])>22){badAxis=j;return "return";}
    return nullptr;
  }
  const char* mark(const int raw[3]){
    if(count>=7)return "complete";
    const int axis=count/2;
    for(int j=0;j<3;j++){
      badAxis=j;
      if(!count&&!neutralTicks(raw[j]))return "wrap";
      if(count%2){
        const int travel=abs(raw[j]-ticks[0][j]);
        if(j==axis&&(travel<92||travel>227))return "travel";
        if(j!=axis&&travel>22)return "other_axis";
      }
    }
    if(count&&!(count%2))if(const char* reason=checkReturn(raw))return reason;
    for(int j=0;j<3;j++)ticks[count][j]=raw[j];
    if(!count)for(int j=0;j<3;j++)result.joint[j].zero=raw[j];
    if(count%2)result.joint[axis].sign=raw[axis]>ticks[0][axis]?1:-1;
    ++count;return nullptr;
  }
};
}
