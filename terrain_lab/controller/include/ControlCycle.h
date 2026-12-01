#pragma once
#include <stdint.h>

namespace terrain {
constexpr uint32_t CONTROL_US=20000;
// FTServo SyncWritePosEx sends an 8-byte envelope and 8 bytes per joint (ID + 7 data).
constexpr uint32_t TARGET_WIRE_US=(8+12*8)*10; // 1 Mbit/s, 8N1
struct ControlClock {
  uint32_t next=0,release=0;
  void reset(uint32_t now){next=now+CONTROL_US;}
  bool due(uint32_t now){
    if(int32_t(now-next)<0)return false;
    release=next;
    // Skip missed slots. A late iteration never issues a burst of catch-up targets.
    next+=((now-next)/CONTROL_US+1)*CONTROL_US;
    return true;
  }
  uint32_t age(uint32_t now)const{return now-release;}
  bool timeForTarget(uint32_t now)const{return age(now)<CONTROL_US-TARGET_WIRE_US;}
};
}
